/* sharedmem.h: continuous complex I/Q streams through POSIX shared memory, one producer to many consumers.
 *
 * Written for ka9q-radio's "sharedmem" front-end driver (one radiod per stream) and kiwi-offload's kradio (a producer
 * fed by a KiwiSDR), but nothing here knows about either: any program can produce or consume.
 *
 *   The producer creates the object (shm_open name, e.g. "/kradio") holding `nslots` slots. A consumer claims a free
 *   slot, writes what it wants into the slot's request (centre, sample rate, usable width, producer-specific options),
 *   and reads the slot's ring: a continuous stream of complex float samples at exactly the sample rate granted, with
 *   timestamps. The producer fills gaps (data that never arrived) with zeros, so sample n is always the producer's
 *   sample n: time stays exact across losses.
 *
 * Plain C11, fixed-size types, no pointers in the object; little-endian 64-bit hosts (x86-64, arm64) on one machine.
 *
 * ---- Rules ----
 * Ownership. Every field is written by one side only: the consumer's half (claim, heartbeat, request, read position,
 *   wake-up) and the producer's half (status, write position, wake word). The halves sit in separate cache lines.
 *   Two exceptions, both compare-and-swaps: the producer frees a dead consumer's `owner`, and takes `sleeping` back
 *   to 0 when it wakes the consumer.
 * Claim. A consumer claims a slot with a compare-and-swap of `owner` from 0 to a nonzero token of its own, and
 *   releases it by storing 0. While it holds the slot it bumps `beat` at least every SM_BEAT_MS; the producer frees a
 *   slot whose beat has not moved for SM_BEAT_TIMEOUT_MS (a consumer that died). Heartbeats, not process ids: the
 *   two sides may live in different PID namespaces (containers).
 * Request. Written under a seqlock (`req_seq` odd while it is written), stamped with the claimant's token. The
 *   producer acts on each new even value whose token is the slot's owner.
 *   Changing the sample rate restarts the stream (see `gen`); changing only the centre is a retune.
 * Status. Written by the producer under a seqlock (`st_seq`); read with sm_status().
 * Samples. Slot i's ring is `ring` complex samples (a power of two), interleaved float re, im, at ring_off +
 *   i * ring * 8 bytes. `wr` counts the samples written since the object was made (free-running, 64-bit); sample n
 *   is at [n % ring]. The producer writes samples, then publishes them with a release store of `wr`. It never waits
 *   for consumers: one that falls more than a ring behind has lost samples (sm_copy() notices and skips ahead).
 * Generations. `gen` changes when the slot's stream starts afresh (a new request rate, a producer restart, a new
 *   consumer): continuity with what came before is lost, and the consumer restarts reading at `wr`.
 * Wake-ups. A consumer that wants to sleep until `wr` >= `want`: read `wake`, store `want`, store `sleeping` = 1,
 *   full fence, check `wr` again (no sleep if it is there), else futex-wait on `wake` (with a timeout, so its beat
 *   goes on). The producer, after publishing `wr`: full fence; if `sleeping` and `wr` >= `want`, take `sleeping`
 *   back to 0 (compare-and-swap: one wake per sleep), bump `wake` and futex-wake. sm_wait() and sm_publish() do
 *   exactly this; without futexes (not Linux) the consumer polls every millisecond instead.
 * Time. The producer publishes anchors: sample `anchor_n` was captured at `anchor_ns` (ns since the Unix epoch, UTC
 *   as CLOCK_REALTIME counts it). The rate is exact, so sample m was captured at
 *       anchor_ns + (m - anchor_n) * 1e9 / samprate
 *   `anchor_src` says how good that is (SM_TIME_*). Anchors are renewed as the producer learns better (a GPS fix,
 *   a clock correction); `anchor_seq` counts them. A producer publishes a change of timeline (a discontinuity, its
 *   new anchor) before the samples on it, so the status a consumer reads after its samples always covers them.
 * Producer liveness. The producer bumps the object's `heartbeat` at least every SM_BEAT_MS and changes `instance`
 *   on every start. A restarted producer that finds a compatible object keeps the consumers' halves (their claims
 *   and requests), so consumers carry on after a `gen` change.
 */
#ifndef SHAREDMEM_H
#define SHAREDMEM_H

#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <time.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/stat.h>
#ifdef __linux__
#include <linux/futex.h>
#include <sys/syscall.h>
#endif

#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__
#error "sharedmem.h: little-endian hosts only"
#endif

#ifdef __cplusplus
#define SM_ALIGN64          alignas(64)
#else
#define SM_ALIGN64          _Alignas(64)
#endif

#define SM_MAGIC            0x514D4853u     /* 'SHMQ' */
#define SM_VERSION          1u
#define SM_MAX_SLOTS        64u
#define SM_TEXT             64u
#define SM_OPTIONS          128u
#define SM_BEAT_MS          250             /* both sides bump their heartbeat at least this often */
#define SM_BEAT_TIMEOUT_MS  10000           /* ...and give the other up after this long without one (long enough for a
                                               consumer's own start-up: radiod plans its FFTs) */

/* slot states (status.state) */
enum {
    SM_ST_FREE = 0,         /* nobody holds the slot */
    SM_ST_CLAIMED,          /* held, no request yet */
    SM_ST_WAITING,          /* asked for, not streaming yet (the producer is setting it up, or its source is away) */
    SM_ST_ACTIVE,           /* streaming: samples arrive at `samprate` */
    SM_ST_REFUSED,          /* the producer can't do what was asked: `msg` says why (it may retry by itself) */
};
/* how good an anchor is (status.anchor_src) */
enum { SM_TIME_NONE = 0, SM_TIME_SYSTEM = 1, SM_TIME_GPS = 2 };

typedef struct {                /* the consumer's request */
    double freq_hz;             /* centre frequency */
    double samprate;            /* complex samples per second: delivered exactly, or refused */
    double width_hz;            /* usable bandwidth wanted, centred (0: the producer's default) */
    uint32_t flags;             /* (none yet: 0) */
    uint32_t token;             /* the claimant's owner token: a request from an earlier owner is ignored */
    char options[SM_OPTIONS];   /* producer-specific "key=value key=value", NUL-terminated */
    char label[SM_TEXT];        /* who the consumer is, for the producer's logs and displays */
} sm_req_t;

typedef struct {                /* the producer's word on a slot */
    uint32_t state;             /* SM_ST_* */
    uint32_t bits;              /* samples are scaled so that full scale is 2^(bits - 1) (16: +-32767) */
    double freq_hz;             /* the centre actually delivered */
    double samprate;            /* the rate actually delivered (= the request's while SM_ST_ACTIVE) */
    double low_edge, high_edge; /* the usable band, relative to the centre (Hz; low < 0 < high) */
    uint64_t gap_samples;       /* samples the producer filled with zeros (data that never arrived) */
    uint32_t gaps;              /* ...in this many gaps */
    uint32_t discont;           /* continuity breaks it could not bridge (time stepped; samples are not lost) */
    uint64_t anchor_n;          /* sample anchor_n (a `wr` count) ... */
    int64_t anchor_ns;          /* ...was captured at this time: ns since the Unix epoch, UTC */
    uint32_t anchor_src;        /* SM_TIME_* (NONE: no anchor yet) */
    uint32_t anchor_seq;        /* anchors published */
    char msg[SM_TEXT];          /* the last thing worth saying (a refusal's reason, ...) */
    char source[SM_TEXT];       /* what feeds the slot, in the producer's words */
} sm_status_t;

typedef struct {
    /* ---- the consumer's half ---- */
    SM_ALIGN64
    uint32_t owner;             /* 0 free, else the consumer's token (CAS to claim) */
    uint32_t beat;              /* the consumer's heartbeat */
    uint32_t req_seq;           /* seqlock over req: odd while written */
    uint32_t pad0;
    sm_req_t req;
    SM_ALIGN64
    uint64_t rd;                /* samples consumed (for the producer's display only: it never waits) */
    uint64_t want;              /* wake me when wr >= want ... */
    uint32_t sleeping;          /* ...while this is 1 */
    uint32_t pad1;
    /* ---- the producer's half ---- */
    SM_ALIGN64
    uint64_t wr;                /* samples written, free-running; release-stored after the samples */
    uint32_t gen;               /* stream generation */
    uint32_t wake;              /* futex word: bumped to wake a sleeping consumer */
    SM_ALIGN64
    uint32_t st_seq;            /* seqlock over st: odd while written */
    uint32_t pad2;
    sm_status_t st;
} sm_slot_t;

typedef struct {
    uint32_t magic, version;
    uint32_t nslots;            /* slots in this object */
    uint32_t ring;              /* complex samples per slot ring (a power of two) */
    uint64_t size;              /* bytes in the object */
    uint64_t slot_off;          /* offset of slot 0 (an array of nslots sm_slot_t) */
    uint64_t ring_off;          /* offset of ring 0 (ring i at ring_off + i * ring * 8), 4096-aligned */
    uint32_t instance;          /* changes on every producer start */
    uint32_t heartbeat;         /* the producer's heartbeat */
    char producer[SM_TEXT];     /* what the producer is */
} sm_hdr_t;

/* ---- layout ---- */
#define SM_LOAD(p)          __atomic_load_n((p), __ATOMIC_ACQUIRE)
#define SM_STORE(p, v)      __atomic_store_n((p), (v), __ATOMIC_RELEASE)
#define SM_RELAXED(p)       __atomic_load_n((p), __ATOMIC_RELAXED)
#define SM_FENCE()          __atomic_thread_fence(__ATOMIC_SEQ_CST)

static inline uint64_t sm_layout(uint32_t nslots, uint32_t ring, uint64_t *slot_off, uint64_t *ring_off)
{
    uint64_t so = (sizeof(sm_hdr_t) + 63) & ~(uint64_t) 63;
    uint64_t ro = (so + (uint64_t) nslots * sizeof(sm_slot_t) + 4095) & ~(uint64_t) 4095;
    if (slot_off) *slot_off = so;
    if (ring_off) *ring_off = ro;
    return ro + (uint64_t) nslots * ring * 8;
}
static inline sm_slot_t *sm_slot(const sm_hdr_t *h, unsigned i)
{
    return (sm_slot_t *) ((char *) h + h->slot_off) + i;
}
static inline float *sm_ring(const sm_hdr_t *h, unsigned i)
{
    return (float *) ((char *) h + h->ring_off + (uint64_t) i * h->ring * 8);
}

static inline int64_t sm_now_ms(void)
{
    struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t) t.tv_sec * 1000 + t.tv_nsec / 1000000;
}

/* ---- seqlocks ---- */
static inline void sm_seq_write(uint32_t *seq, void *dst, const void *src, size_t n)
{
    uint32_t s = SM_RELAXED(seq);
    __atomic_store_n(seq, s + 1, __ATOMIC_RELAXED);
    __atomic_thread_fence(__ATOMIC_RELEASE);
    memcpy(dst, src, n);
    SM_STORE(seq, s + 2);
}
/* 1: a consistent copy; 0: it changed under us (try again) */
static inline int sm_seq_read(const uint32_t *seq, void *dst, const void *src, size_t n)
{
    uint32_t s = SM_LOAD(seq);
    if (s & 1) return 0;
    memcpy(dst, src, n);
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    return SM_RELAXED(seq) == s;
}

/* ---- futex ---- */
static inline void sm_futex_wait(uint32_t *w, uint32_t val, int timeout_ms)
{
#ifdef __linux__
    struct timespec ts = { timeout_ms / 1000, (long) (timeout_ms % 1000) * 1000000L };
    syscall(SYS_futex, w, FUTEX_WAIT, val, &ts, NULL, 0);   /* (shared, not _PRIVATE: two processes) */
#else
    (void) w; (void) val; (void) timeout_ms;
    struct timespec ts = { 0, 1000000L };                   /* no futex: poll every 1 ms */
    nanosleep(&ts, NULL);
#endif
}
static inline void sm_futex_wake(uint32_t *w)
{
#ifdef __linux__
    syscall(SYS_futex, w, FUTEX_WAKE, 1 << 30, NULL, NULL, 0);
#else
    (void) w;
#endif
}

/* ---- the consumer's side ---- */

/* Map the producer's object. NULL if it is not there (yet) or not one of ours; err says which. */
static inline sm_hdr_t *sm_attach(const char *name, char *err, size_t errlen)
{
    int fd = shm_open(name, O_RDWR, 0);
    if (fd < 0) { if (err) snprintf(err, errlen, "%s: %s", name, strerror(errno)); return NULL; }
    struct stat sb;
    if (fstat(fd, &sb) < 0 || (size_t) sb.st_size < sizeof(sm_hdr_t)) {
        if (err) snprintf(err, errlen, "%s: not initialised yet", name);
        close(fd); return NULL;
    }
    sm_hdr_t *h = (sm_hdr_t *) mmap(NULL, (size_t) sb.st_size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    if (h == MAP_FAILED) { if (err) snprintf(err, errlen, "%s: mmap: %s", name, strerror(errno)); return NULL; }
    /* (st_size may be rounded up to a page: macOS) */
    if (SM_LOAD(&h->magic) != SM_MAGIC || h->version != SM_VERSION || h->size > (uint64_t) sb.st_size ||
        !h->nslots || h->nslots > SM_MAX_SLOTS || !h->ring || (h->ring & (h->ring - 1))) {
        if (err) snprintf(err, errlen, "%s: not a sharedmem v%u object (magic %08x, version %u)", name, SM_VERSION,
                          h->magic, h->version);
        munmap(h, (size_t) sb.st_size); return NULL;
    }
    return h;
}
static inline void sm_detach(sm_hdr_t *h) { if (h) munmap(h, (size_t) h->size); }

/* Is the producer alive? (its heartbeat moved within SM_BEAT_TIMEOUT_MS; call regularly: it remembers) */
typedef struct { uint32_t beat; int64_t t; } sm_alive_t;
static inline int sm_producer_alive(const sm_hdr_t *h, sm_alive_t *a)
{
    uint32_t b = SM_LOAD(&h->heartbeat); int64_t t = sm_now_ms();
    if (b != a->beat || !a->t) { a->beat = b; a->t = t; }
    return t - a->t < SM_BEAT_TIMEOUT_MS;
}

/* Claim a slot: `want` = a slot number, or -1 for the first free one. Returns the slot, or -1. */
static inline int sm_claim(sm_hdr_t *h, int want, uint32_t token)
{
    if (!token) token = 1;
    for (unsigned i = 0; i < h->nslots; i++) {
        if (want >= 0 && (unsigned) want != i) continue;
        sm_slot_t *s = sm_slot(h, i);
        uint32_t zero = 0;
        if (__atomic_compare_exchange_n(&s->owner, &zero, token, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            SM_STORE(&s->beat, SM_RELAXED(&s->beat) + 1);
            return (int) i;
        }
    }
    return -1;
}
/* Still ours? (the producer frees a slot whose consumer stopped beating) */
static inline int sm_owned(const sm_slot_t *s, uint32_t token) { return SM_LOAD(&s->owner) == (token ? token : 1); }
static inline void sm_beat(sm_slot_t *s) { SM_STORE(&s->beat, SM_RELAXED(&s->beat) + 1); }
static inline void sm_release(sm_slot_t *s, uint32_t token)
{
    uint32_t t = token ? token : 1;
    SM_STORE(&s->sleeping, 0);
    __atomic_compare_exchange_n(&s->owner, &t, 0, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
}
static inline void sm_request(sm_slot_t *s, uint32_t token, const sm_req_t *r)
{
    sm_req_t c = *r;
    c.token = token ? token : 1;
    c.options[SM_OPTIONS - 1] = 0; c.label[SM_TEXT - 1] = 0;
    sm_seq_write(&s->req_seq, &s->req, &c, sizeof c);
}
static inline void sm_status(const sm_slot_t *s, sm_status_t *st)
{
    while (!sm_seq_read(&s->st_seq, st, &s->st, sizeof *st)) { }
}

/* A consumer's read position. Start it with sm_reader_start(); sm_wait()/sm_copy() keep it. */
typedef struct {
    uint64_t rd;                /* next sample to read */
    uint32_t gen;               /* the generation rd belongs to */
    uint64_t lost;              /* samples overwritten before we read them */
    uint32_t restarts;          /* generations seen change */
} sm_reader_t;
static inline void sm_reader_start(const sm_slot_t *s, sm_reader_t *r)
{
    memset(r, 0, sizeof *r);
    r->gen = SM_LOAD(&s->gen);
    r->rd = SM_LOAD(&s->wr);
}
/* Samples ready to read, waiting up to timeout_ms for at least `min` (never longer: call again). Bumps the beat.
 * A new generation restarts the reader at the newest sample (r->restarts counts it). */
static inline uint64_t sm_wait(sm_slot_t *s, sm_reader_t *r, uint64_t min, int timeout_ms)
{
    sm_beat(s);                                     /* (waiting is a sign of life) */
    for (int pass = 0; ; pass++) {
        uint32_t g = SM_LOAD(&s->gen);
        if (g != r->gen) { r->gen = g; r->rd = SM_LOAD(&s->wr); r->restarts++; }
        uint64_t w = SM_LOAD(&s->wr);
        if (w - r->rd >= min || pass || timeout_ms <= 0) return w - r->rd;
        uint32_t k = SM_LOAD(&s->wake);
        __atomic_store_n(&s->want, r->rd + min, __ATOMIC_RELAXED);
        __atomic_store_n(&s->sleeping, 1, __ATOMIC_RELAXED);
        SM_FENCE();
        w = SM_LOAD(&s->wr);
        if (w - r->rd < min && SM_LOAD(&s->gen) == r->gen) sm_futex_wait(&s->wake, k, timeout_ms);
        __atomic_store_n(&s->sleeping, 0, __ATOMIC_RELAXED);
    }
}
/* Copy up to n samples (2n floats; at most what is there and half a ring) from the reader's position into dst and
 * advance it; returns how many. If the producer overwrote them first, nothing is copied: the reader skips ahead to
 * half a ring behind the producer and r->lost counts the samples skipped. */
static inline uint64_t sm_copy(const sm_hdr_t *h, unsigned slot, sm_reader_t *r, float *dst, uint64_t n)
{
    sm_slot_t *s = sm_slot(h, slot);
    const uint64_t ring = h->ring, mask = ring - 1;
    const float *src = sm_ring(h, slot);
    uint64_t w = SM_LOAD(&s->wr);
    if (n > ring / 2) n = ring / 2;
    if (w - r->rd < n) n = w - r->rd;
    if (!n) return 0;
    if (w - r->rd > ring - n) goto lost;
    {
        uint64_t i = r->rd & mask, first = ring - i < n ? ring - i : n;
        memcpy(dst, src + 2 * i, first * 8);
        if (first < n) memcpy(dst + 2 * first, src, (n - first) * 8);
    }
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    if (SM_LOAD(&s->wr) - r->rd > ring) goto lost;      /* overwritten while we copied */
    r->rd += n;
    __atomic_store_n(&s->rd, r->rd, __ATOMIC_RELAXED);
    return n;
lost:
    w = SM_LOAD(&s->wr);
    r->lost += w - ring / 2 - r->rd;
    r->rd = w - ring / 2;
    return 0;
}

/* ---- the producer's side ---- */

/* Create (or take over) the object. A compatible object from an earlier run keeps its consumers' halves; anything
 * else is laid out afresh. NULL on failure (err says why). */
static inline sm_hdr_t *sm_create(const char *name, uint32_t nslots, uint32_t ring, const char *producer,
                                  char *err, size_t errlen)
{
    if (!nslots || nslots > SM_MAX_SLOTS || !ring || (ring & (ring - 1))) {
        if (err) snprintf(err, errlen, "bad layout: %u slots of %u samples", nslots, ring);
        return NULL;
    }
    uint64_t so, ro, size = sm_layout(nslots, ring, &so, &ro);
    int fd = shm_open(name, O_RDWR | O_CREAT, 0666);
    if (fd < 0) { if (err) snprintf(err, errlen, "shm_open %s: %s", name, strerror(errno)); return NULL; }
    fchmod(fd, 0666);                   /* consumers may run as other users */
    struct stat sb;
    if (fstat(fd, &sb) < 0) { if (err) snprintf(err, errlen, "fstat %s: %s", name, strerror(errno)); close(fd); return NULL; }
    if ((uint64_t) sb.st_size < size || (uint64_t) sb.st_size >= size + 65536) {     /* (macOS rounds st_size up) */
        /* another layout: start again (consumers attached to the old one see its heartbeat stop and re-attach) */
        if (sb.st_size) { close(fd); shm_unlink(name); fd = shm_open(name, O_RDWR | O_CREAT | O_EXCL, 0666); }
        if (fd < 0 || (fchmod(fd, 0666), ftruncate(fd, (off_t) size)) < 0) {
            if (err) snprintf(err, errlen, "sizing %s to %llu bytes: %s", name, (unsigned long long) size, strerror(errno));
            if (fd >= 0) close(fd);
            return NULL;
        }
    }
    sm_hdr_t *h = (sm_hdr_t *) mmap(NULL, (size_t) size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    if (h == MAP_FAILED) { if (err) snprintf(err, errlen, "mmap %s: %s", name, strerror(errno)); return NULL; }
    const int keep = h->magic == SM_MAGIC && h->version == SM_VERSION && h->nslots == nslots && h->ring == ring &&
                     h->size == size && h->slot_off == so && h->ring_off == ro;
    if (!keep) {
        SM_STORE(&h->magic, 0);
        memset(h, 0, (size_t) ro);      /* header and slots (the rings are covered by wr) */
        h->version = SM_VERSION; h->nslots = nslots; h->ring = ring; h->size = size;
        h->slot_off = so; h->ring_off = ro;
    }
    for (unsigned i = 0; i < nslots; i++) {         /* our halves start over; consumers see a new generation */
        sm_slot_t *s = sm_slot(h, i);
        uint32_t st_seq = s->st_seq, gen = s->gen, wake = s->wake;
        uint64_t wr = s->wr;
        memset(&s->st, 0, sizeof s->st);
        s->st_seq = (st_seq + 1) & ~1u;
        SM_STORE(&s->wr, wr);
        SM_STORE(&s->gen, gen + 1);
        SM_STORE(&s->wake, wake + 1);
        sm_futex_wake(&s->wake);
    }
    snprintf(h->producer, sizeof h->producer, "%s", producer ? producer : "");
    struct timespec t; clock_gettime(CLOCK_REALTIME, &t);
    SM_STORE(&h->instance, (uint32_t) getpid() ^ (uint32_t) t.tv_nsec ^ (uint32_t) t.tv_sec);
    SM_STORE(&h->magic, SM_MAGIC);
    return h;
}
/* Publish samples up to `wr` (the samples themselves already in the ring), and wake the consumer if it sleeps
 * waiting for them: one futex call per sleep, none while it is awake. */
static inline void sm_publish(sm_slot_t *s, uint64_t wr)
{
    SM_STORE(&s->wr, wr);
    SM_FENCE();
    if (__atomic_load_n(&s->sleeping, __ATOMIC_RELAXED) && wr >= __atomic_load_n(&s->want, __ATOMIC_RELAXED)) {
        uint32_t one = 1;
        if (__atomic_compare_exchange_n(&s->sleeping, &one, 0, 0, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) {
            __atomic_fetch_add(&s->wake, 1, __ATOMIC_RELEASE);
            sm_futex_wake(&s->wake);
        }
    }
}
/* Start the slot's stream afresh (consumers restart at wr) */
static inline void sm_new_gen(sm_slot_t *s)
{
    __atomic_fetch_add(&s->gen, 1, __ATOMIC_RELEASE);
    __atomic_fetch_add(&s->wake, 1, __ATOMIC_RELEASE);
    sm_futex_wake(&s->wake);
}
static inline void sm_set_status(sm_slot_t *s, const sm_status_t *st)
{
    sm_seq_write(&s->st_seq, &s->st, st, sizeof *st);
}
/* The consumer's request, if it changed since *seen (a new even req_seq). 1: *r is new; 0: nothing new. */
static inline int sm_new_request(const sm_slot_t *s, uint32_t *seen, sm_req_t *r)
{
    uint32_t q = SM_LOAD(&s->req_seq);
    if (q == *seen || (q & 1)) return 0;
    if (!sm_seq_read(&s->req_seq, r, &s->req, sizeof *r)) return 0;
    *seen = q;
    r->options[SM_OPTIONS - 1] = 0; r->label[SM_TEXT - 1] = 0;
    return 1;
}

#endif
