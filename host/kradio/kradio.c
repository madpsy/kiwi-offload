/* kradio: a KiwiSDR running kiwi-offload, as continuous I/Q streams in shared memory (sharedmem.h).
 *
 *   This program is free software: you can redistribute it and/or modify it under the terms of the GNU General
 *   Public License as published by the Free Software Foundation, either version 3 of the License, or (at your
 *   option) any later version.
 *
 * kradio is kbridge's one host client (TCP control, UDP data: the protocol of host/hpsdr/ko_source.c and krec's
 * ko-proto). Each consumer (radiod's sharedmem driver, or anything else) claims a slot of the shared-memory object
 * and asks for a centre, a sample rate and a usable width; kradio asks kbridge for a slice to match (slice id = slot
 * number), decodes the slice's groups, resamples them to exactly the rate asked for (in true time: the ADC clock
 * kbridge measures against GPS), and writes them to the slot's ring with GPS capture times.
 *
 * Where the CPU goes, and what keeps it small (one thread, no locks, nothing allocated per packet):
 *   - datagrams: recvmmsg, 64 at a time (Linux); a 64-datagram reorder window copies only the out-of-order ones
 *   - groups: per mantissa width an unpacker the compiler unrolls (constant shifts); groups of DDCs nobody reads are
 *     counted, not decoded
 *   - the lanes: kbridge's own block decoder (bridge/klanes_dec.h: bit gathering in independent 16-word blocks)
 *   - resampling: one polyphase FIR per slot, 256 phases linearly interpolated, taps sized from the transition band
 *     actually available ((rate - width) / input rate) and the sample bits; laid out so the inner loop is plain
 *     vector multiply-adds (8 independent accumulators), AVX2+FMA picked at run time on x86-64. Run once per receive
 *     round over everything that arrived, not per group
 *   - consumers are woken once per sleep (futex), only when the samples they wait for are there
 *
 * Time: every DDC (re)configuration starts with a marker group carrying the 48-bit ADC tick of its release; SYNC
 * groups keep the group count exact across dropped groups; 'KOT1' frames map ADC ticks to UTC (GPS) and give the
 * measured ADC clock. So kradio knows when every input sample was captured: lost data becomes zeros of the right
 * length (time stays exact), a retune's few-millisecond hole is filled the same way, and each slot publishes anchors
 * (output sample n was captured at t ns UTC).
 *
 * Options, per consumer request (sm_req_t.options, "key=value" separated by spaces or commas):
 *   bits=8|10|12|14|16   mantissa bits on the Kiwi's links (default: --bits, 12): fewer bits, more slices fit
 *   link=auto|spi|lanes  which link the slice takes (default auto: kbridge picks)
 *   gain=0..8            the DDC's output gain step (default: kbridge's)
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE 1
#endif
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdarg.h>
#include <string.h>
#include <math.h>
#include <errno.h>
#include <signal.h>
#include <unistd.h>
#include <fcntl.h>
#include <poll.h>
#include <netdb.h>
#include <time.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <sys/uio.h>
#include "sharedmem.h"
#include "../../bridge/klanes_dec.h"

#ifndef MSG_NOSIGNAL
#define MSG_NOSIGNAL 0                      /* (macOS: SIGPIPE is ignored instead) */
#endif
#if defined(__clang__)
#define KR_UNROLL _Pragma("clang loop unroll(full)")
#else
#define KR_UNROLL _Pragma("GCC unroll 32")
#endif
/* the resampler's inner loop: an AVX2 + FMA build of it beside the plain one on x86-64, picked at start-up by what the
 * CPU has (explicitly: target_clones' arch= dispatch needs gcc 12) */
#if defined(__x86_64__) && defined(__GNUC__)
#define KR_X86_DISPATCH 1
#endif

/* ---- kbridge's wire format (bridge/kbridge.c; all little-endian) ---- */
#define KOD1 0x31444F4Bu                    /* a UDP datagram: [magic][seq][u16 first frame start][u16 len] */
#define KOC2 0x32434F4Bu                    /* the config preamble (TCP, 264 bytes) */
#define KOS1 0x31534F4Bu                    /* a slice message (116 bytes) */
#define KOT1 0x31544F4Bu                    /* the ADC tick -> UTC map (48 bytes) */
#define KWF1 0x3146574Bu                    /* a full-band waterfall row (skipped) */
#define KOW2 0x32574F4Bu                    /* SPI words */
#define KOL2 0x324C4F4Bu                    /* a PRU lanes record */
#define KOQ1 0x31514F4Bu                    /* a request (host -> kbridge, 40 bytes) */
#define KOL1 0x314C4F4Bu                    /* a label (host -> kbridge, 80 bytes) */
#define KOC2_LEN 264
#define KOS1_LEN 116
#define KOT1_LEN 48
#define TIME_SLICE 255u                     /* the slice id time requests use */
#define KO_SLICES 15                        /* host slice ids kbridge takes: 0..14 */
#define ADC_NOM 66666600.0

#define TRANSIENT 40                        /* samples after a DDC's release while its filters settle: zeroed */
#define WIDE_MIN_HZ 104000.0                /* narrower slices need DDCs 0..3 (R > 256); this width any DDC serves */
#define NP 256                              /* resampler phases (linearly interpolated) */
#define RS_CAP 65536                        /* resampler input buffer, samples */
#define GAP_MAX_S 1.0                       /* longer holes are a discontinuity, not filled */
#define RUN_S 0.010                         /* resample a slot once it holds this much input (or RUN_MAX_S on): one
                                               run makes hundreds of outputs from its filter table while it is in cache */
#define RUN_MAX_S 0.020
#define SETTLE_S 0.5                        /* new slices wait until no new request came for this long, then go to
                                               kbridge together, in the order that packs best (see control()) */

typedef struct __attribute__((packed)) { uint32_t magic, slice, op, gain, route, bits; double center_hz, width_hz; } ko_req_t;
typedef struct __attribute__((packed)) { uint32_t magic, slice; char text[72]; } ko_label_t;
_Static_assert(sizeof(ko_req_t) == 40, "KOQ1 is 40 bytes");
_Static_assert(sizeof(ko_label_t) == 80, "KOL1 is 80 bytes");

static inline uint32_t le32(const uint8_t *p) { uint32_t v; memcpy(&v, p, 4); return v; }
static inline uint16_t le16(const uint8_t *p) { uint16_t v; memcpy(&v, p, 2); return v; }
static inline uint64_t le64(const uint8_t *p) { uint64_t v; memcpy(&v, p, 8); return v; }
static inline double led(const uint8_t *p) { double v; memcpy(&v, p, 8); return v; }
static inline float lef(const uint8_t *p) { float v; memcpy(&v, p, 4); return v; }
static inline int64_t sext48(uint64_t x) { return (int64_t) (x << 16) >> 16; }

/* ---- options, logging ---- */
static struct {
    const char *kiwi; int port; const char *shm; int nslots; uint32_t ring; int bits; int keep; int debug;
} opt = { NULL, 9073, "/kradio", KO_SLICES, 1u << 20, 12, 0, 0 };
static volatile sig_atomic_t stop;
static void on_signal(int s) { (void) s; stop = 1; }
static void say(const char *fmt, ...)
{
    va_list ap; va_start(ap, fmt); vprintf(fmt, ap); va_end(ap); putchar('\n');
}
static double now_s(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec * 1e-9; }

/* ---- the time map (KOT1) ---- */
static struct {
    int have, src;                          /* src: 2 GPS, 1 system clock, 0 no map (adc_hz and offsets still valid) */
    uint64_t map_ticks; int64_t map_utc_ns; double adc_hz; float c0, c1; uint32_t seq;
} tm = { 0, 0, 0, 0, ADC_NOM, 0, 0, 0 };

/* ---- the resampler: one per slot ---- */
typedef struct {
    int nt;                                 /* taps (a multiple of 8) */
    float *tab;                             /* NP + 1 phases, each [H: nt floats][D: nt floats], D = next H - H */
    float *br, *bi;                         /* input: real and imaginary parts apart (one coefficient, both MACs) */
    int nb;                                 /* samples in br/bi */
    uint64_t tq, sq;                        /* next output's position in buf, input samples per output: 32.32 fixed
                                               point (the top 8 fraction bits pick the phase, the rest interpolate) */
    double step;                            /* (sq as a double) */
    double fin, fout, pass; int bits;       /* what the table was designed for */
    uint64_t buf0;                          /* timeline index of buf[0] */
    double x_last; int have_last;           /* timeline position of the last output made */
} rs_t;

static double bessel_i0(double x)
{
    double s = 1, t = 1;
    for (int k = 1; k < 40; k++) { t *= (x / (2 * k)) * (x / (2 * k)); s += t; if (t < 1e-17 * s) break; }
    return s;
}
/* input samples per output (the rate error of 32.32 fixed point: ~1e-10, far below the clock's) */
static void rs_step(rs_t *r, double step) { r->sq = (uint64_t) llround(step * 4294967296.0); r->step = r->sq / 4294967296.0; }
/* Design for input rate fin, output rate fout, usable band +-pass: pass edge pass, stop edge fout - pass (whatever
 * would land in +-pass after resampling), stopband for `bits` bits. */
static int rs_design(rs_t *r, double fin, double fout, double pass, int bits)
{
    double A = 6.02 * bits + 10; if (A < 60) A = 60; if (A > 110) A = 110;
    double dw = (fout - 2 * pass) / fin; if (dw < 0.02) dw = 0.02;
    int nt = (int) ceil((A - 8) / (14.36 * dw)) + 1;
    nt = (nt + 7) & ~7; if (nt < 8) nt = 8; if (nt > 256) nt = 256;
    const double beta = A > 50 ? 0.1102 * (A - 8.7) : 0.5842 * pow(A - 21, 0.4) + 0.07886 * (A - 21);
    const double fc = 0.5 * fout / fin, i0b = bessel_i0(beta), half = nt / 2.0;
    if (!r->br && (posix_memalign((void **) &r->br, 64, (size_t) (RS_CAP + 8) * 4) ||
                   posix_memalign((void **) &r->bi, 64, (size_t) (RS_CAP + 8) * 4))) return -1;
    if (!r->tab || r->nt != nt) {
        free(r->tab); r->tab = NULL;
        if (posix_memalign((void **) &r->tab, 64, (size_t) (NP + 1) * 2 * nt * sizeof(float))) return -1;
    }
    double h[256];
    for (int p = 0; p <= NP; p++) {
        double sum = 0;
        for (int j = 0; j < nt; j++) {
            const double x = j - (nt / 2 - 1) - (double) p / NP, u = x / half;
            const double w = fabs(u) >= 1 ? 0 : bessel_i0(beta * sqrt(1 - u * u)) / i0b;
            const double a = 2 * M_PI * fc * x, s = x == 0 ? 1 : sin(a) / a;
            h[j] = 2 * fc * s * w; sum += h[j];
        }
        float *H = r->tab + (size_t) p * 2 * nt;
        for (int j = 0; j < nt; j++) H[j] = (float) (h[j] / sum);          /* unity gain at DC, every phase */
    }
    for (int p = 0; p <= NP; p++) {
        float *H = r->tab + (size_t) p * 2 * nt, *D = H + nt;
        for (int j = 0; j < nt; j++) D[j] = p < NP ? H[2 * nt + j] - H[j] : 0;
    }
    r->nt = nt; r->fin = fin; r->fout = fout; r->pass = pass; r->bits = bits;
    rs_step(r, fin / fout);
    return 0;
}
static void rs_reset(rs_t *r, uint64_t buf0)
{
    r->nb = 0; r->tq = (uint64_t) (r->nt / 2 - 1) << 32; r->buf0 = buf0; r->have_last = 0;
}
/* 8 floats: AVX in the x86-64-v3 clone, two SSE or NEON registers elsewhere (GCC/Clang vector extensions) */
typedef float v8f __attribute__((vector_size(32)));
typedef float v4f __attribute__((vector_size(16)));
/* (macros, not functions: a v8f crossing a function boundary has a different ABI with and without AVX) */
#define ld8(p) ({ v8f v_; memcpy(&v_, (p), sizeof v_); v_; })
/* (re, im) = the sums of sr's and si's 8 lanes, as two adds of halves and one of pairs (shuffles, not scalar chains) */
#define HSUM2(sr, si, out) do { \
        v4f a_, b_, c_, d_; memcpy(&a_, &(sr), 16); memcpy(&b_, (const char *) &(sr) + 16, 16); \
        memcpy(&c_, &(si), 16); memcpy(&d_, (const char *) &(si) + 16, 16); \
        const v4f r_ = a_ + b_, i_ = c_ + d_; \
        const v4f x_ = (v4f) { r_[0], i_[0], r_[1], i_[1] } + (v4f) { r_[2], i_[2], r_[3], i_[3] }; \
        (out)[0] = x_[0] + x_[2]; (out)[1] = x_[1] + x_[3]; \
    } while (0)
/* Every output the buffered input allows, into ring at *wr (advanced); returns how many. Per output and tap: one
 * multiply-add for the coefficient (between two phases), two for the real and imaginary parts. (Inlined into each
 * build below: the vector code is compiled for that build's instruction set.) */
static inline __attribute__((always_inline)) int rs_run_body(rs_t *r, float *restrict ring, uint64_t mask, uint64_t *wr)
{
    const int nt = r->nt, h0 = nt / 2 - 1, nb = r->nb;
    const float *restrict tab = r->tab, *restrict br = r->br, *restrict bi = r->bi;
    const uint64_t sq = r->sq;
    uint64_t tq = r->tq, tl = 0;
    uint64_t w = *wr;
    int m = 0;
    while ((int) (tq >> 32) + nt / 2 < nb) {
        const int fl = (int) (tq >> 32);
        const int p = (int) (tq >> 24) & (NP - 1);
        const float a = (float) (uint32_t) (tq & 0xffffff) * (1.0f / 16777216.0f);
        const float *hh = tab + (size_t) p * 2 * nt, *dd = hh + nt, *xr = br + (fl - h0), *xi = bi + (fl - h0);
        const v8f av = { a, a, a, a, a, a, a, a };
        v8f sr = { 0 }, si = { 0 };
        for (int j = 0; j < nt; j += 8) {
            const v8f c = ld8(hh + j) + av * ld8(dd + j);
            sr += c * ld8(xr + j); si += c * ld8(xi + j);
        }
        HSUM2(sr, si, ring + 2 * (w & mask));
        w++; m++; tl = tq; tq += sq;
    }
    if (m) { r->x_last = (double) r->buf0 + tl / 4294967296.0; r->have_last = 1; }
    int drop = (int) (tq >> 32) - h0;
    if (drop > nb) drop = nb;
    if (drop > 0) {
        memmove(r->br, r->br + drop, (size_t) (nb - drop) * 4);
        memmove(r->bi, r->bi + drop, (size_t) (nb - drop) * 4);
        r->nb = nb - drop; tq -= (uint64_t) drop << 32; r->buf0 += (uint64_t) drop;
    }
    r->tq = tq; *wr = w;
    return m;
}
static int rs_run_plain(rs_t *r, float *restrict ring, uint64_t mask, uint64_t *wr) { return rs_run_body(r, ring, mask, wr); }
#ifdef KR_X86_DISPATCH
__attribute__((target("avx2,fma")))
static int rs_run_avx2(rs_t *r, float *restrict ring, uint64_t mask, uint64_t *wr) { return rs_run_body(r, ring, mask, wr); }
#endif
static int (*rs_run)(rs_t *, float *restrict, uint64_t, uint64_t *) = rs_run_plain;
static const char *rs_pick(void)                /* the resampler build for this CPU */
{
#ifdef KR_X86_DISPATCH
    __builtin_cpu_init();
    if (__builtin_cpu_supports("avx2") && __builtin_cpu_supports("fma")) { rs_run = rs_run_avx2; return "AVX2 + FMA"; }
#endif
    rs_run = rs_run_plain;
    return "plain";
}

/* ---- slots ---- */
typedef struct {
    sm_slot_t *sm; float *ring;
    /* the consumer */
    uint32_t owner, beat; double t_beat;
    uint32_t req_seen; int have_req; sm_req_t req;
    double fout, width; int bits, route, gain;          /* what it asked for, resolved */
    /* kbridge */
    int sent;                                           /* a slice is asked for / exists */
    double sent_freq, t_req, t_retry;
    int wide;                                           /* DDCs 0..3 all taken: ask for at least WIDE_MIN_HZ */
    char label_sent[72];
    int ddc, R, lanes, kbits; double freq_now;          /* what kbridge says carries it */
    unsigned map_epoch; int map_cfg;                    /* ...from which configuration on: its groups before that
                                                           (another owner's, or our own old rate) are not ours */
    /* the stream */
    rs_t rs;
    uint64_t wr, wr_pub;                                /* samples written; published */
    uint64_t in_count;                                  /* timeline: input samples pushed (zeros included) */
    int src_ddc, src_cfg, src_R, have_tick;             /* the configuration feeding the timeline */
    uint64_t k_next, rtick, cfg_start;                  /* next DDC sample index expected; its release tick */
    int64_t i_off;                                      /* timeline index = DDC sample index + i_off */
    uint64_t n_last;                                    /* output index of the last sample made */
    int anchor_now;                                     /* the timeline moved (a new configuration, a long hole):
                                                           anchor its first output as soon as there is one */
    sm_status_t st; int st_dirty; double t_anchor, t_st, t_run;
} slot_t;
static slot_t *slots;
static double t_new_req;                                    /* when a request last needed a new slice */
static uint64_t ring_mask;                                  /* ring size - 1 */

/* ---- the DDCs, as the stream shows them ---- */
#define HELD_MAX 160                                /* > the 128 groups between SYNCs */
typedef void (*unpack_fn)(const uint32_t *, float *, float *, float);
typedef struct {
    int known, lanes, M, S, R, cfg;                     /* cfg: counts markers */
    unsigned epoch;                                     /* the marker's FPGA epoch (pairs with KOS1 rel) */
    uint64_t rtick, gcount;
    int need_sync;                                      /* after a loss: the group count is uncertain until a SYNC */
    uint32_t (*held)[17]; int nheld;                    /* ...its data groups wait here meanwhile (+ a zero word) */
    unpack_fn unpack;
    int slot;                                           /* the slot it feeds (-1) */
} ddc_t;
static ddc_t ddc[16];
static int samples_per_group(int M) { return M == 10 ? 25 : M == 8 ? 31 : M == 14 ? 18 : M == 16 ? 15 : 21; }
static int bits_of_code(unsigned c) { return c == 1 ? 10 : c == 2 ? 8 : c == 3 ? 14 : c == 4 ? 16 : 12; }

static struct {
    unsigned long long datagrams, lost, resyncs, realigns, bad_frames, wrong_path, groups, unread_groups, held_dropped;
    unsigned long long bad_groups, unlocks, ambiguous;  /* groups the gateware never makes (dropped); phases lost; searches
                                                         * where several phases looked like groups */
} ks;

/* ---- the control connection ---- */
static int ctl = -1, udp = -1;
static void ko_send(const void *b, size_t n)
{
    if (ctl >= 0 && send(ctl, b, n, MSG_NOSIGNAL) != (ssize_t) n) say("kbridge: send: %s", strerror(errno));
}
static void ko_request(int slice, int op, double center, double width, int bits, int route, int gain)
{
    ko_req_t q = { KOQ1, (uint32_t) slice, (uint32_t) op, gain < 0 ? 0xffu : (uint32_t) gain, (uint32_t) route,
                   (uint32_t) bits, center, width };
    ko_send(&q, sizeof q);
}
static void ko_label(uint32_t slice, const char *text)
{
    ko_label_t l = { KOL1, slice, { 0 } };
    snprintf(l.text, sizeof l.text, "%s", text);
    ko_send(&l, sizeof l);
}

/* ---- slot status ---- */
static void st_msg(slot_t *sl, const char *fmt, ...)
{
    va_list ap; va_start(ap, fmt); vsnprintf(sl->st.msg, sizeof sl->st.msg, fmt, ap); va_end(ap);
    sl->st_dirty = 1;
}
static void st_state(slot_t *sl, uint32_t state) { if (sl->st.state != state) { sl->st.state = state; sl->st_dirty = 1; } }
static void st_publish(slot_t *sl)
{
    sl->st.bits = 16;
    sl->st.samprate = sl->have_req ? sl->fout : 0;
    sl->st.freq_hz = sl->freq_now;
    sl->st.low_edge = -sl->width / 2; sl->st.high_edge = sl->width / 2;
    if (sl->ddc >= 0)
        snprintf(sl->st.source, sizeof sl->st.source, "KiwiSDR %s DDC %d R %d %d-bit %s", opt.kiwi, sl->ddc, sl->R,
                 sl->kbits, sl->lanes ? "lanes" : "SPI");
    else sl->st.source[0] = 0;
    sm_set_status(sl->sm, &sl->st);
    sl->st_dirty = 0;
}

/* ---- the stream into a slot ---- */
static void slot_unmap(slot_t *sl)
{
    for (int d = 0; d < 16; d++) if (ddc[d].slot == (int) (sl - slots)) ddc[d].slot = -1;
    sl->ddc = -1;
}
/* start afresh: consumers restart at wr, the timeline at 0 */
static void slot_restart(slot_t *sl)
{
    sl->in_count = 0; sl->src_ddc = -1; sl->src_cfg = -1; sl->src_R = 0; sl->have_tick = 0;
    if (sl->rs.tab) rs_reset(&sl->rs, 0);
    memset(&sl->st, 0, sizeof sl->st);
    st_publish(sl);             /* the old anchor goes before the new generation: never paired with it */
    sm_new_gen(sl->sm);
}
static void slot_push(slot_t *sl, const float *xr, const float *xi, uint64_t n)     /* xr NULL: zeros */
{
    rs_t *r = &sl->rs;
    while (n) {
        if (r->nb == RS_CAP) { if (rs_run(r, sl->ring, ring_mask, &sl->wr)) sl->n_last = sl->wr - 1; }
        uint64_t k = (uint64_t) (RS_CAP - r->nb);
        if (k > n) k = n;
        if (xr) { memcpy(r->br + r->nb, xr, k * 4); memcpy(r->bi + r->nb, xi, k * 4); xr += k; xi += k; }
        else { memset(r->br + r->nb, 0, k * 4); memset(r->bi + r->nb, 0, k * 4); }
        r->nb += (int) k; n -= k; sl->in_count += k;
    }
}
static void slot_gap(slot_t *sl, uint64_t n)
{
    slot_push(sl, NULL, NULL, n);
    sl->st.gap_samples += (uint64_t) llround(n * sl->fout / sl->rs.fin); sl->st.gaps++; sl->st_dirty = 1;
}
static void slot_discont(slot_t *sl, const char *why)
{
    sl->st.discont++; sl->st_dirty = 1; sl->anchor_now = 1;
    if (opt.debug) say("slot %d: discontinuity: %s", (int) (sl - slots), why);
}
/* the first samples of a DDC configuration (a marker: created, retuned, moved) reach the slot */
static void slot_new_source(slot_t *sl, int t, uint64_t k)
{
    const ddc_t *d = &ddc[t];
    const double fin = tm.adc_hz / (2.0 * d->R);
    if (!sl->rs.tab || d->R != sl->src_R || fabs(sl->rs.fin / fin - 1) > 1e-3) {     /* (a new rate: a new filter) */
        if (sl->in_count) slot_discont(sl, "the slice's rate changed");
        if (rs_design(&sl->rs, fin, sl->fout, sl->width / 2, sl->bits) < 0) { say("out of memory"); exit(1); }
        rs_reset(&sl->rs, sl->in_count);
        if (opt.debug) say("slot %d: %d-tap resampler %.3f -> %.3f kS/s, usable +-%.1f kHz", (int) (sl - slots),
                           sl->rs.nt, fin / 1e3, sl->fout / 1e3, sl->width / 2e3);
    } else if (sl->have_tick && d->rtick && sl->src_R == d->R) {
        /* the hole between the old configuration's last sample and the new one's sample k, from the ADC ticks */
        const uint64_t R2 = 2 * (uint64_t) d->R;
        const uint64_t t_next = sl->rtick + R2 * (sl->in_count - (uint64_t) sl->i_off);
        const int64_t dt = sext48(d->rtick + R2 * k - t_next);
        const int64_t gap = llround((double) dt / (double) R2);
        if (gap >= 0 && gap <= (int64_t) (fin * GAP_MAX_S)) { if (gap) slot_gap(sl, (uint64_t) gap); }
        else if (gap < 0 && gap > -4) { }                   /* (rounding) */
        else slot_discont(sl, "the new configuration is not where time says");
    } else if (sl->in_count) slot_discont(sl, "no ADC ticks to place the new configuration");
    sl->src_ddc = t; sl->src_cfg = d->cfg; sl->src_R = d->R;
    sl->rtick = d->rtick; sl->have_tick = d->rtick != 0;
    sl->i_off = (int64_t) sl->in_count - (int64_t) k; sl->k_next = k; sl->cfg_start = sl->in_count;
    sl->anchor_now = 1;         /* (the new configuration's samples sit a fraction of a sample off the old grid) */
}
/* n samples of DDC t, from its sample index k on */
static void slot_append(slot_t *sl, int t, uint64_t k, const float *xr, const float *xi, uint64_t n)
{
    if (sl->src_ddc != t || sl->src_cfg != ddc[t].cfg) slot_new_source(sl, t, k);
    else if (k != sl->k_next) {
        if (k > sl->k_next) {                               /* groups that never came: zeros of their length */
            const uint64_t gap = k - sl->k_next;
            if (gap <= (uint64_t) (sl->rs.fin * GAP_MAX_S)) slot_gap(sl, gap);
            else { slot_discont(sl, "a long hole"); sl->i_off = (int64_t) sl->in_count - (int64_t) k; sl->cfg_start = sl->in_count; }
        } else {                                            /* counted twice (a SYNC corrected back): skip them */
            const uint64_t over = sl->k_next - k;
            if (over >= n) return;
            xr += over; xi += over; n -= over; k += over;
        }
    }
    if (k < TRANSIENT) {                                    /* the DDC's filters settling: zeros */
        const uint64_t z = TRANSIENT - k < n ? TRANSIENT - k : n;
        slot_push(sl, NULL, NULL, z); xr += z; xi += z; n -= z; k += z;
    }
    if (n) slot_push(sl, xr, xi, n);
    sl->k_next = k + n;
}
/* When was an output sample captured? From its input position, the configuration's release tick and KOT1. Anchored:
 * after a timeline move, the first output of the new configuration (so every sample from there on is timed by it);
 * otherwise the newest output, twice a second (tracking the GPS map's renewals). */
static void slot_anchor(slot_t *sl, double t)
{
    if (!sl->rs.have_last || !sl->have_tick || !tm.have || !tm.src) return;
    if (!sl->anchor_now && sl->st.anchor_src && t - sl->t_anchor < 0.5) return;
    double x = sl->rs.x_last;
    uint64_t n = sl->n_last;
    if (x < (double) sl->cfg_start) return;                 /* (still the previous configuration's samples) */
    if (sl->anchor_now) {                                   /* back to the first output at or after cfg_start */
        const uint64_t back = (uint64_t) floor((x - (double) sl->cfg_start) / sl->rs.step);
        n -= back; x -= (double) back * sl->rs.step;
        sl->anchor_now = 0;
    }
    const double k = x - (double) sl->i_off;
    const double R = sl->src_R;
    const double dt = (double) sext48(sl->rtick - tm.map_ticks) + 2 * R * k + tm.c0 + tm.c1 * R;
    sl->st.anchor_n = n;
    sl->st.anchor_ns = tm.map_utc_ns + llround(dt / tm.adc_hz * 1e9);
    sl->st.anchor_src = tm.src == 2 ? SM_TIME_GPS : SM_TIME_SYSTEM;
    sl->st.anchor_seq++;
    sl->t_anchor = t; sl->st_dirty = 1;
}
/* resample what arrived, publish it, wake consumers */
static void flush_slots(double t)
{
    for (int i = 0; i < opt.nslots; i++) {
        slot_t *sl = &slots[i];
        if (!sl->rs.tab || sl->rs.nb <= sl->rs.nt) continue;
        if (sl->rs.nb < sl->rs.fin * RUN_S && t - sl->t_run < RUN_MAX_S) continue;
        sl->t_run = t;
        if (rs_run(&sl->rs, sl->ring, ring_mask, &sl->wr)) sl->n_last = sl->wr - 1;
        if (sl->wr != sl->wr_pub) {
            /* the status first, then the samples it describes: a consumer must never hold samples of a new
             * timeline (after a discontinuity) while the status still has the old one's anchor */
            slot_anchor(sl, t);
            if (sl->st_dirty) st_publish(sl);
            sm_publish(sl->sm, sl->wr); sl->wr_pub = sl->wr;
        }
    }
}

/* ---- groups ---- */
#define FIELD(g, b, M) ((int32_t) ((int64_t) ((((uint64_t) (g)[(b) >> 5] << 32) | (g)[((b) >> 5) + 1]) << ((b) & 31)) >> (64 - (M))))
/* one unpacker per mantissa width: field 2n is the imaginary part ('I' in the gateware), 2n + 1 the real part
 * (ko_source.c: "Q + jI: the right way round"); g has a 17th word of zeros */
#define DEF_UNPACK(M, S) \
    static void unpack_##M(const uint32_t *g, float *re, float *im, float sc) \
    { \
        KR_UNROLL \
        for (int n = 0; n < S; n++) { \
            const int b = 8 + 2 * n * M; \
            im[n] = (float) FIELD(g, b, M) * sc; \
            re[n] = (float) FIELD(g, b + M, M) * sc; \
        } \
    }
DEF_UNPACK(8, 31)
DEF_UNPACK(10, 25)
DEF_UNPACK(12, 21)
DEF_UNPACK(14, 18)
DEF_UNPACK(16, 15)
static unpack_fn unpacker(int M)
{
    return M == 8 ? unpack_8 : M == 10 ? unpack_10 : M == 14 ? unpack_14 : M == 16 ? unpack_16 : unpack_12;
}
static const float exp_scale[16] = { 1, 2, 4, 8, 16, 32, 64, 128, 256, 512, 1024, 2048, 4096, 8192, 16384, 32768 };

static void all_need_sync(void) { for (int d = 0; d < 16; d++) if (ddc[d].known && !ddc[d].need_sync) { ddc[d].need_sync = 1; ddc[d].nheld = 0; } }

/* a data group (16 words and a 17th of zeros: the unpackers read one word past), at its place in the count */
static void data(ddc_t *d, int tag, const uint32_t *g, unsigned e)
{
    const uint64_t k = d->gcount * (uint64_t) d->S;
    d->gcount++;
    if (d->slot < 0) { ks.unread_groups++; return; }
    slot_t *sl = &slots[d->slot];
    if (!sl->have_req) return;
    /* only the configuration kbridge set up for us: its marker's epoch is the KOS1's rel, or (if kbridge's epoch
     * bookkeeping is off) any marker after that KOS1 */
    if (d->epoch != sl->map_epoch && d->cfg <= sl->map_cfg) return;
    float re[32], im[32];
    d->unpack(g, re, im, exp_scale[e]);
    slot_append(sl, tag, k, re, im, (uint64_t) d->S);
}

static void group(const uint32_t *g, int lanes)
{
    const unsigned h = g[0] >> 24, tag = h >> 4, e = h & 15;
    if (tag >= 15) return;                                  /* raw ADC / DDC snapshots */
    ddc_t *d = &ddc[tag];
    if (e == 15) {                                          /* marker: the DDC's new configuration starts here */
        const uint32_t cfg = ((g[0] & 0xffff) << 8) | (g[1] >> 24);
        d->R = (int) ((cfg & 0x1ff) | (((g[1] >> 16) & 1) << 9));   /* R bit 9: the marker's spare byte (v26) */
        d->M = bits_of_code((cfg >> 19) & 7); d->S = samples_per_group(d->M);
        d->lanes = (cfg >> 23) & 1;
        d->known = ((cfg >> 22) & 1) && d->R > 0;
        d->rtick = ((uint64_t) (g[1] & 0xffff) << 32) | g[2];
        d->epoch = (g[0] >> 16) & 0xff;
        d->gcount = 0; d->need_sync = 0; d->nheld = 0; d->cfg++; d->unpack = unpacker(d->M);
        if (opt.debug) say("DDC %u: marker R %d %d-bit %s tick %llu", tag, d->R, d->M, d->lanes ? "lanes" : "SPI",
                           (unsigned long long) d->rtick);
        return;
    }
    if (!d->known) return;
    if (d->lanes != lanes) { ks.wrong_path++; return; }  /* the old configuration's groups, still on the other link */
    if (e == 14) {                                          /* SYNC: the number of the next data group */
        /* how far the count is behind (positive: groups lost) or ahead (negative: stale groups counted), as a signed
         * 16-bit difference (a small over-count must never read as a 65536-group gap) */
        int dx = (int) ((g[0] & 0xffff) - (uint32_t) (d->gcount & 0xffff)) & 0xffff;
        if (dx >= 0x8000) dx -= 0x10000;
        if (d->need_sync) {                                 /* the held groups end just before group `next` */
            int64_t next = (int64_t) d->gcount + dx;
            if (next < d->nheld) next = d->nheld;
            const int n = d->nheld;
            d->gcount = (uint64_t) (next - n); d->need_sync = 0; d->nheld = 0;
            for (int i = 0; i < n; i++) data(d, (int) tag, d->held[i], d->held[i][0] >> 24 & 15);
        } else if (dx < 0 && (uint64_t) -dx > d->gcount) d->gcount = 0;
        else d->gcount += (uint64_t) (int64_t) dx;
        return;
    }
    if (e > 8) return;
    ks.groups++;
    if (d->need_sync) {                                     /* placed by the next SYNC (one per 128 groups) */
        if (d->slot < 0 || !slots[d->slot].have_req) return;
        if (!d->held && !(d->held = malloc(HELD_MAX * sizeof *d->held))) return;
        if (d->nheld == HELD_MAX) { memmove(d->held, d->held + 1, (HELD_MAX - 1) * sizeof *d->held); d->nheld--; ks.held_dropped++; }
        memcpy(d->held[d->nheld], g, 64); d->held[d->nheld++][16] = 0;
        return;
    }
    data(d, (int) tag, g, e);
}

/* ---- framing a link's word stream into 16-word groups ---- */
typedef struct {
    uint32_t next; int have_next, locked;
    uint32_t carry[17]; int nc;                             /* a partial group (locked) */
    uint32_t hist[64 * 16]; int nh;                         /* unlocked: words to find the group phase in */
    int checked, bad;                                       /* the lock's check: groups seen, and bad, of 32 */
    int grid;                                               /* index mod 16 of a group start at the last clear lock (-1) */
} fr_t;
static fr_t fr_spi = { .grid = -1 }, fr_lanes = { .grid = -1 };
/* a group the gateware's packer makes (gateware/stream/wb_pack.v): a DDC's data group (e 0 to 16 - M: at most 8), its
 * marker (e 15) or SYNC (e 14) with words 3-15 zero, or a snapshot chunk (tag 15, type 1 or 2). The header alone does not
 * tell: at a wrong phase a sample's top bits often read as one (a small negative sample's as a marker), and at 14 bits
 * words 1, 5, 8 and 15 of a group do in 92-98 % of groups */
static int group_ok(const uint32_t *g)
{
    const unsigned h = g[0] >> 24, tag = h >> 4, e = h & 15;
    if (tag == 15) return e == 1 || e == 2;
    if (e <= 8) return 1;
    if (e < 14) return 0;
    for (int i = 3; i < 16; i++) if (g[i]) return 0;
    return 1;
}
static void fr_reset(fr_t *f) { f->have_next = 0; f->locked = 0; f->nc = 0; f->nh = 0; f->checked = f->bad = 0; }
static void fr_words(fr_t *f, int lanes, const uint32_t *w, size_t n);
static void fr_unlocked(fr_t *f, int lanes, const uint32_t *w, size_t n)
{
    while (n) {
        size_t k = (size_t) (64 * 16 - f->nh); if (k > n) k = n;
        memcpy(f->hist + f->nh, w, k * 4); f->nh += (int) k; w += k; n -= k;
        if (f->nh < 49 * 16) continue;
        /* each phase's first 48 whole groups: the one where nearly all are groups. Several alike (repeating or zero
         * samples look like groups at other phases too): the only one with markers or SYNCs among them (13 zero words
         * never follow a header-like word at a wrong phase), else the one on the grid of the last lock (kbridge's index
         * runs on over what is lost, but need not be a multiple of 16 at a group), else later groups tell */
        const uint32_t idx0 = f->next - (uint32_t) n - (uint32_t) f->nh;
        int n_good = 0, best = -1, on_grid = -1, anchored = -1, n_anch = 0;
        for (int o = 0; o < 16; o++) {
            int ok = 0, anch = 0;
            for (int i = 0; i < 48; i++) {
                const uint32_t *g = f->hist + o + 16 * i;
                if (!group_ok(g)) continue;
                ok++; anch += (g[0] >> 28) < 15 && ((g[0] >> 24) & 15) >= 14;
            }
            if (ok < 44) continue;                          /* (90 %) */
            if (n_good++ == 0) best = o;
            if ((int) ((idx0 + (uint32_t) o) & 15) == f->grid) on_grid = o;
            if (anch) { anchored = o; n_anch++; }
        }
        if (n_good > 1) { ks.ambiguous++; best = n_anch == 1 ? anchored : on_grid; }
        if (best < 0) {                                     /* no clear phase yet: keep the last 48 groups' worth */
            memmove(f->hist, f->hist + f->nh - 48 * 16, 48 * 16 * 4); f->nh = 48 * 16;
            continue;
        }
        f->grid = (int) ((idx0 + (uint32_t) best) & 15);
        f->locked = 1; f->nc = 0; f->checked = f->bad = 0;
        const int nh = f->nh; f->nh = 0;
        uint32_t tmp[64 * 16];
        memcpy(tmp, f->hist + best, (size_t) (nh - best) * 4);
        fr_words(f, lanes, tmp, (size_t) (nh - best));
        if (n) fr_words(f, lanes, w, n);
        return;
    }
}
static inline int fr_group(fr_t *f, int lanes, const uint32_t *g)   /* a group (locked): 0 = the phase is lost */
{
    if (group_ok(g)) group(g, lanes);
    else { ks.bad_groups++; f->bad++; }                     /* never applied */
    if (++f->checked < 32) return 1;
    const int lost = f->bad > 6;
    f->checked = f->bad = 0;
    return !lost;
}
static void fr_words(fr_t *f, int lanes, const uint32_t *w, size_t n)
{
    if (!f->locked) { fr_unlocked(f, lanes, w, n); return; }
    uint32_t g[17]; g[16] = 0;
    if (f->nc) {
        size_t k = (size_t) (16 - f->nc); if (k > n) k = n;
        memcpy(f->carry + f->nc, w, k * 4); f->nc += (int) k; w += k; n -= k;
        if (f->nc < 16) return;
        f->nc = 0;
        memcpy(g, f->carry, 64);
        if (!fr_group(f, lanes, g)) goto lost;
    }
    while (n >= 16) {
        memcpy(g, w, 64); w += 16; n -= 16;
        if (!fr_group(f, lanes, g)) goto lost;
    }
    memcpy(f->carry, w, n * 4); f->nc = (int) n;
    return;
lost:                                                       /* more than 6 of 32 groups bad: find the phase again */
    ks.unlocks++; f->locked = 0; f->nh = 0; f->nc = 0; all_need_sync();
    if (n) fr_unlocked(f, lanes, w, n);
}
/* a path's next words, at stream index idx: a jump in the index is lost data */
static void fr_feed(fr_t *f, int lanes, uint32_t idx, const uint32_t *w, size_t n)
{
    if (!f->have_next || idx != f->next) {
        if (f->have_next) { ks.realigns++; all_need_sync(); }
        f->locked = 0; f->nh = 0; f->nc = 0;
    }
    f->have_next = 1; f->next = idx + (uint32_t) n;
    fr_words(f, lanes, w, n);
}

/* a lanes record -> words: kbridge's block decoder, or (a record it does not take) the plain way */
static uint32_t lw_buf[3 * 8192];
static size_t lanes_slow(const uint32_t *w, uint32_t nw, uint32_t nslots, uint32_t nsamp, uint32_t avail, uint32_t *out,
                         size_t cap)
{
    if (!nw) return 0;
    const uint32_t k_last = nsamp - 10 * (nw - 1);
    size_t n = 0;
    for (uint32_t sl = 0; sl < nslots && n + 3 <= cap; sl++) {
        uint32_t l[3] = { 0, 0, 0 };
        for (int b = 0; b < 32; b++) {
            const uint32_t s = sl * 32 + (uint32_t) b, wi = s / 10, pos = s % 10;
            if (s >= nsamp || wi >= nw) break;
            const uint32_t v = wi < nw - 1 ? (w[wi] >> (3 * (9 - pos))) & 7 : (w[wi] >> (3 * (k_last - 1 - pos))) & 7;
            for (int c = 0; c < 3; c++) l[c] |= ((v >> c) & 1u) << (31 - b);
        }
        out[n++] = l[0]; out[n++] = l[1]; out[n++] = l[2];
    }
    return n < avail ? n : avail;
}
static void lanes_record(const uint8_t *f)
{
    const uint32_t nslots = le16(f + 8), avail = le32(f + 12), idx = le32(f + 16), nsamp = le32(f + 20), nw = le32(f + 24);
    static uint32_t pw[KL_MAXW + 16];
    const uint32_t *w;
    if (((uintptr_t) (f + 28) & 3) == 0) w = (const uint32_t *) (const void *) (f + 28);
    else { if (nw > KL_MAXW) { ks.bad_frames++; return; } memcpy(pw, f + 28, (size_t) nw * 4); w = pw; }
    static kl_rec_t r;
    if (kl_rec_init(&r, w, nw, nslots, nsamp, avail)) {
        kl_need(&r, 0, r.n);
        fr_feed(&fr_lanes, 1, idx, r.out, r.n);
    } else {
        if (nw > KL_MAXW) { ks.bad_frames++; return; }
        if (w != pw) { memcpy(pw, f + 28, (size_t) nw * 4); w = pw; }
        const size_t n = lanes_slow(w, nw, nslots, nsamp, avail, lw_buf, sizeof lw_buf / 4);
        fr_feed(&fr_lanes, 1, idx, lw_buf, n);
    }
}

/* ---- slice messages ---- */
static void slice_msg(const uint8_t *f)
{
    const uint32_t s = le32(f + 4), d = le32(f + 8), rel = le32(f + 12), status = le32(f + 16);
    const uint32_t R = le32(f + 20), lanes = le32(f + 28), bits = le32(f + 32);
    const double freq = led(f + 36);
    char msg[65]; memcpy(msg, f + 52, 64); msg[64] = 0;
    if (s == TIME_SLICE) {
        if (status == 2) say("kbridge: no time frames (%s): no capture times, nominal ADC clock", msg);
        return;
    }
    slot_t *sl = (int) s < opt.nslots ? &slots[s] : NULL;
    const int ours = sl && sl->sent;
    if (status == 2) {                                      /* refused */
        if (!ours) { if (s < 256) say("kbridge: slice %u refused: %s", s, msg); return; }
        if (strstr(msg, "no narrow-capable DDC") && sl->width < WIDE_MIN_HZ) {
            if (sl->wide) return;                           /* (a late second refusal of the narrow request) */
            say("slot %u: %s: asking for %.0f kHz instead", s, msg, WIDE_MIN_HZ / 1e3);
            sl->wide = 1; sl->sent = 0; sl->t_retry = 0;
            return;
        }
        say("slot %u: kbridge refused it: %s (again in 5 s)", s, msg);
        sl->sent = 0; sl->t_retry = now_s() + 5;
        st_state(sl, SM_ST_REFUSED); st_msg(sl, "%s", msg);
        return;
    }
    if (d >= 16) return;
    if (status == 1) {                                      /* deleted, or moved away from DDC d */
        if (ddc[d].slot == (int) s) ddc[d].slot = -1;
        if (sl && sl->ddc == (int) d) sl->ddc = -1;
        return;
    }
    if (!strcmp(msg, "current")) {                          /* a host slice from before we asked for anything */
        if (!ours && !opt.keep) {
            say("kbridge: deleting host slice %u (%.3f kHz) left from before", s, freq / 1e3);
            ko_request((int) s, 2, 0, 0, 0, 0, -1);
        }
        return;                                             /* (ours: our own request's reply follows) */
    }
    if (!ours) return;
    for (int j = 0; j < 16; j++) if (ddc[j].slot == (int) s && j != (int) d) ddc[j].slot = -1;
    ddc[d].slot = (int) s;
    sl->map_epoch = rel & 0xff; sl->map_cfg = ddc[d].cfg;
    sl->ddc = (int) d; sl->R = (int) R; sl->lanes = (int) lanes; sl->kbits = (int) bits; sl->freq_now = freq;
    st_state(sl, SM_ST_ACTIVE); st_msg(sl, "%s", msg);
    if (opt.debug || strcmp(msg, "changed"))
        say("slot %u: %s: %.3f kHz, R %u (%.1f kS/s), %u-bit, %s, DDC %u", s, msg, freq / 1e3, R,
            R ? tm.adc_hz / (2.0 * R) / 1e3 : 0, bits, lanes ? "lanes" : "SPI", d);
}
static void time_msg(const uint8_t *f)
{
    const double adc = led(f + 24);
    tm.src = (int) le32(f + 4);
    tm.map_ticks = le64(f + 8) & 0xffffffffffffull;
    tm.map_utc_ns = llround(led(f + 16) * 1e9);
    tm.c0 = lef(f + 36); tm.c1 = lef(f + 40);
    tm.seq = le32(f + 44);
    if (adc > 10e6 && adc < 140e6 && adc != tm.adc_hz) {          /* (any board: a FlyDog's ADC runs at 125 MHz) */
        tm.adc_hz = adc;
        for (int i = 0; i < opt.nslots; i++) {             /* the true input rates: the outputs stay exact */
            rs_t *r = &slots[i].rs;
            if (r->tab && slots[i].src_R) { r->fin = adc / (2.0 * slots[i].src_R); rs_step(r, r->fin / r->fout); }
        }
    }
    if (!tm.have) say("kbridge: time frames: %s, ADC clock %.3f Hz", tm.src == 2 ? "GPS" : tm.src == 1 ? "system clock" : "no map yet",
                      tm.adc_hz);
    tm.have = 1;
}

/* ---- the frame stream ---- */
static uint8_t *sb; static size_t sb_n, sb_cap;
static void resync(void)
{
    sb_n = 0; fr_reset(&fr_spi); fr_reset(&fr_lanes); ks.resyncs++; all_need_sync();
}
static int have_expect; static uint32_t expect;
static void frames(void)
{
    size_t o = 0;
    while (sb_n - o >= 4) {
        const uint8_t *f = sb + o;
        const size_t left = sb_n - o;
        const uint32_t magic = le32(f);
        size_t need;
        switch (magic) {
        case KOS1: need = KOS1_LEN; break;
        case KOT1: need = KOT1_LEN; break;
        case KWF1: if (left < 28) goto more; need = 28 + (size_t) le32(f + 24); break;
        case KOL2: if (left < 28) goto more; need = 28 + 4 * (size_t) le32(f + 24); break;
        case KOW2: if (left < 24) goto more; need = 24 + 4 * (size_t) le32(f + 20); break;
        default: ks.bad_frames++; resync(); have_expect = 0; return;
        }
        if (need > (8u << 20)) { ks.bad_frames++; resync(); have_expect = 0; return; }
        if (left < need) break;
        switch (magic) {
        case KOS1: slice_msg(f); break;
        case KOT1: time_msg(f); break;
        case KOW2: {
            const uint32_t idx = le32(f + 16), nw = le32(f + 20);
            if (((uintptr_t) (f + 24) & 3) == 0) fr_feed(&fr_spi, 0, idx, (const uint32_t *) (const void *) (f + 24), nw);
            else {
                static uint32_t tmp[1 << 16];
                for (uint32_t i = 0; i < nw; i += 1 << 16) {
                    const uint32_t k = nw - i < (1u << 16) ? nw - i : 1u << 16;
                    memcpy(tmp, f + 24 + 4 * (size_t) i, (size_t) k * 4);
                    fr_feed(&fr_spi, 0, idx + i, tmp, k);
                }
            }
            break;
        }
        case KOL2: lanes_record(f); break;
        default: break;                                     /* KWF1: the full-band waterfall (not ours) */
        }
        o += need;
    }
more:
    if (o) { memmove(sb, sb + o, sb_n - o); sb_n -= o; }
}
static void stream_bytes(const uint8_t *p, size_t n)
{
    if (sb_n + n > sb_cap) { sb_cap = (sb_n + n) * 2; sb = realloc(sb, sb_cap); if (!sb) { say("out of memory"); exit(1); } }
    memcpy(sb + sb_n, p, n); sb_n += n;
    frames();
}
/* datagrams in order: early ones wait in a window; a gap that stays is a loss (the stream restarts at the next frame
 * start, the DDCs at their next SYNC) */
#define WIN 64
#define DG_MAX 16384
static struct { int valid; uint32_t seq; uint16_t first, len; uint8_t d[DG_MAX]; } *pend;
static int pend_n;
static void apply(uint32_t seq, uint16_t first, const uint8_t *pl, size_t len)
{
    if (!have_expect) {
        if (first == 0xFFFF || first > len) return;
        sb_n = 0; have_expect = 1; expect = seq + 1;
        stream_bytes(pl + first, len - first);
        return;
    }
    expect = seq + 1;
    stream_bytes(pl, len);
}
static void datagram(const uint8_t *p, size_t n)
{
    if (n < 12 || le32(p) != KOD1) return;
    const uint32_t seq = le32(p + 4);
    const uint16_t first = le16(p + 8), len = le16(p + 10);
    if ((size_t) len + 12 > n || len > DG_MAX) return;
    ks.datagrams++;
    if (!have_expect) { apply(seq, first, p + 12, len); return; }
    const int32_t d = (int32_t) (seq - expect);
    if (d < 0) return;                                      /* late: already given up on */
    if (d > 0) {
        if (d < WIN && !pend[seq % WIN].valid) {
            pend[seq % WIN].valid = 1; pend[seq % WIN].seq = seq; pend[seq % WIN].first = first;
            pend[seq % WIN].len = len; memcpy(pend[seq % WIN].d, p + 12, len); pend_n++;
        }
        if (d >= WIN || pend_n > WIN / 2) {
            /* the missing datagram is lost: carry on from the ones that came after it, in order (restarting at
             * the first frame start; a further hole among them restarts again). Only the lost datagram and the rest
             * of the frame it cut are gone; the DDCs' SYNC groups place what follows exactly */
            ks.lost++;
            have_expect = 0; resync();
            for (int k = 0; k < WIN && pend_n; k++) {
                int best = -1;
                for (int i = 0; i < WIN; i++)
                    if (pend[i].valid && (best < 0 || (int32_t) (pend[i].seq - pend[best].seq) < 0)) best = i;
                if (best < 0) break;
                pend[best].valid = 0; pend_n--;
                if (have_expect && pend[best].seq != expect) { ks.lost++; have_expect = 0; resync(); }
                apply(pend[best].seq, pend[best].first, pend[best].d, pend[best].len);
            }
            for (int i = 0; i < WIN; i++) pend[i].valid = 0;
            pend_n = 0;
            if (d >= WIN) {                                 /* (this one was not in the window) */
                if (have_expect && seq != expect) { have_expect = 0; resync(); }
                apply(seq, first, p + 12, len);
            }
        }
        return;
    }
    apply(seq, first, p + 12, len);
    while (have_expect && pend_n && pend[expect % WIN].valid && pend[expect % WIN].seq == expect) {
        pend[expect % WIN].valid = 0; pend_n--;
        apply(expect, pend[expect % WIN].first, pend[expect % WIN].d, pend[expect % WIN].len);
    }
}

/* ---- consumers' requests -> kbridge ---- */
static int parse_options(const char *o, int *bits, int *route, int *gain, char *err, size_t errlen)
{
    *bits = opt.bits; *route = 0; *gain = -1;
    char b[SM_OPTIONS]; snprintf(b, sizeof b, "%s", o);
    for (char *save = NULL, *tok = strtok_r(b, " ,\t", &save); tok; tok = strtok_r(NULL, " ,\t", &save)) {
        char *eq = strchr(tok, '=');
        if (!eq) { snprintf(err, errlen, "option '%s': key=value expected", tok); return -1; }
        *eq = 0; const char *v = eq + 1;
        if (!strcmp(tok, "bits")) {
            *bits = atoi(v);
            if (*bits != 8 && *bits != 10 && *bits != 12 && *bits != 14 && *bits != 16) { snprintf(err, errlen, "bits=%s: 8, 10, 12, 14 or 16", v); return -1; }
        } else if (!strcmp(tok, "link")) {
            if (!strcmp(v, "auto")) *route = 0; else if (!strcmp(v, "spi")) *route = 1; else if (!strcmp(v, "lanes")) *route = 2;
            else { snprintf(err, errlen, "link=%s: auto, spi or lanes", v); return -1; }
        } else if (!strcmp(tok, "gain")) {
            *gain = atoi(v);
            if (*gain < 0 || *gain > 8) { snprintf(err, errlen, "gain=%s: 0..8", v); return -1; }
        } else { snprintf(err, errlen, "unknown option '%s'", tok); return -1; }
    }
    return 0;
}
static void slot_drop(slot_t *sl)                           /* no consumer (any more): the slice goes */
{
    if (sl->sent && ctl >= 0) ko_request((int) (sl - slots), 2, 0, 0, 0, 0, -1);
    sl->sent = 0; sl->have_req = 0; sl->wide = 0; sl->label_sent[0] = 0;
    slot_unmap(sl);
    memset(&sl->st, 0, sizeof sl->st); sl->st_dirty = 1;
}
static void slot_request(slot_t *sl, const sm_req_t *r)
{
    char err[SM_TEXT]; int bits, route, gain;
    const int i = (int) (sl - slots);
    double width = r->width_hz > 0 ? r->width_hz : 0.8 * r->samprate;
    if (parse_options(r->options, &bits, &route, &gain, err, sizeof err) < 0) goto bad;
    if (i >= KO_SLICES) { snprintf(err, sizeof err, "kbridge takes %d slices: slot %d has none", KO_SLICES, i); goto bad; }
    if (!(r->samprate >= 1000 && r->samprate <= 4e6)) { snprintf(err, sizeof err, "sample rate %.0f: 1 k..4 M", r->samprate); goto bad; }
    if (!(width > 0 && width <= 0.98 * r->samprate)) { snprintf(err, sizeof err, "width %.0f: under 0.98 x the rate", width); goto bad; }
    if (width > 1.48e6) { snprintf(err, sizeof err, "width %.0f: the Kiwi's widest is 1.48 MHz", width); goto bad; }
    if (!(r->freq_hz >= 0 && r->freq_hz <= 33.3e6)) { snprintf(err, sizeof err, "centre %.0f: 0..33.3 MHz", r->freq_hz); goto bad; }
    {
        const int restart = !sl->have_req || r->samprate != sl->fout || width != sl->width || bits != sl->bits;
        const int reslice = restart || route != sl->route || gain != sl->gain;
        sl->req = *r; sl->fout = r->samprate; sl->width = width; sl->bits = bits; sl->route = route; sl->gain = gain;
        if (restart) {
            if (sl->have_req) say("slot %d: a new rate or width: the stream starts again", i);
            sl->have_req = 1;
            slot_restart(sl);
            if (sl->rs.tab) { free(sl->rs.tab); sl->rs.tab = NULL; }       /* (designed again at the first marker) */
        }
        if (reslice) { sl->sent = 0; sl->wide = 0; sl->t_retry = 0; t_new_req = now_s(); }
        if (sl->st.state != SM_ST_ACTIVE) st_state(sl, SM_ST_WAITING);
        if (reslice || opt.debug)                           /* (retunes: only with --debug, radiod may make many) */
            say("slot %d: %s asks for %.3f kHz, %.0f S/s, %.0f Hz usable%s%s", i, r->label[0] ? r->label : "a consumer",
                r->freq_hz / 1e3, r->samprate, width, r->options[0] ? ", " : "", r->options);
        return;
    }
bad:
    say("slot %d: refused: %s", i, err);
    if (sl->sent) { ko_request(i, 2, 0, 0, 0, 0, -1); sl->sent = 0; }
    sl->have_req = 0; slot_unmap(sl);
    st_state(sl, SM_ST_REFUSED); st_msg(sl, "%s", err);
}
static void slot_ask(slot_t *sl, double t, int new_ok)      /* tell kbridge what the slot needs */
{
    const int i = (int) (sl - slots);
    if (!sl->have_req || ctl < 0 || udp < 0) return;
    if (!sl->sent) {
        if (t < sl->t_retry || !new_ok) return;
        double w = sl->width; if (sl->wide && w < WIDE_MIN_HZ) w = WIDE_MIN_HZ;
        ko_request(i, 1, sl->req.freq_hz, w, sl->bits, sl->route, sl->gain);
        sl->sent = 1; sl->sent_freq = sl->req.freq_hz; sl->t_req = t;
        if (sl->st.state != SM_ST_ACTIVE) { st_state(sl, SM_ST_WAITING); st_msg(sl, "asked kbridge"); }
    } else if (sl->req.freq_hz != sl->sent_freq && t - sl->t_req >= 0.02) {   /* a retune (at most 50 a second) */
        ko_request(i, 1, sl->req.freq_hz, 0, 0, sl->route, -1);
        sl->sent_freq = sl->req.freq_hz; sl->t_req = t;
    }
    char lb[72];
    snprintf(lb, sizeof lb, "kradio: %s", sl->req.label[0] ? sl->req.label : "a consumer");
    if (strcmp(lb, sl->label_sent)) { ko_label((uint32_t) i, lb); snprintf(sl->label_sent, sizeof sl->label_sent, "%s", lb); }
}
static void control(double t)
{
    int users = 0;
    for (int i = 0; i < opt.nslots; i++) {
        slot_t *sl = &slots[i];
        const uint32_t owner = SM_LOAD(&sl->sm->owner);
        if (!owner) {
            if (sl->owner) { say("slot %d: released", i); slot_drop(sl); sl->owner = 0; }
            if (sl->st_dirty) st_publish(sl);
            continue;
        }
        if (owner != sl->owner) {                           /* a new consumer */
            if (sl->owner) slot_drop(sl);
            sl->owner = owner; sl->beat = SM_LOAD(&sl->sm->beat); sl->t_beat = t; sl->have_req = 0;
            slot_restart(sl);
            st_state(sl, SM_ST_CLAIMED);
        }
        const uint32_t b = SM_LOAD(&sl->sm->beat);
        if (b != sl->beat) { sl->beat = b; sl->t_beat = t; }
        else if (t - sl->t_beat > SM_BEAT_TIMEOUT_MS / 1e3) {
            say("slot %d: its consumer stopped (no heartbeat): freed", i);
            uint32_t o = owner;
            __atomic_compare_exchange_n(&sl->sm->owner, &o, 0, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
            slot_drop(sl); sl->owner = 0;
            st_publish(sl);
            continue;
        }
        users++;
        sm_req_t r;
        if (sm_new_request(sl->sm, &sl->req_seen, &r) && r.token == owner) slot_request(sl, &r);
        slot_ask(sl, t, 0);                                 /* (retunes and labels: at once) */
        if (sl->st_dirty || t - sl->t_st >= 1) { st_publish(sl); sl->t_st = t; }
    }
    /* New slices, once requests have settled, in the order kbridge's greedy allocator packs best: the narrow ones
     * first (only DDCs 0..3 take them, and a wide slice may take one of those too), then the widest first (each goes
     * on the emptier link: largest first is close to the best packing of the two links' budgets). Consumers started
     * together (radiods at boot) get the layout as if asked for at once; a later one gets first fit. */
    if (t - t_new_req >= SETTLE_S) {
        int order[KO_SLICES], n = 0;
        for (int i = 0; i < opt.nslots; i++)
            if (slots[i].have_req && !slots[i].sent && t >= slots[i].t_retry) order[n++] = i;
        for (int a = 1; a < n; a++)                         /* (insertion sort: at most 15) */
            for (int b = a; b > 0; b--) {
                const slot_t *x = &slots[order[b - 1]], *y = &slots[order[b]];
                const int xn = x->width < WIDE_MIN_HZ && !x->wide, yn = y->width < WIDE_MIN_HZ && !y->wide;
                if (xn > yn || (xn == yn && x->width >= y->width)) break;
                const int tmp = order[b]; order[b] = order[b - 1]; order[b - 1] = tmp;
            }
        for (int k = 0; k < n; k++) slot_ask(&slots[order[k]], t, 1);
    }
    static int users_said = -1;
    if (ctl >= 0 && users != users_said) {
        char b[72]; snprintf(b, sizeof b, "kradio: %d stream%s", users, users == 1 ? "" : "s");
        ko_label(0xffffffffu, b); users_said = users;
    }
    if (ctl < 0) users_said = -1;
}

/* ---- the connection ---- */
enum { C_IDLE, C_CONNECTING, C_PREAMBLE, C_RUNNING };
static int cstate = C_IDLE;
static double t_cstate, t_hello, t_data;
static uint8_t pre[KOC2_LEN]; static size_t pre_n;
static struct sockaddr_storage kaddr; static socklen_t kaddr_len;
static int got_data;
static void disconnect(const char *why)
{
    if (ctl >= 0) { close(ctl); ctl = -1; }
    if (udp >= 0) { close(udp); udp = -1; }
    if (cstate == C_RUNNING) say("kbridge: %s", why);
    cstate = C_IDLE; t_cstate = now_s();
    have_expect = 0; resync();
    fr_spi.grid = fr_lanes.grid = -1;                       /* (the next session's index is shifted afresh) */
    for (int d = 0; d < 16; d++) { ddc[d].known = 0; ddc[d].slot = -1; }
    for (int i = 0; i < opt.nslots; i++) {
        slot_t *sl = &slots[i];
        sl->sent = 0; sl->wide = 0; sl->ddc = -1; sl->label_sent[0] = 0; sl->t_retry = 0;
        if (sl->have_req) { st_state(sl, SM_ST_WAITING); st_msg(sl, "kbridge: %s", why); }
    }
}
static void start_connect(void)
{
    char host[256], port[16];
    snprintf(host, sizeof host, "%s", opt.kiwi); snprintf(port, sizeof port, "%d", opt.port);
    struct addrinfo hints = { .ai_family = AF_UNSPEC, .ai_socktype = SOCK_STREAM }, *ai;
    t_cstate = now_s();
    if (getaddrinfo(host, port, &hints, &ai)) { say("kbridge: can't resolve %s", host); return; }
    ctl = socket(ai->ai_family, SOCK_STREAM, 0);
    if (ctl < 0) { freeaddrinfo(ai); return; }
    fcntl(ctl, F_SETFL, O_NONBLOCK);
    int one = 1; setsockopt(ctl, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
#ifdef SO_NOSIGPIPE
    setsockopt(ctl, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof one);
#endif
    memcpy(&kaddr, ai->ai_addr, ai->ai_addrlen); kaddr_len = ai->ai_addrlen;
    const int r = connect(ctl, ai->ai_addr, ai->ai_addrlen);
    freeaddrinfo(ai);
    if (r < 0 && errno != EINPROGRESS) { close(ctl); ctl = -1; return; }
    cstate = C_CONNECTING;
}
static void connected(void)                                 /* TCP up: the hello, then wait for the preamble */
{
    static const char hello[] = "KIWI-OFFLOAD-WBU\n";
    if (send(ctl, hello, sizeof hello - 1, MSG_NOSIGNAL) != (ssize_t) (sizeof hello - 1)) { disconnect("hello failed"); return; }
    cstate = C_PREAMBLE; pre_n = 0; t_cstate = now_s();
}
static void running(void)                                   /* preamble in: open the data path */
{
    if (le32(pre) != KOC2 || !((le32(pre + 4) >> 16) & 1)) {
        say("kbridge: not a packed-mode kbridge (magic %08x, nch %08x)", le32(pre), le32(pre + 4));
        disconnect("wrong kind"); return;
    }
    udp = socket(kaddr.ss_family, SOCK_DGRAM, 0);
    if (udp < 0) { disconnect("no UDP socket"); return; }
    int rb = 32 << 20;
#ifdef SO_RCVBUFFORCE
    if (setsockopt(udp, SOL_SOCKET, SO_RCVBUFFORCE, &rb, sizeof rb) < 0)
#endif
        setsockopt(udp, SOL_SOCKET, SO_RCVBUF, &rb, sizeof rb);
    socklen_t rl = sizeof rb;
    if (!getsockopt(udp, SOL_SOCKET, SO_RCVBUF, &rb, &rl) && rb < (4 << 20))
        say("kbridge: UDP receive buffer only %d kB (raise net.core.rmem_max, or run with CAP_NET_ADMIN)", rb >> 10);
    fcntl(udp, F_SETFL, O_NONBLOCK);
    struct sockaddr_storage any; memset(&any, 0, sizeof any); any.ss_family = kaddr.ss_family;
    bind(udp, (struct sockaddr *) &any, kaddr.ss_family == AF_INET6 ? sizeof(struct sockaddr_in6) : sizeof(struct sockaddr_in));
    cstate = C_RUNNING; got_data = 0; t_hello = 0; t_data = now_s();
    say("kbridge: connected to %s:%d (%u standing host slice%s)", opt.kiwi, opt.port, le32(pre + 4) & 0xffff,
        (le32(pre + 4) & 0xffff) == 1 ? "" : "s");
    ko_request((int) TIME_SLICE, 9, -1, 1, 0, 0, -1);      /* time frames: the ADC clock and capture times */
}

/* ---- receiving ---- */
#define BATCH 64
static uint8_t *rxbuf;
static void receive(void)
{
#ifdef __linux__
    static struct mmsghdr m[BATCH]; static struct iovec v[BATCH]; static int init;
    if (!init) {                                            /* (recvmmsg changes only msg_len: set up once) */
        for (int i = 0; i < BATCH; i++) {
            v[i].iov_base = rxbuf + (size_t) i * DG_MAX; v[i].iov_len = DG_MAX;
            m[i].msg_hdr.msg_iov = &v[i]; m[i].msg_hdr.msg_iovlen = 1;
        }
        init = 1;
    }
    for (int round = 0; round < 16; round++) {
        const int n = recvmmsg(udp, m, BATCH, MSG_DONTWAIT, NULL);
        if (n <= 0) return;
        for (int i = 0; i < n; i++) datagram(rxbuf + (size_t) i * DG_MAX, m[i].msg_len);
        got_data = 1; t_data = now_s();
        if (n < BATCH) return;
    }
#else
    for (int i = 0; i < 16 * BATCH; i++) {
        const ssize_t n = recv(udp, rxbuf, DG_MAX, MSG_DONTWAIT);
        if (n <= 0) return;
        datagram(rxbuf, (size_t) n);
        got_data = 1; t_data = now_s();
    }
#endif
}

static void usage(void)
{
    fprintf(stderr,
        "usage: kradio --kiwi HOST[:PORT] [options]\n"
        "  --kiwi HOST[:PORT]  the Kiwi running kbridge (port 9073)\n"
        "  --shm NAME          the shared-memory object consumers attach to (default /kradio)\n"
        "  --slots N           slots, 1..%d (default %d)\n"
        "  --ring N            samples per slot ring, a power of two (default 1048576: 8 MiB)\n"
        "  --bits N            default mantissa bits on the Kiwi's links, 8/10/12/14/16 (default 12)\n"
        "  --keep-slices       leave kbridge's host slices from before alone (default: delete them)\n"
        "  --debug             log markers, refusals and resampler designs\n", KO_SLICES, KO_SLICES);
    exit(2);
}

int main(int argc, char **argv)
{
    setvbuf(stdout, NULL, _IOLBF, 0);
    for (int i = 1; i < argc; i++) {
        const char *a = argv[i];
        const char *v = i + 1 < argc ? argv[i + 1] : NULL;
        if (!strcmp(a, "--kiwi") && v) { opt.kiwi = v; i++; }
        else if (!strcmp(a, "--shm") && v) { opt.shm = v; i++; }
        else if (!strcmp(a, "--slots") && v) { opt.nslots = atoi(v); i++; }
        else if (!strcmp(a, "--ring") && v) { opt.ring = (uint32_t) strtoul(v, NULL, 0); i++; }
        else if (!strcmp(a, "--bits") && v) { opt.bits = atoi(v); i++; }
        else if (!strcmp(a, "--keep-slices")) opt.keep = 1;
        else if (!strcmp(a, "--debug")) opt.debug = 1;
        else usage();
    }
    if (!opt.kiwi || opt.nslots < 1 || opt.nslots > KO_SLICES || opt.ring < 4096 || (opt.ring & (opt.ring - 1)) ||
        (opt.bits != 8 && opt.bits != 10 && opt.bits != 12 && opt.bits != 14 && opt.bits != 16)) usage();
    static char host[256];
    snprintf(host, sizeof host, "%s", opt.kiwi);
    char *colon = strrchr(host, ':');
    if (colon && !strchr(host, ']') && strchr(host, ':') == colon) { *colon = 0; opt.port = atoi(colon + 1); }
    if (host[0] == '[') { memmove(host, host + 1, strlen(host)); char *e = strchr(host, ']'); if (e) { if (e[1] == ':') opt.port = atoi(e + 2); *e = 0; } }
    opt.kiwi = host;

    signal(SIGPIPE, SIG_IGN); signal(SIGINT, on_signal); signal(SIGTERM, on_signal);
    char err[160], who[SM_TEXT];
    snprintf(who, sizeof who, "kradio: KiwiSDR %s", opt.kiwi);
    sm_hdr_t *h = sm_create(opt.shm, (uint32_t) opt.nslots, opt.ring, who, err, sizeof err);
    if (!h) { say("%s", err); return 1; }
    ring_mask = h->ring - 1;
    slots = calloc((size_t) opt.nslots, sizeof *slots);
    pend = calloc(WIN, sizeof *pend);
    rxbuf = malloc((size_t) BATCH * DG_MAX);
    if (!slots || !pend || !rxbuf) { say("out of memory"); return 1; }
    for (int i = 0; i < opt.nslots; i++) {
        slot_t *sl = &slots[i];
        sl->sm = sm_slot(h, (unsigned) i); sl->ring = sm_ring(h, (unsigned) i);
        sl->wr = sl->wr_pub = SM_LOAD(&sl->sm->wr);
        sl->ddc = -1; sl->src_ddc = -1; sl->src_cfg = -1;
        sl->req_seen = 0;
    }
    for (int d = 0; d < 16; d++) ddc[d].slot = -1;
    say("kradio: %s, %d slots of %u samples (%.1f MiB), %s resampler", opt.shm, opt.nslots, h->ring, h->size / 1048576.0,
        rs_pick());

    double t_ctl = 0, t_beat = 0, t_log = now_s();
    const int nap_us = getenv("KRADIO_NAP_US") ? atoi(getenv("KRADIO_NAP_US")) : 2000;
    unsigned long long last_dg = 0;
    while (!stop) {
        double t = now_s();
        if (cstate == C_IDLE && t - t_cstate >= 2) start_connect();
        struct pollfd pf[2]; int np = 0, iu = -1, ic = -1;
        if (udp >= 0) { iu = np; pf[np++] = (struct pollfd) { udp, POLLIN, 0 }; }
        if (ctl >= 0) { ic = np; pf[np++] = (struct pollfd) { ctl, cstate == C_CONNECTING ? POLLOUT : POLLIN, 0 }; }
        poll(pf, (nfds_t) np, 10);
        t = now_s();
        if (iu >= 0 && (pf[iu].revents & POLLIN)) {
            receive(); flush_slots(t);
            if (nap_us > 0) usleep((useconds_t) nap_us);       /* (datagrams gather: one wake-up takes many) */
        }
        if (ic >= 0 && pf[ic].revents) {
            if (cstate == C_CONNECTING) {
                int e = 0; socklen_t el = sizeof e;
                getsockopt(ctl, SOL_SOCKET, SO_ERROR, &e, &el);
                if (e) { say("kbridge: can't connect to %s:%d: %s", opt.kiwi, opt.port, strerror(e)); disconnect("connect failed"); }
                else connected();
            } else if (cstate == C_PREAMBLE) {
                const ssize_t r = recv(ctl, pre + pre_n, sizeof pre - pre_n, 0);
                if (r <= 0) { say("kbridge: no config preamble (another host client attached?)"); disconnect("no preamble"); }
                else if ((pre_n += (size_t) r) == sizeof pre) running();
            } else {
                uint8_t junk[512];
                const ssize_t r = recv(ctl, junk, sizeof junk, MSG_DONTWAIT);
                if (r == 0 || (r < 0 && errno != EAGAIN && errno != EWOULDBLOCK)) disconnect("the connection closed");
            }
        }
        if (cstate == C_CONNECTING && t - t_cstate > 5) { say("kbridge: connecting to %s:%d timed out", opt.kiwi, opt.port); disconnect("timeout"); }
        if (cstate == C_PREAMBLE && t - t_cstate > 5) { say("kbridge: no config preamble (another host client attached?)"); disconnect("no preamble"); }
        if (cstate == C_RUNNING) {
            if (!got_data && t - t_hello >= 0.5) { sendto(udp, "KIWI-OFFLOAD-UDP", 16, 0, (struct sockaddr *) &kaddr, kaddr_len); t_hello = t; }
            if (t - t_data > 5) disconnect("no data for 5 s: reconnecting");
        }
        if (t - t_ctl >= 0.01) { t_ctl = t; flush_slots(t); control(t); }
        if (t - t_beat >= 0.1) { t_beat = t; SM_STORE(&h->heartbeat, h->heartbeat + 1); }
        if (t - t_log >= 60) {
            t_log = t;
            if (ks.lost || ks.realigns || ks.bad_frames || ks.unlocks || ks.bad_groups || opt.debug)
                say("kbridge: %llu datagrams (%llu/s), %llu lost, %llu resyncs, %llu realigns, %llu bad frames, %llu wrong-link groups, "
                    "%llu bad groups, %llu unlocks, %llu ambiguous",
                    ks.datagrams, (ks.datagrams - last_dg) / 60, ks.lost, ks.resyncs, ks.realigns, ks.bad_frames, ks.wrong_path,
                    ks.bad_groups, ks.unlocks, ks.ambiguous);
            last_dg = ks.datagrams;
        }
    }
    say("kradio: stopping");
    disconnect("stopping");
    for (int i = 0; i < opt.nslots; i++) if (slots[i].have_req) { st_state(&slots[i], SM_ST_WAITING); st_msg(&slots[i], "kradio stopped"); st_publish(&slots[i]); }
    return 0;
}
