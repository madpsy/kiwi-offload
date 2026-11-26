// web888.c: a ka9q-radio (radiod) front end driver for the Web-888 running kiwi-offload, in its whole-band mode.
//
// The Web-888's FPGA halves its 16-bit ADC's 129.6 MS/s with a filter and sends the result over UDP: 64.8 MS/s, real (an
// RX888's rate: its FFT plans fit), 14 bits with an exponent per block, 0 to 32.4 MHz or 32.4 to 64.8 MHz, in 'HLW1' blocks (the Hermes-Lite 2
// gateware's format, hermeslite2 gateware/PROTOCOL.md) numbered in samples. That is what radiod wants from an HF front
// end, so this driver only moves the samples into radiod's input filter and fills lost blocks with zeros, so that sample
// timing never slips. The web UI on the Web-888 goes on meanwhile. (For a few bands over a slower network: kiwi.c.)
//
//   [global]
//   hardware = web888
//   [web888]
//   device = web888
//   address = web-888.local      # kbridge's host
//   half = low                   # low: 0-32.4 MHz (flat to 31.3); high: 32.4-64.8 MHz (6 m)
//
// 930 Mbit/s: a gigabit path with nothing else on it. Built as web888.so like kiwi.so: radiod/build.sh.
//
// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef _GNU_SOURCE
#define _GNU_SOURCE 1
#endif
#include <arpa/inet.h>
#include <assert.h>
#include <errno.h>
#include <inttypes.h>
#include <iniparser/iniparser.h>
#include <math.h>
#include <netdb.h>
#include <netinet/in.h>
#include <poll.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include "config.h"
#include "misc.h"
#include "radio.h"
#include "sched.h"
#if __has_include("defaults.h")
#include "defaults.h"
#define W_PRIO (DEFAULT_PRIO)
#else
#define W_PRIO (default_prio())
#endif

// UberSDR's capture-time anchor: used when this radiod has it
#pragma weak capture_note
void capture_note(struct frontend *frontend, int64_t arrival_ns, uint64_t samples_end, bool discontinuity);

#define FS_NOM (W.nom / 2)                              /* 64.8 MS/s */
#define RANGE (W.high ? W.nom > 125e6 ? "32.4-64.8 MHz" : "30.72-61.44 MHz" : W.nom > 125e6 ? "0-32.4 MHz" : "0-30.72 MHz")
#define BLOCK 816                                       /* samples in a datagram */
#define WORDS 357
#define DGRAM (36 + 4 * WORDS)
#define SLOTS 32768                                     /* 0.43 s of datagrams */
#define BATCH 128                                       /* datagrams a read, at most */
#define COLLECT_US 300                                  /* between reads: ~24 datagrams arrive */

static char const *Web888_keys[] = { "address", "description", "device", "gaincal", "half", "latency", "library", "port", "rcvbuf", "samprate", NULL };

static struct {
    struct frontend *fe;
    char host[256]; int port, high;
    int udp; _Atomic int tcp;
    double nom, adc, adc_said, latency; float scale;       /* adc: the ADC clock radiod tunes with */
    _Atomic int run; pthread_t rx, proc, ctl;
    uint8_t *ring; uint16_t *len; int64_t *ns; _Atomic uint64_t head, tail;
    _Atomic uint64_t full, gaps, lost, bad, dg, restarts; _Atomic int64_t last_ns;
    /* the processing thread's */
    uint64_t next; int have, cut; int64_t t_last; uint16_t clips; int have_clips; double dc;
    _Atomic unsigned peak;
} W;
#define say(f, ...) fprintf(stderr, "web888: " f "\n", ##__VA_ARGS__)

static int64_t now_ns(clockid_t c) { struct timespec t; clock_gettime(c, &t); return t.tv_sec * 1000000000LL + t.tv_nsec; }
static uint32_t le32(const uint8_t *p) { return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t) p[3] << 24; }

/* ---- samples */
static void zeros(uint64_t n)
{
    while (n > 0) {
        const int k = n > 65536 ? 65536 : (int) n;
        memset(W.fe->in.input_write_pointer.r, 0, (size_t) k * sizeof(float));
        write_rfilter(&W.fe->in, NULL, k); W.fe->samples += k; n -= (uint64_t) k;
    }
}
static void block(const uint8_t *d, int n, int64_t ns)
{
    if (n < 16 || memcmp(d, "KOD1", 4)) { atomic_fetch_add(&W.bad, 1); return; }
    if (memcmp(d + 12, "HLW1", 4)) return;              /* (kbridge's own: replies, waterfall rows) */
    const unsigned fl = d[27];
    if (n != DGRAM || d[26] != 14 || le32(d + 32) != WORDS || (fl & 0xe3) != (0x22u | (W.high ? 0x40u : 0))) {
        const uint64_t c = atomic_fetch_add(&W.bad, 1); if (c < 5) say("unexpected block: %d bytes, %d bits, flags %02x", n, d[26], fl);
        return;
    }
    const uint64_t t = le32(d + 20) | (uint64_t) (d[24] | d[25] << 8) << 32; const uint32_t num = le32(d + 28);
    bool jump = false;
    if (!W.have || (W.cut && num < 100000)) {           /* the first, or the stream started again: the time in between */
        if (W.have) { double s = (ns - W.t_last) * 1e-9; if (s > 0 && s < 20) zeros((uint64_t) llround(s * FS_NOM / BLOCK) * BLOCK - BLOCK); }
        W.have = 1; W.cut = 0; W.have_clips = 0; jump = true;
    } else {
        const int64_t miss = (int64_t) ((t - W.next) << 16) >> 16;
        if (miss < 0) { atomic_fetch_add(&W.bad, 1); if (miss < -(int64_t) FS_NOM) W.cut = 1; return; }     /* (late, or a restart) */
        if (miss > (int64_t) FS_NOM * 5) { atomic_fetch_add(&W.bad, 1); return; }
        if (miss) { atomic_fetch_add(&W.gaps, 1); atomic_fetch_add(&W.lost, (uint64_t) miss); zeros((uint64_t) miss); }
    }
    W.next = t + BLOCK; W.t_last = ns;
    /* 14-bit samples, the first bits first in each 32-bit word: 16 in seven words */
    const float k = W.scale * (float) (1 << (fl >> 2 & 7)), dc = (float) W.dc;
    float * restrict o = W.fe->in.input_write_pointer.r; const uint8_t *p = d + 36; double e = 0, sum = 0;
    for (int g = 0; g < BLOCK / 16; g++, p += 28, o += 16) {
        const uint64_t a = (uint64_t) le32(p) << 32 | le32(p + 4), b = (uint64_t) le32(p + 8) << 32 | le32(p + 12), c = (uint64_t) le32(p + 16) << 32 | le32(p + 20);
        const uint64_t x = le32(p + 24); int32_t s[16]; float es = 0, ss = 0;
#define S14(v, sh) ((int32_t) ((uint32_t) ((v) >> (sh)) << 18) >> 18)
        s[0] = S14(a, 50); s[1] = S14(a, 36); s[2] = S14(a, 22); s[3] = S14(a, 8); s[4] = S14(a << 6 | b >> 58, 0);
        s[5] = S14(b, 44); s[6] = S14(b, 30); s[7] = S14(b, 16); s[8] = S14(b, 2); s[9] = S14(b << 12 | c >> 52, 0);
        s[10] = S14(c, 38); s[11] = S14(c, 24); s[12] = S14(c, 10); s[13] = S14(c << 4 | x >> 28, 0); s[14] = S14(x, 14); s[15] = S14(x, 0);
        for (int i = 0; i < 16; i++) { const float v = (float) s[i] * k; ss += v; o[i] = v - dc; es += (v - dc) * (v - dc); }
        e += es; sum += ss;
    }
    W.dc += (sum / BLOCK - W.dc) / 1024;                /* (the ADC's offset, out of 0 Hz: ~14 ms) */
    const uint32_t st = le32(d + 16); const unsigned pk = st & 2047;
    const uint16_t cl = (uint16_t) (st >> 16), dcl = W.have_clips ? (uint16_t) (cl - W.clips) : 0; W.clips = cl; W.have_clips = 1;
    if (dcl) { W.fe->overranges += dcl; W.fe->samp_since_over = 0; } else W.fe->samp_since_over += BLOCK;
    if (pk > atomic_load_explicit(&W.peak, memory_order_relaxed)) atomic_store(&W.peak, pk);
    const double pw = e / BLOCK / ((double) W.scale * W.scale * 16);        /* 16-bit units */
    W.fe->if_power += (float) ((1 - exp(-BLOCK / FS_NOM / 0.1)) * (pw - W.fe->if_power));
    W.fe->samples += BLOCK;
    write_rfilter(&W.fe->in, NULL, BLOCK);
    if (capture_note != NULL) capture_note(W.fe, ns - (int64_t) (W.latency * 1e9), W.fe->samples, jump);
}

/* ---- threads */
static void *rx_thread(void *arg)
{
    (void) arg; pthread_setname("web888_rx"); realtime(2 + W_PRIO);
    static struct mmsghdr m[BATCH]; static struct iovec v[BATCH]; static char cb[BATCH][64]; static uint8_t junk[2048];
    while (W.run) {
        const uint64_t h = W.head, room = SLOTS - (h - atomic_load_explicit(&W.tail, memory_order_acquire)); const int n = room > BATCH ? BATCH : (int) room;
        for (int i = 0; i < (n ? n : 1); i++) {
            v[i] = (struct iovec) { n ? W.ring + ((h + (uint64_t) i) % SLOTS) * 1536 : junk, 1536 };
            m[i].msg_hdr = (struct msghdr) { .msg_iov = &v[i], .msg_iovlen = 1, .msg_control = cb[i], .msg_controllen = sizeof cb[i] };
        }
        const int g = recvmmsg(W.udp, m, n ? (unsigned) n : 1, MSG_WAITFORONE, NULL);
        if (g <= 0) continue;
        if (!n) { atomic_fetch_add(&W.full, 1); continue; }
        const int64_t t = now_ns(CLOCK_REALTIME);
        for (int i = 0; i < g; i++) {
            int64_t a = t;
            for (struct cmsghdr *c = CMSG_FIRSTHDR(&m[i].msg_hdr); c; c = CMSG_NXTHDR(&m[i].msg_hdr, c))
                if (c->cmsg_level == SOL_SOCKET && c->cmsg_type == SCM_TIMESTAMPNS) { struct timespec ts; memcpy(&ts, CMSG_DATA(c), sizeof ts); a = ts.tv_sec * 1000000000LL + ts.tv_nsec; }
            W.len[(h + (uint64_t) i) % SLOTS] = (uint16_t) m[i].msg_len; W.ns[(h + (uint64_t) i) % SLOTS] = a;
        }
        atomic_store_explicit(&W.head, h + (uint64_t) g, memory_order_release);
        W.last_ns = now_ns(CLOCK_MONOTONIC);
        /* Let some datagrams collect: without this it woke for every 3, 26,000 times a second, and took half as much CPU again
           (Raspberry Pi 5). The kernel stamps each as it arrives, so their times stay right. After a full read, straight on. */
        if (g < BATCH) usleep(COLLECT_US);
    }
    return NULL;
}
static void *proc_thread(void *arg)
{
    (void) arg; pthread_setname("proc_web888"); realtime(2 + W_PRIO); stick_core();
    while (W.run) {
        const uint64_t t = W.tail, h = atomic_load_explicit(&W.head, memory_order_acquire);
        if (t == h) { usleep(300); continue; }
        for (uint64_t i = t; i != h; i++) block(W.ring + (i % SLOTS) * 1536, W.len[i % SLOTS], W.ns[i % SLOTS]);
        atomic_fetch_add(&W.dg, h - t); atomic_store_explicit(&W.tail, h, memory_order_release);
    }
    return NULL;
}

/* ---- kbridge */
static int resolve(struct sockaddr_in *a)
{
    struct addrinfo hint = { .ai_family = AF_INET, .ai_socktype = SOCK_STREAM }, *r = NULL;
    if (getaddrinfo(W.host, NULL, &hint, &r) || !r) return -1;
    memcpy(a, r->ai_addr, sizeof *a); a->sin_port = htons((uint16_t) W.port); freeaddrinfo(r); return 0;
}
static int dial(const struct sockaddr_in *a, const char *hello)
{
    int s = socket(AF_INET, SOCK_STREAM, 0); struct timeval tv = { 4, 0 };
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv); setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv);
    if (connect(s, (const struct sockaddr *) a, sizeof *a) || send(s, hello, 17, MSG_NOSIGNAL) != 17) { close(s); return -1; }
    return s;
}
static int info(char *js, size_t n)                     /* the probe: what this kbridge is, one line of JSON */
{
    struct sockaddr_in a; size_t k = 0; ssize_t r;
    if (resolve(&a)) return -1;
    int s = dial(&a, "KIWI-OFFLOAD-INF\n"); if (s < 0) return -1;
    while (k + 1 < n && (r = recv(s, js + k, n - 1 - k, 0)) > 0) k += (size_t) r;
    close(s); js[k] = 0; return k > 10 ? 0 : -1;
}
/* The ADC clock kbridge has measured (0: none yet). radiod works out every channel's tuning from the front end's sample
 * rate at each block, so changing that here is all it takes to follow the clock */
static double clock_of(const char *js)
{
    const char *p = strstr(js, "\"adc_hz\":"); const double v = p ? atof(p + 9) : 0;
    return !strstr(js, "\"time_source\":\"none\"") && fabs(v / W.nom - 1) < 100e-6 ? v : 0;
}
/* the board's nominal clock: 129.6 MHz, or 122.88 with an older kbridge (0: it doesn't say) */
static double nominal_of(const char *js)
{
    const char *p = strstr(js, "\"adc_hz\":"); const double v = p ? atof(p + 9) : 0;
    return fabs(v / 129.6e6 - 1) < 1e-3 ? 129.6e6 : fabs(v / 122.88e6 - 1) < 1e-3 ? 122.88e6 : 0;
}
/* the board's attenuator and ADC gain, so that radiod's levels stay those at the socket when they change */
static void front_set(const char *js)
{
    const char *a = strstr(js, "\"attenuator_db\":"), *g = strstr(js, "\"adc_gain_db\":"); if (!a) return;
    const float at = (float) atof(a + 16), ga = g ? (float) atof(g + 14) : 0;
    if (!(at >= 0 && at <= 40 && ga >= 0 && ga <= 10) || (at == W.fe->rf_atten && ga == W.fe->rf_gain)) return;
    pthread_mutex_lock(&W.fe->status_mutex);
    W.fe->rf_atten = at; W.fe->rf_gain = ga; W.scale = (float) scale_AD(W.fe) / 4;
    pthread_mutex_unlock(&W.fe->status_mutex);
    if (Verbose) say("attenuator %.1f dB, ADC gain %.1f dB: levels corrected", at, ga);
}
static void clock_set(double adc)
{
    if (!(adc > 0) || fabs(adc / W.adc - 1) < 0.002e-6) return;
    pthread_mutex_lock(&W.fe->status_mutex);
    W.adc = adc; W.fe->samprate = adc / 2; if (W.high) W.fe->frequency = adc / 4;
    pthread_mutex_unlock(&W.fe->status_mutex);
    if (fabs(adc / W.adc_said - 1) > 0.05e-6) { W.adc_said = adc; say("ADC clock %+.3f ppm (measured by kbridge)", (adc / W.nom - 1) * 1e6); }
}
static int attach(void)
{
    struct sockaddr_in a; char pre[264];
    if (resolve(&a)) return -1;
    int s = dial(&a, "KIWI-OFFLOAD-WBU\n"); if (s < 0) return -1;
    if (recv(s, pre, sizeof pre, MSG_WAITALL) != sizeof pre) { close(s); return -1; }     /* (another host is attached) */
    for (int i = 0; i < 5; i++) { sendto(W.udp, "KIWI-OFFLOAD-UDP", 16, 0, (struct sockaddr *) &a, sizeof a); usleep(30000); }
    struct __attribute__((packed)) { uint32_t m, slice, op, gain, route, bits; double f, w; } q = { 0x31514f4b, 0, 66, (uint32_t) W.high, 0, 14, 0, 14 };
    struct __attribute__((packed)) { uint32_t m, slice; char t[72]; } l = { 0x314c4f4b, 0xffffffffu, "radiod (whole band)" };
    if (send(s, &q, sizeof q, MSG_NOSIGNAL) != sizeof q || send(s, &l, sizeof l, MSG_NOSIGNAL) != sizeof l) { close(s); return -1; }
    return s;
}
static void *ctl_thread(void *arg)
{
    (void) arg; pthread_setname("web888_ctl");
    int wait = 1, sec = 0, slices = 0; uint64_t g0 = 0, l0 = 0, b0 = 0, f0 = 0, d0 = 0;
    while (W.run) {
        if (W.tcp < 0) {
            char js[4096];                              /* switched to slices: don't take the one host connection meanwhile */
            if (!info(js, sizeof js)) {
                if (strstr(js, "\"whole_band\":\"no\"")) {
                    if (slices != 1) say("%s is in slices mode, which has no whole band: waiting for mode = wideband", W.host);
                    slices = 1; W.cut = 1; for (int i = 0; i < 3 && W.run; i++) sleep(1);
                    continue;
                }
                const double nom = nominal_of(js);
                if (nom > 0 && nom != W.nom) {          /* (radiod's FFT was sized for the other rate) */
                    if (slices != 2) say("%s sends %.2f MS/s now, and radiod started with %.2f: restart radiod", W.host, nom / 2e6, FS_NOM / 1e6);
                    slices = 2; W.cut = 1; for (int i = 0; i < 3 && W.run; i++) sleep(1);
                    continue;
                }
                slices = 0; clock_set(clock_of(js)); front_set(js);
            }
            const int s = attach();
            if (s < 0) { if (wait == 1) say("kbridge at %s:%d does not answer, or has another host: retrying", W.host, W.port); for (int i = 0; i < wait && W.run; i++) sleep(1); if (wait < 10) wait++; continue; }
            W.last_ns = now_ns(CLOCK_MONOTONIC); W.tcp = s; wait = 1; atomic_fetch_add(&W.restarts, 1);
            say("connected to kbridge at %s:%d: %s", W.host, W.port, RANGE);
        }
        struct pollfd p = { W.tcp, POLLIN, 0 }; char b[256];
        const int r = poll(&p, 1, 1000);
        const bool gone = r > 0 && recv(W.tcp, b, sizeof b, MSG_DONTWAIT) <= 0, quiet = now_ns(CLOCK_MONOTONIC) - W.last_ns > 3000000000LL;
        if (gone || quiet) { say("%s: reconnecting", gone ? "kbridge closed the connection" : "no data for 3 s"); close(W.tcp); W.tcp = -1; W.cut = 1; sleep(1); continue; }
        if (++sec % 5 == 2) { char js[4096]; if (!info(js, sizeof js)) { clock_set(clock_of(js)); front_set(js); } }
        if (sec % 60 == 0) {
            const uint64_t g = W.gaps, l = W.lost, bd = W.bad, f = W.full, d = W.dg; const unsigned pk = atomic_exchange(&W.peak, 0);
            if (Verbose || g != g0 || bd != b0 || f != f0)
                say("%.0f datagrams/s, %" PRIu64 " gaps (%.3f ms lost), %" PRIu64 " bad, %" PRIu64 " times the ring was full; ADC peak %.1f dBFS",
                    (d - d0) / 60.0, g - g0, (l - l0) / FS_NOM * 1e3, bd - b0, f - f0, 20 * log10((pk + 0.5) / 2048));
            g0 = g; l0 = l; b0 = bd; f0 = f; d0 = d;
        }
    }
    if (W.tcp >= 0) close(W.tcp);
    W.tcp = -1; return NULL;
}

/* ---- radiod's entry points */
int web888_setup(struct frontend * const fe, dictionary const * const dict, char const * const section)
{
    if (strcasecmp(config_getstring(dict, section, "device", section), "web888")) return -1;
    config_validate_section(stderr, dict, section, Web888_keys, NULL);
    W.fe = fe; fe->context = &W; W.tcp = -1; W.udp = -1;
    strlcpy(W.host, config_getstring(dict, section, "address", "web-888.local"), sizeof W.host);
    W.port = config_getint(dict, section, "port", 9073);
    W.high = !strcasecmp(config_getstring(dict, section, "half", "low"), "high");
    W.latency = config_getdouble(dict, section, "latency", 0.6e-3);
    char js[4096]; const char *p; W.nom = 129.6e6;
    if (info(js, sizeof js)) say("kbridge at %s:%d does not answer yet: the driver keeps trying", W.host, W.port);
    else {
        if (!strstr(js, "\"board\":\"web888\"") || strstr(js, "\"whole_band\":\"no\"")) { say("%s has no whole-band stream (a Web-888 with the whole-band image does): use kiwi.so for its slices", W.host); return -1; }
        if (nominal_of(js) > 0) W.nom = nominal_of(js);
    }
    W.adc = W.adc_said = W.nom;                         /* (the nominal clock until radiod has sized its FFT from it: 2.5 ppm more would */
                                                        /* make that 1620004 points, not 1620000. ctl_thread sets the measured one) */
    if ((W.udp = socket(AF_INET, SOCK_DGRAM, 0)) < 0) return -1;
    int rb = config_getint(dict, section, "rcvbuf", 64) << 20, on = 1; socklen_t l = sizeof rb; struct timeval tv = { 0, 200000 };
    if (setsockopt(W.udp, SOL_SOCKET, SO_RCVBUFFORCE, &rb, sizeof rb)) for (int z = rb; z >= 1 << 20 && setsockopt(W.udp, SOL_SOCKET, SO_RCVBUF, &z, sizeof z); z /= 2) ;
    setsockopt(W.udp, SOL_SOCKET, SO_TIMESTAMPNS, &on, sizeof on); setsockopt(W.udp, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
    getsockopt(W.udp, SOL_SOCKET, SO_RCVBUF, &rb, &l);
    if (rb < 8 << 20) say("the socket's receive buffer is only %d kB: raise net.core.rmem_max", rb >> 10);
    struct sockaddr_in a = { .sin_family = AF_INET }; if (bind(W.udp, (struct sockaddr *) &a, sizeof a)) return -1;
    fe->samprate = FS_NOM; fe->isreal = true; fe->bitspersample = 16; fe->frequency = W.high ? W.adc / 4 : 0;
    fe->min_IF = W.high ? 1.0e6 : 5e3; fe->max_IF = W.nom * (W.high ? 0.2498 : 0.243);
    fe->direct_conversion = false; fe->lock = true; fe->rf_gain = 0; fe->rf_atten = 0; fe->rf_agc = false;
    fe->rf_level_cal = config_getdouble(dict, section, "gaincal", 0);
    if ((p = config_getstring(dict, section, "description", NULL))) strlcpy(fe->description, p, sizeof fe->description);
    else snprintf(fe->description, sizeof fe->description, "Web-888 %.100s", W.host);
    W.ring = malloc((size_t) SLOTS * 1536); W.len = calloc(SLOTS, sizeof *W.len); W.ns = calloc(SLOTS, sizeof *W.ns);
    assert(W.ring && W.len && W.ns);
    say("%s:%d, %s, %.6f MS/s real, 14 bits and a block exponent", W.host, W.port, RANGE, FS_NOM / 1e6);
    return 0;
}
int web888_startup(struct frontend * const fe)
{
    if (W.run) return 0;
    W.scale = (float) scale_AD(fe) / 4;                 /* (18-bit samples; radiod counts 16) */
    W.run = 1; W.have = 0;
    pthread_create(&W.proc, NULL, proc_thread, NULL); pthread_create(&W.rx, NULL, rx_thread, NULL); pthread_create(&W.ctl, NULL, ctl_thread, NULL);
    return 0;
}
int web888_shutdown(struct frontend * const fe)
{
    (void) fe; if (!W.run) return 0;
    W.run = 0; pthread_join(W.ctl, NULL); pthread_join(W.rx, NULL); pthread_join(W.proc, NULL);
    say("stopped: %" PRIu64 " datagrams, %" PRIu64 " gaps (%.3f ms lost), %" PRIu64 " bad, %" PRIu64 " times the ring was full",
        (uint64_t) W.dg, (uint64_t) W.gaps, W.lost / FS_NOM * 1e3, (uint64_t) W.bad, (uint64_t) W.full);
    return 0;
}
double web888_tune(struct frontend * const fe, double const f) { (void) f; return fe->frequency; }     /* (the whole half is there) */
