/* kiwi.c: a ka9q-radio (radiod) front end driver for a KiwiSDR (or FlyDog) running kiwi-offload.
 *
 *   This program is free software: you can redistribute it and/or modify it under the terms of the GNU General
 *   Public License as published by the Free Software Foundation, either version 3 of the License, or (at your
 *   option) any later version.
 *
 * The driver is kbridge's host client (TCP control, UDP data: the protocol of host/hpsdr/ko_source.c and
 * host/kradio). It asks kbridge for one slice per configured band (two or more for a band wider than one slice) and
 * gives radiod all of them as one front end: a real stream from 0 Hz to half the ADC clock, the Kiwi's own span, in
 * which the bands sit at their true frequencies and everything between them is zero.
 *
 * radiod is not given time-domain samples to transform. Its input filter turns the front end's samples into one FFT
 * block per block time (20 ms) and its channels take their bins from those blocks; the driver fills the blocks
 * itself, from the slices, and publishes them as radiod's own input code does (filter.c: execute_filter_input). Per
 * block and slice:
 *   - the slice's samples, resampled (in the Kiwi's GPS-measured time) to a rate whose block lines up exactly with
 *     radiod's: the same block time, the same overlap, so its bins are exactly radiod's bin spacing;
 *   - one small FFT over the same time window as radiod's block;
 *   - its band's bins, rotated by the phase the band's centre has at the window's start (so the blocks are the FFTs of
 *     one consistent real signal, which overlap-save needs) and scaled to the ADC's units, copied into the block.
 * radiod's own large input FFT never runs. A channel whose bandwidth lies inside a band gets exactly what overlap-save
 * filtering of that slice gives; outside the bands there is nothing.
 *
 * radiod's spectrum reads the time-domain input instead when its resolution bandwidth is above the crossover (200 Hz
 * by default: wide views). That buffer is fed the Kiwi's raw ADC snapshots (16384 samples each, a few a second), so a
 * wide waterfall shows the whole band as the ADC sees it.
 *
 *   [global]
 *   hardware = kiwi
 *   [kiwi]
 *   device = kiwi
 *   address = 192.168.1.50          # kbridge (port 9073)
 *   bands = 40m 30m 20m 7.2M-7.6M   # band names, or lo-hi ranges
 *
 * Other keys: see Kiwi_keys below and radiod/README.md. Built as kiwi.so against the radiod it is loaded into: copy
 * this file and bridge/klanes_dec.h into ka9q-radio's src/ and `make kiwi.so` (radiod/build.sh does it).
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE 1
#endif
#include <assert.h>
#include <complex.h>
#include <errno.h>
#include <fcntl.h>
#include <fftw3.h>
#include <inttypes.h>
#include <iniparser/iniparser.h>
#include <limits.h>
#include <math.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>
#if defined(__linux__)
#include <linux/futex.h>
#include <sys/syscall.h>
#endif

#include "config.h"
#include "misc.h"
#include "radio.h"
#include "filter.h"
#include "sched.h"
#define float16_t kl_float16_t                /* (64-bit ARM: arm_neon.h has a float16_t too, of another type than misc.h's) */
#include "klanes_dec.h"
#undef float16_t

#ifndef MSG_NOSIGNAL
#define MSG_NOSIGNAL 0
#endif
#if defined(__clang__)
#define KI_UNROLL _Pragma("clang loop unroll(full)")
#else
#define KI_UNROLL _Pragma("GCC unroll 32")
#endif
#if defined(__x86_64__) && defined(__GNUC__)
#define KI_X86_DISPATCH 1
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
#define KOJ1 0x314A4F4Bu                    /* kbridge's info record (TCP: [magic][len][JSON]) */
#define KOC2_LEN 264
#define KOS1_LEN 116
#define KOT1_LEN 48
#define TIME_SLICE 255u                     /* the slice id time requests use */
#define KO_SLICES 15                        /* host slice ids kbridge takes: 0..14 */
#define KIWI_ADC 66666600.0                 /* the KiwiSDR's nominal ADC clock (a Web-888's: 122.88 or 129.6 MHz, a FlyDog's: 125) */
#define NOMINAL(adc) ((adc) > 127e6 ? 129.6e6 : (adc) > 124e6 ? 125e6 : (adc) > 100e6 ? 122.88e6 : KIWI_ADC)    /* from a measured one */

#define TRANSIENT 40                        /* samples after a DDC's release while its filters settle: zeroed */
#define WIDE_MIN_HZ 104000.0                /* narrower slices need DDCs 0..3 (R > 256); this width any DDC serves */
#define MAX_SLICE_FRAC 0.8                  /* of the widest slice (R 18) kept for one piece of a band */
#define NP 256                              /* resampler phases (linearly interpolated) */
#define RS_CAP 65536                        /* resampler input buffer, samples */
#define GAP_MAX_S 1.0                       /* longer holes start the slice's timeline afresh */
#define LAG_S 0.15                          /* a block waits this long for a late slice, then takes zeros for it */
#define SILENT_S 2.0                        /* no data for this long: blocks of zeros at the block rate */
#define TAPER_HZ 1000.0                     /* raised-cosine edges outside each band */
#define XFADE_HZ 20000.0                    /* where two slices of one band overlap (a crossfade) */
#define SNAP_N 16384                        /* an ADC snapshot */
#define SNAP_CHUNKS ((SNAP_N / 2 + 14) / 15)
#define SNAP_EDGE 256                       /* the snapshots' tapered ends */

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
static double now_s(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec * 1e-9; }
static void say(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void say(const char *fmt, ...)
{
    char b[512]; va_list ap; va_start(ap, fmt); vsnprintf(b, sizeof b, fmt, ap); va_end(ap);
    fprintf(stderr, "kiwi: %s\n", b);
}

static char const *Kiwi_keys[] = {
    "address",          /* kbridge: host[:port] (port 9073) */
    "bands",            /* band names (2200m .. 10m, Region 1) or lo-hi ranges, e.g. "40m 20m 28.0M-28.2M" */
    "bits",             /* mantissa bits on the Kiwi's links: 8, 10, 12, 14 or 16 (default 12) */
    "ddc-gain",         /* dB: the DDCs' gain over the ADC at R a power of 2, gain step 0 (default: the design's) */
    "description",
    "device",
    "gain",             /* the DDCs' output gain step, 0..8 (+6 dB each; default kbridge's) */
    "gaincal",          /* dBm at the antenna for 0 dBFS, as radiod's other drivers */
    "keep-slices",      /* leave host slices kbridge already has alone (default: delete them) */
    "library",
    "link",             /* auto, spi or lanes (default auto: kbridge picks the emptier) */
    "samprate",         /* the ADC clock (66666600 on a KiwiSDR, 125000000 on a FlyDog), if kbridge can't be asked at start */
    "snapshots",        /* the raw ADC snapshots for radiod's wide spectrum (default yes) */
    NULL
};

/* the amateur bands, by name: IARU Region 1's, as docs/use-cases.html counts them (elsewhere 80 m, 40 m and 60 m
 * are wider: give those as ranges) */
static const struct { const char *name; double lo, hi; } Band_names[] = {
    { "2200m", 135.7e3, 137.8e3 }, { "630m", 472e3, 479e3 }, { "160m", 1.81e6, 2.0e6 }, { "80m", 3.5e6, 3.8e6 },
    { "60m", 5.3515e6, 5.3665e6 }, { "40m", 7.0e6, 7.2e6 }, { "30m", 10.1e6, 10.15e6 }, { "20m", 14.0e6, 14.35e6 },
    { "17m", 18.068e6, 18.168e6 }, { "15m", 21.0e6, 21.45e6 }, { "12m", 24.89e6, 24.99e6 }, { "10m", 28.0e6, 29.7e6 },
};

/* ---- the resampler (as kradio's): one per slice, writing complex samples into the slice's ring ---- */
typedef struct {
    int nt;                                 /* taps (a multiple of 8) */
    float *tab;                             /* NP + 1 phases, each [H: nt floats][D: nt floats], D = next H - H */
    float *br, *bi;                         /* input: real and imaginary parts apart */
    int nb;                                 /* samples in br/bi */
    uint64_t tq, sq;                        /* next output's position in the buffer, input samples per output: 32.32 */
    double fin, fout, pass; int bits;       /* what the table was designed for */
    int64_t buf0;                           /* DDC sample index of br[0] */
} rs_t;

static double bessel_i0(double x)
{
    double s = 1, t = 1;
    for (int k = 1; k < 40; k++) { t *= (x / (2 * k)) * (x / (2 * k)); s += t; if (t < 1e-17 * s) break; }
    return s;
}
static void rs_step(rs_t *r, double step) { r->sq = (uint64_t) llround(step * 4294967296.0); }
/* input rate fin, output rate fout, usable band +-pass, stopband for `bits` bits */
static int rs_design(rs_t *r, double fin, double fout, double pass, int bits)
{
    double A = 6.02 * bits + 10; if (A < 60) A = 60; if (A > 110) A = 110;
    double dw = (fout - 2 * pass) / fin; if (dw < 0.02) dw = 0.02;
    int nt = (int) ceil((A - 8) / (14.36 * dw)) + 1;
    nt = (nt + 7) & ~7; if (nt < 8) nt = 8; if (nt > 256) nt = 256;
    const double beta = A > 50 ? 0.1102 * (A - 8.7) : 0.5842 * pow(A - 21, 0.4) + 0.07886 * (A - 21);
    const double fc = 0.5 * (fout < fin ? fout : fin) / fin, i0b = bessel_i0(beta), half = nt / 2.0;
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
typedef float v8f __attribute__((vector_size(32)));
typedef float v4f __attribute__((vector_size(16)));
#define ld8(p) ({ v8f v_; memcpy(&v_, (p), sizeof v_); v_; })
#define HSUM2(sr, si, out) do { \
        v4f a_, b_, c_, d_; memcpy(&a_, &(sr), 16); memcpy(&b_, (const char *) &(sr) + 16, 16); \
        memcpy(&c_, &(si), 16); memcpy(&d_, (const char *) &(si) + 16, 16); \
        const v4f r_ = a_ + b_, i_ = c_ + d_; \
        const v4f x_ = (v4f) { r_[0], i_[0], r_[1], i_[1] } + (v4f) { r_[2], i_[2], r_[3], i_[3] }; \
        (out)[0] = x_[0] + x_[2]; (out)[1] = x_[1] + x_[3]; \
    } while (0)
/* every output the buffered input allows, into ring (complex, interleaved) from output index *wr on; returns how many */
static inline __attribute__((always_inline)) int rs_run_body(rs_t *r, float *restrict ring, uint64_t mask, int64_t *wr)
{
    const int nt = r->nt, h0 = nt / 2 - 1, nb = r->nb;
    const float *restrict tab = r->tab, *restrict br = r->br, *restrict bi = r->bi;
    const uint64_t sq = r->sq;
    uint64_t tq = r->tq;
    int64_t w = *wr;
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
        HSUM2(sr, si, ring + 2 * ((uint64_t) w & mask));
        w++; m++; tq += sq;
    }
    int drop = (int) (tq >> 32) - h0;
    if (drop > nb) drop = nb;
    if (drop > 0) {
        memmove(r->br, r->br + drop, (size_t) (nb - drop) * 4);
        memmove(r->bi, r->bi + drop, (size_t) (nb - drop) * 4);
        r->nb = nb - drop; tq -= (uint64_t) drop << 32; r->buf0 += drop;
    }
    r->tq = tq; *wr = w;
    return m;
}
static int rs_run_plain(rs_t *r, float *restrict ring, uint64_t mask, int64_t *wr) { return rs_run_body(r, ring, mask, wr); }
#ifdef KI_X86_DISPATCH
__attribute__((target("avx2,fma")))
static int rs_run_avx2(rs_t *r, float *restrict ring, uint64_t mask, int64_t *wr) { return rs_run_body(r, ring, mask, wr); }
#endif
static int (*rs_run)(rs_t *, float *restrict, uint64_t, int64_t *) = rs_run_plain;
static const char *rs_pick(void)
{
#ifdef KI_X86_DISPATCH
    __builtin_cpu_init();
    if (__builtin_cpu_supports("avx2") && __builtin_cpu_supports("fma")) { rs_run = rs_run_avx2; return "AVX2 + FMA"; }
#endif
    rs_run = rs_run_plain;
    return "plain";
}

/* ---- the driver's state (radiod has one front end: one instance) ---- */
typedef struct {
    /* the plan */
    double lo, hi;                          /* the band piece it carries, Hz */
    double tlo, thi;                        /* its bins' span: the piece, plus a taper (or a crossfade) each side */
    long bc;                                /* the centre's bin: the centre is bc x the bin spacing */
    double fc;                              /* the centre, Hz (asked of kbridge exactly) */
    double ask_w;                           /* the usable width asked of kbridge */
    int bits, route;                        /* what it asks for: mantissa bits, link (0 auto, 1 SPI, 2 lanes) */
    int packed;                             /* its link was chosen by pack_links(), not configured */
    double fout; int l, m1, n;              /* the output rate; its block, overlap and FFT size (radiod's at fout) */
    long b0; int nb, nadd;                  /* bins written: b0 .. b0 + nb - 1; the first nadd overlap the slice below */
    float *wt;                              /* per written bin: the taper or crossfade */
    int below;                              /* the slice below in the same band (stitched to it), or -1 */
    char name[40];
    /* kbridge */
    int sent, wide; double t_retry, t_sent; char refusal[65];
    int ddc, R, gain, kbits, lanes; double freq;
    int kR;                                 /* the decimation kbridge granted (its KOS1) */
    unsigned map_epoch; int map_cfg;
    /* the stream */
    int src_ddc, src_cfg, placed;
    int64_t D;                              /* ticks from the epoch to the capture of the configuration's sample 0 */
    uint64_t k_next;                        /* the next DDC sample index expected */
    rs_t rs; int64_t n_next;                /* the resampler's next output */
    float complex *ring; uint64_t mask; int64_t wr;     /* outputs n < wr are in the ring (zeros where nothing came) */
    double gscale;                          /* bins: slice FFT -> radiod's units (ADC units x scale_AD) */
    /* blocks */
    fftwf_plan plan; float complex *fin, *fo, rot;
    double complex xc;                      /* stitching: the cross-spectrum with the slice below, averaged */
    float complex corr;                     /* ...the phase correction it gives (applied with rot) */
    double pw_sum; int pw_n, pw_bins;       /* the level check: the band's power from the blocks (its own bins) */
    double sn_sum; int sn_n;                /* ...and from the snapshots */
    double t_gone;                          /* kbridge moved or deleted it: asked for again if it does not come back */
    /* counters */
    uint64_t gaps, gap_samples, forced, replaced;
} slice_t;

static struct {
    struct frontend *fe;
    /* configuration */
    char host[128]; int port;
    double bands_lo[32], bands_hi[32]; int nbands;
    int bands_bits[32], bands_route[32];    /* per band: bits (0: the global setting), link (-1: the global setting) */
    int bits, route, gain, keep, snapshots; /* bits 0: auto (the most that fits kbridge's budget) */
    int have_info, session;
    char run_sig[1024];                     /* what the last running table showed ("": show it again) */
    double ddc_gain_db;                     /* the DDCs' gain at gain step 0 and R a power of 2 (dB) */
    double max_bps;                         /* kbridge's budget for host slices (bit/s; 0: not said) */
    int host_ddcs;                          /* DDCs the host may use (kbridge's [pool]; 0: not said) */
    int narrow_ddcs;                        /* DDCs that go narrower than 104 kHz (0..n-1; kbridge's info, else 4) */
    double snap_bps;                        /* what the snapshots take of that budget (bit/s; kbridge's snapshot_bps) */
    double spi_max, lanes_max;              /* each link's budget (bit/s; 0: not said, or no lanes) */
    int snap_lanes;                         /* the link the snapshots use: 0 SPI, 1 the lanes */
    /* the board (kbridge's info record) */
    double adc_nom; int adc_bits; char board[64];
    /* radiod's input filter */
    double fs, df, unit; int L, M1, N, bins, nd; long G;
    /* slices */
    slice_t sl[KO_SLICES]; int nsl;
    /* threads */
    pthread_t thread; _Atomic int run; int started;
    /* the timeline */
    int have_epoch; uint64_t epoch;         /* the ADC tick (48 bits) at composite time 0 */
    int64_t blk_next; uint32_t j_base;      /* the next block to publish (0 at radiod's job j_base) */
    double t_last_data, t_last_block;
    /* snapshots */
    int16_t snap_buf[SNAP_CHUNKS * 30]; uint8_t snap_have[SNAP_CHUNKS]; int snap_id, snap_n;
    uint64_t snaps; float snap_edge[SNAP_EDGE]; float *snap_win; float *snap_in; float complex *snap_out; fftwf_plan snap_plan; double t_snap_check;
    /* the level check */
    double t_level;
    /* info polling */
    double t_info; uint64_t ov_total; int have_ov;
    /* counters */
    uint64_t blocks, zero_blocks;
} K;

/* ---- the time map (KOT1) ---- */
static struct {
    int have, src;                          /* src: 2 GPS, 1 system clock, 0 no map */
    uint64_t map_ticks; int64_t map_utc_ns; double adc_hz; float c0, c1; uint32_t seq;
} tm;

/* ---- the DDCs, as the stream shows them ---- */
#define HELD_MAX 160                                /* > the 128 groups between SYNCs */
typedef void (*unpack_fn)(const uint32_t *, float *, float *, float);
typedef struct {
    int known, lanes, M, S, R, cfg;
    unsigned epoch;
    uint64_t rtick, gcount;
    int need_sync;
    uint32_t (*held)[17]; int nheld;
    unpack_fn unpack;
    int slice;                                      /* the slice it feeds (-1) */
} ddc_t;
static ddc_t ddc[16];
static int samples_per_group(int M) { return M == 10 ? 25 : M == 8 ? 31 : M == 14 ? 18 : M == 16 ? 15 : 21; }
static int bits_of_code(unsigned c) { return c == 1 ? 10 : c == 2 ? 8 : c == 3 ? 14 : c == 4 ? 16 : 12; }

static struct {
    unsigned long long datagrams, lost, resyncs, realigns, bad_frames, wrong_path, groups, unread_groups, held_dropped;
    unsigned long long bad_groups, unlocks, ambiguous;
} ks;

/* ---- the control connection ---- */
static int ctl = -1, udp = -1;
/* our slices' ids at kbridge: 0, 1, ...; with keep-slices from the top (kbridge's standing slices count from 0) */
static uint32_t kid(int i) { return (uint32_t) (K.keep ? KO_SLICES - 1 - i : i); }
static int kidx(uint32_t id) { const int i = K.keep ? KO_SLICES - 1 - (int) id : (int) id; return id < KO_SLICES && i >= 0 && i < K.nsl ? i : -1; }
static void ko_send(const void *b, size_t n)
{
    if (ctl >= 0 && send(ctl, b, n, MSG_NOSIGNAL) != (ssize_t) n) say("kbridge: send: %s", strerror(errno));
}
static void ko_request(uint32_t slice, int op, double center, double width, int bits, int route, int gain)
{
    ko_req_t q = { KOQ1, slice, (uint32_t) op, gain < 0 ? 0xffu : (uint32_t) gain, (uint32_t) route, (uint32_t) bits, center, width };
    ko_send(&q, sizeof q);
}
static void ko_label(uint32_t slice, const char *text)
{
    ko_label_t l = { KOL1, slice, { 0 } };
    snprintf(l.text, sizeof l.text, "%s", text);
    ko_send(&l, sizeof l);
}

/* ---- the slices' timelines ----
 * Composite time t (s) runs from the epoch: radiod's block b (counted from j_base) covers composite samples
 * [b L - (M - 1), b L + L) at the ADC clock fs; a slice's output n is at t = n / fout. The epoch is an ADC tick,
 * chosen when the first configuration arrives (and again after a reconnect) so that it lands on the next block. */
static double adc_hz(void) { return tm.have && tm.adc_hz > 0 ? tm.adc_hz : K.adc_nom; }

/* the configuration's samples from DDC sample k on are about to come: put the resampler where they belong */
static void slice_place(slice_t *s, uint64_t k)
{
    const double adc = adc_hz(), R2 = 2.0 * s->R;
    const ddc_t *d = &ddc[s->src_ddc];
    const double delay = tm.have ? tm.c0 + tm.c1 * s->R : 0;
    if (!K.have_epoch) {
        /* sample TRANSIENT (the first one kept) lands at the start of the next block */
        const double t_blk = (double) (K.blk_next * K.L) / K.fs;
        const int64_t first = (int64_t) llround(R2 * TRANSIENT + delay);
        K.epoch = (d->rtick + (uint64_t) first - (uint64_t) llround(t_blk * adc)) & 0xffffffffffffull;
        K.have_epoch = 1;
    }
    s->D = sext48(d->rtick - K.epoch) + (int64_t) llround(delay);
    /* the first output: from input position k - h0 (zeros before k), or where the ring is up to */
    rs_t *r = &s->rs;
    const int h0 = r->nt / 2 - 1;
    const double x0 = (double) k - h0;
    int64_t n = (int64_t) ceil((x0 * R2 + (double) s->D) * s->fout / adc);
    if (n < s->wr) n = s->wr;
    if (n - s->wr > (int64_t) s->mask) {                    /* (far ahead: the ring starts there, empty) */
        memset(s->ring, 0, (s->mask + 1) * sizeof *s->ring);
        s->wr = n;
    }
    for (; s->wr < n; s->wr++) s->ring[(uint64_t) s->wr & s->mask] = 0;
    r->nb = r->nt; r->buf0 = (int64_t) k - r->nt;
    memset(r->br, 0, (size_t) r->nt * 4); memset(r->bi, 0, (size_t) r->nt * 4);
    const double x = ((double) n * adc / s->fout - (double) s->D) / R2;   /* output n's input position */
    r->tq = (uint64_t) llround((x - (double) r->buf0) * 4294967296.0);
    rs_step(r, adc / (R2 * s->fout));
    s->n_next = n;
    s->placed = 1;
}
static void slice_push(slice_t *s, const float *xr, const float *xi, uint64_t n)     /* xr NULL: zeros */
{
    rs_t *r = &s->rs;
    while (n) {
        if (r->nb == RS_CAP) {
            rs_run(r, (float *) s->ring, s->mask, &s->n_next);
            if (s->n_next > s->wr) s->wr = s->n_next;
        }
        uint64_t k = (uint64_t) (RS_CAP - r->nb);
        if (k > n) k = n;
        if (xr) { memcpy(r->br + r->nb, xr, k * 4); memcpy(r->bi + r->nb, xi, k * 4); xr += k; xi += k; }
        else { memset(r->br + r->nb, 0, k * 4); memset(r->bi + r->nb, 0, k * 4); }
        r->nb += (int) k; n -= k;
    }
}
static void slice_flush(slice_t *s)                         /* resample what is buffered */
{
    if (!s->placed || !s->rs.tab) return;
    rs_run(&s->rs, (float *) s->ring, s->mask, &s->n_next);
    if (s->n_next > s->wr) s->wr = s->n_next;
    if (s->n_next + (int64_t) (s->mask / 2) < s->wr) {     /* far behind (a stall the blocks went past): start again */
        s->placed = 0; s->replaced++;
    }
}
/* The level of a slice: the DDC's gain over the ADC (dB), from R and the gain step (gateware/stream/wb_ddc.v). The
 * ADC sample, left-justified to 18 bits (x 2^(18 - adc_bits)), mixed (unity gain: the real input's half at the
 * centre); the CIC, R^5 over its shift 2^(floor(5 log2 R) - 5): 32 x 2^frac(5 log2 R); the CIC-compensating FIR, DC
 * gain 222453 / 2^18; its output >> (8 - gain step). At 14 bits and gain step 0: 2 x 0.8486, +4.6 dB (measured on a
 * KiwiSDR against its raw ADC snapshots: +4.6). */
#define FIR_DC_GAIN (222453.0 / 262144.0)
static double ddc_gain_design_db(int adc_bits) { return 20 * log10(FIR_DC_GAIN * pow(2, 18 - adc_bits + 5 - 8)); }
static double ddc_gain_db(int R, int gain)
{
    const double e = 5 * log2((double) R);
    return K.ddc_gain_db + 20 * log10(2) * ((e - floor(e)) + gain);
}
static void slice_new_source(slice_t *s, int t, uint64_t k)
{
    const ddc_t *d = &ddc[t];
    const double fin = adc_hz() / (2.0 * d->R);
    const double pass = fmax(fabs(s->tlo - s->fc), fabs(s->thi - s->fc));
    if (!s->rs.tab || d->R != s->R || fabs(s->rs.fin / fin - 1) > 1e-3) {
        if (rs_design(&s->rs, fin, s->fout, pass, d->M) < 0) { say("out of memory"); abort(); }
        if (Verbose) say("%s: %d-tap resampler %.3f -> %.3f kS/s, usable +-%.1f kHz", s->name, s->rs.nt, fin / 1e3,
                         s->fout / 1e3, pass / 1e3);
    }
    s->src_ddc = t; s->src_cfg = d->cfg; s->R = d->R;
    s->gscale = scale_AD(K.fe) * ((double) K.N / s->n) / pow(10, ddc_gain_db(d->R, s->gain) / 20);
    slice_place(s, k);
    s->k_next = k;
}
static void slice_append(slice_t *s, int t, uint64_t k, const float *xr, const float *xi, uint64_t n)
{
    if (s->src_ddc != t || s->src_cfg != ddc[t].cfg || !s->placed) slice_new_source(s, t, k);
    else if (k != s->k_next) {
        if (k > s->k_next) {                                /* groups that never came: zeros of their length */
            const uint64_t gap = k - s->k_next;
            if (gap <= (uint64_t) (s->rs.fin * GAP_MAX_S)) { slice_push(s, NULL, NULL, gap); s->gaps++; s->gap_samples += gap; }
            else slice_place(s, k);
        } else {                                            /* counted twice (a SYNC corrected back): skip them */
            const uint64_t over = s->k_next - k;
            if (over >= n) return;
            xr += over; xi += over; n -= over; k += over;
        }
    }
    if (k < TRANSIENT) {                                    /* the DDC's filters settling: zeros */
        const uint64_t z = TRANSIENT - k < n ? TRANSIENT - k : n;
        slice_push(s, NULL, NULL, z); xr += z; xi += z; n -= z; k += z;
    }
    if (n) slice_push(s, xr, xi, n);
    s->k_next = k + n;
}

/* ---- blocks ---- */
static void publish(uint32_t jobnum)
{
    struct filter_in *f = &K.fe->in;
    const int in = (int) (jobnum % (uint32_t) f->nd);
    f->samples_by_job[in] = f->sample_index;
    atomic_store_explicit(&f->completed_jobs[in], jobnum, memory_order_release);
#if defined(__linux__) && defined(SYS_futex)
    const uint32_t phase = atomic_fetch_add_explicit(&f->completion_counter, 1, memory_order_release);
    syscall(SYS_futex, &f->completion_counter, FUTEX_WAKE_BITSET, INT_MAX, NULL, NULL, 1U << (phase & 31));
#else
    pthread_mutex_lock(&f->filter_mutex);
    pthread_cond_broadcast(&f->filter_cond);
    pthread_mutex_unlock(&f->filter_mutex);
#endif
    f->sample_index += (uint64_t) K.L;
    K.fe->samples += (uint64_t) K.L;
}
/* block b: each slice's FFT over the block's window, rotated, scaled and placed; silent: zeros in every band */
static void build_block(int64_t b, int silent)
{
    struct filter_in *f = &K.fe->in;
    const uint32_t jobnum = K.j_base + (uint32_t) b;
    float complex *out = f->fdomain[jobnum % (uint32_t) f->nd];
    /* the window's first composite sample, mod N: the phase of bin bc there is bc x S0 / N cycles */
    const int64_t S0 = b * K.L - K.M1;
    const int64_t S0m = ((S0 % K.N) + K.N) % K.N;
    for (int i = 0; i < K.nsl; i++) {
        slice_t *s = &K.sl[i];
        if (silent) {
            for (int j = s->nadd; j < s->nb; j++) out[s->b0 + j] = 0;
            continue;
        }
        const int64_t n0 = b * s->l - s->m1;
        for (int j = 0; j < s->n; j++) {
            const int64_t n = n0 + j;
            s->fin[j] = n < 0 || n < s->wr - (int64_t) s->mask || n >= s->wr ? 0 : s->ring[(uint64_t) n & s->mask];
        }
        fftwf_execute_dft(s->plan, s->fin, s->fo);
        const double ph = (double) ((s->bc % K.N) * S0m % K.N) / K.N;
        s->rot = (float complex) (cexp(I * 2 * M_PI * ph) * s->gscale);
        const int n = s->n;
        long j0 = ((s->b0 - s->bc) % n + n) % n;
        if (s->below >= 0 && s->nadd > 0) {                 /* stitched: follow the slice below's phase */
            const slice_t *lo = &K.sl[s->below];
            double complex c = 0;
            long ja = ((s->b0 - lo->bc) % lo->n + lo->n) % lo->n;
            for (int j = 0; j < s->nadd; j++) {
                const float complex A = lo->rot * lo->corr * lo->fo[(ja + j) % lo->n], B = s->rot * s->fo[(j0 + j) % n];
                c += A * conjf(B);
            }
            s->xc = 0.9 * s->xc + c;
            const double m = cabs(s->xc);
            s->corr = m > 0 ? (float complex) (s->xc / m) : 1;
        }
        const float complex g = s->rot * s->corr;
        double pw = 0;
        for (int j = 0; j < s->nb; j++) {
            const float complex v = s->wt[j] * g * s->fo[(j0 + j) % n];
            if (j < s->nadd) out[s->b0 + j] += v; else out[s->b0 + j] = v;
            const double f = (s->b0 + j) * K.df;
            if (f >= s->lo && f <= s->hi) pw += crealf(v) * crealf(v) + cimagf(v) * cimagf(v);
        }
        s->pw_sum += pw; s->pw_n++;
    }
    publish(jobnum);
    f->next_jobnum = jobnum + 1;
    K.blocks += !silent; K.zero_blocks += silent != 0;
}
/* publish every block the slices have the samples for (a slice LAG_S behind the newest gets zeros) */
static void blocks(double t)
{
    for (;;) {
        const int64_t b = K.blk_next;
        /* the slices with a stream wait for each other; one without (refused, or not started yet) has zeros */
        double newest = 0; int ready = 1, any = 0;
        for (int i = 0; i < K.nsl; i++) {
            const slice_t *s = &K.sl[i];
            if (!s->placed) continue;
            any = 1;
            if (s->wr < (b + 1) * s->l) ready = 0;
            const double ts = (double) s->wr / s->fout;
            if (ts > newest) newest = ts;
        }
        if (!any) break;
        const double t_end = (double) ((b + 1) * K.L) / K.fs;
        if (!ready && newest < t_end + LAG_S) break;
        for (int i = 0; i < K.nsl; i++) {
            slice_t *s = &K.sl[i];
            const int64_t need = (b + 1) * s->l;
            if (s->wr >= need) continue;
            if (s->placed) { s->forced++; s->placed = 0; }  /* late: it starts again from its next samples */
            for (; s->wr < need; s->wr++) s->ring[(uint64_t) s->wr & s->mask] = 0;
        }
        build_block(b, 0);
        K.blk_next++;
        K.t_last_block = t;
    }
    /* nothing coming (the Kiwi away, or the link down): blocks of zeros at the block rate, so radiod runs on */
    if (t - K.t_last_data > SILENT_S) {
        const double blk = (double) K.L / K.fs;
        if (t - K.t_last_block > 1) K.t_last_block = t - blk;
        while (t - K.t_last_block >= blk) {
            for (int i = 0; i < K.nsl; i++) {
                slice_t *s = &K.sl[i];
                const int64_t need = (K.blk_next + 1) * s->l;
                for (; s->wr < need; s->wr++) s->ring[(uint64_t) s->wr & s->mask] = 0;
                s->placed = 0;
            }
            build_block(K.blk_next, 1);
            K.blk_next++;
            K.t_last_block += blk;
        }
    }
}

/* ---- the ADC snapshots: radiod's time-domain input, for its wide spectrum ---- */
/* (with -v) each band's power in the snapshot, for the level check */
static void snapshot_levels(void)
{
    double wsum2 = 0;
    for (int i = 0; i < SNAP_N; i++) { K.snap_in[i] = K.snap_buf[i] * K.snap_win[i]; wsum2 += (double) K.snap_win[i] * K.snap_win[i]; }
    fftwf_execute_dft_r2c(K.snap_plan, K.snap_in, K.snap_out);
    const double snap_df = K.fs / SNAP_N;
    for (int i = 0; i < K.nsl; i++) {
        slice_t *s = &K.sl[i];
        const int k0 = (int) ceil(s->lo / snap_df), k1 = (int) floor(s->hi / snap_df);
        if (k1 < k0) continue;
        double p = 0;
        for (int k = k0; k <= k1; k++) p += crealf(K.snap_out[k] * conjf(K.snap_out[k]));
        s->sn_sum += p * 2.0 / ((double) SNAP_N * wsum2) / ((k1 - k0 + 1) * snap_df);     /* power density, ADC units */
        s->sn_n++;
    }
}
static void snapshot_done(void)
{
    struct filter_in *f = &K.fe->in;
    const float sc = scale_AD(K.fe);
    float *p = f->input_write_pointer.r;
    double sum = 0, sq = 0;
    /* radiod's FFTs at a resolution finer than one snapshot (fs / 16384, 4 kHz on a KiwiSDR) span several: each is
     * tapered at its ends, so where they meet there is no step to splatter across the spectrum */
    for (int i = 0; i < SNAP_N; i++) {
        const float v = K.snap_buf[i];
        p[i] = v * sc * (i < SNAP_EDGE ? K.snap_edge[i] : i >= SNAP_N - SNAP_EDGE ? K.snap_edge[SNAP_N - 1 - i] : 1);
        sum += v; sq += (double) v * v;
    }
    /* the mirrored buffer: writing past its end lands at its start; the pointer is brought back into it */
    float *np = p + SNAP_N;
    if ((uint8_t *) np >= (uint8_t *) f->input_buffer + f->input_buffer_size) np = (float *) ((uint8_t *) np - f->input_buffer_size);
    f->input_write_pointer.r = np;
    const double mean = sum / SNAP_N, pw = sq / SNAP_N - mean * mean;
    K.fe->if_power = K.snaps ? (float) (K.fe->if_power + 0.1 * (pw - K.fe->if_power)) : (float) pw;
    K.snaps++;
    if (Verbose && K.snap_plan) snapshot_levels();
}
static void snapshot_chunk(const uint32_t *g)
{
    const int id = (int) ((g[0] >> 16) & 0xff), ch = (int) (g[0] & 0xffff);
    if (ch >= SNAP_CHUNKS) return;
    if (id != K.snap_id) { K.snap_id = id; K.snap_n = 0; memset(K.snap_have, 0, sizeof K.snap_have); }
    if (K.snap_have[ch]) return;
    for (int w = 0; w < 15; w++) {
        K.snap_buf[ch * 30 + 2 * w] = (int16_t) (g[1 + w] >> 16); K.snap_buf[ch * 30 + 2 * w + 1] = (int16_t) g[1 + w];
    }
    K.snap_have[ch] = 1;
    if (++K.snap_n == SNAP_CHUNKS) { snapshot_done(); K.snap_id = -1; }
}

/* ---- groups ---- */
#define FIELD(g, b, M) ((int32_t) ((int64_t) ((((uint64_t) (g)[(b) >> 5] << 32) | (g)[((b) >> 5) + 1]) << ((b) & 31)) >> (64 - (M))))
/* field 2n is the imaginary part ('I' in the gateware), 2n + 1 the real part; g has a 17th word of zeros */
#define DEF_UNPACK(M, S) \
    static void unpack_##M(const uint32_t *g, float *re, float *im, float sc) \
    { \
        KI_UNROLL \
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
    return M == 10 ? unpack_10 : M == 8 ? unpack_8 : M == 14 ? unpack_14 : M == 16 ? unpack_16 : unpack_12;
}
static const float exp_scale[16] = { 1, 2, 4, 8, 16, 32, 64, 128, 256, 512, 1024, 2048, 4096, 8192, 16384, 32768 };

static void all_need_sync(void) { for (int d = 0; d < 16; d++) if (ddc[d].known && !ddc[d].need_sync) { ddc[d].need_sync = 1; ddc[d].nheld = 0; } }

static void data(ddc_t *d, int tag, const uint32_t *g, unsigned e)
{
    const uint64_t k = d->gcount * (uint64_t) d->S;
    d->gcount++;
    if (d->slice < 0) { ks.unread_groups++; return; }
    slice_t *s = &K.sl[d->slice];
    if (d->epoch != s->map_epoch && d->cfg <= s->map_cfg) return;    /* (not the configuration kbridge set up for us) */
    float re[32], im[32];
    d->unpack(g, re, im, exp_scale[e]);
    slice_append(s, tag, k, re, im, (uint64_t) d->S);
}
static void group(const uint32_t *g, int lanes)
{
    const unsigned h = g[0] >> 24, tag = h >> 4, e = h & 15;
    if (tag >= 15) { if (e == 1 && K.snapshots) snapshot_chunk(g); return; }    /* raw ADC snapshot data */
    ddc_t *d = &ddc[tag];
    if (e == 15) {                                          /* marker: the DDC's new configuration starts here */
        const uint32_t cfg = ((g[0] & 0xffff) << 8) | (g[1] >> 24);
        d->R = (int) ((cfg & 0x1ff) | (((g[1] >> 16) & 1) << 9));
        d->M = bits_of_code((cfg >> 19) & 7); d->S = samples_per_group(d->M);
        d->lanes = (cfg >> 23) & 1;
        d->known = ((cfg >> 22) & 1) && d->R > 0;
        d->rtick = ((uint64_t) (g[1] & 0xffff) << 32) | g[2];
        d->epoch = (g[0] >> 16) & 0xff;
        d->gcount = 0; d->need_sync = 0; d->nheld = 0; d->cfg++; d->unpack = unpacker(d->M);
        return;
    }
    if (!d->known) return;
    if (d->lanes != lanes) { ks.wrong_path++; return; }
    if (e == 14) {                                          /* SYNC: the number of the next data group */
        int dx = (int) ((g[0] & 0xffff) - (uint32_t) (d->gcount & 0xffff)) & 0xffff;
        if (dx >= 0x8000) dx -= 0x10000;
        if (d->need_sync) {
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
    if (d->need_sync) {
        if (d->slice < 0) return;
        if (!d->held && !(d->held = malloc(HELD_MAX * sizeof *d->held))) return;
        if (d->nheld == HELD_MAX) { memmove(d->held, d->held + 1, (HELD_MAX - 1) * sizeof *d->held); d->nheld--; ks.held_dropped++; }
        memcpy(d->held[d->nheld], g, 64); d->held[d->nheld++][16] = 0;
        return;
    }
    data(d, (int) tag, g, e);
}

/* ---- framing a link's word stream into 16-word groups (as kradio) ---- */
typedef struct {
    uint32_t next; int have_next, locked;
    uint32_t carry[17]; int nc;
    uint32_t hist[64 * 16]; int nh;
    int checked, bad;
    int grid;
} fr_t;
static fr_t fr_spi = { .grid = -1 }, fr_lanes = { .grid = -1 };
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
        const uint32_t idx0 = f->next - (uint32_t) n - (uint32_t) f->nh;
        int n_good = 0, best = -1, on_grid = -1, anchored = -1, n_anch = 0;
        for (int o = 0; o < 16; o++) {
            int ok = 0, anch = 0;
            for (int i = 0; i < 48; i++) {
                const uint32_t *g = f->hist + o + 16 * i;
                if (!group_ok(g)) continue;
                ok++; anch += (g[0] >> 28) < 15 && ((g[0] >> 24) & 15) >= 14;
            }
            if (ok < 44) continue;
            if (n_good++ == 0) best = o;
            if ((int) ((idx0 + (uint32_t) o) & 15) == f->grid) on_grid = o;
            if (anch) { anchored = o; n_anch++; }
        }
        if (n_good > 1) { ks.ambiguous++; best = n_anch == 1 ? anchored : on_grid; }
        if (best < 0) {
            memmove(f->hist, f->hist + f->nh - 48 * 16, 48 * 16 * 4); f->nh = 48 * 16;
            continue;
        }
        f->grid = (int) ((idx0 + (uint32_t) best) & 15);
        f->locked = 1; f->nc = 0; f->checked = f->bad = 0;
        const int nh = f->nh; f->nh = 0;
        static uint32_t tmp[64 * 16];
        memcpy(tmp, f->hist + best, (size_t) (nh - best) * 4);
        fr_words(f, lanes, tmp, (size_t) (nh - best));
        if (n) fr_words(f, lanes, w, n);
        return;
    }
}
static inline int fr_group(fr_t *f, int lanes, const uint32_t *g)
{
    if (group_ok(g)) group(g, lanes);
    else { ks.bad_groups++; f->bad++; }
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
lost:
    ks.unlocks++; f->locked = 0; f->nh = 0; f->nc = 0; all_need_sync();
    if (n) fr_unlocked(f, lanes, w, n);
}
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
    const uint32_t id = le32(f + 4), d = le32(f + 8), rel = le32(f + 12), status = le32(f + 16);
    const uint32_t R = le32(f + 20), gain = le32(f + 24), lanes = le32(f + 28), bits = le32(f + 32);
    const double freq = led(f + 36);
    char msg[65]; memcpy(msg, f + 52, 64); msg[64] = 0;
    if (id == TIME_SLICE) {
        if (status == 2) say("kbridge: no time frames (%s): nominal ADC clock", msg);
        return;
    }
    const int si = kidx(id);                                /* (our slice's index) */
    slice_t *s = si >= 0 ? &K.sl[si] : NULL;
    const int ours = s && s->sent;
    if (status == 2) {                                      /* refused */
        if (!ours) { if (id < 256) say("kbridge: slice %u refused: %s", id, msg); return; }
        if (strstr(msg, "no narrow-capable DDC") && s->ask_w < WIDE_MIN_HZ && !s->wide) {
            say("%s: %s: asking for %.0f kHz instead", s->name, msg, WIDE_MIN_HZ / 1e3);
            s->wide = 1; s->sent = 0; s->t_retry = 0;
            return;
        }
        if (s->packed && strstr(msg, "link full")) {
            say("%s: kbridge refused it: %s: letting kbridge choose its link", s->name, msg);
            s->packed = 0; s->route = 0; s->sent = 0; s->t_retry = 0;
            return;
        }
        if (strcmp(msg, s->refusal)) say("%s: kbridge refused it: %s (asking again every 30 s)", s->name, msg);
        snprintf(s->refusal, sizeof s->refusal, "%s", msg);
        s->sent = 0; s->t_retry = now_s() + 30;
        return;
    }
    if (d >= 16) return;
    if (status == 1) {                                      /* deleted, or moved away from DDC d */
        if (si >= 0 && ddc[d].slice == si) ddc[d].slice = -1;
        if (s && s->ddc == (int) d) { s->ddc = -1; s->t_gone = now_s(); }
        return;
    }
    if (!strcmp(msg, "current")) {                          /* a host slice from before we asked for anything */
        if (!ours && !K.keep) {
            say("kbridge: deleting host slice %u (%.3f kHz), standing or left from before (keep-slices = yes leaves them)", id, freq / 1e3);
            ko_request(id, 2, 0, 0, 0, 0, -1);
        }
        return;
    }
    if (!ours) return;
    for (int j = 0; j < 16; j++) if (ddc[j].slice == si && j != (int) d) ddc[j].slice = -1;
    ddc[d].slice = si;
    s->map_epoch = rel & 0xff; s->map_cfg = ddc[d].cfg; s->t_gone = 0;
    s->ddc = (int) d; s->gain = (int) gain; s->kbits = (int) bits; s->lanes = (int) lanes; s->freq = freq; s->kR = (int) R;
    s->refusal[0] = 0;
    if (Verbose)
        say("%s: %s: %.3f kHz, R %u (%.1f kS/s), %u-bit, gain %u, %s, DDC %u", s->name, msg, freq / 1e3, R,
            R ? adc_hz() / (2.0 * R) / 1e3 : 0, bits, gain, lanes ? "lanes" : "SPI", d);
}
static void time_msg(const uint8_t *f)
{
    const double adc = led(f + 24);
    tm.src = (int) le32(f + 4);
    tm.map_ticks = le64(f + 8) & 0xffffffffffffull;
    tm.map_utc_ns = llround(led(f + 16) * 1e9);
    tm.c0 = lef(f + 36); tm.c1 = lef(f + 40);
    tm.seq = le32(f + 44);
    if (adc > 10e6 && adc < 140e6 && adc != tm.adc_hz) {
        tm.adc_hz = adc;
        for (int i = 0; i < K.nsl; i++) {                   /* the true input rates: the outputs stay exact */
            rs_t *r = &K.sl[i].rs;
            if (r->tab && K.sl[i].R) { r->fin = adc / (2.0 * K.sl[i].R); rs_step(r, r->fin / r->fout); }
        }
    }
    if (!tm.have) say("kbridge: time frames: %s, ADC clock %.3f Hz", tm.src == 2 ? "GPS" : tm.src == 1 ? "system clock" : "no map yet", adc);
    tm.have = 1;
}

/* ---- the frame stream ---- */
static uint8_t *sb; static size_t sb_n, sb_cap;
static void resync(void) { sb_n = 0; fr_reset(&fr_spi); fr_reset(&fr_lanes); ks.resyncs++; all_need_sync(); }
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
        default: break;
        }
        o += need;
    }
more:
    if (o) { memmove(sb, sb + o, sb_n - o); sb_n -= o; }
}
static void stream_bytes(const uint8_t *p, size_t n)
{
    if (sb_n + n > sb_cap) { sb_cap = (sb_n + n) * 2; sb = realloc(sb, sb_cap); if (!sb) { say("out of memory"); abort(); } }
    memcpy(sb + sb_n, p, n); sb_n += n;
    frames();
}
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
    if (d < 0) return;
    if (d > 0) {
        if (d < WIN && !pend[seq % WIN].valid) {
            pend[seq % WIN].valid = 1; pend[seq % WIN].seq = seq; pend[seq % WIN].first = first;
            pend[seq % WIN].len = len; memcpy(pend[seq % WIN].d, p + 12, len); pend_n++;
        }
        if (d >= WIN || pend_n > WIN / 2) {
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
            if (d >= WIN) {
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

/* ---- kbridge's info record (KOJ1): a little JSON, read for a few numbers ---- */
static int json_num(const char *js, const char *key, double *v)
{
    char k[64]; snprintf(k, sizeof k, "\"%s\":", key);
    const char *p = strstr(js, k);
    if (!p) return 0;
    char *e; const double x = strtod(p + strlen(k), &e);
    if (e == p + strlen(k)) return 0;
    *v = x; return 1;
}
static int json_str(const char *js, const char *key, char *out, size_t n)
{
    char k[64]; snprintf(k, sizeof k, "\"%s\":\"", key);
    const char *p = strstr(js, k);
    if (!p) return 0;
    p += strlen(k);
    size_t i = 0;
    while (*p && *p != '"' && i + 1 < n) out[i++] = *p++;
    out[i] = 0; return 1;
}
static void info_json(const char *js)
{
    double v;
    if (!K.have_info) {                                     /* (the first: the board) */
        double adc = 0, bits = 14;
        if (json_num(js, "adc_hz", &adc) && adc > 0) {
            json_num(js, "adc_bits", &bits);
            json_str(js, "board", K.board, sizeof K.board);
            K.adc_nom = NOMINAL(adc);   /* (the nominal clock: the measured one moves) */
            K.adc_bits = (int) bits;
            K.have_info = 1;
            double b = 0;
            if (json_num(js, "total_max_bps", &b)) K.max_bps = b;
            if (json_num(js, "host_ddcs", &b)) K.host_ddcs = (int) b;
            if (json_num(js, "narrow_ddcs", &b)) K.narrow_ddcs = (int) b;
            if (json_num(js, "snapshot_bps", &b)) K.snap_bps = b;
            if (json_num(js, "spi_max_bps", &b)) K.spi_max = b;
            if (json_num(js, "lanes_max_bps", &b)) K.lanes_max = b;
            char sl[16];
            if (json_str(js, "snapshot_link", sl, sizeof sl)) K.snap_lanes = !strcmp(sl, "lanes");
        }
    }
    if (json_num(js, "adc_overload_total", &v)) {
        const uint64_t tot = (uint64_t) v;
        if (K.have_ov && tot > K.ov_total) { K.fe->overranges += tot - K.ov_total; K.fe->samp_since_over = 0; }
        K.ov_total = tot; K.have_ov = 1;
    }
}

/* ---- the connection ---- */
static void tcp_input(void);
enum { C_IDLE, C_CONNECTING, C_PREAMBLE, C_RUNNING };
static int cstate = C_IDLE;
static double t_cstate, t_hello, t_data;
static uint8_t pre[KOC2_LEN]; static size_t pre_n;
static uint8_t tcpb[16384]; static size_t tcp_n;
static struct sockaddr_storage kaddr; static socklen_t kaddr_len;
static int got_data;
static void disconnect(const char *why)
{
    if (ctl >= 0) { close(ctl); ctl = -1; }
    if (udp >= 0) { close(udp); udp = -1; }
    if (cstate == C_RUNNING) say("kbridge: %s", why);
    cstate = C_IDLE; t_cstate = now_s(); tcp_n = 0;
    have_expect = 0; resync();
    fr_spi.grid = fr_lanes.grid = -1;
    for (int d = 0; d < 16; d++) { ddc[d].known = 0; ddc[d].slice = -1; }
    for (int i = 0; i < K.nsl; i++) { K.sl[i].sent = 0; K.sl[i].wide = 0; K.sl[i].ddc = -1; K.sl[i].t_retry = 0; K.sl[i].placed = 0; }
    K.have_epoch = 0;                                       /* (the next session's ticks are placed afresh) */
    K.run_sig[0] = 0;                                       /* (the next session's running table is logged) */
}
static int start_connect(void)
{
    char port[16]; snprintf(port, sizeof port, "%d", K.port);
    struct addrinfo hints = { .ai_family = AF_UNSPEC, .ai_socktype = SOCK_STREAM }, *ai;
    t_cstate = now_s();
    if (getaddrinfo(K.host, port, &hints, &ai)) { say("kbridge: can't resolve %s", K.host); return -1; }
    ctl = socket(ai->ai_family, SOCK_STREAM | SOCK_CLOEXEC, 0);    /* (radiod forks avahi helpers: they must not keep kbridge) */
    if (ctl < 0) { freeaddrinfo(ai); return -1; }
    fcntl(ctl, F_SETFL, O_NONBLOCK);
    int one = 1; setsockopt(ctl, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
    memcpy(&kaddr, ai->ai_addr, ai->ai_addrlen); kaddr_len = ai->ai_addrlen;
    const int r = connect(ctl, ai->ai_addr, ai->ai_addrlen);
    freeaddrinfo(ai);
    if (r < 0 && errno != EINPROGRESS) { close(ctl); ctl = -1; return -1; }
    cstate = C_CONNECTING;
    return 0;
}
static void connected(void)
{
    static const char hello[] = "KIWI-OFFLOAD-WBU\n";
    if (send(ctl, hello, sizeof hello - 1, MSG_NOSIGNAL) != (ssize_t) (sizeof hello - 1)) { disconnect("hello failed"); return; }
    cstate = C_PREAMBLE; pre_n = 0; t_cstate = now_s();
}
static int preamble_ok(void)
{
    if (le32(pre) != KOC2 || !((le32(pre + 4) >> 16) & 1)) {
        say("kbridge: not a packed-mode kbridge (magic %08x, nch %08x)", le32(pre), le32(pre + 4));
        return 0;
    }
    return 1;
}
static void running(void)
{
    if (!preamble_ok()) { disconnect("wrong kind"); return; }
    udp = socket(kaddr.ss_family, SOCK_DGRAM | SOCK_CLOEXEC, 0);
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
    cstate = C_RUNNING; got_data = 0; t_hello = 0; t_data = now_s(); K.session = 0;
    say("kbridge: connected to %s:%d (%u standing host slice%s)", K.host, K.port, le32(pre + 4) & 0xffff,
        (le32(pre + 4) & 0xffff) == 1 ? "" : "s");
}
/* the host's side of a session, once the driver runs (kbridge reads requests once our UDP hello has reached it) */
static void session_start(void)
{
    ko_request(TIME_SLICE, 9, -1, 1, 0, 0, -1);             /* time frames: the ADC clock, the delays */
    if (K.snapshots) ko_request(0, 5, 0, 1, 0, 0, -1);      /* the raw ADC snapshots, for the wide spectrum */
    char b[72]; snprintf(b, sizeof b, "radiod: %.60s", K.fe->description);
    ko_label(0xffffffffu, b);
    K.session = 1;
}
static void udp_hello(double t)
{
    if (!got_data && t - t_hello >= 0.5) { sendto(udp, "KIWI-OFFLOAD-UDP", 16, 0, (struct sockaddr *) &kaddr, kaddr_len); t_hello = t; }
}
/* the connection, one step: connecting, the preamble; then tcp_input */
static void ctl_event(void)
{
    if (cstate == C_CONNECTING) {
        int e = 0; socklen_t el = sizeof e;
        getsockopt(ctl, SOL_SOCKET, SO_ERROR, &e, &el);
        if (e) { say("kbridge: can't connect to %s:%d: %s", K.host, K.port, strerror(e)); disconnect("connect failed"); }
        else connected();
    } else if (cstate == C_PREAMBLE) {
        const ssize_t r = recv(ctl, pre + pre_n, sizeof pre - pre_n, 0);
        if (r <= 0) { say("kbridge: no config preamble (another host client attached?)"); disconnect("no preamble"); }
        else if ((pre_n += (size_t) r) == sizeof pre) running();
    } else tcp_input();
}
static void ctl_timeouts(double t)
{
    if (cstate == C_CONNECTING && t - t_cstate > 5) { say("kbridge: connecting to %s:%d timed out", K.host, K.port); disconnect("timeout"); }
    if (cstate == C_PREAMBLE && t - t_cstate > 5) { say("kbridge: no config preamble (another host client attached?)"); disconnect("no preamble"); }
}
/* the TCP side after the preamble: kbridge's info records */
static void tcp_input(void)
{
    for (;;) {
        const ssize_t r = recv(ctl, tcpb + tcp_n, sizeof tcpb - tcp_n, MSG_DONTWAIT);
        if (r == 0 || (r < 0 && errno != EAGAIN && errno != EWOULDBLOCK)) { disconnect("the connection closed"); return; }
        if (r < 0) break;
        tcp_n += (size_t) r;
        while (tcp_n >= 8) {
            if (le32(tcpb) != KOJ1) { tcp_n = 0; break; }
            const size_t len = le32(tcpb + 4);
            if (len > sizeof tcpb - 9) { tcp_n = 0; break; }
            if (tcp_n < 8 + len) break;
            char js[sizeof tcpb]; memcpy(js, tcpb + 8, len); js[len] = 0;
            info_json(js);
            memmove(tcpb, tcpb + 8 + len, tcp_n - 8 - len); tcp_n -= 8 + len;
        }
        if (tcp_n == sizeof tcpb) tcp_n = 0;
    }
}

/* ---- asking kbridge for the slices ---- */
static void slice_ask(slice_t *s, double t)
{
    const int i = (int) (s - K.sl);
    if (s->sent || t < s->t_retry || ctl < 0 || udp < 0) return;
    double w = s->ask_w; if (s->wide && w < WIDE_MIN_HZ) w = WIDE_MIN_HZ;
    ko_request(kid(i), 1, s->fc, w, s->bits, s->route, K.gain);
    s->sent = 1; s->t_sent = t;
    char lb[72]; snprintf(lb, sizeof lb, "radiod: %.24s %.38s", K.fe->description, s->name);
    ko_label(kid(i), lb);
}
static void log_running(void);
static void control(double t)
{
    if (cstate != C_RUNNING) return;
    {   /* what runs, once kbridge has answered for every slice, and again whenever that changes */
        char *last = K.run_sig, sig[sizeof K.run_sig]; size_t o = 0; int answered = 1;
        for (int i = 0; i < K.nsl && o < sizeof sig - 40; i++) {
            const slice_t *s = &K.sl[i];
            if (s->ddc < 0 && !s->refusal[0]) answered = 0;
            o += (size_t) snprintf(sig + o, sizeof sig - o, "%d:%d:%d:%d:%d;", s->ddc, s->kR, s->kbits, s->lanes, s->refusal[0] != 0);
        }
        if (answered && strcmp(sig, last)) { snprintf(last, sizeof K.run_sig, "%s", sig); log_running(); }
    }
    /* the narrow ones first, narrowest first (only DDCs 0..3 take them: with more than four, the widest of them fall
     * back to 104 kHz), then the wide ones, widest first: kbridge's allocator packs best so */
    int order[KO_SLICES], n = 0;
    for (int i = 0; i < K.nsl; i++) if (!K.sl[i].sent && t >= K.sl[i].t_retry) order[n++] = i;
    for (int a = 1; a < n; a++)
        for (int b = a; b > 0; b--) {
            const slice_t *x = &K.sl[order[b - 1]], *y = &K.sl[order[b]];
            const int xn = x->ask_w < WIDE_MIN_HZ && !x->wide, yn = y->ask_w < WIDE_MIN_HZ && !y->wide;
            if (xn > yn || (xn == yn && (xn ? x->ask_w <= y->ask_w : x->ask_w >= y->ask_w))) break;
            const int tmp = order[b]; order[b] = order[b - 1]; order[b - 1] = tmp;
        }
    for (int k = 0; k < n; k++) slice_ask(&K.sl[order[k]], t);
    /* asked, and no slice: kbridge moved it and it did not come back (2 s), or its answer was lost (5 s) */
    for (int i = 0; i < K.nsl; i++) {
        slice_t *s = &K.sl[i];
        if (!s->sent || s->ddc >= 0) continue;
        if ((s->t_gone > 0 && t - s->t_gone > 2) || (s->t_gone == 0 && t - s->t_sent > 5)) {
            if (s->t_gone > 0) say("%s: kbridge took it away: asking again", s->name);
            s->sent = 0; s->t_retry = t; s->t_gone = 0;
        }
    }
    if (t - K.t_info >= 5) { K.t_info = t; ko_request(0, 10, 0, 0, 0, 0, -1); }    /* the ADC's overload count */
}

/* ---- the level check (with -v): each band's power density from the slice's blocks and from the ADC snapshots,
 * averaged over the same minute. They agree when ddc-gain is right (and the band is not dominated by signals that
 * come and go faster than the snapshots sample them) ---- */
static void level_check(void)
{
    const double sc = scale_AD(K.fe);
    for (int i = 0; i < K.nsl; i++) {
        slice_t *s = &K.sl[i];
        if (s->ddc < 0 || !s->pw_n || !s->sn_n || !s->pw_bins) { s->pw_sum = s->sn_sum = 0; s->pw_n = s->sn_n = 0; continue; }
        /* one-sided power in the band: (2 / N^2) x the sum of |X|^2 over its bins; as a density, ADC units */
        const double d_blk = 2.0 * s->pw_sum / s->pw_n / ((double) K.N * K.N) / (sc * sc) / (s->pw_bins * K.df);
        const double d_snap = s->sn_sum / s->sn_n;
        say("%s: level %.1f dBFS/Hz from the slice, %.1f from the snapshot (%+.1f dB; R %d, gain %d)", s->name,
            10 * log10(d_blk * scale_ADpower2FS(K.fe) + 1e-30), 10 * log10(d_snap * scale_ADpower2FS(K.fe) + 1e-30),
            10 * log10((d_blk + 1e-30) / (d_snap + 1e-30)), s->R, s->gain);
        s->pw_sum = 0; s->pw_n = 0; s->sn_sum = 0; s->sn_n = 0;
    }
}

/* ---- the thread ---- */
#define BATCH 64
static uint8_t *rxbuf;
static void receive(void)
{
#ifdef __linux__
    static struct mmsghdr m[BATCH]; static struct iovec v[BATCH]; static int init;
    if (!init) {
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
static void *kiwi_thread(void *arg)
{
    (void) arg;
    pthread_setname("kiwi");
    realtime(2 + DEFAULT_PRIO);
    double t_log = now_s(), t_flush = 0;
    unsigned long long last_dg = 0, last_lost = 0, last_forced = 0, last_gaps = 0;
    K.t_last_data = now_s(); K.t_last_block = now_s(); t_data = now_s();
    K.t_level = now_s() - 45;                               /* (the first level check after 15 s) */
    while (atomic_load(&K.run)) {
        double t = now_s();
        if (cstate == C_IDLE && t - t_cstate >= 2) start_connect();
        struct pollfd pf[2]; int np = 0, iu = -1, ic = -1;
        if (udp >= 0) { iu = np; pf[np++] = (struct pollfd) { udp, POLLIN, 0 }; }
        if (ctl >= 0) { ic = np; pf[np++] = (struct pollfd) { ctl, cstate == C_CONNECTING ? POLLOUT : POLLIN, 0 }; }
        poll(pf, (nfds_t) np, 5);
        t = now_s();
        if (iu >= 0 && (pf[iu].revents & POLLIN)) {
            receive();
            usleep(1000);                                   /* (datagrams gather: one wake-up takes many) */
        }
        if (ic >= 0 && pf[ic].revents) ctl_event();
        ctl_timeouts(t);
        if (cstate == C_RUNNING) {
            if (!K.session) session_start();
            udp_hello(t);
            if (t - t_data > 5) disconnect("no data for 5 s: reconnecting");
        }
        if (t - t_flush >= 0.002) {
            t_flush = t;
            int any = 0;
            for (int i = 0; i < K.nsl; i++) { slice_flush(&K.sl[i]); any |= K.sl[i].placed; }
            if (any && got_data && t - t_data < 0.5) K.t_last_data = t;
            blocks(t);
            control(t);
        }
        if (Verbose && K.snapshots && t - K.t_level >= 60) { K.t_level = t; level_check(); }
        if (t - t_log >= 60) {
            unsigned long long forced = 0, gaps = 0;
            for (int i = 0; i < K.nsl; i++) { forced += K.sl[i].forced; gaps += K.sl[i].gaps; }
            const int trouble = ks.lost != last_lost || forced != last_forced;
            if (Verbose || trouble) {
                int live = 0; for (int i = 0; i < K.nsl; i++) live += K.sl[i].ddc >= 0;
                say("%d of %d slices; %.0f datagrams/s, %llu lost, %llu gaps, %llu late blocks; %llu blocks, %llu of zeros; "
                    "%llu snapshots; ADC clock %.3f Hz (%s)", live, K.nsl, (ks.datagrams - last_dg) / (t - t_log),
                    ks.lost - last_lost, gaps - last_gaps, forced - last_forced, (unsigned long long) K.blocks,
                    (unsigned long long) K.zero_blocks, (unsigned long long) K.snaps, adc_hz(),
                    tm.src == 2 ? "GPS" : tm.src == 1 ? "system clock" : "nominal");
            }
            last_dg = ks.datagrams; last_lost = ks.lost; last_forced = forced; last_gaps = gaps;
            t_log = t;
        }
    }
    /* stopping: the slices go */
    if (cstate == C_RUNNING) {
        for (int i = 0; i < K.nsl; i++) if (K.sl[i].sent) ko_request(kid(i), 2, 0, 0, 0, 0, -1);
        if (K.snapshots) ko_request(0, 5, 0, 0, 0, 0, -1);
    }
    disconnect("stopping");
    return NULL;
}

/* ---- configuration: the bands ---- */
/* `bands`: items separated by spaces or commas, each
 *   a name (2200m .. 10m), `ham` (every band 2200 m to 10 m, 10 m as 28.0-28.2 MHz: docs/use-cases.html's skim),
 *   lo-hi (7.0M-7.2M, 5.9M-6.2M) or centre/width (14.074M/50k),
 * optionally followed by options, each after a colon: spi or lanes (its link), 8, 10, 12, 14 or 16 (its bits). */
#define HAM_PRESET "2200m 630m 160m 80m 60m 40m 30m 20m 17m 15m 12m 28.0M-28.2M"
static int band_add(double lo, double hi, int bits, int route, char *err, size_t errlen)
{
    if (K.nbands == 32) { snprintf(err, errlen, "at most 32 bands"); return -1; }
    K.bands_lo[K.nbands] = lo; K.bands_hi[K.nbands] = hi; K.bands_bits[K.nbands] = bits; K.bands_route[K.nbands] = route;
    K.nbands++;
    return 0;
}
static int band_item(char *tok, char *err, size_t errlen)
{
    int bits = 0, route = -1;
    char *opt = strchr(tok, ':');
    if (opt) {
        *opt++ = 0;
        for (char *sv = NULL, *o = strtok_r(opt, ":", &sv); o; o = strtok_r(NULL, ":", &sv)) {
            if (!strcasecmp(o, "spi")) route = 1;
            else if (!strcasecmp(o, "lanes")) route = 2;
            else if (!strcasecmp(o, "auto")) route = 0;
            else if (!strcmp(o, "8") || !strcmp(o, "10") || !strcmp(o, "12") || !strcmp(o, "14") || !strcmp(o, "16")) bits = atoi(o);
            else { snprintf(err, errlen, "band '%s': option '%s' is not spi, lanes, auto or 8/10/12/14/16 (bits)", tok, o); return -1; }
        }
    }
    if (!strcasecmp(tok, "ham")) {
        char h[] = HAM_PRESET;
        for (char *sv = NULL, *t = strtok_r(h, " ", &sv); t; t = strtok_r(NULL, " ", &sv)) {
            char one[64]; snprintf(one, sizeof one, "%s", t);
            const int n0 = K.nbands;
            if (band_item(one, err, errlen) < 0) return -1;
            for (int i = n0; i < K.nbands; i++) { K.bands_bits[i] = bits; K.bands_route[i] = route; }
        }
        return 0;
    }
    for (size_t i = 0; i < sizeof Band_names / sizeof Band_names[0]; i++)
        if (!strcasecmp(tok, Band_names[i].name)) return band_add(Band_names[i].lo, Band_names[i].hi, bits, route, err, errlen);
    char *dash = strchr(tok + 1, '-'), *slash = strchr(tok, '/');
    double lo, hi;
    if (slash) {
        *slash = 0;
        const double c = parse_frequency(tok, false), w = parse_frequency(slash + 1, false);
        if (!(c > 0 && w > 0)) { snprintf(err, errlen, "band '%s/%s': centre/width, e.g. 14.074M/50k", tok, slash + 1); return -1; }
        lo = c - w / 2; hi = c + w / 2;
    } else if (dash) {
        *dash = 0;
        lo = parse_frequency(tok, false); hi = parse_frequency(dash + 1, false);
        if (!(lo >= 0 && hi > lo)) { snprintf(err, errlen, "band '%s-%s': lo-hi with hi above lo, e.g. 5.9M-6.2M", tok, dash + 1); return -1; }
    } else {
        snprintf(err, errlen, "band '%s': a band name (2200m .. 10m), ham, lo-hi (5.9M-6.2M) or centre/width (14.074M/50k)", tok);
        return -1;
    }
    if (lo < 0) lo = 0;
    return band_add(lo, hi, bits, route, err, errlen);
}
static int parse_bands(const char *spec, char *err, size_t errlen)
{
    char b[2048]; snprintf(b, sizeof b, "%s", spec);
    K.nbands = 0;
    for (char *save = NULL, *tok = strtok_r(b, " ,\t", &save); tok; tok = strtok_r(NULL, " ,\t", &save))
        if (band_item(tok, err, errlen) < 0) return -1;
    if (!K.nbands) { snprintf(err, errlen, "no bands"); return -1; }
    /* sorted, and merged where they overlap or nearly touch (the first one's options kept) */
    for (int a = 1; a < K.nbands; a++)
        for (int c = a; c > 0 && K.bands_lo[c - 1] > K.bands_lo[c]; c--) {
            double t = K.bands_lo[c]; K.bands_lo[c] = K.bands_lo[c - 1]; K.bands_lo[c - 1] = t;
            t = K.bands_hi[c]; K.bands_hi[c] = K.bands_hi[c - 1]; K.bands_hi[c - 1] = t;
            int u = K.bands_bits[c]; K.bands_bits[c] = K.bands_bits[c - 1]; K.bands_bits[c - 1] = u;
            u = K.bands_route[c]; K.bands_route[c] = K.bands_route[c - 1]; K.bands_route[c - 1] = u;
        }
    int n = 0;
    for (int a = 0; a < K.nbands; a++) {
        if (n && K.bands_lo[a] <= K.bands_hi[n - 1] + 4 * TAPER_HZ) {
            if (K.bands_hi[a] > K.bands_hi[n - 1]) K.bands_hi[n - 1] = K.bands_hi[a];
            if (!K.bands_bits[n - 1]) K.bands_bits[n - 1] = K.bands_bits[a];
            if (K.bands_route[n - 1] < 0) K.bands_route[n - 1] = K.bands_route[a];
        } else {
            K.bands_lo[n] = K.bands_lo[a]; K.bands_hi[n] = K.bands_hi[a];
            K.bands_bits[n] = K.bands_bits[a]; K.bands_route[n] = K.bands_route[a]; n++;
        }
    }
    K.nbands = n;
    return 0;
}
static int smooth7(long n)
{
    if (n < 1) return 0;
    for (int p = 2; p <= 7; p++) while (n % p == 0) n /= p;
    return n == 1;
}
static long gcd_l(long a, long b) { while (b) { const long t = a % b; a = b; b = t; } return a; }

/* the slices: one per band, or the fewest pieces of one width that cover it, overlapping by XFADE_HZ */
static int plan(char *err, size_t errlen)
{
    const double maxw = K.adc_nom / (2.0 * 18) * MAX_SLICE_FRAC * 0.8;     /* (R 18 is kbridge's widest) */
    K.nsl = 0;
    for (int bi = 0; bi < K.nbands; bi++) {
        const double lo = K.bands_lo[bi], hi = K.bands_hi[bi];
        if (hi > K.fs / 2 - 2 * TAPER_HZ) { snprintf(err, errlen, "band %.3f-%.3f MHz: above %.3f MHz", lo / 1e6, hi / 1e6, (K.fs / 2 - 2 * TAPER_HZ) / 1e6); return -1; }
        const int pieces = (int) ceil((hi - lo - XFADE_HZ) / (maxw - XFADE_HZ - 2 * TAPER_HZ));
        const int np = pieces < 1 ? 1 : pieces;
        const double step = (hi - lo) / np;
        for (int p = 0; p < np; p++) {
            if (K.nsl == KO_SLICES) { snprintf(err, errlen, "the bands need more than %d slices", KO_SLICES); return -1; }
            slice_t *s = &K.sl[K.nsl];
            memset(s, 0, sizeof *s);
            s->lo = lo + p * step; s->hi = lo + (p + 1) * step;
            s->tlo = p ? s->lo - XFADE_HZ / 2 : s->lo - TAPER_HZ;
            s->thi = p < np - 1 ? s->hi + XFADE_HZ / 2 : s->hi + TAPER_HZ;
            if (s->tlo < 0) s->tlo = 0;
            s->below = p ? K.nsl - 1 : -1;
            s->bits = K.bands_bits[bi] ? K.bands_bits[bi] : K.bits;      /* (0: chosen in fit()) */
            s->route = K.bands_route[bi] >= 0 ? K.bands_route[bi] : K.route;
            if (np > 1) snprintf(s->name, sizeof s->name, "%.3f-%.3f MHz (%d/%d)", lo / 1e6, hi / 1e6, p + 1, np);
            else snprintf(s->name, sizeof s->name, "%.3f-%.3f MHz", lo / 1e6, hi / 1e6);
            /* the centre on the bin grid; the bins it writes; what it asks of kbridge */
            s->bc = lround((s->tlo + s->thi) / 2 / K.df);
            s->fc = s->bc * K.df;
            s->b0 = lround(ceil(s->tlo / K.df)); s->nb = (int) (lround(floor(s->thi / K.df)) - s->b0 + 1);
            const double half = fmax(s->fc - s->b0 * K.df, (s->b0 + s->nb - 1) * K.df - s->fc);
            s->ask_w = 2 * half + 2 * K.df;
            /* below 104 kHz a slice needs one of DDCs 0..3; nearly that wide, it asks for 104 kHz and takes any DDC */
            if (s->ask_w < WIDE_MIN_HZ && s->ask_w > 0.75 * WIDE_MIN_HZ) s->ask_w = WIDE_MIN_HZ;
            /* the output rate: a multiple of the unit (so its block is radiod's), with room for the resampler's
             * transition band and an FFT size FFTW likes */
            long q = (long) ceil(fmax(1.15 * s->ask_w, s->ask_w + 4000) / K.unit);
            while (!smooth7(q * (K.N / K.G))) q++;
            s->fout = q * K.unit;
            s->l = (int) (q * (K.L / K.G)); s->m1 = (int) (q * (K.M1 / K.G)); s->n = s->l + s->m1;
            s->ddc = -1; s->src_ddc = -1; s->src_cfg = -1; s->corr = 1;
            K.nsl++;
        }
    }
    /* weights: a raised-cosine taper outside each band; complementary halves where two pieces overlap */
    for (int i = 0; i < K.nsl; i++) {
        slice_t *s = &K.sl[i];
        s->wt = malloc((size_t) s->nb * sizeof *s->wt);
        if (!s->wt) { snprintf(err, errlen, "out of memory"); return -1; }
        const int stitched_up = i + 1 < K.nsl && K.sl[i + 1].below == i;
        for (int j = 0; j < s->nb; j++) {
            const double f = (s->b0 + j) * K.df;
            double w = 1;
            /* the lower edge: a taper below the band, or the rising half of a crossfade lo +- XFADE_HZ / 2 */
            if (s->below >= 0) { if (f < s->lo + XFADE_HZ / 2) w = 0.5 - 0.5 * cos(M_PI * (f - (s->lo - XFADE_HZ / 2)) / XFADE_HZ); }
            else if (f < s->lo) w = 0.5 - 0.5 * cos(M_PI * (f - (s->lo - TAPER_HZ)) / TAPER_HZ);
            /* the upper edge: the falling half (the two halves sum to 1), or a taper above the band */
            if (stitched_up) { if (f > s->hi - XFADE_HZ / 2) w = 0.5 + 0.5 * cos(M_PI * (f - (s->hi - XFADE_HZ / 2)) / XFADE_HZ); }
            else if (f > s->hi) w = 0.5 + 0.5 * cos(M_PI * (f - s->hi) / TAPER_HZ);
            s->wt[j] = (float) fmin(1, fmax(0, w));
            s->pw_bins += f >= s->lo && f <= s->hi;
        }
        if (s->below >= 0) {                                /* bins shared with the slice below: added to its */
            const slice_t *lo = &K.sl[s->below];
            const long top = lo->b0 + lo->nb;
            s->nadd = top > s->b0 ? (int) (top - s->b0) : 0;
        }
    }
    return 0;
}

/* ---- what the slices cost on the links, as kbridge counts it ---- */
static double budget(void)                  /* kbridge's budget for host slices, bit/s */
{
    double b = K.max_bps > 0 ? K.max_bps : K.adc_nom > 124e6 ? 52e6 : K.adc_nom > 100e6 ? 900e6 : 84e6;    /* (a FlyDog's one link; a Web-888's Ethernet; a KiwiSDR's two) */
    if (K.spi_max > 0 && K.lanes_max > 0 && K.spi_max + K.lanes_max < b) b = K.spi_max + K.lanes_max;  /* (older kbridges said 87) */
    return b;
}
static double snap_cost(void) { return K.snapshots ? K.snap_bps : 0; }   /* (kbridge counts them in the same budget) */
static int planned_R(const slice_t *s)       /* kbridge's choice for the width asked: usable width = 0.8 x the rate */
{
    const double w = s->wide && s->ask_w < WIDE_MIN_HZ ? WIDE_MIN_HZ : s->ask_w;
    int R = (int) floor(K.adc_nom / 2 / (w / 0.8));
    return R > 511 ? 511 : R < 18 ? 18 : R;
}
static double slice_bps(const slice_t *s, int bits)
{
    return K.adc_nom / (2.0 * planned_R(s)) * 512.0 / samples_per_group(bits);    /* 16 words carry S complex samples */
}
/* the plan and, once kbridge has answered for every slice, what runs: as tables */
static const char *link_name(int route) { return route == 1 ? "SPI" : route == 2 ? "lanes" : "auto"; }
static void log_plan(void)
{
    double bps = snap_cost();
    for (int i = 0; i < K.nsl; i++) bps += slice_bps(&K.sl[i], K.sl[i].bits);
    char ddcs[48] = "";
    if (K.host_ddcs > 0) snprintf(ddcs, sizeof ddcs, " (and %d DDC%s)", K.host_ddcs, K.host_ddcs == 1 ? "" : "s");
    char snap[48] = "";
    if (snap_cost() > 0) snprintf(snap, sizeof snap, " (with %.1f for the snapshots)", snap_cost() / 1e6);
    say("plan: %d slice%s, %.1f Mbit/s%s of kbridge's %.0f%s", K.nsl, K.nsl == 1 ? "" : "s", bps / 1e6, snap, budget() / 1e6, ddcs);
    say("  slice  band (MHz)                 centre (kHz)  DDC: usable width, rate     R  bits  link    Mbit/s");
    for (int i = 0; i < K.nsl; i++) {
        const slice_t *s = &K.sl[i];
        const int R = planned_R(s);
        const double fs = K.adc_nom / (2.0 * R);
        char band[48]; snprintf(band, sizeof band, "%.4f-%.4f%s", s->lo / 1e6, s->hi / 1e6, strchr(s->name, '(') ? strchr(s->name, '(') - 1 : "");
        say("  %5d  %-26s %12.3f  %8.1f kHz, %7.1f kS/s %4d  %4d  %-6s %6.1f", i, band, s->fc / 1e3, 0.8 * fs / 1e3, fs / 1e3,
            R, s->bits, link_name(s->route), slice_bps(s, s->bits) / 1e6);
    }
    if (K.spi_max > 0 && K.lanes_max > 0) {
        double spi = K.snapshots && !K.snap_lanes ? K.snap_bps : 0, lan = K.snapshots && K.snap_lanes ? K.snap_bps : 0;
        int any = 0;
        for (int i = 0; i < K.nsl; i++) {
            const slice_t *s = &K.sl[i];
            if (s->route == 1) spi += slice_bps(s, s->bits); else if (s->route == 2) lan += slice_bps(s, s->bits); else any = 1;
        }
        if (!any) say("links: SPI %.1f of %.0f Mbit/s, lanes %.1f of %.0f", spi / 1e6, K.spi_max / 1e6, lan / 1e6, K.lanes_max / 1e6);
    }
    if (bps > budget()) say("that is more than kbridge has for host slices: it will refuse some (fewer or narrower bands, or fewer bits)");
    if (K.host_ddcs > 0 && K.nsl > K.host_ddcs)
        say("%d slices but the host may use %d DDCs (the Kiwi's [pool] host_ddcs): %d will not run (fewer bands, or merge "
            "neighbours into one range)", K.nsl, K.host_ddcs, K.nsl - K.host_ddcs);
}
static void log_running(void)
{
    double bps = snap_cost(); int up = 0;
    for (int i = 0; i < K.nsl; i++) {
        const slice_t *s = &K.sl[i];
        if (s->ddc < 0) continue;
        up++; bps += s->kR > 0 ? K.adc_nom / (2.0 * s->kR) * 512.0 / samples_per_group(s->kbits) : 0;
    }
    say("running: %d of %d slice%s, %.1f Mbit/s with the snapshots", up, K.nsl, K.nsl == 1 ? "" : "s", bps / 1e6);
    say("  slice  band (MHz)                 centre (kHz)  DDC: usable width, rate     R  bits  link    Mbit/s  DDC");
    for (int i = 0; i < K.nsl; i++) {
        const slice_t *s = &K.sl[i];
        char band[48]; snprintf(band, sizeof band, "%.4f-%.4f%s", s->lo / 1e6, s->hi / 1e6, strchr(s->name, '(') ? strchr(s->name, '(') - 1 : "");
        if (s->ddc < 0 || s->kR <= 0) { say("  %5d  %-26s %12.3f  not running: %s", i, band, s->fc / 1e3, s->refusal[0] ? s->refusal : "no answer yet"); continue; }
        const double fs = adc_hz() / (2.0 * s->kR);
        say("  %5d  %-26s %12.3f  %8.1f kHz, %7.1f kS/s %4d  %4d  %-6s %6.1f  %3d", i, band, s->freq / 1e3, 0.8 * fs / 1e3, fs / 1e3,
            s->kR, s->kbits, s->lanes ? "lanes" : "SPI", K.adc_nom / (2.0 * s->kR) * 512.0 / samples_per_group(s->kbits) / 1e6, s->ddc);
    }
}
/* Only DDCs 0..3 go narrower than 104 kHz. The driver asks for the narrow slices narrowest first, so the narrowest
 * four get them; plan the rest at 104 kHz from the start (as kbridge would grant them after refusing them narrow),
 * so that the plan, the bits and the links are worked out for what will run. */
static void plan_narrow(void)
{
    const int nn = K.narrow_ddcs > 0 ? K.narrow_ddcs : 4;
    int idx[KO_SLICES], n = 0;
    for (int i = 0; i < K.nsl; i++) if (K.sl[i].ask_w < WIDE_MIN_HZ && !K.sl[i].wide) idx[n++] = i;
    for (int a = 1; a < n; a++)                         /* narrowest first; ties keep their order (as when asking) */
        for (int b = a; b > 0 && K.sl[idx[b - 1]].ask_w > K.sl[idx[b]].ask_w; b--) { const int t = idx[b]; idx[b] = idx[b - 1]; idx[b - 1] = t; }
    if (n <= nn) return;
    char names[256] = ""; size_t o = 0;
    for (int k = nn; k < n; k++) {
        K.sl[idx[k]].wide = 1;
        if (o < sizeof names) o += (size_t) snprintf(names + o, sizeof names - o, "%s%s", k > nn ? ", " : "", K.sl[idx[k]].name);
    }
    say("%d bands are narrower than %.0f kHz, but only DDCs 0..%d go that narrow: the narrowest %d get them; %s take%s %.0f kHz",
        n, WIDE_MIN_HZ / 1e3, nn - 1, nn, names, n - nn == 1 ? "s" : "", WIDE_MIN_HZ / 1e3);
}
/* bits = auto: the most bits (12, 10 or 8) at which every slice fits kbridge's budget; bands with their own bits keep them */
static void fit(void)
{
    if (K.bits) return;
    static const int try_bits[] = { 12, 10, 8 };
    int chosen = 8;
    for (int t = 0; t < 3; t++) {
        double bps = snap_cost();
        for (int i = 0; i < K.nsl; i++) bps += slice_bps(&K.sl[i], K.sl[i].bits ? K.sl[i].bits : try_bits[t]);
        if (bps <= 0.97 * budget()) { chosen = try_bits[t]; break; }
    }
    int any = 0;
    for (int i = 0; i < K.nsl; i++) if (!K.sl[i].bits) { K.sl[i].bits = chosen; any = 1; }
    if (any) say("bits = auto: %d bits per sample%s", chosen, chosen < 12 ? " (12 would not fit)" : "");
}
/* link = auto: kbridge would put each slice on the emptier link as it comes, which can leave neither with room for the
 * last one. Knowing them all, choose the split here (every way, for up to 20 slices): the one leaving the most room on
 * the fuller link. If kbridge then says a link is full (its web users have DDCs too), that slice goes back to auto. */
static void pack_links(void)
{
    if (K.spi_max <= 0 || K.lanes_max <= 0) return;         /* (one link: nothing to choose) */
    int idx[32], n = 0;
    double spi0 = K.snapshots && !K.snap_lanes ? K.snap_bps : 0, lan0 = K.snapshots && K.snap_lanes ? K.snap_bps : 0;
    for (int i = 0; i < K.nsl; i++) {
        const slice_t *s = &K.sl[i];
        if (s->route == 1) spi0 += slice_bps(s, s->bits);
        else if (s->route == 2) lan0 += slice_bps(s, s->bits);
        else if (n < 20) idx[n++] = i;
    }
    if (!n) return;
    double best = -1e18; long bm = -1;
    for (long m = 0; m < 1L << n; m++) {
        double spi = spi0, lan = lan0;
        for (int k = 0; k < n; k++) {
            const double c = slice_bps(&K.sl[idx[k]], K.sl[idx[k]].bits);
            if (m >> k & 1) lan += c; else spi += c;
        }
        const double room = fmin(K.spi_max - spi, K.lanes_max - lan);
        if (room > best) { best = room; bm = m; }
    }
    if (best < 0) return;                                   /* (doesn't fit either way: leave it to kbridge) */
    for (int k = 0; k < n; k++) { K.sl[idx[k]].route = bm >> k & 1 ? 2 : 1; K.sl[idx[k]].packed = 1; }
}

/* ---- entry points ---- */
/* Attach to kbridge (the session the driver then keeps) and read its info record: radiod sizes its input filter from
 * the board's ADC clock before the driver starts. kbridge reads a host's requests once its UDP hello has arrived. */
static int attach(double timeout)
{
    const double t_end = now_s() + timeout;
    int asked = 0;
    if (start_connect() < 0) return -1;
    while (now_s() < t_end && cstate != C_IDLE && !K.have_info) {
        struct pollfd pf = { ctl, cstate == C_CONNECTING ? POLLOUT : POLLIN, 0 };
        poll(&pf, 1, 100);
        const double t = now_s();
        if (pf.revents) ctl_event();
        ctl_timeouts(t);
        if (cstate == C_RUNNING) {
            udp_hello(t);
            if (!asked) { ko_request(0, 10, 0, 0, 0, 0, -1); asked = 1; }
        }
    }
    if (K.have_info) { got_data = 0; return 0; }            /* (the UDP hello goes on until data comes) */
    if (cstate != C_IDLE) disconnect("no info record");
    return -1;
}

int kiwi_setup(struct frontend * const frontend, dictionary const * const dictionary, char const * const section)
{
    assert(dictionary != NULL);
    {
        char const *device = config_getstring(dictionary, section, "device", section);
        if (strcasecmp(device, "kiwi") != 0) return -1;
    }
    config_validate_section(stderr, dictionary, section, Kiwi_keys, NULL);
    memset(&K, 0, sizeof K);
    K.fe = frontend;
    frontend->context = &K;
    char err[400];
    {
        const char *a = config_getstring(dictionary, section, "address", NULL);
        if (!a || !*a) { say("address = (the Kiwi running kbridge) is required in [%s]", section); return -1; }
        snprintf(K.host, sizeof K.host, "%s", a);
        K.port = 9073;
        char *colon = strrchr(K.host, ':');
        if (colon && strchr(K.host, ':') == colon) { *colon = 0; K.port = atoi(colon + 1); }
        if (K.host[0] == '[') { memmove(K.host, K.host + 1, strlen(K.host)); char *e = strchr(K.host, ']'); if (e) { if (e[1] == ':') K.port = atoi(e + 2); *e = 0; } }
    }
    {
        const char *b = config_getstring(dictionary, section, "bands", NULL);
        if (!b) { say("bands = (band names or lo-hi ranges) is required in [%s]", section); return -1; }
        if (parse_bands(b, err, sizeof err) < 0) { say("bands: %s", err); return -1; }
    }
    {
        const char *bs = config_getstring(dictionary, section, "bits", "auto");
        K.bits = !strcasecmp(bs, "auto") ? 0 : atoi(bs);
        if (K.bits != 0 && K.bits != 8 && K.bits != 10 && K.bits != 12 && K.bits != 14 && K.bits != 16) { say("bits = %s: auto, 8, 10, 12, 14 or 16", bs); return -1; }
    }
    {
        const char *l = config_getstring(dictionary, section, "link", "auto");
        K.route = !strcasecmp(l, "spi") ? 1 : !strcasecmp(l, "lanes") ? 2 : 0;
        if (K.route == 0 && strcasecmp(l, "auto")) { say("link = %s: auto, spi or lanes", l); return -1; }
    }
    K.gain = config_getint(dictionary, section, "gain", -1);
    if (K.gain > 8) { say("gain = %d: 0..8", K.gain); return -1; }
    K.keep = config_getboolean(dictionary, section, "keep-slices", false);
    K.snapshots = config_getboolean(dictionary, section, "snapshots", true);
    K.ddc_gain_db = config_getdouble(dictionary, section, "ddc-gain", NAN);

    {
        const char *p = config_getstring(dictionary, section, "samprate", NULL);
        const double sr = p ? parse_frequency(p, false) : 0;
        if (attach(8) == 0) {
            if (sr > 0 && fabs(sr - K.adc_nom) > 1) say("samprate = %s ignored: this board's ADC clock is %.6f MHz", p, K.adc_nom / 1e6);
        } else if (sr > 0) {                                /* (the Kiwi away: what the config says; the driver connects later) */
            K.adc_nom = NOMINAL(sr);
            K.adc_bits = sr > 100e6 ? 16 : 14;
            say("kbridge at %s:%d not answering: going on with samprate = %s (a %s)", K.host, K.port, p, sr > 127e6 ? "Web-888" : sr > 124e6 ? "FlyDog" : sr > 100e6 ? "Web-888" : "KiwiSDR");
        } else {
            say("kbridge at %s:%d not answering (or another host is attached); with samprate = 66666600 (a KiwiSDR), "
                "122880000 (a Web-888) or 125000000 (a FlyDog) in [%s], radiod starts anyway and the driver keeps trying", K.host, K.port, section);
            return -1;
        }
    }
    if (isnan(K.ddc_gain_db)) K.ddc_gain_db = ddc_gain_design_db(K.adc_bits);
    K.fs = K.adc_nom;
    frontend->samprate = K.fs;
    frontend->isreal = true;
    frontend->bitspersample = K.adc_bits;
    frontend->frequency = 0;
    frontend->min_IF = 0;
    frontend->max_IF = (float) (K.fs / 2);
    frontend->lock = true;
    frontend->direct_conversion = false;
    frontend->calibrate = 0;
    frontend->rf_gain = 0; frontend->rf_atten = 0; frontend->rf_agc = false;
    frontend->rf_level_cal = config_getfloat(dictionary, section, "gaincal", 0);
    {
        const char *p = config_getstring(dictionary, section, "description", NULL);
        if (p) snprintf(frontend->description, sizeof frontend->description, "%s", p);
        else snprintf(frontend->description, sizeof frontend->description, "kiwi %s", K.host);
    }
    say("kbridge %s:%d, %s, ADC %.6f MHz %d-bit; %d band%s, snapshots %s", K.host, K.port,
        K.board[0] ? K.board : "board?", K.adc_nom / 1e6, K.adc_bits, K.nbands, K.nbands == 1 ? "" : "s",
        K.snapshots ? "on" : "off");
    return 0;
}

int kiwi_startup(struct frontend * const frontend)
{
    if (K.started) return 0;
    struct filter_in *f = &frontend->in;
    if (f->in_type != REAL || !f->nd || !f->fdomain[0]) { say("radiod's input filter is not set up as expected"); return -1; }
    K.L = f->ilen; K.M1 = f->impulse_length - 1; K.N = f->points; K.bins = f->bins; K.nd = f->nd;
    K.df = K.fs / K.N;
    K.G = gcd_l(K.L, K.M1);
    K.unit = K.fs / K.G;
    if (K.L + K.M1 != K.N || K.unit > 5000) {
        say("radiod's block (L %d, M - 1 %d) gives slices no usable rate: use the default blocktime and overlap", K.L, K.M1);
        return -1;
    }
    char err[256];
    if (plan(err, sizeof err) < 0) { say("%s", err); return -1; }
    /* the blocks: zeros everywhere, once (only the bands' bins are ever written) */
    for (int i = 0; i < K.nd; i++) memset(f->fdomain[i], 0, (size_t) K.bins * sizeof *f->fdomain[i]);
    for (int i = 0; i < K.nsl; i++) {
        slice_t *s = &K.sl[i];
        uint64_t cap = 1; while (cap < (uint64_t) (2 * s->fout)) cap <<= 1;
        s->ring = calloc(cap, sizeof *s->ring); s->mask = cap - 1;
        s->fin = fftwf_alloc_complex((size_t) s->n); s->fo = fftwf_alloc_complex((size_t) s->n);
        if (!s->ring || !s->fin || !s->fo) { say("out of memory"); return -1; }
        s->plan = plan_complex(s->n, s->fin, s->fo, FFTW_FORWARD, false);
        if (!s->plan) { say("no FFT plan for %d points", s->n); return -1; }
    }
    plan_narrow();
    fit();
    pack_links();
    log_plan();
    if (Verbose)
        for (int i = 0; i < K.nsl; i++)
            say("slice %d: resampled to %.1f kS/s, %d-point FFTs, %d bins", i, K.sl[i].fout / 1e3, K.sl[i].n, K.sl[i].nb);
    say("resampler: %s", rs_pick());
    if (K.snapshots) {
        K.snap_win = fftwf_alloc_real(SNAP_N); K.snap_in = fftwf_alloc_real(SNAP_N); K.snap_out = fftwf_alloc_complex(SNAP_N / 2 + 1);
        for (int i = 0; i < SNAP_N; i++) K.snap_win[i] = (float) (0.5 - 0.5 * cos(2 * M_PI * i / SNAP_N));
        for (int i = 0; i < SNAP_EDGE; i++) K.snap_edge[i] = (float) (0.5 - 0.5 * cos(M_PI * (i + 0.5) / SNAP_EDGE));
        K.snap_plan = plan_r2c(SNAP_N, K.snap_in, K.snap_out, false);
        K.snap_id = -1;
    }
    for (int d = 0; d < 16; d++) ddc[d].slice = -1;
    pend = calloc(WIN, sizeof *pend);
    rxbuf = malloc((size_t) BATCH * DG_MAX);
    if (!pend || !rxbuf) { say("out of memory"); return -1; }
    K.j_base = f->next_jobnum;
    K.blk_next = 0;
    atomic_store(&K.run, 1);
    pthread_create(&K.thread, NULL, kiwi_thread, NULL);
    K.started = 1;
    say("started: %d slices into radiod's %d-point blocks (%.0f Hz bins)", K.nsl, K.N, K.df);
    return 0;
}

int kiwi_shutdown(struct frontend * const frontend)
{
    (void) frontend;
    if (!K.started) return 0;
    atomic_store(&K.run, 0);
    pthread_join(K.thread, NULL);
    K.started = 0;
    return 0;
}

/* the whole span is always there: nothing to tune */
double kiwi_tune(struct frontend * const frontend, double const freq)
{
    (void) freq;
    return frontend->frequency;
}
