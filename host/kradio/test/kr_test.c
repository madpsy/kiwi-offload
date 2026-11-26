/* kr_test: kradio end to end, against a fake kbridge, read back through sharedmem.h as a consumer would.
 *
 *   kr_test <kradio binary> [seconds]
 *
 * The fake kbridge speaks the real protocol (KOC2 preamble, KOQ1 requests, KOS1 replies, KOT1 time frames, KOD1
 * datagrams carrying KOW2 SPI words and KOL2 lanes records, a KWF1 waterfall frame of an odd length now and then) and
 * runs its ADC 3 ppm fast. Each DDC makes a tone whose phase follows absolute time (ADC ticks), so a consumer that
 * knows when each sample was captured knows exactly what it must hold. Three consumers:
 *   A: 240 kS/s, 12-bit, SPI       (decimation 138: resampled down a little)
 *   B: 48 kS/s, 16-bit, lanes      (R 511 on a narrow DDC: resampled down)
 *   C: 1.536 MS/s, 8-bit, lanes    (R 22: resampled up)
 * Events: one datagram dropped (loss -> resync -> SYNC-placed zeros), A retuned. Checked per 4096-sample block, from
 * the capture times kradio publishes: the gain (|g| = 1), the timing (arg g -> ns), the SNR; plus the zero-filled
 * gap being reported, the slices deleted when the consumers let go.
 */
#define _GNU_SOURCE 1
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <complex.h>
#include <errno.h>
#include <signal.h>
#include <unistd.h>
#include <fcntl.h>
#include <poll.h>
#include <time.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <sys/resource.h>
#include "../sharedmem.h"

#define ADC_NOM 66666600.0
#define RECONNECT_AT 5.5                    /* s: the fake kbridge drops the host (and its slices), as when the Kiwi goes away */
#define ADC_TRUE (ADC_NOM * (1 + 3e-6))
#define AMP 16384.0
#define BLK 4096

static double mono(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec * 1e-9; }
static double t0;                           /* monotonic time of ADC tick 0 */
static int64_t t0_utc_ns;                   /* UTC of tick 0 (whole seconds: exact in KOT1's double) */
static uint64_t now_tick(void) { return (uint64_t) ((mono() - t0) * ADC_TRUE); }
static int fails;
#define CHECK(c, ...) do { if (c) printf("PASS "); else { printf("FAIL "); fails++; } printf(__VA_ARGS__); putchar('\n'); } while (0)

/* ---- the fake kbridge ---- */
static int lsock, usock, csock = -1;
static struct sockaddr_in client; static int have_client;
typedef struct {
    int on, slice, R, M, S, lanes, gain, cfg_epoch;
    double fc, tone;                        /* centre, the tone's absolute frequency */
    uint64_t rt, k, gcount;                 /* release tick, next sample, next data group */
} fddc_t;
static fddc_t fd_[16];
static int deleted[16];
static int64_t retune_ns[16];               /* per slice: UTC of the retuned configuration's first sample */
static int code_of(int M) { return M == 10 ? 1 : M == 8 ? 2 : M == 14 ? 3 : M == 16 ? 4 : 0; }
static int spg(int M) { return M == 10 ? 25 : M == 8 ? 31 : M == 14 ? 18 : M == 16 ? 15 : 21; }

/* the outgoing byte stream, cut into KOD1 datagrams */
static uint8_t out[1 << 20]; static size_t out_n; static int frame_start = -1;
static uint32_t dseq; static int drop_next;
static void dg_flush(int all)
{
    while (out_n >= 1460 || (all && out_n)) {
        size_t len = out_n < 1460 ? out_n : 1460;
        uint8_t d[1472];
        uint32_t m = 0x31444F4B; memcpy(d, &m, 4); memcpy(d + 4, &dseq, 4); dseq++;
        uint16_t first = frame_start >= 0 && (size_t) frame_start < len ? (uint16_t) frame_start : 0xFFFF, l = (uint16_t) len;
        memcpy(d + 8, &first, 2); memcpy(d + 10, &l, 2); memcpy(d + 12, out, len);
        if (drop_next) drop_next = 0;
        else if (have_client) sendto(usock, d, 12 + len, 0, (struct sockaddr *) &client, sizeof client);
        memmove(out, out + len, out_n - len); out_n -= len;
        frame_start = frame_start >= 0 && (size_t) frame_start >= len ? frame_start - (int) len : -1;
    }
}
static void frame(const void *b, size_t n)  /* one frame into the byte stream (marks its start) */
{
    if (frame_start < 0) frame_start = (int) out_n;
    memcpy(out + out_n, b, n); out_n += n;
    dg_flush(0);
}
/* words of each path, framed every few ms */
static uint32_t spi_w[1 << 16], lan_w[1 << 16]; static size_t spi_n, lan_n; static uint32_t spi_idx, lan_idx, fseq;
static void flush_paths(void);
static void put_group(const uint32_t *g, int lanes)
{
    uint32_t *w = lanes ? lan_w : spi_w; size_t *n = lanes ? &lan_n : &spi_n;
    if (*n + 16 > sizeof spi_w / sizeof spi_w[0]) flush_paths();   /* a slow machine (a Pi): full before the next tick */
    memcpy(w + *n, g, 64); *n += 16;
}
static void flush_paths(void)
{
    if (spi_n) {
        uint8_t h[24] = { 0 }; uint32_t m = 0x32574F4B, nw = (uint32_t) spi_n;
        memcpy(h, &m, 4); memcpy(h + 4, &fseq, 4); fseq++; memcpy(h + 16, &spi_idx, 4); memcpy(h + 20, &nw, 4);
        static uint8_t f[24 + 4 * (1 << 16)];
        memcpy(f, h, 24); memcpy(f + 24, spi_w, 4 * spi_n); frame(f, 24 + 4 * spi_n);
        spi_idx += nw; spi_n = 0;
    }
    for (size_t o = 0; o < lan_n; ) {       /* lanes records: 3 words per slot, 10 three-bit samples per packed word */
        size_t words = lan_n - o; if (words > 3 * 1200) words = 3 * 1200;
        uint32_t nslots = (uint32_t) ((words + 2) / 3), nsamp = 32 * nslots, nw = (nsamp + 9) / 10;
        static uint32_t sw[3 * 1200 + 3], pk[4096];
        memset(sw, 0, sizeof sw); memcpy(sw, lan_w + o, 4 * words);
        memset(pk, 0, sizeof pk);
        for (uint32_t s = 0; s < nsamp; s++) {
            uint32_t sl = s / 32, b = s % 32, v = 0;
            for (int c = 0; c < 3; c++) v |= ((sw[3 * sl + c] >> (31 - b)) & 1) << c;
            pk[s / 10] = (pk[s / 10] << 3) | v;
        }
        uint8_t h[28] = { 0 }; uint32_t m = 0x324C4F4B, avail = (uint32_t) words; uint16_t ns = (uint16_t) nslots;
        memcpy(h, &m, 4); memcpy(h + 4, &fseq, 4); fseq++; memcpy(h + 8, &ns, 2); memcpy(h + 12, &avail, 4);
        memcpy(h + 16, &lan_idx, 4); memcpy(h + 20, &nsamp, 4); memcpy(h + 24, &nw, 4);
        static uint8_t f[28 + 4 * 4096];
        memcpy(f, h, 28); memcpy(f + 28, pk, 4 * nw); frame(f, 28 + 4 * nw);
        lan_idx += (uint32_t) words; o += words;
    }
    lan_n = 0;
}
static void marker(int d)
{
    fddc_t *x = &fd_[d];
    uint32_t cfg = x->on ? (uint32_t) x->R | ((uint32_t) code_of(x->M) << 19) | (1u << 22) | ((uint32_t) x->lanes << 23) : 0;
    uint32_t g[16] = { 0 };
    g[0] = ((uint32_t) ((d << 4) | 15) << 24) | ((uint32_t) (x->cfg_epoch++ & 0xff) << 16) | (cfg >> 8);
    g[1] = ((cfg & 0xff) << 24) | (uint32_t) ((x->rt >> 32) & 0xffff);
    g[2] = (uint32_t) x->rt;
    put_group(g, x->lanes);
}
static void data_group(int d)
{
    fddc_t *x = &fd_[d];
    if (x->gcount && x->gcount % 128 == 0) {
        uint32_t s[16] = { 0 }; s[0] = ((uint32_t) ((d << 4) | 14) << 24) | (uint32_t) (x->gcount & 0xffff);
        put_group(s, x->lanes);
    }
    int v[64]; double mx = 0;
    /* the tone at absolute time: exact at the group's first sample, then rotated sample by sample */
    const double f = x->tone - x->fc;
    double complex z = AMP * cexp(I * 2 * M_PI * f * ((double) (x->rt + 2 * (uint64_t) x->R * x->k) / ADC_TRUE));
    const double complex rot = cexp(I * 2 * M_PI * f * (2.0 * x->R / ADC_TRUE));
    for (int n = 0; n < x->S; n++, z *= rot) {
        v[2 * n] = (int) lrint(cimag(z)); v[2 * n + 1] = (int) lrint(creal(z));     /* field 2n: im, 2n + 1: re */
        if (fabs(creal(z)) > mx) mx = fabs(creal(z));
        if (fabs(cimag(z)) > mx) mx = fabs(cimag(z));
    }
    int e = 0; while (e < 8 && mx / (1 << e) > (1 << (x->M - 1)) - 1) e++;
    uint32_t g[16] = { 0 };
    uint64_t acc = (uint64_t) ((d << 4) | e); int nb = 8, wi = 0;      /* MSB-first bit writer */
    const long lo = -(1L << (x->M - 1)), hi = (1L << (x->M - 1)) - 1;
    for (int fi = 0; fi < 2 * x->S; fi++) {
        long m = lrint((double) v[fi] / (1 << e)); if (m < lo) m = lo; if (m > hi) m = hi;
        acc = (acc << x->M) | ((uint64_t) m & ((1u << x->M) - 1)); nb += x->M;
        if (nb >= 32) { g[wi++] = (uint32_t) (acc >> (nb - 32)); nb -= 32; }
    }
    if (nb && wi < 16) g[wi] = (uint32_t) (acc << (32 - nb));
    put_group(g, x->lanes);
    x->k += (uint64_t) x->S; x->gcount++;
}
static void slice_msg(int slice, int d, int status, const char *msg)
{
    uint8_t f[116] = { 0 }; uint32_t m = 0x31534F4B, dd = d < 0 ? 0xff : (uint32_t) d, st = (uint32_t) status;
    memcpy(f, &m, 4); memcpy(f + 4, &slice, 4); memcpy(f + 8, &dd, 4); memcpy(f + 16, &st, 4);
    if (d >= 0) {
        uint32_t rel = (uint32_t) fd_[d].cfg_epoch;        /* (the epoch its next marker carries, as kbridge's rel) */
        memcpy(f + 12, &rel, 4);
        uint32_t R = (uint32_t) fd_[d].R, gain = 4, ln = (uint32_t) fd_[d].lanes, bits = (uint32_t) fd_[d].M;
        double fr = fd_[d].fc, fs = ADC_NOM / fd_[d].R / 2;
        memcpy(f + 20, &R, 4); memcpy(f + 24, &gain, 4); memcpy(f + 28, &ln, 4); memcpy(f + 32, &bits, 4);
        memcpy(f + 36, &fr, 8); memcpy(f + 44, &fs, 8);
    }
    snprintf((char *) f + 52, 64, "%s", msg);
    frame(f, sizeof f);
}
static void time_frame(void)
{
    uint8_t f[48] = { 0 }; uint32_t m = 0x31544F4B, src = 2; uint64_t mt = 0; double mu = t0_utc_ns / 1e9, adc = ADC_TRUE;
    memcpy(f, &m, 4); memcpy(f + 4, &src, 4); memcpy(f + 8, &mt, 8); memcpy(f + 16, &mu, 8); memcpy(f + 24, &adc, 8);
    frame(f, sizeof f);
}
static void waterfall_frame(void)           /* an odd length: the frames after it are not 4-byte aligned */
{
    static uint8_t f[28 + 1001];
    uint32_t m = 0x3146574B, len = 1001; memcpy(f, &m, 4); memcpy(f + 24, &len, 4);
    frame(f, sizeof f);
}
static double tone_of[16];                  /* per slice: the tone each consumer's test sets */
static void request(const uint8_t *q)
{
    uint32_t slice, op, gain, route, bits; double cen, w;
    memcpy(&slice, q + 4, 4); memcpy(&op, q + 8, 4); memcpy(&gain, q + 12, 4); memcpy(&route, q + 16, 4);
    memcpy(&bits, q + 20, 4); memcpy(&cen, q + 24, 8); memcpy(&w, q + 32, 8);
    if (op == 9) { slice_msg(255, -1, 0, "time frames on"); time_frame(); return; }
    int cur = -1; for (int d = 0; d < 13; d++) if (fd_[d].on && fd_[d].slice == (int) slice) cur = d;
    if (op == 2) {
        if (cur < 0) { slice_msg((int) slice, -1, 2, "no such slice"); return; }
        fd_[cur].on = 0; marker(cur); slice_msg((int) slice, cur, 1, "deleted"); deleted[slice] = 1;
        return;
    }
    if (op != 1) return;
    if (cur >= 0 && w <= 0) {               /* a retune: the DDC restarts 1.8 ms on */
        fd_[cur].fc = cen; fd_[cur].rt = now_tick() + (uint64_t) (0.0018 * ADC_TRUE); fd_[cur].k = 0; fd_[cur].gcount = 0;
        retune_ns[slice] = t0_utc_ns + llround((double) fd_[cur].rt / ADC_TRUE * 1e9);
        marker(cur); slice_msg((int) slice, cur, 0, "changed");
        return;
    }
    int R = (int) floor(ADC_NOM / 2 / (w / 0.8)); if (R > 511) R = 511;
    if (R < 18) { slice_msg((int) slice, -1, 2, "too wide"); return; }
    int d = -1;
    for (int k = R > 256 ? 0 : 4; k < 13 && d < 0; k++) if (!fd_[k].on) d = k;
    if (d < 0) { slice_msg((int) slice, -1, 2, R > 256 ? "no narrow-capable DDC (0..3) free" : "no DDC free"); return; }
    fddc_t *x = &fd_[d];
    const int ep = x->cfg_epoch;
    memset(x, 0, sizeof *x);
    x->cfg_epoch = ep;
    x->on = 1; x->slice = (int) slice; x->R = R; x->M = bits ? (int) bits : 12; x->S = spg(x->M);
    x->lanes = route == 2; x->fc = cen; x->tone = tone_of[slice];
    x->rt = now_tick() + (uint64_t) (0.002 * ADC_TRUE);
    slice_msg((int) slice, d, 0, "created"); marker(d);
}
static void fake_poll(double t)
{
    if (csock < 0) {
        int c = accept(lsock, NULL, NULL);
        if (c >= 0) {
            char hello[17]; size_t got = 0;
            while (got < 17) { ssize_t r = recv(c, hello + got, 17 - got, 0); if (r <= 0) break; got += (size_t) r; }
            uint8_t pre[264] = { 0 }; uint32_t m = 0x32434F4B, nch = 13 | (1u << 16);
            memcpy(pre, &m, 4); memcpy(pre + 4, &nch, 4); send(c, pre, sizeof pre, 0);
            fcntl(c, F_SETFL, O_NONBLOCK); csock = c;
        }
    }
    char hb[32]; struct sockaddr_in src; socklen_t sl = sizeof src;
    while (recvfrom(usock, hb, sizeof hb, MSG_DONTWAIT, (struct sockaddr *) &src, &sl) >= 16) { client = src; have_client = 1; sl = sizeof src; }
    if (csock >= 0) {
        static uint8_t qb[4096]; static size_t qn;
        ssize_t r = recv(csock, qb + qn, sizeof qb - qn, MSG_DONTWAIT);
        if (r > 0) qn += (size_t) r;
        while (qn >= 40) {
            uint32_t m; memcpy(&m, qb, 4);
            size_t len = m == 0x314C4F4B ? 80 : 40;
            if (qn < len) break;
            if (m == 0x31514F4B) request(qb);
            memmove(qb, qb + len, qn - len); qn -= len;
        }
    }
    const uint64_t T = now_tick();
    for (int d = 0; d < 13; d++) {
        fddc_t *x = &fd_[d];
        while (x->on && x->rt + 2 * (uint64_t) x->R * (x->k + (uint64_t) x->S) <= T) data_group(d);
    }
    static double t_frames, t_time, t_wf;
    if (t - t_frames >= 0.002) { t_frames = t; flush_paths(); dg_flush(1); }
    if (t - t_time >= 1) { t_time = t; time_frame(); }
    if (t - t_wf >= 0.1) { t_wf = t; waterfall_frame(); }
}

/* ---- the consumers ---- */
typedef struct {
    const char *name; double rate, width, fc, tone, fc2; const char *options; int min_snr;
    int slot; uint32_t token; sm_reader_t rd; double t_retune; int64_t retune_utc_ns;
    float buf[2 * BLK]; uint64_t n0; int have;
    int blocks, good, timing_bad; double snr_sum, worst_ns, gain_min, gain_max;
} cons_t;
static sm_hdr_t *H;
static void check_block(cons_t *c, const sm_status_t *st)
{
    if (st->anchor_src != SM_TIME_GPS) return;
    double complex num = 0; double den = 0, sig = 0, err = 0;
    double complex x[BLK]; int zeros = 0;
    for (int i = 0; i < BLK; i++) {
        const int64_t dn = (int64_t) (c->n0 + (uint64_t) i) - (int64_t) st->anchor_n;
        const double t = (double) (st->anchor_ns - t0_utc_ns) / 1e9 + (double) dn / c->rate;
        const int64_t tns = t0_utc_ns + (int64_t) llround(t * 1e9);
        if (c->retune_utc_ns && llabs(tns - c->retune_utc_ns) < 20000000) return;      /* (around the retune) */
        const double fc = c->retune_utc_ns && tns > c->retune_utc_ns ? c->fc2 : c->fc;
        x[i] = AMP * cexp(I * 2 * M_PI * (c->tone - fc) * t);
        const double complex y = c->buf[2 * i] + I * c->buf[2 * i + 1];
        if (cabs(y) < AMP * 0.1) zeros++;
        num += y * conj(x[i]); den += creal(x[i] * conj(x[i]));
    }
    if (zeros) return;                       /* a zero-filled gap: not a block to measure */
    const double complex g = num / den;
    for (int i = 0; i < BLK; i++) {
        const double complex y = c->buf[2 * i] + I * c->buf[2 * i + 1], e = y - g * x[i];
        sig += creal(g * x[i] * conj(g * x[i])); err += creal(e * conj(e));
    }
    const double snr = 10 * log10(sig / (err + 1e-30));
    const double tf = c->tone - (c->retune_utc_ns && st->anchor_ns > c->retune_utc_ns ? c->fc2 : c->fc);
    const double tns = carg(g) / (2 * M_PI * tf) * 1e9;
    c->blocks++; c->snr_sum += snr;
    if (snr >= c->min_snr && fabs(tns) > fabs(c->worst_ns)) c->worst_ns = tns;
    if (cabs(g) < c->gain_min) c->gain_min = cabs(g);
    if (cabs(g) > c->gain_max) c->gain_max = cabs(g);
    if (snr >= c->min_snr && fabs(cabs(g) - 1) < 0.02) c->good++;
    if (snr >= c->min_snr && fabs(tns) > 50) {                  /* (a block across a jump in time is not clean anyway) */
        c->timing_bad++;
        if (getenv("KR_TEST_DEBUG")) {
            printf("     %s: block at n %llu (%.3f s): %+.1f ns, SNR %.1f dB; anchor %u: n %llu at %+.6f s, discont %u, gaps %u\n",
                   c->name, (unsigned long long) c->n0, (mono() - t0), tns, snr, st->anchor_seq,
                   (unsigned long long) st->anchor_n, (st->anchor_ns - t0_utc_ns) / 1e9, st->discont, st->gaps);
            for (int q = 0; q < 8; q++) {          /* each eighth on its own: a jump, or a shift? */
                double complex nq = 0; double dq = 0;
                for (int i = q * BLK / 8; i < (q + 1) * BLK / 8; i++) {
                    const double complex y = c->buf[2 * i] + I * c->buf[2 * i + 1];
                    nq += y * conj(x[i]); dq += creal(x[i] * conj(x[i]));
                }
                printf("       eighth %d: |g| %.4f, %+.1f ns\n", q, cabs(nq / dq), carg(nq / dq) / (2 * M_PI * tf) * 1e9);
            }
        }
    }
}

/* a consumer in its own process, blocking in sm_wait (the futex path): it must get every sample, at the rate */
static int blocking_consumer(const char *shm, double secs)
{
    char err[160]; sm_hdr_t *h = NULL;
    const double t_end = mono() + secs;
    while (!h && mono() < t_end) { h = sm_attach(shm, err, sizeof err); if (!h) usleep(20000); }
    if (!h) { printf("D: %s\n", err); return 1; }
    const uint32_t token = (uint32_t) getpid() * 16 + 15;
    int slot = -1;
    while (slot < 0 && mono() < t_end) { slot = sm_claim(h, -1, token); if (slot < 0) usleep(20000); }
    if (slot < 0) { printf("D: no free slot\n"); return 1; }
    sm_slot_t *s = sm_slot(h, (unsigned) slot);
    sm_req_t r = { 0 }; r.freq_hz = 10.1e6; r.samprate = 96000; snprintf(r.label, sizeof r.label, "kr_test D (blocking)");
    sm_request(s, token, &r);
    sm_reader_t rd; sm_reader_start(s, &rd);
    static float buf[2 * 4800];
    unsigned long long got = 0, waits = 0; double t_first = 0, t_last = 0;
    const double t_stop = t0 + RECONNECT_AT - 0.2;       /* (measured until the fake kbridge drops the host) */
    while (mono() < t_end) {
        const int measuring = mono() < t_stop;
        if (measuring) waits++;
        if (sm_wait(s, &rd, 4800, 200) < 4800) continue;
        const uint64_t n = sm_copy(h, (unsigned) slot, &rd, buf, 4800);
        if (!n || !measuring) continue;
        if (!t_first) { t_first = mono(); continue; }       /* (from the first block on) */
        got += n; t_last = mono();
    }
    sm_release(s, token);
    const double rate = got / (t_last - t_first);
    printf("     D: %llu samples in %.2f s = %.0f S/s, %llu waits (%.0f/s), lost %llu, restarts %u\n", got, t_last - t_first,
           rate, waits, waits / (t_last - t_first), (unsigned long long) rd.lost, rd.restarts);
#ifdef __linux__
    const double max_waits = 40;            /* futex: woken once per 4800 samples (20/s), plus timeouts */
#else
    const double max_waits = 2000;          /* (no futex: sm_wait polls every millisecond) */
#endif
    return fabs(rate / 96000 - 1) < 0.03 && !rd.lost && waits / (t_last - t_first) < max_waits ? 0 : 1;
}

/* the 13-receiver skim of docs/use-cases.html ("Or give the 13th receiver to more of 10 m"): every receiver busy,
 * both links nearly full, about 85 Mbit/s. Consumers only copy; kradio's CPU is what is measured */
static const struct { double fc, rate; const char *opt; } SKIM[13] = {
    { 136.75e3, 64000, "link=lanes" }, { 475.5e3, 64000, "link=spi" }, { 5359e3, 64000, "link=spi" },
    { 10125e3, 64000, "link=spi" }, { 28550e3, 624000, "link=lanes" }, { 21225e3, 564000, "link=lanes" },
    { 14175e3, 438000, "link=lanes" }, { 3650e3, 378000, "link=spi" }, { 7100e3, 250000, "link=spi" },
    { 28100e3, 250000, "link=spi" }, { 1905e3, 238000, "link=spi" }, { 18118e3, 130000, "link=lanes" },
    { 24940e3, 130000, "link=spi" },
};
static int bench(const char *kradio, double secs);

int main(int argc, char **argv)
{
    if (argc < 2) { fprintf(stderr, "usage: kr_test <kradio> [seconds] [bench]\n"); return 2; }
    const double secs = argc > 2 ? atof(argv[2]) : 8;
    if (argc > 3 && !strcmp(argv[3], "bench")) return bench(argv[1], secs);
    setvbuf(stdout, NULL, _IOLBF, 0);
    signal(SIGPIPE, SIG_IGN);
    struct timespec rt; clock_gettime(CLOCK_REALTIME, &rt);
    t0 = mono() - 0.1; t0_utc_ns = (int64_t) rt.tv_sec * 1000000000LL;
    /* the fake kbridge's sockets: TCP and UDP on one port */
    struct sockaddr_in a = { .sin_family = AF_INET, .sin_addr.s_addr = htonl(INADDR_LOOPBACK) };
    lsock = socket(AF_INET, SOCK_STREAM, 0);
    int one = 1; setsockopt(lsock, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    if (bind(lsock, (struct sockaddr *) &a, sizeof a) || listen(lsock, 2)) { perror("listen"); return 1; }
    socklen_t al = sizeof a; getsockname(lsock, (struct sockaddr *) &a, &al);
    fcntl(lsock, F_SETFL, O_NONBLOCK);
    usock = socket(AF_INET, SOCK_DGRAM, 0);
    if (bind(usock, (struct sockaddr *) &a, sizeof a)) { perror("udp bind"); return 1; }
    int sb = 8 << 20; setsockopt(usock, SOL_SOCKET, SO_SNDBUF, &sb, sizeof sb);
    char port[16], shm[32];
    snprintf(port, sizeof port, "127.0.0.1:%d", ntohs(a.sin_port));
    snprintf(shm, sizeof shm, "/krtest%d", (int) getpid());
    pid_t kid = fork();
    if (!kid) { execl(argv[1], argv[1], "--kiwi", port, "--shm", shm, "--slots", "4", (char *) NULL); _exit(127); }
    pid_t did = fork();
    if (!did) _exit(blocking_consumer(shm, secs));

    cons_t C[3] = {
        { "A 240k 12-bit SPI", 240000, 0, 7.10e6, 7.13e6, 7.15e6, "bits=12 link=spi", 60, -1 },
        { "B 48k 16-bit lanes", 48000, 38400, 14.074e6, 14.067e6, 0, "bits=16 link=lanes", 60, -1 },
        { "C 1.536M 8-bit lanes", 1536000, 1.2e6, 21.0e6, 21.4e6, 0, "bits=8 link=lanes", 38, -1 },
    };
    for (int i = 0; i < 3; i++) { C[i].slot = -1; C[i].gain_min = 1e9; C[i].gain_max = 0; }
    char err[160];
    double t_start = mono(), t_attach = 0, t_drop = 0;
    int dropped = 0, retuned = 0, released = 0, reconnected = 0;
    uint32_t discont_seen[3] = { 0, 0, 0 };
    uint64_t lost_seen = 0;
    while (mono() - t_start < secs + 1.5) {
        const double t = mono(), el = t - t_start;
        fake_poll(t);
        if (!H && t - t_attach > 0.05) {
            t_attach = t; H = sm_attach(shm, err, sizeof err);
            static int said; if (!H && el > 1 && !said++) printf("     attach: %s\n", err);
        }
        if (H && el < secs) for (int i = 0; i < 3; i++) {
            cons_t *c = &C[i];
            if (c->slot < 0) {
                c->token = (uint32_t) (getpid() * 16 + i + 1);
                c->slot = sm_claim(H, -1, c->token);
                if (c->slot < 0) continue;
                tone_of[c->slot] = c->tone;
                sm_req_t r = { 0 };
                r.freq_hz = c->fc; r.samprate = c->rate; r.width_hz = c->width;
                snprintf(r.options, sizeof r.options, "%s", c->options); snprintf(r.label, sizeof r.label, "kr_test %s", c->name);
                sm_slot_t *s = sm_slot(H, (unsigned) c->slot);
                sm_request(s, c->token, &r);
                sm_reader_start(s, &c->rd);
                continue;
            }
            sm_slot_t *s = sm_slot(H, (unsigned) c->slot);
            sm_beat(s);
            if (retune_ns[c->slot]) c->retune_utc_ns = retune_ns[c->slot];
            for (;;) {
                if (sm_wait(s, &c->rd, BLK, 0) < BLK) break;
                c->n0 = c->rd.rd;
                if (sm_copy(H, (unsigned) c->slot, &c->rd, c->buf, BLK) != BLK) break;
                sm_status_t st; sm_status(s, &st);
                if (el > 1.0) check_block(c, &st);
            }
            if (i == 0 && el > 3.5 && !retuned) {        /* A: retune */
                sm_req_t r = { 0 };
                r.freq_hz = c->fc2; r.samprate = c->rate;
                snprintf(r.options, sizeof r.options, "%s", c->options); snprintf(r.label, sizeof r.label, "kr_test %s", c->name);
                sm_request(s, c->token, &r);
                retuned = 1;
            }
        }
        if (el > 2.5 && !dropped) { drop_next = 1; dropped = 1; t_drop = t; }
        if (mono() - t0 > RECONNECT_AT && !reconnected) {  /* the host goes: its slices with it (kbridge's way) */
            reconnected = 1;
            if (csock >= 0) { close(csock); csock = -1; }
            have_client = 0;
            for (int d = 0; d < 13; d++) fd_[d].on = 0;
            out_n = 0; frame_start = -1; spi_n = lan_n = 0;
        }
        if (H && el >= secs && !released) {
            for (int i = 0; i < 3; i++) if (C[i].slot >= 0) {
                sm_status_t st; sm_status(sm_slot(H, (unsigned) C[i].slot), &st);
                if (i == 0) lost_seen = st.gap_samples;
                discont_seen[i] = st.discont;
                printf("     %s: %s; gaps %u (%llu samples), discont %u, anchors %u, lost %llu, restarts %u\n", C[i].name,
                       st.source, st.gaps, (unsigned long long) st.gap_samples, st.discont, st.anchor_seq,
                       (unsigned long long) C[i].rd.lost, C[i].rd.restarts);
                sm_release(sm_slot(H, (unsigned) C[i].slot), C[i].token);
            }
            released = 1;
        }
        struct timespec ts = { 0, 200000 }; nanosleep(&ts, NULL);
    }
    (void) t_drop;
    int dstatus = 0; waitpid(did, &dstatus, 0);
    kill(kid, SIGTERM);
    int status = 0; waitpid(kid, &status, 0);
    shm_unlink(shm);
    CHECK(WIFEXITED(dstatus) && WEXITSTATUS(dstatus) == 0, "a blocking consumer (futex wake-ups) got every sample at its rate");

    for (int i = 0; i < 3; i++) {
        cons_t *c = &C[i];
        CHECK(c->blocks > 10 && c->good >= c->blocks * 9 / 10,
              "%s: %d of %d blocks clean (SNR mean %.1f dB, wanted >= %d), gain %.4f..%.4f", c->name, c->good, c->blocks,
              c->blocks ? c->snr_sum / c->blocks : 0, c->min_snr, c->gain_min, c->gain_max);
        CHECK(c->blocks > 10 && !c->timing_bad, "%s: capture times right (worst %.1f ns)", c->name, c->worst_ns);
    }
    CHECK(lost_seen > 0, "the dropped datagram became a zero-filled gap (A: %llu samples)", (unsigned long long) lost_seen);
    CHECK(discont_seen[0] && discont_seen[1] && discont_seen[2],
          "kbridge dropped the host and came back: kradio reconnected, each stream reported the jump in time (%u %u %u)",
          discont_seen[0], discont_seen[1], discont_seen[2]);
    CHECK(C[0].blocks > 0 && retuned, "A measured across its retune");
    int del = 0; for (int i = 0; i < 3; i++) del += C[i].slot >= 0 && deleted[C[i].slot];
    CHECK(del == 3, "the slices were deleted when their consumers let go (%d of 3)", del);
    CHECK(WIFEXITED(status) && WEXITSTATUS(status) == 0, "kradio stopped cleanly");
    printf("%s\n", fails ? "FAILED" : "all passed");
    return fails ? 1 : 0;
}

/* ---- bench ---- */
static int bench(const char *kradio, double secs)
{
    signal(SIGPIPE, SIG_IGN);
    setvbuf(stdout, NULL, _IOLBF, 0);
    struct timespec rt; clock_gettime(CLOCK_REALTIME, &rt);
    t0 = mono() - 0.1; t0_utc_ns = (int64_t) rt.tv_sec * 1000000000LL;
    struct sockaddr_in a = { .sin_family = AF_INET, .sin_addr.s_addr = htonl(INADDR_LOOPBACK) };
    lsock = socket(AF_INET, SOCK_STREAM, 0);
    int one = 1; setsockopt(lsock, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    if (bind(lsock, (struct sockaddr *) &a, sizeof a) || listen(lsock, 2)) { perror("listen"); return 1; }
    socklen_t al = sizeof a; getsockname(lsock, (struct sockaddr *) &a, &al);
    fcntl(lsock, F_SETFL, O_NONBLOCK);
    usock = socket(AF_INET, SOCK_DGRAM, 0);
    if (bind(usock, (struct sockaddr *) &a, sizeof a)) { perror("udp bind"); return 1; }
    int sb = 8 << 20; setsockopt(usock, SOL_SOCKET, SO_SNDBUF, &sb, sizeof sb);
    char port[16], shm[32];
    snprintf(port, sizeof port, "127.0.0.1:%d", ntohs(a.sin_port));
    snprintf(shm, sizeof shm, "/krbench%d", (int) getpid());
    pid_t kid = fork();
    if (!kid) { execl(kradio, kradio, "--kiwi", port, "--shm", shm, (char *) NULL); _exit(127); }
    struct { int slot; uint32_t token; sm_reader_t rd; unsigned long long got; } c[13];
    memset(c, 0, sizeof c);
    for (int i = 0; i < 13; i++) c[i].slot = -1;
    static float buf[2 * 65536];
    char err[160];
    const double t_start = mono();
    double t_meas = 0; struct rusage ru0; unsigned long long got0[13];
    while (mono() - t_start < secs + 2) {
        const double t = mono(), el = t - t_start;
        fake_poll(t);
        if (!H) { H = sm_attach(shm, err, sizeof err); if (!H) { usleep(1000); continue; } }
        for (int i = 0; i < 13; i++) {
            if (c[i].slot < 0) {
                c[i].token = (uint32_t) getpid() * 16 + (uint32_t) i + 1;
                if ((c[i].slot = sm_claim(H, i, c[i].token)) < 0) continue;
                tone_of[c[i].slot] = SKIM[i].fc + 0.1 * SKIM[i].rate;
                sm_req_t r = { 0 };
                r.freq_hz = SKIM[i].fc; r.samprate = SKIM[i].rate;
                snprintf(r.options, sizeof r.options, "%s", SKIM[i].opt); snprintf(r.label, sizeof r.label, "bench %d", i);
                sm_request(sm_slot(H, (unsigned) c[i].slot), c[i].token, &r);
                sm_reader_start(sm_slot(H, (unsigned) c[i].slot), &c[i].rd);
                continue;
            }
            sm_slot_t *s = sm_slot(H, (unsigned) c[i].slot);
            uint64_t n;
            while (sm_wait(s, &c[i].rd, 1, 0) && (n = sm_copy(H, (unsigned) c[i].slot, &c[i].rd, buf, 65536))) c[i].got += n;
        }
        if (el >= 2 && !t_meas) {               /* (2 s to settle) */
            t_meas = t; getrusage(RUSAGE_CHILDREN, &ru0);
            for (int i = 0; i < 13; i++) got0[i] = c[i].got;
            struct rusage self; getrusage(RUSAGE_SELF, &self);
        }
        struct timespec ts = { 0, 100000 }; nanosleep(&ts, NULL);
    }
    const double dt = mono() - t_meas;
    unsigned long long dg_before = dseq;
    kill(kid, SIGTERM);
    struct rusage ru; int status; wait4(kid, &status, 0, &ru);
    double cpu = ru.ru_utime.tv_sec + ru.ru_utime.tv_usec * 1e-6 + ru.ru_stime.tv_sec + ru.ru_stime.tv_usec * 1e-6;
    double usr = ru.ru_utime.tv_sec + ru.ru_utime.tv_usec * 1e-6;
    (void) ru0; (void) dg_before;
    double total = 0; int ok = 1;
    for (int i = 0; i < 13; i++) {
        const double rate = (c[i].got - got0[i]) / dt;
        total += rate;
        if (fabs(rate / SKIM[i].rate - 1) > 0.02) { ok = 0; printf("     slot %d: %.0f S/s of %.0f\n", i, rate, SKIM[i].rate); }
    }
    struct rusage self; getrusage(RUSAGE_SELF, &self);
    printf("bench: 13 slices, %.2f MS/s out, %.1f Mbit/s of datagrams in; kradio over its whole run (%.1f s): %.2f s CPU "
           "(user %.2f, sys %.2f) = %.1f %% of a core\n", total / 1e6, dseq * 1472.0 * 8 / (mono() - t_start) / 1e6,
           mono() - t_start, cpu, usr, cpu - usr, 100 * cpu / (mono() - t_start));
    shm_unlink(shm);
    printf("%s\n", ok ? "bench: every slice at its rate" : "bench: slices fell behind (the fake kbridge too slow?)");
    return ok ? 0 : 1;
}
