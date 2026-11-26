/* kiwi_test: the radiod driver (kiwi.c) against a fake kbridge, its blocks read by radiod's own filter code.
 *
 * The fake kbridge (as host/kradio/test/kr_test.c) speaks kbridge's protocol over loopback: the config preamble, the
 * info record, slices (each a tone set at true time, mixed down with a random NCO phase per configuration, at the
 * level a DDC's R and gain step give, through 12-bit mantissas and exponents), time frames (an ADC 3 ppm fast, with
 * capture delays) and raw ADC snapshots. The driver runs as radiod runs it (setup, radiod's input filter, startup);
 * channels are radiod's filter_out at 12 kS/s, tuned and fine-tuned as radio.c tunes them.
 *
 * Checked, per tone: its SNR in a channel 1 kHz below it (one complex amplitude fitted over 4 s: a phase step
 * between blocks fails it), its level against the same tone through radiod's normal path (a second input filter fed
 * the real tone as samples), dropped blocks; and that the snapshots reach radiod's time-domain input. Tones sit in
 * single slices, a narrow slice (R 512), a band split into three slices, and the crossfades between them.
 *
 *   radiod/test/run.sh <ka9q-radio tree>
 */
#define _GNU_SOURCE 1
#include <arpa/inet.h>
#include <complex.h>
#include <dirent.h>
#include <fcntl.h>
#include <fftw3.h>
#include <math.h>
#include <netinet/in.h>
#include <pthread.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>
#include <iniparser/iniparser.h>

#include "config.h"
#include "misc.h"
#include "radio.h"
#include "filter.h"

int kiwi_setup(struct frontend *, dictionary const *, char const *);
int kiwi_startup(struct frontend *);
int kiwi_shutdown(struct frontend *);

/* what radiod's main/radio.c define, that the driver and filter.c use */
int Verbose;
float scale_ADpower2FS(struct frontend const *frontend)
{
    return ldexpf(1.0f, -2 * (frontend->bitspersample - 1) + frontend->isreal);
}
float scale_AD(struct frontend const *frontend)
{
    float analog_gain = 0;
    if (isfinite(frontend->rf_gain)) analog_gain += frontend->rf_gain;
    if (isfinite(frontend->rf_atten)) analog_gain -= frontend->rf_atten;
    if (isfinite(frontend->rf_level_cal)) analog_gain -= frontend->rf_level_cal;
    if (frontend->isreal) analog_gain -= 3.0f;
    return ldexpf(powf(10, -analog_gain / 20), 1 - frontend->bitspersample);
}

static double mono(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec * 1e-9; }

/* ---- the signal: real tones at true time ---- */
#define ADC_NOM 66666600.0
#define ADC_TRUE (ADC_NOM * (1 + 3e-6))
#define A_ADC 100.0                         /* each tone's amplitude, ADC units (14-bit: full scale 8192) */
#define C0 100.0f
#define C1 3.0f
static const double TONES[] = {
    7.1e6 + 1234.5,                         /* 40 m: one slice */
    7.0021e6,                               /* ...just inside the band's lower edge */
    10.1234e6,                              /* 30 m: a narrow slice (R > 256, DDCs 0..3) */
    14.2e6 + 77.7,                          /* 20 m */
    21.5e6 + 500,                           /* 21-24 MHz: three slices */
    22.0e6 + 3000,                          /* ...in the crossfade between the first two */
    22.0e6 - 6000,                          /* ...the other side of it */
    23.0e6 + 150,                           /* ...the second crossfade */
    23.6e6 - 2500,                          /* ...the third slice */
};
#define NT ((int) (sizeof TONES / sizeof TONES[0]))
static double tone_phase[NT];
static double t0;
static uint64_t now_tick(void) { return (uint64_t) ((mono() - t0) * ADC_TRUE); }

/* ---- the fake kbridge ---- */
typedef struct {
    int on, slice, R, M, S, lanes, gain;
    double fc, theta;
    uint64_t rt, k, gcount;
    int cfg_epoch;
} fddc_t;
static fddc_t fd_[14];
static int lsock = -1, csock = -1, usock = -1, have_client;
static struct sockaddr_in client;
static int code_of(int M) { return M == 10 ? 1 : M == 8 ? 2 : M == 14 ? 3 : M == 16 ? 4 : 0; }
static int spg(int M) { return M == 10 ? 25 : M == 8 ? 31 : M == 14 ? 18 : M == 16 ? 15 : 21; }
/* the gateware's DDC gain (14-bit ADC): 2 x the FIR's DC gain 222453 / 2^18, x 2^frac(5 log2 R) of the CIC, x 2^gain */
static double ddc_gain_db(int R, int gain) { const double e = 5 * log2((double) R); return 20 * log10(2 * 222453.0 / 262144) + 20 * log10(2) * ((e - floor(e)) + gain); }

static uint8_t out[1 << 21]; static size_t out_n; static int frame_start = -1; static uint32_t dseq;
static int loss_every;                      /* "loss": every this many datagrams one is lost */
static double drop_host_at;                 /* "reconnect": kbridge drops the host at this time (s) */
static void dg_flush(int all)
{
    while (out_n >= 1460 || (all && out_n)) {
        size_t len = out_n < 1460 ? out_n : 1460;
        uint8_t d[1472];
        uint32_t m = 0x31444F4B; memcpy(d, &m, 4); memcpy(d + 4, &dseq, 4); dseq++;
        uint16_t first = frame_start >= 0 && (size_t) frame_start < len ? (uint16_t) frame_start : 0xFFFF, l = (uint16_t) len;
        memcpy(d + 8, &first, 2); memcpy(d + 10, &l, 2); memcpy(d + 12, out, len);
        if (loss_every && dseq % (uint32_t) loss_every == 0) { /* (lost) */ }
        else if (have_client) sendto(usock, d, 12 + len, 0, (struct sockaddr *) &client, sizeof client);
        memmove(out, out + len, out_n - len); out_n -= len;
        frame_start = frame_start >= 0 && (size_t) frame_start >= len ? frame_start - (int) len : -1;
    }
}
static void frame(const void *b, size_t n)
{
    if (frame_start < 0) frame_start = (int) out_n;
    memcpy(out + out_n, b, n); out_n += n;
    dg_flush(0);
}
static uint32_t spi_w[1 << 16]; static size_t spi_n; static uint32_t spi_idx, fseq;
static void flush_spi(void)
{
    if (!spi_n) return;
    static uint8_t f[24 + 4 * (1 << 16)];
    uint32_t m = 0x32574F4B, nw = (uint32_t) spi_n;
    memset(f, 0, 24); memcpy(f, &m, 4); memcpy(f + 4, &fseq, 4); fseq++; memcpy(f + 16, &spi_idx, 4); memcpy(f + 20, &nw, 4);
    memcpy(f + 24, spi_w, 4 * spi_n); frame(f, 24 + 4 * spi_n);
    spi_idx += nw; spi_n = 0;
}
static void put_group(const uint32_t *g)
{
    if (spi_n + 16 > sizeof spi_w / sizeof spi_w[0]) flush_spi();
    memcpy(spi_w + spi_n, g, 64); spi_n += 16;
}
static void marker(int d)
{
    fddc_t *x = &fd_[d];
    uint32_t cfg = x->on ? (uint32_t) (x->R & 0x1ff) | ((uint32_t) code_of(x->M) << 19) | (1u << 22) : 0;
    uint32_t g[16] = { 0 };
    g[0] = ((uint32_t) ((d << 4) | 15) << 24) | ((uint32_t) (x->cfg_epoch++ & 0xff) << 16) | (cfg >> 8);
    g[1] = ((cfg & 0xff) << 24) | (uint32_t) (((x->R >> 9) & 1) << 16) | (uint32_t) ((x->rt >> 32) & 0xffff);
    g[2] = (uint32_t) x->rt;
    put_group(g);
}
static void data_group(int d)
{
    fddc_t *x = &fd_[d];
    if (x->gcount && x->gcount % 128 == 0) {
        uint32_t s[16] = { 0 }; s[0] = ((uint32_t) ((d << 4) | 14) << 24) | (uint32_t) (x->gcount & 0xffff);
        put_group(s);
    }
    const double a = A_ADC / 2 * pow(10, ddc_gain_db(x->R, x->gain) / 20);
    double complex v[32] = { 0 };
    for (int i = 0; i < NT; i++) {
        const double f = TONES[i] - x->fc;
        if (fabs(f) > ADC_NOM / (4.0 * x->R)) continue;         /* (outside the DDC's passband) */
        const double tk = (double) (x->rt + 2 * (uint64_t) x->R * x->k) + C0 + C1 * x->R;
        double complex z = a * cexp(I * (2 * M_PI * fmod(TONES[i] * tk / ADC_TRUE, 1.0) - 2 * M_PI * fmod(x->fc * tk / ADC_TRUE, 1.0) + tone_phase[i] + x->theta));
        const double complex rot = cexp(I * 2 * M_PI * f * (2.0 * x->R / ADC_TRUE));
        for (int n = 0; n < x->S; n++, z *= rot) v[n] += z;
    }
    int fv[64]; double mx = 0;
    for (int n = 0; n < x->S; n++) {
        fv[2 * n] = (int) lrint(cimag(v[n])); fv[2 * n + 1] = (int) lrint(creal(v[n]));
        mx = fmax(mx, fmax(fabs(creal(v[n])), fabs(cimag(v[n]))));
    }
    int e = 0; while (e < 8 && mx / (1 << e) > (1 << (x->M - 1)) - 1) e++;
    uint32_t g[16] = { 0 };
    uint64_t acc = (uint64_t) ((d << 4) | e); int nb = 8, wi = 0;
    const long lo = -(1L << (x->M - 1)), hi = (1L << (x->M - 1)) - 1;
    for (int fi = 0; fi < 2 * x->S; fi++) {
        long m = lrint((double) fv[fi] / (1 << e)); if (m < lo) m = lo; if (m > hi) m = hi;
        acc = (acc << x->M) | ((uint64_t) m & ((1u << x->M) - 1)); nb += x->M;
        if (nb >= 32) { g[wi++] = (uint32_t) (acc >> (nb - 32)); nb -= 32; }
    }
    if (nb && wi < 16) g[wi] = (uint32_t) (acc << (32 - nb));
    put_group(g);
    x->k += (uint64_t) x->S; x->gcount++;
}
static void slice_msg(int slice, int d, int status, const char *msg)
{
    uint8_t f[116] = { 0 }; uint32_t m = 0x31534F4B, dd = d < 0 ? 0xff : (uint32_t) d, st = (uint32_t) status;
    memcpy(f, &m, 4); memcpy(f + 4, &slice, 4); memcpy(f + 8, &dd, 4); memcpy(f + 16, &st, 4);
    if (d >= 0) {
        uint32_t rel = (uint32_t) fd_[d].cfg_epoch, R = (uint32_t) fd_[d].R, gain = (uint32_t) fd_[d].gain, bits = (uint32_t) fd_[d].M;
        double fr = fd_[d].fc, fs = ADC_NOM / fd_[d].R / 2;
        memcpy(f + 12, &rel, 4); memcpy(f + 20, &R, 4); memcpy(f + 24, &gain, 4); memcpy(f + 32, &bits, 4);
        memcpy(f + 36, &fr, 8); memcpy(f + 44, &fs, 8);
    }
    snprintf((char *) f + 52, 64, "%s", msg);
    frame(f, sizeof f);
}
static void time_frame(void)
{
    uint8_t f[48] = { 0 }; uint32_t m = 0x31544F4B, src = 2; uint64_t mt = 0; double mu = 1.7e9, adc = ADC_TRUE; float c0 = C0, c1 = C1;
    memcpy(f, &m, 4); memcpy(f + 4, &src, 4); memcpy(f + 8, &mt, 8); memcpy(f + 16, &mu, 8); memcpy(f + 24, &adc, 8);
    memcpy(f + 36, &c0, 4); memcpy(f + 40, &c1, 4);
    frame(f, sizeof f);
}
static int snapshots_on, time_on;
static void snapshot(void)
{
    static int id;
    static int16_t s[16384 + 30];
    const uint64_t T = now_tick();
    for (int i = 0; i < 16384; i++) {
        double x = 0;
        for (int t = 0; t < NT; t++) x += A_ADC * cos(2 * M_PI * fmod(TONES[t] * (double) (T + (uint64_t) i) / ADC_TRUE, 1.0) + tone_phase[t]);
        s[i] = (int16_t) lrint(x + ((rand() & 255) - 127.5) / 64);
    }
    for (int c = 0; c < (16384 / 2 + 14) / 15; c++) {
        uint32_t g[16];
        g[0] = (0xF1u << 24) | ((uint32_t) (id & 0xff) << 16) | (uint32_t) c;
        for (int w = 0; w < 15; w++) g[1 + w] = ((uint32_t) (uint16_t) s[c * 30 + 2 * w] << 16) | (uint16_t) s[c * 30 + 2 * w + 1];
        put_group(g);
    }
    id++;
}
static void request(const uint8_t *q)
{
    uint32_t slice, op, gain, route, bits; double cen, w;
    memcpy(&slice, q + 4, 4); memcpy(&op, q + 8, 4); memcpy(&gain, q + 12, 4); memcpy(&route, q + 16, 4);
    memcpy(&bits, q + 20, 4); memcpy(&cen, q + 24, 8); memcpy(&w, q + 32, 8);
    if (op == 9) { time_on = 1; slice_msg(255, -1, 0, "time frames on"); time_frame(); return; }
    if (op == 5) { snapshots_on = w != 0; return; }
    if (op == 10) {
        char js[512];
        const int n = snprintf(js, sizeof js, "{\"adc_hz\":%.3f,\"board\":\"KiwiSDR 2 (fake)\",\"adc_bits\":14,\"ddcs\":14,"
                               "\"hw\":{\"adc_overload_total\":0}}", ADC_TRUE);
        uint8_t h[8]; uint32_t m = 0x314A4F4B, len = (uint32_t) n; memcpy(h, &m, 4); memcpy(h + 4, &len, 4);
        send(csock, h, 8, MSG_NOSIGNAL); send(csock, js, (size_t) n, MSG_NOSIGNAL);
        return;
    }
    int cur = -1; for (int d = 0; d < 14; d++) if (fd_[d].on && fd_[d].slice == (int) slice) cur = d;
    if (op == 2) { if (cur >= 0) { fd_[cur].on = 0; marker(cur); slice_msg((int) slice, cur, 1, "deleted"); } return; }
    if (op != 1) return;
    int R = (int) floor(ADC_NOM / 2 / (w / 0.8)); if (R > 1023) R = 1023;
    if (R < 18) { slice_msg((int) slice, -1, 2, "too wide"); return; }
    int d = -1;
    for (int k = R > 256 ? 0 : 4; k < 14 && d < 0; k++) if (!fd_[k].on) d = k;
    if (d < 0 && R <= 256) for (int k = 0; k < 4 && d < 0; k++) if (!fd_[k].on) d = k;
    if (d < 0) { slice_msg((int) slice, -1, 2, "no DDC free"); return; }
    fddc_t *x = &fd_[d];
    const int ep = x->cfg_epoch;
    memset(x, 0, sizeof *x);
    x->cfg_epoch = ep; x->on = 1; x->slice = (int) slice; x->R = R; x->M = bits ? (int) bits : 12; x->S = spg(x->M);
    x->gain = gain == 0xff ? 4 : (int) gain; x->fc = cen; x->theta = 2 * M_PI * (rand() / (double) RAND_MAX);
    x->rt = now_tick() + (uint64_t) (0.002 * ADC_TRUE);
    slice_msg((int) slice, d, 0, "created"); marker(d);
}
static atomic_int fake_run = 1;
static void *fake_thread(void *arg)
{
    (void) arg;
    double t_frames = 0, t_time = 0, t_snap = 0;
    while (atomic_load(&fake_run)) {
        const double t = mono();
        if (csock < 0) {
            int c = accept(lsock, NULL, NULL);
            if (c >= 0) {
                char hello[17]; size_t got = 0;
                while (got < 17) { ssize_t r = recv(c, hello + got, 17 - got, 0); if (r <= 0) break; got += (size_t) r; }
                uint8_t pre[264] = { 0 }; uint32_t m = 0x32434F4B, nch = 1u << 16;
                memcpy(pre, &m, 4); memcpy(pre + 4, &nch, 4); send(c, pre, sizeof pre, MSG_NOSIGNAL);
                fcntl(c, F_SETFL, O_NONBLOCK); csock = c; have_client = 0;
            }
        }
        char hb[32]; struct sockaddr_in src; socklen_t sl = sizeof src;
        while (recvfrom(usock, hb, sizeof hb, MSG_DONTWAIT, (struct sockaddr *) &src, &sl) >= 16) { client = src; have_client = 1; sl = sizeof src; }
        if (csock >= 0 && have_client) {                /* (as kbridge: requests are read once the UDP hello is in) */
            static uint8_t qb[4096]; static size_t qn;
            ssize_t r = recv(csock, qb + qn, sizeof qb - qn, MSG_DONTWAIT);
            if (r == 0) {                                /* the host left: its slices go */
                close(csock); csock = -1; qn = 0; have_client = 0; snapshots_on = time_on = 0;
                for (int d = 0; d < 14; d++) fd_[d].on = 0;
            }
            if (r > 0) qn += (size_t) r;
            while (csock >= 0 && qn >= 40) {
                uint32_t m; memcpy(&m, qb, 4);
                size_t len = m == 0x314C4F4B ? 80 : 40;
                if (qn < len) break;
                if (m == 0x31514F4B) request(qb);
                memmove(qb, qb + len, qn - len); qn -= len;
            }
        }
        if (drop_host_at > 0 && t - t0 > drop_host_at && csock >= 0) {
            printf("     (fake kbridge: dropping the host at %.1f s)\n", t - t0);
            close(csock); csock = -1; have_client = 0; snapshots_on = time_on = 0; drop_host_at = 0;
            for (int d = 0; d < 14; d++) fd_[d].on = 0;
        }
        const uint64_t T = now_tick();
        for (int d = 0; d < 14; d++) {
            fddc_t *x = &fd_[d];
            while (x->on && x->rt + 2 * (uint64_t) x->R * (x->k + (uint64_t) x->S) <= T) data_group(d);
        }
        if (snapshots_on && t - t_snap >= 0.3) { t_snap = t; snapshot(); }
        if (t - t_frames >= 0.002) { t_frames = t; flush_spi(); dg_flush(1); }
        if (time_on && t - t_time >= 1) { t_time = t; time_frame(); }
        usleep(500);
    }
    return NULL;
}

/* ---- a channel, as radio.c runs one: filter_out at 12 kS/s, bin shift, block phase, fine tuning ---- */
#define OUT_RATE 12000
#define OVERLAP 5
typedef struct {
    struct filter_out out; double freq; int shift, bin_shift; double remainder;
    uint64_t fine_phase, phase_adjust;
    float complex *y; size_t ny, cap;
} tchan_t;
static int chan_open(tchan_t *c, struct filter_in *in, double samprate, double freq)
{
    memset(c, 0, sizeof *c);
    c->freq = freq;
    const int N = in->ilen + in->impulse_length - 1;
    const double hz = samprate / N;
    c->shift = (int) lrint(freq / hz);
    c->remainder = freq - c->shift * hz;
    c->bin_shift = -999999;
    if (create_filter_output(&c->out, in, (int) lrint((double) OUT_RATE * in->ilen / samprate), COMPLEX)) return -1;
    set_filter(&c->out, -4000.0f / OUT_RATE, 4000.0f / OUT_RATE, 11.0f);
    return 0;
}
static void chan_block(tchan_t *c, int keep)
{
    execute_filter_output(&c->out, c->shift);
    float complex *o = c->out.output.c;
    const int olen = c->out.olen;
    if (c->shift != c->bin_shift) {
        int r = c->shift % OVERLAP; if (r < 0) r += OVERLAP;
        c->phase_adjust = (uint64_t) (((__uint128_t) r << 64) / OVERLAP);
        r = (c->bin_shift - c->shift) % (2 * OVERLAP); if (r < 0) r += 2 * OVERLAP;
        c->fine_phase += (uint64_t) (((__uint128_t) r << 64) / (2 * OVERLAP));
        c->bin_shift = c->shift;
    }
    c->fine_phase += c->phase_adjust;
    const uint64_t inc = (uint64_t) (int64_t) (0x1p64 * (-c->remainder / OUT_RATE));
    for (int i = 0; i < olen; i++) {
        const double ph = (double) c->fine_phase * 0x1p-64 * 2 * M_PI;
        o[i] *= (float complex) cexp(I * ph);
        c->fine_phase += inc;
    }
    if (!keep) return;
    if (c->ny + (size_t) olen > c->cap) { c->cap = (c->ny + (size_t) olen) * 2; c->y = realloc(c->y, c->cap * sizeof *c->y); }
    memcpy(c->y + c->ny, o, (size_t) olen * sizeof *o); c->ny += (size_t) olen;
}
/* the tone at +df in the channel: one complex amplitude for the whole record; SNR of the rest */
static double complex fit(const tchan_t *c, double df, double *snr_db, double *worst_deg)
{
    double complex num = 0; double den = 0;
    for (size_t i = 0; i < c->ny; i++) { const double complex x = cexp(I * 2 * M_PI * df * (double) i / OUT_RATE); num += c->y[i] * conj(x); den += 1; }
    const double complex g = num / den;
    double sig = 0, err = 0; *worst_deg = 0;
    const int olen = c->out.olen;
    if (olen <= 0) { *snr_db = 0; *worst_deg = 180; return 0; }
    for (size_t b = 0; b + (size_t) olen <= c->ny; b += (size_t) olen) {
        double complex nb = 0;
        for (size_t i = b; i < b + (size_t) olen; i++) {
            const double complex x = g * cexp(I * 2 * M_PI * df * (double) i / OUT_RATE), e = c->y[i] - x;
            sig += creal(x * conj(x)); err += creal(e * conj(e)); nb += c->y[i] * conj(x);
        }
        const double deg = fabs(carg(nb)) * 180 / M_PI;
        if (deg > *worst_deg) *worst_deg = deg;
    }
    *snr_db = 10 * log10(sig / (err + 1e-30));
    return g;
}
static double thread_cpu(const char *name)          /* user + system seconds of this process's thread `name` */
{
    DIR *d = opendir("/proc/self/task"); if (!d) return -1;
    struct dirent *e; double s = -1;
    while ((e = readdir(d))) {
        char p[300], comm[64] = { 0 }; snprintf(p, sizeof p, "/proc/self/task/%s/comm", e->d_name);
        FILE *f = fopen(p, "r"); if (!f) continue;
        if (!fgets(comm, sizeof comm, f)) comm[0] = 0;
        fclose(f); comm[strcspn(comm, "\n")] = 0;
        if (strcmp(comm, name)) continue;
        snprintf(p, sizeof p, "/proc/self/task/%s/stat", e->d_name);
        if (!(f = fopen(p, "r"))) continue;
        char b[1024]; if (!fgets(b, sizeof b, f)) b[0] = 0; fclose(f);
        char *q = strrchr(b, ')'); unsigned long ut = 0, st = 0;
        if (q && sscanf(q + 2, "%*c %*d %*d %*d %*d %*d %*u %*u %*u %*u %*u %lu %lu", &ut, &st) == 2) s = (double) (ut + st) / sysconf(_SC_CLK_TCK);
    }
    closedir(d);
    return s;
}

/* against a real kbridge: no tones to check, but blocks, dropped blocks, the driver's own level check (it logs the
 * slices' band power against the ADC snapshots' with -v), a channel per band centre, CPU */
static int real(double secs, const char *addr, const char *bands, int nkv, char **kv)
{
    Verbose = 1;
    char ini[256]; snprintf(ini, sizeof ini, "/tmp/kiwi_test_%d.conf", (int) getpid());
    FILE *f = fopen(ini, "w");
    fprintf(f, "[kiwi]\ndevice = kiwi\naddress = %s\nbands = %s\ndescription = kiwi_test\n", addr, bands);
    for (int i = 0; i < nkv; i++) { char k[128]; snprintf(k, sizeof k, "%s", kv[i]); char *e = strchr(k, '='); if (e) { *e = 0; fprintf(f, "%s = %s\n", k, e + 1); } }
    fclose(f);
    dictionary *dict = iniparser_load(ini);
    unlink(ini);
    static struct frontend fe;
    if (kiwi_setup(&fe, dict, "kiwi")) { printf("FAIL: setup\n"); return 1; }
    const int L = (int) lrint(fe.samprate * 0.02), M = L / (OVERLAP - 1) + 1;
    create_filter_input(&fe.in, L, M, REAL, 4);
    if (kiwi_startup(&fe)) { printf("FAIL: startup\n"); return 1; }
    /* a channel at each named band's centre (8 kHz wide) */
    static tchan_t ch[32]; int nch = 0;
    char b[1024]; snprintf(b, sizeof b, "%s", bands);
    for (char *sv = NULL, *t = strtok_r(b, " ,", &sv); t && nch < 32; t = strtok_r(NULL, " ,", &sv)) {
        double lo = 0, hi = 0;
        if (!strcmp(t, "40m")) { lo = 7.0e6; hi = 7.3e6; } else if (!strcmp(t, "30m")) { lo = 10.1e6; hi = 10.15e6; }
        else if (!strcmp(t, "20m")) { lo = 14.0e6; hi = 14.35e6; } else if (!strcmp(t, "10m")) { lo = 28.0e6; hi = 29.7e6; }
        else { char *d = strchr(t + 1, '-'); if (d) { *d = 0; lo = parse_frequency(t, false); hi = parse_frequency(d + 1, false); } }
        if (hi > lo && !chan_open(&ch[nch], &fe.in, fe.samprate, (lo + hi) / 2)) nch++;
    }
    /* orientation: each band's spectrum in the driver's blocks against the raw ADC snapshots' (radiod's time-domain
     * input), in the snapshots' 4 kHz bins, averaged over the run; and against the snapshots' mirrored about the
     * band's centre (a slice the wrong way round would match that instead) */
    enum { SN = 16384 }; const double sdf = fe.samprate / SN;
    static double pb[SN / 2 + 1], ps[SN / 2 + 1];
    float *sin_ = fftwf_alloc_real(SN); fftwf_complex *sout = fftwf_alloc_complex(SN / 2 + 1);
    fftwf_plan sp = fftwf_plan_dft_r2c_1d(SN, sin_, sout, FFTW_ESTIMATE);
    const double bdf = fe.samprate / (fe.in.ilen + fe.in.impulse_length - 1);
    if (!nch && !chan_open(&ch[0], &fe.in, fe.samprate, 14.1e6)) nch = 1;     /* (a channel paces the loop) */
    const double t_start = mono();
    double cpu0 = -1, tc0 = 0; unsigned long long blocks = 0;
    const float *last_wp = NULL;
    while (mono() - t_start < secs) {
        if (cpu0 < 0 && mono() - t_start > 5) { cpu0 = thread_cpu("kiwi"); tc0 = mono(); }
        for (int i = 0; i < nch; i++) chan_block(&ch[i], 0);
        blocks++;
        if (mono() - t_start < 5 || blocks % 5) continue;
        const float complex *fd = fe.in.fdomain[(fe.in.next_jobnum - 1) % (unsigned) fe.in.nd];
        for (int k = 1; k < SN / 2; k++) {
            const long b0 = lrint((k - 0.5) * sdf / bdf), b1 = lrint((k + 0.5) * sdf / bdf);
            double p = 0; for (long b = b0; b < b1; b++) p += crealf(fd[b] * conjf(fd[b]));
            pb[k] += p;
        }
        const float *wp = fe.in.input_write_pointer.r;
        if (wp != last_wp) {                        /* a new snapshot */
            last_wp = wp;
            /* (back from the write pointer, as radiod's spectrum reads it: before the buffer's start is its mirrored end) */
            const float *base = fe.in.input_buffer, *from = wp - SN;
            if (from < base) from += fe.in.input_buffer_size / sizeof *base;
            for (int i = 0; i < SN; i++) sin_[i] = from[i] * (float) (0.5 - 0.5 * cos(2 * M_PI * i / SN));
            fftwf_execute(sp);
            for (int k = 1; k < SN / 2; k++) ps[k] += crealf(sout[k] * conjf(sout[k]));
        }
    }
    {
        char b2[1024]; snprintf(b2, sizeof b2, "%s", bands);
        for (char *sv = NULL, *t = strtok_r(b2, " ,", &sv); t; t = strtok_r(NULL, " ,", &sv)) {
            double lo = 0, hi = 0;
            char *d = strchr(t + 1, '-'); if (!d) continue;
            *d = 0; lo = parse_frequency(t, false); hi = parse_frequency(d + 1, false);
            const int k0 = (int) ceil(lo / sdf) + 1, k1 = (int) floor(hi / sdf) - 1, n = k1 - k0 + 1;
            if (n < 8) continue;
            double sx = 0, sy = 0, sm = 0, sxx = 0, syy = 0, smm = 0, sxy = 0, smx = 0;
            for (int k = k0; k <= k1; k++) {
                const double x = 10 * log10(pb[k] + 1e-30), y = 10 * log10(ps[k] + 1e-30), m = 10 * log10(ps[k0 + k1 - k] + 1e-30);
                sx += x; sy += y; sm += m; sxx += x * x; syy += y * y; smm += m * m; sxy += x * y; smx += m * x;
            }
            const double cy = (sxy - sx * sy / n) / sqrt((sxx - sx * sx / n) * (syy - sy * sy / n));
            const double cm = (smx - sx * sm / n) / sqrt((sxx - sx * sx / n) * (smm - sm * sm / n));
            if (getenv("KIWI_TEST_DUMP")) {
                char fn[256]; snprintf(fn, sizeof fn, "%s/%s.txt", getenv("KIWI_TEST_DUMP"), t);
                FILE *df = fopen(fn, "w");
                for (int k = k0; k <= k1; k++) fprintf(df, "%.1f %.2f %.2f\n", k * sdf / 1e3, 10 * log10(pb[k] + 1e-30), 10 * log10(ps[k] + 1e-30));
                fclose(df);
            }
            int kb = k0, ks = k0; for (int k = k0; k <= k1; k++) { if (pb[k] > pb[kb]) kb = k; if (ps[k] > ps[ks]) ks = k; }
            printf("%s %s-%s: spectrum vs the ADC snapshots: correlation %.3f, mirrored %.3f; strongest %.0f kHz (blocks), %.0f kHz (snapshots)\n",
                   cy > 0.5 && cy > cm + 0.3 ? "  ok" : "FAIL", t, d + 1, cy, cm, kb * sdf / 1e3, ks * sdf / 1e3);
        }
    }
    const double cpu = thread_cpu("kiwi") - cpu0, wall = mono() - tc0;
    unsigned drops = 0; for (int i = 0; i < nch; i++) drops += ch[i].out.block_drops;
    const double dbfs = 10 * log10(fe.if_power * scale_ADpower2FS(&fe));
    printf("real: %llu blocks in %.1f s (%.1f/s), %u dropped by %d channels; IF power %.1f dBFS; overranges %llu; "
           "driver thread %.1f%% of a core\n", blocks, mono() - t_start, blocks / (mono() - t_start), drops, nch, dbfs,
           (unsigned long long) fe.overranges, 100 * cpu / wall);
    kiwi_shutdown(&fe);
    return drops ? 1 : 0;
}

int main(int argc, char **argv)
{
    const char *mode = argc > 2 ? argv[2] : "clean";
    double secs = argc > 1 ? atof(argv[1]) : 8, keep_from = 3.0, min_snr = 40;
    if (!strcmp(mode, "loss")) { loss_every = 2000; min_snr = 15; }   /* (a loss costs the rest of its SPI frame: 2 ms here) */
    else if (!strcmp(mode, "reconnect")) { drop_host_at = 5; keep_from = 10; if (secs < keep_from + 3) secs = keep_from + 3; }
    else if (!strcmp(mode, "real")) {
        if (argc < 5) { fprintf(stderr, "usage: kiwi_test <seconds> real <address> <bands> [key=value ...]\n"); return 2; }
        return real(secs, argv[3], argv[4], argc - 5, argv + 5);
    }
    else if (strcmp(mode, "clean")) { fprintf(stderr, "usage: kiwi_test [seconds] [clean|loss|reconnect|real]\n"); return 2; }
    printf("---- %s\n", mode);
    setvbuf(stdout, NULL, _IOLBF, 0);
    signal(SIGPIPE, SIG_IGN);
    srand(12345);
    for (int i = 0; i < NT; i++) tone_phase[i] = 2 * M_PI * (rand() / (double) RAND_MAX);
    t0 = mono() - 0.1;
    struct sockaddr_in a = { .sin_family = AF_INET, .sin_addr.s_addr = htonl(INADDR_LOOPBACK) };
    lsock = socket(AF_INET, SOCK_STREAM, 0);
    int one = 1; setsockopt(lsock, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    if (bind(lsock, (struct sockaddr *) &a, sizeof a) || listen(lsock, 2)) { perror("listen"); return 1; }
    socklen_t al = sizeof a; getsockname(lsock, (struct sockaddr *) &a, &al);
    fcntl(lsock, F_SETFL, O_NONBLOCK);
    usock = socket(AF_INET, SOCK_DGRAM, 0);
    if (bind(usock, (struct sockaddr *) &a, sizeof a)) { perror("udp bind"); return 1; }
    int sb = 8 << 20; setsockopt(usock, SOL_SOCKET, SO_SNDBUF, &sb, sizeof sb);
    pthread_t ft; pthread_create(&ft, NULL, fake_thread, NULL);

    /* the config radiod would read */
    char ini[256]; snprintf(ini, sizeof ini, "/tmp/kiwi_test_%d.conf", (int) getpid());
    FILE *f = fopen(ini, "w");
    fprintf(f, "[kiwi]\ndevice = kiwi\naddress = 127.0.0.1:%d\nbands = 40m 30m 20m 21M-24M\ndescription = kiwi test\n", ntohs(a.sin_port));
    fclose(f);
    dictionary *dict = iniparser_load(ini);
    unlink(ini);
    static struct frontend fe;
    pthread_mutex_init(&fe.status_mutex, NULL); pthread_cond_init(&fe.status_cond, NULL);
    if (kiwi_setup(&fe, dict, "kiwi")) { printf("FAIL: setup\n"); return 1; }
    /* radiod's input filter, as radio.c sizes it: 20 ms blocks, overlap 5, 4 buffers */
    const int L = (int) lrint(fe.samprate * 0.02), M = L / (OVERLAP - 1) + 1;
    create_filter_input(&fe.in, L, M, REAL, 4);
    fe.in.perform_inline = true;
    if (kiwi_startup(&fe)) { printf("FAIL: startup\n"); return 1; }

    /* the reference: radiod's normal path, a real tone of the same amplitude as samples */
    static struct frontend ref;
    ref.samprate = fe.samprate; ref.isreal = true; ref.bitspersample = fe.bitspersample; ref.rf_level_cal = fe.rf_level_cal;
    create_filter_input(&ref.in, L, M, REAL, 1);
    ref.in.perform_inline = true;
    tchan_t rc;
    const double fref = TONES[0];
    chan_open(&rc, &ref.in, ref.samprate, fref - 1000);
    {
        const float sc = scale_AD(&ref);
        float *buf = malloc((size_t) L * sizeof *buf);
        double complex z = sc * A_ADC, rot = cexp(I * 2 * M_PI * fref / ref.samprate);
        for (int b = 0; b < 30; b++) {
            for (int i = 0; i < L; i++) { buf[i] = (float) creal(z); z *= rot; }
            z /= cabs(z) / (sc * A_ADC);
            write_rfilter(&ref.in, buf, L);
            chan_block(&rc, b >= 5);
        }
        free(buf);
    }
    double ref_snr, ref_deg;
    const double ref_amp = cabs(fit(&rc, 1000, &ref_snr, &ref_deg));
    printf("reference (radiod's own path): |amplitude| %.6g, SNR %.1f dB, worst block phase %.2f deg\n", ref_amp, ref_snr, ref_deg);

    static tchan_t ch[NT];
    for (int i = 0; i < NT; i++) if (chan_open(&ch[i], &fe.in, fe.samprate, TONES[i] - 1000)) { printf("FAIL: channel\n"); return 1; }
    double cpu0 = -1, tc0 = 0;
    unsigned drops0 = 0;
    while (mono() - t0 < secs) {
        const int keep = mono() - t0 > keep_from;
        if (keep && cpu0 < 0) {
            cpu0 = thread_cpu("kiwi"); tc0 = mono();
            for (int i = 0; i < NT; i++) drops0 += ch[i].out.block_drops;
        }
        for (int i = 0; i < NT; i++) chan_block(&ch[i], keep);
    }
    const double cpu = thread_cpu("kiwi") - cpu0, wall = mono() - tc0;
    int fails = 0;
    unsigned drops = 0; for (int i = 0; i < NT; i++) drops += ch[i].out.block_drops;
    for (int i = 0; i < NT; i++) {
        double snr, deg;
        const double amp = cabs(fit(&ch[i], 1000, &snr, &deg));
        const double rel = 20 * log10(amp / ref_amp);
        const int ok = snr > min_snr && fabs(rel) < 0.5 && (deg < 3 || min_snr < 40);
        fails += !ok;
        printf("%s %10.4f kHz: %.1f s, SNR %5.1f dB, level %+6.2f dB vs reference, worst block phase %5.2f deg\n",
               ok ? "  ok" : "FAIL", TONES[i] / 1e3, ch[i].ny / (double) OUT_RATE, snr, rel, deg);
    }
    /* the snapshots: radiod's time-domain input, as its wide spectrum reads it (back from the write pointer) */
    {
        const int n = 16384;
        float *in = fftwf_alloc_real(n); fftwf_complex *o = fftwf_alloc_complex(n / 2 + 1);
        const float *base = fe.in.input_buffer, *w = fe.in.input_write_pointer.r - n;
        if (w < base) w += fe.in.input_buffer_size / sizeof *base;
        for (int i = 0; i < n; i++) in[i] = w[i] * (float) (0.5 - 0.5 * cos(2 * M_PI * i / n));
        fftwf_plan p = fftwf_plan_dft_r2c_1d(n, in, o, FFTW_ESTIMATE); fftwf_execute(p);
        int found = 0;
        double floor_p = 0; for (int k = 100; k < 200; k++) floor_p += cabsf(o[k]) * cabsf(o[k]) / 100;
        for (int t = 0; t < NT; t++) {
            const int k = (int) lrint(TONES[t] / (fe.samprate / n));
            const double pk = fmax(cabsf(o[k]) * cabsf(o[k]), fmax(cabsf(o[k - 1]) * cabsf(o[k - 1]), cabsf(o[k + 1]) * cabsf(o[k + 1])));
            found += 10 * log10(pk / (floor_p + 1e-30)) > 40;
        }
        const double dbfs = 10 * log10(fe.if_power * scale_ADpower2FS(&fe));
        const int ok = found == NT && fe.if_power > 0;
        fails += !ok;
        printf("%s snapshots: %d of %d tones in radiod's time-domain input; IF power %.1f dBFS\n", ok ? "  ok" : "FAIL", found, NT, dbfs);
    }
    printf("%s %u blocks dropped by the channels\n", drops - drops0 ? "FAIL" : "  ok", drops - drops0);
    if (ch[0].ny < (size_t) (0.9 * (secs - keep_from) * OUT_RATE)) { printf("FAIL: %.1f s of output in %.1f s\n", ch[0].ny / (double) OUT_RATE, secs - keep_from); fails++; }
    fails += drops - drops0 != 0;
    printf("     driver thread: %.1f%% of a core\n", 100 * cpu / wall);
    kiwi_shutdown(&fe);
    atomic_store(&fake_run, 0); pthread_join(ft, NULL);
    printf(fails ? "FAILED: %d\n" : "PASS\n", fails);
    return fails ? 1 : 0;
}
