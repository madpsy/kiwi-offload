/* kr_probe: a sharedmem consumer for trying a producer out (kradio, or any other).
 *
 *   kr_probe [--shm /kradio] --freq HZ --rate S/s [--width HZ] [--options "bits=12 link=auto"] [--seconds N]
 *            [--grid HZ]
 *
 * Claims a slot, asks for the stream, reads it for N seconds, and says what it got: the rate against this machine's
 * clock, gaps and losses, the level, how the producer's capture times hold up (consecutive anchors against the sample
 * count: the rate in the producer's time; anchors against arrival: the latency), and the strongest carriers with
 * their offsets from a channel grid (broadcast AM: 5 kHz) - a check of the frequency. Exit status 0 if the stream was
 * continuous and at its rate.
 */
#define _GNU_SOURCE 1
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <complex.h>
#include <signal.h>
#include <unistd.h>
#include "sharedmem.h"

static double mono(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec * 1e-9; }
static int64_t real_ns(void) { struct timespec t; clock_gettime(CLOCK_REALTIME, &t); return (int64_t) t.tv_sec * 1000000000LL + t.tv_nsec; }
static volatile sig_atomic_t stop;
static void on_sig(int s) { (void) s; stop = 1; }

static void fft(double complex *x, int n)          /* in place, radix 2 */
{
    for (int i = 1, j = 0; i < n; i++) {
        int b = n >> 1; for (; j & b; b >>= 1) j ^= b; j |= b;
        if (i < j) { double complex t = x[i]; x[i] = x[j]; x[j] = t; }
    }
    for (int len = 2; len <= n; len <<= 1) {
        const double complex w = cexp(-2 * M_PI * I / len);
        for (int i = 0; i < n; i += len) {
            double complex u = 1;
            for (int k = 0; k < len / 2; k++, u *= w) {
                const double complex a = x[i + k], b = x[i + k + len / 2] * u;
                x[i + k] = a + b; x[i + k + len / 2] = a - b;
            }
        }
    }
}

int main(int argc, char **argv)
{
    const char *shm = "/kradio", *options = "";
    double freq = 0, rate = 0, width = 0, secs = 30, grid = 5000;
    for (int i = 1; i < argc; i += 2) {
        if (!strcmp(argv[i], "--status")) { i--; continue; }
        if (i + 1 >= argc) { fprintf(stderr, "%s needs a value\n", argv[i]); return 2; }
        if (!strcmp(argv[i], "--shm")) shm = argv[i + 1];
        else if (!strcmp(argv[i], "--freq")) freq = atof(argv[i + 1]);
        else if (!strcmp(argv[i], "--rate")) rate = atof(argv[i + 1]);
        else if (!strcmp(argv[i], "--width")) width = atof(argv[i + 1]);
        else if (!strcmp(argv[i], "--options")) options = argv[i + 1];
        else if (!strcmp(argv[i], "--seconds")) secs = atof(argv[i + 1]);
        else if (!strcmp(argv[i], "--grid")) grid = atof(argv[i + 1]);
        else { fprintf(stderr, "unknown option %s\n", argv[i]); return 2; }
    }
    int status_only = 0;
    for (int i = 1; i < argc; i++) if (!strcmp(argv[i], "--status")) status_only = 1;
    if (status_only) {                              /* every slot, as it stands */
        char err[200];
        sm_hdr_t *h = sm_attach(shm, err, sizeof err);
        if (!h) { printf("%s\n", err); return 1; }
        static const char *names[] = { "free", "claimed", "waiting", "active", "refused" };
        printf("%s: %s, instance %08x, heartbeat %u\n", shm, h->producer, h->instance, SM_LOAD(&h->heartbeat));
        printf("slot owner     gen  wr            rd            behind  sleeping want          level    state    msg\n");
        for (unsigned i = 0; i < h->nslots; i++) {
            sm_slot_t *s = sm_slot(h, i); sm_status_t st; sm_status(s, &st);
            const uint64_t wr = SM_LOAD(&s->wr), rd = SM_LOAD(&s->rd);
            if (!SM_LOAD(&s->owner) && !wr) continue;
            double pw = 0; const float *ring = sm_ring(h, i);      /* the newest 4096 samples' level */
            for (uint64_t k = wr - 4096; k < wr; k++) { const float *x = ring + 2 * (k & (h->ring - 1)); pw += x[0] * x[0] + x[1] * x[1]; }
            printf("%4u %08x %4u %-13llu %-13llu %7lld %8u %-13llu %6.1f   %-8s %s\n", i, SM_LOAD(&s->owner), SM_LOAD(&s->gen),
                   (unsigned long long) wr, (unsigned long long) rd, (long long) (wr - rd), SM_LOAD(&s->sleeping),
                   (unsigned long long) SM_LOAD(&s->want), 10 * log10(pw / 4096 / (32768.0 * 32768.0) + 1e-30),
                   st.state < 5 ? names[st.state] : "?", st.msg);
        }
        return 0;
    }
    if (freq <= 0 || rate <= 0) {
        fprintf(stderr, "usage: kr_probe [--shm /kradio] --freq HZ --rate S/s [--width HZ] [--options \"...\"] [--seconds N] [--grid HZ]\n");
        return 2;
    }
    setvbuf(stdout, NULL, _IOLBF, 0);
    signal(SIGINT, on_sig); signal(SIGTERM, on_sig);
    char err[200];
    sm_hdr_t *h = sm_attach(shm, err, sizeof err);
    if (!h) { printf("%s\n", err); return 1; }
    sm_alive_t alive = { 0, 0 };
    printf("producer: %s (%u slots of %u samples)%s\n", h->producer, h->nslots, h->ring, sm_producer_alive(h, &alive) ? "" : "");
    const uint32_t token = (uint32_t) getpid() * 2654435761u | 1;
    const int slot = sm_claim(h, -1, token);
    if (slot < 0) { printf("no free slot\n"); return 1; }
    sm_slot_t *s = sm_slot(h, (unsigned) slot);
    sm_req_t r; memset(&r, 0, sizeof r);
    r.freq_hz = freq; r.samprate = rate; r.width_hz = width;
    snprintf(r.options, sizeof r.options, "%s", options);
    snprintf(r.label, sizeof r.label, "kr_probe %d", (int) getpid());
    sm_request(s, token, &r);
    sm_reader_t rd; sm_reader_start(s, &rd);
    printf("slot %d: asked for %.3f kHz, %.0f S/s%s%s\n", slot, freq / 1e3, rate, options[0] ? ", " : "", options);

    /* wait until it streams */
    sm_status_t st; const double t_ask = mono();
    for (;;) {
        sm_status(s, &st);
        if (st.state == SM_ST_ACTIVE && SM_LOAD(&s->wr) != rd.rd) break;
        if (st.state == SM_ST_REFUSED) { printf("refused: %s\n", st.msg); sm_release(s, token); return 1; }
        if (mono() - t_ask > 10) { printf("nothing after 10 s (state %u: %s)\n", st.state, st.msg); sm_release(s, token); return 1; }
        sm_beat(s); usleep(20000);
    }
    printf("streaming after %.0f ms: %s; usable %+.0f..%+.0f Hz\n", (mono() - t_ask) * 1e3, st.source, st.low_edge, st.high_edge);

    const int NF = 1 << 18;                         /* the spectrum: the last NF samples */
    float *last = malloc((size_t) NF * 8); double complex *x = malloc((size_t) NF * sizeof *x);
    static float buf[2 * 16384];
    sm_reader_start(s, &rd);
    unsigned long long got = 0; double pw = 0; uint64_t n_pw = 0, lpos = 0;
    double t_first = 0, t_end = mono() + secs;
    sm_status_t a0 = { 0 }; int have_a0 = 0;
    double lat_min = 1e9, lat_max = -1e9, anc_err_max = 0; int anchors = 0;
    uint32_t last_seq = 0;
    while (!stop && mono() < t_end) {
        if (sm_wait(s, &rd, 4096, 200) < 4096) continue;
        const uint64_t n0 = rd.rd;
        const uint64_t n = sm_copy(h, (unsigned) slot, &rd, buf, 16384);
        if (!n) continue;
        const double t = mono(); const int64_t now = real_ns();
        if (!t_first) t_first = t;
        else got += n;
        for (uint64_t i = 0; i < n; i++) {
            const double re = buf[2 * i], im = buf[2 * i + 1];
            pw += re * re + im * im; n_pw++;
            last[2 * (lpos % NF)] = buf[2 * i]; last[2 * (lpos % NF) + 1] = buf[2 * i + 1]; lpos++;
        }
        sm_status(s, &st);
        if (st.anchor_src && st.anchor_seq != last_seq) {
            last_seq = st.anchor_seq;
            /* the newest sample we hold: captured when, arrived now */
            const double cap = (double) st.anchor_ns + ((double) (int64_t) (n0 + n - 1 - st.anchor_n)) * 1e9 / rate;
            const double lat = (now - cap) / 1e6;
            if (lat < lat_min) lat_min = lat;
            if (lat > lat_max) lat_max = lat;
            if (have_a0) {                          /* the anchors against the sample count */
                const double pred = (double) a0.anchor_ns + (double) (int64_t) (st.anchor_n - a0.anchor_n) * 1e9 / rate;
                const double e = fabs(st.anchor_ns - pred);
                if (getenv("KR_ANCHORS")) printf("anchor %u: n %llu, %+.0f ns against the first\n", st.anchor_seq,
                                                 (unsigned long long) st.anchor_n, st.anchor_ns - pred);
                if (st.discont == a0.discont && e > anc_err_max) anc_err_max = e;
            } else { a0 = st; have_a0 = 1; }
            anchors++;
        }
    }
    const double dt = mono() - t_first;
    sm_status(s, &st);
    const double meas = got / dt;
    printf("got %llu samples in %.2f s: %.1f S/s by this machine's clock (%+.0f ppm), lost %llu, restarts %u\n", got, dt,
           meas, (meas / rate - 1) * 1e6, (unsigned long long) rd.lost, rd.restarts);
    printf("producer: %u gaps (%llu samples zero-filled), %u discontinuities, %s\n", st.gaps,
           (unsigned long long) st.gap_samples, st.discont, st.msg);
    printf("level: %.1f dBFS (full scale = 2^%u)\n", 10 * log10(pw / (n_pw ? n_pw : 1) / pow(2, 2 * (st.bits - 1)) + 1e-30), st.bits - 1);
    if (anchors)
        printf("capture times (%s): %d anchors, the latest %.1f s on from the first; against the sample count: worst %.0f ns; "
               "capture to arrival here: %.1f..%.1f ms\n", st.anchor_src == SM_TIME_GPS ? "GPS" : "system clock", anchors,
               (double) (st.anchor_ns - a0.anchor_ns) / 1e9, anc_err_max, lat_min, lat_max);
    else printf("capture times: none\n");
    if (lpos >= (uint64_t) NF) {                    /* the strongest carriers */
        for (int i = 0; i < NF; i++) {
            const uint64_t k = (lpos + (uint64_t) i) % NF;
            const double w = 0.5 - 0.5 * cos(2 * M_PI * i / NF);
            x[i] = w * (last[2 * k] + I * last[2 * k + 1]);
        }
        fft(x, NF);
        double *p = malloc((size_t) NF * sizeof *p);
        for (int i = 0; i < NF; i++) p[i] = creal(x[i] * conj(x[i]));
        const double bin = rate / NF;
        printf("strongest carriers (bins of %.2f Hz, grid %.0f Hz):\n", bin, grid);
        for (int found = 0; found < 8; found++) {
            int best = -1;
            for (int i = 2; i < NF - 2; i++) {
                const double f = (i < NF / 2 ? i : i - NF) * bin;
                if (f < st.low_edge || f > st.high_edge) continue;
                if (p[i] > p[i - 1] && p[i] >= p[i + 1] && (best < 0 || p[i] > p[best])) best = i;
            }
            if (best < 0) break;
            /* the peak's centre: a parabola through the log powers */
            const double l = log(p[best - 1] + 1e-30), c = log(p[best] + 1e-30), rr = log(p[best + 1] + 1e-30);
            const double d = 0.5 * (l - rr) / (l - 2 * c + rr);
            const double f = freq + ((best < NF / 2 ? best : best - NF) + d) * bin;
            const double off = f - grid * round(f / grid);
            printf("  %12.2f Hz  %6.1f dB  %+7.2f Hz off the grid\n", f, 10 * log10(p[best] + 1e-30), off);
            for (int k = best - 20; k <= best + 20; k++) if (k > 0 && k < NF) p[k] = 0;
        }
        free(p);
    }
    sm_release(s, token);
    /* (the rate is read in blocks of up to 16384 samples: a short run can't tell it finer than a couple of them) */
    const double tol = 1e-4 + 2 * 16384 / (rate * (dt > 1 ? dt : 1));
    const int ok = !rd.lost && st.discont == 0 && fabs(meas / rate - 1) < tol;
    printf("%s\n", ok ? "OK" : "PROBLEMS");
    return ok ? 0 : 1;
}
