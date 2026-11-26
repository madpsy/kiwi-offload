// kattn_test: the automatic attenuator (bridge/kattn.h) against made-up bands (make kattn_test)
#include <stdint.h>
#include <stdio.h>
#include "../bridge/kattn.h"
static double u(void) { return rand() / (RAND_MAX + 1.0); }
typedef double (*band_f)(double t);                     // the band's peak level at the socket, dB over the ADC's full scale
static struct { double t, a; } ch[2000]; static int nch; static double clipped_s, attn_end, attn_max;
static void run(band_f f, double secs, double crash_per_min)
{
    kattn_t k; kattn_reset(&k, 0, 0); nch = 0; clipped_s = 0; attn_max = 0; double a = 0; srand(1);
    for (int i = 1; i <= secs * 10; i++) {
        const double t = i * 0.1; kattn_blk_t b = { -200, 6, 0, 0, 12288000 };
        for (int r = 0; r < 6; r++) {
            const double p = f(t) + 1.5 * (u() - 0.5) - a;
            if (p >= 0) { b.full++; b.clipped += (uint32_t) (20 + 3000 * p * p); }
            if (p > b.peak_db) b.peak_db = p > 0 ? 0 : p;
        }
        if (u() < crash_per_min / 600) { b.full++; b.clipped += 200; b.peak_db = 0; }      // a static crash: one reading
        if (b.clipped) clipped_s += 0.1;
        const double n = kattn_step(&k, &b, t);
        if (n != a) { if (nch < 2000) { ch[nch].t = t; ch[nch++].a = n; } a = n; if (a > attn_max) attn_max = a; }
    }
    attn_end = a;
}
static double quiet(double t) { (void) t; return -25; }
static double strong(double t) { (void) t; return 6; }
static double very(double t) { (void) t; return 30; }
static double evening(double t) { return t < 600 ? -20 + 30 * t / 600 : t < 1200 ? 10 : 10 - 30 * (t - 1200) / 600; }
static double fading(double t) { return 1.5 + 4 * sin(2 * M_PI * t / 15); }
static double onoff(double t) { return fmod(t, 120) < 20 ? 8 : -20; }         // a neighbour's transmitter: 20 s in every 2 minutes
static int bad;
static void check(const char *nm, int ok) { printf("%-34s %3d changes, ends at %4.1f dB (most %4.1f), %5.1f s with clipping: %s\n", nm, nch, attn_end, attn_max, clipped_s, ok ? "ok" : "FAILED"); bad += !ok; }
int main(void)
{
    run(quiet, 1800, 0);      check("quiet band, 30 min", nch == 0);
    run(quiet, 1800, 5);      check("quiet band with static crashes", nch == 0);
    run(strong, 600, 0);      check("6 dB too strong", attn_end >= 7 && attn_end <= 13 && nch <= 8 && clipped_s < 5);
    run(very, 600, 0);        check("30 dB too strong", attn_end >= 31 && clipped_s < 5);
    run(evening, 2400, 0);    check("up 30 dB and down again", attn_end == 0 && attn_max >= 10 && nch < 40 && clipped_s < 10);
    run(fading, 3600, 0);     check("fading +-4 dB over 15 s, 1 h", nch <= 25 && attn_end >= 4 && clipped_s < 30);
    run(onoff, 3600, 0);      check("strong for 20 s in 2 min, 1 h", nch <= 25 && clipped_s < 40);
    printf(bad ? "%d FAILED\n" : "all passed\n", bad); return bad != 0;
}
