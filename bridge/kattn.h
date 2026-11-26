// SPDX-License-Identifier: GPL-3.0-or-later
// kattn.h: the automatic RF attenuator ([kbridge] rf_attn = auto), as a function of ADC measurements only, so that
// tools/kattn_test.c can run it against made-up bands. The rules are hl2relay's LNA AGC, slower to give signal back:
// here the attenuator is only there to keep the ADC from clipping, and 0 dB is where it belongs.
//   - more: heavy clipping (a fifth of a block's readings at full scale, or 1 sample in 1000) 12 dB at once; clipping in
//     more than 2 of the last 10 s' blocks 3 dB, if the band itself is near full scale (lone static crashes are left
//     alone: attenuation doesn't stop them); peaks within 1 dB of full scale most of the time over 3 s, 3 dB
//   - less: only when the loudest blocks of the last 30 s are 3 dB or more under the target (-3 dBFS), and 30 s after any
//     change, straight to what brings them there
//   - a setting that clipped isn't gone back to for 60 s, twice as long each time it clips again (up to 16 minutes): a
//     neighbour's transmitter that comes and goes costs a few changes an hour, not one every time
// The history is kept as it is at the antenna socket (dBFS + attenuation), so it stays valid across changes.
#include <math.h>
#include <stdlib.h>
#include <string.h>
#define KATTN_N 300                                     // blocks kept: 30 s of 0.1 s
#define KATTN_TARGET -3.0
typedef struct { double peak_db; int reads, full; uint32_t clipped, samples; } kattn_blk_t;    // 0.1 s: the largest reading, how many were at full scale
typedef struct {
    double attn, in[KATTN_N]; char clip[KATTN_N]; int n, w;
    double t_change, t_more, t_less, before_less, floor, floor_until, floor_t; int started;
    char why[96];
} kattn_t;

static int kattn_cmp(const void *a, const void *b) { const double x = *(const double *) a, y = *(const double *) b; return (x > y) - (x < y); }
static double kattn_pct(const kattn_t *k, int last, double q)      // of the last blocks' levels at the socket
{
    double v[KATTN_N]; const int n = last < k->n ? last : k->n;
    if (!n) return -200;
    for (int i = 0; i < n; i++) v[i] = k->in[(k->w - 1 - i + 2 * KATTN_N) % KATTN_N];
    qsort(v, (size_t) n, sizeof *v, kattn_cmp);
    return v[(int) floor(q * (n - 1) + 0.5)];
}
static void kattn_reset(kattn_t *k, double attn, double t) { memset(k, 0, sizeof *k); k->attn = attn; k->t_change = k->t_more = k->t_less = t; k->t_less -= 1e6; k->before_less = attn; }
static double kattn_go(kattn_t *k, double a, double t) { k->attn = a < 0 ? 0 : a > 31.5 ? 31.5 : a; k->t_change = t; return k->attn; }

static double kattn_step(kattn_t *k, const kattn_blk_t *b, double t)       // every 0.1 s; returns the attenuation to use
{
    if (t - k->t_change < 0.15) return k->attn;         // (the block a change fell in)
    k->in[k->w] = b->peak_db + k->attn; k->clip[k->w] = b->clipped > 0; k->w = (k->w + 1) % KATTN_N; if (k->n < KATTN_N) k->n++;
    int c10 = 0; const int since = (int) ((t - k->t_change) * 10);
    for (int i = 0; i < 100 && i < k->n && i < since; i++) c10 += k->clip[(k->w - 1 - i + KATTN_N) % KATTN_N];
    const int heavy = (b->reads > 0 && b->full * 5 >= b->reads && b->full >= 2) || (b->samples > 0 && b->clipped > b->samples / 1000);
    const double lvl90 = kattn_pct(k, KATTN_N, 0.9) - k->attn, top = kattn_pct(k, KATTN_N, 0.995) - k->attn;
    if ((heavy || (c10 > 2 && lvl90 >= KATTN_TARGET - 8)) && t - k->t_more >= 0.5) {
        double fl = k->attn + 1; if (t - k->t_less < 600 && k->before_less > fl) fl = k->before_less;       // (that step down was a mistake)
        const int again = k->floor_t > 0 && t < k->floor_until + k->floor_t;
        k->floor_t = again ? fmin(2 * k->floor_t, 960) : 60;
        k->floor = t < k->floor_until ? fmax(k->floor, fl) : fl; k->floor_until = t + k->floor_t; k->t_more = t;
        if (k->attn >= 31.5) return k->attn;
        snprintf(k->why, sizeof k->why, heavy ? "heavy clipping" : "clipping in %d blocks within 10 s", c10);
        return kattn_go(k, k->attn + (heavy ? 12 : 3), t);
    }
    if (k->n >= 30 && t - k->t_change >= 3 && kattn_pct(k, 30, 0.5) - k->attn > -1 && k->attn < 31.5) {
        snprintf(k->why, sizeof k->why, "peaks near full scale"); k->t_more = t;
        return kattn_go(k, k->attn + 3, t);
    }
    if (k->attn > 0 && k->n >= KATTN_N && t - k->t_change >= 30 && c10 <= 2 && top < KATTN_TARGET - 3) {
        double a = k->attn - floor((KATTN_TARGET - top) * 2) / 2;                       // 0.5 dB steps
        if (t < k->floor_until && a < k->floor) a = k->floor;
        if (a < 0) a = 0;
        if (a <= k->attn - 1 || (a == 0 && k->attn > 0)) {
            snprintf(k->why, sizeof k->why, "room: the loudest peaks at %.1f dBFS over 30 s", top);
            k->t_less = t; k->before_less = k->attn;
            return kattn_go(k, a, t);
        }
    }
    return k->attn;
}
