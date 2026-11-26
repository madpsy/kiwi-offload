// SPDX-License-Identifier: GPL-3.0-or-later
// kw888_front.c (included by khw.c): the Web-888's front end beyond the attenuator's setting:
//   - rf_attn = auto: the attenuator by itself (kattn.h), from the FPGA's ADC peak meter (the largest of the last 2^20
//     samples: 8.5 ms) read 60 times a second, and its count of clipped samples, which misses none
//   - the ADC's own pins (LTC2208): adc_pga = on gives 3.5 dB more gain (full scale 1.5 V peak to peak, not 2.25);
//     adc_dither = on spreads the converter's own spurs into noise
//   - antenna = 1,3: which of the six 3.3 V lines on the EXTIO header are high, for an antenna switch
//   - the LED: kleds.c
#include "kattn.h"
enum { W8_ANT = 0x3f << 8, W8_DITH = 1 << 14, W8_PGA = 1 << 15 };
static struct { volatile int on; volatile int reset; volatile double peak_db; pthread_mutex_t mu; } fr = { .peak_db = -200, .mu = PTHREAD_MUTEX_INITIALIZER };

static double w8_dbfs(uint32_t v) { return 20 * log10((v + 0.5) / 32768); }
static void w8_attn_db(double db) { pthread_mutex_lock(&fr.mu); w8_attn((int) (db * 2)); HW.attn_db = (int) (db * 2) / 2.0; pthread_mutex_unlock(&fr.mu); }
static void *w8_front_thread(void *arg)
{
    (void) arg; pthread_setname_np(pthread_self(), "kb-front"); ko_thread_normal();
    kattn_t k; kattn_blk_t b = { .peak_db = -200 }; double t0 = now_s(), sec = -200, t_sec = t0; uint32_t ovf = w8.sts[W8S_OVF];
    kattn_reset(&k, HW.attn_db, t0);
    for (;;) {
        sleep_us(16000);
        const uint32_t pk = w8.sts[W8S_PEAK] & 0x7fff; const double p = w8_dbfs(pk), t = now_s();
        b.reads++; b.full += pk >= 32760; if (p > b.peak_db) b.peak_db = p;
        if (t - t0 < 0.1) continue;
        const uint32_t o = w8.sts[W8S_OVF]; b.clipped = o - ovf; ovf = o; b.samples = (uint32_t) ((t - t0) * ADC_CLOCK_NOM); t0 = t;
        if (b.peak_db > sec) sec = b.peak_db;
        if (t - t_sec >= 1) { fr.peak_db = sec; sec = -200; t_sec = t; }
        if (fr.reset || !fr.on) { fr.reset = 0; kattn_reset(&k, HW.attn_db, t); }
        else {
            const double was = k.attn, a = kattn_step(&k, &b, t);
            if (a != was) { w8_attn_db(a); printf("RF attenuator: %.1f -> %.1f dB (auto: %s)\n", was, a, k.why); }
        }
        b = (kattn_blk_t) { .peak_db = -200 };
    }
    return NULL;
}
static unsigned w8_antennas(const char *s)              // "1,3" -> lines 1 and 3
{
    unsigned m = 0;
    for (; s && *s; s++) if (*s >= '1' && *s <= '6') m |= 1u << (*s - '1');
    return m;
}
// kweb's admin page (op 68; bits: which): 1 the gain, 2 dither, 3 the antenna lines (a mask)
static void w8_front_set(unsigned what, unsigned v)
{
    if (what == 1) { w8_ctl(W8_PGA, v ? W8_PGA : 0); fr.reset = 1; printf("ADC gain: %s\n", v ? "+3.5 dB" : "normal"); }
    else if (what == 2) { w8_ctl(W8_DITH, v ? W8_DITH : 0); printf("ADC dither: %s\n", v ? "on" : "off"); }
    else if (what == 3) {
        w8_ctl(W8_ANT, (v & 63) << 8); char l[16] = ""; int n = 0;
        for (int i = 0; i < 6; i++) if (v >> i & 1) n += snprintf(l + n, sizeof l - (size_t) n, "%s%d", n ? "," : "", i + 1);
        printf("antenna lines: %s\n", *l ? l : "none");
    }
}
static void w8_front_start(void)
{
    const char *g = getenv("KB_ADC_PGA"), *d = getenv("KB_ADC_DITHER"), *a = getenv("KB_ANTENNA");
    if (g && kg_on(g)) w8_front_set(1, 1);
    if (d && kg_on(d)) w8_front_set(2, 1);
    if (a && w8_antennas(a)) w8_front_set(3, w8_antennas(a));
    const char *r = getenv("KB_RF_ATTN"); fr.on = r && !strcasecmp(r, "auto");
    pthread_t th; if (pthread_create(&th, NULL, w8_front_thread, NULL) == 0) pthread_detach(th);
}
