// SPDX-License-Identifier: GPL-3.0-or-later
// kw888_clk.c (included by kw888_kb.c): the Web-888's clocks, set up from any state, a cold start included (nothing else
// has to have run). An Si5351A on I2C bus 0 (address 0x60), registers as in Silicon Labs' AN619:
//   reference  the 24.576 MHz TCXO, or 10 MHz from the EXT CLK connector: a switch before the chip (MIO 49: high = TCXO)
//   PLLA       6 x the ADC's clock; CLK0 = PLLA / 6. Slices image: 30 x 24.576 = 737.28 -> 122.88 MHz (whole numbers only:
//              the cleanest). Whole-band image: 31 41/64 x 24.576 = 777.6 -> 129.6 MHz, an RX888's clock, so that programs made
//              for its 64.8 MS/s (UberSDR's 0-30 MHz, radiod's FFT plans) fit
//   PLLB       CLK2, the EXT CLK connector as an output (and the VHF input's 110.592 MHz ADC clock)
// The chip is left alone when it is already set so, and running: restarting kbridge then doesn't disturb the ADC clock.
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
static double adc_nom;                                  // (kbridge.c's: the ADC clock wanted)
enum { SI_ADDR = 0x60, W8_REFSEL = 49, SI_FINE = 1048575 };
static struct { int fd; double ref; double out_hz, out_ppm; int out_n, out_whole; } si = { .fd = -1 };

static int si_open(void)
{
    if (si.fd >= 0) return 0;
    const int fd = open("/dev/i2c-0", O_RDWR | O_CLOEXEC);
    if (fd < 0) return -1;
    if (ioctl(fd, I2C_SLAVE_FORCE, SI_ADDR) != 0) { const int e = errno; close(fd); errno = e; return -1; }
    si.fd = fd; return 0;
}
static int si_get(int reg) { uint8_t r = (uint8_t) reg, v; return write(si.fd, &r, 1) == 1 && read(si.fd, &v, 1) == 1 ? v : -1; }
static int si_put(int reg, const uint8_t *v, int n)
{
    uint8_t b[12] = { (uint8_t) reg }; memcpy(b + 1, v, (size_t) n);
    return write(si.fd, b, (size_t) n + 1) == n + 1 ? 0 : -1;
}
static int si_set(int reg, int v) { const uint8_t b = (uint8_t) v; return si_put(reg, &b, 1); }
static void si_ratio(double x, uint32_t den, uint8_t r[8])  // a + b/c as the chip has it (P1, P2, P3; no R divider)
{
    uint32_t a = (uint32_t) floor(x), b = (uint32_t) llround((x - a) * den), c = den;
    if (den == SI_FINE)                                     // the best of the 256 largest denominators: ~1e-10, and a small
        for (uint32_t k = den - 255; k < den; k++) {        // correction then changes only the numbers' last bytes (no jump)
            const uint32_t q = (uint32_t) llround((x - a) * k);
            if (fabs((double) q / k - (x - a)) < fabs((double) b / c - (x - a)) - 1e-15) { b = q; c = k; }
        }
    if (b >= c) { a++; b = 0; }
    if (!b) c = 1;
    const uint32_t f = (uint32_t) (128ull * b / c), p1 = 128 * a + f - 512, p2 = (uint32_t) (128ull * b - (uint64_t) c * f);
    const uint8_t v[8] = { (uint8_t) (c >> 8), (uint8_t) c, (uint8_t) (p1 >> 16 & 3), (uint8_t) (p1 >> 8), (uint8_t) p1,
                           (uint8_t) ((c >> 16 & 15) << 4 | (p2 >> 16 & 15)), (uint8_t) (p2 >> 8), (uint8_t) p2 };
    memcpy(r, v, 8);
}
static int si_wait(int mask, double secs)                   // until these status bits are clear: 0, else what is still set
{
    const double t0 = now_s(); int v;
    do { v = si_get(0); if (v >= 0 && !(v & mask)) return 0; sleep_us(2000); } while (now_s() - t0 < secs);
    return v < 0 ? 0xff : v & mask;
}
// The status bits that were ever set during that long (the chip's sticky copy of them: register 1): a reference that is
// too weak locks for moments, and the live bits alone can miss that
static int si_steady(int mask, double secs)
{
    if (si_set(1, 0) != 0) return 0xff;
    sleep_us((unsigned) (secs * 1e6));
    const int v = si_get(1), l = si_get(0); return v < 0 || l < 0 ? 0xff : (v | l) & mask;
}
// CLK2: 0.5-112 MHz from PLLB; ppm: the reference's measured error, taken out (the output is then as good as GPS). The
// cleanest are the frequencies whose ratio to 24.576 MHz is whole (24.576, 12.288, 30.72, 61.44...), uncorrected; 10 MHz and
// any corrected one need PLLB's fraction, which adds jitter
static int si_out_ratio(double hz, double ppm, uint8_t r[8])
{
    if (!si.out_n) {                                        // the divider: even; one that makes PLLB's ratio whole, if there is one
        int n = (int) ceil(600e6 / hz); if (n & 1) n++; if (n < 8) n = 8;
        si.out_n = n; si.out_whole = 0;
        for (int pass = 0; pass < 2 && !si.out_whole; pass++)       // (even ratios first: the quietest)
            for (int k = n; k <= 2048 && hz * k <= 900e6; k += 2) {
                const double x = hz * k / si.ref; const long m = lround(x);
                if (fabs(x - m) < 1e-9 && (pass || !(m & 1))) { si.out_n = k; si.out_whole = 1; break; }
            }
    }
    const double vco = hz * si.out_n;
    if (hz < 0.5e6 || vco > 900e6 || si.out_n > 2048) return -1;
    si_ratio(vco / (si.ref * (1 + ppm * 1e-6)), SI_FINE, r);
    return 0;
}
// [kbridge] clock_out_gps = auto (on, but for whole ratios) | on | off
static int cfg_gps_out(void)
{
    const char *g = cfg_load("clock_out_gps"); if (!g || !*g) g = getenv("KB_CLOCK_OUT_GPS");
    return !g || !*g || !strcasecmp(g, "auto") ? !si.out_whole : !strcmp(g, "1") || !strcasecmp(g, "on") || !strcasecmp(g, "yes") || !strcasecmp(g, "true");
}
static int w8_clk_try(int ext, double ref, double out_hz)
{
    uint8_t pa[8], ms0[8], pb[8] = { 0 }, ms2[8] = { 0 }, now[32], z[8] = { 0 };
    si.ref = ref; si.out_hz = 0; si.out_n = 0; si.out_ppm = 0;
    const double ra = 6 * adc_nom / ref; const int whole = fabs(ra - round(ra)) < 1e-9 && !((int) round(ra) & 1);
    si_ratio(ra, whole ? 1 : 1000000, pa); si_ratio(6, 1, ms0);
    const int out = out_hz > 0 && !ext;                     // (one connector: an input when the reference comes in there)
    if (out) {
        if (si_out_ratio(out_hz, 0, pb) != 0) printf("clock_out = %.0f Hz: 0.5 to 112 MHz only: off\n", out_hz);
        else { si_ratio(si.out_n, 1, ms2); si.out_hz = out_hz; }
    }
    const int c0 = 0x4f, c2 = si.out_hz > 0 ? 0x6f : 0x80;  // (CLK0: whole-number divider, PLLA, 8 mA; CLK2 the same, PLLB)
    const int c6 = 0x80 | (whole ? 0x40 : 0), c7 = 0x80 | (si.out_hz > 0 && si.out_whole && !cfg_gps_out() ? 0x40 : 0), oe = si.out_hz > 0 ? 0xfa : 0xfe;
    // as wanted already?
    int same = 1; for (int i = 0; i < 32; i++) { const int v = si_get(26 + i); if (v < 0) return -1; now[i] = (uint8_t) v; }
    same &= !memcmp(now, pa, 8) && !memcmp(now + 16, ms0, 8) && si_get(16) == c0 && si_get(3) == oe && si_get(18) == c2 && si_get(22) == c6 && !(si_get(15) & 12);
    if (si.out_hz > 0) { if (memcmp(now + 8, pb, 8)) same = 0; for (int i = 0; i < 8; i++) same &= si_get(58 + i) == ms2[i]; }
    w8_gpio_map(); same &= !!(w8k.gpio[0x64 / 4] >> (W8_REFSEL - 32) & 1) == !ext;
    if (same && !(si_get(0) & 0xa0) && !(ext && si_steady(0x20, 0.3))) { printf("clocks: ADC %.2f MHz from the %s: already running\n", adc_nom / 1e6, ext ? "EXT CLK input" : "TCXO"); return 0; }

    w8_gpio(W8_REFSEL, !ext); sleep_us(10000);
    if (si_wait(0x80, 0.5)) return -1;                      // (the chip starts up after power-on)
    int e = si_set(3, 0xff);                                // outputs off, everything powered down
    for (int i = 0; i < 8; i++) e |= si_set(16 + i, 0x80);
    e |= si_set(2, 0) | si_set(9, 0xff) | si_set(15, 0) | si_set(149, 0) | si_set(183, 0x12);  // no interrupts, OEB pin ignored, both PLLs on XA, no spread, no load
    e |= si_put(26, pa, 8) | si_put(34, si.out_hz > 0 ? pb : z, 8) | si_put(42, ms0, 8) | si_put(58, ms2, 8);
    for (int i = 165; i <= 170; i++) e |= si_set(i, 0);     // no phase offsets
    e |= si_set(22, c6) | si_set(23, c7) | si_set(16, c0) | si_set(18, c2);
    e |= si_set(177, 0xac); sleep_us(5000); e |= si_set(3, oe);
    if (e) return -1;
    const int m = si.out_hz > 0 ? 0xe0 : 0xa0; int bad = si_wait(m, 0.2); const int never = bad;
    if (!bad) bad = si_steady(m & 0x60, 0.3);
    if (bad) { printf("clocks: %s to the %s (status 0x%02x)\n", never ? "no lock" : "no steady lock", ext ? "EXT CLK input" : "TCXO", bad); return 1; }
    printf("clocks: ADC %.2f MHz from the %s", adc_nom / 1e6, ext ? "EXT CLK input" : "TCXO");
    if (si.out_hz > 0) printf(", %.6f MHz out of EXT CLK (%s, %s)", si.out_hz / 1e6, si.out_whole ? "whole ratio" : "fractional ratio", cfg_gps_out() ? "corrected by GPS" : "not corrected");
    puts("");
    return 0;
}
// [kbridge] ext_clock = on: the reference from EXT CLK (ext_clock_hz, 10 MHz by default); without a signal there the
// TCXO. clock_out = Hz: that frequency out of the same connector instead
static void w8_clocks(void)
{
    const char *x = cfg_load("ext_clock"), *h = cfg_load("ext_clock_hz"), *o = cfg_load("clock_out");
    double hz = h && *h ? atof(h) : 10e6; const double out = o ? atof(o) : 0; const int ext = x && (!strcmp(x, "1") || !strcasecmp(x, "on") || !strcasecmp(x, "yes") || !strcasecmp(x, "true"));
    if (si_open() != 0) load_fail(1, "the clock chip (/dev/i2c-0): %s", strerror(errno));
    if (ext && (hz < 10e6 || hz > 40e6)) { printf("ext_clock_hz %.0f: 10 to 40 MHz; using 10\n", hz); hz = 10e6; }
    if (ext && out > 0) printf("clock_out: EXT CLK is an input (ext_clock = on): no output\n");
    int r = ext ? w8_clk_try(1, hz, 0) : 1;
    if (ext && r) printf("ext_clock: no usable %.3f MHz at EXT CLK: on the TCXO instead\n", hz / 1e6);
    if (r) r = w8_clk_try(0, 24.576e6, out);
    if (r) load_fail(1, "the clock chip %s", r < 0 ? "doesn't answer (I2C)" : "has no clock from its TCXO");
}
static int w8_clk_ext(void) { w8_gpio_map(); return !(w8k.gpio[0x64 / 4] >> (W8_REFSEL - 32) & 1); }   // running on EXT CLK?
// While running on EXT CLK (every second): 1 when its signal was lost and the TCXO has taken over. The ADC clock is never
// stopped for it: both cores could be waiting for the FPGA, which needs that clock to answer. The PLL runs on by itself
// without a reference, then settles on the new one. It stays on the TCXO until kbridge loads the FPGA again
static int w8_clk_watch(void)
{
    static int bad; uint8_t pa[8]; int v;
    if (si_open() != 0 || (v = si_get(0)) < 0) return 0;
    if (!(v & 0x20)) { bad = 0; return 0; }
    if (++bad < 2) { sleep_us(20000); v = si_get(0); if (v < 0 || !(v & 0x20)) { bad = 0; return 0; } }
    const double ra = 6 * adc_nom / 24.576e6; const int whole = fabs(ra - round(ra)) < 1e-9 && !((int) round(ra) & 1);
    si_ratio(ra, whole ? 1 : 1000000, pa);
    int e = si_put(26, pa, 8); w8_gpio(W8_REFSEL, 1); sleep_us(1000);
    e |= si_set(22, whole ? 0xc0 : 0x80) | si_set(177, 0x20);       // (PLLA's ratio for the TCXO again, and restarted)
    si.ref = 24.576e6; bad = 0; const int left = si_wait(0x20, 0.2);
    printf("clocks: the signal at EXT CLK is gone: on the TCXO now%s\n", e || left ? " (NO LOCK)" : "");
    return 1;
}
// the output corrected with the GPS-measured clock (kw888_gps.c; every pulse): without a glitch, PLLB's fraction only
static void w8_clk_trim(double ppm)
{
    static int st; uint8_t r[8];
    if (!st) {
        const char *o = getenv("KB_CLOCK_OUT"); st = 2;
        if (o && atof(o) > 0 && !w8_clk_ext() && si_open() == 0) { si.ref = 24.576e6; si.out_hz = atof(o); if (si_out_ratio(si.out_hz, 0, r) == 0 && cfg_gps_out()) st = 1; }
    }
    if (st != 1 || fabs(ppm - si.out_ppm) < 0.002 || si_out_ratio(si.out_hz, ppm, r) != 0) return;
    if (si_put(34, r, 8) == 0) { if (si.out_ppm == 0) printf("clocks: EXT CLK's %.6f MHz corrected by GPS (%+.3f ppm)\n", si.out_hz / 1e6, -ppm); si.out_ppm = ppm; }
}
