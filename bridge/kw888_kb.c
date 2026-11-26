// SPDX-License-Identifier: GPL-3.0-or-later
// kw888_kb.c (included by kbridge.c): the Web-888 as one of kbridge's boards. The Kiwi's eCPU commands become register
// writes, the local ring's groups the same ring records as the SPI PRU's, so the drain loop, the allocator, the waterfall,
// the snapshots and kweb are the same code. The host's slices don't come here: the FPGA writes them into the network
// ring as finished datagrams, and w8_sender (kw888.c) hands those to the kernel without touching them.
#include "kw888.c"
static struct { pthread_mutex_t mu; u4_t gen; volatile u4_t *gpio; } w8k = { .mu = PTHREAD_MUTEX_INITIALIZER };

// ---- the Zynq's GPIO (PS: works whatever the FPGA does): MIO pins, and the image's health on EMIO 0..7
static void w8_gpio_map(void)
{
    if (w8k.gpio) return;
    int m = open("/dev/mem", O_RDWR | O_SYNC); if (m < 0) die("open /dev/mem: %s", strerror(errno));
    void *p = mmap(0, 4096, PROT_READ | PROT_WRITE, MAP_SHARED, m, 0xE000A000); close(m);
    if (p == MAP_FAILED) die("mmap GPIO: %s", strerror(errno));
    w8k.gpio = p;
}
static void w8_gpio(int pin, int v)
{
    w8_gpio_map();
    const int bank = pin >= 32, b = pin - 32 * bank, hi = b >= 16;
    const u4_t w = ~(1u << (b & 15)) << 16 | (u4_t) !!v << (b & 15);        // MASK_DATA: only this pin
    w8k.gpio[(bank * 8 + hi * 4) / 4] = w;
    w8k.gpio[(0x204 + 0x40 * bank) / 4] |= 1u << b; w8k.gpio[(0x208 + 0x40 * bank) / 4] |= 1u << b;
    w8k.gpio[(bank * 8 + hi * 4) / 4] = w;                                  // (again: a pin that was an input didn't take it)
}
// The PL's registers may only be read while its clock runs (a read of a dead PL stops the CPU for good): the ADC clock's
// PLL locked, the reset over and the clock's divider seen to move (it turns over every 0.55 s)
static int w8_healthy(double secs)
{
    w8_gpio_map();
    const double t0 = now_s(); int first = -1;
    do {
        const u4_t e = w8k.gpio[0x68 / 4];
        if ((e & 0x8a) != 2) first = -1; else if (first < 0) first = e >> 2 & 1; else if ((int) (e >> 2 & 1) != first) return 1;
        sleep_us(5000);
    } while (now_s() - t0 < secs);
    return 0;
}
#include "kw888_clk.c"
static void w8_quiet(void)                                  // our image's rings stopped, before the FPGA is loaded anew: a
{                                                           // transfer cut short would hang the memory port
    char bit[200] = ""; FILE *f = fopen(KO_RUN "/kbridge.bit", "r");
    if (f) { if (!fgets(bit, sizeof bit, f)) bit[0] = 0; fclose(f); }
    if (!strstr(bit, "web888") || !w8_healthy(1.3)) return;
    char why[200]; if (w8_open(why, sizeof why) == 0) { w8.cfg[0] = 0; __sync_synchronize(); sleep_us(2000); }
}
static void w8_module(void)
{
    if (access("/dev/w8ring", F_OK) && system("modprobe -q w8ring || insmod ./w8ring.ko") != 0) load_fail(5, "no w8ring module for this kernel (dmesg says why)");
    for (int i = 0; i < 50 && access("/dev/w8ring", F_OK); i++) sleep_us(20000);
}
// the FPGA's configuration port: /dev/xdevcfg on the maker's kernel, else Linux's own driver, through w8ring
static size_t w8_configure(const char *bit)
{
    FILE *f = fopen(bit, "rb"); if (!f) load_fail(3, "bitstream %s: %s (nothing loaded)", bit, strerror(errno));
    fseek(f, 0, SEEK_END); const long len = ftell(f); rewind(f);
    char *buf = len > 0 && len <= 8 << 20 ? malloc((size_t) len) : NULL;
    if (!buf || fread(buf, 1, (size_t) len, f) != (size_t) len) load_fail(3, "bitstream %s: can't be read (nothing loaded)", bit);
    fclose(f);
    const char *dev = access("/dev/xdevcfg", F_OK) == 0 ? "/dev/xdevcfg" : "/dev/w8ring";
    if (dev[5] == 'w') w8_module();
    int d = open(dev, O_WRONLY); if (d < 0) load_fail(1, "open %s: %s", dev, strerror(errno));
    for (size_t o = 0; o < (size_t) len; ) {        // (w8ring takes it whole, xdevcfg in pieces)
        const size_t n = dev[5] == 'w' || len - o < 65536 ? len - o : 65536;
        if (write(d, buf + o, n) != (ssize_t) n) load_fail(2, "loading the FPGA through %s: %s", dev, strerror(errno));
        o += n;
    }
    if (close(d)) load_fail(2, "close %s: %s", dev, strerror(errno));
    free(buf); return (size_t) len;
}
// The image decides the ADC's clock: the whole band needs 129.6 MHz (64.8 MS/s), and the 14 receivers are built for 122.88
static void w8_adc(int wb) { adc_nom = plat.adc_hz = wb ? 129.6e6 : 122.88e6; }
static void w8_load(const char *bit)
{
    char b[48]; bit_build(bit, b, sizeof b);
    w8_quiet();
    w8_gpio(10, 0);                                         // the ADC's input: low = the HF connector, high (as it powers up) = VHF
    w8_adc(!strstr(bit, "slices")); w8_clocks();
    unlink(KO_EPOCH_FILE); unlink(KO_RUN "/kbridge.bit");
    const double t0 = now_s(); const size_t tot = w8_configure(bit); FILE *f;
    printf("FPGA: %s (built %s) %zu bytes in %.3f s\n", bit, b, tot, now_s() - t0);
    if (!w8_healthy(3)) load_fail(4, "the ADC clock isn't running in the FPGA (status bits 0x%02x)", w8k.gpio[0x68 / 4] & 0xff);
    w8_module();
    char why[200]; if (w8_open(why, sizeof why)) load_fail(6, "%s", why);
    w8.cfg[0] = 0;
    printf("FPGA: %d receivers in %d banks, whole band %s, build %08x\n", w8.nrx, w8.nbank, w8.wb ? "yes" : "no", w8.sts[W8S_BUILD]);
    if ((f = fopen(KO_RUN "/kbridge.bit", "w"))) { fprintf(f, "%s\n%s\n", bit, b); fclose(f); }
    if ((f = fopen(KO_EPOCH_FILE, "w"))) { for (int k = 0; k < 15; k++) fprintf(f, "0\n"); fclose(f); }
}
static void w8_start(void)                                  // every command but load: our image must be there, and healthy
{
    char why[200], bit[200] = ""; FILE *f = fopen(KO_RUN "/kbridge.bit", "r");
    if (f) { if (!fgets(bit, sizeof bit, f)) bit[0] = 0; fclose(f); }
    if (!strstr(bit, "web888")) die("no kiwi-offload image in the FPGA: 'kbridge load' first");
    if (!w8_healthy(1.3)) die("the ADC clock isn't running in the FPGA");
    if (w8_open(why, sizeof why)) die("%s", why);
    w8_adc(w8.wb);
}

// ---- the eCPU's commands (callers hold ecpu_mu). r: the reply, rb bytes
static void w8_flush(void)
{
    pthread_mutex_lock(&w8k.mu);                            // (the ring is stopped: a flush may cut a group in half)
    w8_ctl(W8_C_LOC, 0); sleep_us(200); w8.cmd[W8_FLUSH] = 1; w8_loc_start(); w8k.gen++;
    pthread_mutex_unlock(&w8k.mu);
}
static void w8_cmd(u2_t cmd, u2_t w, u4_t l, u2_t w2, void *resp, int rb)
{
    u2_t r[8] = { 0 };
    if (cmd == CmdPing) r[0] = 0xcafe;
    else if (cmd == CmdPing2) r[0] = 0xbabe;
    else if (cmd == CmdGetStatus) r[0] = (u2_t) (7 << 10 | w8.nrx << 4);
    else if (cmd == CmdGetADCCtr) { const u4_t v = w8.sts[W8S_OVF]; r[0] = (u2_t) v; r[1] = (u2_t) (v >> 16); }
    else if (cmd == CmdSetRXFreq && w < w8.nrx) w8_tune(w, (uint64_t) l << 16 | w2);
    else if (cmd == CmdSetWFDecim) {
        if (w == 15) w8_flush();
        else if (w == 14) w8.cmd[W8_SNAP] = l;
        else if (w == (w8.nrx > 13 ? 16 : 13)) w8.cmd[W8_RXSNAP] = l;
        else if (w < w8.nrx) w8.cmd[W8_RXCFG + w] = l;
    }
    __sync_synchronize();
    if (resp && rb > 0) { memset(resp, 0, (size_t) rb); memcpy(resp, r, rb < (int) sizeof r ? (size_t) rb : sizeof r); }
}

// ---- the front end and the Zynq's own sensors
static void w8_attn(int code)                               // PE4312: 0.5 dB steps, 8 bits, the highest first
{
    enum { DATA = 11, LATCH = 12, CLK = 13 };
    w8_gpio(LATCH, 0); w8_gpio(CLK, 0);
    for (int i = 7; i >= 0; i--) { w8_gpio(DATA, code >> i & 1); sleep_us(2); w8_gpio(CLK, 1); sleep_us(2); w8_gpio(CLK, 0); }
    sleep_us(2); w8_gpio(LATCH, 1); sleep_us(2); w8_gpio(LATCH, 0);
}
static int w8_xadc(volatile uint64_t *x)                    // as the Kiwi's SYNC groups carry it: 12 bits each of the die's
{                                                           // temperature, VCCINT, VCCAUX, VCCBRAM. Every 5 s
    static double t; if (now_s() - t < 5) return 0;
    t = now_s(); uint64_t v = 0;
    static const char *nm[] = { "in_temp0_raw", "in_voltage0_vccint_raw", "in_voltage1_vccaux_raw", "in_voltage2_vccbram_raw" };
    for (int i = 0; i < 4; i++) {
        char p[100]; int r = 0; snprintf(p, sizeof p, "/sys/bus/iio/devices/iio:device0/%s", nm[i]);
        FILE *f = fopen(p, "r"); if (!f) return 0;
        if (fscanf(f, "%d", &r) != 1) r = 0;
        fclose(f); v = v << 12 | (r & 0xfff);
    }
    *x = v; return 1;
}
