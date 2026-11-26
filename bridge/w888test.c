// SPDX-License-Identifier: GPL-3.0-or-later
// w888test: the Web-888's gateware and sender without kbridge.
//   w888test <ip> <port> <secs> wb [hi] [test]              the whole band
//   w888test <ip> <port> <secs> rx <bits> <kHz>:<R> ...     slices, the n-th on receiver n; snapshots into the local ring
// arm-linux-gnueabihf-gcc -O2 -static -mcpu=cortex-a9 -mfpu=neon -Wall -Wextra -o w888test bridge/w888test.c -lm -lpthread
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <time.h>
#include <unistd.h>
#include <arpa/inet.h>
#include "kw888.c"
static double now(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec * 1e-9; }
static void cpu(unsigned long long v[3][8])
{
    FILE *f = fopen("/proc/stat", "r"); char l[256];
    for (int k = 0; k < 3 && f && fgets(l, sizeof l, f); k++)
        sscanf(l, "%*s %llu %llu %llu %llu %llu %llu %llu %llu", v[k], v[k] + 1, v[k] + 2, v[k] + 3, v[k] + 4, v[k] + 5, v[k] + 6, v[k] + 7);
    if (f) fclose(f);
}
int main(int c, char **v)
{
    char why[200];
    if (c < 5) return 2;
    if (w8_open(why, sizeof why)) { puts(why); return 1; }
    printf("image %08x: %d receivers in %d banks, whole band %s, ADC peak %u\n", w8.sts[W8S_BUILD], w8.nrx, w8.nbank, w8.wb ? "yes" : "no", w8.sts[W8S_PEAK]);
    struct sockaddr_in a = { .sin_family = AF_INET, .sin_port = htons(atoi(v[2])) }; inet_pton(AF_INET, v[1], &a.sin_addr);
    const double secs = atof(v[3]); const int wb = !strcmp(v[4], "wb"); uint32_t f = 0; double bps = 0;
    for (int i = 0; i < w8.nrx; i++) w8.cmd[W8_RXCFG + i] = 0;
    w8.cmd[W8_SNAP] = 0; w8.cmd[W8_RXSNAP] = 0;
    for (int i = 5; wb && i < c; i++) f |= !strcmp(v[i], "hi") ? W8_C_HI : !strcmp(v[i], "test") ? W8_C_TEST : 0;
    w8_loc_start();
    w8.cmd[W8_FLUSH] = 1;
    if (w8_net_start(&a, -1, wb, f)) { perror("sender"); return 1; }
    const uint32_t over = w8.sts[W8S_OVER], lost = w8.sts[W8S_LOST], ovf = w8.sts[W8S_OVF], pps = w8.sts[W8S_PPSN];
    if (!wb) {
        const int bits = atoi(v[5]), code = bits == 10 ? 1 : bits == 8 ? 2 : bits == 14 ? 3 : bits == 16 ? 4 : 0;
        const double bp = bits == 10 ? 20.48 : bits == 8 ? 16.52 : bits == 14 ? 28.44 : bits == 16 ? 34.13 : 24.38;
        for (int i = 6; i < c && i - 6 < w8.nrx; i++) {
            double khz; int R; if (sscanf(v[i], "%lf:%d", &khz, &R) != 2) return 2;
            w8_tune(i - 6, (uint64_t) llround(khz * 1e3 / 122.88e6 * 281474976710656.0));
            const uint32_t sh = (uint32_t) floor(5 * log2(R)) - 5;
            w8.cmd[W8_RXCFG + i - 6] = (R & 511) | sh << 9 | code << 19 | 1u << 22 | 1u << 23 | (uint32_t) (R >> 9) << 24;
            bps += 122.88e6 / R / 2 * bp;
        }
    }
    w8.cmd[W8_SNAP] = 1 | 187u << 8;                        // raw snapshots, ten a second, to the local ring
    unsigned long long c0[3][8] = { { 0 } }, c1[3][8] = { { 0 } }; cpu(c0); const double t0 = now(); double tn = t0;
    const uint64_t k0 = w8_pair(W8S_TICKL); uint32_t own = 0;
    while (now() - t0 < secs && !w8.err) {
        usleep(20000);
        if (now() - tn > 0.25) { tn = now(); uint32_t m[16] = { 0x31534f4b, own }; if (!w8_net_send(m, sizeof m)) own++; }     // numbers taken
    }
    cpu(c1); const double t = now() - t0, mhz = (double) (w8_pair(W8S_TICKL) - k0) / t / 1e6; const uint32_t n = w8.sts[W8S_NET], l = w8.sts[W8S_LOC];
    printf("sent %llu datagrams + %u own, %.1f Mbit/s (slices %.1f) for %.0f s; error %d; ADC clock %.4f MHz, peak %u, overflows %u, PPS %u\n",
        (unsigned long long) w8.sent, own, w8.sent * 8.0 * w8.seg / t / 1e6, bps / 1e6, t, w8.err, mhz, w8.sts[W8S_PEAK], w8.sts[W8S_OVF] - ovf, w8.sts[W8S_PPSN] - pps);
    printf("FPGA: network ring %u units, dropped %u, bus error %u; local ring %u groups, dropped %u, bus error %u; groups lost %08x, filter overruns %u, clock losses %u\n",
        w8.sts[W8S_NFR], w8.sts[W8S_NDROP], n >> 18 & 1, w8.sts[W8S_LFR], w8.sts[W8S_LDROP], l >> 18 & 1, w8.sts[W8S_LOST] - lost, (w8.sts[W8S_OVER] - over) & 0xffff, w8.sts[W8S_UNLOCK]);
    w8_net_stop();
    for (int i = 0; i < w8.nrx; i++) w8.cmd[W8_RXCFG + i] = 0;
    w8.cmd[W8_SNAP] = 0; w8_ctl(W8_C_LOC, 0);
    printf("sender: jumps %llu, overwritten %llu, copied %llu, queue full %llu, longest in ring %.1f ms; ", (unsigned long long) w8.jumps, (unsigned long long) w8.laps,
        (unsigned long long) w8.copied, (unsigned long long) w8.full, w8.maxlag * t / (w8.sent * (double) w8.seg + 1) * 1e3);
    for (int k = 0; k < 3; k++) { double tot = 0, id = c1[k][3] + c1[k][4] - c0[k][3] - c0[k][4]; for (int i = 0; i < 8; i++) tot += c1[k][i] - c0[k][i]; printf("%s %.0f%% ", k ? k == 1 ? "cpu0" : "cpu1" : "cpu", 100 * (1 - id / tot)); }
    puts(""); return 0;
}
