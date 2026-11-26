// SPDX-License-Identifier: GPL-3.0-or-later
// w888rx <port> <idle s> <file>: the far end for w888test: loss by number, and every block and group followed. The first
// second or so of each receiver's samples (or 1200 whole-band datagrams) goes to <file>.<run>
// w888rx <port> <idle s> <file> <kbridge's host> <secs> <kHz>:<width kHz>:<bits> ...   asks a running kbridge for slices
// ('raw' among them: raw snapshots too; 'band', 'bandhi', 'bandtest' instead: the whole band)
// gcc -O2 -Wall -Wextra -o w888rx bridge/w888rx.c
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <time.h>
#include <poll.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
static double now(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec * 1e-9; }
enum { K = 256, SAVE = 6000 };
static uint8_t b[K][2048], sv[SAVE][1472]; static struct mmsghdr m[K]; static struct iovec iv[K];
static int ctl(int u, int c, char **v)                     // kbridge's handshake, then a request per slice
{
    struct sockaddr_in a = { .sin_family = AF_INET, .sin_port = htons(9073) }; inet_pton(AF_INET, v[4], &a.sin_addr);
    int t = socket(AF_INET, SOCK_STREAM, 0); char b[300];
    if (connect(t, (void *) &a, sizeof a) || write(t, "KIWI-OFFLOAD-WBU\n", 17) != 17) { perror("connect"); return -1; }
    if (recv(t, b, 264, MSG_WAITALL) != 264) { puts("no preamble"); return -1; }
    for (int i = 0; i < 5; i++) { sendto(u, "KIWI-OFFLOAD-UDP", 16, 0, (void *) &a, sizeof a); usleep(20000); }
    for (int i = 6, s = 0; i < c; i++) {
        struct __attribute__((packed)) { uint32_t m, slice, op, gain, route, bits; double f, w; } q = { 0x31514f4b, s, 1, 4, 0, 12, 0, 0 };
        double f = 0, w = 0; int bits = 12;
        if (!strcmp(v[i], "raw")) { q.op = 5; q.w = 1; } else if (!strncmp(v[i], "band", 4)) { q.op = 66; q.w = 1; q.gain = !strcmp(v[i], "bandhi"); q.route = !strcmp(v[i], "bandtest"); } else if (sscanf(v[i], "%lf:%lf:%d", &f, &w, &bits) >= 2) { q.f = f * 1e3; q.w = w * 1e3; q.bits = bits; s++; }
        if (write(t, &q, sizeof q) != sizeof q) return -1;
    }
    return t;
}
int main(int c, char **v)
{
    if (c < 4) return 2;
    setvbuf(stdout, 0, _IOLBF, 0);
    int u = socket(AF_INET, SOCK_DGRAM, 0), rb = 128 << 20, run = 0; setsockopt(u, SOL_SOCKET, SO_RCVBUFFORCE, &rb, sizeof rb);
    struct sockaddr_in a = { .sin_family = AF_INET, .sin_port = htons(atoi(v[1])) }; if (bind(u, (void *) &a, sizeof a)) { perror("bind"); return 1; }
    for (int i = 0; i < K; i++) { iv[i] = (struct iovec) { b[i], 2048 }; m[i].msg_hdr.msg_iov = &iv[i]; m[i].msg_hdr.msg_iovlen = 1; }
    int tc = -1; if (c > 5) { for (int i = 0; i < 40 && (tc = ctl(u, c, v)) < 0; i++) usleep(500000); if (tc < 0) return 1; }
    const double tend = c > 5 ? now() + atof(v[5]) : 1e18;
    double last = now();
    while (now() - last < atof(v[2]) && now() < tend) {
        struct pollfd p = { u, POLLIN, 0 }; if (poll(&p, 1, 200) <= 0) continue;
        uint64_t rows = 0, raw = 0, n = 0, lost = 0, gaps = 0, late = 0, bad = 0, own = 0, wbn = 0, slip = 0, tst = 0, wrong = 0, bytes = 0, grp[16] = { 0 }, mark[16] = { 0 }, sync[16] = { 0 }, gl[16] = { 0 }, fill = 0; int ns = 0;
        uint32_t next = 0, blk = 0; uint64_t tick = 0; int64_t gn[16]; for (int i = 0; i < 16; i++) gn[i] = -1;
        double t0 = now(), tl = t0;
        for (;;) {
            int r = recvmmsg(u, m, K, MSG_DONTWAIT, 0);
            if (r <= 0) { struct pollfd q = { u, POLLIN, 0 }; if (poll(&q, 1, 700) <= 0) break; continue; }
            tl = now(); if (tl > tend) break;
            for (int i = 0; i < r; i++) {
                uint32_t *w = (uint32_t *) b[i]; const unsigned len = m[i].msg_len;
                if (len < 13 || w[0] != 0x31444f4b || w[2] >> 16 != len - 12) { if (bad++ < 4) printf("  bad datagram: %u bytes, %08x %08x %08x %08x\n", len, w[0], w[1], w[2], w[3]); continue; }
                if (!n) next = w[1];
                const int32_t d = (int32_t) (w[1] - next); if (d > 0) { lost += d; if (gaps++ < 40) printf("  gap at %.4f s: %d before %u\n", now() - t0, d, w[1]); } if (tc >= 0 && w[1] < 64 && next > 64) { next = w[1] + 1; wbn = 0; n++; bytes += len; continue; } if (d < 0) late++; else next = w[1] + 1;
                n++; bytes += len;
                if (w[3] == 0x31574c48 && len == 1464) {
                    const uint64_t t = w[5] | (uint64_t) (w[6] & 0xffff) << 32;
                    if (wbn && (t - tick != 816ull * (w[7] - blk))) slip++;
                    tick = t; blk = w[7]; wbn++;
                    if (w[6] >> 31) { tst++; uint64_t acc = 0; int nb = 0; uint32_t s = (uint32_t) t & 16383, k = 0; int e = 0;
                        for (int q = 0; q < 816; q++) { acc = acc << 14 | (s++ & 16383); nb += 14; if (nb >= 32) { nb -= 32; e |= w[9 + k++] != (uint32_t) (acc >> nb); } } wrong += e || k != 357; }
                } else if (w[3] == 0x32574f4b && len == 1444) {
                    for (int g = 0; g < 22; g++) {
                        const uint32_t *x = w + 9 + 16 * g; const int tag = x[0] >> 28, e = x[0] >> 24 & 15;
                        if (tag == 15) { if (x[0] == 0xf1ffffff) fill++; else if (x[0] >> 24 == 0xf1) raw++; else if (bad++ < 12) printf("  bad group %d of %u: %08x %08x %08x\n", g, w[1], x[0], x[1], x[2]); }
                        else if (e == 15) { mark[tag]++; gn[tag] = 0; }
                        else if (e == 14) { sync[tag]++; const uint16_t h = x[0] & 0xffff; if (gn[tag] >= 0) { const uint16_t miss = h - (uint16_t) gn[tag]; gl[tag] += miss; gn[tag] += miss; } else gn[tag] = h; }
                        else { grp[tag]++; if (gn[tag] >= 0) gn[tag]++; }
                    }
                } else if (w[3] == 0x31534f4b || w[3] == 0x31544f4b || w[3] == 0x3146574b || (w[2] & 0xffff) == 0xffff) {
                    own++;
                    if (tc >= 0 && w[3] == 0x31534f4b) { double f, fs; memcpy(&f, w + 12, 8); memcpy(&fs, w + 14, 8);
                        printf("  slice %u: receiver %u, status %u, R %u, %u-bit, %.1f kHz, %.0f S/s, '%s'\n", w[4], w[5], w[7], w[8], w[11], f / 1e3, fs, (char *) (w + 16)); }
                    if (tc >= 0 && w[3] == 0x3146574b) rows++;
                } else bad++;
                if (n > 2000 && ns < SAVE) memcpy(sv[ns++], b[i], 1472);
            }
        }
        printf("run %d: %.1f Mbit/s for %.1f s, %llu datagrams, lost %llu in %llu gaps, out of order %llu, bad %llu, own %llu", run, bytes * 8.0 / (tl - t0) / 1e6, tl - t0, (unsigned long long) n,
            (unsigned long long) lost, (unsigned long long) gaps, (unsigned long long) late, (unsigned long long) bad, (unsigned long long) own);
        if (wbn) printf("; whole band %llu blocks, slips %llu, counter mode %llu, wrong %llu", (unsigned long long) wbn, (unsigned long long) slip, (unsigned long long) tst, (unsigned long long) wrong);
        puts(""); uint64_t gt = 0, glt = 0;
        for (int i = 0; i < 15; i++) if (mark[i] || grp[i]) { gt += grp[i]; glt += gl[i]; printf("  rx %2d: %llu markers, %llu syncs, %llu groups, missing %llu\n", i, (unsigned long long) mark[i], (unsigned long long) sync[i], (unsigned long long) grp[i], (unsigned long long) gl[i]); }
        if (gt) printf("  all: %llu groups, missing %llu, fill %llu\n", (unsigned long long) gt, (unsigned long long) glt, (unsigned long long) fill);
        if (tc >= 0) { printf("  waterfall rows %llu, raw snapshot groups %llu\n", (unsigned long long) rows, (unsigned long long) raw); close(tc); }
        char f[300]; snprintf(f, sizeof f, "%s.%d", v[3], run++); FILE *o = fopen(f, "w"); if (o) { fwrite(sv, 1472, ns, o); fclose(o); } last = now();
    }
    return 0;
}
