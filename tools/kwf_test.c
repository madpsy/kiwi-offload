// kwf_test.c: kbridge's group framing (bridge/kwf.c) on the build machine (make kwf_test): word streams made here, cut
// into SPI records as the drain loop hands them to kwf_scan. Where it locks (entered mid-group, a phase a word early
// that looks like groups not taken), a locked phase lost (words gone, the index running on) found again, a marker
// header on words that are not a marker never taken for a DDC's configuration (whole, and split across records), and
// after a lost record the phase of the last lock taken where repeating samples make phases alike.
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <pthread.h>
#include <unistd.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#ifdef __APPLE__                            // (the waterfall thread's Linux calls, never run here)
#define pthread_setname_np(t, n) ((void) (t), pthread_setname_np(n))
#define syscall(n) 0
#undef SYS_gettid
#define SYS_gettid 0
#endif

// ---- what kwf.c takes from kbridge.c
typedef uint8_t u1_t; typedef uint16_t u2_t; typedef uint32_t u4_t;
typedef struct { u4_t len; u1_t *bytes; } wb_slot_t;
static wb_slot_t *wb_slot_get(void) { return NULL; }
static void wb_slot_put(wb_slot_t *s) { (void) s; }
static double now_s(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec * 1e-9; }
static double adc_nom = 66666600.0;
#define ADC_CLOCK_NOM adc_nom
static double adc_clock_hz(void) { return adc_nom; }
static struct { int adc_bits, adc_lat; } plat = { 14, 7 };
typedef struct { int active, slice, R, gain, lane, bits; double khz; u4_t rel; int owner; int borrowed; } ko_ddc_t;
#define KO_HOST 0
#define KO_KWEB 1
#define KWEB_SLICE0 256
#define KO_MAXDDC 15
#include "../bridge/kshm.h"
static kshm_t *shm;                         // (none: the taps count their markers only)
static ko_ddc_t kddc[KO_MAXDDC];
static int ko_host_attached, wb_pack = 1;
static u4_t r_cfg(int R) { return ((u4_t) R & 0x1ffu) | (((u4_t) R >> 9 & 1u) << 24); }
static void ko_thread_normal(void) {}
#include "../bridge/kwf.c"
static void ksnap_hdr(u4_t w) { (void) w; }
static void ksnap_word(int pos, u4_t w) { (void) pos; (void) w; }

static int fails;
#define CHECK(c, ...) do { if (c) printf("ok    "); else { printf("FAIL  "); fails++; } printf(__VA_ARGS__); printf("\n"); } while (0)

// ---- groups (as krec's decode.rs tests)
typedef struct { u4_t w[16]; } grp_t;
static grp_t data_group(unsigned tag, unsigned e, const int (*iq)[2])   // 12-bit: 21 (I, Q), field 2k = Q, 2k + 1 = I
{
    grp_t g; memset(&g, 0, sizeof g);
    int b = 0;
#define PUT(v, nb) do { for (int k = (nb) - 1; k >= 0; k--, b++) if (((unsigned) (v) >> k) & 1) g.w[b / 32] |= 1u << (31 - b % 32); } while (0)
    PUT((tag << 4) | e, 8);
    for (int s = 0; s < 21; s++) { PUT(iq[s][1], 12); PUT(iq[s][0], 12); }
#undef PUT
    return g;
}
static grp_t marker(unsigned tag, unsigned r, uint64_t rtick)
{
    const u4_t cfg = (r & 0x1ff) | (1u << 22);              // 12-bit (code 0), SPI, enabled
    grp_t g; memset(&g, 0, sizeof g);
    g.w[0] = (((tag << 4) | 15) << 24) | (7u << 16) | (cfg >> 8);
    g.w[1] = ((cfg & 0xff) << 24) | (u4_t) ((rtick >> 32) & 0xffff);
    g.w[2] = (u4_t) rtick;
    return g;
}
static grp_t sync_g(unsigned tag, unsigned next)
{
    grp_t g; memset(&g, 0, sizeof g);
    g.w[0] = (((tag << 4) | 14) << 24) | (next & 0xffff);
    return g;
}
// a data group of DDC 2 whose words begin as headers do at wrong phases, as 14-bit samples' often do: word 15 as a
// marker of DDC 0 (sample 19's I is 15: its low byte 0x0f), word 5 as one of DDC 3 (sample 6's Q ends in 3, its I is
// -5: 0x3f), the rest varying
static grp_t tricky_group(int k)
{
    int iq[21][2];
    for (int j = 0; j < 21; j++) { iq[j][0] = (k * 37 + j * 101) % 1500 - 700; iq[j][1] = (k * 53 + j * 71) % 1400 - 650; }
    iq[19][0] = 15;
    iq[6][0] = -5; iq[6][1] = 0x013;
    return data_group(2, 0, (const int (*)[2]) iq);
}
static u4_t wbuf[1 << 16], rec[1 << 16]; static size_t wn;
static void put(grp_t g) { memcpy(wbuf + wn, g.w, 64); wn += 16; }
static void tricky_words(int n, int from, int marked)       // DDC 2's marker and SYNC, n tricky groups, a SYNC every 128
{
    if (marked) { put(marker(2, 76, 5)); put(sync_g(2, (unsigned) from)); }
    for (int k = from; k < from + n; k++) {
        put(tricky_group(k));
        if ((k + 1) % 128 == 0) put(sync_g(2, (unsigned) (k + 1)));
    }
}
// the words as SPI records (the first `first` words, then `per` each) at FIFO index idx on; the words kept for the host
static size_t scan(size_t first, size_t per, u4_t idx)
{
    size_t kept = 0;
    for (size_t o = 0; o < wn; ) {
        const size_t n = o ? (wn - o < per ? wn - o : per) : (wn < first ? wn : first);
        memcpy(rec, wbuf + o, n * 4);
        kept += kwf_scan(rec, (u4_t) n, idx + (u4_t) o, o != 0);
        o += n;
    }
    return kept;
}
static void fresh(void)                                     // kbridge started: nothing known, no taps
{
    for (int t = 0; t < (int) KSHM_TAPS; t++) { wf.tp[t].ddc = -1; wf.tp[t].markers = 0; }
    kwf_tag_map();
    memset(wf.dd, 0, sizeof wf.dd); memset(kddc, 0, sizeof kddc);
    memset(&wf.fs, 0, sizeof wf.fs); wf.fs.mkc_tag = -1; wf.fs.grid = -1;
    wf.on = 1; wf.removed = 0; wf.in_snap = 0;
    wn = 0;
}

int main(void)
{
    // entered one word into a group (as after a lost record): the phase a word early has a header-like word 15 in every
    // group (the old search took the lowest-numbered of phases alike: from index 2, that one, and every group for a
    // marker of DDC 0)
    for (u4_t idx = 1; idx <= 2; idx++) {
        fresh();
        { grp_t lead = tricky_group(999); memcpy(wbuf, lead.w + 1, 15 * 4); wn = 15; }
        tricky_words(600, 0, 1);
        size_t kept = scan(333, 333, idx);
        const int ph = (int) ((idx + 15) & 15);
        CHECK(wf.fs.locked && wf.fs.phase == ph, "mid-group (index %u): locked at phase %d (%s, %d)", idx, ph,
              wf.fs.locked ? "locked" : "not locked", wf.fs.phase);
        CHECK(!wf.dd[0].t_mk && !wf.dd[3].t_mk, "mid-group (index %u): no marker of DDC 0 or 3 taken", idx);
        CHECK(wf.dd[2].syncs == 4 && wf.dd[2].gcount == 600, "mid-group (index %u): DDC 2's SYNCs (%u) and groups (%llu) counted",
              idx, wf.dd[2].syncs, (unsigned long long) wf.dd[2].gcount);
        CHECK(wf.fs.unlocks == 0 && wf.fs.bad_groups == 0 && kept == wn, "mid-group (index %u): no unlocks (%u), no bad groups (%u), all kept",
              idx, wf.fs.unlocks, wf.fs.bad_groups);
    }

    // 5 words gone with the index running on: the groups now read 5 words late (word 5 of each a header: a marker of
    // DDC 3); seen within 32 groups, the phase found again, the count put right by the next SYNC
    fresh();
    tricky_words(300, 0, 1);
    memmove(wbuf + 16 * 150 + 3, wbuf + 16 * 150 + 8, (wn - (16 * 150 + 8)) * 4); wn -= 5;
    tricky_words(900, 300, 0);
    scan(500, 500, 0);
    CHECK(!wf.dd[0].t_mk && !wf.dd[3].t_mk, "phase lost: no marker of DDC 0 or 3 taken");
    CHECK(wf.fs.unlocks == 1 && wf.fs.bad_groups > 0, "phase lost: one unlock (%u), bad groups (%u)", wf.fs.unlocks, wf.fs.bad_groups);
    CHECK(wf.fs.locked && wf.fs.phase == 11 && wf.dd[2].gcount == 1200, "phase lost: found again (phase %d), DDC 2's count %llu",
          wf.fs.phase, (unsigned long long) wf.dd[2].gcount);

    // a header saying marker on words that are not one (the lanes, R 200, epoch 99), in a locked stream: never applied.
    // DDC 1 a kweb slice's (its groups taken out of the host output, its tap's markers counted). Whole in a record,
    // and split across two (word 7 in the second: checked there)
    for (int split = 0; split <= 1; split++) {
        fresh();
        kddc[1].active = 1; kddc[1].owner = KO_KWEB; kwf_tap_set(0, 1);
        static const int one[21][2] = { [0 ... 20] = { 1, 1 } };
        for (int k = 0; k < 60; k++) put(tricky_group(k));    // (varied: one phase is clearly the groups')
        put(marker(1, 133, 1000)); put(sync_g(1, 0));
        for (int k = 0; k < 100; k++) put(data_group(1, 0, one));
        const size_t at = wn;
        grp_t bad = marker(1, 200, 2);
        bad.w[0] = ((bad.w[0] | 1u << 15) & ~(0xffu << 16)) | 99u << 16;
        bad.w[7] = 0x12345678;
        put(bad);
        for (int k = 0; k < 100; k++) put(data_group(1, 0, one));
        const size_t kept = scan(split ? at + 5 : at, 400, 0);
        CHECK(wf.dd[1].R == 133 && wf.dd[1].lane == 0 && wf.tp[0].markers == 1, "malformed marker%s: not taken (R %d, lanes %d, markers %u)",
              split ? " (split)" : "", wf.dd[1].R, wf.dd[1].lane, wf.tp[0].markers);
        CHECK(wf.fs.bad_groups == 1 && wf.fs.unlocks == 0 && wf.dd[1].gcount == 200, "malformed marker%s: one bad group (%u), DDC 1 counted (%llu)",
              split ? " (split)" : "", wf.fs.bad_groups, (unsigned long long) wf.dd[1].gcount);
        // the host keeps DDC 2's 60 groups; DDC 1's are kweb's (taken out); the bad group kept where it was seen whole
        CHECK(kept == 16 * (60 + (split ? 0 : 1)), "malformed marker%s: %zu words kept for the host", split ? " (split)" : "", kept);
    }

    // a record lost (the FIFO index jumps), the groups from index 5: these groups' samples repeat, so the search after
    // the loss finds several phases alike and none with a marker or SYNC: the phase of the last lock is taken at once
    // (else it would wait for the next SYNC: one fewer seen)
    fresh();
    {
        enum { N = 2000 };
        put(marker(2, 76, 5)); put(sync_g(2, 0));
        for (int k = 0; k < N; k++) {
            int iq[21][2]; for (int j = 0; j < 21; j++) { iq[j][0] = k % 2000; iq[j][1] = -k % 2000; }
            put(data_group(2, 0, (const int (*)[2]) iq));
            if ((k + 1) % 128 == 0) put(sync_g(2, (unsigned) (k + 1)));
        }
        for (size_t o = 0, r = 0; o < wn; o += 128, r++) {  // records of 8 groups, the 21st lost
            const size_t n = wn - o < 128 ? wn - o : 128;
            memcpy(rec, wbuf + o, n * 4);
            if (r != 20) kwf_scan(rec, (u4_t) n, 5 + (u4_t) o, r != 0 && r != 21);
        }
        CHECK(wf.fs.locked && wf.fs.phase == 5 && wf.fs.grid == 5, "record lost: locked at phase 5 (%d)", wf.fs.phase);
        CHECK(wf.fs.ambiguous >= 1 && wf.fs.unlocks == 0 && wf.fs.bad_groups == 0, "record lost: phases alike (%u), no unlocks (%u), no bad groups (%u)",
              wf.fs.ambiguous, wf.fs.unlocks, wf.fs.bad_groups);
        CHECK(wf.dd[2].syncs == 15 && wf.dd[2].gcount == N, "record lost: every SYNC after the first lock seen (%u), the count %llu",
              wf.dd[2].syncs, (unsigned long long) wf.dd[2].gcount);
    }

    printf("%s: %d failed\n", fails ? "FAIL" : "ok", fails);
    return fails != 0;
}
