/* kr_framing: kradio's group framing (fr_feed) on word streams made here, no sockets: where it locks, that it finds a
 * lost phase again, and that a group the gateware never makes (a marker header on words that are not a marker) is never
 * taken for a DDC's configuration. The cases of krec's decode.rs tests.
 *
 *   cc -std=gnu11 -I.. -o kr_framing kr_framing.c -lm -lrt -latomic && ./kr_framing
 */
#define main kradio_main
#include "../kradio.c"
#undef main

static int fails;
#define CHECK(c, ...) do { if (c) printf("PASS "); else { printf("FAIL "); fails++; } printf(__VA_ARGS__); putchar('\n'); } while (0)

typedef struct { uint32_t w[16]; } grp_t;

/* a 12-bit data group of DDC tag, exponent e, 21 (I, Q) mantissas (field 2k = Q, 2k + 1 = I) */
static grp_t data_group(unsigned tag, unsigned e, const int (*iq)[2])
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
    const uint32_t cfg = (r & 0x1ff) | (1u << 22);          /* 12-bit (code 0), SPI, enabled */
    grp_t g; memset(&g, 0, sizeof g);
    g.w[0] = (((tag << 4) | 15) << 24) | (7u << 16) | (cfg >> 8);
    g.w[1] = ((cfg & 0xff) << 24) | (uint32_t) ((rtick >> 32) & 0xffff);
    g.w[2] = (uint32_t) rtick;
    return g;
}
static grp_t sync_g(unsigned tag, unsigned next)
{
    grp_t g; memset(&g, 0, sizeof g);
    g.w[0] = (((tag << 4) | 14) << 24) | (next & 0xffff);
    return g;
}
/* a data group of DDC 2 whose words begin as headers do at wrong phases, as 14-bit samples' often do: word 15 as a
 * marker of DDC 0 (sample 19's I is 15: its low byte 0x0f), word 5 as one of DDC 3 (sample 6's Q ends in 3, its I is
 * -5: 0x3f), the rest varying */
static grp_t tricky_group(int k)
{
    int iq[21][2];
    for (int j = 0; j < 21; j++) { iq[j][0] = (k * 37 + j * 101) % 1500 - 700; iq[j][1] = (k * 53 + j * 71) % 1400 - 650; }
    iq[19][0] = 15;
    iq[6][0] = -5; iq[6][1] = 0x013;
    return data_group(2, 0, (const int (*)[2]) iq);
}

static uint32_t wbuf[1 << 16]; static size_t wn;
static void put(grp_t g) { memcpy(wbuf + wn, g.w, 64); wn += 16; }
/* DDC 2's marker and SYNC (if marked), then n tricky groups from group `from`, a SYNC every 128 */
static void tricky_words(int n, int from, int marked)
{
    if (marked) { put(marker(2, 76, 5)); put(sync_g(2, (unsigned) from)); }
    for (int k = from; k < from + n; k++) {
        put(tricky_group(k));
        if ((k + 1) % 128 == 0) put(sync_g(2, (unsigned) (k + 1)));
    }
}
static void feed(const uint32_t *w, size_t n, size_t per, uint32_t idx)
{
    for (size_t o = 0; o < n; o += per) fr_feed(&fr_spi, 0, idx + (uint32_t) o, w + o, n - o < per ? n - o : per);
}
static void fresh(void)                                     /* a new session */
{
    memset(&ks, 0, sizeof ks);
    for (int d = 0; d < 16; d++) { free(ddc[d].held); memset(&ddc[d], 0, sizeof ddc[d]); ddc[d].slot = -1; }
    fr_reset(&fr_spi); fr_spi.grid = -1;
    wn = 0;
}

int main(void)
{
    /* entered one word into a group (as after a loss): the phase a word early has a header-like word 15 in every
     * group (the old framer locked there and took every group for a marker of DDC 0) */
    fresh();
    { grp_t lead = tricky_group(999); memcpy(wbuf, lead.w + 1, 15 * 4); wn = 15; }
    tricky_words(600, 0, 1);
    feed(wbuf, wn, 333, 1);
    CHECK(ddc[2].cfg == 1 && ddc[0].cfg == 0 && ddc[3].cfg == 0, "mid-group: DDC 2's marker alone (markers: DDC 0 %d, 2 %d, 3 %d)",
          ddc[0].cfg, ddc[2].cfg, ddc[3].cfg);
    CHECK(ks.unread_groups == 600 && ddc[2].gcount == 600, "mid-group: every group (%llu, count %llu)",
          ks.unread_groups, (unsigned long long) ddc[2].gcount);
    CHECK(ks.unlocks == 0 && ks.bad_groups == 0, "mid-group: no unlocks (%llu), no bad groups (%llu)", ks.unlocks, ks.bad_groups);

    /* 5 words gone mid-stream with the index running on: the groups now read 5 words late, word 5 of each a header (a
     * marker of DDC 3); seen within 32 groups, the phase found again, the count put right by the next SYNC */
    fresh();
    tricky_words(300, 0, 1);
    memmove(wbuf + 16 * 150 + 3, wbuf + 16 * 150 + 8, (wn - (16 * 150 + 8)) * 4); wn -= 5;
    tricky_words(900, 300, 0);
    feed(wbuf, wn, 500, 0);
    CHECK(ddc[2].cfg == 1 && ddc[0].cfg == 0 && ddc[3].cfg == 0, "phase lost: never a marker of DDC 3 or 0 (markers: DDC 0 %d, 2 %d, 3 %d)",
          ddc[0].cfg, ddc[2].cfg, ddc[3].cfg);
    CHECK(ks.unlocks == 1 && ks.bad_groups > 0, "phase lost: one unlock (%llu), bad groups dropped (%llu)", ks.unlocks, ks.bad_groups);
    CHECK(ks.unread_groups >= 1200 - 300 && ks.unread_groups < 1200 && ddc[2].gcount == 1200,
          "phase lost: found again (%llu groups), the count where it belongs (%llu)", ks.unread_groups, (unsigned long long) ddc[2].gcount);

    /* a header saying marker or SYNC on words that are not one, in a locked stream: dropped, no configuration taken */
    fresh();
    {
        static const int one[21][2] = { [0 ... 20] = { 1, 1 } };
        put(marker(1, 133, 1)); put(sync_g(1, 0));
        for (int k = 0; k < 100; k++) put(data_group(1, 0, one));
        grp_t bad = marker(1, 200, 2);
        bad.w[0] = ((bad.w[0] | 1u << 15) & ~(0xffu << 16)) | 99u << 16;   /* the lanes, epoch 99 */
        bad.w[7] = 0x12345678;
        put(bad);
        for (int k = 0; k < 100; k++) put(data_group(1, 0, one));
        feed(wbuf, wn, 400, 0);
        CHECK(ddc[1].cfg == 1 && ddc[1].R == 133 && !ddc[1].lanes, "malformed marker: no configuration (markers %d, R %d, lanes %d)",
              ddc[1].cfg, ddc[1].R, ddc[1].lanes);
        CHECK(ks.bad_groups == 1 && ks.unlocks == 0 && ks.unread_groups == 200 && ddc[1].gcount == 200,
              "malformed marker: dropped (%llu), the rest counted (%llu)", ks.bad_groups, ks.unread_groups);
        grp_t bs = sync_g(1, 40); bs.w[9] = 1;
        CHECK(!group_ok(bs.w), "malformed SYNC: not a group");
        CHECK(!group_ok(data_group(1, 11, one).w) && !group_ok(data_group(15, 3, one).w) && group_ok(data_group(15, 2, one).w) &&
              group_ok(data_group(15, 1, one).w) && group_ok(data_group(1, 8, one).w),
              "headers: e 9-13 and tag 15 other than chunk types 1, 2 are not groups");
    }

    /* a frame lost (its index skipped), the index from 0 and from 5 (a host's index need not be a multiple of 16 at a
     * group: it starts where kbridge took a snapshot group out). These groups' samples repeat, so after the loss other
     * phases look like groups too: the one on the grid the first lock found is taken */
    for (uint32_t start = 0; start <= 5; start += 5) {
        fresh();
        enum { N = 2000 };
        put(marker(2, 76, 5)); put(sync_g(2, 0));
        for (int k = 0; k < N; k++) {
            int iq[21][2]; for (int j = 0; j < 21; j++) { iq[j][0] = k % 2000; iq[j][1] = -k % 2000; }
            put(data_group(2, 0, (const int (*)[2]) iq));
            if ((k + 1) % 128 == 0) put(sync_g(2, (unsigned) (k + 1)));
        }
        for (size_t o = 0, f = 0; o < wn; o += 128, f++)    /* frames of 8 groups, the 21st lost */
            if (f != 20) fr_feed(&fr_spi, 0, start + (uint32_t) o, wbuf + o, wn - o < 128 ? wn - o : 128);
        CHECK(ks.realigns == 1 && ks.unlocks == 0, "frame lost (index from %u): one realign (%llu)", start, ks.realigns);
        CHECK(ddc[2].cfg == 1 && ks.unread_groups >= N / 2 && ks.unread_groups < N && ddc[2].gcount == N,
              "frame lost (index from %u): found again (%llu groups), the count where it belongs (%llu)", start, ks.unread_groups,
              (unsigned long long) ddc[2].gcount);
    }

    printf("%s: %d failed\n", fails ? "FAIL" : "PASS", fails);
    return fails != 0;
}
