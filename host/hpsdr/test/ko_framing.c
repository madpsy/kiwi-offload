/*
 * ko_framing.c — ko_source.c's group framing (fr_feed) on word streams made here, no sockets.
 *
 * Where it locks, that it finds a lost phase again, and that a group the gateware
 * never makes (a marker header on words that are not a marker) is never taken for
 * a DDC's configuration: the cases of krec's decode.rs tests. ko_source.c is
 * included whole, the bridge's receiver plumbing stubbed; a receiver's data groups
 * are counted by its in_bytes (64 a group).
 */

#include "../ko_source.c"

/* ---- the rest of the bridge, stubbed ---------------------------------- */
long rx_min_freq = 0, rx_max_freq = 30000000;
void rcvr_state(int k, int *on, long *freq_hz, int *rate_khz) { (void) k; *on = 0; *freq_hz = 0; *rate_khz = 0; }
int  wb_wanted(void) { return 0; }
int  hpsdr_client(char *buf, int n) { (void) buf; (void) n; return 0; }
void wb_feed(const int16_t *s, int n) { (void) s; (void) n; }
void rcvr_deliver(struct rcvr_cb *rcb, const float complex *x, int n) { (void) rcb; (void) x; (void) n; }
int  bridge_exiting(void) { return 0; }
void t_print(const char *format, ...) { (void) format; }
void t_perror(const char *string) { (void) string; }

/* ---- the cases --------------------------------------------------------- */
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
static void tricky_words(int n, int from, int marked)       /* DDC 2's marker and SYNC, n tricky groups, a SYNC every 128 */
{
    if (marked) { put(marker(2, 76, 5)); put(sync_g(2, (unsigned) from)); }
    for (int k = from; k < from + n; k++) {
        put(tricky_group(k));
        if ((k + 1) % 128 == 0) put(sync_g(2, (unsigned) (k + 1)));
    }
}
static void feed(const uint32_t *w, size_t n, size_t per, uint32_t idx)
{
    for (size_t o = 0; o < n; o += per) fr_feed(&fr_spi, idx + (uint32_t) o, w + o, n - o < per ? n - o : per);
}
static struct main_cb mcb;
static void fresh(void)                                     /* a new session: DDC 1 feeds receiver 1, DDC 2 receiver 0 */
{
    memset(ddc, 0, sizeof ddc);
    for (int d = 0; d < 16; d++) ddc[d].rcvr = -1;
    ddc[2].rcvr = 0; ddc[1].rcvr = 1;
    memset(&mcb, 0, sizeof mcb); mcb.num_rxs = 2; M = &mcb;
    fr_reset(&fr_spi); fr_spi.grid = -1; fr_spi.realigns = fr_spi.unlocks = fr_spi.ambiguous = 0; fr_spi.bad_groups = 0;
    wn = 0;
}
static unsigned long long groups_of(int k) { return M->rcb[k].in_bytes / 64; }

int main(void)
{
    /* entered one word into a group (as after a loss): the phase a word early has a header-like word 15 in every
     * group (the old framer locked there and took every group for a marker of DDC 0) */
    fresh();
    { grp_t lead = tricky_group(999); memcpy(wbuf, lead.w + 1, 15 * 4); wn = 15; }
    tricky_words(600, 0, 1);
    feed(wbuf, wn, 333, 1);
    CHECK(ddc[2].marked && ddc[2].R == 76 && !ddc[0].marked && !ddc[3].marked,
          "mid-group: DDC 2's marker alone (marked: DDC 0 %d, 2 %d R %d, 3 %d)", ddc[0].marked, ddc[2].marked, ddc[2].R, ddc[3].marked);
    CHECK(groups_of(0) == 600, "mid-group: every group (%llu)", groups_of(0));
    CHECK(fr_spi.unlocks == 0 && fr_spi.bad_groups == 0, "mid-group: no unlocks (%u), no bad groups (%llu)", fr_spi.unlocks,
          fr_spi.bad_groups);

    /* 5 words gone mid-stream with the index running on: the groups now read 5 words late, word 5 of each a header (a
     * marker of DDC 3); seen within 32 groups, the phase found again */
    fresh();
    tricky_words(300, 0, 1);
    memmove(wbuf + 16 * 150 + 3, wbuf + 16 * 150 + 8, (wn - (16 * 150 + 8)) * 4); wn -= 5;
    tricky_words(900, 300, 0);
    feed(wbuf, wn, 500, 0);
    CHECK(!ddc[0].marked && !ddc[3].marked && ddc[2].R == 76, "phase lost: never a marker of DDC 3 or 0 (marked: DDC 0 %d, 3 %d)",
          ddc[0].marked, ddc[3].marked);
    CHECK(fr_spi.unlocks == 1 && fr_spi.bad_groups > 0, "phase lost: one unlock (%u), bad groups dropped (%llu)", fr_spi.unlocks,
          fr_spi.bad_groups);
    CHECK(groups_of(0) >= 1200 - 200 && groups_of(0) < 1200, "phase lost: found again (%llu groups)", groups_of(0));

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
        CHECK(ddc[1].R == 133, "malformed marker: no configuration (R %d)", ddc[1].R);
        CHECK(fr_spi.bad_groups == 1 && fr_spi.unlocks == 0 && groups_of(1) == 200, "malformed marker: dropped (%llu), the rest delivered (%llu)",
              fr_spi.bad_groups, groups_of(1));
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
            if (f != 20) fr_feed(&fr_spi, start + (uint32_t) o, wbuf + o, wn - o < 128 ? wn - o : 128);
        CHECK(fr_spi.realigns == 1 && fr_spi.unlocks == 0 && fr_spi.bad_groups == 0, "frame lost (index from %u): one realign (%u), no bad groups (%llu)",
              start, fr_spi.realigns, fr_spi.bad_groups);
        CHECK(groups_of(0) >= N - 8 - 49 && groups_of(0) <= N - 8, "frame lost (index from %u): found again (%llu groups)", start,
              groups_of(0));
    }

    printf("%s: %d failed\n", fails ? "FAIL" : "PASS", fails);
    return fails != 0;
}
