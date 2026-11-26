// kgps_run.c: kbridge's GPS engine (included by kbridge.c after the shared-memory code; the maths is kgps_core.h).
//
// Two threads:
//   I/O thread (normal priority, light): every 250 ms polls each busy channel's eCPU state (CmdGetChan: loop
//     integrators, prompt I/Q, the 512-bit nav-bit ring), decodes subframes into ephemerides; every 1.5 s takes a
//     clock snapshot (CmdGetClocks: 48-bit ADC tick + per-channel code phase and nav-bit position, fenced by
//     CmdGetGlitches: the bit-sync moves before and after), solves position + time, measures the ADC clock (ticks
//     between solutions) and publishes it all in kshm_gps_t. When a channel is free it captures 4 ms of samples for
//     the search.
//   acquisition thread (SCHED_IDLE): the FFT search only, so it never holds the eCPU lock and only ever uses idle
//     CPU. After a sweep of all 32 PRNs that found nothing new it waits 20 s (no antenna = little CPU).
// eCPU commands come from the I/O thread and the drain loop: spi_get_noduplex / spi_set3 take ecpu_mu.
//
// Ported from kiwid gps/channel.cpp (Reset/Start/Acquisition/Tracking/CheckPower/ParityCheck/GetSnapshot),
// gps/search.cpp (SearchTask), gps/solve.cpp (LoadAtomicAll/LoadReplicas/GetClock/SolveTask) and dev/clk.cpp
// (clock_correction). GPS L1 C/A only.
#include "kgps_core.h"
#include "kgeoid.h"

#define KG_CHANS        4                   // GPS channels in the stream bitstreams
#define KG_NAV_BITS     512                 // eCPU nav-bit ring (MAX_NAV_BITS)
#define KG_POLL_S       0.25
#define KG_SF_BITS      300
#define KG_CODE_PWR     (230.f * 230)       // prompt power (rssi^2) a code phase is trusted at (time, keeping a track)

typedef struct {                            // the eCPU's GPS_CHAN (kiwi.gps.asm), 69 words
    u2_t nav_ms, nav_bits, nav_glitch, nav_prev;
    u2_t nav_buf[KG_NAV_BITS / 16];
    u2_t ca_freq[4], lo_freq[4];
    u2_t iq[3][4];
    u2_t ca_gain[2], lo_gain[2];
    u2_t ca_unlocked, sat_mode, lo_polarity, even_odd;
    u2_t nav_sum[2], nav_cand, nav_votes, nav_slip;     // integrate-and-dump: the bit's sum so far, bit sync (moves)
} kg_ul_t;

typedef struct {
    int    state;                           // 0 free, 1 pulling in (5 s), 2 tracking
    int    prn;
    double t_start, t_data, t_kick;
    float  acq_snr, cn0_acq, pwr_ref;
    kg_ul_t ul;
    float  pwr[8], pwr_tot; int pwr_pos, gain_adj, npwr;
    char   xbuf[KG_SF_BITS + KG_NAV_BITS + 32];
    int    holding, rd_pos, bits_tow, probation, seen_data, polls, polls_since_data, alert, expect;
    double sumpwr;
    float  az, el; int used;
    int    sub_seen, frames, parity_errs;     // (admin page)
    u2_t   d_glitch, d_bits; int d_init; u4_t d_ng, d_nb; double d_t, d_gap, d_tpoll;   // (gps_debug: per-poll deltas)
    // carrier lock: glitches (sign changes of prompt I inside a data bit) in the last 8 polls: noise on a weak signal
    // gives a few, an unlocked carrier (I/Q turning) hundreds a second (and bits that are noise)
    u2_t   g_last; u1_t g_ring[8]; int g_pos, g_win, locked; double t_unlocked, t_relock, t_strong;
    int    fll_n, relocks; float fll_hz[4];         // I/Q carrier corrections (pull-in) and re-locks
    u2_t   s_anchor;                            // bit-sync moves before the batch of bits with the last good subframe
    // time from code phase (kgps_code_time): the last transmit time used, at ADC tick fw_ticks
    int    fw_ok, fw_dis, fw_dis_frame; double fw_t; uint64_t fw_ticks; u4_t fw_runs, fw_bits;   // (gps_debug: times from the code phase / bits)
} kg_ch_t;

static struct {
    int        on;
    kg_ch_t    ch[KG_CHANS];
    unsigned   busy;                        // eCPU channel mask
    kgps_eph_t eph[33];
    kgps_utc_t utc;
    int        tracked[33];                 // PRN -> channel + 1
    // search hand-off (I/O thread <-> acquisition thread)
    pthread_mutex_t mu; pthread_cond_t cv;
    int        acq_req, acq_done, acq_prn, acq_ch, acq_dop, acq_shift; float acq_snr; double acq_t;
    int        acq_confirm;                 // this request re-checks a hit (fresh samples, Doppler +-1 bin)
    int        conf_prn, conf_dop, conf_again; float conf_snr;
    double     acq_cpu_last, t_next_search, duty;
    u1_t       acq_bits[3 * GPS_SAMPS_B + 16];
    int        next_prn, sweep_found; double t_sweep_end, acq_cpu_s;
    u4_t       deferred;                // acquisitions put off: the SPI stream hadn't caught up (spi_settle), per minute
    // solution
    double     pos[4]; int have_pos; double lat, lon, alt;
    double     t_fix; u4_t fixes; int nused;
    double     t_rx, t_rx_mono; uint64_t ticks; int week;
    double     last_t_rx; uint64_t last_ticks; int corrections, outside;
    double     adc_mma;                     // GPS-measured ADC clock (Hz), 0 until measured
    volatile int freq_dirty;                // the drain loop re-tunes the DDC NCOs with the new clock
    // details for the admin page
    double     t_begin, t_first_fix, ecpu_hz, adc_last, dop[5], cpu_pub, t_cpu_pub; float cpu_pct;
    u4_t       sweeps, attempts, unconfirmed, last_prn;
    float      last_snr[33], last_dop[33];
    double     fix_times[64]; int fix_times_n;  // for fixes per minute
    // time (also from fewer than 4 satellites): 3 full fix, 2 one or more satellites at a known position, 1 coarse
    int        time_src, time_week; double time_rx, time_mono; uint64_t time_ticks;
    double     ref[3]; int ref_src;             // known position (kshm_gps_t.ref_src)
    double     cfg_lat, cfg_lon, cfg_ground; int cfg_have, cfg_have_ground; double ant_agl, geoid;
    double     sv_sum[3]; u4_t sv_n; double t_sv_saved;     // the survey: the mean of the fixes (ECEF)
    double     t_saved;
    // targeted search: almanac + known position + time -> visible satellites at their predicted Doppler
    kgps_alm_t alm[33]; int alm_dirty; double t_alm_saved;
    double     tcxo_hz; int have_tcxo;          // common carrier offset (receiver TCXO): measured - predicted Doppler
                                                // (have_tcxo 2: measured this run, 1: from gps_tcxo, the last run's)
    double     tcxo_saved; double t_tcxo_saved;
    int        next_unk;                        // targeted mode: the last PRN without an almanac entry tried blind
    double     next_try[33]; int misses[33];   // a targeted miss: that PRN again after 60, 120, 240, 300 s
    double     t_lost[33]; float lost_rssi[33]; // when each PRN was last dropped, and its signal then (quick retries)
    // the eCPU's IQ logger (255 ms of one channel's prompt I/Q): one request at a time
    int        iq_ch, iq_prn, iq_why, iq_broken; double iq_t, iq_t_start;   // iq_why: 0 gps_debug, 1 pull-in, 2 re-lock
    double     t_eph_saved; int eph_dirty;
    int        search_mode;                     // 0 blind, 1 targeted, 2 idle (nothing visible left to find)
    int        blind_left; double t_blind, t_last_acq;
    int        acq_dlo, acq_dhi;                // Doppler bins of the current attempt
    int        n_targets;
    double     t_swap; int swap_prn; u4_t swaps;    // geometry: the last swap, the satellite it frees a channel for
    u4_t       hist_n, hist_wr; double hist_lat[KSHM_GPS_HIST], hist_lon[KSHM_GPS_HIST]; float hist_alt[KSHM_GPS_HIST];
} G = { .mu = PTHREAD_MUTEX_INITIALIZER };

static double kg_adc_applied;               // the clock the NCOs are tuned with (G.mu; 0 = nominal)
// the last GPS-measured clock applied, kept for the next run (gps_adc_clock): without it a restart with no satellites in
// view tuned with the nominal clock, off by the oscillator's own error (3.8 ppm on one Kiwi: 80 Hz at 21 MHz, enough to
// put WSPR's 200 Hz slot outside a decoder's search) until GPS measured it again
static double kg_adc_saved, kg_t_adc_saved;
// [kbridge] adc_clock_ppm: auto (the default: GPS, else the last run's measurement) or a correction set by hand (ppm),
// used throughout (GPS then only measures and shows the clock)
static double kg_adc_manual;                // the clock it gives (Hz); 0 = auto
static int kg_adc_src;                      // what the tuning uses: 0 nominal, 1 the last run's, 2 GPS, 3 adc_clock_ppm
static const char *kg_adc_src_name(void) { static const char *n[] = { "nominal", "saved", "gps", "manual" }; return n[kg_adc_src & 3]; }
static int ext_clock, ext_clock_gps;        // [kbridge] ext_clock, ext_clock_gps
static int kg_on(const char *e) { return e && (!strcmp(e, "1") || !strcmp(e, "on") || !strcmp(e, "yes") || !strcmp(e, "true")); }

// the ADC clock source (cmd_wb2, before any tuning): ext_clock = on uses the clock at the external input, whose
// nominal frequency is ext_clock_hz (the tuning assumes it); GPS then only measures it unless ext_clock_gps = on
static void clock_config(void)
{
    ext_clock = kg_on(getenv("KB_EXT_CLOCK"));
    ext_clock_gps = kg_on(getenv("KB_EXT_CLOCK_GPS"));
    if (KO_W8) ext_clock = w8_clk_ext();         // (its reference, chosen when the FPGA was loaded; the ADC's nominal clock stays)
    if (ext_clock && !KO_W8) {
        double hz = getenv("KB_EXT_CLOCK_HZ") ? atof(getenv("KB_EXT_CLOCK_HZ")) : plat.adc_hz;
        if (hz < 30e6 || hz > plat.ext_max) {       // (the board's ADC: up to 80 MHz on the KiwiSDR, 130 on the FlyDog)
            printf("ext_clock_hz %.0f: out of range (30-%.0f MHz); using %.0f\n", hz, plat.ext_max / 1e6, plat.adc_hz); hz = plat.adc_hz; }
        adc_nom = hz;
    }
    const char *ppm = getenv("KB_ADC_CLOCK_PPM");
    if (ppm && *ppm && strcmp(ppm, "auto")) {
        char *end; double v = strtod(ppm, &end);
        if (end != ppm && fabs(v) <= 100) {
            kg_adc_manual = adc_nom * (1 + v * 1e-6);
            pthread_mutex_lock(&G.mu); kg_adc_applied = kg_adc_manual; pthread_mutex_unlock(&G.mu);
            kg_adc_src = 3;
            printf("ADC clock: %.3f Hz (adc_clock_ppm %+.3f, set by hand: GPS only measures it)\n", kg_adc_manual, v);
        } else printf("adc_clock_ppm '%s': not a correction within +-100 ppm; auto\n", ppm);
    }
}
static double adc_clock_hz(void)
{
    pthread_mutex_lock(&G.mu); double a = kg_adc_applied; pthread_mutex_unlock(&G.mu);
    return a > 0 ? a : ADC_CLOCK_NOM;
}

static double kg_get64f(const u2_t *u) { return u[0] * ldexp(1, -64) + u[1] * ldexp(1, -48) + u[2] * ldexp(1, -32) + u[3] * ldexp(1, -16); }
static double kg_freq(const u2_t *u) { return kg_get64f(u) * KGPS_FS; }

static void kg_gain_lo(kg_ch_t *c, int ch, int adj)
{
    c->gain_adj = adj;
    int ki = 20 + adj, kp = 27 + adj;
    spi_set_noduplex(CmdSetGainLO, (u2_t) ch, (u4_t) (ki + ((kp - ki) << 16)));
}

static void kg_reset(int ch, int prn)       // kiwid CHANNEL::Reset: code generator, code NCO, loop gains
{
    kg_ch_t *c = &G.ch[ch];
    spi_set_noduplex(CmdSetSat, (u2_t) ch, (u4_t) ((kgps_taps[prn][0] << 4) + kgps_taps[prn][1]));
    spi_set_noduplex(CmdSetRateCG, (u2_t) ch, (u4_t) (KGPS_CPS / KGPS_FS * 4294967296.0));
    int ki = 20 - 9, kp = 27 - 4;
    spi_set_noduplex(CmdSetGainCG, (u2_t) ch, (u4_t) (ki + ((kp - ki) << 16)));
    kg_gain_lo(c, ch, 0);
}

static void kg_start(int ch, int prn, double t_sample, int lo_shift, int ca_shift, float snr)  // kiwid ChanStart
{
    kg_ch_t *c = &G.ch[ch];
    memset(c, 0, sizeof *c);
    c->prn = prn; c->acq_snr = snr;
    c->cn0_acq = 10 * log10f(fmaxf(snr - 1, 1) / 0.004f);   // rough: SNR ~ 1 + C/N0 * 4 ms
    // the ephemeris (subframes 1-3) stays: still good for hours, and a satellite re-acquired then needs only one subframe
    // (its time of week) before it gives time again; the time of week itself comes from this track (seen_data)
    G.eph[prn].valid_sf &= 0xe;
    double lo_dop = lo_shift * KGPS_BIN, ca_dop = lo_dop / KGPS_L1 * KGPS_CPS;
    spi_set_noduplex(CmdSetRateLO, (u2_t) ch, (u4_t) ((KGPS_FC + lo_dop) / KGPS_FS * 4294967296.0));
    spi_set_noduplex(CmdSetRateCG, (u2_t) ch, (u4_t) ((KGPS_CPS + ca_dop) / KGPS_FS * 4294967296.0));
    double secs = now_s() - t_sample;
    int creep = (int) lrint(ca_dop * secs / KGPS_CPS * KGPS_FS), period = 16368;
    int pause = period - ((ca_shift + creep) % period + period) % period;
    if (pause) spi_set_noduplex(CmdPause, (u2_t) ch, (u4_t) (pause - 1));
    sleep_us(3000);
    G.busy |= 1u << ch;
    spi_set_noduplex(CmdSetMask, (u2_t) G.busy, 0);
    // probation: one good subframe on this track before its bits count (kiwid: two; the stale bits of the channel's last
    // satellite are no longer read, see kg_begin_track, and the code-phase time cross-checks the bit count)
    c->state = 1; c->t_start = now_s(); c->probation = 1;
    G.tracked[prn] = ch + 1;
    printf("GPS: ch%d PRN %d acquired (snr %.1f, %+.0f Hz)\n", ch + 1, prn, snr, lo_dop);
}

static float kg_power(const kg_ch_t *c) { return c->pwr_tot / 8; }

static void kg_lost(int ch, const char *why)
{
    kg_ch_t *c = &G.ch[ch];
    printf("GPS: ch%d PRN %d lost (%s) after %.0f s: rssi %.0f, carrier %+.1f Hz, %d frames, %d parity errors, glitch count %u\n",
           ch + 1, c->prn, why, now_s() - c->t_start, sqrtf(kg_power(c)), kg_freq(c->ul.lo_freq) - KGPS_FC, c->frames,
           c->parity_errs, c->ul.nav_glitch);
    G.busy &= ~(1u << ch);
    spi_set_noduplex(CmdSetMask, (u2_t) G.busy, 0);
    G.tracked[c->prn] = 0;
    // a satellite dropped while strong is searched again at once, then every 15 s for 10 minutes (kg_search_step)
    G.t_lost[c->prn] = now_s(); G.lost_rssi[c->prn] = sqrtf(kg_power(c));
    G.misses[c->prn] = 0; G.next_try[c->prn] = now_s() + 2;
    if (G.iq_ch == ch) G.iq_ch = -1;
    c->state = 0;
}

static void kg_upload(int ch) { spi_get_noduplex(CmdGetChan, &G.ch[ch].ul, sizeof(kg_ul_t), (u2_t) ch, 0); }

static void kg_fll(int ch)                  // kiwid Acquisition(): set the carrier NCO from the code loop's frequency
{
    kg_ch_t *c = &G.ch[ch];
    kg_upload(ch);
    double ca_dop = kg_freq(c->ul.ca_freq) - KGPS_CPS, lo = (KGPS_FC + ca_dop * KGPS_L1 / KGPS_CPS) / KGPS_FS;
    spi_set_noduplex(CmdSetRateLO, (u2_t) ch, (u4_t) (lo * 4294967296.0));
}


static void kg_check_power(int ch)          // kiwid CheckPower: running power, carrier loop gain by signal level
{
    kg_ch_t *c = &G.ch[ch];
    float pi = (float) (int32_t) (((u4_t) c->ul.iq[0][1] << 16) | c->ul.iq[0][0]);
    float pq = (float) (int32_t) (((u4_t) c->ul.iq[0][3] << 16) | c->ul.iq[0][2]);
    float pp = pi * pi + pq * pq;
    c->pwr_tot -= c->pwr[c->pwr_pos]; c->pwr_tot += c->pwr[c->pwr_pos] = pp; c->pwr_pos = (c->pwr_pos + 1) & 7;
    if (c->npwr < 8) c->npwr++;
    float m = kg_power(c);
    const float H1L = 1200.f * 1200, H1H = 1400.f * 1400, H2L = 1600.f * 1600, H2H = 1800.f * 1800;
    int g = c->gain_adj;
    if (g == 0) { if (m > H2H) kg_gain_lo(c, ch, -2); else if (m > H1H) kg_gain_lo(c, ch, -1); }
    else if (g == -1) { if (m < H1L) kg_gain_lo(c, ch, 0); else if (m > H2H) kg_gain_lo(c, ch, -2); }
    else { if (m < H1L) kg_gain_lo(c, ch, 0); else if (m < H2L) kg_gain_lo(c, ch, -1); }
    if (c->npwr == 8 && c->pwr_ref == 0) c->pwr_ref = m;
}

// one subframe attempt at the start of xbuf; returns bits to drop (kiwid ParityCheck, L1 part). Two changes: a preamble
// pattern in the data whose first word fails parity (most of them: the 8 bits turn up by chance every ~128 bits) moves on
// by one bit, not 30 (kiwid's 30 could step over the real preamble just after it, losing that subframe) and is not
// counted as a parity error; an error where a subframe was due (right after a good one), or in a later word, is.
static int kg_parity_check(kg_ch_t *c)
{
    static const char up[8] = { 1,0,0,0,1,0,1,1 }, inv[8] = { 0,1,1,1,0,1,0,0 };
    char D29, D30;
    const int due = c->expect; c->expect = 0;
    if (!memcmp(c->xbuf, up, 8)) D29 = D30 = 0;
    else if (!memcmp(c->xbuf, inv, 8)) D29 = D30 = 1;
    else { if (due) { c->probation = 2; c->parity_errs++; } return 1; }
    for (int i = 0; i < KG_SF_BITS; i += 30) {
        char n29 = c->xbuf[i + 28], n30 = c->xbuf[i + 29];
        if (kgps_parity(c->xbuf + i, D29, D30)) {
            if (i == 0 && !due) return 1;
            c->probation = 2; c->parity_errs++; return i + 30;
        }
        D29 = n29; D30 = n30;
    }
    const kgps_eph_t before = G.eph[c->prn];
    int sub = kgps_subframe_alm(&G.eph[c->prn], &G.utc, G.alm, c->xbuf);
    if (!sub) { c->probation = 2; c->parity_errs++; return KG_SF_BITS; }  // (parity passed by chance: no such subframe)
    c->alert = c->xbuf[47];
    if (sub >= 4) {                                 // (only pages that held an almanac entry count as a change)
        unsigned char sv = 0; for (int b = 0; b < 8; b++) sv = (unsigned char) ((sv << 1) | (c->xbuf[60 + b] & 1));
        if ((sv >> 6) == 1 && (sv & 0x3f) >= 1 && (sv & 0x3f) <= 32 && G.alm[sv & 0x3f].valid) G.alm_dirty = 1;
    }
    if (sub <= 3 && kgps_eph_valid(&G.eph[c->prn]) && (!kgps_eph_valid(&before) || before.IODC != G.eph[c->prn].IODC
                                                      || before.t_oe != G.eph[c->prn].t_oe)) G.eph_dirty = 1;
    c->sub_seen |= 1 << sub; c->frames++;
    if (c->probation) c->probation--;
    c->bits_tow = c->holding - KG_SF_BITS;
    c->s_anchor = c->ul.nav_slip;                   // (the bit-sync moves before this batch of bits: kg_solve's check)
    c->seen_data = 1; c->polls_since_data = 0; c->sumpwr = 0; c->t_data = now_s(); c->expect = 1;
    return KG_SF_BITS;
}

static int kg_remote_bits(const kg_ch_t *c, u2_t wr) { return (KG_NAV_BITS - 1) & (wr - c->rd_pos); }

// a channel's loop state in the log during its first 30 s (pull-in diagnostics)
static void kg_trace(int ch, const char *at)
{
    kg_ch_t *c = &G.ch[ch];
    float pi = (float) (int32_t) (((u4_t) c->ul.iq[0][1] << 16) | c->ul.iq[0][0]);
    float pq = (float) (int32_t) (((u4_t) c->ul.iq[0][3] << 16) | c->ul.iq[0][2]);
    printf("GPS: ch%d PRN %d %s: prompt I %.0f Q %.0f (rssi %.0f, avg %.0f) carrier %+.1f Hz code %+.3f Hz unlocked %u nav_ms %u bits %u glitch %u "
           "holding %d frames %d perr %d gain %d\n", ch + 1, c->prn, at, pi, pq, sqrtf(pi * pi + pq * pq), sqrtf(kg_power(c)),
           kg_freq(c->ul.lo_freq) - KGPS_FC, kg_freq(c->ul.ca_freq) - KGPS_CPS, c->ul.ca_unlocked, c->ul.nav_ms, c->ul.nav_bits,
           c->ul.nav_glitch, c->holding, c->frames, c->parity_errs, c->gain_adj);
}

// [kbridge] gps_debug = on: every 10 s a line per tracked channel (glitches and nav bits in that time, the longest gap
// between polls, the loops), and every 15 s one channel's prompt I/Q millisecond by millisecond (the eCPU's IQ logger)
static int kg_debug;
static void kg_debug_poll(kg_ch_t *c, int ch)
{
    double t = now_s();
    if (c->d_init) {
        c->d_ng += (u2_t) (c->ul.nav_glitch - c->d_glitch); c->d_nb += (KG_NAV_BITS - 1) & (c->ul.nav_bits - c->d_bits);
        if (t - c->d_tpoll > c->d_gap) c->d_gap = t - c->d_tpoll;
    } else { c->d_init = 1; c->d_t = t; }
    c->d_glitch = c->ul.nav_glitch; c->d_bits = c->ul.nav_bits; c->d_tpoll = t;
    if (!kg_debug || t - c->d_t < 10) return;
    float pi = (float) (int32_t) (((u4_t) c->ul.iq[0][1] << 16) | c->ul.iq[0][0]);
    float pq = (float) (int32_t) (((u4_t) c->ul.iq[0][3] << 16) | c->ul.iq[0][2]);
    printf("GPS dbg: ch%d PRN %d %.0f s: rssi %.0f (I %.0f Q %.0f) carrier %+.1f Hz code %+.3f Hz unlocked %u gain %d | "
           "%.1f s: glitches %u, nav bits %u (expect %.0f), longest poll gap %.2f s | frames %d perr %d data age %.0f s | "
           "time: %u from the code phase, %u bits too | bit sync: %u moves, edge vote %u:%u\n",
           ch + 1, c->prn, t - c->t_start, sqrtf(kg_power(c)), pi, pq, kg_freq(c->ul.lo_freq) - KGPS_FC,
           kg_freq(c->ul.ca_freq) - KGPS_CPS, c->ul.ca_unlocked, c->gain_adj, t - c->d_t, c->d_ng, c->d_nb, (t - c->d_t) * 50,
           c->d_gap, c->frames, c->parity_errs, c->t_data > 0 ? t - c->t_data : -1, c->fw_runs, c->fw_bits,
           c->ul.nav_slip, c->ul.nav_cand, c->ul.nav_votes);
    c->d_ng = c->d_nb = 0; c->d_gap = 0; c->d_t = t; c->fw_runs = c->fw_bits = 0;
}
// ---- the carrier from the I/Q. kiwid sets the carrier NCO once, 5 s after acquisition, from the code loop's frequency
// (x 1540): that loop is slow and noisy, and on this receiver it put the carrier 50-100 Hz off where the Costas loop had
// often already locked, which then took 10 s or more to pull back in, or never did (seen: rssi 300-450 tracks turning
// at ~70 Hz for their whole minute, no bit, then "no data for 60 s"). The eCPU's IQ logger records one channel's prompt
// I/Q every millisecond (255 ms): the frequency they turn at is the carrier error itself (kgps_iq_beat), to a few Hz.
// Used for the pull-in (from 0.5 s after acquisition until the carrier holds), and to re-lock a tracked carrier that
// has let go while its code is still strong. One channel at a time; the result is read once the log is full.
static void kg_begin_track(int ch);
static int kg_iq_ask(int ch, int why)
{
    if (G.iq_ch >= 0 || (G.iq_broken >= 3 && why)) return 0;
    kg_ch_t *c = &G.ch[ch];
    spi_set_noduplex(CmdIQLogReset, (u2_t) ch, 0);
    G.iq_ch = ch; G.iq_prn = c->prn; G.iq_t_start = c->t_start; G.iq_why = why; G.iq_t = now_s();
    if (why == 2) c->t_relock = G.iq_t;
    return 1;
}
static void kg_set_lo(int ch, double hz)        // the carrier NCO (and the loop's integrator) to IF + hz
{
    spi_set_noduplex(CmdSetRateLO, (u2_t) ch, (u4_t) ((KGPS_FC + hz) / KGPS_FS * 4294967296.0));
}
static void kg_iq_poll(void)
{
    if (G.iq_ch < 0 || now_s() - G.iq_t < 0.27) return;
    const int ch = G.iq_ch, why = G.iq_why; G.iq_ch = -1;
    kg_ch_t *c = &G.ch[ch];
    enum { NS = 255 };
    static u2_t w[NS * 4 + 8];
    spi_get_noduplex(CmdIQLogGet, w, NS * 4 * 2, 0, 0);
    if (c->state == 0 || c->prn != G.iq_prn || c->t_start != G.iq_t_start) return;     // (dropped meanwhile)
    double I[NS], Q[NS], sa = 0, sq = 0, sph = 0, sph2 = 0; int ne = 0, hist[20] = { 0 }, prev = 0, nz = 0;
    char pat[NS + 1];
    for (int k = 0; k < NS; k++) {
        I[k] = (int32_t) (((u4_t) w[4 * k] << 16) | w[4 * k + 1]); Q[k] = (int32_t) (((u4_t) w[4 * k + 2] << 16) | w[4 * k + 3]);
        const int sg = I[k] >= 0 ? 1 : -1;
        nz += I[k] == 0 && Q[k] == 0;
        sa += fabs(I[k]); sq += Q[k] * Q[k];
        const double ph = atan2(Q[k] * sg, fabs(I[k])) * 180 / M_PI; sph += ph; sph2 += ph * ph;
        if (k && sg != prev) { ne++; hist[k % 20]++; }
        prev = sg; pat[k] = sg > 0 ? '+' : '-';
    }
    pat[NS] = 0;
    if (nz > NS / 2) {                          // (no log: an eCPU image without the IQ logger; kiwid's way then)
        if (++G.iq_broken == 3) printf("GPS: the eCPU's IQ logger gives nothing: carrier pull-in from the code loop (kiwid's way)\n");
        return;
    }
    G.iq_broken = 0;
    double coh, beat = kgps_iq_beat(I, Q, NS, &coh);
    if (kg_debug) {
        const double mph = sph / NS;
        printf("GPS dbg: ch%d PRN %d I/Q 1 ms (%s): |I| %.0f, Q rms %.0f, phase %+.1f deg (sd %.1f), turning %+.1f Hz (coherence %.2f), "
               "%d sign changes at ms%%20:", ch + 1, c->prn, why == 1 ? "pull-in" : why == 2 ? "re-lock" : "look", sa / NS,
               sqrt(sq / NS), mph, sqrt(fmax(0, sph2 / NS - mph * mph)), beat, coh, ne);
        for (int k = 0; k < 20; k++) if (hist[k]) printf(" %d:%d", k, hist[k]);
        printf("\nGPS dbg:   I signs %s\n", pat);
    }
    if (why == 0 || coh < 0.2) return;          // (noise, or too weak to tell: the next try, or the 5 s fallback)
    kg_upload(ch);                              // (the NCO now: the correction is relative to it)
    const double lo = kg_freq(c->ul.lo_freq) - KGPS_FC;
    if (why == 1 && c->state == 1) {
        if (c->fll_n < 4) c->fll_hz[c->fll_n] = (float) beat;
        c->fll_n++;
        if (fabs(beat) > 3) kg_set_lo(ch, lo + beat);
        else kg_begin_track(ch);                // (within 3 Hz: the Costas loop has it)
    } else if (why == 2 && c->state == 2 && fabs(beat) <= 5) {
        c->t_relock = now_s() + 25;             // (the carrier holds: the glitches are noise on a weak signal; again in 30 s)
    } else if (why == 2 && c->state == 2) {
        kg_set_lo(ch, lo + beat);
        c->relocks++;
        printf("GPS: ch%d PRN %d carrier re-locked: %+.1f Hz (rssi %.0f, coherence %.2f, re-lock %d)\n", ch + 1, c->prn, beat,
               sqrtf(kg_power(c)), coh, c->relocks);
    }
}

// state 1 -> 2: from here on the nav bits are read. The read position starts at the eCPU's current word, so the bits
// left in the ring by this channel's previous satellite (or from the pull-in) are never decoded as this one's
static void kg_begin_track(int ch)
{
    kg_ch_t *c = &G.ch[ch];
    kg_upload(ch);
    c->rd_pos = c->ul.nav_bits & (KG_NAV_BITS - 16); c->holding = 0;
    c->g_last = c->ul.nav_glitch; memset(c->g_ring, 0, sizeof c->g_ring); c->g_win = 0; c->locked = 1;
    c->t_strong = now_s(); c->state = 2;
    char fl[64] = ""; size_t o = 0;
    for (int k = 0; k < c->fll_n && k < 4 && o < sizeof fl - 12; k++) o += (size_t) snprintf(fl + o, sizeof fl - o, "%s%+.0f", k ? ", " : "", c->fll_hz[k]);
    printf("GPS: ch%d PRN %d tracking after %.1f s: carrier %+.1f Hz (%s%s)\n", ch + 1, c->prn, now_s() - c->t_start,
           kg_freq(c->ul.lo_freq) - KGPS_FC, c->fll_n ? "I/Q corrections " : "code-loop FLL", fl);
}

static void kg_track(int ch)                // one 250 ms poll (kiwid Tracking loop body)
{
    kg_ch_t *c = &G.ch[ch];
    kg_upload(ch);
    kg_debug_poll(c, ch);
    int avail = kg_remote_bits(c, c->ul.nav_bits) & ~0xf;
    for (; avail; avail -= 16) {
        if (c->holding > (int) sizeof c->xbuf - 16) { memmove(c->xbuf, c->xbuf + 16, (size_t) (c->holding -= 16)); }
        int word = c->ul.nav_buf[c->rd_pos / 16];
        for (int i = 0; i < 16; i++) { word <<= 1; c->xbuf[c->holding++] = (char) ((word >> 16) & 1); }
        c->rd_pos = (c->rd_pos + 16) & (KG_NAV_BITS - 1);
        c->bits_tow += 16;
    }
    while (c->holding >= KG_SF_BITS) {
        int n = kg_parity_check(c);
        memmove(c->xbuf, c->xbuf + n, (size_t) (c->holding -= n));
    }
    // carrier lock: glitches in the last 2 s (a locked carrier: none, or a few from noise; an unlocked one: hundreds)
    int dg = (u2_t) (c->ul.nav_glitch - c->g_last); c->g_last = c->ul.nav_glitch;
    if (dg > 255) dg = 255;
    c->g_win += dg - c->g_ring[c->g_pos]; c->g_ring[c->g_pos] = (u1_t) dg; c->g_pos = (c->g_pos + 1) & 7;
    const int was = c->locked; c->locked = c->g_win <= 8;
    double t = now_s();
    if (was && !c->locked) c->t_unlocked = t;
    kg_check_power(ch);
    c->polls++; c->polls_since_data++;
    { double age = t - c->t_start;
      if (c->polls == 1 || (age >= 10 && age < 10.25) || (age >= 20 && age < 20.25) || (age >= 29 && age < 29.25)) {
          char at[16]; snprintf(at, sizeof at, "%.0f s", age); kg_trace(ch, at); } }
    c->sumpwr += kg_power(c);
    double avg = c->sumpwr / c->polls_since_data;
    if (kg_power(c) >= KG_CODE_PWR) c->t_strong = t;
    const int pps = 4;
    if (!c->seen_data) {                        // no good subframe on this track yet: kiwid's rules (false/weak tracks go)
        if (c->polls_since_data >= 60 * pps) { kg_lost(ch, "no data for 60 s"); return; }
        if (c->polls_since_data >= 30 * pps && avg <= 300.0 * 300) { kg_lost(ch, "weak"); return; }
        if (c->polls_since_data >= 90 * pps && c->holding <= 96) { kg_lost(ch, "no bits"); return; }
    } else {
        // this satellite's own data was decoded on this track, so it is no false track: kept while its code stays strong
        // (it gives time from the code phase without new subframes, kg_solve), its carrier re-locked when it lets go
        if (t - c->t_strong >= 30) { kg_lost(ch, "code too weak for 30 s"); return; }
        if (c->polls_since_data >= 600 * pps) { kg_lost(ch, "no data for 10 min"); return; }
    }
    if (!c->locked && kg_power(c) >= 250.0 * 250 && t - c->t_unlocked >= 1 && t - c->t_relock >= 5) kg_iq_ask(ch, 2);
    // (no IQ logger: kiwid's kick, the carrier from the code loop every 16 s until the first data)
    if (G.iq_broken >= 3 && !c->seen_data && avg > 500.0 * 500 && t - c->t_kick > 16) { c->t_kick = t; kg_fll(ch); }
}

// ---- solution
typedef struct { int ch, prn, full; double t_tx; float pwr; } kg_rep_t;   // full: complete ephemeris

static void kg_publish(void);

// a new measurement of the ADC clock (G.adc_mma): tuned with and kept for the next run, unless it only measures
static void kg_clock_apply(void)
{
    if (ext_clock && !ext_clock_gps) return;   // (an external reference: measured and shown, not applied)
    if (kg_adc_manual > 0) return;             // (adc_clock_ppm set by hand: measured and shown, not applied)
    if (G.corrections >= 4 && fabs(G.adc_mma - kg_adc_applied) > ADC_CLOCK_NOM * 0.02e-6) {   // (0.02 ppm: 0.6 Hz at 30 MHz)
        pthread_mutex_lock(&G.mu); kg_adc_applied = G.adc_mma; pthread_mutex_unlock(&G.mu);
        kg_adc_src = 2;
        G.freq_dirty = 1;
    }
    // kept for the next run (gps_adc_clock): when it moved by 0.05 ppm, at most every 10 minutes
    if (G.corrections >= 4 && fabs(G.adc_mma - kg_adc_saved) > ADC_CLOCK_NOM * 0.05e-6
        && (kg_t_adc_saved == 0 || now_s() - kg_t_adc_saved > 600)) {
        FILE *f = fopen("gps_adc_clock.new", "w");
        if (f) {
            fprintf(f, "%.3f\n", G.adc_mma);
            if (fclose(f) == 0 && rename("gps_adc_clock.new", "gps_adc_clock") == 0) { kg_adc_saved = G.adc_mma; kg_t_adc_saved = now_s(); }
        }
    }
}

static void kg_clock_correction(double t_rx, uint64_t ticks)    // kiwid clock_correction
{
    if (G.last_ticks == 0) { G.last_ticks = ticks; G.last_t_rx = t_rx; return; }
    uint64_t dt48 = (ticks - G.last_ticks) & 0xffffffffffffull;
    double secs = t_rx - G.last_t_rx;
    if (secs < 0) secs += KGPS_WEEK_S;
    G.last_ticks = ticks; G.last_t_rx = t_rx;
    if (secs <= 0.2 || secs > 600) return;
    double adc = dt48 / secs, base = G.adc_mma > 0 ? G.adc_mma : ADC_CLOCK_NOM;
    G.adc_last = adc;
    double win = (G.corrections == 0 || G.outside > 8) ? ADC_CLOCK_NOM * 100e-6 : ADC_CLOCK_NOM * 1e-6;
    if (fabs(adc - base) > win) { G.outside++; return; }
    G.outside = 0;
    G.adc_mma = G.adc_mma > 0 ? (G.adc_mma * 31 + adc) / 32 : adc;
    G.corrections++;
    kg_clock_apply();
}

// the ephemerides (incl. each time of week) as they were at the clock snapshot: a subframe decoded between the
// snapshot and the solution would move the time of week on by 6 s while the snapshot's bit counts stay (as kiwid's
// LoadAtomic copies the ephemeris with the snapshot)
static kgps_eph_t kg_seph[33];
static double kg_t_snap;                    // CLOCK_MONOTONIC of the clock snapshot (t_rx is the GPS time then)
static struct timespec kg_rt_snap;          // CLOCK_REALTIME then (for chrony)

// chrony / ntpd shared-memory refclock, unit 0 (key 'NTP0'; chrony: refclock SHM 0). Each precise GPS time (one
// satellite at a known position, or a fix) is posted as (GPS UTC, system clock) at the clock snapshot. Mode 1:
// count is bumped before and after the update so a reader can detect a torn read. [kbridge] gps_chrony = on (default).
#include <sys/ipc.h>
#include <sys/shm.h>
// (two layouts: 80 bytes where chrony has a 32-bit time_t (4.0 on Debian 11 armhf, the Beagle), 96 where it is 64 bits
// (64-bit systems, musl: the Web-888). chronyd makes the segment when it starts; its size says which)
#define KG_SHMTIME(name, sec_t) struct name { \
    int32_t mode; volatile int32_t count; \
    sec_t clockTimeStampSec; int32_t clockTimeStampUSec; \
    sec_t receiveTimeStampSec; int32_t receiveTimeStampUSec; \
    int32_t leap, precision, nsamples; volatile int32_t valid; \
    uint32_t clockTimeStampNSec, receiveTimeStampNSec; \
    int32_t dummy[8]; }
KG_SHMTIME(kg_shmtime, int32_t); KG_SHMTIME(kg_shmtime64, int64_t);
_Static_assert(sizeof(struct kg_shmtime) == 80 && sizeof(struct kg_shmtime64) == 96, "NTP SHM record layouts");
static void *kg_ntp; static int kg_ntp64;
static u4_t kg_post_n, kg_post_skip; static double kg_post_s, kg_post_s2, kg_post_max, kg_snap_rtt;
// (gps_debug: each precise time against the previous one carried forward by the ADC ticks: GPS time's own consistency,
// free of the system clock's reading jitter)
static u4_t kg_cons_n; static double kg_cons_s2, kg_cons_max;
static void kg_time_check(int src, double t_rx, uint64_t ticks)
{
    if (src < 2 || G.time_src < 2 || ticks == G.time_ticks) return;
    const double dr = (double) ((ticks - G.time_ticks) & 0xffffffffffffull) / (G.adc_mma > 0 ? G.adc_mma : adc_clock_hz());
    if (dr <= 0 || dr > 10) return;
    double d = t_rx - (G.time_rx + dr);
    if (d > KGPS_WEEK_S / 2) d -= KGPS_WEEK_S; else if (d < -KGPS_WEEK_S / 2) d += KGPS_WEEK_S;
    kg_cons_n++; kg_cons_s2 += d * d; if (fabs(d) > fabs(kg_cons_max)) kg_cons_max = d;
}
static int kg_ntp_prec = -10;               // (log2 s: ~1 ms, the snapshot's timing through the mailbox; the Web-888's is direct)
static void kg_ntp_post(double utc, const struct timespec *rt)
{
    static double t_try; static int no;
    if (!kg_ntp && !no && (t_try == 0 || now_s() - t_try > 10)) {
        t_try = now_s();
        const char *e = getenv("KB_GPS_CHRONY");
        if (e && (!strcmp(e, "0") || !strcmp(e, "off") || !strcmp(e, "no"))) { no = 1; return; }
        const int id = shmget(0x4e545030, 0, 0); struct shmid_ds ds;
        if (id < 0 && errno == ENOENT) return;     // (no chronyd with this refclock yet)
        void *m = id < 0 || shmctl(id, IPC_STAT, &ds) != 0 ? (void *) -1 : shmat(id, NULL, 0);
        if (m == (void *) -1 || ds.shm_segsz < sizeof(struct kg_shmtime)) {
            printf("GPS: NTP shared memory unit 0: %s (no chrony feed)\n", m == (void *) -1 ? strerror(errno) : "too small"); no = 1; return; }
        kg_ntp64 = ds.shm_segsz >= sizeof(struct kg_shmtime64); kg_ntp = m;
        printf("GPS: feeding chrony (NTP shared memory unit 0, %d-bit seconds), %.0f s after GPS started\n", kg_ntp64 ? 64 : 32, now_s() - G.t_begin);
    }
    if (!kg_ntp) return;
    // (the system clock is read around the snapshot command: its round trip through the mailbox is mostly under 1 ms,
    // but now and then it waits several ms for the PRU, and the reading is then off by up to half of that (seen: 3 ms).
    // GPS time itself is not: those pairs are not posted; the PPS and the tick map are unaffected. Not stricter: chrony
    // reads the shared memory every second, and too few samples cost the PPS its lock to them)
    if (kg_snap_rtt > 2e-3) { kg_post_skip++; return; }
    {   const double d = utc - (rt->tv_sec + rt->tv_nsec * 1e-9);     // (gps_debug: GPS time against the system clock)
        kg_post_n++; kg_post_s += d; kg_post_s2 += d * d; if (fabs(d) > fabs(kg_post_max)) kg_post_max = d; }
    const double sec = floor(utc), ns = (utc - sec) * 1e9;
#define KG_POST(rec, sec_t) do { struct rec *t = kg_ntp; \
    t->valid = 0; t->count++; \
    __atomic_thread_fence(__ATOMIC_SEQ_CST); \
    t->mode = 1; \
    t->clockTimeStampSec = (sec_t) sec; t->clockTimeStampUSec = (int) (ns / 1e3); t->clockTimeStampNSec = (unsigned) ns; \
    t->receiveTimeStampSec = (sec_t) rt->tv_sec; t->receiveTimeStampUSec = (int) (rt->tv_nsec / 1000); t->receiveTimeStampNSec = (unsigned) rt->tv_nsec; \
    t->leap = 0; t->precision = kg_ntp_prec; t->nsamples = 3; \
    __atomic_thread_fence(__ATOMIC_SEQ_CST); \
    t->count++; t->valid = 1; \
    } while (0)
    if (kg_ntp64) KG_POST(kg_shmtime64, int64_t); else KG_POST(kg_shmtime, int32_t);
#undef KG_POST
}

// ---- the known antenna position. GPS time from one satellite needs the antenna's position: an error of h metres
// moves the time by up to h / c (3.3 ns per metre). Sources, best first: [kbridge] gps_location with the ground
// elevation (+ gps_antenna_height above the ground + the geoid: heights from maps are above sea level, GPS works
// above the WGS84 ellipsoid); the survey (the mean of this receiver's own fixes: the antenna itself, no antenna height
// needed) once it has KGPS_SURVEY_MIN fixes; gps_location at sea level + the antenna height; a short survey; a fix.
// (gps_location's latitude and longitude are kept with a survey's height: a map is better than weak-signal fixes.)
#define KGPS_SURVEY_MIN 300
static void kg_survey_save(void)
{
    if (!G.sv_n) return;
    FILE *f = fopen("gps_survey", "w");
    if (f) { fprintf(f, "%u %.3f %.3f %.3f\n", G.sv_n, G.sv_sum[0] / G.sv_n, G.sv_sum[1] / G.sv_n, G.sv_sum[2] / G.sv_n); fclose(f); }
}
static void kg_survey_load(void)
{
    FILE *f = fopen("gps_survey", "r"); u4_t n; double x[3];
    if (f) { if (fscanf(f, "%u %lf %lf %lf", &n, &x[0], &x[1], &x[2]) == 4 && n > 0) { G.sv_n = n; for (int k = 0; k < 3; k++) G.sv_sum[k] = x[k] * n; } fclose(f); return; }
    double la, lo, al;                          // (older: the last fix only)
    if ((f = fopen("gps_last_fix", "r"))) { if (fscanf(f, "%lf %lf %lf", &la, &lo, &al) == 3) { kgps_ecef(la, lo, al, x); G.sv_n = 1; memcpy(G.sv_sum, x, sizeof x); } fclose(f); }
}
static void kg_ref_select(int verbose)
{
    int src = 0; double la = 0, lo = 0, al = 0, sl = 0, so = 0, sa = 0;
    if (G.sv_n) { double m[3] = { G.sv_sum[0] / G.sv_n, G.sv_sum[1] / G.sv_n, G.sv_sum[2] / G.sv_n }; kgps_llh(m, &sl, &so, &sa); }
    if (G.cfg_have && G.cfg_have_ground) { src = 1; la = G.cfg_lat; lo = G.cfg_lon; al = G.cfg_ground + G.ant_agl + G.geoid; }
    else if (G.sv_n >= KGPS_SURVEY_MIN) { src = 2; la = G.cfg_have ? G.cfg_lat : sl; lo = G.cfg_have ? G.cfg_lon : so; al = sa; }
    else if (G.cfg_have) { src = 3; la = G.cfg_lat; lo = G.cfg_lon; al = G.ant_agl + G.geoid; }
    else if (G.sv_n) { src = 4; la = sl; lo = so; al = sa; }
    if (!src) return;
    if (src != G.ref_src && (verbose || G.ref_src)) {
        static const char *nm[] = { "", "gps_location + ground elevation + antenna height", "survey", "gps_location at sea level + antenna height (no ground elevation given: each 30 m off moves the time up to 0.1 us)", "short survey" };
        printf("GPS: known position %.6f, %.6f, %.1f m above the ellipsoid (%s%s): time from one satellite\n", la, lo, al, nm[src],
               src == 2 || src == 4 ? (G.sv_n == 1 ? ", 1 fix" : "") : "");
        if (src == 2 || src == 4) printf("GPS: survey of %u fixes\n", G.sv_n);
    }
    kgps_ecef(la, lo, al, G.ref); G.ref_src = src;
}

#include <sys/timex.h>
// ---- the GPS week, and a sanity check of a time solution (time matters: chrony, the 1 PPS, the samples' timestamps all
// follow it). A decoded week counts when something independent backs it: the same satellite twice in a row (up to 30 s:
// subframe 1 repeats each 30 s), a second satellite with the same week, or the synchronised system clock's week (both
// at once: no wait). The most widely held of those (-1: none yet).
static int kg_sys_week(void)                    // the system clock's 10-bit GPS week while it is synchronised, else -1
{
    struct timex tx; memset(&tx, 0, sizeof tx);
    const int st = adjtimex(&tx);
    if (st == TIME_ERROR || (tx.status & STA_UNSYNC)) return -1;
    struct timespec rt; clock_gettime(CLOCK_REALTIME, &rt);
    return (int) floor((rt.tv_sec - 315964800.0 + 18) / KGPS_WEEK_S) % 1024;
}
static int kg_week(void)
{
    const int sw = kg_sys_week();
    int best = -1, bn = 0;
    for (int p = 1; p <= 32; p++) {
        const kgps_eph_t *E = &kg_seph[p];
        if (!(E->valid_sf & 2)) continue;
        int n = 0; for (int q = 1; q <= 32; q++) n += (kg_seph[q].valid_sf & 2) && kg_seph[q].week == E->week;
        const int backed = E->week_conf >= 2 || n >= 2 || (sw >= 0 && (E->week == sw || (E->week + 1) % 1024 == sw || E->week == (sw + 1) % 1024));
        if (backed && n > bn) { bn = n; best = E->week; }
    }
    return best;
}
// A solution more than 10 minutes from the system clock while that clock is synchronised (chrony: NTP or this GPS
// earlier) is wrong: refused, never posted. Unsynchronised (a boot without network): GPS is trusted.
static int kg_time_sane(double utc, const char *what)
{
    struct timex tx; memset(&tx, 0, sizeof tx);
    const int st = adjtimex(&tx);
    if (st == TIME_ERROR || (tx.status & STA_UNSYNC)) return 1;
    const double sys = kg_rt_snap.tv_sec + kg_rt_snap.tv_nsec * 1e-9, d = utc - sys;
    if (fabs(d) <= 600) return 1;
    static double t_said;
    if (now_s() - t_said > 60) { t_said = now_s();
        printf("GPS: %s refused: %.0f s from the synchronised system clock (week %d?): not used for time\n", what, d, kg_week()); }
    return 0;
}

// time from fewer than 4 satellites. rep[0..nf) have a complete ephemeris, rep[nf..n) only a time of week.
static void kg_time_only(kg_rep_t *rep, int n, int nf, uint64_t ticks)
{
    const int week = kg_week();                 // (confirmed weeks only)
    if (week < 0 || n == 0) return;
    double t_rx = 0, wsum = 0; int src;
    if (G.ref_src && nf > 0) {                  // known position: the travel time from the orbit
        for (int i = 0; i < nf; i++) {
            const kgps_eph_t *E = &kg_seph[rep[i].prn];
            double t = rep[i].t_tx - kgps_sat_clock(E, rep[i].t_tx), sat[3];
            kgps_sat_xyz(E, t, sat);
            double tr = kgps_t_rx_known(t, sat, G.ref);
            double az, el, la, lo, al; kgps_llh(G.ref, &la, &lo, &al); kgps_azel(G.ref, la, lo, sat, &az, &el);
            G.ch[rep[i].ch].az = (float) az; G.ch[rep[i].ch].el = (float) el; G.ch[rep[i].ch].used = 1;
            if (i > 0 && fabs(tr - t_rx / wsum) > 1e-3) continue;    // (disagrees by > 1 ms: a bad subframe; skip)
            t_rx += tr * rep[i].pwr; wsum += rep[i].pwr;
        }
        t_rx /= wsum;
        src = 2; G.nused = nf;
    } else {                                    // coarse: the mean travel time (67-86 ms: +-10 ms)
        int b = 0; for (int i = 1; i < n; i++) if (rep[i].pwr > rep[b].pwr) b = i;
        t_rx = rep[b].t_tx + 0.0775;
        src = 1;
    }
    if (t_rx >= KGPS_WEEK_S) t_rx -= KGPS_WEEK_S;
    if (!kg_time_sane(kgps_utc(week, t_rx, G.utc.have_utc ? G.utc.dtls : 18), "time from fewer than 4 satellites")) return;
    kg_time_check(src, t_rx, ticks);
    G.time_src = src;
    G.time_rx = t_rx; G.time_ticks = ticks; G.time_mono = kg_t_snap; G.time_week = week;
    if (G.time_src == 2) { kg_clock_correction(t_rx, ticks); kg_ntp_post(kgps_utc(week, t_rx, G.utc.have_utc ? G.utc.dtls : 18), &kg_rt_snap); }
}

static void kg_solve(const u2_t *w, const kg_ch_t *chs /* copies at the snapshot */, const u2_t *slip0)
{
    u2_t slip1[KG_CHANS] = { 0 };                   // (CmdGetGlitches: each channel's bit-sync moves, ch_NAV_SLIP)
    spi_get_noduplex(CmdGetGlitches, slip1, KG_CHANS * 2, 0, 0);
    uint64_t ticks = ((uint64_t) w[0] << 32) | ((uint64_t) w[1] << 16) | w[2];
    u2_t srq = w[3];
    const u2_t *up = w + 4, *dn = w + 3 + 4 * KG_CHANS;
    const double adc = G.adc_mma > 0 ? G.adc_mma : adc_clock_hz();
    kg_rep_t rep[KG_CHANS]; int n = 0;
    for (int ch = 0; ch < KG_CHANS; ch++, srq >>= 1, up += 4, dn -= 4) {
        const kg_ch_t *c = &chs[ch];
        kg_ch_t *L = &G.ch[ch];                     // (the live channel: the same track as the snapshot's, or not used)
        L->used = 0;
        if (!(G.busy & (1u << ch)) || c->state != 2 || L->state != 2 || L->prn != c->prn || L->t_start != c->t_start) continue;
        if (c->alert) { L->fw_ok = 0; continue; }
        const kgps_eph_t *E = &kg_seph[c->prn];
        int ms = up[0] + ((srq & 1) ? 1 : 0);
        int remote = kg_remote_bits(c, up[1]);
        int bits = c->holding + remote, bits_tow = c->bits_tow + remote;
        if (bits != bits_tow && bits_tow < 2500) bits = bits_tow;
        int chips = ((dn[0] & 3) << 10) | (dn[-1] & 0x3ff), cg = dn[-1] >> 10;
        float pwr = kg_power(c);
        // (weak just now: no time from it this time. rssi 230 is ~1.5x the noise's ~150 here: the code loop, averaging
        // seconds, still holds the code phase there. A fading satellite dips below it for seconds at a time: the
        // code-phase time below is kept through that, carried for up to 60 s, as the code loop can't come back to the
        // peak a whole code period away)
        if (chips > 1022 || pwr < KG_CODE_PWR || pwr > 5e6f) continue;
        const double frac = chips / KGPS_CPS + cg * ldexp(1, -6) / KGPS_CPS;  // into the 1 ms code period
        // (a) from the navigation bits: this track's last good subframe's time of week + the bits and ms since. Only while
        // the bit timing has not moved: the eCPU sums each bit's 20 ms (integrate and dump) on bit edges found by a
        // vote of the data's sign changes, and when the vote moves them (ch_NAV_SLIP) the ms within the bit was wrong
        // before. None since the subframe, nor around the snapshot, and the track off probation.
        double tb = -1;
        if (c->seen_data && !c->probation && slip0[ch] == slip1[ch] && slip1[ch] == c->s_anchor && ms >= 0 && ms <= 20) {
            tb = E->tow + bits / 50.0 + ms * 1e-3 + frac;
            if (tb >= KGPS_WEEK_S) tb -= KGPS_WEEK_S;
        }
        // (b) from the code phase: the last time used, carried forward by the ADC ticks since at the satellite's Doppler
        // (TCXO offset removed) and snapped to the code phase now (kgps_code_time). Needs no bits at all.
        double tf = -1;
        if (L->fw_ok) {
            const double dr = (double) ((ticks - L->fw_ticks) & 0xffffffffffffull) / adc;
            const double dop = kg_freq(c->ul.lo_freq) - KGPS_FC - (G.have_tcxo ? G.tcxo_hz : 0);
            if (dr > 0 && dr < 60) tf = kgps_code_time(L->fw_t, dr, dop, frac, 50e-6);
            if (tf < 0) { L->fw_ok = 0; printf("GPS: ch%d PRN %d: code phase not where carried forward (%.1f s on): time from it stops until a subframe\n", ch + 1, c->prn, dr); }
            else L->fw_runs++;
        }
        double t;
        if (tf >= 0) {
            t = tf;
            if (tb >= 0) {                          // both: they agree (to the ms count) unless one is wrong
                const double d = kgps_dt(tb, tf);
                if (fabs(d) < 1e-5) L->fw_dis = 0;
                else if (L->fw_dis_frame != c->frames) {    // (one vote per new subframe: twice, the bits win)
                    L->fw_dis_frame = c->frames;
                    printf("GPS: ch%d PRN %d: the nav bits put the time %+.3f ms from the code-phase time%s\n", ch + 1, c->prn, d * 1e3,
                           L->fw_dis + 1 >= 2 ? " again: the bits' taken" : " (the code phase kept)");
                    if (++L->fw_dis >= 2) { t = tb; L->fw_dis = 0; }
                }
            }
        } else if (tb >= 0) t = tb;
        else continue;
        if (tb >= 0) L->fw_bits++;
        L->fw_ok = 1; L->fw_t = t; L->fw_ticks = ticks;
        rep[n].ch = ch; rep[n].prn = c->prn; rep[n].pwr = pwr;
        // (a complete ephemeris less than 3 h from its reference time: it may be one kept from earlier or the last run)
        rep[n].full = kgps_eph_valid(E) && fabs(kgps_dt(t, E->t_oe)) < 3 * 3600;
        rep[n].t_tx = t;
        n++;
    }
    G.nused = 0;
    kg_rep_t tmp[KG_CHANS] = { { 0 } }; int nf = 0, k = 0;       // complete ephemerides first, then time-of-week only
    for (int i = 0; i < n; i++) if (rep[i].full) tmp[k++] = rep[i];
    nf = k;
    for (int i = 0; i < n; i++) if (!rep[i].full) tmp[k++] = rep[i];
    memcpy(rep, tmp, sizeof(kg_rep_t) * (size_t) n);
    if (nf < 4) { kg_time_only(rep, n, nf, ticks); return; }
    n = nf;
    double sv[KG_CHANS][4], wt[KG_CHANS];
    for (int i = 0; i < n; i++) {
        const kgps_eph_t *E = &kg_seph[rep[i].prn];
        double t = rep[i].t_tx - kgps_sat_clock(E, rep[i].t_tx);
        kgps_sat_xyz(E, t, sv[i]); sv[i][3] = KGPS_C * t; wt[i] = rep[i].pwr;
    }
    double st[4]; memcpy(st, G.pos, sizeof st);
    if (!G.have_pos) memset(st, 0, sizeof st);
    if (!kgps_solve(n, (const double (*)[4]) sv, wt, st)) { G.have_pos = 0; return; }
    double la, lo, al; kgps_llh(st, &la, &lo, &al);
    if (al < -1000 || al > 20000) { G.have_pos = 0; return; }   // not near the Earth's surface: a wrong solution
    memcpy(G.pos, st, sizeof st); G.have_pos = 1; G.lat = la; G.lon = lo; G.alt = al;
    G.t_rx = st[3] / KGPS_C; G.ticks = ticks; G.t_rx_mono = kg_t_snap;
    G.t_fix = G.t_rx_mono; G.fixes++; G.nused = n;
    const int wk = kg_week();                   // the time only with a confirmed week and a sane result (the fix stands)
    if (wk >= 0 && kg_time_sane(kgps_utc(wk, G.t_rx, G.utc.have_utc ? G.utc.dtls : 18), "time from a fix")) {
        G.week = wk;
        kg_time_check(3, G.t_rx, ticks);
        G.time_src = 3; G.time_rx = G.t_rx; G.time_ticks = ticks; G.time_mono = G.t_rx_mono; G.time_week = G.week;
        kg_ntp_post(kgps_utc(G.week, G.t_rx, G.utc.have_utc ? G.utc.dtls : 18), &kg_rt_snap);
    }
    if (G.t_first_fix == 0) G.t_first_fix = G.t_fix;
    G.fix_times[G.fix_times_n++ & 63] = G.t_fix;
    if (!kgps_dop(n, (const double (*)[4]) sv, st, la, lo, G.dop)) memset(G.dop, 0, sizeof G.dop);
    // the survey: every fix with a usable geometry (PDOP < 8) goes into the mean; saved every 10 min
    if (G.dop[1] > 0 && G.dop[1] < 8) {
        for (int k = 0; k < 3; k++) G.sv_sum[k] += st[k];
        G.sv_n++;
        if (G.t_sv_saved == 0 || G.t_rx_mono - G.t_sv_saved > 600) { G.t_sv_saved = G.t_rx_mono; kg_survey_save(); }
        kg_ref_select(0);
    }
    if (G.ref_src == 0 || G.ref_src == 5) { memcpy(G.ref, st, sizeof G.ref); G.ref_src = 5; }   // (nothing better known)
    G.hist_lat[G.hist_wr] = la; G.hist_lon[G.hist_wr] = lo; G.hist_alt[G.hist_wr] = (float) al;
    G.hist_wr = (G.hist_wr + 1) % KSHM_GPS_HIST; if (G.hist_n < KSHM_GPS_HIST) G.hist_n++;
    for (int i = 0; i < n; i++) {
        kg_ch_t *c = &G.ch[rep[i].ch]; double az, el, s[3] = { sv[i][0], sv[i][1], sv[i][2] };
        kgps_azel(st, la, lo, s, &az, &el); c->az = (float) az; c->el = (float) el; c->used = 1;
    }
    kg_clock_correction(G.t_rx, ticks);
}

// ---- acquisition thread
static void *kg_acq_thread(void *arg)
{
    (void) arg;
    pthread_setname_np(pthread_self(), "kb-gps-search");
    struct sched_param sp = { 0 };
    pthread_setschedparam(pthread_self(), SCHED_IDLE, &sp);
    if (plat.ncpu > 1) {                    // any core but the last (the Pi's SPI reader's: see soft_reader)
        cpu_set_t cs; CPU_ZERO(&cs);
        for (int c = 0; c < plat.ncpu - 1; c++) CPU_SET(c, &cs);
        pthread_setaffinity_np(pthread_self(), sizeof cs, &cs);
    }
    static kgps_acq_t A;
    if (!kgps_acq_init(&A)) { printf("GPS: no memory for the search\n"); return NULL; }
    for (;;) {
        pthread_mutex_lock(&G.mu);
        while (!G.acq_req) pthread_cond_wait(&G.cv, &G.mu);
        int prn = G.acq_prn, confirm = G.acq_confirm, d0 = G.conf_dop, dlo = G.acq_dlo, dhi = G.acq_dhi;
        pthread_mutex_unlock(&G.mu);
        struct timespec c0, c1; clock_gettime(CLOCK_THREAD_CPUTIME_ID, &c0);
        kgps_acq_samples(&A, G.acq_bits);
        int dop = 0, sh = 0;
        float snr = confirm ? kgps_acq_correlate_range(&A, prn, d0 - 1, d0 + 1, &dop, &sh) : kgps_acq_correlate_range(&A, prn, dlo, dhi, &dop, &sh);
        clock_gettime(CLOCK_THREAD_CPUTIME_ID, &c1);
        pthread_mutex_lock(&G.mu);
        G.acq_cpu_last = (c1.tv_sec - c0.tv_sec) + (c1.tv_nsec - c0.tv_nsec) * 1e-9;
        G.acq_cpu_s += G.acq_cpu_last;
        G.acq_snr = snr; G.acq_dop = dop; G.acq_shift = sh; G.acq_req = 0; G.acq_done = 1;
        pthread_mutex_unlock(&G.mu);
    }
    return NULL;
}

// GPS seconds of week now, from the system clock (chrony keeps it on GPS or internet time): good to seconds, plenty
// for visibility and Doppler (a few Hz per second at most)
static double kg_tow_now(void)
{
    struct timespec rt; clock_gettime(CLOCK_REALTIME, &rt);
    double g = rt.tv_sec + rt.tv_nsec * 1e-9 - 315964800.0 + (G.utc.have_utc ? G.utc.dtls : 18);
    return fmod(g, KGPS_WEEK_S);
}

// ---- which satellites: with only 4 channels (KG_CHANS) the 4 tracked make the fix, and the highest 4 (the old
// choice) sit together near the zenith: PDOP in the hundreds, fixes hundreds of metres apart (a FlyDog, 2026-12-02:
// PDOP 345, altitude -950..+970 m). Good geometry for 4 is one high and three low, spread in azimuth.
static int kg_sat_now(int p, double t, double x[3])     // a satellite's position from its ephemeris, else the almanac
{
    const kgps_eph_t *E = kgps_eph_valid(&G.eph[p]) ? &G.eph[p] : G.alm[p].valid ? &G.alm[p].e : NULL;
    if (!E) return 0;
    kgps_sat_xyz(E, t, x); return 1;
}
static void kg_los_row(const double sat[3], double h[4])   // (unit vector to the satellite, 1): a row of the geometry
{
    const double d[3] = { sat[0] - G.ref[0], sat[1] - G.ref[1], sat[2] - G.ref[2] }, r = sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
    for (int k = 0; k < 3; k++) h[k] = d[k] / r;
    h[3] = 1;
}
// the squared volume the rows span (Gram-Schmidt; n <= 4). For 4 it is det(G)^2, and DOP falls as it grows: adding
// the satellite that maximises it is the usual greedy ("max volume") choice, and it works for 2 or 3 as well
static double kg_vol2(int n, const double (*h)[4])
{
    double q[4][4], v = 1;
    for (int i = 0; i < n; i++) {
        memcpy(q[i], h[i], sizeof q[i]);
        for (int j = 0; j < i; j++) {
            double qq = 0, d = 0; for (int k = 0; k < 4; k++) { qq += q[j][k] * q[j][k]; d += q[i][k] * q[j][k]; }
            if (qq > 1e-12) for (int k = 0; k < 4; k++) q[i][k] -= d / qq * q[j][k];
        }
        double nn = 0; for (int k = 0; k < 4; k++) nn += q[i][k] * q[i][k];
        v *= nn;
    }
    return v;
}

// the next satellite worth searching: visible (el > 5 deg), healthy, not tracked, not tried in the last 60 s; the one
// that gives the tracked ones the best geometry (kg_vol2; below 15 deg less likely, weaker), the highest when none is
// tracked; first the one a geometry swap freed a channel for (kg_swap_check). Its Doppler window in bins. Returns 1
// (a target), 0 (nothing left to find), -1 (no almanac or position: blind)
static int kg_target(int *prn, int *dlo, int *dhi)
{
    int nalm = 0; for (int p = 1; p <= 32; p++) nalm += G.alm[p].valid;
    if (!G.ref_src || nalm < 8) return -1;
    double t = kg_tow_now(), la, lo, al, now = now_s(); kgps_llh(G.ref, &la, &lo, &al);
    double rows[KG_CHANS + 1][4]; int nt = 0;                   // the satellites on channels now
    for (int i = 0; i < KG_CHANS; i++) { double x[3];
        if (G.ch[i].state != 0 && kg_sat_now(G.ch[i].prn, t, x)) kg_los_row(x, rows[nt++]); }
    int best = 0; double best_s = -1, best_f = 0; G.n_targets = 0;
    for (int p = 1; p <= 32; p++) {
        if (!G.alm[p].valid || G.alm[p].health || G.tracked[p]) continue;
        const kgps_eph_t *E = kgps_eph_valid(&G.eph[p]) ? &G.eph[p] : &G.alm[p].e;
        double x[3], az, el; kgps_sat_xyz(E, t, x); kgps_azel(G.ref, la, lo, x, &az, &el);
        if (el <= 5) continue;
        G.n_targets++;
        if (now < G.next_try[p]) continue;
        double sc = el;                                         // (nothing tracked: the highest)
        if (nt > 0 && nt < KG_CHANS + 1) { kg_los_row(x, rows[nt]); sc = kg_vol2(nt + 1, (const double (*)[4]) rows) * (el >= 15 ? 1 : (el - 5) / 10); }
        if (p == G.swap_prn && now - G.t_swap < 60) sc = 1e9;   // (what the swap was for)
        if (sc > best_s) { best_s = sc; best = p; best_f = kgps_doppler(E, t, G.ref); }
    }
    if (!best) {
        // no predicted satellite due: a PRN the almanac lacks (an almanac from a weak antenna is often partial: 14 of
        // 31 here, while 5 of the 12 satellites up were missing from it), blind over every Doppler, in turn
        for (int k = 0; k < 32; k++) {
            int p = G.next_unk % 32 + 1; G.next_unk = p;
            if (G.alm[p].valid || G.tracked[p] || now < G.next_try[p]) continue;
            *prn = p; *dlo = -KGPS_DOP_MAX; *dhi = KGPS_DOP_MAX;
            return 1;
        }
        return 0;
    }
    double f = best_f + (G.have_tcxo ? G.tcxo_hz : 0);
    // +-bins around the prediction: the TCXO offset unknown, +-1.5 kHz (this receiver's measured -820 Hz = -0.52 ppm;
    // a +-1 kHz window had it at the edge); from the last run's, +-750 Hz (it drifts with temperature); measured, +-500
    int c = (int) lrint(f / KGPS_BIN), w = G.have_tcxo == 2 ? 2 : G.have_tcxo == 1 ? 3 : 6;
    *prn = best; *dlo = c - w; *dhi = c + w;
    if (*dlo < -KGPS_DOP_MAX - 4) *dlo = -KGPS_DOP_MAX - 4;
    if (*dhi > KGPS_DOP_MAX + 4) *dhi = KGPS_DOP_MAX + 4;
    return 1;
}

// the receiver's TCXO offset from tracked satellites with an ephemeris: measured carrier - predicted Doppler
static void kg_tcxo_update(const kg_ch_t *chs)
{
    if (!G.ref_src) return;
    double t = kg_tow_now();
    for (int ch = 0; ch < KG_CHANS; ch++) {
        const kg_ch_t *c = &chs[ch];
        if (c->state != 2 || !kgps_eph_valid(&kg_seph[c->prn])) continue;
        double off = (kg_freq(c->ul.lo_freq) - KGPS_FC) - kgps_doppler(&kg_seph[c->prn], t, G.ref);
        if (fabs(off) > 5000) continue;
        G.tcxo_hz = G.have_tcxo == 2 ? 0.9 * G.tcxo_hz + 0.1 * off : off; G.have_tcxo = 2;
    }
    // kept for the next run (gps_tcxo): when it moved by 50 Hz, at most every 10 minutes
    double now = now_s();
    if (G.have_tcxo == 2 && fabs(G.tcxo_hz - G.tcxo_saved) > 50 && (G.t_tcxo_saved == 0 || now - G.t_tcxo_saved > 600)) {
        FILE *f = fopen("gps_tcxo", "w");
        if (f) { fprintf(f, "%.1f\n", G.tcxo_hz); fclose(f); G.tcxo_saved = G.tcxo_hz; G.t_tcxo_saved = now; }
    }
}

static void kg_alm_save(void)
{
    double now = now_s();
    if (!G.alm_dirty || (G.t_alm_saved > 0 && now - G.t_alm_saved < 600)) return;
    int nv = 0; for (int p = 1; p <= 32; p++) nv += G.alm[p].valid;
    if (!nv) return;
    FILE *f = fopen("gps_almanac.new", "wb");
    if (!f) return;
    u4_t magic = 0x314d4c41;                    // 'ALM1'
    int ok = fwrite(&magic, 4, 1, f) == 1 && fwrite(G.alm, sizeof G.alm, 1, f) == 1;
    fclose(f);
    if (ok) rename("gps_almanac.new", "gps_almanac");
    G.alm_dirty = 0; G.t_alm_saved = now;
}
static void kg_alm_load(void)
{
    FILE *f = fopen("gps_almanac", "rb");
    if (!f) return;
    u4_t magic = 0; kgps_alm_t a[33];
    if (fread(&magic, 4, 1, f) == 1 && magic == 0x314d4c41 && fread(a, sizeof a, 1, f) == 1) {
        memcpy(G.alm, a, sizeof a);
        int n = 0; for (int p = 1; p <= 32; p++) n += G.alm[p].valid;
        printf("GPS: almanac loaded (%d satellites)%s\n", n, n >= 8 ? ": targeted search" : ": too few to target yet");
    }
    fclose(f);
}

// the ephemerides, kept for the next run (gps_ephemeris): after a restart a satellite then gives time after its first
// subframe (its time of week, <= 6 s) instead of after subframes 1-3 (18-36 s). Saved when one changes, at most once a
// minute; loaded once the system clock is synchronised (each must be within 4 h of its reference time, and a stale
// file is no use), so not on a boot without network until chrony has the time from somewhere.
static int kg_eph_loaded;
static void kg_eph_save(void)
{
    double now = now_s();
    if (!G.eph_dirty || (G.t_eph_saved > 0 && now - G.t_eph_saved < 60)) return;
    static kgps_eph_t e[33]; int nv = 0;
    memset(e, 0, sizeof e);
    for (int p = 1; p <= 32; p++) if (kgps_eph_valid(&G.eph[p])) { e[p] = G.eph[p]; e[p].valid_sf &= 0xe; nv++; }
    G.eph_dirty = 0; G.t_eph_saved = now;
    if (!nv) return;
    FILE *f = fopen("gps_ephemeris.new", "wb");
    if (!f) return;
    u4_t magic = 0x31485045;                    // 'EPH1'
    int ok = fwrite(&magic, 4, 1, f) == 1 && fwrite(e, sizeof e, 1, f) == 1;
    if (fclose(f) == 0 && ok) rename("gps_ephemeris.new", "gps_ephemeris");
}
static void kg_eph_load(void)
{
    if (kg_eph_loaded) return;
    struct timex tx; memset(&tx, 0, sizeof tx);
    const int st = adjtimex(&tx);
    if (st == TIME_ERROR || (tx.status & STA_UNSYNC)) return;      // (later: the system clock not synchronised yet)
    kg_eph_loaded = 1;
    FILE *f = fopen("gps_ephemeris", "rb");
    if (!f) return;
    u4_t magic = 0; static kgps_eph_t e[33];
    if (fread(&magic, 4, 1, f) == 1 && magic == 0x31485045 && fread(e, sizeof e, 1, f) == 1) {
        struct timespec rt; clock_gettime(CLOCK_REALTIME, &rt);
        int n = 0;
        for (int p = 1; p <= 32; p++) {
            if (!kgps_eph_valid(&e[p]) || kgps_eph_valid(&G.eph[p])) continue;
            if (fabs(kgps_utc(e[p].week, e[p].t_oe, 18) - rt.tv_sec) > 4 * 3600) continue;    // (stale)
            G.eph[p] = e[p]; G.eph[p].valid_sf &= 0xe; G.eph[p].tow = 0; n++;
        }
        printf("GPS: %d ephemerides from the last run (gps_ephemeris)\n", n);
    }
    fclose(f);
}

// every 10 s (I/O thread): all channels tracking (a minute or more) and a poor geometry, PDOP over 6 as predicted for
// them: one of them for a visible satellite (10 deg or higher, not missed in the last 10 min) that brings PDOP under 6
// and at least halves it, at most every 3 minutes. The freed channel searches that one first (kg_target); a miss backs
// it off as usual and the channel takes the best due satellite, which may be the one dropped. Fixes pause meanwhile
// (time goes on from 3 satellites at the known position).
static void kg_swap_check(void)
{
    const double now = now_s();
    if (now - G.t_swap < 180 || !G.ref_src || G.acq_req) return;
    int nalm = 0; for (int p = 1; p <= 32; p++) nalm += G.alm[p].valid;
    if (nalm < 8) return;
    double t = kg_tow_now(), la, lo, al; kgps_llh(G.ref, &la, &lo, &al);
    double sat[KG_CHANS][4];
    for (int i = 0; i < KG_CHANS; i++) {
        const kg_ch_t *c = &G.ch[i];
        if (c->state != 2 || now - c->t_start < 60 || !kg_sat_now(c->prn, t, sat[i])) return;
    }
    double d[5]; const double cur = kgps_dop(KG_CHANS, (const double (*)[4]) sat, G.ref, la, lo, d) ? d[1] : 1e9;
    if (cur <= 6) return;
    int bi = -1, bp = 0; double best = cur;
    for (int p = 1; p <= 32; p++) {
        if (!G.alm[p].valid || G.alm[p].health || G.tracked[p] || now < G.next_try[p]) continue;
        if (G.misses[p] && now - G.next_try[p] < 600) continue;     // (missed lately: blocked or weak here)
        double x[4], az, el; if (!kg_sat_now(p, t, x)) continue;
        kgps_azel(G.ref, la, lo, x, &az, &el);
        if (el < 10) continue;
        for (int i = 0; i < KG_CHANS; i++) {
            double s[KG_CHANS][4]; memcpy(s, sat, sizeof s); memcpy(s[i], x, sizeof x);
            if (kgps_dop(KG_CHANS, (const double (*)[4]) s, G.ref, la, lo, d) && d[1] < best) { best = d[1]; bi = i; bp = p; }
        }
    }
    if (bi < 0 || best >= 6 || best > cur / 2) return;
    char why[80]; snprintf(why, sizeof why, "geometry: PRN %d instead, PDOP %.1f -> %.1f", bp, cur, best);
    G.t_swap = now; G.swap_prn = bp; G.swaps++;
    kg_lost(bi, why);
}

static void kg_search_step(void)            // I/O thread: start a search, or take a finished one
{
    pthread_mutex_lock(&G.mu);
    int busy = G.acq_req, done = G.acq_done;
    pthread_mutex_unlock(&G.mu);
    if (busy) return;
    int confirm_prn = 0;
    if (done) {
        G.acq_done = 0;
        if (!G.acq_confirm) { G.last_snr[G.acq_prn] = G.acq_snr; G.last_dop[G.acq_prn] = (float) (G.acq_dop * KGPS_BIN); }
        // a confirmation that came close (snr >= 10) is tried once more on fresh samples: a 4 ms capture with a data bit
        // edge in it loses much of its gain, and a miss costs minutes of back-off
        const int again = G.acq_confirm && G.acq_snr < KGPS_MIN_SNR && G.acq_snr >= 10 && !G.conf_again
                          && G.ch[G.acq_ch].state == 0 && !G.tracked[G.acq_prn];
        if (!again && (G.acq_snr < KGPS_MIN_SNR || G.acq_confirm)) {    // (a miss: that PRN not again for a while)
            const int p = G.acq_prn;
            if (now_s() - G.t_lost[p] < 600 && G.lost_rssi[p] >= 350)  // (dropped while strong in the last 10 min: it's
                G.next_try[p] = now_s() + 15;                          // there, so every 15 s, not after minutes)
            else { int m = G.misses[p] < 4 ? G.misses[p]++ : 4; G.next_try[p] = now_s() + fmin(300, 60 << m); }
        }
        // CPU budget: the search may use G.duty of a core on average
        G.t_next_search = now_s() + G.acq_cpu_last * (1 / G.duty - 1);
        int hit = G.acq_snr >= KGPS_MIN_SNR && G.ch[G.acq_ch].state == 0 && !G.tracked[G.acq_prn];
        if (again) { confirm_prn = G.acq_prn; G.conf_again = 1; }
        else if (hit && !G.acq_confirm) { confirm_prn = G.acq_prn; G.conf_dop = G.acq_dop; G.conf_snr = G.acq_snr; G.conf_again = 0; }
        else if (hit) {                         // confirmed on fresh samples: start tracking from this capture
            kg_start(G.acq_ch, G.acq_prn, G.acq_t, G.acq_dop, G.acq_shift, G.acq_snr);
            G.sweep_found = 1; G.t_last_acq = now_s(); G.next_try[G.acq_prn] = 0; G.misses[G.acq_prn] = 0;
        } else if (G.acq_confirm) { G.unconfirmed++; printf("GPS: PRN %d not confirmed (snr %.1f, then %.1f)\n", G.acq_prn, G.conf_snr, G.acq_snr); }
    }
    int ch = -1; for (int i = 0; i < KG_CHANS; i++) if (G.ch[i].state == 0) { ch = i; break; }
    if (ch < 0) return;
    int prn = confirm_prn, dlo = -KGPS_DOP_MAX, dhi = KGPS_DOP_MAX;
    if (!prn && now_s() < G.t_next_search) return;          // the CPU budget
    if (!prn) {
        int tp = 0, tl = 0, th = 0, r = kg_target(&tp, &tl, &th);
        // a blind sweep as a safety net: with no almanac/position, or when nothing has been tracked for 5 minutes in
        // targeted mode (wrong almanac, clock or position) - then at most every 10 minutes
        int ntrack = 0; for (int i = 0; i < KG_CHANS; i++) ntrack += G.ch[i].state != 0;
        double now = now_s();
        if (r >= 0 && !G.blind_left && !ntrack && now - G.t_last_acq > 300 && now - G.t_blind > 600 && now - G.t_begin > 300) {
            G.blind_left = 32; G.t_blind = now; printf("GPS: no satellite in 5 min of targeted search: one blind sweep\n");
        }
        if (r == 1 && !G.blind_left) { prn = tp; dlo = tl; dhi = th; G.search_mode = 1; }
        else if (r == 0 && !G.blind_left) { G.search_mode = 2; return; }
        else G.search_mode = 0;
    }
    if (!prn && G.blind_left) G.blind_left--;
    if (!prn && G.search_mode == 0 && now_s() < G.t_sweep_end) return;
    for (int k = 0; k < 32 && !prn; k++) {
        int p = G.next_prn + 1; if (p > 32) p = 1;
        G.next_prn = p;
        if (!G.tracked[p]) prn = p;
        if (p == 32) {                          // a sweep ended
            G.sweeps++;
            if (!G.sweep_found) G.t_sweep_end = now_s() + 20;
            G.sweep_found = 0;
            if (now_s() < G.t_sweep_end) return;
        }
    }
    if (!prn) return;
    // each sample read stops the SPI stream for ~2 ms: only if the FIFO can take that at the stream's rate (else the
    // search waits: the host's data first), and once the stream has caught up from the last one (spi_settle)
    if (!spi_room_for_long()) { G.deferred++; G.t_next_search = now_s() + 5; return; }
    if (!spi_settle(0.25)) { G.deferred++; G.t_next_search = now_s() + 1; return; }
    kg_reset(ch, prn);                          // code generator first: CmdSample resets it in step with the sampler
    spi_set_noduplex(CmdSample, 0, 0);
    double t = now_s();
    sleep_us(5000);                             // the sampler fills 65536 samples in 4 ms
    for (int p = 0; p < 3; p++) {
        if (p && !spi_settle(0.25)) { G.deferred++; G.t_next_search = now_s() + 1; return; }   // (the next search samples afresh)
        spi_get_noduplex(CmdGetGPSSamples, G.acq_bits + p * GPS_SAMPS_B, GPS_SAMPS_B, 0, 0);
    }
    static int dumped;                          // (KGPS_DUMP=file: keep the first capture, to check the transfer path)
    if (!dumped && getenv("KGPS_DUMP")) {
        dumped = 1; FILE *f = fopen(getenv("KGPS_DUMP"), "wb");
        if (f) { fwrite(G.acq_bits, 1, 3 * GPS_SAMPS_B, f); fclose(f); }
    }
    pthread_mutex_lock(&G.mu);
    G.acq_prn = prn; G.acq_ch = ch; G.acq_t = t; G.acq_req = 1; G.acq_confirm = confirm_prn != 0;
    G.acq_dlo = dlo; G.acq_dhi = dhi;
    G.attempts++; G.last_prn = (u4_t) prn;
    pthread_cond_signal(&G.cv);
    pthread_mutex_unlock(&G.mu);
}

// ---- publication (seqlock) and the I/O thread
static void kg_publish(void)
{
    if (!shm) return;
    kshm_gps_t *g = &shm->gps;
    double t = now_s();
    KSHM_STORE(g->seq, g->seq + 1);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    g->valid = 1; g->updated = t;
    int ntrack = 0; for (int i = 0; i < KG_CHANS; i++) if (G.ch[i].state == 2) ntrack++;
    int fix = G.have_pos && t - G.t_fix < 30;
    g->fix_state = fix ? 3 : ntrack ? 2 : 1;
    g->fixes = G.fixes;
    g->last_fix_age_s = G.fixes ? t - G.t_fix : -1;
    int leap = G.utc.have_utc ? G.utc.dtls : 18;
    int have_time = G.time_src && t - G.time_mono < 120;
    g->utc = have_time ? kgps_utc(G.time_week, G.time_rx, leap) + (t - G.time_mono) : 0;
    g->pad = have_time ? (u4_t) G.time_src : 0;  // time source: 0 none, 1 coarse (+-10 ms), 2 one-satellite + known position, 3 fix
    g->nsats = 0; g->nused = (u4_t) G.nused;
    for (int i = 0; i < KG_CHANS; i++) {
        kg_ch_t *c = &G.ch[i];
        if (c->state == 0) continue;
        kshm_sat_t *s = &g->sats[g->nsats++];
        s->prn = (uint16_t) c->prn; s->used = (uint8_t) c->used;
        float cn0 = c->cn0_acq;
        if (c->pwr_ref > 0 && kg_power(c) > 0) cn0 += 10 * log10f(kg_power(c) / c->pwr_ref);
        s->cn0 = (uint8_t) fmaxf(0, fminf(99, cn0 + 0.5f));
        s->az = (int16_t) lrintf(c->az); s->el = (int16_t) lrintf(c->el);
    }
    g->lat = G.lat; g->lon = G.lon; g->alt = G.alt;
    g->adc_clock_hz = G.adc_mma; g->adc_corr_ppm = G.adc_mma > 0 ? (G.adc_mma / ADC_CLOCK_NOM - 1) * 1e6 : 0;
    g->map_ticks = G.time_ticks; g->map_gps_secs = G.time_rx;
    g->ref_src = (u4_t) G.ref_src; g->survey_n = G.sv_n; g->geoid_m = G.geoid; g->antenna_agl_m = G.ant_agl;
    if (G.ref_src) kgps_llh(G.ref, &g->ref_lat, &g->ref_lon, &g->ref_alt); else g->ref_lat = g->ref_lon = g->ref_alt = 0;
    if (G.sv_n) { double m[3] = { G.sv_sum[0] / G.sv_n, G.sv_sum[1] / G.sv_n, G.sv_sum[2] / G.sv_n }; kgps_llh(m, &g->survey_lat, &g->survey_lon, &g->survey_alt); }
    g->last_solution_s = G.fixes ? (u4_t) fmin(254, t - G.t_fix) : 255;
    // details
    g->nchans = KG_CHANS;
    int free_ch = 0; for (int i = 0; i < KG_CHANS; i++) if (G.ch[i].state == 0) free_ch = 1;
    pthread_mutex_lock(&G.mu); int running = G.acq_req; double cpu_tot = G.acq_cpu_s; pthread_mutex_unlock(&G.mu);
    // 1 searching (blind), 2 waiting (CPU budget), 3 pause after a blind sweep, 4 channels full, 5 searching
    // (targeted: almanac), 6 idle (every visible satellite tracked or tried in the last minute)
    g->search_state = !free_ch ? 4 : G.search_mode == 2 ? 6 : running ? (G.search_mode == 1 ? 5 : 1)
                    : t < G.t_next_search ? 2 : G.search_mode == 0 && t < G.t_sweep_end ? 3 : G.search_mode == 1 ? 5 : 1;
    g->search_wait_s = (float) fmax(0, fmax(G.t_sweep_end, G.t_next_search) - t);
    g->search_prn = G.last_prn; g->sweeps = G.sweeps; g->attempts = G.attempts; g->unconfirmed = G.unconfirmed;
    if (G.t_cpu_pub > 0 && t > G.t_cpu_pub) {  // (acq_cpu_s is reset by the minute log: use the delta when it grew)
        double d = cpu_tot >= G.cpu_pub ? cpu_tot - G.cpu_pub : cpu_tot;
        G.cpu_pct = 0.8f * G.cpu_pct + 0.2f * (float) (100 * d / (t - G.t_cpu_pub));
    }
    G.cpu_pub = cpu_tot; G.t_cpu_pub = t; g->search_cpu_pct = G.cpu_pct;
    for (int p = 0; p < 33; p++) { g->last_snr[p] = G.last_snr[p]; g->last_dop_hz[p] = G.last_dop[p]; }
    g->ecpu_clock_hz = G.ecpu_hz; g->ecpu_err_ppm = (float) kgps_ecpu_err;
    g->tcxo_src = (u4_t) G.have_tcxo; g->tcxo_ppm = G.have_tcxo ? (float) (-G.tcxo_hz / KGPS_L1 * 1e6) : 0;
    g->tow = G.time_rx; g->week = G.time_src ? (u4_t) (G.time_week + 2048) : 0;
    g->leap_s = (u4_t) leap; g->have_leap = (u4_t) G.utc.have_utc; g->corrections = (u4_t) G.corrections;
    g->gdop = (float) G.dop[0]; g->pdop = (float) G.dop[1]; g->hdop = (float) G.dop[2]; g->vdop = (float) G.dop[3]; g->tdop = (float) G.dop[4];
    g->uptime_s = (float) (t - G.t_begin); g->ttff_s = G.t_first_fix > 0 ? (float) (G.t_first_fix - G.t_begin) : -1;
    int nf = 0; for (int i = 0; i < 64 && i < G.fix_times_n; i++) if (t - G.fix_times[i] < 60) nf++;
    g->fixes_per_min = (float) nf;
    g->adc_last_hz = G.adc_last;
    g->hist_n = G.hist_n; g->hist_wr = G.hist_wr;
    memcpy(g->hist_lat, G.hist_lat, sizeof g->hist_lat); memcpy(g->hist_lon, G.hist_lon, sizeof g->hist_lon); memcpy(g->hist_alt, G.hist_alt, sizeof g->hist_alt);
    for (int i = 0; i < (int) KSHM_GPS_CHANS; i++) {
        memset(&g->ch[i], 0, sizeof g->ch[i]);
        if (i >= KG_CHANS) continue;
        kg_ch_t *c = &G.ch[i];
        g->ch[i].state = (uint8_t) c->state;
        if (c->state == 0) continue;
        const kgps_eph_t *E = &G.eph[c->prn];
        g->ch[i].prn = (uint16_t) c->prn; g->ch[i].used = (uint8_t) c->used;
        g->ch[i].sub_seen = (uint8_t) c->sub_seen; g->ch[i].eph_ok = (uint8_t) kgps_eph_valid(E); g->ch[i].alert = (uint8_t) c->alert;
        g->ch[i].gain_step = (uint8_t) -c->gain_adj;
        g->ch[i].snr_acq = c->acq_snr; g->ch[i].rssi = sqrtf(kg_power(c));
        float cn0 = c->cn0_acq; if (c->pwr_ref > 0 && kg_power(c) > 0) cn0 += 10 * log10f(kg_power(c) / c->pwr_ref);
        g->ch[i].cn0 = cn0;
        g->ch[i].lo_dop_hz = (float) (kg_freq(c->ul.lo_freq) - KGPS_FC); g->ch[i].ca_dop_hz = (float) (kg_freq(c->ul.ca_freq) - KGPS_CPS);
        g->ch[i].t_track_s = (float) (t - c->t_start); g->ch[i].data_age_s = c->t_data > 0 ? (float) (t - c->t_data) : -1;
        g->ch[i].eph_age_h = kgps_eph_valid(E) && G.fixes ? (float) (kgps_dt(G.t_rx, E->t_oe) / 3600) : 0;
        g->ch[i].frames = (u4_t) c->frames; g->ch[i].parity_errs = (u4_t) c->parity_errs;
        g->ch[i].unlocked = c->ul.ca_unlocked; g->ch[i].glitches = c->ul.nav_glitch;
        g->ch[i].az = (int16_t) lrintf(c->az); g->ch[i].el = (int16_t) lrintf(c->el);
    }
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    KSHM_STORE(g->seq, g->seq + 1);
}

// the ADC tick -> UTC map for sample timestamps (kshm_time_t): after each clock snapshot, from the GPS time solved at
// it (src 2: one satellite + known position, or a fix) or else the system clock read around it (src 1)
static void kg_time_post(const u2_t *clocks)
{
    if (!shm) return;
    uint64_t tk = ((uint64_t) clocks[0] << 32) | ((uint64_t) clocks[1] << 16) | clocks[2];
    int leap = G.utc.have_utc ? G.utc.dtls : 18, gps = G.time_src >= 2 && G.time_ticks == tk;
    kshm_time_t *m = &shm->time;
    KSHM_STORE(m->seq, m->seq + 1);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    m->src = gps ? 2u : 1u; m->map_ticks = tk & 0xffffffffffffull;
    m->map_utc = gps ? kgps_utc(G.time_week, G.time_rx, leap) : kg_rt_snap.tv_sec + kg_rt_snap.tv_nsec * 1e-9;
    m->adc_hz = G.adc_mma > 0 ? G.adc_mma : adc_clock_hz(); m->updated = now_s();
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    KSHM_STORE(m->seq, m->seq + 1);
}

static void *kg_io_thread(void *arg)
{
    (void) arg;
    pthread_setname_np(pthread_self(), "kb-gps-io");
    ko_thread_normal();                                         // (not the drain loop's real-time priority)
    double t_solve = now_s(), t_pub = 0, t_log = now_s(), t_iq = now_s(), t_swc = now_s();
    int phase = 0, iq_ch = KG_CHANS - 1;
    u2_t slip0[KG_CHANS] = { 0 }, clocks[3 + 1 + 4 * KG_CHANS];
    static kg_ch_t snap[KG_CHANS];
    for (;;) {
        double t0 = now_s();
        kg_iq_poll();
        for (int ch = 0; ch < KG_CHANS; ch++) {
            kg_ch_t *c = &G.ch[ch];
            if (c->state == 1) {                    // pull-in: the carrier from the I/Q (kg_iq_poll moves it on to tracking)
                const double age = t0 - c->t_start;
                if (age >= 2 && age < 2.25) { kg_upload(ch); kg_trace(ch, "2 s"); }
                if (age >= 5) {                     // (not settled by 5 s: tracking anyway, re-locks follow; no I/Q
                    if (!c->fll_n) { kg_fll(ch); kg_trace(ch, "5 s (after FLL)"); }     // correction: kiwid's FLL)
                    kg_begin_track(ch);
                } else if (age >= 0.5 && G.iq_broken < 3) kg_iq_ask(ch, 1);
            } else if (c->state == 2) kg_track(ch);
        }
        kg_search_step();
        if (t0 - t_swc >= 10) { t_swc = t0; kg_swap_check(); }
        if (phase == 0 && t0 - t_solve >= 0.5) {
            spi_get_noduplex(CmdGetGlitches, slip0, KG_CHANS * 2, 0, 0); phase = 1; t_solve = t0;
        } else if (phase == 1 && t0 - t_solve >= 0.5) {
            struct timespec r0, r1; double ts0 = now_s(); clock_gettime(CLOCK_REALTIME, &r0);
            spi_get_noduplex(CmdGetClocks, clocks, (int) sizeof clocks, 0, 0);
            clock_gettime(CLOCK_REALTIME, &r1); kg_snap_rtt = now_s() - ts0; kg_t_snap = ts0 + kg_snap_rtt / 2;
            long long mid = ((long long) r0.tv_sec * 1000000000LL + r0.tv_nsec + (long long) r1.tv_sec * 1000000000LL + r1.tv_nsec) / 2;
            kg_rt_snap.tv_sec = (time_t) (mid / 1000000000LL); kg_rt_snap.tv_nsec = (long) (mid % 1000000000LL);
            memcpy(snap, G.ch, sizeof snap); memcpy(kg_seph, G.eph, sizeof kg_seph);   // (no command between: an atomic view)
            phase = 2; t_solve = t0;
        } else if (phase == 2 && t0 - t_solve >= 0.5) {
            kg_solve(clocks, snap, slip0); kg_time_post(clocks); kg_tcxo_update(snap); kg_alm_save(); kg_eph_save(); kg_eph_load();
            phase = 0; t_solve = t0;
        }
        if (t0 - t_pub >= 1) { t_pub = t0; kg_publish(); }
        if (kg_debug && t0 - t_iq >= 15) {        // (gps_debug: one tracked channel's I/Q, in turn, when the logger is free)
            for (int k = 1; k <= KG_CHANS; k++) { int ch = (iq_ch + k) % KG_CHANS;
                if (G.ch[ch].state == 2) { if (kg_iq_ask(ch, 0)) { iq_ch = ch; t_iq = t0; } break; } }
        }
        if (t0 - t_log >= 60) {
            t_log = t0;
            int nt = 0; for (int i = 0; i < KG_CHANS; i++) nt += G.ch[i].state == 2;
            printf("GPS: tracking %d, fixes %u%s, search CPU %.1f s/min", nt, G.fixes, G.have_pos ? "" : " (no position)", G.acq_cpu_s);
            if (G.adc_mma > 0) printf(", ADC clock %.3f Hz (%+.3f ppm)", G.adc_mma, (G.adc_mma / ADC_CLOCK_NOM - 1) * 1e6);
            if (G.deferred) printf(", %u searches put off (SPI too busy for GPS sample reads: %.1f Mbit/s, a read stops it %.1f ms)",
                                   G.deferred, ko_rate(0, -1) / 1e6, mb_stall_s * 1e3);
            else if (spi_xfer_hook) printf(", sample reads stop SPI %.1f ms", mb_stall_s * 1e3);
            printf("\n"); G.acq_cpu_s = 0; G.deferred = 0;
            if (kg_debug && kg_post_n) {
                const double m = kg_post_s / kg_post_n;
                printf("GPS dbg: time posted %u x in 60 s (%u not: slow snapshot), GPS - system clock: mean %+.1f us, sd %.1f us, largest %+.1f us (time src %d)\n",
                       kg_post_n, kg_post_skip, m * 1e6, sqrt(fmax(0, kg_post_s2 / kg_post_n - m * m)) * 1e6, kg_post_max * 1e6, G.time_src);
            }
            if (kg_debug && kg_cons_n)
                printf("GPS dbg: time against the last one + ADC ticks: %u, rms %.2f us, largest %+.2f us\n", kg_cons_n,
                       sqrt(kg_cons_s2 / kg_cons_n) * 1e6, kg_cons_max * 1e6);
            kg_post_n = kg_post_skip = 0; kg_post_s = kg_post_s2 = kg_post_max = 0; kg_cons_n = 0; kg_cons_s2 = kg_cons_max = 0;
        }
        double dt = KG_POLL_S - (now_s() - t0);
        if (dt > 0) sleep_us((unsigned) (dt * 1e6));
    }
    return NULL;
}

// the ADC clock the last run measured: tuned with until GPS measures it again (not with an external clock GPS
// doesn't correct, whose own frequency is ext_clock_hz)
static void kg_clock_load(void)
{
    if ((!ext_clock || ext_clock_gps) && kg_adc_manual == 0) {
        FILE *f = fopen("gps_adc_clock", "r"); double v;
        if (f) {
            if (fscanf(f, "%lf", &v) == 1 && fabs(v / ADC_CLOCK_NOM - 1) < 50e-6) {
                pthread_mutex_lock(&G.mu); kg_adc_applied = v; pthread_mutex_unlock(&G.mu);
                kg_adc_saved = v; kg_adc_src = 1; G.freq_dirty = 1;
                printf("GPS: ADC clock %.3f Hz (%+.3f ppm) from the last run, until measured again\n", v, (v / ADC_CLOCK_NOM - 1) * 1e6);
            }
            fclose(f);
        }
    }
}

// start GPS (wb2, before the PRU owns McSPI: the clock switch uses plain eCPU commands)
static void gps_start(void)
{
    if (KO_W8) { w8_time_start(); return; }     // (its GPS receiver is a module of its own: gpsd's)
    const char *e = getenv("KB_GPS");          // [kbridge] gps = on (default) | off
    int off = e && (!strcmp(e, "0") || !strcmp(e, "off") || !strcmp(e, "no"));
    if (off && !ext_clock) { printf("GPS: off\n"); return; }
    // (the external ADC clock needs the eCPU on the GPS TCXO first, as kiwid does: before that it runs on ADC/4)
    G.ecpu_hz = gps_clock_on(1);
    if (ext_clock) {
        if (!G.ecpu_hz) printf("ADC clock: the eCPU is not on the GPS TCXO, so staying on the internal oscillator\n");
        else {
            ctrl_keep |= 0x0100;                    // CTRL_OSC_DIS: the on-board oscillator off, the external input on
            ctrl_clr_set(0, 0x0100);
            printf("ADC clock: external, %.0f Hz nominal (GPS %s it)\n", adc_nom, ext_clock_gps ? "corrects" : "only measures");
        }
    }
    if (off) { printf("GPS: off\n"); return; }
    if (!G.ecpu_hz) { printf("GPS: the eCPU is not on the GPS TCXO; GPS off\n"); return; }
    G.t_begin = now_s();
    G.iq_ch = -1;
    kg_debug = kg_on(getenv("KB_GPS_DEBUG"));
    kg_alm_load();
    {   FILE *f = fopen("gps_tcxo", "r"); double v;
        if (f) { if (fscanf(f, "%lf", &v) == 1 && fabs(v) < 5000) { G.tcxo_hz = G.tcxo_saved = v; G.have_tcxo = 1;
                     printf("GPS: TCXO offset %+.0f Hz from the last run\n", v); } fclose(f); } }
    kg_clock_load();
    // [kbridge] gps_location = lat, lon[, ground elevation m above sea level]; gps_antenna_height = m above the ground
    const char *loc = getenv("KB_GPS_LOCATION"), *agl = getenv("KB_GPS_ANT_AGL");
    int nl = loc ? sscanf(loc, "%lf , %lf , %lf", &G.cfg_lat, &G.cfg_lon, &G.cfg_ground) : 0;
    G.cfg_have = nl >= 2; G.cfg_have_ground = nl >= 3;
    G.ant_agl = agl && *agl ? atof(agl) : 10;
    if (G.cfg_have) G.geoid = kgeoid_n(G.cfg_lat, G.cfg_lon);
    kg_survey_load();
    kg_ref_select(1);
    // [kbridge] gps_search_cpu (%): 10 % of the Beagle's one core; on a multi-core board (the FlyDog's Pi) the search may
    // use a whole core (still SCHED_IDLE, and kept off the SPI reader's core): it finds satellites sooner, and the fix
    // needs 4 at once
    G.duty = getenv("KB_GPS_SEARCH") ? atof(getenv("KB_GPS_SEARCH")) / 100 : plat.ncpu > 1 ? 1.0 : 0.10;
    if (G.duty < 0.01) G.duty = 0.01;
    if (G.duty > 1) G.duty = 1;
    printf("GPS: the satellite search may use %.0f %% of a core (gps_search_cpu)\n", G.duty * 100);
    spi_set_noduplex(CmdSetChans, KG_CHANS - 1, 0);
    spi_set_noduplex(CmdSetMask, 0, 0);
    G.on = 1;
}

// then, once the stream is set up: the threads (eCPU commands from now on go through the PRU mailbox, if any)
static void gps_run(void)
{
    if (!G.on) return;
    // (a board without PRUs, soft.on: eCPU commands go straight to spidev0.0, beside kbridge's stream reader)
    if (pctl && !spi_xfer_hook && !soft.on) { printf("GPS: needs the PRU mailbox (KB_NOMB set); GPS off\n"); return; }
    if (pctl && !pctl->ring_addr && !soft.on) { printf("GPS: needs the DDR ring (ddr = on) for its long eCPU transfers; GPS off\n"); return; }
    if (pctl && !soft.on) {                                 // (check the mailbox reads: the status word is 0x3c00 on stream v20)
        u2_t st = 0; spi_get_noduplex(CmdGetStatus, &st, 2, 0, 0);
        u2_t cpu[4] = { 0 }; spi_get_noduplex(CmdGetCPUCtr, cpu, 8, 0, 0);
        printf("GPS: mailbox check: status 0x%04x, kernel CH0CONF 0x%08x, cpu ctr %04x %04x %04x %04x\n", st, pctl->ch0conf,
               cpu[0], cpu[1], cpu[2], cpu[3]);
    }
    pthread_cond_init(&G.cv, NULL);
    pthread_t a, b;
    pthread_create(&a, NULL, kg_acq_thread, NULL);
    pthread_create(&b, NULL, kg_io_thread, NULL);
    printf("GPS: %d channels, searching\n", KG_CHANS);
}

// drain loop: after a new ADC clock measurement, re-tune the NCOs of the active DDCs with it
static void gps_tick(void)
{
    if (!G.freq_dirty) return;
    G.freq_dirty = 0;
    for (int d = 0; d < ko_nddc; d++) if (kddc[d].active) set_rx_freq(d, kddc[d].khz * 1e3);
}
