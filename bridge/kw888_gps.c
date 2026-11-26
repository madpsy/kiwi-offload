// SPDX-License-Identifier: GPL-3.0-or-later
// kw888_gps.c (included by kbridge.c): the Web-888's GPS and time. Its GPS is a receiver module of its own: NMEA on the
// processor's UART 1 (/dev/ttyPS1, 9600 baud), read here directly (no gpsd), and one pulse a second to an FPGA pin, where
// the gateware notes the ADC tick of each edge (W8S_PPSL/H). From the two: the ADC tick -> UTC map (time source 2, "gps"),
// the ADC clock's true rate (the tuning's), chrony's feed and the GPS panel. Without a fix the map comes from the system
// clock (source 1), as on the other boards.
//
// The pulses: a straight line through the last W8G_N of them (tick against second) gives the clock and the smoothed tick
// of the newest second; a pulse more than a few microseconds off the line is left out, three in a row start it again.
// Which second a pulse is: the first sentence of each burst (GGA) carries the time of the pulse before it. The whole
// burst takes most of a second at 9600 baud, so the later sentences (RMC: the date) only give the date. Three bursts must
// agree. The map holds for W8G_HOLD s without pulses (the oscillator drifts < 0.1 us/s once measured).
//
// Left as it starts, the module says more than the line carries when many satellites are in view: its sentences queue up (5 s
// late, seen) and without a pause between bytes a port opened in the middle never finds where one begins. So it is asked
// for less (W8G_ASK, not saved in the module), again whenever the line has had no pause for 10 s, and only a sentence
// after a pause (nothing was waiting before it) says which second it is.
#include <termios.h>
#include <sys/ioctl.h>
#define W8G_N    64
#define W8G_HOLD 120
#define W8G_PAUSE 0.1       // s: longer than the UART's own steps (up to 56 bytes at a time: 58 ms)
#define W8G_ASK  "$PCAS03,1,0,1,3,1,0,0,5,0,0,,,0,0*05\r\n"     // GGA, GSA and RMC each second, GSV every 3 s, the antenna every 5
typedef struct { uint8_t sys, used; uint16_t id; int16_t cn0, az, el; } w8g_sat_t;    // sys: 1 GPS, 2 GLONASS, 3 Galileo, 4 BeiDou
static struct {
    int fd; char line[128]; int ll;
    // pulses
    uint32_t cnt; uint64_t last, t0; int64_t sec; int n, w, bad; double tk[W8G_N], s[W8G_N];
    double fit_tk, rms, t_pulse; uint32_t pulses, rejects;
    // which second (UTC of sec 0 of the line)
    int64_t utc0, cand; int agree, named;
    // the sentences
    double t_line, t_rmc, t_fix, day; int q, nused, mode, begun;
    double lat, lon, alt, geoid; float hdop, pdop, vdop;
    w8g_sat_t sat[48], show[48]; int ns, nshow; struct { uint8_t sys; uint16_t id; } use[48]; int nuse;
    char ant[24]; double t_byte, t_pause, t_ask, t_gsv; int fresh; double age_lo, age_hi; unsigned ages, late;      // the time sentence: seconds after its pulse; how often it fell behind
} W = { .fd = -1 };

static void w8g_reset(void) { W.n = W.w = W.bad = 0; W.named = W.agree = 0; W.sec = 0; }

static void w8g_pulse(void)                                 // a new edge? onto the line
{
    uint32_t c; uint64_t p;
    do { c = w8.sts[W8S_PPSN]; p = w8_pair(W8S_PPSL); } while (c != w8.sts[W8S_PPSN]);
    if (c == W.cnt) return;
    const int first = W.cnt == 0 && W.pulses == 0;
    W.cnt = c;
    if (first) return;                                      // (counted before we came: how long ago is not known)
    const double adc = G.adc_mma > 0 ? G.adc_mma : adc_clock_hz();
    if (W.n) {
        const double d = (double) ((p - W.last) & 0xffffffffffffull); const int64_t k = llround(d / adc);
        // (the clock: 100 ppm off at most until measured, then 1 ppm; the pulse itself: a microsecond)
        const double tol = adc * ((double) (k < 1 ? 1 : k) * (G.corrections ? 1e-6 : 100e-6) + 1e-6);
        if (k < 1 || k > 600 || fabs(d - (double) k * adc) > tol) { W.rejects++; if (++W.bad < 3) return; w8g_reset(); G.corrections = 0; }
        else { W.sec += k; G.adc_last = d / (double) k; }
    }
    W.bad = 0;
    if (!W.n) W.t0 = p;
    W.last = p; W.pulses++; W.t_pulse = now_s();
    W.tk[W.w] = (double) ((p - W.t0) & 0xffffffffffffull); W.s[W.w] = (double) W.sec;
    W.w = (W.w + 1) % W8G_N; if (W.n < W8G_N) W.n++;
    double ms = 0, mt = 0, ss = 0, st = 0;
    for (int i = 0; i < W.n; i++) { ms += W.s[i]; mt += W.tk[i]; }
    ms /= W.n; mt /= W.n;
    for (int i = 0; i < W.n; i++) { ss += (W.s[i] - ms) * (W.s[i] - ms); st += (W.s[i] - ms) * (W.tk[i] - mt); }
    if (W.n < 8 || ss <= 0) { W.fit_tk = W.tk[(W.w + W8G_N - 1) % W8G_N]; return; }
    const double b = st / ss; double e2 = 0;
    for (int i = 0; i < W.n; i++) { const double e = W.tk[i] - mt - b * (W.s[i] - ms); e2 += e * e; }
    W.rms = sqrt(e2 / W.n) / b; W.fit_tk = mt + b * ((double) W.sec - ms);
    G.adc_mma = b; G.corrections++;
    kg_clock_apply();
    if (G.corrections >= 16) w8_clk_trim((b / ADC_CLOCK_NOM - 1) * 1e6);
}

static int w8g_split(char *s, char **f, int max) { int n = 0; f[n++] = s; for (; *s; s++) if (*s == ',') { *s = 0; if (n < max) f[n++] = s + 1; } return n; }
static double w8g_deg(const char *v, const char *h)         // ddmm.mmmm
{
    const double x = atof(v), d = floor(x / 100), r = d + (x - 100 * d) / 60;
    return *h == 'S' || *h == 'W' ? -r : r;
}
static double w8g_sod(const char *v) { const double x = atof(v), h = floor(x / 1e4), m = floor((x - h * 1e4) / 100); return strlen(v) < 6 ? -1 : h * 3600 + m * 60 + x - h * 1e4 - m * 100; }
static int w8g_sys(char c) { return c == 'P' ? 1 : c == 'L' ? 2 : c == 'A' ? 3 : c == 'B' || c == 'D' ? 4 : 0; }

static void w8g_nmea(char *s)
{
    char *star = strrchr(s, '*'); unsigned ck = 0;
    if (*s != '$' || !star || strlen(s) < 10) return;
    for (char *p = s + 1; p < star; p++) ck ^= (unsigned char) *p;
    if (strtoul(star + 1, NULL, 16) != ck) return;
    *star = 0;
    const double t = now_s(); W.t_line = t;
    char *f[24] = { 0 }; const int n = w8g_split(s, f, 24); const char *ty = f[0] + 3;
    if (!strcmp(ty, "GGA") && n >= 12) {                    // the burst's first: the last burst's satellites are complete
        for (int i = 0; i < W.ns; i++) for (int k = 0; k < W.nuse; k++) if (W.use[k].sys == W.sat[i].sys && W.use[k].id == W.sat[i].id) W.sat[i].used = 1;
        if (W.ns || t - W.t_gsv > 10) { memcpy(W.show, W.sat, sizeof W.show); W.nshow = W.ns; }     // (not in every burst)
        W.ns = W.nuse = 0;
        W.q = atoi(f[6]); W.nused = atoi(f[7]);
        const double sod = w8g_sod(f[1]);
        if (W.q > 0 && *f[2] && *f[4]) {
            W.lat = w8g_deg(f[2], f[3]); W.lon = w8g_deg(f[4], f[5]); W.hdop = (float) atof(f[8]);
            W.geoid = atof(f[11]); W.alt = atof(f[9]) + W.geoid;            // (above the ellipsoid, as the Kiwi's)
            W.t_fix = t; if (!G.fixes++) G.t_first_fix = t;
            if (G.fixes % 10 == 1) { G.hist_lat[G.hist_wr] = W.lat; G.hist_lon[G.hist_wr] = W.lon; G.hist_alt[G.hist_wr] = (float) W.alt;
                G.hist_wr = (G.hist_wr + 1) % KSHM_GPS_HIST; if (G.hist_n < KSHM_GPS_HIST) G.hist_n++; }
        }
        if (W.q <= 0 || sod < 0 || fabs(sod - round(sod)) > 1e-3 || W.day <= 0 || t - W.t_rmc > 5 || W.n < 3) return;
        // the date is the last burst's: past midnight GGA is a day on
        double utc = W.day + round(sod); const double ref = G.time_rx + (t - W.t_rmc);
        if (utc - ref < -43200) utc += 86400; else if (utc - ref > 43200) utc -= 86400;
        w8g_pulse();
        const double age = (double) ((w8_pair(W8S_TICKL) - W.last) & 0xffffffffffffull) / adc_clock_hz();
        if (age < 0.02 || age > 0.9) return;                // (too close to a pulse to say which one it belongs to)
        if (!W.fresh) { W.agree = 0; return; }              // (it may have waited in the module)
        const int64_t u0 = (int64_t) utc - W.sec;
        if (age < W.age_lo || !W.ages) W.age_lo = age;
        if (age > W.age_hi || !W.ages) W.age_hi = age;
        W.ages++;
        if (u0 == W.cand) W.agree++; else { W.cand = u0; W.agree = 1; }
        // With many satellites in view the sentences take more than a second at 9600 baud and fall behind, past the next
        // pulse: a label can be too old, never too new. So a newer one is taken and an older one isn't, but in the hour
        // after a month's end: a leap second does that
        const time_t dt = (time_t) utc; struct tm tm; gmtime_r(&dt, &tm);
        if (W.named && u0 < W.utc0 && !(tm.tm_mday == 1 && tm.tm_hour == 0)) { W.late++; return; }
        if (W.agree >= 3 && (!W.named || W.cand != W.utc0)) {
            if (W.named) printf("GPS: the second changed by %+lld s\n", (long long) (W.cand - W.utc0));
            W.utc0 = W.cand; W.named = 1;
        }
    } else if (!strcmp(ty, "RMC") && n >= 10) {
        const double sod = w8g_sod(f[1]); int d = atoi(f[9]);
        if (f[2][0] != 'A' || sod < 0 || strlen(f[9]) != 6) return;
        struct tm tm = { .tm_mday = d / 10000, .tm_mon = d / 100 % 100 - 1, .tm_year = 100 + d % 100 };
        W.day = (double) timegm(&tm); W.t_rmc = t; G.time_rx = W.day + sod;
    } else if (!strcmp(ty, "GSA") && n >= 18) {
        W.mode = atoi(f[2]); W.pdop = (float) atof(f[15]); W.vdop = (float) atof(f[17]);
        const int sys = n >= 19 ? atoi(f[18]) : w8g_sys(f[0][2]);
        for (int i = 3; i < 15; i++) if (*f[i] && W.nuse < 48) { W.use[W.nuse].sys = (uint8_t) sys; W.use[W.nuse++].id = (uint16_t) atoi(f[i]); }
    } else if (!strcmp(ty, "GSV")) {
        W.t_gsv = t;
        for (int i = 4; i + 3 < n && W.ns < 48; i += 4) if (*f[i])
            W.sat[W.ns++] = (w8g_sat_t) { .sys = (uint8_t) w8g_sys(f[0][2]), .id = (uint16_t) atoi(f[i]), .el = (int16_t) atoi(f[i + 1]),
                                          .az = (int16_t) atoi(f[i + 2]), .cn0 = (int16_t) atoi(f[i + 3]) };
    } else if (!strcmp(ty, "TXT") && n >= 5 && !strncmp(f[4], "ANTENNA ", 8) && strcmp(W.ant, f[4] + 8)) {
        snprintf(W.ant, sizeof W.ant, "%s", f[4] + 8);
        printf("GPS: antenna %s\n", W.ant);                 // OK, OPEN (none, or a passive one) or SHORT
    }
}

static void w8g_open(void)
{
    static double t_try; static int said;
    if (W.fd >= 0 || (t_try > 0 && now_s() - t_try < 10)) return;
    t_try = now_s();
    const char *p = getenv("KB_GPS_PORT"); if (!p || !*p) p = "/dev/ttyPS1";
    int fd = open(p, O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC); struct termios c;
    if (fd < 0 || tcgetattr(fd, &c) != 0 || ioctl(fd, TIOCEXCL) != 0) {
        if (!said++) printf("GPS: %s: %s%s\n", p, strerror(errno), errno == EBUSY ? " (another program, such as gpsd, has it)" : "");
        if (fd >= 0) close(fd);
        return;
    }
    cfmakeraw(&c); c.c_cflag |= CLOCAL | CREAD; c.c_cc[VMIN] = c.c_cc[VTIME] = 0; cfsetspeed(&c, B9600);
    tcsetattr(fd, TCSANOW, &c); tcflush(fd, TCIFLUSH);
    W.fd = fd; W.ll = W.fresh = 0; W.t_line = W.t_byte = now_s(); W.t_pause = W.t_ask = 0; said = 0;
    printf("GPS: the receiver on %s\n", p);
}
static void w8g_read(void)
{
    char b[512]; ssize_t n;
    const double t = now_s();
    if (t - W.t_pause > 10 && t - W.t_ask > 10) { W.t_ask = t; if (write(W.fd, W8G_ASK, sizeof W8G_ASK - 1) < 0) {} }
    int paused = 0;
    while ((n = read(W.fd, b, sizeof b)) > 0) {
        if (t - W.t_byte > W8G_PAUSE) { W.t_pause = t; paused = 1; }
        W.t_byte = t;
        for (ssize_t i = 0; i < n; i++) {
            if (b[i] == '$') { W.fresh = paused; paused = 0; }      // (the first sentence after the pause)
            if (b[i] == '\n' || b[i] == '\r') { W.line[W.ll] = 0; if (W.ll) w8g_nmea(W.line); W.ll = 0; }
            else if (b[i] == '$') { W.line[0] = '$'; W.ll = 1; }
            else if (W.ll && W.ll < (int) sizeof W.line - 1) W.line[W.ll++] = b[i];
        }
    }
}

static int w8g_cmp(const void *a, const void *b) { const w8g_sat_t *x = a, *y = b; return x->used != y->used ? y->used - x->used : y->cn0 - x->cn0; }
static void w8g_publish(double t, int gps, double utc)
{
    kshm_gps_t *g = &shm->gps; w8g_sat_t s[48]; const int n = W.nshow; memcpy(s, W.show, sizeof s); qsort(s, (size_t) n, sizeof *s, w8g_cmp);
    const int fix = G.fixes && t - W.t_fix < 5; int heard = 0; for (int i = 0; i < n; i++) heard += s[i].cn0 > 0;
    KSHM_STORE(g->seq, g->seq + 1); __atomic_thread_fence(__ATOMIC_SEQ_CST);
    g->valid = W.fd >= 0 && t - W.t_line < 10; g->updated = t;
    g->fix_state = fix ? 3 : heard ? 2 : 1; g->fixes = G.fixes; g->last_fix_age_s = G.fixes ? t - W.t_fix : -1;
    g->utc = gps ? utc : 0; g->pad = gps ? 3 : 0; g->nused = fix ? (uint32_t) W.nused : 0;
    g->lat = W.lat; g->lon = W.lon; g->alt = W.alt; g->geoid_m = W.geoid;
    g->adc_clock_hz = G.adc_mma; g->adc_corr_ppm = G.adc_mma > 0 ? (G.adc_mma / ADC_CLOCK_NOM - 1) * 1e6 : 0;
    g->adc_last_hz = G.adc_last; g->corrections = (uint32_t) G.corrections;
    g->last_solution_s = G.fixes ? (uint32_t) fmin(254, t - W.t_fix) : 255;
    g->leap_s = 18; g->have_leap = 0;
    if (gps) { const double gt = utc - 315964800.0 + g->leap_s; g->week = (uint32_t) (gt / 604800); g->tow = gt - g->week * 604800.0; }
    g->map_ticks = (W.t0 + (uint64_t) llround(W.fit_tk)) & 0xffffffffffffull; g->map_gps_secs = g->tow;
    g->pdop = W.pdop; g->hdop = W.hdop; g->vdop = W.vdop; g->gdop = g->tdop = 0;
    g->uptime_s = (float) (t - G.t_begin); g->ttff_s = G.t_first_fix > 0 ? (float) (G.t_first_fix - G.t_begin) : -1; g->fixes_per_min = fix ? 60 : 0;
    g->hist_n = G.hist_n; g->hist_wr = G.hist_wr;
    memcpy(g->hist_lat, G.hist_lat, sizeof g->hist_lat); memcpy(g->hist_lon, G.hist_lon, sizeof g->hist_lon); memcpy(g->hist_alt, G.hist_alt, sizeof g->hist_alt);
    g->nsats = 0; g->nchans = 0; memset(g->ch, 0, sizeof g->ch);
    for (int i = 0; i < n; i++) if (s[i].cn0 > 0) {         // (GPS 1-32, GLONASS 65-96, Galileo 301+, BeiDou 401+: gpsd's numbers)
        const uint16_t id = (uint16_t) (s[i].id + (s[i].sys == 3 ? 300 : s[i].sys == 4 ? 400 : 0));
        if (g->nsats < KSHM_GPS_SATS) g->sats[g->nsats++] = (kshm_sat_t) { .prn = id, .used = s[i].used, .cn0 = (uint8_t) s[i].cn0, .az = s[i].az, .el = s[i].el };
        if (g->nchans < KSHM_GPS_CHANS) { const uint32_t k = g->nchans++; g->ch[k].prn = id; g->ch[k].state = 2; g->ch[k].used = s[i].used;
            g->ch[k].cn0 = s[i].cn0; g->ch[k].az = s[i].az; g->ch[k].el = s[i].el; }
    }
    __atomic_thread_fence(__ATOMIC_SEQ_CST); KSHM_STORE(g->seq, g->seq + 1);
}

static volatile int w8g_state;                      // for the LED and the admin page: 0 no satellite, 1 GPS time, 2 satellites, no time yet
static void *w8_time(void *arg)
{
    (void) arg; ko_thread_normal(); pthread_setname_np(pthread_self(), "kb-gps");
    const char *e = getenv("KB_GPS"); const int off = e && (!strcmp(e, "0") || !strcmp(e, "off") || !strcmp(e, "no"));
    double t_pub = 0; int was = 0;
    if (off) printf("GPS: off\n"); else kg_clock_load();
    for (;;) {
        if (!off) {
            w8g_open();
            if (W.fd >= 0) { struct pollfd p = { W.fd, POLLIN, 0 }; poll(&p, 1, 200); w8g_read(); if (p.revents & (POLLERR | POLLHUP | POLLNVAL)) { close(W.fd); W.fd = -1; } }
            w8g_pulse();
        }
        if (off || W.fd < 0) sleep_us(200000);
        const double t = now_s();
        if (t - t_pub < 1) continue;
        t_pub = t;
        if (ext_clock && w8_clk_watch()) { ext_clock = 0; w8g_reset(); G.corrections = 0; G.adc_mma = 0; if (!off) kg_clock_load(); was = 0; }
        struct timespec a, b, r; uint64_t tk = 0; double best = 1, sys = 0;
        for (int i = 0; i < 5; i++) {                       // the tick and the system clock together: the tightest of five
            clock_gettime(CLOCK_MONOTONIC, &a); const uint64_t k = w8_pair(W8S_TICKL); clock_gettime(CLOCK_REALTIME, &r); clock_gettime(CLOCK_MONOTONIC, &b);
            const double d = (b.tv_sec - a.tv_sec) + (b.tv_nsec - a.tv_nsec) * 1e-9;
            if (d < best) { best = d; tk = k; sys = r.tv_sec + r.tv_nsec * 1e-9 - d / 2; }
        }
        const int gps = !off && W.named && W.n >= 8 && t - W.t_pulse < W8G_HOLD;
        int heard = 0; if (!off && W.fd >= 0 && t - W.t_line < 10) for (int i = 0; i < W.nshow; i++) heard |= W.show[i].cn0 > 0;
        w8g_state = gps ? 1 : heard ? 2 : 0;
        const uint64_t mt = (W.t0 + (uint64_t) llround(W.fit_tk)) & 0xffffffffffffull; const double mu = (double) (W.utc0 + W.sec);
        const double utc = gps ? mu + (double) ((tk - mt) & 0xffffffffffffull) / G.adc_mma : sys;
        if (shm) {
            kshm_time_t *m = &shm->time;
            KSHM_STORE(m->seq, m->seq + 1); __atomic_thread_fence(__ATOMIC_SEQ_CST);
            m->src = gps ? 2 : 1; m->map_ticks = gps ? mt : tk; m->map_utc = gps ? mu : utc;
            m->adc_hz = gps ? G.adc_mma : adc_clock_hz(); m->updated = gps ? W.t_pulse : t;
            __atomic_thread_fence(__ATOMIC_SEQ_CST); KSHM_STORE(m->seq, m->seq + 1);
            if (!off) w8g_publish(t, gps, utc);
        }
        if (gps && t - W.t_pulse < 3) {                     // chrony: this very pair
            struct timespec rt = { .tv_sec = (time_t) floor(sys) }; rt.tv_nsec = (long) ((sys - floor(sys)) * 1e9);
            kg_snap_rtt = best; kg_ntp_prec = -18; kg_ntp_post(utc, &rt);
        }
        if (gps != was || (gps && kg_debug && (int) t % 30 == 0)) {
            if (gps) printf("GPS: time from the pulses (%d, %.0f ns rms, %u left out): ADC clock %.3f Hz (%+.4f ppm), system clock %+.1f us (read in %.1f us)\n",
                            W.n, W.rms * 1e9, W.rejects, G.adc_mma, (G.adc_mma / ADC_CLOCK_NOM - 1) * 1e6, (sys - utc) * 1e6, best * 1e6);
            else printf("GPS: no time from the pulses: the system clock's\n");
            if (kg_debug) printf("GPS: the time sentence came %.2f-%.2f s after a pulse, a second late %u times\n", W.age_lo, W.age_hi, W.late);
            W.ages = 0;
            was = gps;
        }
    }
    return NULL;
}
static void w8_time_start(void) { G.t_begin = now_s(); kg_debug = kg_on(getenv("KB_GPS_DEBUG")); pthread_t t; if (pthread_create(&t, NULL, w8_time, NULL) == 0) pthread_detach(t); }
