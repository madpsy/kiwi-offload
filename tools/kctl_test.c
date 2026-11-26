// SPDX-License-Identifier: GPL-3.0-or-later
// kctl_test: the kiwi-offload command's health verdict (bridge/kctl.c) against made-up faults, and its edit of the settings file
#define KCTL_TEST
#include "../bridge/kctl.c"
static int bad;
static st_t good(void)
{
    st_t s; memset(&s, 0, sizeof s);
    s.kbridge = s.kweb = 1; s.shm_ok = s.alive = 1; s.up = 3600; s.board = 2; s.whole_band = s.mode_switch = 1; s.ndd = 8;
    s.gps_valid = s.gps_time = 1; strcpy(s.ant, "OK"); s.hw.ov_age_s = 1e9f; s.hw.fpga_temp_c = 50; s.link = 1000; s.synced = 1; s.disk_pct = 5; s.mem_pct = 70;
    return s;
}
static void want(const char *what, st_t s, int level, const char *text)
{
    static verdict_t v; judge(&s, &v); int hit = !text && !v.n; for (int i = 0; text && i < v.n; i++) hit |= strstr(v.m[i].msg, text) != NULL;
    if (v.level != level || !hit) { bad++; printf("FAILED %s: level %d (want %d)\n", what, v.level, level); for (int i = 0; i < v.n; i++) printf("   %s\n", v.m[i].msg); }
}
#define T(what, level, text, ...) do { st_t s = good(); __VA_ARGS__; want(what, s, level, text); } while (0)
static void conf_is(const char *what, const char *in, const char *v, const char *out)
{
    char *r = conf_set_mode(in, v); if (!r || strcmp(r, out)) { bad++; printf("FAILED %s: got\n%s\n", what, r ? r : "(null)"); } free(r);
}
int main(void)
{
    T("all well", GOOD, NULL, (void) 0);
    T("no kbridge", PROBLEM, "isn't running", s.kbridge = s.shm_ok = s.alive = 0);
    T("no kweb", PROBLEM, "web page", s.kweb = 0);
    T("hung", PROBLEM, "stopped responding", s.alive = 0);
    T("just started", ATTENTION, "starting", s.alive = 0; s.up = 3);
    T("another version", PROBLEM, "another version", s.shm_ok = s.alive = 0);
    T("read-only card", PROBLEM, "read-only", s.disk_ro = 1);
    T("slow link, whole band", PROBLEM, "100 Mbit/s", s.link = 100);
    T("slow link, slices", ATTENTION, "100 Mbit/s", s.link = 100; s.whole_band = 0; s.cfg_slices = 1);
    T("slow link, KiwiSDR", GOOD, NULL, s.link = 100; s.board = 0; s.whole_band = 0);
    T("GPS silent", ATTENTION, "silent", s.gps_valid = s.gps_time = 0);
    T("GPS silent, just started", GOOD, NULL, s.gps_valid = s.gps_time = 0; s.up = 30);
    T("GPS off", GOOD, NULL, s.gps_valid = s.gps_time = 0; s.cfg_gps_off = 1);
    T("GPS antenna open", ATTENTION, "No GPS antenna", s.gps_time = 0; strcpy(s.ant, "OPEN"));
    T("GPS antenna short", ATTENTION, "short circuit", s.gps_time = 0; strcpy(s.ant, "SHORT"));
    T("a passive antenna that works", GOOD, NULL, strcpy(s.ant, "OPEN"));
    T("no GPS time yet", GOOD, NULL, s.gps_time = 0; s.up = 600);
    T("no GPS time", ATTENTION, "view of the sky", s.gps_time = 0);
    T("clock not set", ATTENTION, "clock isn't set", s.synced = 0);
    T("clipping", ATTENTION, "overload", s.hw.ov_rate = 10; s.hw.ov_age_s = 0);
    T("clipped an hour ago", GOOD, NULL, s.hw.ov_total = 99; s.hw.ov_age_s = 3500);
    T("hot", ATTENTION, "hot", s.hw.fpga_temp_c = 90);
    T("too hot", PROBLEM, "hot", s.hw.fpga_temp_c = 105);
    T("lost in the board", ATTENTION, "inside the board", s.led_blink = 1);
    T("losing on the network", ATTENTION, "network", s.lost = s.lost_min = 12; s.lossy = 4);
    T("a burst at a login", GOOD, NULL, s.lost = 900; s.lost_min = 800; s.lossy = 2);
    T("lost earlier", GOOD, NULL, s.lost = 12; s.err = 3);
    T("mode not applied", ATTENTION, "slices mode", s.cfg_slices = 1);
    T("slices for a program that asked", GOOD, NULL, s.whole_band = 0; s.mode_temp = 1);
    T("mode from bitstream =", GOOD, NULL, s.cfg_slices = 1; s.cfg_bitstream = 1);
    T("settings can't be read", GOOD, NULL, s.cfg_slices = -1; s.whole_band = 0);
    T("full card", ATTENTION, "full", s.disk_pct = 97);
    T("no memory", ATTENTION, "memory", s.mem_pct = 3);
    conf_is("insert", "# x\n[kbridge]\n# mode = wideband\ngps = on\n[kweb]\nport = 1\n", "slices", "# x\n[kbridge]\nmode = slices\n# mode = wideband\ngps = on\n[kweb]\nport = 1\n");
    conf_is("replace", "[kbridge]\ngps = on\n  mode=slices\n[kweb]\n", "wideband", "[kbridge]\ngps = on\nmode = wideband\n[kweb]\n");
    conf_is("comment kept", "[kbridge]\nmode = slices ; which\n", "wideband", "[kbridge]\nmode = wideband ; which\n");
    conf_is("another section's", "[kweb]\nmode = x\n[kbridge]\nmodel = 3\n", "slices", "[kweb]\nmode = x\n[kbridge]\nmode = slices\nmodel = 3\n");
    conf_is("no section", "[kweb]\nport = 1\n", "slices", "[kweb]\nport = 1\n\n[kbridge]\nmode = slices\n");
    conf_is("no newline at the end", "[kbridge]", "slices", "[kbridge]\nmode = slices\n");
    conf_is("the last line", "[kbridge]\nmode = slices", "wideband", "[kbridge]\nmode = wideband");
    const char *l = "  rings: local 2.80 Mbit/s (x) | network 930.1 Mbit/s, datagrams dropped 7, jumps 2, queue full 1, longest";
    if (num_after(l, "datagrams dropped ") != 7 || num_after(l, "jumps ") != 2 || num_after(l, "queue full ") != 1) { bad++; printf("FAILED the log's counters\n"); }
    char b[40]; if (strcmp(sat_name(70, b, sizeof b), "GLONASS 6") || strcmp(sat_name(305, b, sizeof b), "Galileo 5") || strcmp(sat_name(32, b, sizeof b), "GPS 32")) { bad++; printf("FAILED satellite names\n"); }
    static const struct { double v; const char *t; } H[] = { { 125898838016, "118G" }, { 280739840, "268M" }, { 120481210368, "113G" }, { 4.05e9, "3.8G" }, { 0, "0B" }, { 10737418240, "10G" }, { 1073741824, "1.0G" } };
    for (unsigned i = 0; i < sizeof H / sizeof *H; i++) if (strcmp(human(H[i].v, b, sizeof b), H[i].t)) { bad++; printf("FAILED size %.0f: %s, want %s\n", H[i].v, b, H[i].t); }
    printf(bad ? "kctl_test: %d FAILED\n" : "kctl_test: all right\n", bad); return bad != 0;
}
