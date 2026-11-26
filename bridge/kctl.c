// SPDX-License-Identifier: GPL-3.0-or-later
// kctl.c: the board's `kiwi-offload` command: what is running, who is connected, GPS, and an overall health verdict; and a
// Web-888's mode (which of its two FPGA images). It only reads what kbridge publishes anyway (bridge/kshm.h), its log and /proc:
// it costs the stream nothing. Build: make kctl (static ARM). Installed as <dir>/kiwi-offload, linked from /usr/local/bin.
//   kiwi-offload [status]                     exit status: 0 good, 1 needs attention, 2 a problem
//   kiwi-offload gps
//   kiwi-offload mode [wideband|slices] [-y]
// A mode change writes [kbridge] mode and restarts kbridge (kweb follows by itself). Not ring C's op 67, as the admin page does
// it: that ring has one producer, kweb.
#define _GNU_SOURCE
#include <arpa/inet.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <ifaddrs.h>
#include <netinet/in.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <sys/timex.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>
#include "kshm.h"
#define KCONF_ERR(...) ((void) 0)
#include "kconf.h"

#define KO_LOG "/run/kiwi-offload/kwb.log"
#define KO_MAXIP 16

// ---- everything the verdict is made from
typedef struct {
    int kbridge, kweb, shm_ok, alive;       // running; its shared memory is there and the same version; its heartbeat moves
    double up;                              // s since kbridge started
    int board, whole_band, mode_switch, mode_temp, ndd, web_dds, host_dds;
    int cfg_slices, cfg_bitstream, cfg_gps_off;     // what the settings file asks for (cfg_slices -1: can't be read)
    int host; char host_addr[48], host_label[72]; int nhs; kshm_hslice_t hs[KSHM_HOST_SLICES];
    int nip; char ip[KO_MAXIP][INET6_ADDRSTRLEN];   // browsers
    int gps_valid, gps_time; uint32_t time_src; kshm_gps_t g; char ant[24];
    kshm_hw_t hw;
    int led_blink; uint64_t err, lost, lost_min; int lossy; double net_mbps;     // err: inside the board; lost: on the way to the network (Web-888), lost_min:
                                            // in the last minute, in `lossy` of its 12 log lines
    int link; char ifname[32], addr[200];
    int synced; double clock_err;           // the system clock; s
    int disk_ro; double disk_pct, mem_pct;  // used; available
    double disk_size, disk_used, disk_free; // bytes, as df
} st_t;
enum { GOOD, ATTENTION, PROBLEM };
typedef struct { int level, n; struct { int level; char msg[420]; } m[24]; } verdict_t;

static void say(verdict_t *v, int level, const char *fmt, ...) __attribute__((format(printf, 3, 4)));
static void say(verdict_t *v, int level, const char *fmt, ...)
{
    if (v->n >= (int) (sizeof v->m / sizeof *v->m)) return;
    va_list a; va_start(a, fmt); vsnprintf(v->m[v->n].msg, sizeof v->m[0].msg, fmt, a); va_end(a);
    v->m[v->n++].level = level; if (level > v->level) v->level = level;
}
static void judge(const st_t *s, verdict_t *v)
{
    const int w8 = s->board == 2;
    memset(v, 0, sizeof *v);
    if (s->disk_ro) say(v, PROBLEM, "The system's storage has become read-only, as Linux does after errors on it: settings can't be saved. Back up your settings and replace the card.");
    if (!s->kbridge) { say(v, PROBLEM, "The receiver (kbridge) isn't running. See why, then start it:\nsystemctl status kiwi-offload-kbridge\nsudo systemctl restart kiwi-offload-kbridge"); }
    else if (!s->shm_ok) say(v, s->up < 20 ? ATTENTION : PROBLEM, s->up < 20 ? "The receiver is starting: try again in a few seconds." : "The receiver is running, but it is another version than this command: run the update again.");
    else if (!s->alive) say(v, s->up < 20 ? ATTENTION : PROBLEM, s->up < 20 ? "The receiver is starting: try again in a few seconds." : "The receiver (kbridge) has stopped responding. Restart it:\nsudo systemctl restart kiwi-offload-kbridge");
    if (!s->kweb) say(v, PROBLEM, "The web page (kweb) isn't running. See why, then start it:\nsystemctl status kiwi-offload-kweb\nsudo systemctl restart kiwi-offload-kweb");
    if (s->kbridge && s->shm_ok && s->alive) {
        if (w8 && !s->mode_temp && !s->cfg_bitstream && s->cfg_slices >= 0 && s->cfg_slices == s->whole_band)
            say(v, ATTENTION, "The settings file asks for the %s mode, but the other one is running. Apply it:\nsudo systemctl restart kiwi-offload-kbridge", s->cfg_slices ? "slices" : "wideband");
        if (s->led_blink) say(v, ATTENTION, "Samples were lost inside the board in the last 10 seconds.");
        if (s->lossy >= 4)                  // (a login or a program that connects costs one short burst: shown, no alarm)
            say(v, ATTENTION, "Samples keep getting lost on the way to the network: %llu datagrams or blocks in the last minute. Work on the board itself does this (copying files, an update, many web listeners) and it ends with that work. If it goes on, restart the receiver:\nsudo systemctl restart kiwi-offload-kbridge", (unsigned long long) s->lost_min);
        if (s->up > 60 && (s->hw.ov_rate > 0 || s->hw.ov_age_s < 60))
            say(v, ATTENTION, "Strong signals overload the receiver (the ADC clipped in the last minute).%s", s->hw.attn_fitted ? " Turn up the attenuator on the admin page." : "");
        if (s->hw.xadc_age_s < 60 && s->hw.fpga_temp_c >= 85)
            say(v, s->hw.fpga_temp_c >= 100 ? PROBLEM : ATTENTION, "The FPGA is hot: %.0f C (85 C is its limit). Give the board more air.", s->hw.fpga_temp_c);
        if (!s->cfg_gps_off) {
            const int bad_ant = s->ant[0] && strcmp(s->ant, "OK");
            if (!s->gps_valid) { if (s->up > 60) say(v, ATTENTION, w8 ? "The GPS module is silent. Unplug the power for 10 seconds." : "There is no GPS data."); }
            else if (!s->gps_time && bad_ant && s->up > 60)
                say(v, ATTENTION, !strcmp(s->ant, "SHORT") ? "The GPS antenna's connector has a short circuit: check the antenna and its cable."
                                                           : "No GPS antenna is connected, or a passive one. (To do without GPS: gps = off in the settings file.)");
            else if (!s->gps_time && s->up > 900) say(v, ATTENTION, "No GPS time after %.0f minutes: the antenna needs a view of the sky.", s->up / 60);
        }
        if (!s->synced && s->up > 300) say(v, ATTENTION, "The clock isn't set: neither GPS nor a time server on the internet has given the time.");
    }
    if (w8 && s->link > 0 && s->link < 1000)
        say(v, s->whole_band ? PROBLEM : ATTENTION, "The network link runs at %d Mbit/s: %s needs 1000. Try another cable or port.", s->link, s->whole_band ? "the whole band" : "the slices' full rate");
    if (s->disk_pct >= 95) say(v, ATTENTION, "The storage is %.0f %% full.", s->disk_pct);
    if (s->mem_pct < 8) say(v, ATTENTION, "Little memory is left: %.0f %%.", s->mem_pct);
}

// ---- the settings file: [kbridge] mode = v. Returns the new text (malloc), NULL if there is no memory
static char *conf_set_mode(const char *old, const char *v)
{
    const size_t n = strlen(old); char *out = malloc(n + 128); if (!out) return NULL;
    size_t o = 0; int in = 0, done = 0; long head = -1;
    for (const char *p = old; *p; ) {
        const char *e = strchr(p, '\n'); const size_t len = e ? (size_t) (e - p) + 1 : strlen(p);
        const char *q = p; while (q < p + len && (*q == ' ' || *q == '\t')) q++;
        if (*q == '[') in = !strncmp(q, "[kbridge]", 9);
        const int hdr = in && *q == '[';
        const char *r = q + 4;
        if (in && !done && !strncmp(q, "mode", 4)) {
            while (*r == ' ' || *r == '\t') r++;
            if (*r == '=') {
                size_t c = 0; while (c < len && p[c] != ';' && p[c] != '#' && p[c] != '\n' && p[c] != '\r') c++;
                o += (size_t) sprintf(out + o, "mode = %s", v);
                if (c < len && (p[c] == ';' || p[c] == '#')) out[o++] = ' ';
                memcpy(out + o, p + c, len - c); o += len - c; p += len; done = 1; continue;
            }
        }
        memcpy(out + o, p, len); o += len; p += len;
        if (hdr && head < 0) { if (out[o - 1] != '\n') out[o++] = '\n'; head = (long) o; }
    }
    out[o] = 0;
    if (!done) {
        char ins[64]; const int k = head < 0 ? snprintf(ins, sizeof ins, "\n[kbridge]\nmode = %s\n", v) : snprintf(ins, sizeof ins, "mode = %s\n", v);
        const size_t at = head < 0 ? o : (size_t) head;
        memmove(out + at + k, out + at, o - at + 1); memcpy(out + at, ins, (size_t) k);
    }
    return out;
}
// a log line's counter: the number after `key`
static uint64_t num_after(const char *l, const char *key) { const char *p = strstr(l, key); return p ? strtoull(p + strlen(key), NULL, 10) : 0; }
static const char *sat_name(unsigned id, char *b, size_t n)             // gpsd's numbers
{
    if (id >= 401) snprintf(b, n, "BeiDou %u", id - 400); else if (id >= 301) snprintf(b, n, "Galileo %u", id - 300);
    else if (id >= 193 && id <= 202) snprintf(b, n, "QZSS %u", id - 192); else if (id >= 65 && id <= 96) snprintf(b, n, "GLONASS %u", id - 64);
    else if (id > 32 && id < 65) snprintf(b, n, "SBAS %u", id + 87); else snprintf(b, n, "GPS %u", id);
    return b;
}

static const char *human(double v, char *b, size_t n)                   // a size as df -h shows it: rounded up
{
    const char *u = "BKMGT"; while (v >= 1023.5 && u[1]) { v /= 1024; u++; }
    const long t = (long) (v * 10) + (v * 10 > (double) (long) (v * 10)), w = (long) v + (v > (double) (long) v);
    if (t < 100 && *u != 'B') snprintf(b, n, "%ld.%ld%c", t / 10, t % 10, *u); else snprintf(b, n, "%ld%c", w, *u);
    return b;
}

#ifndef KCTL_TEST
static char dir[200] = "/home/debian/ko", conf[256];
static int tty;
#define C_(c) (tty ? c : "")
static double now_s(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (double) t.tv_sec + (double) t.tv_nsec * 1e-9; }
static int slurp(const char *p, char *b, size_t n)
{
    int f = open(p, O_RDONLY | O_CLOEXEC); if (f < 0) { b[0] = 0; return -1; }
    ssize_t k, o = 0; while (o < (ssize_t) n - 1 && (k = read(f, b + o, n - 1 - (size_t) o)) > 0) o += k;
    close(f); b[o] = 0; return (int) o;
}
static int find_proc(const char *name, double *up)                      // its pid (0: not running), and for how long
{
    DIR *d = opendir("/proc"); struct dirent *e; int pid = 0;
    while (d && !pid && (e = readdir(d))) {
        char p[300], b[1024]; if (e->d_name[0] < '0' || e->d_name[0] > '9') continue;
        snprintf(p, sizeof p, "/proc/%s/stat", e->d_name); if (slurp(p, b, sizeof b) < 0) continue;
        char *l = strchr(b, '('), *r = strrchr(b, ')'); if (!l || !r) continue;
        *r = 0; if (strcmp(l + 1, name)) continue;
        unsigned long long start = 0; int f = 3; for (char *t = strtok(r + 1, " "); t; t = strtok(NULL, " "), f++) if (f == 22) start = strtoull(t, NULL, 10);
        pid = atoi(e->d_name);
        if (up) { struct timespec t; clock_gettime(CLOCK_BOOTTIME, &t); *up = (double) t.tv_sec - (double) start / (double) sysconf(_SC_CLK_TCK); }
    }
    if (d) closedir(d);
    return pid;
}
static const kshm_t *shm_open_ro(void)
{
    int f = shm_open(KSHM_NAME, O_RDONLY, 0); struct stat sb; if (f < 0) return NULL;
    if (fstat(f, &sb) < 0 || (size_t) sb.st_size != sizeof(kshm_t)) { close(f); return NULL; }
    void *m = mmap(NULL, sizeof(kshm_t), PROT_READ, MAP_SHARED, f, 0); close(f);
    if (m == MAP_FAILED) return NULL;
    const kshm_t *k = m; if (k->magic == KSHM_MAGIC && k->version == KSHM_VERSION && k->size == sizeof(kshm_t)) return k;
    munmap(m, sizeof(kshm_t)); return NULL;
}
static void seqcopy(void *dst, const volatile uint32_t *seq, const void *src, size_t n)
{
    for (int i = 0; i < 1000; i++) {
        const uint32_t a = KSHM_LOAD(*seq); if (a & 1) { usleep(50); continue; }
        memcpy(dst, src, n); __atomic_thread_fence(__ATOMIC_ACQUIRE); if (KSHM_LOAD(*seq) == a) return;
    }
}
static void browsers(st_t *s, int port)                                 // who has the web page open: TCP connections to it
{
    for (int six = 0; six < 2; six++) {
        FILE *f = fopen(six ? "/proc/net/tcp6" : "/proc/net/tcp", "r"); char l[400]; if (!f) continue;
        while (fgets(l, sizeof l, f)) {
            char la[40], ra[40]; unsigned lp, rp, st; if (sscanf(l, " %*d: %39[0-9A-F]:%x %39[0-9A-F]:%x %x", la, &lp, ra, &rp, &st) != 5 || st != 1 || (int) lp != port) continue;
            char t[INET6_ADDRSTRLEN]; uint32_t w[4] = { 0 }; for (int i = 0; i < (six ? 4 : 1); i++) { char h[9]; memcpy(h, ra + 8 * i, 8); h[8] = 0; w[i] = (uint32_t) strtoul(h, NULL, 16); }
            if (!six) inet_ntop(AF_INET, w, t, sizeof t);
            else if (!w[0] && !w[1] && w[2] == htonl(0xffff)) inet_ntop(AF_INET, w + 3, t, sizeof t);
            else inet_ntop(AF_INET6, w, t, sizeof t);
            int i = 0; while (i < s->nip && strcmp(s->ip[i], t)) i++;
            if (i == s->nip && s->nip < KO_MAXIP) snprintf(s->ip[s->nip++], sizeof s->ip[0], "%s", t);
        }
        fclose(f);
    }
}
static void read_log(st_t *s)                                           // kbridge's: the GPS antenna, a Web-888's network counters
{
    FILE *f = fopen(KO_LOG, "r"); char l[700]; if (!f) return;
    uint64_t last[12] = { 0 }, before = 0; unsigned n = 0;              // (a line every 5 s)
    while (fgets(l, sizeof l, f)) {
        if (!strncmp(l, "GPS: antenna ", 13)) { snprintf(s->ant, sizeof s->ant, "%.20s", l + 13); s->ant[strcspn(s->ant, "\r\n ")] = 0; }
        else if (!strncmp(l, "  rings: ", 9)) {
            s->lost = num_after(l, "datagrams dropped ") + num_after(l, "jumps ") + num_after(l, "queue full ");
            if (n++) last[n % 12] = s->lost > before ? s->lost - before : 0;
            before = s->lost;
            const char *p = strstr(l, "network "); s->net_mbps = p ? atof(p + 8) : 0;
        }
    }
    fclose(f);
    for (int i = 0; i < 12; i++) { s->lost_min += last[i]; s->lossy += last[i] > 0; }
}
static void collect(st_t *s)
{
    memset(s, 0, sizeof *s); s->board = -1; s->cfg_slices = -1; s->hw.ov_age_s = s->hw.xadc_age_s = 1e9f;
    s->kbridge = find_proc("kbridge", &s->up); s->kweb = find_proc("kweb", NULL);
    static kconf_t c; int port = 8073;
    if (kconf_load(&c, conf)) {
        const char *m = kconf_get(&c, "kbridge", "mode"), *b = kconf_get(&c, "kbridge", "bitstream"), *g = kconf_get(&c, "kbridge", "gps");
        s->cfg_slices = m && !strcasecmp(m, "slices"); s->cfg_bitstream = b && *b; s->cfg_gps_off = g && (!strcmp(g, "0") || !strcmp(g, "off") || !strcmp(g, "no"));
        port = kconf_int(&c, "kweb", "port", 8073);
    }
    browsers(s, port);
    const kshm_t *k = s->kbridge ? shm_open_ro() : NULL;
    if (k) {
        s->shm_ok = 1; const uint32_t h = KSHM_LOAD(k->heartbeat); for (int i = 0; i < 10 && !s->alive; i++) { usleep(100000); s->alive = KSHM_LOAD(k->heartbeat) != h; }
        s->board = (int) k->board.board; s->whole_band = k->board.whole_band != 0; s->mode_switch = k->board.mode_switch != 0; s->mode_temp = k->board.mode_temp != 0 && s->cfg_slices != 1; s->ndd = (int) k->board.nddc;     // (mode_temp: saved a moment ago, kbridge sees it within a second)
        s->host = k->host_connected != 0;
        struct { kshm_hslice_t hs[KSHM_HOST_SLICES]; char a[48], l[72]; } h1;
        _Static_assert(offsetof(kshm_t, hs_host_label) - offsetof(kshm_t, hs) == sizeof h1.hs + sizeof h1.a, "the host's block");
        seqcopy(&h1, &k->hs_seq, k->hs, sizeof h1); s->nhs = (int) k->hs_n; if (s->nhs > (int) KSHM_HOST_SLICES) s->nhs = KSHM_HOST_SLICES;
        memcpy(s->hs, h1.hs, sizeof s->hs); snprintf(s->host_addr, sizeof s->host_addr, "%.47s", h1.a); snprintf(s->host_label, sizeof s->host_label, "%.71s", h1.l);
        kshm_links_t L; seqcopy(&L, &k->links.seq, &k->links, sizeof L);
        for (unsigned d = 0; d < L.nddc && d < KSHM_LINK_DDCS; d++) if (L.d[d].active) { if (L.d[d].owner) s->web_dds++; else s->host_dds++; }
        for (int i = 0; i < 6; i++) s->err += L.err[i];
        s->led_blink = k->leds.level != -2 && k->leds.mode[0] == 2;
        seqcopy(&s->hw, &k->hw.seq, &k->hw, sizeof s->hw);
        seqcopy(&s->g, &k->gps.seq, &k->gps, sizeof s->g); s->gps_valid = s->g.valid && now_s() - s->g.updated < 10;
        kshm_time_t t; seqcopy(&t, &k->time.seq, &k->time, sizeof t); s->time_src = now_s() - t.updated < 30 ? t.src : 0; s->gps_time = s->time_src == 2;
        read_log(s);
    }
    struct timex tx; memset(&tx, 0, sizeof tx); s->synced = adjtimex(&tx) != TIME_ERROR && !(tx.status & STA_UNSYNC); s->clock_err = (double) tx.esterror * 1e-6;
    struct statvfs v; if (!statvfs("/", &v) && v.f_blocks) { s->disk_ro = (v.f_flag & ST_RDONLY) != 0; s->disk_size = (double) v.f_blocks * (double) v.f_frsize; s->disk_used = (double) (v.f_blocks - v.f_bfree) * (double) v.f_frsize;
        s->disk_free = (double) v.f_bavail * (double) v.f_frsize; s->disk_pct = 100.0 * (double) (v.f_blocks - v.f_bfree) / (double) (v.f_blocks - v.f_bfree + v.f_bavail); }
    char b[4096]; double tot = 0, av = 0; slurp("/proc/meminfo", b, sizeof b); char *p;
    if ((p = strstr(b, "MemTotal:"))) tot = atof(p + 9);
    if ((p = strstr(b, "MemAvailable:"))) av = atof(p + 13);
    s->mem_pct = tot > 0 ? 100 * av / tot : 100;
    struct ifaddrs *ia = NULL; getifaddrs(&ia);
    for (struct ifaddrs *i = ia; i; i = i->ifa_next) {
        char q[200], t[INET_ADDRSTRLEN]; if (!i->ifa_addr || i->ifa_addr->sa_family != AF_INET) continue;
        snprintf(q, sizeof q, "/sys/class/net/%s/device", i->ifa_name); if (access(q, F_OK)) continue;
        inet_ntop(AF_INET, &((struct sockaddr_in *) (void *) i->ifa_addr)->sin_addr, t, sizeof t);
        const size_t o = strlen(s->addr); snprintf(s->addr + o, sizeof s->addr - o, "%s%s", o ? ", " : "", t);
        if (!s->ifname[0]) { snprintf(s->ifname, sizeof s->ifname, "%.31s", i->ifa_name); snprintf(q, sizeof q, "/sys/class/net/%s/speed", i->ifa_name); slurp(q, b, sizeof b); s->link = atoi(b); }
    }
    if (ia) freeifaddrs(ia);
}

static const char *span(double t, char *b, size_t n)
{
    const long m = (long) (t / 60);
    if (m < 1) snprintf(b, n, "%.0f s", t); else if (m < 60) snprintf(b, n, "%ld min", m);
    else if (m < 1440) snprintf(b, n, "%ld h %ld min", m / 60, m % 60); else snprintf(b, n, "%ld days %ld h", m / 1440, m % 1440 / 60);
    return b;
}
static void row(const char *k, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
static void row(const char *k, const char *fmt, ...) { printf("  %-12s", k); va_list a; va_start(a, fmt); vprintf(fmt, a); va_end(a); putchar('\n'); }
static void wrapped(const char *t, int ind)                             // text, 96 wide
{
    int col = ind;
    while (*t) { if (*t == '\n') { const int w = (int) strcspn(++t, "\n"); printf("\n%*s%.*s", ind + 2, "", w, t); t += w; continue; }   // (a command: a line of its own)
        const int w = (int) strcspn(t, " \n"); if (col > ind && col + 1 + w > 96) { printf("\n%*s", ind, ""); col = ind; }
        else if (col > ind) { putchar(' '); col++; }
        fwrite(t, 1, (size_t) w, stdout); col += w; t += w; while (*t == ' ') t++; }
    putchar('\n');
}
static const char *boards[] = { "a KiwiSDR", "a FlyDog", "a Web-888" };
static const char *gps_line(const st_t *s, char *b, size_t n)
{
    int heard = 0; for (unsigned i = 0; i < s->g.nsats && i < KSHM_GPS_SATS; i++) heard += s->g.sats[i].cn0 > 0;
    char a[40] = ""; if (s->ant[0]) snprintf(a, sizeof a, "; antenna %s", s->ant);
    if (s->cfg_gps_off) snprintf(b, n, "off (gps = off in the settings file)");
    else if (!s->gps_valid) snprintf(b, n, "no data%s", s->up < 60 ? " yet" : "");
    else if (s->g.fix_state == 3) snprintf(b, n, "fix, %u satellites in use%s", s->g.nused, a);
    else snprintf(b, n, "%s, %d satellites heard%s", s->gps_time ? "time, no position" : "searching", heard, a);
    return b;
}
static int status(void)
{
    static st_t s; static verdict_t v; collect(&s); judge(&s, &v);
    char b[300], ver[64]; snprintf(b, sizeof b, "%s/VERSION", dir); slurp(b, ver, sizeof ver); ver[strcspn(ver, "\n")] = 0;
    printf("\n%skiwi-offload %s%s", C_("\033[1m"), ver, C_("\033[0m"));
    if (s.board >= 0 && s.board < 3) printf(" on %s", boards[s.board]);
    if (s.kbridge) printf(", running for %s", span(s.up, b, sizeof b));
    static const char *name[] = { "GOOD", "NEEDS ATTENTION", "PROBLEM" }, *col[] = { "\033[1;32m", "\033[1;33m", "\033[1;31m" };
    printf("\n\n  %-12s%s%s%s\n", "Health", C_(col[v.level]), name[v.level], C_("\033[0m"));
    for (int l = PROBLEM; l > GOOD; l--) for (int i = 0; i < v.n; i++) if (v.m[i].level == l) { printf("   %s%s%s ", C_(col[l]), l == PROBLEM ? "X" : "!", C_("\033[0m")); wrapped(v.m[i].msg, 5); }
    putchar('\n');
    if (s.shm_ok) {
        if (s.board == 2) row("Mode", s.whole_band ? "wideband: the whole band for one program, or slices; %d receivers" : "slices: %d receivers, no whole band", s.ndd);
        if (s.mode_temp) row("", "for now, as a program asked for them; wideband again a minute after it leaves");
        if (!s.host) row("Program", "none connected");
        else {
            row("Program", "%s%s%s", s.host_label[0] ? s.host_label : "connected", s.host_addr[0] ? ", from " : "", s.host_addr);
            for (int i = 0; i < s.nhs; i++) row("", "%10.1f kHz, %.0f kHz wide%s%s", s.hs[i].fc_hz / 1e3, s.hs[i].fs * 0.8 / 1e3, s.hs[i].label[0] ? ": " : "", s.hs[i].label);
            if (s.board == 2) row("", "%.0f Mbit/s", s.net_mbps);
        }
        b[0] = 0; for (int i = 0; i < s.nip; i++) { const size_t o = strlen(b); snprintf(b + o, sizeof b - o, "%s%s", i ? ", " : " (", s.ip[i]); }
        if (s.nip) row("Web page", "open on %d computer%s%s)", s.nip, s.nip > 1 ? "s" : "", b); else row("Web page", "nobody");
        row("Receivers", "%d of %d in use: %d web, %d program", s.web_dds + s.host_dds, s.ndd, s.web_dds, s.host_dds);
        b[0] = 0; if (s.hw.attn_fitted) snprintf(b, sizeof b, "; attenuator %.1f dB%s", s.hw.attn_db, s.hw.attn_auto ? " (auto)" : "");
        if (s.hw.front & 1) row("Input", "peak %.1f dBFS, %s%s", s.hw.adc_peak_db, s.hw.ov_rate > 0 ? "CLIPPING" : "not clipping", b); else row("Input", "%s%s", s.hw.ov_rate > 0 ? "CLIPPING" : "not clipping", b);
        row("GPS", "%s", gps_line(&s, b, sizeof b));
        if (!(s.err + s.lost)) row("Lost", "nothing since the start");
        else if (s.board != 2) row("Lost", "%llu times since the start", (unsigned long long) s.err);
        else row("Lost", "%llu datagrams or blocks in the last minute, %llu since the start; inside the board %llu times", (unsigned long long) s.lost_min, (unsigned long long) s.lost, (unsigned long long) s.err);
    }
    time_t t = time(NULL); struct tm tm; gmtime_r(&t, &tm); strftime(b, sizeof b, "%Y-%m-%d %H:%M:%S UTC", &tm);
    row("Clock", "%s, %s", b, !s.synced ? "NOT SET" : s.gps_time ? "set by GPS" : "synchronised (see by what: chronyc sources)");
    if (s.addr[0]) { if (s.link > 0) row("Network", "%s, link %d Mbit/s", s.addr, s.link); else row("Network", "%s", s.addr); } else row("Network", "no address");
    char h[3][16]; b[0] = 0; if (s.hw.xadc_age_s < 60) snprintf(b, sizeof b, "FPGA %.0f C, ", s.hw.fpga_temp_c);
    row("Board", "%smemory %.0f %% free, storage %s used of %s, %s free", b, s.mem_pct, human(s.disk_used, h[0], 16), human(s.disk_size, h[1], 16), human(s.disk_free, h[2], 16));
    printf("\n  More: kiwi-offload gps%s, kiwi-offload help\n\n", s.board == 2 ? ", kiwi-offload mode" : "");
    return v.level;
}
static int sat_cmp(const void *a, const void *b) { const kshm_sat_t *x = a, *y = b; return x->used != y->used ? (int) y->used - (int) x->used : (int) y->cn0 - (int) x->cn0; }
static int gps(void)
{
    static st_t s; collect(&s); char b[200];
    if (!s.kbridge || !s.shm_ok) { printf("The receiver isn't running, so there is no GPS: see kiwi-offload status\n"); return 2; }
    printf("\n"); row("GPS", "%s", gps_line(&s, b, sizeof b));
    if (!s.gps_valid) { printf("\n"); return 1; }
    if (s.g.utc > 0) { time_t t = (time_t) (s.g.utc + now_s() - s.g.updated); struct tm tm; gmtime_r(&t, &tm); strftime(b, sizeof b, "%Y-%m-%d %H:%M:%S UTC", &tm); row("Time", "%s", b); }
    if (s.g.fixes) { row("Position", "%.5f, %.5f, %.0f m (the last fix, %.0f s ago)", s.g.lat, s.g.lon, s.g.alt, s.g.last_fix_age_s); if (s.g.hdop > 0) row("Precision", "HDOP %.1f", s.g.hdop); }
    if (s.g.ttff_s > 0) row("First fix", "%s after the start", span(s.g.ttff_s, b, sizeof b));
    if (s.g.corrections) row("ADC clock", "%+.3f ppm, measured against GPS", s.g.adc_corr_ppm);
    const unsigned n = s.g.nsats < KSHM_GPS_SATS ? s.g.nsats : KSHM_GPS_SATS;
    if (n) {
        qsort(s.g.sats, n, sizeof *s.g.sats, sat_cmp);
        printf("\n  %-14s%-22s%10s%9s   in use\n", "Satellite", "Signal (dB-Hz)", "Elevation", "Azimuth");
        for (unsigned i = 0; i < n; i++) {
            const kshm_sat_t *q = &s.g.sats[i]; char bar[20]; int w = ((int) q->cn0 - 10) / 3; w = w < 0 ? 0 : w > 15 ? 15 : w; memset(bar, '#', (size_t) w); bar[w] = 0;
            printf("  %-14s%2u %-19s%10d%9d   %s\n", sat_name(q->prn, b, sizeof b), q->cn0, bar, q->el, q->az, q->used ? "yes" : "");
        }
        if (s.g.nused > n || n == KSHM_GPS_SATS) printf("  (the %u strongest; more may be in use)\n", n);
    } else printf("\n  No satellite heard.\n");
    printf("\n"); return 0;
}

static int run(const char *const *av)
{
    fflush(stdout); pid_t p = fork(); if (p < 0) return -1;
    if (!p) { execvp(av[0], (char *const *) (uintptr_t) av); _exit(127); }
    int st; while (waitpid(p, &st, 0) < 0) if (errno != EINTR) return -1;
    return WIFEXITED(st) ? WEXITSTATUS(st) : -1;
}
static int conf_write(const char *text)                                 // whole or not at all; the same owner and mode
{
    char t[340]; struct stat sb; snprintf(t, sizeof t, "%s.new", conf); if (stat(conf, &sb)) return -1;
    int f = open(t, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC | O_NOFOLLOW, 0600); if (f < 0) return -1;
    const size_t n = strlen(text); size_t o = 0; ssize_t k; while (o < n && (k = write(f, text + o, n - o)) > 0) o += (size_t) k;
    int bad = o < n || fchown(f, sb.st_uid, sb.st_gid) || fchmod(f, sb.st_mode & 07777) || fsync(f); bad |= close(f) != 0;
    if (bad || rename(t, conf)) { const int e = errno; unlink(t); errno = e; return -1; }
    return 0;
}
static int restart_into(int wideband)                                   // kbridge again; 1 once it runs in that mode
{
    static const char *const clr[] = { "systemctl", "reset-failed", "kiwi-offload-kbridge.service", NULL }, *const go[] = { "systemctl", "restart", "kiwi-offload-kbridge.service", NULL };
    const kshm_t *k = shm_open_ro(); const uint32_t was = k ? k->instance : 0; if (k) munmap((void *) (uintptr_t) k, sizeof *k);
    run(clr);                                                           // (its limit on starts in a row counts the wanted ones too)
    if (run(go) != 0) return 0;
    for (const double t0 = now_s(); now_s() - t0 < 20; usleep(200000)) {
        if (!(k = shm_open_ro())) continue;
        const uint32_t h = KSHM_LOAD(k->heartbeat); usleep(300000);
        const int ok = k->instance != was && k->instance && KSHM_LOAD(k->heartbeat) != h && k->board.board == 2 && (k->board.whole_band != 0) == wideband;
        munmap((void *) (uintptr_t) k, sizeof *k); if (ok) return 1;
    }
    return 0;
}
static int mode(int argc, char **argv)
{
    static st_t s; const char *want = NULL; int yes = 0;
    for (int i = 0; i < argc; i++) {
        if (!strcmp(argv[i], "-y")) yes = 1;
        else if (!want && (!strcasecmp(argv[i], "wideband") || !strcasecmp(argv[i], "slices"))) want = !strcasecmp(argv[i], "slices") ? "slices" : "wideband";
        else { fprintf(stderr, "usage: kiwi-offload mode [wideband|slices] [-y]\n"); return 2; }
    }
    collect(&s);
    if (s.board >= 0 && s.board != 2) { printf("This board has one mode only. (A Web-888 has two.)\n"); return want ? 2 : 0; }
    const int w8 = s.board == 2; char p[340]; snprintf(p, sizeof p, "%s/kiwi-offload-web888-slices.bit", dir);
    if (!w8 && access(p, F_OK)) { printf("The receiver isn't running: see kiwi-offload status\n"); return 2; }
    const int cur = w8 ? !s.whole_band : s.cfg_slices;                  // 1 slices
    if (!want) {
        if (s.mode_temp) printf("\n  In the slices mode for now: a program asked for more receivers. It goes back a minute after that leaves.\n");
        printf("\n  %s wideband   the whole band, 0-32.4 MHz, for one program (radiod, UberSDR), or slices; 8 receivers\n"
               "  %s slices     14 receivers, for more web listeners or programs that take slices; no whole band\n\n"
               "  The web page works in both. Change it: kiwi-offload mode %s\n\n", cur ? " " : "*", cur ? "*" : " ", cur ? "wideband" : "slices");
        return 0;
    }
    const int sl = !strcmp(want, "slices");
    if (w8 && s.alive && cur == sl && s.cfg_slices == sl) { printf("It is in the %s mode already.\n", want); return 0; }
    const int keep = w8 && s.alive && s.mode_temp && sl;                // (slices for a program that asked: saved, nothing to restart)
    if (geteuid()) {                                                    // (the settings and the service: root's)
        const char *av[] = { "sudo", "/proc/self/exe", "mode", want, yes ? "-y" : NULL, NULL }; char self[400]; const ssize_t n = readlink("/proc/self/exe", self, sizeof self - 1);
        if (n > 0) { self[n] = 0; av[1] = self; execvp("sudo", (char *const *) (uintptr_t) av); }
        fprintf(stderr, "run it as root: sudo kiwi-offload mode %s\n", want); return 2;
    }
    if (s.cfg_bitstream) { fprintf(stderr, "Not changed: bitstream = in %s chooses the FPGA image, not the mode. Remove that line first.\n", conf); return 2; }
    snprintf(p, sizeof p, "%s/kiwi-offload-web888%s.bit", dir, sl ? "-slices" : "");
    if (access(p, R_OK)) { fprintf(stderr, "Not changed: %s is missing. Run the update again.\n", p); return 2; }
    if (!yes && !keep) {
        printf("Changing to %s stops all reception for a few seconds.", want);
        if (s.host) printf(" %s is connected%s.", s.host_label[0] ? s.host_label : "A program", sl && !s.nhs ? " and can't receive the whole band in that mode" : " and is cut off meanwhile");
        if (!isatty(0)) { printf("\nNot changed: add -y to go ahead.\n"); return 2; }
        printf(" Go ahead? [y/N] "); fflush(stdout); char a[16]; if (!fgets(a, sizeof a, stdin) || (a[0] != 'y' && a[0] != 'Y')) { printf("Not changed.\n"); return 1; }
    }
    static char old[1 << 20]; const int n = slurp(conf, old, sizeof old);
    if (n <= 0 || n >= (int) sizeof old - 1) { fprintf(stderr, "Not changed: can't read %s\n", conf); return 2; }
    char *nw = conf_set_mode(old, want);
    if (!nw || conf_write(nw)) { fprintf(stderr, "Not changed: can't write %s: %s\n", conf, strerror(errno)); return 2; }
    if (keep) { printf("Saved: it stays in the slices mode, which a program had asked for.\n"); return 0; }
    printf("Restarting the receiver with the %s FPGA image...\n", want);
    if (restart_into(!sl)) { printf("Done: it runs in the %s mode, and will after a restart too.\n", want); return 0; }
    fprintf(stderr, "It did not start in the %s mode: putting the old settings back.\n", want);
    if (conf_write(old)) fprintf(stderr, "Can't write %s: %s\n", conf, strerror(errno));
    fprintf(stderr, restart_into(!cur) ? "It runs in the old mode again.\n" : "It doesn't run now: systemctl status kiwi-offload-kbridge\n");
    return 2;
}
int main(int argc, char **argv)
{
    ssize_t n = readlink("/proc/self/exe", dir, sizeof dir - 1); if (n > 0) { dir[n] = 0; char *p = strrchr(dir, '/'); if (p) *p = 0; }
    const char *c = getenv("KO_CONF"); if (c && *c) snprintf(conf, sizeof conf, "%s", c); else snprintf(conf, sizeof conf, "%s/kiwi-offload.conf", dir);
    tty = isatty(1);
    if (argc < 2 || !strcmp(argv[1], "status")) return status();
    if (!strcmp(argv[1], "gps")) return gps();
    if (!strcmp(argv[1], "mode")) return mode(argc - 2, argv + 2);
    const int help = !strcmp(argv[1], "help") || !strcmp(argv[1], "-h") || !strcmp(argv[1], "--help");
    fprintf(help ? stdout : stderr,
            "kiwi-offload                            status: health, who is connected, GPS, losses\n"
            "kiwi-offload gps                        GPS: time, position, every satellite\n"
            "kiwi-offload mode                       a Web-888: the mode it is in, and what there is\n"
            "kiwi-offload mode wideband|slices       change it (asks first; -y: doesn't)\n\n"
            "Status ends with 0 when all is good, 1 when something needs attention, 2 for a problem.\n"
            "Settings: %s    Restart: sudo %s/kiwi-offload.sh restart\n", conf, dir);
    return help ? 0 : 2;
}
#endif
