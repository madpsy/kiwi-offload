// SPDX-License-Identifier: GPL-3.0-or-later
// kw888.c: the Web-888's FPGA (gateware/web888/rtl/w8_top.v): registers, and the network ring's sender. Included by
// kbridge.c and by w888test.c.
//
// The FPGA writes finished datagrams ('KOD1') into the network ring; a thread hands them to the kernel by reference, up
// to 44 at a time (UDP_SEGMENT, MSG_ZEROCOPY). Datagrams kbridge makes itself (slice messages, time) take their number
// from the FPGA's one sequence and go out in its order: w8_net_send().
#include <sched.h>
#include <pthread.h>
#include <poll.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <linux/errqueue.h>
#ifndef SO_ZEROCOPY
#define SO_ZEROCOPY 60
#endif
#ifndef MSG_ZEROCOPY
#define MSG_ZEROCOPY 0x4000000
#endif
enum { W8_NB = 4 << 20, W8_LB = 1 << 20,                    // the rings' memory
       W8_FLUSH = 0, W8_SNAP = 1, W8_RXSNAP = 2, W8_TAKE = 3, W8_SEQ = 4, W8_ALSO = 5, W8_RXCFG = 32, W8_RXFREQ = 64,    // commands
       W8_C_NET = 1, W8_C_LOC = 2, W8_C_WB = 4, W8_C_TEST = 8, W8_C_HI = 16, W8_C_LED = 1 << 16,            // cfg[0]
       W8S_BUILD = 1, W8S_CAPS = 2, W8S_NET = 3, W8S_NFR = 4, W8S_NDROP = 5, W8S_LOC = 6, W8S_LFR = 7, W8S_LDROP = 8, W8S_UNLOCK = 9,
       W8S_TICKL = 10, W8S_TICKH = 11, W8S_OVF = 12, W8S_PPSN = 13, W8S_PPSL = 14, W8S_PPSH = 15, W8S_LOST = 16, W8S_TAKEN = 17,
       W8S_OVER = 18, W8S_PEAK = 19 };
#define W8_OWNQ 64
static struct {
    volatile uint32_t *cfg, *cmd, *sts;
    uint8_t *net; volatile uint32_t *loc; uint32_t net_phys, loc_phys;
    int nrx, nbank, wb;                                     // wb: the image has the whole-band stream
    int wb_on, wb_hi;                                       // the network ring carries it now, its upper half
    uint32_t ctl; volatile int off;                         // cfg[0] as last written; off: kbridge is ending
    // the sender
    int run, sock, seg; pthread_t th; pthread_mutex_t mu;
    uint32_t nb;                                            // the ring in use, bytes: whole datagrams (seg) and whole bursts
    uint64_t done, pos; uint32_t last;                      // bytes the FPGA has finished, bytes sent; its last position
    uint32_t next;                                          // the number of the datagram at pos
    struct { uint32_t seq; int len; uint8_t b[1472]; } own[W8_OWNQ]; int ow, or;
    uint64_t posq[1024]; uint32_t zs, zd;                   // zero-copy sends: started, finished
    uint64_t sent, jumps, laps, full, copied, maxlag; int err;
} w8 = { .sock = -1, .mu = PTHREAD_MUTEX_INITIALIZER };

static int w8_open(char *why, size_t n)                     // 0: this board, our image, the rings mapped
{
    int m = open("/dev/mem", O_RDWR | O_SYNC);
    if (m < 0) { snprintf(why, n, "open /dev/mem: %s", strerror(errno)); return -1; }
    w8.cfg = mmap(0, 4096, PROT_READ | PROT_WRITE, MAP_SHARED, m, 0x40000000);
    w8.sts = mmap(0, 4096, PROT_READ, MAP_SHARED, m, 0x41000000);
    w8.cmd = mmap(0, 4096, PROT_READ | PROT_WRITE, MAP_SHARED, m, 0x43000000);
    close(m);
    if (w8.cfg == MAP_FAILED || w8.sts == MAP_FAILED || w8.cmd == MAP_FAILED) { snprintf(why, n, "mmap /dev/mem: %s", strerror(errno)); return -1; }
    if (w8.sts[0] != 0x57384b4fu) { snprintf(why, n, "FPGA signature 0x%08x: not kiwi-offload's Web-888 image", w8.sts[0]); return -1; }
    const uint32_t caps = w8.sts[W8S_CAPS]; w8.nrx = caps & 31; w8.nbank = caps >> 8 & 15; w8.wb = caps >> 12 & 1;
    int r = open("/dev/w8ring", O_RDWR | O_CLOEXEC); char b[80] = { 0 }; unsigned nl, ll;
    if (r < 0) { snprintf(why, n, "open /dev/w8ring: %s (is w8ring.ko loaded?)", strerror(errno)); return -1; }
    if (read(r, b, sizeof b - 1) <= 0 || sscanf(b, "%x %u %x %u", &w8.net_phys, &nl, &w8.loc_phys, &ll) != 4 || nl < W8_NB || ll < W8_LB) {
        snprintf(why, n, "/dev/w8ring: unexpected reply '%s'", b); close(r); return -1; }
    w8.net = mmap(0, W8_NB, PROT_READ, MAP_SHARED, r, 0);
    void *l = mmap(0, W8_LB, PROT_READ, MAP_SHARED, r, W8_NB);
    close(r);                                               // (the mappings hold the module)
    if (w8.net == MAP_FAILED || l == MAP_FAILED) { snprintf(why, n, "mmap /dev/w8ring: %s", strerror(errno)); return -1; }
    w8.loc = l;
    return 0;
}
static void w8_ctl(uint32_t clr, uint32_t set)              // (from several threads: the rings, the LED, the antenna lines)
{
    static pthread_mutex_t mu = PTHREAD_MUTEX_INITIALIZER;
    pthread_mutex_lock(&mu); w8.ctl = (w8.ctl & ~clr) | set; w8.cfg[0] = w8.off ? 0 : w8.ctl; __sync_synchronize(); pthread_mutex_unlock(&mu);
}
static void w8_stop(void)                                   // kbridge ends (also from its signal handler): everything off, and
{                                                           // no thread may turn it on again: a ring still writing while the
    if (!w8.cfg) return;                                    // FPGA is loaded anew would hang the memory port
    w8.off = 1; __sync_synchronize(); w8.cfg[0] = 0; __sync_synchronize();
    struct timespec ts = { 0, 200000 }; nanosleep(&ts, NULL);       // (a thread that was just writing it)
    w8.cfg[0] = 0; __sync_synchronize();
}
static void w8_tune(int rx, uint64_t pinc) { w8.cmd[W8_RXFREQ + 2 * rx] = pinc & 0xffff; w8.cmd[W8_RXFREQ + 2 * rx + 1] = (uint32_t) (pinc >> 16); }
static uint64_t w8_pair(int lo)                             // a 48-bit counter in two status words
{
    uint32_t h, l;
    do { h = w8.sts[lo + 1]; l = w8.sts[lo]; } while (h != w8.sts[lo + 1]);
    return (uint64_t) h << 32 | l;
}
static void w8_loc_start(void)                              // the local ring, from its beginning
{
    w8_ctl(W8_C_LOC, 0); usleep(200);
    w8.cfg[3] = w8.loc_phys; w8.cfg[4] = W8_LB / 128 - 1; w8_ctl(0, W8_C_LOC);
}

// ---- the sender
static void w8_done(void)                                   // (mu held) how far the FPGA has got
{
    const uint32_t p = (w8.sts[W8S_NET] & 0xffff) * 128u;
    w8.done += (p + w8.nb - w8.last) % w8.nb; w8.last = p;
}
static void w8_reap(void)                                   // sends the kernel has finished with
{
    char c[128];
    for (;;) {
        struct msghdr m = { .msg_control = c, .msg_controllen = sizeof c };
        if (recvmsg(w8.sock, &m, MSG_ERRQUEUE | MSG_DONTWAIT) < 0) return;
        for (struct cmsghdr *h = CMSG_FIRSTHDR(&m); h; h = CMSG_NXTHDR(&m, h)) {
            struct sock_extended_err e; memcpy(&e, CMSG_DATA(h), sizeof e);
            if (e.ee_origin != SO_EE_ORIGIN_ZEROCOPY) continue;
            if (e.ee_code & 1) w8.copied += e.ee_data - e.ee_info + 1;
            for (uint32_t i = e.ee_info; i != e.ee_data + 1; i++) {
                const uint64_t lag = w8.done - w8.posq[i & 1023];
                if (lag > w8.maxlag) w8.maxlag = lag;
                if (lag >= w8.nb - 1024) w8.laps++;         // the FPGA may have written over it before it had gone
                w8.zd++;
            }
        }
    }
}
static void *w8_sender(void *arg)
{
    (void) arg;
    pthread_setname_np(pthread_self(), "kb-net-send");
    struct sched_param sp = { .sched_priority = 30 }; pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    int idle = 0;
    while (w8.run) {
        w8_reap();
        pthread_mutex_lock(&w8.mu);
        w8_done();
        uint32_t have = (uint32_t) ((w8.done - w8.pos) / w8.seg), due = 0;
        if (w8.done - w8.pos > w8.nb - 4 * 65536) {         // almost a ring behind: on with the newest (the client sees the gap)
            w8.jumps++; w8.pos += (uint64_t) (have - 1) * w8.seg; w8.next += have - 1; have = 1;
        }
        if (w8.or != w8.ow) {                               // a datagram of kbridge's own: the ring's up to it, then it
            const int32_t to = (int32_t) (w8.own[w8.or % W8_OWNQ].seq - w8.next);
            if (to <= 0) due = 1; else if ((uint32_t) to <= have) { have = to; idle = 4; }
        }
        pthread_mutex_unlock(&w8.mu);
        if (due) {
            const int o = w8.or % W8_OWNQ;
            if (send(w8.sock, w8.own[o].b, w8.own[o].len, 0) < 0 && errno != ECONNREFUSED && errno != EAGAIN && errno != ENOBUFS) { w8.err = errno; break; }
            pthread_mutex_lock(&w8.mu); if (w8.own[o].seq == w8.next) w8.next++; w8.or++; pthread_mutex_unlock(&w8.mu);
            continue;
        }
        const uint32_t o = w8.pos % w8.nb, end = (w8.nb - o) / w8.seg;      // (one piece: a send holds 17 pages at most)
        uint32_t n = have > 44 ? 44 : have;
        if (n < 44 && (!n || ++idle < 4)) { usleep(500); continue; }        // a full send, or what there is after 2 ms
        if (n > end) n = end;
        struct iovec io = { w8.net + o, (size_t) n * w8.seg };
        struct msghdr m = { .msg_iov = &io, .msg_iovlen = 1 };
        w8.posq[w8.zs & 1023] = w8.pos;
        int e = w8.zs - w8.zd > 1000 ? EAGAIN : sendmsg(w8.sock, &m, MSG_ZEROCOPY | MSG_DONTWAIT) < 0 ? errno : 0;
        if (e == ECONNREFUSED) continue;                    // (no one listening: the control connection decides)
        if (e == ENOBUFS || e == EAGAIN) { w8.full++; struct pollfd pf = { w8.sock, POLLOUT, 0 }; poll(&pf, 1, 1); usleep(100); continue; }
        if (e) { w8.err = e; break; }
        idle = 0; w8.zs++; w8.sent += n;
        pthread_mutex_lock(&w8.mu); w8.pos += io.iov_len; w8.next += n; pthread_mutex_unlock(&w8.mu);
    }
    return NULL;
}
static int w8_net_start(const struct sockaddr_in *dst, int from, int wb, uint32_t wbctl)  // from: a bound UDP socket to send
{                                                           // from (its port), or -1. wb: the whole band
    int one = 1, sb = 4 << 20;
    w8.seg = wb ? 1464 : 1444; w8.wb_on = wb; w8.wb_hi = wb && (wbctl & W8_C_HI);
    w8.nb = wb ? 178 * 183 * 128 : 90 * 361 * 128;          // (16 and 32 datagrams are whole bursts)
    if ((w8.sock = socket(AF_INET, SOCK_DGRAM, 0)) < 0) return -1;
    setsockopt(w8.sock, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one); setsockopt(w8.sock, SOL_SOCKET, SO_REUSEPORT, &one, sizeof one);
    if (from >= 0) { struct sockaddr_in a; socklen_t l = sizeof a; if (getsockname(from, (struct sockaddr *) &a, &l) == 0) (void) !bind(w8.sock, (struct sockaddr *) &a, l); }
    setsockopt(w8.sock, SOL_SOCKET, SO_SNDBUFFORCE, &sb, sizeof sb);
    if (setsockopt(w8.sock, SOL_SOCKET, SO_ZEROCOPY, &one, sizeof one) || setsockopt(w8.sock, IPPROTO_UDP, 103 /* UDP_SEGMENT */, &w8.seg, sizeof w8.seg) ||
        connect(w8.sock, (const struct sockaddr *) dst, sizeof *dst)) { const int e = errno; close(w8.sock); w8.sock = -1; errno = e; return -1; }
    w8_ctl(W8_C_NET | W8_C_WB | W8_C_TEST | W8_C_HI, (wb ? W8_C_WB : 0) | wbctl); usleep(200);     // (the filter settles on its half)
    w8.cfg[1] = w8.net_phys; w8.cfg[2] = w8.nb / 128 - 1; w8.cmd[W8_SEQ] = 0;
    w8.done = w8.pos = 0; w8.last = 0; w8.next = 0; w8.ow = w8.or = 0; w8.zs = w8.zd = 0; w8.err = 0;
    w8.sent = w8.jumps = w8.laps = w8.full = w8.copied = w8.maxlag = 0;
    w8_ctl(0, W8_C_NET); usleep(50);
    w8.run = 1;
    pthread_attr_t ta; pthread_attr_init(&ta); pthread_attr_setstacksize(&ta, 256 << 10);
    const int r = pthread_create(&w8.th, &ta, w8_sender, NULL); pthread_attr_destroy(&ta);
    if (r) { w8.run = 0; w8_ctl(W8_C_NET, 0); close(w8.sock); w8.sock = -1; errno = r; return -1; }
    return 0;
}
static void w8_net_stop(void)
{
    if (!w8.run && w8.sock < 0) return;
    w8.run = 0; pthread_join(w8.th, NULL);
    for (int i = 0; i < 300 && w8.zd != w8.zs; i++) { usleep(1000); w8_reap(); }    // the card may still be reading the ring
    w8_ctl(W8_C_NET, 0); close(w8.sock); w8.sock = -1; w8.wb_on = 0;
}
#define W8_OWNP 1432                                        // (12 more: no longer than w8.seg, or the kernel cuts it in two)
static int w8_net_send(const void *p, int len)              // a frame of our own as 'KOD1' datagrams, their numbers from the
{                                                           // FPGA: in one go, so that nothing comes between them
    const int k = (len + W8_OWNP - 1) / W8_OWNP;
    if (!w8.run || k < 1 || k > 31) return -1;
    pthread_mutex_lock(&w8.mu);
    if (w8.ow - w8.or + k > W8_OWNQ) { pthread_mutex_unlock(&w8.mu); return -1; }
    w8.cmd[W8_TAKE] = k; (void) w8.sts[0]; (void) w8.sts[0];    // (the read waits for the write; the number is there clocks later)
    const uint32_t s = w8.sts[W8S_TAKEN];
    for (int j = 0; j < k; j++) {
        const int i = w8.ow % W8_OWNQ, n = j < k - 1 ? W8_OWNP : len - W8_OWNP * j;
        const uint32_t h[3] = { 0x31444f4bu, s + j, (uint32_t) n << 16 | (j ? 0xffffu : 0) };     // (first: a frame starts at 0, or none)
        w8.own[i].seq = s + j; w8.own[i].len = 12 + n;
        memcpy(w8.own[i].b, h, 12); memcpy(w8.own[i].b + 12, (const char *) p + W8_OWNP * j, n); w8.ow++;
    }
    pthread_mutex_unlock(&w8.mu);
    return 0;
}
