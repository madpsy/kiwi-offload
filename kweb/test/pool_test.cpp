// The DSP's worker pool (src/pool.hpp): every piece done exactly once, also with pieces that share out work themselves;
// and the engines' output (audio, its times, waterfall rows) bit for bit the same shared out over 4 threads as on one.
// (build/arm/pool_test_tsan, make -C kweb tsan: the same under the thread sanitizer)
#include <atomic>
#include <cstdio>
#include <map>
#include <random>
#include "dsp.hpp"

static int fails = 0;
static void check(bool ok, const char *what) { printf("%s %s\n", ok ? "ok  " : "FAIL", what); if (!ok) fails++; }

struct Out { std::map<int, std::vector<int16_t>> pcm; std::map<int, std::vector<double>> t; std::vector<uint8_t> rows; };

// nsrc sources of different widths, nv VFOs each (every mode in turn), in passes of ~8 ms, retuned half-way
static std::vector<Out> engines(Pool *pool, int nsrc, int nv, double secs)
{
    static const double fs[] = { 65231.5, 129600.0, 250626.3, 521000.0, 1016470.6 };
    static const Mode modes[] = { Mode::USB, Mode::LSB, Mode::CW, Mode::AM, Mode::NFM, Mode::SAM, Mode::SAMS, Mode::IQ };
    std::vector<Out> out((size_t) nsrc); std::vector<Engine> e((size_t) nsrc);
    std::vector<std::vector<int16_t>> iq((size_t) nsrc);
    for (int s = 0; s < nsrc; s++) {
        Out &o = out[(size_t) s]; Engine &E = e[(size_t) s]; const double f = fs[s % 5];
        E.pool = pool;
        for (int v = 0; v < nv; v++) { o.pcm[v]; o.t[v]; }                  // (made first: the callbacks only look them up)
        E.on_audio = [&o](int id, const int16_t *p, int n, int ch, double t, double) { auto &x = o.pcm.at(id); x.insert(x.end(), p, p + n * ch); o.t.at(id).push_back(t); };
        E.on_narrow_row = [&o](const uint8_t *c, int n, double, double) { o.rows.insert(o.rows.end(), c, c + n); };
        for (int v = 0; v < nv; v++) { Vfo *V = E.add_vfo(v); V->f_hz = 7.1e6 + f * 0.3 * ((v + 0.5) / nv - 0.5); V->mode = modes[(s + v) % 8]; mode_passband(V->mode, V->lo, V->hi); }
        std::mt19937 rng((unsigned) s + 1); std::normal_distribution<float> g(0.0f, 300.0f);
        iq[(size_t) s].resize(2 * (size_t) (f * secs));
        for (size_t n = 0; n < iq[(size_t) s].size() / 2; n++) { const double ph = 2 * M_PI * 0.01 * (double) n * (1 + s);
            iq[(size_t) s][2 * n] = (int16_t) (g(rng) + 3000 * cos(ph)); iq[(size_t) s][2 * n + 1] = (int16_t) (g(rng) + 3000 * sin(ph)); }
    }
    const int np = (int) (secs / 0.008);
    for (int p = 0; p < np; p++) {
        auto one = [&](int s) {
            Engine &E = e[(size_t) s]; const size_t n = iq[(size_t) s].size() / 2, a = n * (size_t) p / (size_t) np, b = n * (size_t) (p + 1) / (size_t) np;
            if (p == 0) E.set_input(fs[s % 5], 7.1e6);                      // (all at once: they design their filters together)
            if (p == np / 2) E.set_input(fs[(s + 1) % 5], 7.1e6);
            E.push(reinterpret_cast<const int16_t (*)[2]>(iq[(size_t) s].data()) + a, b - a);
        };
        if (pool) pool->run(nsrc, one); else for (int s = 0; s < nsrc; s++) one(s);
    }
    return out;
}

int main(int argc, char **argv)
{
    const double secs = argc > 1 ? atof(argv[1]) : 4;
    {
        Pool p; std::vector<int> order; p.start(1); p.run(5, [&](int i) { order.push_back(i); });
        check(p.threads() == 1 && order == std::vector<int>({ 0, 1, 2, 3, 4 }), "one thread: no workers, the pieces in order");
    }
    {
        Pool p; p.start(4); bool ok = p.threads() == 4;
        std::vector<std::atomic<int>> hit(400);
        for (int r = 0; r < 3000; r++) {
            const int n = r % 20, m = r % 7;
            for (auto &h : hit) h = 0;
            p.run(n, [&](int i) { hit[(size_t) (i * 20)]++; p.run(m, [&](int k) { hit[(size_t) (i * 20 + 1 + k)]++; }); });
            for (int i = 0; i < 20; i++) for (int k = 0; k < 20; k++) if (hit[(size_t) (i * 20 + k)] != (i < n && k <= m ? 1 : 0)) ok = false;
        }
        check(ok, "four threads: 3000 rounds, nested, each piece exactly once");
    }
    {
        Pool p; std::vector<int> order; p.start(4); p.share(false); p.run(5, [&](int i) { order.push_back(i); });
        std::atomic<int> n{0}; const bool one = p.sharing() == 1 && order == std::vector<int>({ 0, 1, 2, 3, 4 });
        p.share(true); p.run(100, [&](int) { n++; });
        check(one && p.sharing() == 4 && n == 100, "not sharing: in order on one thread; then shared again");
    }
    Pool p; p.start(4);
    const auto b = engines(&p, 7, 4, secs), a = engines(nullptr, 7, 4, secs);   // (the pool first: what is made once and kept, it makes)
    bool pcm = true, t = true, rows = true; size_t n = 0, nr = 0;
    for (size_t s = 0; s < a.size(); s++) { pcm &= a[s].pcm == b[s].pcm; t &= a[s].t == b[s].t; rows &= a[s].rows == b[s].rows;
        for (auto &kv : a[s].pcm) { n += kv.second.size(); if (kv.second.empty()) pcm = false; } nr += a[s].rows.size(); }
    printf("     7 sources x 4 VFOs: %zu audio samples, %zu row bins\n", n, nr);
    check(pcm, "the audio is the same on 4 threads"); check(t, "its times are the same"); check(rows && nr, "the waterfall rows are the same");
    return fails != 0;
}
