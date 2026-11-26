// A C API over ubersdr_wsprd's decoders (vendor/wsprd), for ko-decode's Rust side: FT8, FT4 and FT2 periods on
// 12 kS/s audio, with FT8's neural network (ONNX Runtime, loaded at run time from the library krec ships).
#include <cmath>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>

#include "cw_nn.h"
#include "cw_nn_stream.h"
#include "ft2.h"
#include "ft4.h"
#include "ft8.h"
#include "ft8_nn.h"
#include "wsprd.h"

extern "C" {

struct kd_decode {
    int snr;
    float dt;
    float freq;
    int nap;
    float qual;
    char msg[40];
};

namespace {
std::mutex nn_mu;
// One network, shared by every decoder (NnMetric is thread-safe). Never destroyed: it lives as long as the program,
// and a C++ static's destructor would run after ONNX Runtime has torn down its own state at exit (a crash then).
std::shared_ptr<ft8::NnMetric>& nn = *new std::shared_ptr<ft8::NnMetric>();

struct Ft {
    int mode;  // 0 FT8, 1 FT4, 2 FT2
    std::unique_ptr<ft8::Decoder> f8;
    std::unique_ptr<ft4::Decoder> f4;
    std::unique_ptr<ft2::Decoder> f2;
};

void copy_err(const std::string& e, char* err, int len) {
    if (err && len > 0) {
        std::strncpy(err, e.c_str(), len - 1);
        err[len - 1] = 0;
    }
}
int put(const std::vector<ft8::Decode>& v, kd_decode* out, int max, int at) {
    for (const auto& d : v) {
        if (at >= max) break;
        kd_decode& o = out[at++];
        o.snr = d.snr;
        o.dt = d.dt;
        o.freq = d.freq;
        o.nap = d.nap;
        o.qual = d.qual;
        std::string m = d.msg37;
        while (!m.empty() && m.back() == ' ') m.pop_back();
        std::strncpy(o.msg, m.c_str(), sizeof o.msg - 1);
        o.msg[sizeof o.msg - 1] = 0;
    }
    return at;
}
}  // namespace

// The neural network: ONNX Runtime's library at lib (a path; empty: beside the program, then the system's) and the
// model's bytes. 1 if ready, else 0 with why in err.
int kd_nn_load(const char* lib, const void* model, size_t size, char* err, int errlen) {
    std::lock_guard<std::mutex> g(nn_mu);
    if (nn) return 1;
    if (lib && *lib) ft8::NnMetric::use_library(lib);
    std::string e;
    auto m = ft8::NnMetric::open_memory(model, size, e);
    if (!m) {
        copy_err(e, err, errlen);
        return 0;
    }
    nn = std::move(m);
    return 1;
}
int kd_nn_ready() {
    std::lock_guard<std::mutex> g(nn_mu);
    return nn ? 1 : 0;
}

void* kd_ft_new(int mode) {
    auto* f = new Ft{mode, nullptr, nullptr, nullptr};
    if (mode == 0) f->f8 = std::make_unique<ft8::Decoder>();
    else if (mode == 1) f->f4 = std::make_unique<ft4::Decoder>();
    else f->f2 = std::make_unique<ft2::Decoder>();
    return f;
}
void kd_ft_free(void* h) { delete static_cast<Ft*>(h); }

// One period (FT8 15 s, FT4 7.5 s, FT2 3.75 s) of 12 kS/s audio in 16-bit units, starting on the period's boundary;
// nutc its start (HHMMSS); depth 1-3; use_nn: FT8 with the network (if loaded) at that level (0: none). The decodes go to out (at most max);
// returns how many.
// take: samples the period's decode reads (0: jt9a's, as WSJT-X live; FT8's jt9 -8 file mode reads 172,800).
int kd_ft_period(void* h, const float* s, size_t n, int nutc, int depth, int fa, int fb, int use_nn, size_t take, kd_decode* out, int max) {
    Ft* f = static_cast<Ft*>(h);
    ft8::Params p;
    p.ndepth = depth;
    p.nfa = fa;
    p.nfb = fb;
    // The subtraction's smoothing at a low rate, as ubersdr-skimmer always decodes: WSJT-X's decodes for less CPU
    // (ft8.h's Params; FT4's and FT2's too)
    p.fast_subtract = true;
    if (use_nn > 0 && f->mode == 0) {
        std::lock_guard<std::mutex> g(nn_mu);
        p.nn = nn;
        p.nn_level = use_nn;  // 1 (the skimmer's default) or 2
    }
    int k = 0;
    if (f->mode == 0) {
        auto r = take ? f->f8->period(s, n, nutc, p, take) : f->f8->period(s, n, nutc, p);
        k = put(r.c41.decodes, out, max, k);
        k = put(r.c47.decodes, out, max, k);
        k = put(r.c50.decodes, out, max, k);
    } else if (f->mode == 1) {
        k = put((take ? f->f4->period(s, n, nutc, p, take) : f->f4->period(s, n, nutc, p)).c.decodes, out, max, k);
    } else {
        k = put((take ? f->f2->period(s, n, nutc, p, take) : f->f2->period(s, n, nutc, p)).c.decodes, out, max, k);
    }
    return k;
}

// ---- WSPR: wsprd's decoder on a period of 12 kS/s audio, with the skimmer's depth (wsprd -C 500 -o 4 -d) and its wide
// search (-w)

struct kd_wspr {
    float snr;
    float dt;
    double freq_hz;
    float drift;
    char msg[48];
};

void* kd_wspr_new(int osd) {
    wsprd::Options o;
    o.maxcycles = 500;
    o.ndepth = osd;
    // wsprd -w: the candidates searched +-150 Hz round 1500 Hz (its default +-110): a receiver whose clock is a few ppm
    // off (a Kiwi without GPS: 3.8 ppm is 80 Hz on 15 m) puts WSPR's 200 Hz slot partly outside +-110
    o.fmin = -150;
    o.fmax = 150;
    o.more_candidates = true;
    return new wsprd::Decoder(o);
}
void kd_wspr_free(void* h) { delete static_cast<wsprd::Decoder*>(h); }
// A WSPR-2 period: samples in 16-bit units from the period's start (114 s are read), the dial (Hz), the period's
// start as YYMMDD and HHMM. Decodes to out (at most max); returns how many.
int kd_wspr_period(void* h, const float* s, size_t n, double dial_hz, const char* date, const char* hhmm, kd_wspr* out, int max) {
    auto* d = static_cast<wsprd::Decoder*>(h);
    d->options().dialfreq = dial_hz / 1e6;
    std::vector<float> x(s, s + n);
    for (auto& v : x) v /= 32768.0f;
    wsprd::Result r = d->decode_wav(x.data(), x.size(), date, hhmm);
    int k = 0;
    for (const auto& w : r.decodes) {
        if (k >= max) break;
        kd_wspr& o = out[k++];
        o.snr = w.snr;
        o.dt = w.dt;
        o.freq_hz = w.freq * 1e6;
        o.drift = w.drift;
        std::strncpy(o.msg, w.message.c_str(), sizeof o.msg - 1);
        o.msg[sizeof o.msg - 1] = 0;
    }
    return k;
}

// ---- CW: UberSDR's morse panel's decoder (the skimmer's cw-decoder): the CW network reading audio as it comes

namespace {
std::mutex cw_mu;
std::shared_ptr<skimmer::CwNn>& cw_nn = *new std::shared_ptr<skimmer::CwNn>();  // (never destroyed: see nn)
bool cw_ort = false;
struct Cw {
    std::shared_ptr<skimmer::CwNn> nn;  // held while the stream lives
    skimmer::CwNnStream stream;
    Cw(std::shared_ptr<skimmer::CwNn> n, double rate, double pitch) : nn(std::move(n)), stream(*nn, rate, true, pitch) {}
};
void give(const std::string& s, char* out, int len) {
    if (!out || len <= 0) return;
    std::strncpy(out, s.c_str(), len - 1);
    out[len - 1] = 0;
}
}  // namespace

// The CW network (the wide model's bytes): through ONNX Runtime (the library given to kd_nn_load, or at lib here),
// else the model's forward pass built in (the same text, more CPU), as cw-decoder does. 1 ONNX Runtime, 2 built-in,
// 0 failed (why in err).
int kd_cw_load(const char* lib, const void* model, size_t size, char* err, int errlen) {
    std::lock_guard<std::mutex> g(cw_mu);
    if (cw_nn) return cw_ort ? 1 : 2;
    if (lib && *lib) ft8::NnMetric::use_library(lib);
    std::string e;
    auto m = skimmer::CwNn::open_memory(model, size, e, skimmer::CwNn::Engine::OnnxRuntime);
    cw_ort = m != nullptr;
    if (!m) {
        std::string e2;
        m = skimmer::CwNn::open_memory(model, size, e2, skimmer::CwNn::Engine::Own);
        if (!m) {
            copy_err(e + "; " + e2, err, errlen);
            return 0;
        }
        copy_err(e, err, errlen);  // (why ONNX Runtime wasn't used)
    }
    cw_nn = std::move(m);
    return cw_ort ? 1 : 2;
}

// A decoder for audio at rate Hz; pitch: only a note there (about ±100 Hz), 0: any 400-1200 Hz. Null if the network
// isn't loaded.
void* kd_cw_new(double rate, double pitch) {
    std::shared_ptr<skimmer::CwNn> n;
    {
        std::lock_guard<std::mutex> g(cw_mu);
        n = cw_nn;
    }
    if (!n || rate < skimmer::CwNn::RATE) return nullptr;
    return new Cw(n, rate, pitch);
}
void kd_cw_free(void* h) { delete static_cast<Cw*>(h); }
// More audio (±1.0): the text it settles goes to out (from the second word on, a word starts with a space) and its
// confidence to sure (a digit a character, '0' under 10% to '9' 90% or more). Returns the settled text's length.
int kd_cw_push(void* h, const float* x, size_t n, char* out, char* sure, int len) {
    Cw* c = static_cast<Cw*>(h);
    std::string t = c->stream.push(x, n);
    give(t, out, len);
    give(c->stream.sure(), sure, len);
    return static_cast<int>(t.size());
}
// The end of the audio: the rest, settled.
int kd_cw_finish(void* h, char* out, char* sure, int len) {
    Cw* c = static_cast<Cw*>(h);
    std::string t = c->stream.finish();
    give(t, out, len);
    give(c->stream.sure(), sure, len);
    return static_cast<int>(t.size());
}
// What follows the settled text as it now reads (may still change).
void kd_cw_pending(void* h, char* out, int len) { give(static_cast<Cw*>(h)->stream.pending(), out, len); }
// The note (Hz, in the audio) and speed (WPM) of the last few seconds; 0 when it can't tell.
void kd_cw_signal(void* h, double* pitch, double* wpm) {
    auto s = static_cast<Cw*>(h)->stream.signal();
    *pitch = s.pitch_hz;
    *wpm = s.wpm;
}
void kd_cw_reset(void* h) { static_cast<Cw*>(h)->stream.reset(); }

}  // extern "C"
