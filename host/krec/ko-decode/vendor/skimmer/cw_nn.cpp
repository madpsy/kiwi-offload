// cw_nn.h: the CW neural network through ONNX Runtime's C API (ft8_nn.h's
// loader). The input is made as the network was trained on: a Hann-windowed
// 256-point spectrogram of the audio (reflect-padded by 128 at each end) every
// 48 samples, the magnitudes of bins 63-65, divided by the window's noise (the
// 90th percentile of all values over the Rayleigh factor) and log1p'd. The
// output is read as the network's own reader does for a whole window: log
// softmax, each character class spread one frame either side (blank not),
// log softmax again, then greedy CTC, a run of 67 or more blank frames between
// two characters a word space.
#include "cw_nn.h"

#include <algorithm>
#include <cmath>

#include "cw_nn_net.h"
#include "ft8_nn.h"

#ifndef __EMSCRIPTEN__
#include "onnxruntime_c_api.h"
#endif

namespace skimmer {

namespace {

constexpr int FFT = 256, HOP = CwNn::HOP;
// The models' bins, 12.5 Hz apart, centred on the signal's 800 Hz (bin 64):
// the narrow one's 63..65 (787.5..812.5 Hz), the wide one's 32..96
// (400..1200 Hz). The tables cover the widest.
constexpr int BIN_CENTRE = 64, MOST_BINS = 65, BIN_LOW = BIN_CENTRE - MOST_BINS / 2;
constexpr int BINS = 3;  // the narrow model's, spectrogram_baseband's
constexpr int CLASSES = 42, BLANK = 41, SPACE = 40;
constexpr int WORD_BLANKS = 67;  // ceil(134 hops / the output's stride of 2)
constexpr size_t END_FRAMES = 12;  // 0.36 s of silence at a piece's end: the over's end (a letter is marked a little
                                   // after it ends, so less than the silence the skimmer waits for before reading)
constexpr size_t EDGE_FRAMES = 40; // 1.2 s: how near a piece's end its last gap is not trusted
constexpr int STRIDE = CwNn::STRIDE;  // output frames are two hops apart
constexpr double QUANTILE = 0.9;
// The network's characters, by class (40 is a space, 41 the blank).
constexpr char CHARS[] = ",./0123456789?ABCDEFGHIJKLMNOPQRSTUVWXYZ ";

struct Twiddles {
    float c[MOST_BINS][FFT], s[MOST_BINS][FFT], w[FFT];
    Twiddles() {
        for (int n = 0; n < FFT; ++n) {
            w[n] = static_cast<float>(0.5 - 0.5 * std::cos(2.0 * M_PI * n / FFT));  // np.hanning(257)[:-1]
            for (int b = 0; b < MOST_BINS; ++b) {
                const double a = -2.0 * M_PI * (BIN_LOW + b) * n / FFT;
                c[b][n] = static_cast<float>(std::cos(a));
                s[b][n] = static_cast<float>(std::sin(a));
            }
        }
    }
};

}  // namespace


std::vector<float> CwNn::spectrogram(const float* audio, size_t n, size_t& frames) {
    return spectrogram(audio, n, frames, BINS);
}

void CwNn::frame_magnitudes(const float* samples, int bins, float* out) {
    static const Twiddles tw;
    const int first = BIN_CENTRE - bins / 2 - BIN_LOW;
    float x[FFT];
    for (int k = 0; k < FFT; ++k) x[k] = samples[k] * tw.w[k];
    for (int b = 0; b < bins; ++b) {
        double re = 0, im = 0;
        for (int k = 0; k < FFT; ++k) {
            re += static_cast<double>(x[k]) * tw.c[first + b][k];
            im += static_cast<double>(x[k]) * tw.s[first + b][k];
        }
        out[b] = static_cast<float>(std::hypot(re, im));
    }
}

std::vector<float> CwNn::spectrogram(const float* audio, size_t n, size_t& frames, int bins) {
    frames = 0;
    if (n < static_cast<size_t>(FFT) || bins < 1 || bins > MOST_BINS || bins % 2 == 0) return {};
    // Reflect-padded, as numpy's "reflect": x[pad - i] for the start, x[n - 2 - i] past the end.
    const size_t pad = FFT / 2, len = n + 2 * pad;
    const auto at = [&](size_t i) -> float {
        if (i < pad) return audio[pad - i];
        if (i >= pad + n) return audio[n - 2 - (i - pad - n)];
        return audio[i - pad];
    };
    frames = 1 + (len - FFT) / HOP;
    const size_t width = static_cast<size_t>(bins);
    std::vector<float> s(frames * width);
    float x[FFT];
    for (size_t f = 0; f < frames; ++f) {
        const size_t from = f * HOP;
        if (from >= pad && from + FFT <= pad + n) {
            frame_magnitudes(audio + (from - pad), bins, &s[f * width]);
            continue;
        }
        for (int k = 0; k < FFT; ++k) x[k] = at(from + static_cast<size_t>(k));
        frame_magnitudes(x, bins, &s[f * width]);
    }
    normalise_spectrogram(s);
    return s;
}

// Normalised to the noise: the 90th percentile over the Rayleigh factor, and
// at least a thousandth of the peak (and 1e-5).
void CwNn::normalise_spectrogram(std::vector<float>& s) {
    if (s.empty()) return;
    std::vector<float> sorted(s);
    std::sort(sorted.begin(), sorted.end());
    const double rayleigh = std::sqrt(-2.0 * std::log(1.0 - QUANTILE));
    const double noise = std::max({static_cast<double>(sorted[static_cast<size_t>(std::floor(QUANTILE * (sorted.size() - 1)))]) / rayleigh,
                                   static_cast<double>(sorted.back()) * 1e-3, 1e-5});
    const float inv = static_cast<float>(1.0 / noise);
    for (float& v : s) v = std::log1p(v * inv);
}

std::vector<float> CwNn::spectrogram_baseband(const std::complex<float>* y, size_t n, size_t& frames) {
    // The audio's spectrogram, bins 63-65 of a 256-point Hann transform at
    // 3200 Hz every 48 samples, is the signal's own at -12.5, 0 and +12.5 Hz
    // over the same 80 ms every 15 ms: at BASE_RATE, 48 samples every 9.
    constexpr int W = BASE_RATE * FFT / RATE, H = BASE_RATE * HOP / RATE;  // 48, 9
    frames = 0;
    if (n < static_cast<size_t>(W)) return {};
    struct Tw {
        float w[W];
        std::complex<float> e[BINS][W];
        Tw() {
            for (int k = 0; k < W; ++k) {
                w[k] = static_cast<float>(0.5 - 0.5 * std::cos(2.0 * M_PI * k / W));
                for (int b = 0; b < BINS; ++b)
                    e[b][k] = std::complex<float>(std::polar(1.0, -2.0 * M_PI * (b - 1) * (static_cast<double>(RATE) / FFT) * k / BASE_RATE));
            }
        }
    };
    static const Tw tw;
    const size_t pad = W / 2, len = n + 2 * pad;
    const auto at = [&](size_t i) -> std::complex<float> {
        if (i < pad) return y[pad - i];
        if (i >= pad + n) return y[n - 2 - (i - pad - n)];
        return y[i - pad];
    };
    frames = 1 + (len - W) / H;
    std::vector<float> s(frames * BINS);
    std::complex<float> x[W];
    for (size_t f = 0; f < frames; ++f) {
        for (int k = 0; k < W; ++k) x[k] = at(f * H + static_cast<size_t>(k)) * tw.w[k];
        for (int b = 0; b < BINS; ++b) {
            std::complex<float> acc = 0;
            for (int k = 0; k < W; ++k) acc += x[k] * tw.e[b][k];
            s[f * BINS + b] = std::abs(acc);
        }
    }
    normalise_spectrogram(s);
    return s;
}

std::string CwNn::read_ctc(const std::vector<float>& logits, size_t frames, size_t* upto_frame, size_t from_frame) {
    if (upto_frame) *upto_frame = frames;
    if (frames == 0 || logits.size() < frames * CLASSES) return "";
    const auto log_softmax = [](float* row) {
        float peak = row[0];
        for (int c = 1; c < CLASSES; ++c) peak = std::max(peak, row[c]);
        double sum = 0;
        for (int c = 0; c < CLASSES; ++c) sum += std::exp(static_cast<double>(row[c] - peak));
        const float off = peak + static_cast<float>(std::log(sum));
        for (int c = 0; c < CLASSES; ++c) row[c] -= off;
    };
    std::vector<float> lp(logits.begin(), logits.begin() + static_cast<std::ptrdiff_t>(frames * CLASSES));
    for (size_t f = 0; f < frames; ++f) log_softmax(&lp[f * CLASSES]);
    // Each character class the most of itself one frame either side; the blank as it was.
    std::vector<float> d(lp.size());
    for (size_t f = 0; f < frames; ++f) {
        for (int c = 0; c < CLASSES; ++c) {
            float m = lp[f * CLASSES + c];
            if (c != BLANK) {
                if (f > 0) m = std::max(m, lp[(f - 1) * CLASSES + c]);
                if (f + 1 < frames) m = std::max(m, lp[(f + 1) * CLASSES + c]);
            }
            d[f * CLASSES + c] = m;
        }
        log_softmax(&d[f * CLASSES]);
    }
    std::vector<int> idx(frames);
    for (size_t f = 0; f < frames; ++f) {
        const float* row = &d[f * CLASSES];
        idx[f] = static_cast<int>(std::max_element(row, row + CLASSES) - row);
    }
    // A long run of blanks between two characters is a word space.
    int previous = -1;
    for (size_t f = 0; f < frames;) {
        if (idx[f] != BLANK) {
            previous = idx[f];
            ++f;
            continue;
        }
        const size_t start = f;
        while (f < frames && idx[f] == BLANK) ++f;
        const int following = f < frames ? idx[f] : -1;
        if (static_cast<int>(f - start) >= WORD_BLANKS && previous != -1 && previous != SPACE && following >= 0 &&
            following != SPACE)
            std::fill(idx.begin() + static_cast<std::ptrdiff_t>(start), idx.begin() + static_cast<std::ptrdiff_t>(f), SPACE);
    }
    // An over still going: read only up to the last word gap that has a
    // character after it, the rest left for the next piece. A word gap is
    // the network's space (or the long silence read as one above): a letter
    // is one frame, with some 20 to 35 blank ones between a word's letters.
    // Not within EDGE_FRAMES of the end: there the network has not heard what
    // follows, and takes a letter being sent for a word's end.
    // If it ends in END_FRAMES of silence the over has ended, as far as the
    // network hears: all of it is read.
    size_t trailing = 0;
    while (trailing < frames && (idx[frames - 1 - trailing] == BLANK || idx[frames - 1 - trailing] == SPACE)) ++trailing;
    if (upto_frame && trailing < END_FRAMES) {
        size_t cut = frames, run = 0;
        bool space = false, after = false;
        for (size_t f = frames; f-- > 0;) {
            const bool gap = idx[f] == BLANK || idx[f] == SPACE;
            if (!gap) {
                if (after && (space || run >= static_cast<size_t>(WORD_BLANKS)) && f + run + EDGE_FRAMES <= frames) {
                    // Midway between the two words' nearest marks: the
                    // next piece is read with a lead-in and its letters
                    // marked before here left out (from_frame), so the
                    // boundary need only fall between those two marks.
                    cut = f + 1 + run / 2;
                    break;
                }
                after = true;
                run = 0;
                space = false;
            } else {
                ++run;
                space = space || idx[f] == SPACE;
            }
        }
        if (cut < frames) {
            *upto_frame = cut;
            frames = cut;
        }
    }
    // Greedy CTC: a change of class starts a character; blanks separate repeats.
    std::string out;
    bool pending_space = false;
    int prev = -1;
    for (size_t f = 0; f < frames; ++f) {
        const int c = idx[f];
        if (c == BLANK) {
            prev = -1;
            continue;
        }
        if (c == prev) continue;
        prev = c;
        if (f < from_frame) continue;  // the lead-in's
        if (c == SPACE) {
            if (!out.empty()) pending_space = true;
            continue;
        }
        if (pending_space) {
            out += ' ';
            pending_space = false;
        }
        out += CHARS[c];
    }
    return out;
}

struct CwNn::Impl {
    std::unique_ptr<CwNet> own;  // the forward pass here, or ONNX Runtime's:
#ifndef __EMSCRIPTEN__
    const OrtApi* api = nullptr;
    OrtEnv* env = nullptr;
    OrtSession* sess = nullptr;
    OrtMemoryInfo* mem = nullptr;
    ~Impl() {
        if (!api) return;
        if (mem) api->ReleaseMemoryInfo(mem);
        if (sess) api->ReleaseSession(sess);
        if (env) api->ReleaseEnv(env);
    }
    bool check(OrtStatus* st, std::string* err) const {
        if (!st) return true;
        if (err) *err = api->GetErrorMessage(st);
        api->ReleaseStatus(st);
        return false;
    }
#endif
    int bins = BINS;
};

std::unique_ptr<CwNn> CwNn::open_memory(const void* data, size_t size, std::string& err, Engine engine) {
    std::unique_ptr<CwNn> m(new CwNn);
    m->p_ = std::make_unique<Impl>();
    Impl& p = *m->p_;
#ifdef __EMSCRIPTEN__
    engine = Engine::Own;
#endif
    if (engine == Engine::Own) {
        p.own = CwNet::open(data, size, err);
        if (!p.own) return nullptr;
        p.bins = p.own->bins();
        return m;
    }
#ifndef __EMSCRIPTEN__
    p.api = ::ft8::ort_api_shared(err);
    if (!p.api) return nullptr;
    OrtSessionOptions* so = nullptr;
    // One thread, not spinning: a busy band runs it for many tracks, and a
    // spinning pool costs far more CPU than the network itself.
    bool ok = p.check(p.api->CreateEnv(ORT_LOGGING_LEVEL_WARNING, "cw", &p.env), &err) &&
              p.check(p.api->CreateSessionOptions(&so), &err) &&
              p.check(p.api->SetIntraOpNumThreads(so, 1), &err) &&
              p.check(p.api->SetInterOpNumThreads(so, 1), &err) &&
              p.check(p.api->AddSessionConfigEntry(so, "session.intra_op.allow_spinning", "0"), &err) &&
              p.check(p.api->SetSessionGraphOptimizationLevel(so, ORT_ENABLE_ALL), &err) &&
              p.check(p.api->CreateSessionFromArray(p.env, data, size, so, &p.sess), &err) &&
              p.check(p.api->CreateCpuMemoryInfo(OrtArenaAllocator, OrtMemTypeDefault, &p.mem), &err);
    if (so) p.api->ReleaseSessionOptions(so);
    if (!ok) return nullptr;
    // Its input's width: the model's bins.
    OrtTypeInfo* ti = nullptr;
    const OrtTensorTypeAndShapeInfo* tsi = nullptr;
    int64_t shape[4] = {0, 0, 0, 0};
    size_t dims = 0;
    if (p.check(p.api->SessionGetInputTypeInfo(p.sess, 0, &ti), &err) &&
        p.check(p.api->CastTypeInfoToTensorInfo(ti, &tsi), &err) && p.check(p.api->GetDimensionsCount(tsi, &dims), &err) &&
        dims == 4 && p.check(p.api->GetDimensions(tsi, shape, 4), &err) && shape[3] > 0)
        p.bins = static_cast<int>(shape[3]);
    if (ti) p.api->ReleaseTypeInfo(ti);
    return m;
#else
    err = "no engine";
    return nullptr;
#endif
}

CwNn::~CwNn() = default;

int CwNn::bins() const { return p_->bins; }

std::string CwNn::decode(const float* audio, size_t n, size_t* upto, size_t skip) const {
    if (upto) *upto = n;
    const size_t most = static_cast<size_t>(MAX_S * RATE);
    size_t skipped = 0;
    if (n > most) {
        skipped = n - most;
        audio += skipped;
        n = most;
    }
    size_t frames = 0;
    std::vector<float> spec = spectrogram(audio, n, frames, p_->bins);
    return run(spec, frames, n, skipped, static_cast<size_t>(HOP * STRIDE), upto, skip);
}

std::string CwNn::decode_baseband(const std::complex<float>* y, size_t n, size_t* upto, size_t skip) const {
    if (upto) *upto = n;
    if (p_->bins != BINS) return "";  // the narrow model's three bins only
    const size_t most = static_cast<size_t>(MAX_S * BASE_RATE);
    size_t skipped = 0;
    if (n > most) {
        skipped = n - most;
        y += skipped;
        n = most;
    }
    size_t frames = 0;
    std::vector<float> spec = spectrogram_baseband(y, n, frames);
    return run(spec, frames, n, skipped, static_cast<size_t>(BASE_RATE * HOP / RATE * STRIDE), upto, skip);
}

std::vector<float> CwNn::log_probs(std::vector<float>& spec, size_t frames, size_t& out_frames) const {
    out_frames = 0;
    if (!frames) return {};
    const Impl& p = *p_;
    if (p.own) return p.own->run(spec.data(), frames, out_frames);
#ifndef __EMSCRIPTEN__
    const int64_t shape[4] = {1, 1, static_cast<int64_t>(frames), p.bins};
    const char* in_names[] = {"spectrogram"};
    const char* out_names[] = {"log_probs"};
    OrtValue *in = nullptr, *res = nullptr;
    bool ok = p.check(p.api->CreateTensorWithDataAsOrtValue(p.mem, spec.data(), sizeof(float) * spec.size(), shape, 4,
                                                            ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT, &in),
                      nullptr) &&
              p.check(p.api->Run(p.sess, nullptr, in_names, &in, 1, out_names, 1, &res), nullptr);
    std::vector<float> out;
    if (ok) {
        OrtTensorTypeAndShapeInfo* info = nullptr;
        size_t dims = 0;
        int64_t oshape[3] = {0, 0, 0};
        float* o = nullptr;
        ok = p.check(p.api->GetTensorTypeAndShape(res, &info), nullptr) &&
             p.check(p.api->GetDimensionsCount(info, &dims), nullptr) && dims == 3 &&
             p.check(p.api->GetDimensions(info, oshape, 3), nullptr) && oshape[2] == CLASSES &&
             p.check(p.api->GetTensorMutableData(res, reinterpret_cast<void**>(&o)), nullptr);
        if (info) p.api->ReleaseTensorTypeAndShapeInfo(info);
        if (ok) {
            out_frames = static_cast<size_t>(oshape[1]);
            out.assign(o, o + out_frames * CLASSES);
        }
    }
    if (in) p.api->ReleaseValue(in);
    if (res) p.api->ReleaseValue(res);
    return out;
#else
    return {};
#endif
}

std::string CwNn::run(std::vector<float>& spec, size_t frames, size_t n, size_t skipped, size_t per_frame, size_t* upto,
                      size_t skip) const {
    size_t of = 0;
    const std::vector<float> lp = log_probs(spec, frames, of);
    if (!of) return "";
    size_t cut = of;
    const size_t from = skip > skipped ? (skip - skipped) / per_frame : 0;
    std::string text = read_ctc(lp, of, upto ? &cut : nullptr, from);
    if (upto && cut < of) *upto = skipped + std::min(n, cut * per_frame);
    return text;
}

}  // namespace skimmer
