// cw_nn_stream.h: the model's stream reader, step for step: windows every
// STEP_S from 2 s of audio on, each from 4 s before the settled frames (at
// most 12 s long); per-frame log-probabilities (each character's spread one
// frame either side, as cw_nn.cpp's reader) blended with weights rising
// over 2 s from a window's start and 1 s to its end (smoothstep, at least
// 1e-3), the start of the stream and a final window's end weighted fully;
// frames 1.5 s or more from a window's end settled (past the 1 s ramp). The audio is brought to
// 3200 Hz by linear interpolation.
#include "cw_nn_stream.h"

#include <algorithm>
#include <cmath>
#include <complex>
#include <limits>

namespace skimmer {

namespace {

constexpr int CLASSES = 42, BLANK = 41, SPACE = 40;
constexpr char CHARS[] = ",./0123456789?ABCDEFGHIJKLMNOPQRSTUVWXYZ ";
constexpr size_t HOP = static_cast<size_t>(CwNn::HOP * CwNn::STRIDE);  // samples an output frame
constexpr double FPS = static_cast<double>(CwNn::RATE) / HOP;
constexpr size_t MAX_SEGMENT = static_cast<size_t>(12.0 * CwNn::RATE);
constexpr size_t MIN_PENDING = static_cast<size_t>(2.0 * CwNn::RATE);
constexpr size_t STEP = static_cast<size_t>(CwNnStream::STEP_S * CwNn::RATE);
constexpr size_t WORD_FRAMES = 67;  // ceil(134 hops / 2)
constexpr double LEFT_RAMP_S = 2.0, RIGHT_RAMP_S = 1.0;
constexpr float MIN_WEIGHT = 1e-3f, UNCOVERED = -30.0f;
constexpr size_t NONE = std::numeric_limits<size_t>::max();

void log_softmax(float* row) {
    float peak = row[0];
    for (int c = 1; c < CLASSES; ++c) peak = std::max(peak, row[c]);
    float sum = 0;
    for (int c = 0; c < CLASSES; ++c) sum += std::exp(row[c] - peak);
    const float off = peak + std::log(sum);
    for (int c = 0; c < CLASSES; ++c) row[c] -= off;
}

double smoothstep(double v) {
    const double t = std::min(1.0, std::max(0.0, v));
    return t * t * (3.0 - 2.0 * t);
}

struct Lane {
    std::string text, sure;  // sure: a digit a character, its confidence
    bool leading_space;
};

// A confidence 0..1 as a digit, '0' (under 0.1) to '9' (0.9 or more).
char digit(float p) { return static_cast<char>('0' + std::min(9, std::max(0, static_cast<int>(p * 10.0f)))); }

template <typename It>
Lane lane_text(It first, It last, bool prepend_space) {
    Lane l{"", "", prepend_space};
    bool pending = false;
    for (It s = first; s != last; ++s) {
        if (s->c == SPACE) {
            if (l.text.empty()) l.leading_space = true;
            else pending = true;
            continue;
        }
        if (pending) {
            l.text += ' ';
            l.sure += '9';
            pending = false;
        }
        l.text += CHARS[s->c];
        l.sure += digit(s->p);
    }
    return l;
}

}  // namespace

CwNnStream::CwNnStream(const CwNn& nn, double rate, bool live, double lock_hz)
    : nn_(nn), rate_(rate), live_(live), next_end_(MIN_PENDING), lock_hz_(lock_hz) {
    // The anti-aliasing filter: a Blackman-windowed sinc, passing to 1400 Hz
    // and down by 2000 Hz (what is left between 1600 and 2000 folds to
    // 1200-1600 Hz, outside the network's 400-1200).
    if (rate_ > CwNn::RATE) {
        constexpr double PASS = 1400, STOP = 2000;
        size_t taps = static_cast<size_t>(std::ceil(5.5 * rate_ / (STOP - PASS))) | 1;
        const double fc = (PASS + STOP) / 2 / rate_;
        fir_.resize(taps);
        double sum = 0;
        for (size_t i = 0; i < taps; ++i) {
            const double m = static_cast<double>(i) - static_cast<double>(taps - 1) / 2;
            const double sinc = m == 0 ? 2 * fc : std::sin(2 * M_PI * fc * m) / (M_PI * m);
            const double a = 2 * M_PI * static_cast<double>(i) / static_cast<double>(taps - 1);
            fir_[i] = static_cast<float>(sinc * (0.42 - 0.5 * std::cos(a) + 0.08 * std::cos(2 * a)));
            sum += fir_[i];
        }
        for (float& c : fir_) c = static_cast<float>(c / sum);
        hist_.assign(taps - 1, 0.0f);
    }
    // The pitch lock: the note brought to 0 Hz, two running means (a null
    // from 300 Hz off, about 3 dB down at 100 Hz) keeping only it, and
    // put back where the network hears it: at its own note if the network
    // hears that, else at 800 Hz.
    if (lock_hz_ > 0) {
        lock_to_ = lock_hz_ >= 450 && lock_hz_ <= 1150 ? lock_hz_ : 800;
        lock_len_ = std::max<size_t>(1, static_cast<size_t>(std::lround(rate_ / 300)));
        ma1_.assign(lock_len_, 0);
        ma2_.assign(lock_len_, 0);
    }
}

// The pitch lock and the anti-aliasing filter on the input, in place.
void CwNnStream::filter(std::vector<float>& x) {
    if (lock_hz_ > 0) {
        const double w_in = 2 * M_PI * lock_hz_ / rate_, w_out = 2 * M_PI * lock_to_ / rate_;
        for (float& v : x) {
            const std::complex<float> y = v * std::complex<float>(std::polar(1.0, -lock_in_));
            acc1_ += y - ma1_[lock_i_];
            ma1_[lock_i_] = y;
            const std::complex<float> m1 = acc1_ / static_cast<float>(lock_len_);
            acc2_ += m1 - ma2_[lock_i_];
            ma2_[lock_i_] = m1;
            const std::complex<float> m2 = acc2_ / static_cast<float>(lock_len_);
            lock_i_ = (lock_i_ + 1) % lock_len_;
            v = 2.0f * (m2 * std::complex<float>(std::polar(1.0, lock_out_))).real();
            lock_in_ = std::fmod(lock_in_ + w_in, 2 * M_PI);
            lock_out_ = std::fmod(lock_out_ + w_out, 2 * M_PI);
        }
    }
    if (fir_.empty()) return;
    // hist_ (the last taps - 1 inputs) then x: each output from its taps.
    const size_t taps = fir_.size();
    std::vector<float> in(hist_);
    in.insert(in.end(), x.begin(), x.end());
    for (size_t i = 0; i < x.size(); ++i) {
        const float* p = &in[i];
        float acc = 0;
        for (size_t k = 0; k < taps; ++k) acc += p[k] * fir_[k];
        x[i] = acc;
    }
    hist_.assign(in.end() - static_cast<std::ptrdiff_t>(taps - 1), in.end());
}

void CwNnStream::reset() {
    in_n_ = 0;
    have_last_ = false;
    out_n_ = 0;
    audio_.clear();
    audio_base_ = 0;
    cache_.clear();
    have_.clear();
    cache_base_ = 0;
    next_end_ = MIN_PENDING;
    std::fill(hist_.begin(), hist_.end(), 0.0f);
    std::fill(ma1_.begin(), ma1_.end(), std::complex<float>{});
    std::fill(ma2_.begin(), ma2_.end(), std::complex<float>{});
    acc1_ = acc2_ = {};
    lock_i_ = 0;
    lock_in_ = lock_out_ = 0;
    row_base_ = covered_end_ = frozen_end_ = committed_end_ = 0;
    sums_.clear();
    weights_.clear();
    previous_ = 0;
    blank_frames_ = 0;
    has_committed_ = transcript_ = false;
    pending_.clear();
    sure_.clear();
    pending_sure_.clear();
}

// Linear interpolation, output sample k at input k * rate / 3200: made once
// the input sample after it has come.
void CwNnStream::resample(const float* raw, size_t n) {
    std::vector<float> filtered;
    const float* x = raw;
    if (lock_hz_ > 0 || !fir_.empty()) {
        filtered.assign(raw, raw + n);
        filter(filtered);
        x = filtered.data();
    }
    if (rate_ == CwNn::RATE) {
        audio_.insert(audio_.end(), x, x + n);
        out_n_ += n;
        return;
    }
    const double ratio = rate_ / CwNn::RATE;
    const double first = in_n_;  // x[0]'s index
    for (;;) {
        const double pos = static_cast<double>(out_n_) * ratio;
        const double left = std::floor(pos);
        if (left + 1 >= first + static_cast<double>(n)) break;
        const float a = left < first ? last_ : x[static_cast<size_t>(left - first)];
        const float b = x[static_cast<size_t>(left + 1 - first)];
        const float frac = static_cast<float>(pos - left);
        audio_.push_back(a * (1.0f - frac) + b * frac);
        ++out_n_;
    }
    if (n) {
        last_ = x[n - 1];
        have_last_ = true;
    }
    in_n_ += static_cast<double>(n);
}

std::string CwNnStream::push(const float* x, size_t n) {
    resample(x, n);
    sure_.clear();
    std::string out;
    if (live_)
        while (next_end_ + STEP < out_n_) next_end_ += STEP;
    while (next_end_ < out_n_) {
        const size_t start = std::max(context_start(),
                                      next_end_ > MAX_SEGMENT ? (next_end_ - MAX_SEGMENT + HOP - 1) / HOP : size_t{0});
        out += window(start, next_end_, false);
        next_end_ += STEP;
    }
    return out;
}

std::string CwNnStream::finish() {
    // The last input samples' outputs: the one past the end taken as the last.
    if (rate_ != CwNn::RATE && have_last_) {
        const double ratio = rate_ / CwNn::RATE;
        const auto total = static_cast<size_t>(std::llround(in_n_ / ratio));
        // Those left are the ones at the last input sample (its right-hand
        // neighbour taken as itself).
        for (; out_n_ < total; ++out_n_) audio_.push_back(last_);
    }
    sure_.clear();
    std::string out;
    for (;;) {
        const size_t start = context_start();
        const size_t end = std::min(out_n_, start * HOP + MAX_SEGMENT);
        const bool final = end >= out_n_;
        out += window(start, end, final);
        if (final) break;
    }
    return out;
}

// CwNn::spectrogram of the n samples from `from` (as the model's 3200 Hz
// samples are counted), its frames' magnitudes kept between windows: a frame
// clear of the window's ends (its reflected padding) is the same in every
// window that has it. The windows all start a whole number of output frames
// in, so their frames fall on one grid, 48 samples apart from sample 16.
std::vector<float> CwNnStream::spectrogram(size_t from, size_t n) {
    constexpr size_t FFT = 256, PAD = FFT / 2, STEP_IN = CwNn::HOP;
    if (n < FFT) return {};
    const size_t bins = static_cast<size_t>(nn_.bins()), frames = 1 + n / STEP_IN;
    const float* audio = audio_.data() + (from - audio_base_);
    std::vector<float> s(frames * bins);
    float x[FFT];
    for (size_t f = 0; f < frames; ++f) {
        const size_t at = f * STEP_IN;  // in the padded window
        float* row = &s[f * bins];
        if (at >= PAD && at - PAD + FFT <= n) {
            const size_t key = (from + at - PAD - 16) / STEP_IN;
            if (key < cache_base_) {  // (not kept: before the audio still held)
                CwNn::frame_magnitudes(audio + (at - PAD), nn_.bins(), row);
                continue;
            }
            const size_t i = key - cache_base_;
            if (i >= have_.size()) {
                have_.resize(i + 1, 0);
                cache_.resize((i + 1) * bins);
            }
            if (!have_[i]) {
                CwNn::frame_magnitudes(audio + (at - PAD), nn_.bins(), &cache_[i * bins]);
                have_[i] = 1;
            }
            std::copy_n(&cache_[i * bins], bins, row);
            continue;
        }
        // Reflect-padded, as numpy's "reflect".
        for (size_t k = 0; k < FFT; ++k) {
            const size_t p = at + k;
            x[k] = p < PAD ? audio[PAD - p] : p >= PAD + n ? audio[n - 2 - (p - PAD - n)] : audio[p - PAD];
        }
        CwNn::frame_magnitudes(x, nn_.bins(), row);
    }
    CwNn::normalise_spectrogram(s);
    return s;
}

std::string CwNnStream::window(size_t start_frame, size_t end_sample, bool final) {
    const size_t from = start_frame * HOP;
    std::vector<float> lp;
    size_t of = 0;
    if (from >= audio_base_ && end_sample > from && end_sample - audio_base_ <= audio_.size()) {
        std::vector<float> spec = spectrogram(from, end_sample - from);
        if (!spec.empty()) lp = nn_.log_probs(spec, spec.size() / static_cast<size_t>(nn_.bins()), of);
    }
    add_window(start_frame, lp, of, final);
    std::string text = take(final);
    // The audio before what the next window can start at is no longer needed.
    const size_t keep = context_start() * HOP;
    if (keep > audio_base_ && keep - audio_base_ <= audio_.size()) {
        audio_.erase(audio_.begin(), audio_.begin() + static_cast<std::ptrdiff_t>(keep - audio_base_));
        audio_base_ = keep;
        // And the frames kept before it.
        const size_t first = keep >= 16 ? (keep - 16 + CwNn::HOP - 1) / CwNn::HOP : 0;
        if (first > cache_base_) {
            const size_t drop = std::min(first - cache_base_, have_.size());
            have_.erase(have_.begin(), have_.begin() + static_cast<std::ptrdiff_t>(drop));
            cache_.erase(cache_.begin(), cache_.begin() + static_cast<std::ptrdiff_t>(drop * static_cast<size_t>(nn_.bins())));
            cache_base_ = first;
        }
    }
    return text;
}

void CwNnStream::add_window(size_t start_frame, const std::vector<float>& logits, size_t count, bool final) {
    if (count == 0) {
        if (final) frozen_end_ = covered_end_;
        return;
    }
    const size_t end_frame = start_frame + count;
    if (end_frame > row_base_ + weights_.size()) {
        const size_t rows = end_frame - row_base_;
        sums_.resize(rows * CLASSES, 0.0f);
        weights_.resize(rows, 0.0f);
    }
    // Log-probabilities, each character the most of itself a frame either side, again normalised.
    std::vector<float> lp(logits.begin(), logits.begin() + static_cast<std::ptrdiff_t>(count * CLASSES));
    for (size_t f = 0; f < count; ++f) log_softmax(&lp[f * CLASSES]);
    std::vector<float> d(lp.size());
    for (size_t f = 0; f < count; ++f) {
        for (int c = 0; c < CLASSES; ++c) {
            float m = lp[f * CLASSES + c];
            if (c != BLANK) {
                if (f > 0) m = std::max(m, lp[(f - 1) * CLASSES + c]);
                if (f + 1 < count) m = std::max(m, lp[(f + 1) * CLASSES + c]);
            }
            d[f * CLASSES + c] = m;
        }
        log_softmax(&d[f * CLASSES]);
    }
    const size_t first = frozen_end_ > start_frame ? frozen_end_ - start_frame : 0;
    for (size_t f = first; f < count; ++f) {
        const double left = start_frame == 0 ? 1e300 : static_cast<double>(f) / FPS;
        const double right = final ? 1e300 : static_cast<double>(count - 1 - f) / FPS;
        const float w = std::max(MIN_WEIGHT, static_cast<float>(smoothstep(left / LEFT_RAMP_S) * smoothstep(right / RIGHT_RAMP_S)));
        const size_t row = start_frame + f - row_base_;
        for (int c = 0; c < CLASSES; ++c) sums_[row * CLASSES + c] += w * d[f * CLASSES + c];
        weights_[row] += w;
    }
    covered_end_ = std::max(covered_end_, end_frame);
    if (final) frozen_end_ = covered_end_;
    else frozen_end_ = std::max(frozen_end_, end_frame > FREEZE_GUARD ? end_frame - FREEZE_GUARD : 0);
}

std::string CwNnStream::take(bool final) {
    const size_t start = committed_end_;
    if (covered_end_ <= start) {
        pending_.clear();
        return "";
    }
    const bool starts_word = !has_committed_ || previous_ == 2;
    const size_t frames = covered_end_ - start;
    // The blended scores, a frame no window covered all blank.
    std::vector<int> argmax(frames), idx(frames);
    std::vector<float> top_p(frames);
    for (size_t f = 0; f < frames; ++f) {
        const size_t row = start + f - row_base_;
        const float w = weights_[row];
        int best = 0;
        float top = -std::numeric_limits<float>::infinity();
        for (int c = 0; c < CLASSES; ++c) {
            const float v = w > 0 ? sums_[row * CLASSES + c] / w : (c == BLANK ? 0.0f : UNCOVERED);
            if (v > top) {
                top = v;
                best = c;
            }
        }
        argmax[f] = idx[f] = best;
        top_p[f] = std::exp(top);
    }
    // A long run of blanks between two characters is a word space (counting
    // the blanks before, carried from the last take).
    int prev = previous_ == 1 ? -2 : previous_ == 2 ? SPACE : -1;
    for (size_t f = 0; f < frames;) {
        if (idx[f] != BLANK) {
            prev = idx[f];
            ++f;
            continue;
        }
        const size_t run_start = f;
        while (f < frames && idx[f] == BLANK) ++f;
        const int following = f < frames ? idx[f] : -1;
        const size_t run = f - run_start + (run_start == 0 ? blank_frames_ : 0);
        if (run >= WORD_FRAMES && prev != -1 && prev != SPACE && following >= 0 && following != SPACE)
            std::fill(idx.begin() + static_cast<std::ptrdiff_t>(run_start), idx.begin() + static_cast<std::ptrdiff_t>(f), SPACE);
    }
    std::vector<Span> spans;
    int pi = -1;
    bool active = false;
    for (size_t f = 0; f < frames; ++f) {
        const int c = idx[f];
        if (c == BLANK) {
            pi = -1;
            active = false;
            continue;
        }
        if (c == pi) {
            if (active) {
                Span& sp = spans.back();
                sp.p = std::max(sp.p, top_p[f]);
                sp.end = start + f;
            }
            continue;
        }
        pi = c;
        spans.push_back({c, start + f, start + f, top_p[f]});
        active = true;
    }
    // Settled: up to the last character ending before the frozen frames.
    const size_t limit = final ? NONE : frozen_end_;
    size_t count = 0;
    for (size_t i = 0; i < spans.size(); ++i) {
        if (limit != NONE && spans[i].end + 1 >= limit) break;
        if (spans[i].c != SPACE) count = i + 1;
    }
    std::string out;
    if (count > 0) {
        const Lane l = lane_text(spans.begin(), spans.begin() + static_cast<std::ptrdiff_t>(count), starts_word);
        const bool sp = l.leading_space && transcript_;
        out = (sp ? " " : "") + l.text;
        sure_ += (sp ? "9" : "") + l.sure;
        if (!l.text.empty()) transcript_ = true;
        has_committed_ = true;
        committed_end_ = spans[count - 1].end + 1;
        previous_ = 1;
        blank_frames_ = 0;
    }
    // The frames up to the next character (or the frozen end) are released
    // too, carrying whether a space was among them and how many blanks.
    size_t next_char = NONE;
    for (size_t i = count; i < spans.size(); ++i)
        if (spans[i].c != SPACE) {
            next_char = spans[i].start;
            break;
        }
    const size_t bound = std::min(final ? covered_end_ : frozen_end_, next_char);
    if (bound != NONE && bound >= 1) {
        const size_t release_end = bound - 1;
        int p = previous_;
        size_t blanks = blank_frames_;
        for (size_t f = committed_end_; f < release_end; ++f) {
            if (argmax[f - start] == SPACE) {
                p = 2;
                blanks = 0;
            } else {
                ++blanks;
            }
        }
        if (release_end > committed_end_) {
            previous_ = p;
            blank_frames_ = blanks;
            committed_end_ = release_end;
        }
    }
    // Rows before the settled end are done with.
    const size_t drop = std::min(committed_end_ - row_base_, weights_.size());
    if (drop > 0 && committed_end_ > row_base_) {
        sums_.erase(sums_.begin(), sums_.begin() + static_cast<std::ptrdiff_t>(drop * CLASSES));
        weights_.erase(weights_.begin(), weights_.begin() + static_cast<std::ptrdiff_t>(drop));
        row_base_ += drop;
    }
    std::vector<Span> rest;
    for (size_t i = count; i < spans.size(); ++i)
        if (spans[i].end >= committed_end_) rest.push_back(spans[i]);
    const Lane p = lane_text(rest.begin(), rest.end(), !has_committed_ || previous_ == 2);
    const bool psp = !p.text.empty() && p.leading_space && transcript_;
    pending_ = p.text.empty() ? "" : (psp ? " " : "") + p.text;
    pending_sure_ = p.text.empty() ? "" : (psp ? "9" : "") + p.sure;
    return out;
}

// The note: the spectrogram's bin the most power is in over the frames kept
// (the last few seconds), placed between its neighbours by a parabola. The
// speed: the audio kept, brought down from the note, its magnitude over 10
// ms (the spectrogram's 80 ms would smear a fast dit's spaces away); marks
// start where it crosses halfway, in decibels, between the noise and the
// marks. From one mark's start to the next within a letter is a dit and a
// space, two units: the shortest such times, those within half again of the
// 20th percentile, are taken as two units (start to start, the envelope's
// own smearing cancels). Crossing with hysteresis, glitches left out.
CwNnStream::Signal CwNnStream::signal() const {
    Signal sig;
    const size_t bins = static_cast<size_t>(nn_.bins());
    // The frames kept, oldest first, as far as they run unbroken from the newest.
    size_t last = have_.size();
    while (last > 0 && !have_[last - 1]) --last;
    size_t first = last;
    while (first > 0 && have_[first - 1]) --first;
    const size_t n = last - first;
    if (n < 100 || bins < 3) return sig;  // 1.5 s
    std::vector<double> power(bins, 0.0);
    for (size_t f = first; f < last; ++f)
        for (size_t b = 0; b < bins; ++b) power[b] += static_cast<double>(cache_[f * bins + b]) * cache_[f * bins + b];
    const size_t peak = static_cast<size_t>(std::max_element(power.begin(), power.end()) - power.begin());
    double centre = static_cast<double>(peak);
    if (peak > 0 && peak + 1 < bins) {
        const double a = power[peak - 1], b = power[peak], c = power[peak + 1], d = a - 2 * b + c;
        if (d < 0) centre += 0.5 * (a - c) / d;
    }
    const int bin_low = 64 - static_cast<int>(bins) / 2;  // cw_nn.cpp's: the bins about 800 Hz
    const double pitch = (bin_low + centre) * static_cast<double>(CwNn::RATE) / 256.0;
    // The keying, from the audio kept: brought down from the note, its
    // magnitude over 10 ms every 5 ms.
    constexpr size_t AVG = 32, STEP_E = 16;
    const size_t len = audio_.size();
    if (len < 2 * static_cast<size_t>(CwNn::RATE)) return sig;
    std::vector<std::complex<float>> y(len);
    for (size_t i = 0; i < len; ++i)
        y[i] = audio_[i] * std::complex<float>(std::polar(1.0, -2 * M_PI * pitch * static_cast<double>(audio_base_ + i) / CwNn::RATE));
    std::vector<float> e;
    std::complex<float> acc = 0;
    for (size_t i = 0; i < len; ++i) {
        acc += y[i];
        if (i >= AVG) acc -= y[i - AVG];
        if (i >= AVG && i % STEP_E == 0) e.push_back(std::abs(acc));
    }
    const size_t n2 = e.size();
    std::vector<float> sorted(e);
    std::sort(sorted.begin(), sorted.end());
    const float lo = sorted[n2 / 5], hi = sorted[n2 * 19 / 20];
    if (!(lo > 0) || hi < 4.0f * lo) return sig;  // under 12 dB: no keying to speak of
    sig.pitch_hz = lock_hz_ > 0 ? pitch - lock_to_ + lock_hz_ : pitch;  // as in the audio given
    // Marks: above the threshold 3 dB up, until below it 3 dB down; a gap or
    // mark under 10 ms (two steps) is noise, the mark taken as going on, or
    // none. Each mark's start to a fraction of a step.
    const float thr = std::sqrt(lo * hi), up = thr * 1.41f, down = thr / 1.41f;
    std::vector<double> starts;
    {
        bool on = false;
        double start = 0;
        size_t last_end = 0;
        for (size_t f = 1; f < n2; ++f) {
            if (!on && e[f - 1] <= up && e[f] > up) {
                const double at = static_cast<double>(f - 1) + (up - e[f - 1]) / (e[f] - e[f - 1]);
                on = true;
                if (!starts.empty() && f - last_end < 2) continue;  // a dropout within a mark
                start = at;
                starts.push_back(start);
            } else if (on && e[f] < down) {
                on = false;
                if (static_cast<double>(f) - start < 2 && !starts.empty() && starts.back() == start) starts.pop_back();  // a click
                last_end = f;
            }
        }
    }
    if (starts.size() < 8) return sig;
    std::vector<double> ps;
    for (size_t i = 1; i < starts.size(); ++i) ps.push_back(starts[i] - starts[i - 1]);
    std::sort(ps.begin(), ps.end());
    const double limit = ps[ps.size() / 5] * 1.5;
    double sum = 0;
    int count = 0;
    for (const double p : ps)
        if (p <= limit) {
            sum += p;
            ++count;
        }
    // Enough dits for the measure, and they a fair share of all the marks
    // (else these are noise's).
    if (count < 8 || count * 5 < static_cast<int>(ps.size())) return sig;
    const double unit_ms = sum / count / 2.0 * 1000.0 * STEP_E / CwNn::RATE;
    if (unit_ms > 0) sig.wpm = 1200.0 / unit_ms;
    return sig;
}

}  // namespace skimmer
