// The CW neural network reading live audio as it comes (the web page's CW
// reader: the station being listened to): the model's own way of reading a
// stream. Every two seconds it reads a window ending at the newest audio and
// starting a little before the text it has settled (up to 12 s), and blends
// each window's per-frame probabilities with the earlier windows' where they
// overlap, each weighted down towards its edges. Text more than 1.5 s from
// the newest audio is settled and given out once; the rest is shown as it
// now reads, and may change. (Every second, settling at 2 s, read each
// second of audio seven times: 1.7x the CPU for the same text, settled no
// sooner.)
#pragma once

#include <complex>
#include <cstddef>
#include <string>
#include <vector>

#include "cw_nn.h"

namespace skimmer {

class CwNnStream {
public:
    // Audio at `rate` Hz (any: brought to the model's 3200 Hz here), the
    // signal's note where the model hears it (the wide model: 400-1200 Hz).
    // `live`: when reading falls more than a step behind the audio, the
    // steps missed are skipped rather than read late. Audio above 3200 Hz
    // is low-passed (to 1400 Hz) before it is brought down. `lock_hz`: only
    // a note there is heard (about ±100 Hz), another beside it left out;
    // one outside 450-1150 Hz is moved to 800 Hz for the network (signal()
    // gives it where it is in the audio). 0: anything 400-1200 Hz.
    CwNnStream(const CwNn& nn, double rate, bool live = false, double lock_hz = 0);

    // More audio; the text settled by it (from the second word on, a word
    // starts with a space).
    std::string push(const float* x, size_t n);
    // What follows the settled text as it now reads (a leading space if it
    // starts a word).
    const std::string& pending() const { return pending_; }
    // How sure the network was of each character of what the last push()
    // (or finish()) gave, and of pending(): a digit each, '0' (under 10%) to
    // '9' (90% or more); a space '9'.
    const std::string& sure() const { return sure_; }
    const std::string& pending_sure() const { return pending_sure_; }
    // The signal of the last few seconds, as heard in the spectrogram: its
    // note (Hz, in the audio given) and its speed (words a minute, PARIS),
    // each 0 when it cannot be told (too little keying heard).
    struct Signal {
        double pitch_hz = 0, wpm = 0;
    };
    Signal signal() const;
    // The audio has ended: the rest, settled.
    std::string finish();
    // Afresh (another station).
    void reset();

    static constexpr double STEP_S = 2.0;

private:
    struct Span {
        int c;
        size_t start, end;
        float p;  // its class's probability at its surest frame
    };
    std::string window(size_t start_frame, size_t end_sample, bool final);
    void add_window(size_t start_frame, const std::vector<float>& logits, size_t frames, bool final);
    std::string take(bool final);
    size_t context_start() const { return frozen_end_ > LEFT_CONTEXT ? frozen_end_ - LEFT_CONTEXT : 0; }
    void resample(const float* x, size_t n);
    void filter(std::vector<float>& x);
    std::vector<float> spectrogram(size_t from, size_t n);

    static constexpr size_t LEFT_CONTEXT = 133, FREEZE_GUARD = 50;  // frames: 4 s, 1.5 s

    const CwNn& nn_;
    double rate_;
    bool live_;
    // Input samples so far, and the model's (3200 Hz) made of them.
    double in_n_ = 0;
    float last_ = 0;
    bool have_last_ = false;
    size_t out_n_ = 0;
    std::vector<float> audio_;  // the model's samples from audio_base_ on
    size_t audio_base_ = 0;
    size_t next_end_;           // the next window's end, in the model's samples
    // Spectrogram frames' magnitudes, by frame on the windows' grid from cache_base_.
    std::vector<float> cache_;
    std::vector<char> have_;
    size_t cache_base_ = 0;
    // The blend: per output frame from row_base_, the weighted sum of
    // log-probabilities and the weights.
    size_t row_base_ = 0, covered_end_ = 0, frozen_end_ = 0, committed_end_ = 0;
    std::vector<float> sums_, weights_;
    int previous_ = 0;  // 0 none, 1 a character, 2 a space
    size_t blank_frames_ = 0;
    bool has_committed_ = false, transcript_ = false;
    std::string pending_, sure_, pending_sure_;
    // The input's filters (see the constructor).
    std::vector<float> fir_, hist_;
    double lock_hz_ = 0, lock_to_ = 0, lock_in_ = 0, lock_out_ = 0;  // the mixers' phases
    size_t lock_len_ = 0, lock_i_ = 0;
    std::vector<std::complex<float>> ma1_, ma2_;
    std::complex<float> acc1_{}, acc2_{};
};

}  // namespace skimmer
