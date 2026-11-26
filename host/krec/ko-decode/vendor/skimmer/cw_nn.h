// The CW neural network (--cw-nn): reads one CW signal's audio and gives its
// characters, as one more reading of a track beside the skimmer's own two.
//
// The model (data/cw-nn.onnx, MIT, data/cw-nn.LICENSE) is built in, and runs
// through ONNX Runtime (the library --ft8-nn uses, also built in). Its input
// is 3200 Hz audio with the signal at 800 Hz: a 256-point spectrogram every
// 48 samples, the three bins at 787.5, 800 and 812.5 Hz, normalised to the
// window's noise. Its output is a character (or blank) every 30 ms, read as
// CTC.
#pragma once

#include <complex>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

namespace skimmer {

class CwNn {
public:
    static constexpr int RATE = 3200;               // input audio, Hz
    static constexpr double SIGNAL_HZ = 800.0;      // where the signal must be in it
    static constexpr double MAX_S = 12.0;           // the longest window it reads at once

    // The model from its bytes (the built-in one: ort_embed.h's cwnn_model,
    // after ready_onnxruntime), or nullptr with the reason in err. Run by
    // ONNX Runtime, or by the forward pass here (cw_nn_net.h: always, in
    // WebAssembly). Either model: the narrow one (three bins about the
    // signal) or the wide one (400-1200 Hz), as its input says.
    enum class Engine { OnnxRuntime, Own };
    static std::unique_ptr<CwNn> open_memory(const void* data, size_t size, std::string& err,
                                             Engine engine = Engine::OnnxRuntime);
    ~CwNn();
    CwNn(const CwNn&) = delete;
    // The spectrogram's bins the model takes, centred on SIGNAL_HZ 12.5 Hz
    // apart: 3 (the narrow model) or 65 (the wide one, 400-1200 Hz).
    int bins() const;
    CwNn& operator=(const CwNn&) = delete;

    // The text of `n` samples of audio (at RATE, the signal at SIGNAL_HZ; at
    // most MAX_S seconds, the rest from the start ignored). Words split by a
    // space, as the network reads them. Empty if nothing was read or it could
    // not run. Thread-safe.
    // `upto`, if given: the audio is the start of an over still going, so
    // only the text before the network's last word gap is returned, and
    // *upto is the sample that gap is at (the next piece starts there); n if
    // it found no gap (everything returned).
    // `skip`: the first samples are lead-in, read before: letters marked in
    // them are left out.
    std::string decode(const float* audio, size_t n, size_t* upto = nullptr, size_t skip = 0) const;

    // The same from the signal itself: `n` complex samples at BASE_RATE with
    // the signal at 0 Hz (low-passed to a few hundred hertz or less), which
    // is how the skimmer has a track's signal. The network's input is three
    // 12.5 Hz bins round the signal: made from this directly, a 48-point
    // transform where the audio's is 256, with nothing lost. upto and skip
    // in these samples.
    static constexpr int BASE_RATE = 600;
    std::string decode_baseband(const std::complex<float>* y, size_t n, size_t* upto = nullptr, size_t skip = 0) const;
    static std::vector<float> spectrogram_baseband(const std::complex<float>* y, size_t n, size_t& frames);

    // The steps, for the tests: the spectrogram (frames x 3, normalised) and
    // the text of the network's log-probabilities (frames x classes).
    static std::vector<float> spectrogram(const float* audio, size_t n, size_t& frames);  // 3 bins
    static std::vector<float> spectrogram(const float* audio, size_t n, size_t& frames, int bins);
    // Its parts: one frame's bins (magnitudes, not normalised) from its 256
    // samples, and the normalisation of a whole window's.
    static void frame_magnitudes(const float* samples, int bins, float* out);
    static void normalise_spectrogram(std::vector<float>& s);
    // The network's log-probabilities (out_frames x 42) of a spectrogram
    // (frames x bins()); empty if it could not run.
    std::vector<float> log_probs(std::vector<float>& spec, size_t frames, size_t& out_frames) const;
    static constexpr int HOP = 48, STRIDE = 2;  // an output frame is HOP * STRIDE samples
    // upto_frame, if given: as decode()'s upto, in frames (`frames` if no gap).
    // from_frame: letters marked before it are left out (decode()'s skip).
    static std::string read_ctc(const std::vector<float>& logits, size_t frames, size_t* upto_frame = nullptr,
                                size_t from_frame = 0);

private:
    CwNn() = default;
    // The network on a spectrogram, read as decode() says; a frame is
    // `per_frame` of the caller's samples.
    std::string run(std::vector<float>& spec, size_t frames, size_t n, size_t skipped, size_t per_frame, size_t* upto,
                    size_t skip) const;
    struct Impl;
    std::unique_ptr<Impl> p_;
};

}  // namespace skimmer
