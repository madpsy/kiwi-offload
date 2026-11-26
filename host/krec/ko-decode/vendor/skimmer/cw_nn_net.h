// The CW neural network's own forward pass (cw_nn.h's model, either the
// narrow one or the wide one), without ONNX Runtime: where that is not to
// be had (WebAssembly, the web page's CW reader), and to check one against
// the other. It reads the model's .onnx file itself: the weights, and from
// the graph which is which (a convolutional front end, then Conformer
// blocks, then the classes), so either model, or another of the same build,
// runs unchanged.
#pragma once

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

namespace skimmer {

class CwNet {
public:
    // From the .onnx file's bytes; nullptr with the reason in err.
    static std::unique_ptr<CwNet> open(const void* data, size_t size, std::string& err);
    ~CwNet();
    CwNet(const CwNet&) = delete;
    CwNet& operator=(const CwNet&) = delete;

    // The spectrogram's width the model takes (its input's last dimension).
    int bins() const;
    // The log-probabilities (out_frames x 42) of a spectrogram (frames x
    // bins()), as the model's "log_probs".
    std::vector<float> run(const float* spec, size_t frames, size_t& out_frames) const;

    struct Model;

private:
    CwNet() = default;
    std::unique_ptr<Model> m_;
};

}  // namespace skimmer
