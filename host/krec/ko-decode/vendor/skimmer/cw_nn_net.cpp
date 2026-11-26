// cw_nn_net.h: the model read from its .onnx file (protobuf, read here: only
// the parts it needs) and run as its graph says, in float32.
//
// The graph, as exported: the spectrogram (time x frequency) through three
// 3x3 convolutions (the first halving time and frequency, the others
// frequency; their inputs quantised to 8 bits and back, their weights 8-bit
// per channel), each group-normalised over the whole window and ReLU'd; the
// channels and remaining frequencies flattened into one vector per time
// step, projected, layer-normalised and a sinusoidal position added; then
// Conformer blocks (half a SiLU feed-forward, multi-head self-attention over
// the whole window, a GLU / depthwise / SiLU convolution module, the other
// half feed-forward, a layer norm, each but the last residual); a layer norm
// and a linear layer to the classes, log-softmaxed.
#include "cw_nn_net.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <map>

namespace skimmer {

namespace {

// --- the .onnx file -------------------------------------------------------

struct Pb {
    const uint8_t* p;
    const uint8_t* e;
    bool ok = true;
    bool more() const { return ok && p < e; }
    uint64_t varint() {
        uint64_t v = 0;
        for (int s = 0; s < 64; s += 7) {
            if (p >= e) {
                ok = false;
                return 0;
            }
            const uint8_t b = *p++;
            v |= static_cast<uint64_t>(b & 0x7f) << s;
            if (!(b & 0x80)) return v;
        }
        ok = false;
        return v;
    }
    // The next field's number and wire type.
    bool next(int& field, int& wire) {
        if (!more()) return false;
        const uint64_t k = varint();
        field = static_cast<int>(k >> 3);
        wire = static_cast<int>(k & 7);
        return ok;
    }
    Pb sub() {
        const uint64_t n = varint();
        if (!ok || n > static_cast<uint64_t>(e - p)) {
            ok = false;
            return {p, p, false};
        }
        Pb s{p, p + n};
        p += n;
        return s;
    }
    std::string str() {
        const Pb s = sub();
        return std::string(reinterpret_cast<const char*>(s.p), static_cast<size_t>(s.e - s.p));
    }
    float f32() {
        float v = 0;
        if (e - p < 4) {
            ok = false;
            return 0;
        }
        std::memcpy(&v, p, 4);
        p += 4;
        return v;
    }
    void skip(int wire) {
        switch (wire) {
            case 0: varint(); break;
            case 1: p = e - p >= 8 ? p + 8 : (ok = false, e); break;
            case 2: sub(); break;
            case 5: p = e - p >= 4 ? p + 4 : (ok = false, e); break;
            default: ok = false;
        }
    }
    // A repeated integer, packed or one at a time.
    void ints(int wire, std::vector<int64_t>& v) {
        if (wire == 2) {
            Pb s = sub();
            while (s.more()) v.push_back(static_cast<int64_t>(s.varint()));
            ok = ok && s.ok;
        } else {
            v.push_back(static_cast<int64_t>(varint()));
        }
    }
};

struct Tensor {
    std::vector<int64_t> dims;
    std::vector<float> v;  // whatever its type, as floats
    size_t size() const {
        size_t n = 1;
        for (const auto d : dims) n *= static_cast<size_t>(d);
        return n;
    }
};

struct Node {
    std::string op;
    std::vector<std::string> in, out;
    std::map<std::string, std::vector<int64_t>> ints;
};

struct Graph {
    std::map<std::string, Tensor> init;
    std::vector<Node> nodes;
    int input_bins = 0;
};

bool read_tensor(Pb t, std::string& name, Tensor& out) {
    int type = 0, f = 0, w = 0;
    std::string raw;
    std::vector<int64_t> ints;
    std::vector<float> floats;
    while (t.next(f, w)) {
        if (f == 1) t.ints(w, out.dims);
        else if (f == 2) type = static_cast<int>(t.varint());
        else if (f == 4 && w == 2) {
            Pb s = t.sub();
            while (s.more()) floats.push_back(s.f32());
        } else if (f == 4 && w == 5) floats.push_back(t.f32());
        else if (f == 5 || f == 7) t.ints(w, ints);
        else if (f == 8) name = t.str();
        else if (f == 9) raw = t.str();
        else t.skip(w);
    }
    if (!t.ok) return false;
    const size_t n = out.size();
    out.v.resize(n);
    if (!floats.empty()) {
        if (floats.size() != n) return false;
        out.v = floats;
    } else if (!raw.empty()) {
        const auto* b = reinterpret_cast<const uint8_t*>(raw.data());
        size_t width = type == 1 ? 4 : type == 2 || type == 3 ? 1 : type == 7 ? 8 : 0;
        if (!width || raw.size() != n * width) return false;
        for (size_t i = 0; i < n; ++i) {
            if (type == 1) std::memcpy(&out.v[i], b + 4 * i, 4);
            else if (type == 2) out.v[i] = b[i];
            else if (type == 3) out.v[i] = static_cast<int8_t>(b[i]);
            else {
                int64_t x;
                std::memcpy(&x, b + 8 * i, 8);
                out.v[i] = static_cast<float>(x);
            }
        }
    } else if (!ints.empty()) {
        if (ints.size() != n) return false;
        for (size_t i = 0; i < n; ++i)
            out.v[i] = type == 3 ? static_cast<float>(static_cast<int8_t>(ints[i])) : static_cast<float>(ints[i]);
    } else if (n != 0) {
        std::fill(out.v.begin(), out.v.end(), 0.0f);  // an empty int field: zeros
    }
    return true;
}

bool read_node(Pb n, Node& out) {
    int f = 0, w = 0;
    while (n.next(f, w)) {
        if (f == 1) out.in.push_back(n.str());
        else if (f == 2) out.out.push_back(n.str());
        else if (f == 4) out.op = n.str();
        else if (f == 5) {
            Pb a = n.sub();
            std::string name;
            std::vector<int64_t> v;
            int af = 0, aw = 0;
            while (a.next(af, aw)) {
                if (af == 1) name = a.str();
                else if (af == 3) v.push_back(static_cast<int64_t>(a.varint()));
                else if (af == 8) a.ints(aw, v);
                else a.skip(aw);
            }
            if (!a.ok) return false;
            out.ints[name] = v;
        } else n.skip(w);
    }
    return n.ok;
}

// The input's last dimension (the spectrogram's bins).
int read_input_bins(Pb vi) {
    int f = 0, w = 0, bins = 0;
    while (vi.next(f, w)) {
        if (f != 2) {
            vi.skip(w);
            continue;
        }
        Pb type = vi.sub();
        while (type.next(f, w)) {
            if (f != 1) {
                type.skip(w);
                continue;
            }
            Pb tt = type.sub();
            while (tt.next(f, w)) {
                if (f != 2) {
                    tt.skip(w);
                    continue;
                }
                Pb shape = tt.sub();
                while (shape.next(f, w)) {
                    if (f != 1) {
                        shape.skip(w);
                        continue;
                    }
                    Pb dim = shape.sub();
                    int value = 0;
                    while (dim.next(f, w)) {
                        if (f == 1) value = static_cast<int>(dim.varint());
                        else dim.skip(w);
                    }
                    bins = value;  // the last one's
                }
            }
        }
    }
    return bins;
}

bool read_graph(const void* data, size_t size, Graph& g, std::string& err) {
    Pb m{static_cast<const uint8_t*>(data), static_cast<const uint8_t*>(data) + size};
    int f = 0, w = 0;
    bool found = false;
    while (m.next(f, w)) {
        if (f != 7) {
            m.skip(w);
            continue;
        }
        found = true;
        Pb gr = m.sub();
        bool first_input = true;
        while (gr.next(f, w)) {
            if (f == 1) {
                Node n;
                if (!read_node(gr.sub(), n)) break;
                g.nodes.push_back(std::move(n));
            } else if (f == 5) {
                std::string name;
                Tensor t;
                if (!read_tensor(gr.sub(), name, t)) {
                    err = "a weight could not be read";
                    return false;
                }
                g.init[name] = std::move(t);
            } else if (f == 11 && first_input) {
                g.input_bins = read_input_bins(gr.sub());
                first_input = false;
            } else gr.skip(w);
        }
        if (!gr.ok) m.ok = false;
    }
    if (!m.ok || !found) {
        err = "not an ONNX model";
        return false;
    }
    return true;
}

}  // namespace

// --- the model ------------------------------------------------------------

namespace {

struct Lin {
    int in = 0, out = 0;
    std::vector<float> w, b;  // w: [in][out]
};
struct Norm {
    std::vector<float> g, b;
};
struct Front {
    int cin = 0, cout = 0, st = 1, sf = 1, groups = 1;
    float in_scale = 1, in_zp = 0;
    std::vector<float> w;  // [kt][kf][ci][co], 3x3
    std::vector<float> gamma, beta;
};
struct Layer {
    Norm ffn1n, attn_n, conv_n, ffn2n, final_n;
    Lin ffn1a, ffn1b, qkv, proj, pw_in, pw_out, ffn2a, ffn2b;
    std::vector<float> dw, dwb;  // [c][k]
    int k = 0;
};

}  // namespace

struct CwNet::Model {
    int bins = 0, D = 0, heads = 1, dh = 1;
    float qk_scale = 0, ffn_scale = 0.5f;
    std::vector<Front> front;
    Lin in_proj, cls;
    Norm in_norm, out_norm;
    std::vector<float> pe_freq;
    std::vector<Layer> layers;
};

namespace {

struct Loader {
    const Graph& g;
    std::string err;
    std::map<std::string, size_t> producer;
    explicit Loader(const Graph& gr) : g(gr) {
        for (size_t i = 0; i < g.nodes.size(); ++i)
            for (const auto& o : g.nodes[i].out) producer[o] = i;
    }
    const Tensor* t(const std::string& name) {
        const auto it = g.init.find(name);
        if (it == g.init.end()) {
            if (err.empty()) err = "no " + name;
            return nullptr;
        }
        return &it->second;
    }
    const Node* consumer(const std::string& name, const char* op) const {
        for (const auto& n : g.nodes)
            if (n.op == op && std::find(n.in.begin(), n.in.end(), name) != n.in.end()) return &n;
        return nullptr;
    }
    Norm norm(const std::string& base) {
        Norm n;
        const Tensor *w = t(base + ".weight"), *b = t(base + ".bias");
        if (w && b) n = {w->v, b->v};
        return n;
    }
    // The linear layer whose bias is `bias`: Add(MatMul(x, W[in][out]), bias).
    Lin matmul(const std::string& bias) {
        Lin l;
        const Tensor* b = t(bias);
        const Node* add = consumer(bias, "Add");
        if (!b || !add) {
            if (err.empty()) err = "no layer for " + bias;
            return l;
        }
        const std::string& x = add->in[0] == bias ? add->in[1] : add->in[0];
        const auto p = producer.find(x);
        const Node* mm = p == producer.end() ? nullptr : &g.nodes[p->second];
        const Tensor* w = nullptr;
        if (mm && mm->op == "MatMul")
            for (const auto& i : mm->in)
                if (g.init.count(i)) w = &g.init.at(i);
        if (!w || w->dims.size() != 2 || static_cast<size_t>(w->dims[1]) != b->v.size()) {
            if (err.empty()) err = "no weights for " + bias;
            return l;
        }
        l.in = static_cast<int>(w->dims[0]);
        l.out = static_cast<int>(w->dims[1]);
        l.w = w->v;
        l.b = b->v;
        return l;
    }
    // A layer given as W[out][in(, 1)] (a Gemm with transB, a 1x1 Conv): turned round.
    Lin transposed(const std::string& base) {
        Lin l;
        const Tensor *w = t(base + ".weight"), *b = t(base + ".bias");
        if (!w || !b || w->dims.size() < 2) return l;
        l.out = static_cast<int>(w->dims[0]);
        l.in = static_cast<int>(w->dims[1]);
        if (w->size() != static_cast<size_t>(l.in) * static_cast<size_t>(l.out)) {
            err = base + ": not a linear layer";
            return l;
        }
        l.w.resize(w->v.size());
        for (int o = 0; o < l.out; ++o)
            for (int i = 0; i < l.in; ++i) l.w[static_cast<size_t>(i) * l.out + o] = w->v[static_cast<size_t>(o) * l.in + i];
        l.b = b->v;
        return l;
    }
    // The single number a Mul node multiplies `x` by.
    bool scalar_of(const std::string& x, float& v) const {
        const Node* n = consumer(x, "Mul");
        if (!n) return false;
        for (const auto& i : n->in)
            if (i != x && g.init.count(i) && g.init.at(i).v.size() == 1) {
                v = g.init.at(i).v[0];
                return true;
            }
        return false;
    }
};

bool load(const Graph& g, CwNet::Model& m, std::string& err) {
    Loader L(g);
    m.bins = g.input_bins;
    if (m.bins <= 0) {
        err = "the model's input has no fixed width";
        return false;
    }
    // The front end: frontend_qdq_K.
    for (int k = 0;; ++k) {
        const std::string q = "frontend_qdq_" + std::to_string(k);
        if (!g.init.count(q + "_weight_int8")) break;
        Front f;
        const Tensor *w8 = L.t(q + "_weight_int8"), *ws = L.t(q + "_weight_scale"), *wz = L.t(q + "_weight_zero_point"),
                     *is = L.t(q + "_input_scale"), *iz = L.t(q + "_input_zero_point");
        if (!w8 || !ws || !wz || !is || !iz || w8->dims.size() != 4 || w8->dims[2] != 3 || w8->dims[3] != 3) {
            err = q + ": not a 3x3 convolution";
            return false;
        }
        f.cout = static_cast<int>(w8->dims[0]);
        f.cin = static_cast<int>(w8->dims[1]);
        f.in_scale = is->v[0];
        f.in_zp = iz->v[0];
        f.w.resize(w8->v.size());
        for (int co = 0; co < f.cout; ++co)
            for (int ci = 0; ci < f.cin; ++ci)
                for (int kt = 0; kt < 3; ++kt)
                    for (int kf = 0; kf < 3; ++kf) {
                        const size_t src = ((static_cast<size_t>(co) * f.cin + ci) * 3 + kt) * 3 + kf;
                        const float scale = ws->v.size() == 1 ? ws->v[0] : ws->v[co];
                        const float zp = wz->v.size() == 1 ? wz->v[0] : wz->v[co];
                        f.w[((static_cast<size_t>(kt) * 3 + kf) * f.cin + ci) * f.cout + co] = (w8->v[src] - zp) * scale;
                    }
        // Its Conv: strides and padding; then, in order, the group norm's
        // Reshape [0, G, -1], InstanceNormalization (1, 0), Mul gamma, Add beta.
        const Node* conv = L.consumer(q + "_weight_dq", "Conv");
        if (!conv || conv->in.size() != 2 || !conv->ints.count("strides") || conv->ints.at("strides").size() != 2) {
            err = q + ": its convolution";
            return false;
        }
        const auto pads = conv->ints.count("pads") ? conv->ints.at("pads") : std::vector<int64_t>{};
        if (pads != std::vector<int64_t>{1, 1, 1, 1}) {
            err = q + ": padding other than 1";
            return false;
        }
        f.st = static_cast<int>(conv->ints.at("strides")[0]);
        f.sf = static_cast<int>(conv->ints.at("strides")[1]);
        size_t i = static_cast<size_t>(conv - g.nodes.data()) + 1;
        bool gn = false, bad = false;
        for (; i < g.nodes.size() && g.nodes[i].op != "Relu"; ++i) {
            const Node& n = g.nodes[i];
            for (const auto& in : n.in) {
                if (!g.init.count(in)) continue;
                const Tensor& c = g.init.at(in);
                if (n.op == "Reshape" && c.v.size() == 3 && c.v[0] == 0 && c.v[2] == -1) f.groups = static_cast<int>(c.v[1]);
                if (n.op == "InstanceNormalization") {
                    // Its own scale 1 and shift 0: the group norm's are the Mul and Add after.
                    gn = true;
                    for (const float v : c.v) bad = bad || v != (in == n.in[1] ? 1.0f : 0.0f);
                }
                if (n.op == "Mul" && c.size() == static_cast<size_t>(f.cout) && c.dims.size() == 3) f.gamma = c.v;
                if (n.op == "Add" && c.size() == static_cast<size_t>(f.cout) && c.dims.size() == 3) f.beta = c.v;
            }
        }
        if (!gn || bad || f.gamma.empty() || f.beta.empty() || f.groups <= 0 || f.cout % f.groups) {
            err = q + ": its group norm";
            return false;
        }
        if (!m.front.empty() && m.front.back().cout != f.cin) {
            err = q + ": channels";
            return false;
        }
        m.front.push_back(std::move(f));
    }
    if (m.front.empty() || m.front[0].cin != 1) {
        err = "no front end";
        return false;
    }
    m.in_proj = L.matmul("input_projection.bias");
    m.in_norm = L.norm("input_norm");
    m.out_norm = L.norm("output_norm");
    m.cls = L.matmul("classifier.bias");
    if (const Tensor* e = L.t("exp")) m.pe_freq = e->v;
    m.D = m.in_proj.out;
    for (int n = 0; g.init.count("encoder." + std::to_string(n) + ".final_norm.weight"); ++n) {
        const std::string e = "encoder." + std::to_string(n) + ".";
        Layer l;
        l.ffn1n = L.norm(e + "ffn1.norm");
        l.ffn1a = L.matmul(e + "ffn1.linear1.bias");
        l.ffn1b = L.matmul(e + "ffn1.linear2.bias");
        l.attn_n = L.norm(e + "attn_norm");
        l.qkv = L.matmul(e + "self_attn.in_proj_bias");
        l.proj = L.transposed(e + "self_attn.out_proj");
        l.conv_n = L.norm(e + "conv_module.norm");
        l.pw_in = L.transposed(e + "conv_module.pointwise_in");
        l.pw_out = L.transposed(e + "conv_module.pointwise_out");
        const Tensor *dw = L.t(e + "conv_module.depthwise.weight"), *dwb = L.t(e + "conv_module.depthwise.bias");
        if (dw && dwb && dw->dims.size() == 3) {
            l.k = static_cast<int>(dw->dims[2]);
            l.dw = dw->v;
            l.dwb = dwb->v;
        }
        l.ffn2n = L.norm(e + "ffn2.norm");
        l.ffn2a = L.matmul(e + "ffn2.linear1.bias");
        l.ffn2b = L.matmul(e + "ffn2.linear2.bias");
        l.final_n = L.norm(e + "final_norm");
        if (n == 0) {
            // The feed-forward's half: what its second linear's output is multiplied by.
            const Node* add = L.consumer(e + "ffn1.linear2.bias", "Add");
            if (!add || !L.scalar_of(add->out[0], m.ffn_scale)) {
                err = "the feed-forward's scale";
                return false;
            }
        }
        m.layers.push_back(std::move(l));
    }
    // The attention: q and k each multiplied by head_dim^-1/4 before their
    // product (the first Softmax's MatMul's inputs).
    for (const auto& n : g.nodes) {
        if (n.op != "Softmax") continue;
        const auto p = L.producer.find(n.in[0]);
        if (p == L.producer.end()) break;
        const Node& mm = g.nodes[p->second];
        if (mm.op == "MatMul" && L.producer.count(mm.in[0])) {
            const Node& mul = g.nodes[L.producer.at(mm.in[0])];
            if (mul.op == "Mul")
                for (const auto& i : mul.in)
                    if (g.init.count(i) && g.init.at(i).v.size() == 1) m.qk_scale = g.init.at(i).v[0];
        }
        break;
    }
    if (!L.err.empty()) {
        err = L.err;
        return false;
    }
    if (m.layers.empty() || m.D <= 0 || m.pe_freq.size() * 2 != static_cast<size_t>(m.D) || m.qk_scale <= 0) {
        err = "not the CW network's layout";
        return false;
    }
    m.dh = static_cast<int>(std::lround(1.0 / std::pow(static_cast<double>(m.qk_scale), 4)));
    if (m.dh <= 0 || m.D % m.dh) {
        err = "the attention's heads";
        return false;
    }
    m.heads = m.D / m.dh;
    // The flattened front end must be what the projection takes.
    int F = m.bins;
    for (const auto& f : m.front) F = (F - 1) / f.sf + 1;
    if (m.in_proj.in != m.front.back().cout * F) {
        err = "the front end's width is not the projection's";
        return false;
    }
    for (const auto& l : m.layers)
        if (l.ffn1a.in != m.D || l.qkv.out != 3 * m.D || l.proj.in != m.D || l.pw_in.out != 2 * m.D || l.pw_out.in != m.D ||
            l.dw.size() != static_cast<size_t>(m.D) * static_cast<size_t>(l.k) || l.ffn2b.out != m.D) {
            err = "a block's sizes";
            return false;
        }
    return true;
}

// --- the arithmetic ---------------------------------------------------------

// Eight floats as one value (GCC's and Clang's vector extension: AVX on
// x86-64, two NEON or WebAssembly SIMD registers elsewhere).
typedef float v8 __attribute__((vector_size(32)));
inline v8 load8(const float* p) {
    v8 v;
    std::memcpy(&v, p, sizeof v);
    return v;
}
inline void store8(float* p, v8 v) { std::memcpy(p, &v, sizeof v); }

// y[t] = x[t] W + b (x: rows x in, y: rows x out, W: in x out): blocks of
// four rows by sixteen outputs (eight vectors) summed in registers, over all
// of `in`; then eight outputs, then one at a time.
void matmul(const float* w, const float* bias, size_t in, size_t out, const float* x, size_t rows, float* y) {
    constexpr size_t R = 4;
    const auto init = [&](size_t o) {
        v8 v = {};
        if (bias) v = load8(bias + o);
        return v;
    };
    size_t o0 = 0;
    for (; o0 + 16 <= out; o0 += 16) {
        size_t t = 0;
        for (; t + R <= rows; t += R) {
            v8 a0 = init(o0), b0 = init(o0 + 8), a1 = a0, b1 = b0, a2 = a0, b2 = b0, a3 = a0, b3 = b0;
            const float *x0 = x + t * in, *x1 = x0 + in, *x2 = x1 + in, *x3 = x2 + in;
            for (size_t i = 0; i < in; ++i) {
                const v8 wa = load8(w + i * out + o0), wb = load8(w + i * out + o0 + 8);
                a0 += x0[i] * wa;
                b0 += x0[i] * wb;
                a1 += x1[i] * wa;
                b1 += x1[i] * wb;
                a2 += x2[i] * wa;
                b2 += x2[i] * wb;
                a3 += x3[i] * wa;
                b3 += x3[i] * wb;
            }
            float* yt = y + t * out + o0;
            store8(yt, a0);
            store8(yt + 8, b0);
            store8(yt + out, a1);
            store8(yt + out + 8, b1);
            store8(yt + 2 * out, a2);
            store8(yt + 2 * out + 8, b2);
            store8(yt + 3 * out, a3);
            store8(yt + 3 * out + 8, b3);
        }
        for (; t < rows; ++t) {
            v8 a = init(o0), b = init(o0 + 8);
            const float* xt = x + t * in;
            for (size_t i = 0; i < in; ++i) {
                a += xt[i] * load8(w + i * out + o0);
                b += xt[i] * load8(w + i * out + o0 + 8);
            }
            store8(y + t * out + o0, a);
            store8(y + t * out + o0 + 8, b);
        }
    }
    for (; o0 + 8 <= out; o0 += 8)
        for (size_t t = 0; t < rows; ++t) {
            v8 a = init(o0);
            const float* xt = x + t * in;
            for (size_t i = 0; i < in; ++i) a += xt[i] * load8(w + i * out + o0);
            store8(y + t * out + o0, a);
        }
    // Outputs left over (fewer than eight: the 42 classes' last two).
    for (; o0 < out; ++o0)
        for (size_t t = 0; t < rows; ++t) {
            float acc = bias ? bias[o0] : 0.0f;
            for (size_t i = 0; i < in; ++i) acc += x[t * in + i] * w[i * out + o0];
            y[t * out + o0] = acc;
        }
}

void linear(const Lin& l, const float* x, size_t rows, float* y) {
    matmul(l.w.data(), l.b.data(), static_cast<size_t>(l.in), static_cast<size_t>(l.out), x, rows, y);
}

void layer_norm(const Norm& n, const float* x, size_t rows, size_t d, float* y) {
    for (size_t t = 0; t < rows; ++t) {
        const float* xt = x + t * d;
        float* yt = y + t * d;
        float mean = 0;
        for (size_t i = 0; i < d; ++i) mean += xt[i];
        mean /= static_cast<float>(d);
        float var = 0;
        for (size_t i = 0; i < d; ++i) var += (xt[i] - mean) * (xt[i] - mean);
        var /= static_cast<float>(d);
        const float inv = 1.0f / std::sqrt(var + 1e-5f);
        for (size_t i = 0; i < d; ++i) yt[i] = (xt[i] - mean) * inv * n.g[i] + n.b[i];
    }
}

// e^x to float precision (about 2 ulp) in arithmetic a compiler can
// vectorise, where std::exp is a call per value: x = k ln2 + r, |r| <= ln2/2,
// e^r by its Taylor series to r^6, times 2^k built in the exponent bits.
// Below -87 it is 0, above 88 it saturates.
inline float fast_exp(float x) {
    x = std::min(88.0f, std::max(-87.0f, x));
    const float k = std::nearbyint(x * 1.44269504089f);
    const float r = x - k * 0.693359375f + k * 2.12194440e-4f;
    float p = 1.0f / 720;
    p = p * r + 1.0f / 120;
    p = p * r + 1.0f / 24;
    p = p * r + 1.0f / 6;
    p = p * r + 0.5f;
    p = p * r + 1.0f;
    p = p * r + 1.0f;
    const int32_t bits = (static_cast<int32_t>(k) + 127) << 23;
    float scale;
    std::memcpy(&scale, &bits, sizeof scale);
    return p * scale;
}

inline float sigmoid(float x) { return 1.0f / (1.0f + fast_exp(-x)); }

void silu(float* x, size_t n) {
    for (size_t i = 0; i < n; ++i) x[i] *= sigmoid(x[i]);
}

}  // namespace

std::unique_ptr<CwNet> CwNet::open(const void* data, size_t size, std::string& err) {
    Graph g;
    if (!read_graph(data, size, g, err)) return nullptr;
    std::unique_ptr<CwNet> net(new CwNet);
    net->m_ = std::make_unique<Model>();
    if (!load(g, *net->m_, err)) return nullptr;
    return net;
}

CwNet::~CwNet() = default;

int CwNet::bins() const { return m_->bins; }

std::vector<float> CwNet::run(const float* spec, size_t frames, size_t& out_frames) const {
    const Model& m = *m_;
    out_frames = 0;
    if (!frames) return {};
    // The front end, channels last: a[t][f][c].
    size_t T = frames, F = static_cast<size_t>(m.bins), C = 1;
    std::vector<float> a(spec, spec + frames * F), b;
    for (const auto& fr : m.front) {
        // Quantised to 8 bits and back, as the graph's QuantizeLinear/DequantizeLinear (round half to even).
        for (float& v : a) {
            const float q = std::min(255.0f, std::max(0.0f, std::nearbyint(v / fr.in_scale) + fr.in_zp));
            v = (q - fr.in_zp) * fr.in_scale;
        }
        const size_t To = (T - 1) / static_cast<size_t>(fr.st) + 1, Fo = (F - 1) / static_cast<size_t>(fr.sf) + 1;
        const size_t Co = static_cast<size_t>(fr.cout);
        // Each output's 3x3 patch (zeros outside), [kt][kf][ci], times the weights.
        const size_t patch = 9 * C;
        std::vector<float> cols(To * Fo * patch, 0.0f);
        for (size_t to = 0; to < To; ++to)
            for (size_t fo = 0; fo < Fo; ++fo) {
                float* p = &cols[(to * Fo + fo) * patch];
                for (int kt = 0; kt < 3; ++kt) {
                    const long ti = static_cast<long>(to) * fr.st + kt - 1;
                    if (ti < 0 || ti >= static_cast<long>(T)) continue;
                    for (int kf = 0; kf < 3; ++kf) {
                        const long fi = static_cast<long>(fo) * fr.sf + kf - 1;
                        if (fi < 0 || fi >= static_cast<long>(F)) continue;
                        std::copy_n(&a[(static_cast<size_t>(ti) * F + static_cast<size_t>(fi)) * C], C,
                                    p + (static_cast<size_t>(kt) * 3 + static_cast<size_t>(kf)) * C);
                    }
                }
            }
        b.resize(To * Fo * Co);
        matmul(fr.w.data(), nullptr, patch, Co, cols.data(), To * Fo, b.data());
        // Group norm over the whole window, then the channel's scale and shift, ReLU.
        const size_t per = Co / static_cast<size_t>(fr.groups), cells = To * Fo;
        for (int gi = 0; gi < fr.groups; ++gi) {
            const size_t c0 = static_cast<size_t>(gi) * per;
            double sum = 0, sq = 0;
            for (size_t p = 0; p < cells; ++p)
                for (size_t c = c0; c < c0 + per; ++c) sum += b[p * Co + c];
            const double n = static_cast<double>(cells * per), mean = sum / n;
            for (size_t p = 0; p < cells; ++p)
                for (size_t c = c0; c < c0 + per; ++c) sq += (b[p * Co + c] - mean) * (b[p * Co + c] - mean);
            const float fm = static_cast<float>(mean), inv = static_cast<float>(1.0 / std::sqrt(sq / n + 1e-5));
            for (size_t p = 0; p < cells; ++p)
                for (size_t c = c0; c < c0 + per; ++c) {
                    float& v = b[p * Co + c];
                    v = std::max(0.0f, (v - fm) * inv * fr.gamma[c] + fr.beta[c]);
                }
        }
        a.swap(b);
        T = To;
        F = Fo;
        C = Co;
    }
    // Flattened as [t][c * F + f].
    const size_t D = static_cast<size_t>(m.D), W = C * F;
    b.resize(T * W);
    for (size_t t = 0; t < T; ++t)
        for (size_t f = 0; f < F; ++f)
            for (size_t c = 0; c < C; ++c) b[t * W + c * F + f] = a[(t * F + f) * C + c];
    std::vector<float> h(T * D), x(T * D);
    linear(m.in_proj, b.data(), T, x.data());
    layer_norm(m.in_norm, x.data(), T, D, h.data());
    for (size_t t = 0; t < T; ++t)
        for (size_t i = 0; i < D / 2; ++i) {
            const float ang = static_cast<float>(t) * m.pe_freq[i];
            h[t * D + 2 * i] += std::sin(ang);
            h[t * D + 2 * i + 1] += std::cos(ang);
        }
    std::vector<float> n(T * D), big(T * 3 * D), mid(T * 2 * D), kt(T * static_cast<size_t>(m.dh)),
        q(kt.size()), v(kt.size()), o(kt.size()), att(T * T);
    const auto ffn = [&](const Norm& nm, const Lin& l1, const Lin& l2) {
        layer_norm(nm, h.data(), T, D, n.data());
        mid.resize(T * static_cast<size_t>(l1.out));
        linear(l1, n.data(), T, mid.data());
        silu(mid.data(), mid.size());
        linear(l2, mid.data(), T, x.data());
        for (size_t i = 0; i < T * D; ++i) h[i] += m.ffn_scale * x[i];
    };
    const size_t dh = static_cast<size_t>(m.dh);
    for (const Layer& l : m.layers) {
        ffn(l.ffn1n, l.ffn1a, l.ffn1b);
        // Self-attention over the whole window.
        layer_norm(l.attn_n, h.data(), T, D, n.data());
        linear(l.qkv, n.data(), T, big.data());
        for (size_t t = 0; t < T; ++t)
            for (size_t i = 0; i < 2 * D; ++i) big[t * 3 * D + i] *= m.qk_scale;
        // Each head: its queries, keys turned round and values gathered,
        // the scores Q K' and the output P V as matrix products.
        for (size_t hd = 0; hd < static_cast<size_t>(m.heads); ++hd) {
            const size_t qo = hd * dh, ko = D + hd * dh, vo = 2 * D + hd * dh;
            for (size_t u = 0; u < T; ++u)
                for (size_t j = 0; j < dh; ++j) {
                    q[u * dh + j] = big[u * 3 * D + qo + j];
                    kt[j * T + u] = big[u * 3 * D + ko + j];
                    v[u * dh + j] = big[u * 3 * D + vo + j];
                }
            matmul(kt.data(), nullptr, dh, T, q.data(), T, att.data());
            for (size_t t = 0; t < T; ++t) {
                float* __restrict sc = &att[t * T];
                const float peak = *std::max_element(sc, sc + T);
                float sum = 0;
                for (size_t u = 0; u < T; ++u) sum += (sc[u] = fast_exp(sc[u] - peak));
                const float inv = 1.0f / sum;
                for (size_t u = 0; u < T; ++u) sc[u] *= inv;
            }
            matmul(v.data(), nullptr, T, dh, att.data(), T, o.data());
            for (size_t t = 0; t < T; ++t) std::copy_n(&o[t * dh], dh, &n[t * D + hd * dh]);
        }
        linear(l.proj, n.data(), T, x.data());
        for (size_t i = 0; i < T * D; ++i) h[i] += x[i];
        // The convolution module: GLU, depthwise along time, SiLU, pointwise.
        layer_norm(l.conv_n, h.data(), T, D, n.data());
        mid.resize(T * 2 * D);
        linear(l.pw_in, n.data(), T, mid.data());
        for (size_t t = 0; t < T; ++t)
            for (size_t c = 0; c < D; ++c) n[t * D + c] = mid[t * 2 * D + c] * sigmoid(mid[t * 2 * D + D + c]);
        const long half = l.k / 2;
        for (size_t t = 0; t < T; ++t) {
            float* __restrict y = &x[t * D];
            std::copy(l.dwb.begin(), l.dwb.end(), y);
            for (long j = 0; j < l.k; ++j) {
                const long u = static_cast<long>(t) + j - half;
                if (u < 0 || u >= static_cast<long>(T)) continue;
                const float* gu = &n[static_cast<size_t>(u) * D];
                for (size_t c = 0; c < D; ++c) y[c] += l.dw[c * static_cast<size_t>(l.k) + static_cast<size_t>(j)] * gu[c];
            }
        }
        silu(x.data(), T * D);
        linear(l.pw_out, x.data(), T, n.data());
        for (size_t i = 0; i < T * D; ++i) h[i] += n[i];
        ffn(l.ffn2n, l.ffn2a, l.ffn2b);
        layer_norm(l.final_n, h.data(), T, D, x.data());
        h.swap(x);
    }
    layer_norm(m.out_norm, h.data(), T, D, n.data());
    const size_t K = static_cast<size_t>(m.cls.out);
    std::vector<float> out(T * K);
    linear(m.cls, n.data(), T, out.data());
    for (size_t t = 0; t < T; ++t) {
        float* r = &out[t * K];
        const float peak = *std::max_element(r, r + K);
        float sum = 0;
        for (size_t c = 0; c < K; ++c) sum += std::exp(r[c] - peak);
        const float off = peak + std::log(sum);
        for (size_t c = 0; c < K; ++c) r[c] -= off;
    }
    out_frames = T;
    return out;
}

}  // namespace skimmer
