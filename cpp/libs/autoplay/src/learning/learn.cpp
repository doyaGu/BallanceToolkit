#include "btk/autoplay/learn.hpp"

#include "btk/autoplay/level_analysis.hpp"
#include "btk/core/json_util.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <numeric>
#include <sstream>
#include <stdexcept>

namespace btk::autoplay {

namespace {

uint64_t splitmix64(uint64_t& x) noexcept {
    uint64_t z = (x += 0x9e3779b97f4a7c15ull);
    z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ull;
    z = (z ^ (z >> 27)) * 0x94d049bb133111ebull;
    return z ^ (z >> 31);
}

float rand_uniform(uint64_t& rng) noexcept {
    return static_cast<float>((splitmix64(rng) >> 40) * (1.0 / 16777216.0));
}

float rand_normal(uint64_t& rng) noexcept {
    const float u1 = std::max(1e-7f, rand_uniform(rng));
    const float u2 = rand_uniform(rng);
    return std::sqrt(-2.0f * std::log(u1)) * std::cos(6.28318530718f * u2);
}

constexpr uint32_t kModelMagic = 0x4E4B5442u; // "BTKN"
constexpr uint32_t kModelVersion = 1;

// Legacy Player checkpoints are torch.save(state_dict()) archives. Only
// accept the six contiguous float32 Linear layers written by that trainer.
// Never execute a pickle or extract archive paths to disk.
std::array<std::string_view, 12> player_tensors(std::string_view zip) {
    auto require = [](bool ok) {
        if (!ok) throw std::runtime_error("unsupported or corrupt PyTorch Player state_dict");
    };
    auto bytes = [&](std::size_t p, std::size_t n) {
        require(p <= zip.size() && n <= zip.size() - p);
        return zip.substr(p,n);
    };
    auto u16 = [&](std::size_t p) -> uint32_t {
        auto b = bytes(p,2);
        return static_cast<unsigned char>(b[0]) | (static_cast<unsigned char>(b[1]) << 8);
    };
    auto u32 = [&](std::size_t p) { return u16(p) | (u16(p+2) << 16); };
    const auto end = zip.rfind("PK\x05\x06");
    require(end != std::string_view::npos && end + 22 == zip.size());
    const unsigned count = u16(end+10);
    std::size_t cursor = u32(end+16);
    require(count >= 13 && count < 64 && cursor < end);
    std::map<std::string_view,std::string_view> records;
    std::string_view prefix;
    for (unsigned i=0; i<count; ++i) {
        require(bytes(cursor,4) == "PK\x01\x02" && u16(cursor+10) == 0);
        const auto name = bytes(cursor+46,u16(cursor+28));
        const auto slash = name.find('/');
        require(slash != std::string_view::npos);
        if (!i) prefix = name.substr(0,slash);
        require(name.substr(0,slash) == prefix);
        const std::size_t local = u32(cursor+42);
        require(bytes(local,4) == "PK\x03\x04" && bytes(local+30,u16(local+26)) == name);
        const auto data = bytes(local+30+u16(local+26)+u16(local+28), u32(cursor+24));
        uint32_t crc = ~0u;
        for (unsigned char c : data) {
            crc ^= c;
            for (int bit=0; bit<8; ++bit) crc = (crc >> 1) ^ ((crc & 1) ? 0xedb88320u : 0u);
        }
        require(~crc == u32(cursor+16));
        require(records.emplace(name.substr(slash+1),data).second);
        cursor += 46 + name.size() + u16(cursor+30) + u16(cursor+32);
    }
    require(!records.count("byteorder") || records.at("byteorder") == "little");
    const auto meta = records.at("data.pkl");
    require(meta.starts_with("\x80\x02") && meta.find("FloatStorage\n") != std::string_view::npos);
    std::array<std::string_view,12> tensors{};
    std::size_t pos = 0;
    for (std::size_t i=0; i<tensors.size(); ++i) {
        const auto key = std::string(i < 6 ? "acts." : "worth.") + std::to_string((i%6) & ~1u) +
                         (i%2 ? ".bias" : ".weight");
        pos = meta.find(key,pos);
        require(pos != std::string_view::npos);
        const auto storage = std::to_string(i);
        const std::string token = std::string("X") + static_cast<char>(storage.size()) + std::string(3,'\0') + storage;
        const auto stop = meta.find("QK",pos);
        require(stop != std::string_view::npos && meta.find(token,pos) < stop);
        // Storage offset zero, followed by the saved shape and strides.
        require(stop+3 < meta.size() && meta[stop+2] == 0);
        pos = stop+3;
        auto integer = [&]() -> unsigned {
            require(pos < meta.size());
            const char op = meta[pos++];
            require((op == 'K' || op == 'M') && pos + (op == 'M') < meta.size());
            unsigned val = static_cast<unsigned char>(meta[pos++]);
            if (op == 'M') val |= static_cast<unsigned char>(meta[pos++]) << 8;
            return val;
        };
        const unsigned rows = i%6 < 4 ? 256 : (i < 6 ? 9 : 1);
        const unsigned cols = i%2 ? 1 : (i%6 == 0 ? kLearnObsSize : 256);
        require(integer() == rows);
        if (!(i%2)) require(integer() == cols);
        require(pos+3 < meta.size() && meta[pos] == static_cast<char>(i%2 ? 0x85 : 0x86) && meta[pos+1]=='q');
        pos += 3;
        if (!(i%2)) require(integer() == cols);
        require(integer() == 1);
        tensors[i] = records.at("data/" + storage);
        require(tensors[i].size() == rows*cols*sizeof(float));
    }
    return tensors;
}
} // namespace

std::array<double, 4> learn_camera_basis(const btk::runtime::State& state) noexcept {
    if (state.camera.has_value()) {
        const auto& c = *state.camera;
        const double fl = std::hypot(c[0], c[1]);
        const double rl = std::hypot(c[2], c[3]);
        if (fl > 1e-4 && rl > 1e-4) {
            return {c[0] / fl, c[1] / fl, c[2] / rl, c[3] / rl};
        }
    }
    return {0.0, 1.0, 1.0, 0.0};
}

std::array<double, 3> to_camera_local(
    double dx, double dy, double dz, const std::array<double, 4>& basis) noexcept {
    return {dx * basis[2] + dz * basis[3], dy, dx * basis[0] + dz * basis[1]};
}

int normalize_key_mask(int mask) noexcept {
    mask &= (btk::runtime::kKeyUp | btk::runtime::kKeyDown |
             btk::runtime::kKeyLeft | btk::runtime::kKeyRight);
    if ((mask & (btk::runtime::kKeyUp | btk::runtime::kKeyDown)) ==
        (btk::runtime::kKeyUp | btk::runtime::kKeyDown)) {
        mask &= ~(btk::runtime::kKeyUp | btk::runtime::kKeyDown);
    }
    if ((mask & (btk::runtime::kKeyLeft | btk::runtime::kKeyRight)) ==
        (btk::runtime::kKeyLeft | btk::runtime::kKeyRight)) {
        mask &= ~(btk::runtime::kKeyLeft | btk::runtime::kKeyRight);
    }
    return mask;
}

int key_mask_to_index(int mask) noexcept {
    const int norm = normalize_key_mask(mask);
    for (int i = 0; i < static_cast<int>(kLearnKeys.size()); ++i) {
        if (kLearnKeys[static_cast<std::size_t>(i)] == norm) return i;
    }
    return 0;
}

std::map<int, int> parse_learn_steer_log(const std::filesystem::path& csv_path) {
    std::map<int, int> out;
    std::ifstream in(csv_path);
    if (!in) return out;
    std::string line;
    while (std::getline(in, line)) {
        if (line.empty() || line.rfind("frame", 0) == 0) continue;
        std::vector<std::string> cols;
        std::size_t p = 0;
        while (p <= line.size()) {
            auto c = line.find(',', p);
            cols.push_back(c == std::string::npos ? line.substr(p) : line.substr(p, c - p));
            if (c == std::string::npos) break;
            p = c + 1;
        }
        if (cols.size() < 10) continue;
        try {
            const int frame = std::stoi(cols[0]);
            const int up = std::stoi(cols[6]);
            const int dn = std::stoi(cols[7]);
            const int lf = std::stoi(cols[8]);
            const int rt = std::stoi(cols[9]);
            int mask = 0;
            if (up) mask |= btk::runtime::kKeyUp;
            if (dn) mask |= btk::runtime::kKeyDown;
            if (lf) mask |= btk::runtime::kKeyLeft;
            if (rt) mask |= btk::runtime::kKeyRight;
            out[frame] = normalize_key_mask(mask);
        } catch (...) {
        }
    }
    return out;
}

std::array<float, kLearnObsSize> extract_learn_observation(
    const btk::runtime::State& state,
    const Terrain& ground,
    Guide& guide) {
    std::array<float, kLearnObsSize> out{};
    const auto basis = learn_camera_basis(state);
    const auto vel = to_camera_local(state.velocity.x, state.velocity.y, state.velocity.z, basis);
    out[0] = static_cast<float>(vel[0] / 0.5);
    out[1] = static_cast<float>(vel[1] / 0.5);
    out[2] = static_cast<float>(vel[2] / 0.5);

    int n = 3;
    std::vector<btk::core::Vec3d> way;
    if (!state.ball.empty()) {
        way = guide.ahead(state.at, state.ball, kLearnSeen.back());
    }
    double gone = 0.0;
    std::size_t m = 0;
    for (double far : kLearnSeen) {
        while (m + 1 < way.size() && gone < far) {
            gone += btk::core::v_len(btk::core::v_sub(way[m + 1], way[m]));
            ++m;
        }
        if (!way.empty()) {
            const auto wp = way[m];
            const auto loc = to_camera_local(
                wp.x - state.at.x, wp.y + kLearnBallRadius - state.at.y, wp.z - state.at.z, basis);
            out[static_cast<std::size_t>(n)] = static_cast<float>(loc[0] / far);
            out[static_cast<std::size_t>(n + 1)] = static_cast<float>(loc[1] / far);
            out[static_cast<std::size_t>(n + 2)] = static_cast<float>(loc[2] / far);
        }
        n += 3;
    }

    const double foot = state.at.y - kLearnBallRadius;
    for (int ri = -kLearnAround; ri <= kLearnAround; ++ri) {
        const double ro = static_cast<double>(ri * kLearnSpace);
        for (int fi = -kLearnAround; fi <= kLearnAround; ++fi) {
            const double fo = static_cast<double>(fi * kLearnSpace);
            const double wx = state.at.x + ro * basis[2] + fo * basis[0];
            const double wz = state.at.z + ro * basis[3] + fo * basis[1];
            const int32_t ci = static_cast<int32_t>(std::floor(wx / kCellSize));
            const int32_t cj = static_cast<int32_t>(std::floor(wz / kCellSize));
            const auto hs = ground.layers_at(ci, cj);
            float val = -2.0f;
            if (!hs.empty()) {
                double best_over = hs[0] - foot;
                for (std::size_t k = 1; k < hs.size(); ++k) {
                    const double ov = hs[k] - foot;
                    if (std::abs(ov) < std::abs(best_over)) best_over = ov;
                }
                val = static_cast<float>(std::clamp(best_over / 4.0, -2.0, 2.0));
            }
            out[static_cast<std::size_t>(n++)] = val;
        }
    }

    out[static_cast<std::size_t>(n++)] = (state.ball == "Wood") ? 1.0f : 0.0f;
    out[static_cast<std::size_t>(n++)] = (state.ball == "Stone") ? 1.0f : 0.0f;
    out[static_cast<std::size_t>(n++)] = (state.ball == "Paper") ? 1.0f : 0.0f;

    std::vector<std::pair<double, btk::core::Vec3d>> near_things;
    if (const auto& bodies = state.bodies(); bodies.has_value()) {
        for (const auto& [_, b] : *bodies) {
            if (b.name.rfind("Ball_", 0) == 0) continue;
            const double d = btk::core::v_len(btk::core::v_sub(b.position, state.at));
            if (d < kLearnThingNear) near_things.emplace_back(d, b.position);
        }
        std::sort(near_things.begin(), near_things.end(),
                  [](const auto& a, const auto& b) { return a.first < b.first; });
        if (near_things.size() > static_cast<std::size_t>(kLearnThings)) {
            near_things.resize(static_cast<std::size_t>(kLearnThings));
        }
    }
    for (const auto& [_, pos] : near_things) {
        const auto loc = to_camera_local(
            pos.x - state.at.x, pos.y - state.at.y, pos.z - state.at.z, basis);
        out[static_cast<std::size_t>(n)] = 1.0f;
        out[static_cast<std::size_t>(n + 1)] = static_cast<float>(loc[0] / kLearnThingNear);
        out[static_cast<std::size_t>(n + 2)] = static_cast<float>(loc[1] / kLearnThingNear);
        out[static_cast<std::size_t>(n + 3)] = static_cast<float>(loc[2] / kLearnThingNear);
        n += 4;
    }
    return out;
}

void PolicyNetwork::Linear::init(int in_d, int out_d, uint64_t& rng, float scale) {
    in_dim = in_d;
    out_dim = out_d;
    w.resize(static_cast<std::size_t>(out_d) * static_cast<std::size_t>(in_d));
    b.assign(static_cast<std::size_t>(out_d), 0.0f);
    gw.assign(w.size(), 0.0f);
    gb.assign(b.size(), 0.0f);
    mw.assign(w.size(), 0.0f);
    vw.assign(w.size(), 0.0f);
    mb.assign(b.size(), 0.0f);
    vb.assign(b.size(), 0.0f);
    const float std_dev = scale / std::sqrt(static_cast<float>(in_d));
    for (float& x : w) x = rand_normal(rng) * std_dev;
}

void PolicyNetwork::Linear::zero_grad() {
    std::fill(gw.begin(), gw.end(), 0.0f);
    std::fill(gb.begin(), gb.end(), 0.0f);
}

void PolicyNetwork::Linear::adam_step(
    float lr, float beta1, float beta2, float eps, int step, float grad_scale) {
    const float bc1 = 1.0f - std::pow(beta1, static_cast<float>(step));
    const float bc2 = 1.0f - std::pow(beta2, static_cast<float>(step));
    for (std::size_t i = 0; i < w.size(); ++i) {
        const float g = gw[i] * grad_scale;
        mw[i] = beta1 * mw[i] + (1.0f - beta1) * g;
        vw[i] = beta2 * vw[i] + (1.0f - beta2) * g * g;
        w[i] -= lr * (mw[i] / bc1) / (std::sqrt(vw[i] / bc2) + eps);
    }
    for (std::size_t i = 0; i < b.size(); ++i) {
        const float g = gb[i] * grad_scale;
        mb[i] = beta1 * mb[i] + (1.0f - beta1) * g;
        vb[i] = beta2 * vb[i] + (1.0f - beta2) * g * g;
        b[i] -= lr * (mb[i] / bc1) / (std::sqrt(vb[i] / bc2) + eps);
    }
}

PolicyNetwork::PolicyNetwork(int hidden, uint64_t seed) : hidden_(std::max(16, hidden)) {
    uint64_t rng = seed ? seed : 1ull;
    a1_.init(kLearnObsSize, hidden_, rng, 1.0f);
    a2_.init(hidden_, hidden_, rng, 1.0f);
    a3_.init(hidden_, 9, rng, 0.05f);
    v1_.init(kLearnObsSize, hidden_, rng, 1.0f);
    v2_.init(hidden_, hidden_, rng, 1.0f);
    v3_.init(hidden_, 1, rng, 1.0f);
}

namespace {

void linear_fwd(const std::vector<float>& w, const std::vector<float>& b,
                int in_d, int out_d, const float* x, float* y, bool apply_tanh) {
    for (int o = 0; o < out_d; ++o) {
        const float* row = w.data() + static_cast<std::size_t>(o) * static_cast<std::size_t>(in_d);
        float sum = b[static_cast<std::size_t>(o)];
        for (int i = 0; i < in_d; ++i) sum += row[i] * x[i];
        y[o] = apply_tanh ? std::tanh(sum) : sum;
    }
}

void linear_bwd(const std::vector<float>& w, std::vector<float>& gw, std::vector<float>& gb,
                int in_d, int out_d, const float* x, const float* dy, float* dx) {
    if (dx) std::fill(dx, dx + in_d, 0.0f);
    for (int o = 0; o < out_d; ++o) {
        const float g = dy[o];
        gb[static_cast<std::size_t>(o)] += g;
        const std::size_t base = static_cast<std::size_t>(o) * static_cast<std::size_t>(in_d);
        for (int i = 0; i < in_d; ++i) {
            gw[base + static_cast<std::size_t>(i)] += g * x[i];
            if (dx) dx[i] += w[base + static_cast<std::size_t>(i)] * g;
        }
    }
}

void softmax9(const std::array<float, 9>& logits, std::array<float, 9>& probs) {
    float mx = logits[0];
    for (int i = 1; i < 9; ++i) mx = std::max(mx, logits[static_cast<std::size_t>(i)]);
    float sum = 0.0f;
    for (int i = 0; i < 9; ++i) {
        probs[static_cast<std::size_t>(i)] = std::exp(logits[static_cast<std::size_t>(i)] - mx);
        sum += probs[static_cast<std::size_t>(i)];
    }
    const float inv = 1.0f / std::max(1e-12f, sum);
    for (int i = 0; i < 9; ++i) probs[static_cast<std::size_t>(i)] *= inv;
}

} // namespace

PolicyNetwork::ForwardOut PolicyNetwork::forward(const std::array<float, kLearnObsSize>& obs) const {
    std::vector<float> h1(static_cast<std::size_t>(hidden_));
    std::vector<float> h2(static_cast<std::size_t>(hidden_));
    ForwardOut out;
    linear_fwd(a1_.w, a1_.b, kLearnObsSize, hidden_, obs.data(), h1.data(), true);
    linear_fwd(a2_.w, a2_.b, hidden_, hidden_, h1.data(), h2.data(), true);
    linear_fwd(a3_.w, a3_.b, hidden_, 9, h2.data(), out.logits.data(), false);
    softmax9(out.logits, out.probs);

    linear_fwd(v1_.w, v1_.b, kLearnObsSize, hidden_, obs.data(), h1.data(), true);
    linear_fwd(v2_.w, v2_.b, hidden_, hidden_, h1.data(), h2.data(), true);
    linear_fwd(v3_.w, v3_.b, hidden_, 1, h2.data(), &out.value, false);
    return out;
}

int PolicyNetwork::argmax_action(const std::array<float, kLearnObsSize>& obs) const {
    const auto f = forward(obs);
    int best = 0;
    for (int i = 1; i < 9; ++i) {
        if (f.probs[static_cast<std::size_t>(i)] > f.probs[static_cast<std::size_t>(best)]) best = i;
    }
    return best;
}

int PolicyNetwork::sample_action(
    const std::array<float, kLearnObsSize>& obs, uint64_t& rng_state, float& log_prob, float& value) const {
    const auto f = forward(obs);
    value = f.value;
    const float u = rand_uniform(rng_state);
    float acc = 0.0f;
    int chosen = 8;
    for (int i = 0; i < 9; ++i) {
        acc += f.probs[static_cast<std::size_t>(i)];
        if (u <= acc) { chosen = i; break; }
    }
    log_prob = std::log(std::max(1e-8f, f.probs[static_cast<std::size_t>(chosen)]));
    return chosen;
}

float PolicyNetwork::bc_step(
    const std::vector<std::array<float, kLearnObsSize>>& obs_batch,
    const std::vector<int>& act_batch,
    float lr) {
    if (obs_batch.empty()) return 0.0f;
    a1_.zero_grad(); a2_.zero_grad(); a3_.zero_grad();

    std::vector<float> h1(static_cast<std::size_t>(hidden_));
    std::vector<float> h2(static_cast<std::size_t>(hidden_));
    std::vector<float> dh2(static_cast<std::size_t>(hidden_));
    std::vector<float> dh1(static_cast<std::size_t>(hidden_));
    const float inv_n = 1.0f / static_cast<float>(obs_batch.size());
    float total_loss = 0.0f;

    for (std::size_t bi = 0; bi < obs_batch.size(); ++bi) {
        const auto& x = obs_batch[bi];
        const int target = std::clamp(act_batch[bi], 0, 8);
        std::array<float, 9> logits{}, probs{};
        linear_fwd(a1_.w, a1_.b, kLearnObsSize, hidden_, x.data(), h1.data(), true);
        linear_fwd(a2_.w, a2_.b, hidden_, hidden_, h1.data(), h2.data(), true);
        linear_fwd(a3_.w, a3_.b, hidden_, 9, h2.data(), logits.data(), false);
        softmax9(logits, probs);
        total_loss -= std::log(std::max(1e-8f, probs[static_cast<std::size_t>(target)]));

        std::array<float, 9> dlogits{};
        for (int k = 0; k < 9; ++k) {
            dlogits[static_cast<std::size_t>(k)] =
                (probs[static_cast<std::size_t>(k)] - (k == target ? 1.0f : 0.0f)) * inv_n;
        }
        linear_bwd(a3_.w, a3_.gw, a3_.gb, hidden_, 9, h2.data(), dlogits.data(), dh2.data());
        for (int i = 0; i < hidden_; ++i) dh2[static_cast<std::size_t>(i)] *= (1.0f - h2[static_cast<std::size_t>(i)] * h2[static_cast<std::size_t>(i)]);
        linear_bwd(a2_.w, a2_.gw, a2_.gb, hidden_, hidden_, h1.data(), dh2.data(), dh1.data());
        for (int i = 0; i < hidden_; ++i) dh1[static_cast<std::size_t>(i)] *= (1.0f - h1[static_cast<std::size_t>(i)] * h1[static_cast<std::size_t>(i)]);
        linear_bwd(a1_.w, a1_.gw, a1_.gb, kLearnObsSize, hidden_, x.data(), dh1.data(), nullptr);
    }

    ++adam_step_;
    a1_.adam_step(lr, 0.9f, 0.999f, 1e-5f, adam_step_, 1.0f);
    a2_.adam_step(lr, 0.9f, 0.999f, 1e-5f, adam_step_, 1.0f);
    a3_.adam_step(lr, 0.9f, 0.999f, 1e-5f, adam_step_, 1.0f);
    return total_loss * inv_n;
}

float PolicyNetwork::ppo_step(
    const std::vector<std::array<float, kLearnObsSize>>& obs_batch,
    const std::vector<int>& act_batch,
    const std::vector<float>& old_log_probs,
    const std::vector<float>& advantages,
    const std::vector<float>& returns,
    float lr,
    float clip_eps,
    float entropy_coef,
    float max_grad_norm) {
    if (obs_batch.empty()) return 0.0f;
    a1_.zero_grad(); a2_.zero_grad(); a3_.zero_grad();
    v1_.zero_grad(); v2_.zero_grad(); v3_.zero_grad();

    const std::size_t n = obs_batch.size();
    const float inv_n = 1.0f / static_cast<float>(n);

    // Normalize advantages
    float mean_adv = 0.0f;
    for (float a : advantages) mean_adv += a;
    mean_adv *= inv_n;
    float var_adv = 0.0f;
    for (float a : advantages) { const float d = a - mean_adv; var_adv += d * d; }
    const float std_adv = std::sqrt(var_adv * inv_n) + 1e-8f;

    std::vector<float> h1(static_cast<std::size_t>(hidden_));
    std::vector<float> h2(static_cast<std::size_t>(hidden_));
    std::vector<float> dh2(static_cast<std::size_t>(hidden_));
    std::vector<float> dh1(static_cast<std::size_t>(hidden_));
    float total_loss = 0.0f;

    for (std::size_t bi = 0; bi < n; ++bi) {
        const auto& x = obs_batch[bi];
        const int act = std::clamp(act_batch[bi], 0, 8);
        const float adv = (advantages[bi] - mean_adv) / std_adv;

        // Actor forward
        std::array<float, 9> logits{}, probs{};
        linear_fwd(a1_.w, a1_.b, kLearnObsSize, hidden_, x.data(), h1.data(), true);
        linear_fwd(a2_.w, a2_.b, hidden_, hidden_, h1.data(), h2.data(), true);
        linear_fwd(a3_.w, a3_.b, hidden_, 9, h2.data(), logits.data(), false);
        softmax9(logits, probs);

        const float logp = std::log(std::max(1e-8f, probs[static_cast<std::size_t>(act)]));
        const float ratio = std::exp(std::clamp(logp - old_log_probs[bi], -10.0f, 10.0f));
        const float clipped = std::clamp(ratio, 1.0f - clip_eps, 1.0f + clip_eps);
        const float surr1 = ratio * adv;
        const float surr2 = clipped * adv;
        const bool active = (surr1 <= surr2);
        const float dloss_dlogp = active ? (-ratio * adv * inv_n) : 0.0f;

        float entropy = 0.0f;
        for (int k = 0; k < 9; ++k) {
            const float pk = std::max(1e-8f, probs[static_cast<std::size_t>(k)]);
            entropy -= pk * std::log(pk);
        }
        total_loss += (-std::min(surr1, surr2) - entropy_coef * entropy) * inv_n;

        std::array<float, 9> dlogits{};
        for (int k = 0; k < 9; ++k) {
            const float pk = std::max(1e-8f, probs[static_cast<std::size_t>(k)]);
            const float dlogp_dz = (k == act ? 1.0f : 0.0f) - pk;
            const float dent_dz = -pk * (std::log(pk) + entropy);
            dlogits[static_cast<std::size_t>(k)] = dloss_dlogp * dlogp_dz - entropy_coef * inv_n * dent_dz;
        }
        linear_bwd(a3_.w, a3_.gw, a3_.gb, hidden_, 9, h2.data(), dlogits.data(), dh2.data());
        for (int i = 0; i < hidden_; ++i) dh2[static_cast<std::size_t>(i)] *= (1.0f - h2[static_cast<std::size_t>(i)] * h2[static_cast<std::size_t>(i)]);
        linear_bwd(a2_.w, a2_.gw, a2_.gb, hidden_, hidden_, h1.data(), dh2.data(), dh1.data());
        for (int i = 0; i < hidden_; ++i) dh1[static_cast<std::size_t>(i)] *= (1.0f - h1[static_cast<std::size_t>(i)] * h1[static_cast<std::size_t>(i)]);
        linear_bwd(a1_.w, a1_.gw, a1_.gb, kLearnObsSize, hidden_, x.data(), dh1.data(), nullptr);

        // Critic forward + MSE backward
        float val = 0.0f;
        linear_fwd(v1_.w, v1_.b, kLearnObsSize, hidden_, x.data(), h1.data(), true);
        linear_fwd(v2_.w, v2_.b, hidden_, hidden_, h1.data(), h2.data(), true);
        linear_fwd(v3_.w, v3_.b, hidden_, 1, h2.data(), &val, false);
        const float err = val - returns[bi];
        total_loss += 0.5f * err * err * inv_n;
        float dv = err * inv_n;
        linear_bwd(v3_.w, v3_.gw, v3_.gb, hidden_, 1, h2.data(), &dv, dh2.data());
        for (int i = 0; i < hidden_; ++i) dh2[static_cast<std::size_t>(i)] *= (1.0f - h2[static_cast<std::size_t>(i)] * h2[static_cast<std::size_t>(i)]);
        linear_bwd(v2_.w, v2_.gw, v2_.gb, hidden_, hidden_, h1.data(), dh2.data(), dh1.data());
        for (int i = 0; i < hidden_; ++i) dh1[static_cast<std::size_t>(i)] *= (1.0f - h1[static_cast<std::size_t>(i)] * h1[static_cast<std::size_t>(i)]);
        linear_bwd(v1_.w, v1_.gw, v1_.gb, kLearnObsSize, hidden_, x.data(), dh1.data(), nullptr);
    }

    // Global L2 gradient norm clipping
    double gnorm2 = 0.0;
    auto acc_norm = [&](const Linear& l) {
        for (float g : l.gw) gnorm2 += static_cast<double>(g) * g;
        for (float g : l.gb) gnorm2 += static_cast<double>(g) * g;
    };
    acc_norm(a1_); acc_norm(a2_); acc_norm(a3_);
    acc_norm(v1_); acc_norm(v2_); acc_norm(v3_);
    const float gnorm = static_cast<float>(std::sqrt(gnorm2));
    const float gscale = (gnorm > max_grad_norm && gnorm > 1e-8f) ? (max_grad_norm / gnorm) : 1.0f;

    ++adam_step_;
    for (Linear* l : {&a1_, &a2_, &a3_, &v1_, &v2_, &v3_}) {
        l->adam_step(lr, 0.9f, 0.999f, 1e-5f, adam_step_, gscale);
    }
    return total_loss;
}

void PolicyNetwork::save(const std::filesystem::path& path) const {
    if (path.has_parent_path()) std::filesystem::create_directories(path.parent_path());
    std::ofstream out(path, std::ios::binary);
    if (!out) throw std::runtime_error("cannot write policy model: " + path.string());
    const uint32_t hdr[3] = {kModelMagic, kModelVersion, static_cast<uint32_t>(hidden_)};
    out.write(reinterpret_cast<const char*>(hdr), sizeof(hdr));
    auto write_lin = [&](const Linear& l) {
        out.write(reinterpret_cast<const char*>(l.w.data()), static_cast<std::streamsize>(l.w.size() * sizeof(float)));
        out.write(reinterpret_cast<const char*>(l.b.data()), static_cast<std::streamsize>(l.b.size() * sizeof(float)));
    };
    write_lin(a1_); write_lin(a2_); write_lin(a3_);
    write_lin(v1_); write_lin(v2_); write_lin(v3_);
}

void PolicyNetwork::load(const std::filesystem::path& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) throw std::runtime_error("cannot open policy model: " + path.string());
    uint32_t hdr[3] = {0, 0, 0};
    in.read(reinterpret_cast<char*>(hdr), sizeof(hdr));
    if (in && hdr[0] == 0x04034b50u) {
        const auto size = std::filesystem::file_size(path);
        if (size > 2*1024*1024) throw std::runtime_error("unexpected Player checkpoint size");
        std::string zip(size,'\0');
        in.seekg(0);
        if (!in.read(zip.data(),static_cast<std::streamsize>(size))) throw std::runtime_error("short checkpoint");
        const auto tensors = player_tensors(zip);
        PolicyNetwork imported(256,1);
        std::size_t i = 0;
        for (auto* layer : {&imported.a1_,&imported.a2_,&imported.a3_,&imported.v1_,&imported.v2_,&imported.v3_}) {
            for (auto* values : {&layer->w,&layer->b}) {
                const auto tensor = tensors[i++];
                if (tensor.size() != values->size()*sizeof(float)) throw std::runtime_error("invalid layer shape");
                std::memcpy(values->data(),tensor.data(),tensor.size());
            }
        }
        *this = std::move(imported);
        return;
    }
    if (!in || hdr[0] != kModelMagic || hdr[1] != kModelVersion) {
        throw std::runtime_error("invalid policy model header: " + path.string());
    }
    if (static_cast<int>(hdr[2]) != hidden_) {
        *this = PolicyNetwork(static_cast<int>(hdr[2]), 1);
    }
    auto read_lin = [&](Linear& l) {
        in.read(reinterpret_cast<char*>(l.w.data()), static_cast<std::streamsize>(l.w.size() * sizeof(float)));
        in.read(reinterpret_cast<char*>(l.b.data()), static_cast<std::streamsize>(l.b.size() * sizeof(float)));
    };
    read_lin(a1_); read_lin(a2_); read_lin(a3_);
    read_lin(v1_); read_lin(v2_); read_lin(v3_);
    if (!in) throw std::runtime_error("truncated policy model: " + path.string());
}

std::string LearnSummary::to_json(bool pretty) const {
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_int(doc.get(), root, "lessons", lessons);
    yyjson_mut_obj_add_int(doc.get(), root, "bc_samples", bc_samples);
    yyjson_mut_obj_add_real(doc.get(), root, "bc_accuracy", bc_accuracy);
    yyjson_mut_obj_add_int(doc.get(), root, "route_frame", route_frame);
    if (best_frame.has_value()) yyjson_mut_obj_add_int(doc.get(), root, "best_frame", *best_frame);
    if (best_autonomous_frame.has_value()) {
        yyjson_mut_obj_add_int(doc.get(), root, "best_autonomous_frame", *best_autonomous_frame);
    }
    auto ms = model_out.string();
    yyjson_mut_obj_add_strcpy(doc.get(), root, "model", ms.c_str());
    if (learnt_ctl.has_value()) {
        auto ls = learnt_ctl->string();
        yyjson_mut_obj_add_strcpy(doc.get(), root, "learnt_ctl", ls.c_str());
    }
    if (autonomous_ctl.has_value()) {
        auto as = autonomous_ctl->string();
        yyjson_mut_obj_add_strcpy(doc.get(), root, "autonomous_ctl", as.c_str());
    }
    return doc.dump(pretty ? YYJSON_WRITE_PRETTY : 0);
}

LearnSummary run_learn_session(const LearnConfig& cfg) {
    std::filesystem::create_directories(cfg.work);
    std::vector<std::string> raw_lines;
    {
        std::ifstream in(cfg.route_ctl);
        if (!in) throw std::runtime_error("cannot read route.ctl: " + cfg.route_ctl.string());
        std::string line;
        while (std::getline(in, line)) {
            while (!line.empty() && (line.back() == '\r' || line.back() == '\n')) line.pop_back();
            if (!line.empty()) raw_lines.push_back(std::move(line));
        }
    }

    LevelAnalysis level(cfg.nmo, cfg.game, cfg.level_nmo, cfg.work / "ground");
    const auto& ground = level.ground();
    const auto& static_w = level.static_ways();
    const auto& goals = level.goals();

    std::vector<std::string> resets;
    for (const auto& [k, _] : ground.marks) {
        if (k.rfind("PR_Resetpoint_", 0) == 0) resets.push_back(k);
    }
    std::sort(resets.begin(), resets.end());

    std::vector<std::unique_ptr<Guide>> guides;
    for (std::size_t i = 0; i < std::min(goals.size(), resets.size()); ++i) {
        auto g = std::make_unique<Guide>(static_w, ground.marks.at(goals[i]));
        auto r = ground.marks.at(resets[i]);
        // Warm Dijkstra without locking a narrow origin so arbitrary off-track states still get distances
        g->remaining(r, cfg.start_ball);
        guides.push_back(std::move(g));
    }
    if (guides.empty()) throw std::runtime_error("no sector goals found for learn session");

    auto commands = std::move(raw_lines);
    const bool has_steer_cmds = std::any_of(commands.begin(), commands.end(), [](const std::string& c) {
        return c.rfind("steer ", 0) == 0;
    });
    const auto demo_trace_csv = cfg.work / "demo_steer.csv";
    if (has_steer_cmds) {
        std::error_code ec;
        std::filesystem::remove(demo_trace_csv, ec);
    }

    auto sim0 = PoolSim::start(
        cfg.nmo, cfg.game, level.path(), cfg.work / "game", 1, cfg.start_ball,
        std::max(1, cfg.workers));
    const auto opening = sim0->opening();
    const int base_frame = sim0->state().frame;
    const int base_marks = sim0->state().checkpoints;

    if (btk::runtime::strip_route_opening(commands, opening) &&
        !commands.empty() && commands.back() == "step 300 0") {
        commands.pop_back();
    }

    if (has_steer_cmds) {
        // Record the steer key log on a short-lived single-stream control process
        // (--steer-log is unsupported under --pool and flushes cleanly on exit).
        btk::runtime::LaunchControlOptions lopts;
        lopts.sector = 1;
        lopts.ball = cfg.start_ball;
        lopts.region = false;
        lopts.pool = 0;
        lopts.steer_log = demo_trace_csv;
        auto proc = btk::runtime::launch_control(
            cfg.nmo, cfg.game, level.path(), cfg.work / "demo_trace", lopts);
        auto send_cmd = [&](const std::string& cmd) -> btk::runtime::State {
            proc.write_line(cmd);
            std::string line;
            if (!proc.read_line(line)) {
                throw std::runtime_error("demo steer replay ended unexpectedly on: " + cmd);
            }
            return btk::runtime::read_state(line);
        };
        std::string first_line;
        if (proc.read_line(first_line)) {
            std::vector<std::string> rec_opening;
            auto st = btk::runtime::advance_opening(
                btk::runtime::read_state(first_line), 1, rec_opening, send_cmd);
            for (const auto& cmd : commands) {
                if (st.finished) break;
                st = send_cmd(cmd);
            }
        }
        proc.close_stdin();
        (void)proc.read_remaining();
        (void)proc.wait();
    }

    auto guide_for = [&](const btk::runtime::State& st) -> Guide& {
        const std::size_t idx = std::min(
            guides.size() - 1,
            static_cast<std::size_t>(std::max(0, st.checkpoints - base_marks)));
        return *guides[idx];
    };

    // Build checkpoint starts along the route every kLearnEvery frames + collect BC demonstrations
    std::vector<std::shared_ptr<PoolSim>> starts;
    starts.push_back(sim0->fork());
    int kept_frame = sim0->state().frame;
    std::vector<std::array<float, kLearnObsSize>> demo_obs;
    std::vector<int> demo_act;

    for (const auto& cmd : commands) {
        if (cmd.rfind("step ", 0) == 0) {
            std::istringstream iss(cmd);
            std::string tok;
            int frames = 0, mask = 0;
            iss >> tok >> frames >> mask;
            const int act_idx = key_mask_to_index(mask);
            int rem = frames;
            while (rem > 0 && !sim0->state().finished) {
                const int chunk = std::min(rem, kLearnHold);
                if (!sim0->state().ball.empty()) {
                    demo_obs.push_back(extract_learn_observation(sim0->state(), ground, guide_for(sim0->state())));
                    demo_act.push_back(act_idx);
                }
                const auto& st = sim0->step(chunk, normalize_key_mask(mask));
                if (st.frame - kept_frame >= kLearnEvery && !st.ball.empty() && !st.finished) {
                    starts.push_back(sim0->fork());
                    kept_frame = st.frame;
                }
                rem -= chunk;
            }
        } else {
            const auto& st = sim0->run(cmd);
            if (st.frame - kept_frame >= kLearnEvery && !st.ball.empty() && !st.finished) {
                starts.push_back(sim0->fork());
                kept_frame = st.frame;
            }
        }
    }
    const int route_frames = sim0->state().frame - base_frame;
    sim0->close();

    // If the route used `steer` commands, parse the recorded steer trace so BC warm-start
    // collects real (observation, key) demonstrations instead of 0 samples.
    if (has_steer_cmds && std::filesystem::is_regular_file(demo_trace_csv)) {
        const auto key_by_frame = parse_learn_steer_log(demo_trace_csv);
        if (!key_by_frame.empty()) {
            auto trace_sim = starts[0]->fork();
            int f = trace_sim->state().frame;
            const int end_f = key_by_frame.rbegin()->first;
            while (f <= end_f && !trace_sim->state().finished) {
                auto kit = key_by_frame.lower_bound(f);
                const int raw_mask = (kit != key_by_frame.end()) ? kit->second : 0;
                const int norm_mask = normalize_key_mask(raw_mask);
                if (!trace_sim->state().ball.empty()) {
                    demo_obs.push_back(extract_learn_observation(trace_sim->state(), ground, guide_for(trace_sim->state())));
                    demo_act.push_back(key_mask_to_index(norm_mask));
                }
                const auto& st = trace_sim->step(kLearnHold, norm_mask);
                f = st.frame;
            }
            trace_sim->close();
        }
    }

    PolicyNetwork net(cfg.hidden, 1);
    if (cfg.model_path.has_value()) {
        net.load(*cfg.model_path);
    }

    LearnSummary summary;
    summary.route_frame = base_frame + route_frames;
    summary.bc_samples = static_cast<int>(demo_act.size());
    summary.model_out = cfg.work / "player.btknet";

    uint64_t rng = 0xBEEF12345678ull;
    if (cfg.bc_epochs > 0 && !demo_act.empty() && !cfg.model_path.has_value()) {
        std::vector<std::size_t> order(demo_act.size());
        std::iota(order.begin(), order.end(), 0);
        const std::size_t bsz = std::min<std::size_t>(128, demo_act.size());
        for (int ep = 0; ep < cfg.bc_epochs; ++ep) {
            for (std::size_t i = order.size() - 1; i > 0; --i) {
                std::swap(order[i], order[static_cast<std::size_t>(splitmix64(rng) % (i + 1))]);
            }
            for (std::size_t off = 0; off < order.size(); off += bsz) {
                const std::size_t end = std::min(order.size(), off + bsz);
                std::vector<std::array<float, kLearnObsSize>> bo;
                std::vector<int> ba;
                bo.reserve(end - off);
                ba.reserve(end - off);
                for (std::size_t j = off; j < end; ++j) {
                    bo.push_back(demo_obs[order[j]]);
                    ba.push_back(demo_act[order[j]]);
                }
                net.bc_step(bo, ba, 1e-3f);
            }
        }
        int correct = 0;
        for (std::size_t i = 0; i < demo_obs.size(); ++i) {
            if (net.argmax_action(demo_obs[i]) == demo_act[i]) ++correct;
        }
        summary.bc_accuracy = static_cast<double>(correct) / static_cast<double>(demo_obs.size());
        if (cfg.log) {
            std::ostringstream oss;
            oss << "bc warm-start: " << demo_act.size() << " samples, " << cfg.bc_epochs
                << " epochs, acc " << std::fixed << std::setprecision(1) << (summary.bc_accuracy * 100.0) << "%";
            cfg.log(oss.str());
        }
    }

    // PPO rollout + GAE updates over parallel PoolSim branches
    const int n_envs = std::max(1, std::min(cfg.games, static_cast<int>(starts.size())));
    constexpr int kSteps = 64;
    constexpr float kGamma = 0.995f;
    constexpr float kLambda = 0.95f;

    struct EnvSlot {
        std::shared_ptr<PoolSim> sim;
        std::size_t start_idx = 0;
        int deaths = 0;
        int marks = 0;
        int steps = 0;
        int since_progress = 0;
        double best_left = std::numeric_limits<double>::infinity();
        double prev_left = std::numeric_limits<double>::infinity();
    };
    std::vector<double> start_attempts(starts.size(), 1.0);
    std::vector<double> start_fails(starts.size(), 1.0);

    auto pick_weighted_start = [&]() -> std::size_t {
        double total_w = 0.0;
        std::vector<double> weights(starts.size(), 1.0);
        for (std::size_t i = 0; i < starts.size(); ++i) {
            weights[i] = 0.25 + (start_fails[i] / start_attempts[i]);
            total_w += weights[i];
        }
        double r = (static_cast<double>(splitmix64(rng) & 0xFFFFFFu) / static_cast<double>(0x1000000u)) * total_w;
        for (std::size_t i = 0; i < starts.size(); ++i) {
            r -= weights[i];
            if (r <= 0.0) return i;
        }
        return starts.size() - 1;
    };

    auto reset_env = [&](EnvSlot& e, bool failed_last) {
        if (e.sim) {
            start_attempts[e.start_idx] += 1.0;
            if (failed_last) start_fails[e.start_idx] += 1.0;
            e.sim->close();
        }
        const std::size_t pick = pick_weighted_start();
        e.start_idx = pick;
        e.sim = starts[pick]->fork();
        e.deaths = e.sim->state().deaths;
        e.marks = e.sim->state().checkpoints;
        e.steps = 0;
        e.since_progress = 0;
        const double l = guide_for(e.sim->state()).remaining(e.sim->state().at, e.sim->state().ball);
        e.best_left = (l < kNowhere) ? l : std::numeric_limits<double>::infinity();
        e.prev_left = e.best_left;
    };

    std::vector<EnvSlot> envs(static_cast<std::size_t>(n_envs));
    for (auto& e : envs) reset_env(e, false);

    const auto t_start = std::chrono::steady_clock::now();
    const double budget_sec = std::max(0.0, cfg.minutes * 60.0);

    while (true) {
        const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
        if (cfg.max_lessons > 0 && summary.lessons >= cfg.max_lessons) break;
        if (cfg.max_lessons == 0 && elapsed >= budget_sec) break;
        ++summary.lessons;

        const std::size_t total = static_cast<std::size_t>(kSteps * n_envs);
        std::vector<std::array<float, kLearnObsSize>> traj_obs(total);
        std::vector<int> traj_act(total, 0);
        std::vector<float> traj_logp(total, 0.0f);
        std::vector<float> traj_val(total, 0.0f);
        std::vector<float> traj_rew(total, 0.0f);
        std::vector<float> traj_done(total, 0.0f);

        for (int t = 0; t < kSteps; ++t) {
            for (int ei = 0; ei < n_envs; ++ei) {
                auto& e = envs[static_cast<std::size_t>(ei)];
                const std::size_t slot = static_cast<std::size_t>(t * n_envs + ei);
                traj_obs[slot] = extract_learn_observation(e.sim->state(), ground, guide_for(e.sim->state()));
                float lp = 0.0f, val = 0.0f;
                const int act = net.sample_action(traj_obs[slot], rng, lp, val);
                traj_act[slot] = act;
                traj_logp[slot] = lp;
                traj_val[slot] = val;
                e.sim->send_step(kLearnHold, kLearnKeys[static_cast<std::size_t>(act)]);
            }
            for (int ei = 0; ei < n_envs; ++ei) {
                auto& e = envs[static_cast<std::size_t>(ei)];
                const std::size_t slot = static_cast<std::size_t>(t * n_envs + ei);
                const auto& st = e.sim->receive();
                ++e.steps;

                float rew = -0.01f;
                bool done = false;
                bool failed_ep = false;
                if (st.finished && st.deaths == e.deaths) {
                    rew += 50.0f;
                    done = true;
                } else if (st.deaths != e.deaths) {
                    rew -= 10.0f;
                    done = true;
                    failed_ep = true;
                } else if (st.checkpoints > e.marks) {
                    rew += 15.0f;
                    e.marks = st.checkpoints;
                    e.since_progress = 0;
                    const double l = guide_for(st).remaining(st.at, st.ball);
                    e.best_left = (l < kNowhere) ? l : std::numeric_limits<double>::infinity();
                    e.prev_left = e.best_left;
                } else {
                    const double l = st.ball.empty() ? kNowhere : guide_for(st).remaining(st.at, st.ball);
                    if (l < kNowhere && l < e.best_left - 0.1) {
                        rew += static_cast<float>(std::min(5.0, (e.best_left - l) * 0.25));
                        e.best_left = l;
                        e.since_progress = 0;
                    } else {
                        if (l < kNowhere && e.prev_left < kNowhere && l > e.prev_left + 0.2) {
                            rew -= 0.05f;
                        }
                        ++e.since_progress;
                    }
                    if (l < kNowhere) e.prev_left = l;
                    if (e.since_progress >= kLearnStuck || e.steps >= kLearnLongest) {
                        done = true;
                        failed_ep = true;
                    }
                }
                traj_rew[slot] = rew;
                traj_done[slot] = done ? 1.0f : 0.0f;
                if (done) reset_env(e, failed_ep);
            }
        }

        // GAE advantage & returns
        std::vector<float> traj_adv(total, 0.0f);
        std::vector<float> traj_ret(total, 0.0f);
        for (int ei = 0; ei < n_envs; ++ei) {
            auto& e = envs[static_cast<std::size_t>(ei)];
            const auto last_obs = extract_learn_observation(e.sim->state(), ground, guide_for(e.sim->state()));
            float next_val = net.forward(last_obs).value;
            float gae = 0.0f;
            for (int t = kSteps - 1; t >= 0; --t) {
                const std::size_t slot = static_cast<std::size_t>(t * n_envs + ei);
                const float on = 1.0f - traj_done[slot];
                const float delta = traj_rew[slot] + kGamma * next_val * on - traj_val[slot];
                gae = delta + kGamma * kLambda * on * gae;
                traj_adv[slot] = gae;
                traj_ret[slot] = gae + traj_val[slot];
                next_val = traj_val[slot];
            }
        }

        // Shuffled mini-batch PPO updates
        std::vector<std::size_t> mb_order(total);
        std::iota(mb_order.begin(), mb_order.end(), 0);
        const std::size_t mb_size = std::min<std::size_t>(64, total);
        for (int ep = 0; ep < 4; ++ep) {
            for (std::size_t i = mb_order.size() - 1; i > 0; --i) {
                std::swap(mb_order[i], mb_order[static_cast<std::size_t>(splitmix64(rng) % (i + 1))]);
            }
            for (std::size_t off = 0; off < total; off += mb_size) {
                const std::size_t end = std::min(total, off + mb_size);
                std::vector<std::array<float, kLearnObsSize>> bo;
                std::vector<int> ba;
                std::vector<float> blp, badv, bret;
                bo.reserve(end - off); ba.reserve(end - off);
                blp.reserve(end - off); badv.reserve(end - off); bret.reserve(end - off);
                for (std::size_t j = off; j < end; ++j) {
                    const std::size_t idx = mb_order[j];
                    bo.push_back(traj_obs[idx]);
                    ba.push_back(traj_act[idx]);
                    blp.push_back(traj_logp[idx]);
                    badv.push_back(traj_adv[idx]);
                    bret.push_back(traj_ret[idx]);
                }
                net.ppo_step(bo, ba, blp, badv, bret);
            }
        }
        if (summary.lessons % 10 == 0) {
            net.save(summary.model_out);
            if (cfg.log) {
                cfg.log("lesson " + std::to_string(summary.lessons) + " saved checkpoint to " + summary.model_out.string());
            }
        }
    }

    // Zero-rollback autonomous evaluation from level start
    if (cfg.eval_episodes > 0) {
        const int limit = base_frame + route_frames + kLearnLongest * kLearnHold;
        for (int ep = 0; ep < cfg.eval_episodes; ++ep) {
            auto es = starts[0]->fork();
            const int d0 = es->state().deaths;
            std::vector<std::string> cmds;
            int since = 0;
            double best_l = std::numeric_limits<double>::infinity();
            int marks = es->state().checkpoints;
            while (!es->state().finished && es->state().deaths == d0 &&
                   es->state().frame < limit && since < kLearnStuck) {
                const auto obs = extract_learn_observation(es->state(), ground, guide_for(es->state()));
                const int act = net.argmax_action(obs);
                const int key = kLearnKeys[static_cast<std::size_t>(act)];
                cmds.push_back("step " + std::to_string(kLearnHold) + " " + std::to_string(key));
                const auto& st = es->step(kLearnHold, key);
                if (st.checkpoints > marks) {
                    marks = st.checkpoints;
                    best_l = std::numeric_limits<double>::infinity();
                    since = 0;
                } else {
                    const double l = st.ball.empty() ? kNowhere : guide_for(st).remaining(st.at, st.ball);
                    if (l < kNowhere && l < best_l - 0.5) { best_l = l; since = 0; }
                    else ++since;
                }
            }
            if (es->state().finished && es->state().deaths == d0) {
                const int fr = es->state().frame;
                if (!summary.best_autonomous_frame.has_value() || fr < *summary.best_autonomous_frame) {
                    summary.best_autonomous_frame = fr;
                    summary.best_frame = fr;
                    const auto ctl_path = cfg.work / "autonomous.ctl";
                    std::ofstream out(ctl_path);
                    for (const auto& c : opening) out << c << "\n";
                    for (const auto& c : cmds) out << c << "\n";
                    out << "step 300 0\n";
                    summary.autonomous_ctl = ctl_path;
                    summary.learnt_ctl = ctl_path;
                }
            }
            es->close();
        }
    }

    for (auto& e : envs) if (e.sim) e.sim->close();
    for (auto& s : starts) if (s) s->close();
    net.save(summary.model_out);
    return summary;
}

} // namespace btk::autoplay
