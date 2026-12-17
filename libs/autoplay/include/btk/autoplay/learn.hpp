#pragma once

#include "btk/autoplay/guide.hpp"
#include "btk/autoplay/pool.hpp"
#include "btk/autoplay/terrain.hpp"
#include "btk/runtime/control.hpp"

#include <array>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace btk::autoplay {

inline constexpr int kLearnHold = 4;
inline constexpr std::array<int, 9> kLearnKeys = {{
    0,
    btk::runtime::kKeyUp,
    btk::runtime::kKeyDown,
    btk::runtime::kKeyLeft,
    btk::runtime::kKeyRight,
    btk::runtime::kKeyUp | btk::runtime::kKeyLeft,
    btk::runtime::kKeyUp | btk::runtime::kKeyRight,
    btk::runtime::kKeyDown | btk::runtime::kKeyLeft,
    btk::runtime::kKeyDown | btk::runtime::kKeyRight,
}};
inline constexpr double kLearnBallRadius = 2.0;
inline constexpr int kLearnAround = 4;
inline constexpr int kLearnSpace = 2;
inline constexpr std::array<double, 3> kLearnSeen = {6.0, 14.0, 30.0};
inline constexpr int kLearnEvery = 150;
inline constexpr int kLearnLongest = 400;
inline constexpr int kLearnStuck = 60;
inline constexpr int kLearnThings = 4;
inline constexpr double kLearnThingNear = 24.0;
inline constexpr int kLearnObsSize =
    3 + 3 * 3 + (2 * kLearnAround + 1) * (2 * kLearnAround + 1) + 3 + 4 * kLearnThings; // 112

/// Unit horizontal camera basis `(fx, fz, rx, rz)`; falls back to world `+Z/+X`.
std::array<double, 4> learn_camera_basis(const btk::runtime::State& state) noexcept;

/// Rotates world vector `(dx, dy, dz)` into camera-local `(right, up, forward)`.
std::array<double, 3> to_camera_local(
    double dx, double dy, double dz, const std::array<double, 4>& basis) noexcept;

/// Cancels opposing arrow keys so any 4-bit mask maps cleanly into `kLearnKeys`.
int normalize_key_mask(int mask) noexcept;

/// Maps a normalized key mask to its index in `kLearnKeys` (0..8).
int key_mask_to_index(int mask) noexcept;

/// Parses `frame -> normalized arrow-key bitmask` from a `--steer-log` CSV file.
std::map<int, int> parse_learn_steer_log(const std::filesystem::path& csv_path);

/// Extracts the 112-dim camera-local observation vector matching `ballance.autoplay.learn.Course.sees`.
std::array<float, kLearnObsSize> extract_learn_observation(
    const btk::runtime::State& state,
    const Terrain& ground,
    Guide& guide);

/// Zero-dependency 2-layer Tanh Actor-Critic MLP (`112 -> H -> H -> 9` + `112 -> H -> H -> 1`)
/// with Adam optimizer, behavior-cloning cross-entropy updates, PPO clipped surrogate updates,
/// and binary `.btknet` persistence.
class PolicyNetwork {
public:
    explicit PolicyNetwork(int hidden = 128, uint64_t seed = 1);

    int hidden_size() const noexcept { return hidden_; }

    struct ForwardOut {
        std::array<float, 9> logits{};
        std::array<float, 9> probs{};
        float value = 0.0f;
    };

    ForwardOut forward(const std::array<float, kLearnObsSize>& obs) const;
    int argmax_action(const std::array<float, kLearnObsSize>& obs) const;
    int sample_action(const std::array<float, kLearnObsSize>& obs, uint64_t& rng_state, float& log_prob, float& value) const;

    /// Runs one Adam behavior-cloning mini-batch step; returns mean cross-entropy loss.
    float bc_step(
        const std::vector<std::array<float, kLearnObsSize>>& obs_batch,
        const std::vector<int>& act_batch,
        float lr = 1e-3f);

    /// Runs one clipped PPO mini-batch step with entropy bonus and gradient-norm clipping.
    float ppo_step(
        const std::vector<std::array<float, kLearnObsSize>>& obs_batch,
        const std::vector<int>& act_batch,
        const std::vector<float>& old_log_probs,
        const std::vector<float>& advantages,
        const std::vector<float>& returns,
        float lr = 3e-4f,
        float clip_eps = 0.2f,
        float entropy_coef = 0.01f,
        float max_grad_norm = 0.5f);

    void save(const std::filesystem::path& path) const;
    void load(const std::filesystem::path& path);

private:
    struct Linear {
        int in_dim = 0;
        int out_dim = 0;
        std::vector<float> w;  // out_dim * in_dim
        std::vector<float> b;  // out_dim
        std::vector<float> gw;
        std::vector<float> gb;
        std::vector<float> mw;
        std::vector<float> vw;
        std::vector<float> mb;
        std::vector<float> vb;

        void init(int in_d, int out_d, uint64_t& rng, float scale);
        void zero_grad();
        void adam_step(float lr, float beta1, float beta2, float eps, int step, float grad_scale);
    };

    int hidden_ = 128;
    int adam_step_ = 0;
    Linear a1_, a2_, a3_;
    Linear v1_, v2_, v3_;
};

struct EvalPolicyResult {
    int episodes = 0;
    int successes = 0;
    double success_rate = 0.0;
    std::optional<int> best_frame;
    double mean_checkpoints = 0.0;
    std::vector<std::string> commands;
};

struct RollbackPlayResult {
    bool finished = false;
    int frame = 0;
    int checkpoints_passed = 0;
    int rollbacks = 0;
    btk::core::Vec3d end_pos{};
    std::optional<double> end_left;
    std::vector<std::string> commands;
};

struct LearnConfig {
    btk::core::Nmo nmo;
    std::filesystem::path game;
    std::filesystem::path level_nmo;
    std::filesystem::path route_ctl;
    std::filesystem::path work;
    std::string start_ball = "Wood";
    std::optional<std::filesystem::path> model_path;
    double minutes = 1.0;
    int workers = 4;
    int games = 4;
    int hidden = 128;
    int bc_epochs = 5;
    int eval_episodes = 2;
    int max_lessons = 0; // 0 = run until minutes budget expires
    std::function<void(const std::string&)> log;
};

struct LearnSummary {
    int lessons = 0;
    int bc_samples = 0;
    double bc_accuracy = 0.0;
    int route_frame = 0;
    std::optional<int> best_frame;
    std::optional<int> best_autonomous_frame;
    std::filesystem::path model_out;
    std::optional<std::filesystem::path> learnt_ctl;
    std::optional<std::filesystem::path> autonomous_ctl;

    std::string to_json(bool pretty = true) const;
};

/// Full native BC warm-start + PPO policy learner matching `ballance_learn_level.py` without PyTorch.
LearnSummary run_learn_session(const LearnConfig& cfg);

} // namespace btk::autoplay
