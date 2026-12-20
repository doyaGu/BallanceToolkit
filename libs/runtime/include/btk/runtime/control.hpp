#pragma once

#include "btk/core/json_util.hpp"
#include "btk/core/nmo.hpp"
#include "btk/core/process.hpp"
#include "btk/core/types.hpp"
#include "btk/runtime/harness.hpp"

#include <array>
#include <cmath>
#include <filesystem>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace btk::runtime {

inline constexpr int kKeyUp = 1;
inline constexpr int kKeyDown = 2;
inline constexpr int kKeyLeft = 4;
inline constexpr int kKeyRight = 8;
inline constexpr int kMostFrames = 10000;
// Earliest opening supported by saved routes. The harness observes the
// actual spawn before recording the first input frame for a new run.
inline constexpr int kSteerFrom = 276;
// Artificial checkpoint starts use the original settling interval.
inline constexpr int kSettledStart = 360;

struct BodyState {
    std::string name;
    btk::core::Vec3d position{};
};

using BodyAxes = std::array<double, 9>;

struct Pickup {
    btk::core::Vec3d at;
    bool life;
    int pieces;
};

struct Energy {
    double elapsed_ms;
    int points;
    int lives;
    int life_bonus;

    // The level bonus is constant for every route on the same map.
    int64_t score() const noexcept { return points + int64_t{lives} * life_bonus; }
    bool operator==(const Energy&) const = default;
};

struct State {
    int frame = 0;
    int deaths = 0;
    int checkpoints = 0;
    bool finished = false;
    std::string ball; // "Wood", "Stone", "Paper", or ""
    btk::core::Vec3d at{};
    btk::core::Vec3d velocity{};
    std::optional<int> next;
    std::optional<btk::core::Vec3d> grounded;
    std::optional<std::array<double, 4>> camera;
    int keys = 0;
    std::optional<Energy> energy;
    // Absent on old hosts or when the host cannot identify every pickup.
    std::optional<std::vector<Pickup>> pickups;
    bool life_pending = false; // Life_Up observed before Energy credits the life

    // Raw JSON string for lazy bodies/turns decoding and fast non-ball identity hashing.
    std::optional<std::string> raw_bodies;
    mutable std::optional<std::string> non_ball_raw_cache;
    mutable bool bodies_decoded = false;
    mutable bool turns_decoded = false;
    mutable std::optional<std::map<int, BodyState>> bodies_cache;
    mutable std::optional<std::map<int, BodyAxes>> turns_cache;

    double speed() const noexcept {
        return std::hypot(velocity.x, velocity.z);
    }

    const std::optional<std::map<int, BodyState>>& bodies() const;
    const std::optional<std::map<int, BodyAxes>>& turns() const;
    std::optional<std::string_view> non_ball_bodies_key() const;
};

struct Probe {
    int keys = 0;
    int frame = 0;
    int deaths = 0;
    int checkpoints = 0;
    bool finished = false;
    btk::core::Vec3d at{};
    double speed = 0.0;
    btk::core::Vec3d velocity{};

    static Probe from_json(int keys, yyjson_val* obj);
};

/// Parses a control JSON state line or object (matching ballance.runtime.control.read_state).
State read_state(std::string_view json_line);
State read_state(yyjson_val* doc_obj);

/// Returns the retail Ballance starting ball kind for `level` (1..13; 13 -> Stone, else Wood).
std::string retail_start_ball(int level);

/// Reads the starting ball for `sector` (1-based) from `<folder>/route_sectors.json`.
std::string project_sector_ball(const std::filesystem::path& folder, int sector);

/// Clears per-executable CLI capability probe caches.
void clear_capability_cache();

/// Probes whether `nmo` accepts `--control --pool`.
bool supports_checkpoint_pool(const btk::core::Nmo& nmo);

/// Probes whether `nmo` control parser accepts optional `miny=` and `stall=` steer modifiers.
bool supports_steer_early_stop(const btk::core::Nmo& nmo);

/// Earliest steering offset. Synthetic sector starts include harness setup.
int steer_from(int sector) noexcept;

/// Advance to the first controllable state and append replayable neutral steps.
State advance_opening(State state, int sector, std::vector<std::string>& opening,
                      const std::function<State(const std::string&)>& send);

/// Remove a matching route header, retaining any legacy idle time as input.
/// A mismatched header leaves the commands untouched.
bool strip_route_opening(std::vector<std::string>& commands, const std::vector<std::string>& opening);

/// Validates and unit-normalizes flat camera axes `(fx, fz, rx, rz)`.
std::optional<std::array<double, 4>> validate_camera_axes(
    const std::optional<std::array<double, 4>>& camera) noexcept;

/// Projects world `(dx, dz)` direction onto Ballance key bitmask using camera axes.
int world_dir_to_key(
    double dx, double dz,
    const std::optional<std::array<double, 4>>& camera,
    const std::optional<std::array<double, 4>>& fallback = std::nullopt,
    double threshold = 0.25) noexcept;

struct LaunchControlOptions {
    int sector = 1;
    std::string ball = "Wood";
    bool region = false;
    int pool = 0;
    std::optional<int> pool_cache;
    std::optional<std::filesystem::path> trace;
    std::optional<std::filesystem::path> harness_override;
    std::optional<std::filesystem::path> steer_log;
    std::vector<std::pair<std::string, std::filesystem::path>> runtime_files;
};

/// Stages level + optional runtime files + harness and launches `nmo behavior run --control`.
btk::core::PipeProcess launch_control(
    const btk::core::Nmo& nmo,
    const std::filesystem::path& game,
    const std::filesystem::path& level_nmo,
    const std::filesystem::path& work_dir,
    const LaunchControlOptions& opts = {});

struct ControlReplayResult {
    State opening_state;
    State final_state;
    std::vector<std::string> executed_opening;
    int steps_executed = 0;
    int exit_code = -1;
};

/// Runs `commands` in a fresh `--physics ivp` frame-0 process for independent verification.
ControlReplayResult replay_control_commands(
    const btk::core::Nmo& nmo,
    const std::filesystem::path& game,
    const std::filesystem::path& level_nmo,
    const std::vector<std::string>& commands,
    int sector = 1,
    std::string_view ball = "Wood",
    bool enable_bodies = true,
    const std::optional<std::filesystem::path>& physics_log = std::nullopt,
    std::vector<State>* states_out = nullptr,
    const std::optional<std::filesystem::path>& steer_log = std::nullopt);

} // namespace btk::runtime
