#pragma once

#include "btk/core/json_util.hpp"
#include "btk/core/nmo.hpp"
#include "btk/core/types.hpp"
#include "btk/route/layout.hpp"

#include <array>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace btk::verify {

// ============================================================================
// 1. Local Gameplay Scenarios (`ballance.verify.scenarios`)
// ============================================================================
struct CompiledScenario {
    std::string id;
    std::string mechanism;
    std::string kind;
    std::string ball;      // Wood | Stone | Paper
    std::string expect;    // complete | blocked | recover
    std::string start;     // probe | checkpoint
    int sector = 1;
    int frames = 1800;
    btk::core::Vec3d spawn_world{};
    std::vector<std::array<double, 2>> steering_xz;
    std::vector<std::string> condition_descriptions;
    std::string guard_description;
    btk::core::Vec3d origin{};
    double yaw = 0;
    struct Frame {
        btk::core::Vec3d origin;
        double yaw;
        std::string kind;
    };
    std::map<std::string,Frame> mechanisms;
    struct Landing {
        btk::core::Vec3d departure, target;
        double radius;
    };
    std::optional<Landing> landing;
    bool resolved = false;
};

/// Run reference steering and replay the same key transitions on the authored grid.
bool verify_tolerance(const std::filesystem::path& source, const std::filesystem::path& spec,
                      const std::filesystem::path& out, const btk::core::Nmo& nmo,
                      const std::filesystem::path& game, const std::optional<std::string>& selected);

struct ScenarioCaseReport {
    std::string id;
    std::string expected;
    std::string status = "failed"; // passed | failed
    bool spawn_observed = false;
    int first_frame = 0;
    int last_frame = 0;
    std::vector<int> death_frames;
    std::string detail;
};

struct ScenarioSuiteReport {
    std::string status = "failed";
    std::vector<ScenarioCaseReport> scenarios;
    std::filesystem::path report_path;

    std::string to_json(bool pretty = true) const;
};

/// Validates and compiles a v1 scenarios JSON specification against `layout`.
std::vector<CompiledScenario> compile_scenarios(
    yyjson_val* spec_root,
    const btk::route::RouteLayout& layout);

ScenarioSuiteReport run_compiled_scenarios(const std::filesystem::path& source,
    const std::filesystem::path& out, const btk::core::Nmo& nmo, const std::filesystem::path& game,
    const btk::route::RouteLayout& layout, const std::vector<CompiledScenario>& cases);

/// Replays authored gameplay scenarios against a built project folder and writes `<out>/scenarios.json`.
ScenarioSuiteReport run_scenario_suite(
    const std::filesystem::path& source_dir,
    const std::filesystem::path& suite_json,
    const std::filesystem::path& out_dir,
    const btk::core::Nmo& nmo,
    const std::filesystem::path& game_dir,
    const std::optional<std::string>& selected_id = std::nullopt);

// ============================================================================
// 2. Speedrun Shortcuts (`ballance.verify.shortcuts`)
// ============================================================================
struct ShortcutWaypoint {
    double x = 0.0;
    double z = 0.0;
    bool is_drive = false;
    int frames = 0; // hold or drive frames
};

struct CompiledShortcut {
    std::string id;
    int sector = 1;
    std::size_t start_idx = 0;
    std::size_t end_idx = 0;
    std::vector<ShortcutWaypoint> waypoints;
    btk::core::Vec3d departure{};
    btk::core::Vec3d landing{};
    double landing_radius = 2.0;
    std::string ball = "Wood";
    int minimum_saved_frames = 1;
    std::string tradeoff;
};

struct ShortcutProfileReport {
    std::string id;
    std::string status = "failed";
    std::optional<int> finish_frame;
    int saved_frames = 0;
    double saved_seconds = 0.0;
    std::vector<int> checkpoints;
    std::vector<int> falls;
    std::vector<std::string> missed_optional_rewards;
    std::vector<std::string> tradeoffs;
};

struct ShortcutSuiteReport {
    std::string status = "failed";
    std::vector<ShortcutProfileReport> profiles;
    std::filesystem::path report_path;

    std::string to_json(bool pretty = true) const;
};

/// Validates and compiles a v1 shortcuts specification against `layout`.
std::vector<CompiledShortcut> compile_shortcuts(
    yyjson_val* spec_root,
    const btk::route::RouteLayout& layout);

/// Splices selected shortcut waypoints into baseline route points.
std::vector<std::array<double, 2>> splice_shortcut_points(
    const std::vector<btk::core::Vec3d>& base_points,
    const std::vector<CompiledShortcut>& cuts);

struct SceneShortcutProfileSpec {
    std::string id;
    std::string ball = "Wood";
    int sector = 1;
    int frames = 6000;
    std::string expect = "faster"; // baseline | faster | blocked
    int min_saved_frames = 1;
    int require_checkpoints = 0;
    std::string tradeoff;
    std::optional<std::filesystem::path> movie;
    std::vector<ShortcutWaypoint> steer;
    struct LandingCheck {
        btk::core::Vec3d departure{};
        btk::core::Vec3d landing{};
        double radius = 3.0;
    };
    std::optional<LandingCheck> landing;
    struct GoalCheck {
        btk::core::Vec3d point{};
        double radius = 3.0;
        double height_tolerance = 2.0;
    };
    std::optional<GoalCheck> goal;
};

struct CompiledSceneShortcuts {
    SceneShortcutProfileSpec baseline;
    std::vector<SceneShortcutProfileSpec> shortcuts;
};

/// Validates and compiles a v1 shortcuts specification for a freeform scene or `.nmo` level.
CompiledSceneShortcuts compile_scene_shortcuts(
    yyjson_val* spec_root,
    const std::filesystem::path& spec_dir);

/// Runs normal, per-cut, and combined profiles (or freeform scene profiles) and writes `<out>/shortcuts.json`.
ShortcutSuiteReport run_shortcut_suite(
    const std::filesystem::path& source_dir,
    const std::filesystem::path& shortcuts_json,
    const std::filesystem::path& out_dir,
    const btk::core::Nmo& nmo,
    const std::filesystem::path& game_dir);

// ============================================================================
// 3. Native Mechanism Motion Probes (`ballance.verify.native_motion`)
// ============================================================================
struct NativeMotionProbeSpec {
    std::string resource;
    btk::core::Vec3d local_start{};
    btk::core::Vec3d local_target{};
    std::string ball;
};

struct NativeMotionProbeReport {
    std::string resource;
    std::string kind;
    std::string status = "failed";
    std::string source_sha256;
    bool original_unchanged = false;
    bool level_copy_identical = false;
    bool spawn_observed = false;
    std::vector<std::string> displaced_bodies;
    std::string error;

    std::string to_json(bool pretty = true) const;
};

struct NativeMotionSuiteReport {
    std::string status = "failed";
    bool complete = false;
    std::vector<NativeMotionProbeReport> probes;
    std::filesystem::path report_path;

    std::string to_json(bool pretty = true) const;
};

/// Returns all 7 canonical native motion probe specs (`Pusher`, `Lift`, `Swing`, `Flaps`, `Plates`, `Seesaw`, `StoneBox`).
const std::vector<NativeMotionProbeSpec>& native_motion_probe_specs();

/// Runs one native motion probe on a byte-identical retail level copy.
NativeMotionProbeReport probe_native_motion(
    std::string_view resource_name,
    const std::filesystem::path& game_dir,
    const std::filesystem::path& out_dir,
    const btk::core::Nmo& nmo,
    int frames = 1600,
    bool recovery = false);

/// Runs selected native motion probes and writes `<out>/validation.json`.
NativeMotionSuiteReport run_native_motion_probes(
    const std::filesystem::path& game_dir,
    const std::filesystem::path& out_dir,
    const btk::core::Nmo& nmo,
    const std::vector<std::string>& resources = {},
    int frames = 1600,
    bool recovery = false);

// ============================================================================
// 4. Deterministic Checkpoint-Pool Search Verification (`ballance.verify.pool_search`)
// ============================================================================
struct PoolSearchCandidate {
    int id = 0;
    int parent = 0;
    std::string label;
    std::vector<std::string> commands;
    int frame = 0;
    std::string digest;

    bool operator==(const PoolSearchCandidate&) const = default;
};

struct PoolSearchRound {
    std::vector<PoolSearchCandidate> candidates;
    std::vector<int> retained;
    std::vector<int> pruned;
    std::vector<int> frontier;
    std::vector<int> replaced;

    bool operator==(const PoolSearchRound&) const = default;
};

struct PoolSearchOutcome {
    std::string root_digest;
    std::vector<PoolSearchRound> rounds;
    std::vector<std::string> route;
    std::vector<int> edges;
    int frame = 0;

    bool operator==(const PoolSearchOutcome&) const = default;
};

struct PoolWidthRun {
    int workers = 1;
    PoolSearchOutcome outcome;
    std::vector<std::vector<int>> completion_barriers;
    std::string before, after;
    int migrations_requested = 0;
    int replay_frame = 0;
    std::string replay_digest;
    uint64_t peak_process_bytes = 0;
};

struct PoolSearchVerifyOptions {
    int sector = 1;
    int seed = 1;
    int tries = 3000;
    int cache = 2;
    std::vector<int> workers{1, 4, 8};
    std::optional<int> turn;
    std::string start_ball = "Wood";
    std::function<void(const std::string&)> log;
    bool force_terrain = false;
};

struct PoolSearchVerifyReport {
    bool passed = false;
    std::string executable;
    std::string executable_sha256;
    std::string level_nmo;
    std::string level_sha256;
    std::string ball;
    std::map<int, PoolWidthRun> runs;
    std::map<std::string, std::array<int, 2>> completion_reversals;
    std::string error;
    bool force_terrain = false;

    std::string to_json(bool pretty = true) const;
};

/// Computes deterministic SHA-256 over binary-packed snapshot header + sorted IVP entity rows.
std::string pool_observation_digest(yyjson_val* snapshot_obj);

/// Finds two job sequence numbers ordered oppositely across two non-overlapping completion-wave schedules.
std::array<int, 2> find_completion_reversal(
    const std::vector<std::vector<int>>& first_waves,
    const std::vector<std::vector<int>>& second_waves);

/// Throws a descriptive std::runtime_error if two pool search outcomes diverge at any round/field.
void compare_pool_search_outcomes(
    const PoolSearchOutcome& reference,
    const PoolSearchOutcome& other);

/// Runs deterministic multi-width pool search comparison + independent replay and writes `out_json`.
PoolSearchVerifyReport run_pool_search_verification(
    const btk::core::Nmo& nmo,
    const std::filesystem::path& game_dir,
    const std::filesystem::path& level_nmo,
    const std::filesystem::path& out_json,
    const PoolSearchVerifyOptions& opts = {});

} // namespace btk::verify
