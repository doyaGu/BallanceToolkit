#pragma once

#include "btk/autoplay/objectives.hpp"
#include "btk/core/json_util.hpp"
#include "btk/core/nmo.hpp"
#include "btk/runtime/control.hpp"
#include "btk/verify/suites.hpp"

#include <array>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace btk::verify {

struct AntiCheeseInvariant {
    std::string invariant_id;
    std::string kind; // "forbidden_zone" | "forbidden_section" | "blocked_push" | "early_finish"
    std::string description;
    std::optional<std::array<double, 6>> box; // [x0, x1, y0, y1, z0, z1]
    bool grounded_only = false;
    std::optional<SectionPlane> section;
    std::optional<std::string> body_name;
    std::optional<btk::core::Vec3d> body_spawn;
    std::optional<btk::core::Vec3d> from_target;
    std::optional<btk::core::Vec3d> target;
    double radius = 2.6;
    int min_checkpoints = 1;
    std::optional<btk::core::Vec3d> attract_point;
};

struct InvariantBreach {
    std::string invariant_id;
    std::string kind;
    int frame = 0;
    btk::core::Vec3d position{};
    std::string ball;
    int direction = 0;
    std::string section_id;
    std::string body;
    int checkpoints = 0;
    int required_checkpoints = 0;
    int command_index = -1;
};

/// Derives anti-cheese invariants from `gameplay_semantics.json` and `routes_witness.json`.
std::vector<AntiCheeseInvariant> derive_anti_cheese_invariants(
    yyjson_val* semantics_obj,
    yyjson_val* witness_obj,
    int start_sector = 1);

/// Evaluates whether `state` (or `prev_state -> state`) breaches `invariant` while alive.
std::optional<InvariantBreach> evaluate_invariant_breach(
    const AntiCheeseInvariant& invariant,
    const btk::runtime::State& state,
    const btk::runtime::State* prev_state = nullptr,
    bool grounded_only = false,
    std::optional<int> body_id = std::nullopt);

struct FuzzOptions {
    uint64_t seed = 0x5EED1234ull;
    int trials = 24;
    int steps_per_trial = 20;
    int hold_frames = 30;
    int workers = 4;
    std::vector<btk::core::Vec3d> route_points;
    int sector = 1;
    std::string ball = "Wood";
    int expected_checkpoints = 1;
    std::vector<AntiCheeseInvariant> invariants{};
    std::vector<std::string> setup_commands{};
    std::optional<std::filesystem::path> project_dir{};
    bool stop_on_first_breach = true;
};

struct FuzzWitness {
    int trial_index = 0;
    int finish_frame = 0;
    int checkpoints_hit = 0;
    bool replay_confirmed = false;
    std::vector<std::string> commands;
    std::string invariant_id{};
    std::string kind{};
    int frame = 0;
    btk::core::Vec3d position{};
    std::string ball{};
    std::string description{};
};

struct FuzzReport {
    std::string status = "passed";
    uint64_t seed = 0;
    int trials_run = 0;
    std::vector<FuzzWitness> cheese_witnesses;
    std::string verdict = "CLEAN_UNDER_BUDGET";
    int episodes_completed = 0;
    int replay_mismatches = 0;
    std::vector<AntiCheeseInvariant> invariants{};

    std::string to_json(bool pretty = true) const;
};

/// Deterministic SplitMix64 anti-cheese fuzzer checking invariants on `SimPool` with fresh-world replay confirmation.
FuzzReport fuzz_anti_cheese(
    const btk::core::Nmo& nmo,
    const std::filesystem::path& game,
    const std::filesystem::path& level_nmo,
    const std::filesystem::path& work_dir,
    const FuzzOptions& opts = {});

struct SemanticSolveReport {
    bool passed = false;
    bool replay_confirmed = false;
    int total_nodes = 0;
    int final_frame = 0;
    std::vector<std::string> commands;
    std::string failed_subgoal_id;

    std::string to_json(bool pretty = true) const;
};

/// Runs an ordered `GoalPlan` via `btk::autoplay::search_goal` and confirms with independent frame-0 replay.
SemanticSolveReport solve_semantic_plan(
    const btk::core::Nmo& nmo,
    const std::filesystem::path& game,
    const std::filesystem::path& level_nmo,
    const std::filesystem::path& work_dir,
    const btk::autoplay::GoalPlan& plan,
    int sector = 1,
    std::string_view ball = "Wood",
    int workers = 4);

struct VerifyLevelOptions {
    btk::core::Nmo nmo;
    std::optional<std::filesystem::path> game;
    std::filesystem::path work_dir;
    bool run_play = false;
    int sector = 1;
    int play_frames = 0;
    bool strict = false;
    int workers = 4;
    std::vector<btk::core::Vec3d> route_points;
};

struct VerifyGateResult {
    std::string gate_id;
    std::string status; // "passed" | "failed" | "review" | "unavailable" | "skipped"
    std::string summary;
};

struct VerificationReport {
    std::string status = "passed";
    std::string source;
    std::vector<VerifyGateResult> gates;
    std::vector<std::string> review_reasons{};

    std::string to_json(bool pretty = true) const;
    std::string to_text_summary() const;
};

/// Runs the verification gate suite (build, resources, level, scene, geometry, design, connections,
/// finish_balloon, scenery, mechanisms, clearance, shadow_geometry, surfaces, camera_occlusion,
/// optional play/autoplay_solve + post-play gameplay/mechanism_motion/landings).
VerificationReport verify_level(
    const std::filesystem::path& level_nmo,
    const VerifyLevelOptions& opts);

} // namespace btk::verify
