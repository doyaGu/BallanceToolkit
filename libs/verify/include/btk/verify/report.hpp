#pragma once

#include "btk/autoplay/objectives.hpp"
#include "btk/core/nmo.hpp"

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace btk::verify {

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
};

struct FuzzWitness {
    int trial_index = 0;
    int finish_frame = 0;
    int checkpoints_hit = 0;
    bool replay_confirmed = false;
    std::vector<std::string> commands;
};

struct FuzzReport {
    std::string status = "passed";
    uint64_t seed = 0;
    int trials_run = 0;
    std::vector<FuzzWitness> cheese_witnesses;

    std::string to_json(bool pretty = true) const;
};

/// Deterministic SplitMix64 anti-cheese fuzzer checking for checkpoint-skipping finishes on `SimPool`.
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
    std::string status; // "passed" | "failed" | "skipped"
    std::string summary;
};

struct VerificationReport {
    std::string status = "passed";
    std::string source;
    std::vector<VerifyGateResult> gates;

    std::string to_json(bool pretty = true) const;
    std::string to_text_summary() const;
};

/// Runs the verification gate suite (scene load, shadow audit, optional live solve + replay).
VerificationReport verify_level(
    const std::filesystem::path& level_nmo,
    const VerifyLevelOptions& opts);

} // namespace btk::verify
