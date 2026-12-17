#pragma once

#include "btk/core/json_util.hpp"
#include "btk/core/nmo.hpp"
#include "btk/core/types.hpp"
#include "btk/verify/traces.hpp"

#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace btk::verify {

// --- Headless autopilot play & stall/reward analysis (`verify/play.py`) ---
struct PlayStall {
    int start_frame = 0;
    int end_frame = 0;
    btk::core::Vec3d where{};
};

struct PlayRunResult {
    std::optional<int> finished_frame;
    std::string finish_ball;
    std::vector<int> checkpoint_frames;
    std::vector<int> falls;
    std::vector<int> departure_falls;
    std::vector<PlayStall> stalls;
    std::vector<std::string> missed_rewards;
    std::vector<TraceRow> trace;
    int total_frames = 0;

    std::string to_json(bool pretty = true) const;
};

PlayRunResult read_play_run(
    const std::filesystem::path& folder,
    int frames,
    int sector = 1);

/// Formats a `route_points.json` array as `--steer` text preserving `[x,z[,lift_y][,hint][,wait_target]...]` columns.
std::string format_steer_points_json(yyjson_val* points_arr);

/// Copies/verifies `native_dynamics.json` and all referenced `"files"` from `src_dir` to `dst_dir`.
void stage_native_dynamics(
    const std::filesystem::path& src_dir,
    const std::filesystem::path& dst_dir);

PlayRunResult run_headless_play(
    const std::filesystem::path& folder,
    int frames,
    const btk::core::Nmo& nmo,
    const std::filesystem::path& game_dir,
    int sector = 1);

// --- Deterministic keymask replay helpers (`verify/replay.py`) ---
struct InputRange {
    int first = 0;
    int last = 0;
    int mask = 0;
};

std::map<int, int> read_steer_inputs(const std::filesystem::path& steer_csv);
std::map<int, int> shift_inputs(
    const std::map<int, int>& inputs,
    int first,
    int frames,
    int timing = 0,
    int phase = 0);
std::vector<InputRange> input_ranges(const std::map<int, int>& inputs);

// --- Phase 2A multi-route & 4-class decoy verifier (`verify/routes.py`) ---
struct SectionPlane {
    std::string id;
    btk::core::Vec3d center{};
    btk::core::Vec2d normal_xz{1.0, 0.0};
    double half_width = 3.5;
    double y_min = -1.5;
    double y_max = 5.5;
    std::optional<std::string> expected_ball;
};

struct SectionCrossing {
    std::string section_id;
    int frame = 0;
    int direction = 1; // +1 forward, -1 reverse
    btk::core::Vec3d point{};
    std::string ball;
};

struct RouteTrace {
    std::string nmo_sha256;
    std::vector<TraceRow> ball_trace;
    std::vector<int> checkpoints;
    std::vector<int> falls;
    std::optional<int> finished_frame;
    int last_frame = 0;
    std::map<std::string, bool> latch_states;
};

struct RouteVerdict {
    std::string probe_id;
    std::string role;
    std::string verdict; // "PASS" | "FAIL" | "BREACHED" | "INCONCLUSIVE"
    std::string reason;
    std::vector<SectionCrossing> crossings;
};

std::vector<SectionCrossing> detect_section_crossings(
    const std::vector<TraceRow>& ball_trace,
    const std::vector<SectionPlane>& sections);

RouteVerdict evaluate_winning_route(
    std::string_view probe_id,
    const std::vector<SectionPlane>& required_sections,
    const std::vector<SectionPlane>& forbidden_sections,
    int expected_checkpoints,
    int max_frames,
    const RouteTrace& trace,
    const std::optional<std::string>& expected_nmo_sha256 = std::nullopt);

RouteVerdict evaluate_decoy_deadend(
    std::string_view probe_id,
    const SectionPlane& entry_section,
    const SectionPlane& end_wall_section,
    const SectionPlane& return_section,
    btk::core::Vec3d terminal_center,
    double terminal_radius,
    const RouteTrace& trace,
    const std::optional<std::string>& expected_nmo_sha256 = std::nullopt);

RouteVerdict evaluate_decoy_trap(
    std::string_view probe_id,
    std::string_view trap_mode, // "death" | "stuck"
    const SectionPlane& entry_section,
    std::optional<btk::core::Vec3d> expected_resetpoint,
    const RouteTrace& trace,
    const std::optional<std::string>& expected_nmo_sha256 = std::nullopt);

RouteVerdict evaluate_decoy_loopback(
    std::string_view probe_id,
    btk::core::Vec3d landing_center,
    double landing_radius,
    int min_stable_frames,
    const SectionPlane& post_landing_section,
    const SectionPlane& reverse_forbidden_section,
    const RouteTrace& forward_trace,
    const RouteTrace& reverse_trace,
    const std::optional<std::string>& expected_nmo_sha256 = std::nullopt);

RouteVerdict evaluate_decoy_gate(
    std::string_view probe_id,
    const SectionPlane& near_section,
    const SectionPlane& far_section,
    std::string_view blocked_ball,
    std::string_view allowed_ball,
    const RouteTrace& locked_trace,
    const RouteTrace& unlocked_trace,
    const std::optional<std::string>& expected_nmo_sha256 = std::nullopt);

int routes_exit_code(const std::vector<RouteVerdict>& results);

// --- Tolerance 4-axis grid generator (`verify/tolerance.py`) ---
struct ToleranceSample {
    double entry_speed = 0.0;
    double lateral_offset = 0.0;
    int timing_frames = 0;
    int phase_frames = 0;
};

std::vector<ToleranceSample> sample_tolerance_grid(
    const std::vector<double>& speeds,
    const std::vector<double>& laterals,
    const std::vector<int>& timings,
    const std::vector<int>& phases,
    bool product = false);

// --- Client Ballanced milestone classifier (`verify/player.py`) ---
struct BallancedSmokeClassification {
    std::string status = "failed"; // "review" | "failed"
    std::vector<std::string> milestones;
    std::vector<std::string> engine_errors;
    std::string stage = "no_evidence";
    std::string active_ball;
    std::string diagnostics;
};

BallancedSmokeClassification classify_ballanced_log(std::string_view log_text, int exit_code);

} // namespace btk::verify
