#pragma once

#include "btk/core/json_util.hpp"
#include "btk/core/types.hpp"

#include <array>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace btk::verify {

/// Export the active ball after each step of a continuous verified replay.
std::size_t extract_ball_trace_csv(const std::filesystem::path& physics,
                                   const std::filesystem::path& out, int first);

struct TraceRow {
    int frame = 0;
    btk::core::Vec3d pos{};
    int object_id = 0;
    std::string object_name;
    std::string keys;
    int keymask = 0;
    bool has_input = true;
};

/// Reads `steer.csv` (or 18-col trace CSV) into ordered `TraceRow` samples.
std::vector<TraceRow> read_trace_csv(const std::filesystem::path& csv_path);

// --- Pacing & offline HTML timeline (`verify/pacing.py`) ---
struct PacingSpan {
    std::string kind; // "stationary" | "held" | "coasting"
    int start_frame = 0;
    int end_frame = 0;
    double seconds = 0.0;
    double distance = 0.0;
    btk::core::Vec3d at{};
    std::string keys;
};

struct TraceArea {
    std::string name;
    core::Vec3d low, high;
    std::string role;
};

std::vector<TraceArea> read_trace_areas(const std::filesystem::path& file);

struct PacingOptions {
    std::optional<std::filesystem::path> compare_csv;
    double frame_ms = 16.667;
    double minimum_seconds = 4.0;
    double tolerance = 0.1;
    std::vector<std::string> bodies;
    std::vector<std::pair<int, std::string>> events;
    std::string camera_json;
    std::optional<std::filesystem::path> html_out;
    double cell_size = 10.0;
    std::vector<TraceArea> areas;
    std::optional<std::filesystem::path> beats;
    std::vector<std::filesystem::path> references;
    std::vector<std::filesystem::path> solutions;
};

bool nearby_change(const TraceRow& prev, const TraceRow& next, const PacingOptions& opts = {});
std::string analyze_tempo(const std::vector<TraceRow>& rows, const PacingOptions& opts);

std::string analyze_space(const std::vector<TraceRow>& rows, const PacingOptions& opts);

struct PacingReport {
    std::string space_json, tempo_json;
    double frame_ms = 16.667;
    std::size_t events = 0;
    bool compared = false;
    std::string camera_json;
    std::size_t samples = 0;
    int start_frame = 0;
    int end_frame = 0;
    double seconds = 0.0;
    int trace_gaps = 0;
    double continuous_distance = 0.0;
    int input_changes = 0;
    std::vector<PacingSpan> spans;
    std::optional<int> first_divergence_frame;
    double peak_divergence = 0.0;

    std::string to_json(bool pretty = true) const;
};

PacingReport inspect_trace(
    const std::filesystem::path& steer_csv,
    const PacingOptions& opts = {});

// --- Action & hinge rotation math (`verify/actions.py`, `verify/scripts.py`) ---
/// Geodesic rotation angle in degrees between two 3x3 row-major rotation matrices (4x4 Virtools).
double rotation_degrees(const std::array<double, 16>& mat, const std::array<double, 16>& ref);

/// Signed rotation around `axis` (in degrees) plus axis drift.
std::pair<double, double> signed_rotation_around_axis(
    const std::array<double, 16>& r0,
    const std::array<double, 16>& rt,
    btk::core::Vec3d axis);

// --- Landings confirmation (`verify/landings.py`) ---
struct LandingResult {
    std::string id;
    std::string status = "failed"; // "passed" | "failed"
    int departure_frame = -1;
    int landing_frame = -1;
    int confirmed_frame = -1;
    std::string ball;
    std::string reason;
};

LandingResult observe_landing(
    std::string_view id,
    btk::core::Vec3d departure,
    btk::core::Vec3d landing,
    double landing_radius,
    const std::vector<TraceRow>& rows);

// --- Gameplay contracts inspection (`verify/gameplay.py`) ---
struct ContractResult {
    std::string id;
    std::string status = "failed"; // "passed" | "failed" | "skipped"
    int sector = 1;
    int frame = -1;
    std::string reason;
};

struct GameplayInspectReport {
    std::string status = "skipped";
    std::vector<ContractResult> contracts;
    std::string to_json(bool pretty = true) const;
};

GameplayInspectReport inspect_gameplay_contracts(
    const std::filesystem::path& run_dir,
    yyjson_val* contracts_spec,
    int sector = 1,
    std::optional<int> finish_frame = std::nullopt);

// --- Physics elevator trace summary (`verify/scripts.py`) ---
struct ElevatorSummary {
    std::size_t samples = 0;
    double min_y = 0.0;
    double max_y = 0.0;
    double expected_bottom_y = 0.0;
    double expected_top_y = 0.0;
    double max_xz_drift = 0.0;
    double min_up_y = 1.0;
    bool reached_bottom = false;
    bool reached_top = false;
};

ElevatorSummary summarize_elevator_trace(
    const std::filesystem::path& physics_csv,
    std::string_view entity_name,
    btk::core::Vec3d rest_position,
    double rise);

} // namespace btk::verify
