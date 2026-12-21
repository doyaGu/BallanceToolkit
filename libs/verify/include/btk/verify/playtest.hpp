#pragma once

#include "btk/extract/scene.hpp"
#include "btk/verify/traces.hpp"

#include <string>
#include <vector>

namespace btk::verify {

struct PlaytestOptions {
    double frame_ms = 16.667;
    double window_seconds = 10.0;
    double ball_radius = 2.0;
    double narrow_clearance = 1.5;
    double edge_risk_clearance = 0.8;
    double steep_slope = 0.20;
    double flat_intensity_max = 0.18;
    double flat_min_seconds = 20.0;
    double spike_delta = 0.45;
    double motif_step = 4.0;
    double cell_size = 10.0;
    double layer_separation = 4.0;
};

struct PlaytestWindow {
    int index = 0;
    int start_frame = 0;
    int end_frame = 0;
    double seconds = 0.0;
    double distance = 0.0;
    double mean_speed = 0.0;
    double max_speed = 0.0;
    int turns = 0;
    int input_changes = 0;
    int airborne_frames = 0;
    int steep_frames = 0;
    int narrow_frames = 0;
    int edge_risk_frames = 0;
    double intensity = 0.0;
    std::vector<std::string> balls;
};

struct FlatStretch {
    int start_frame = 0;
    int end_frame = 0;
    double seconds = 0.0;
    double mean_intensity = 0.0;
};

struct DifficultySpike {
    int from_window = 0;
    int to_window = 0;
    int frame = 0;
    double delta_intensity = 0.0;
};

struct RepeatedMotif {
    int start_frame = 0;
    int end_frame = 0;
    std::string pattern;
    int repetitions = 0;
};

struct RepetitionProfile {
    double longest_straight_s = 0.0;
    double no_input_s = 0.0;
    int input_repeat_count = 0;
    std::vector<std::string> input_repeats;
    double motif_repetition_ratio = 0.0;
    int max_motif_run = 0;
    std::vector<RepeatedMotif> repeated_motifs;
    int same_layer_revisit_cells = 0;
    int vertical_revisit_cells = 0;
};

struct PlaytestProfileReport {
    std::string status = "passed"; // "passed" | "review"
    double observed_seconds = 0.0;
    double total_distance = 0.0;
    double mean_speed = 0.0;
    double p95_speed = 0.0;
    double max_speed = 0.0;
    int grounded_frames = 0;
    int airborne_frames = 0;
    double airborne_fraction = 0.0;
    int jump_count = 0;
    double narrow_fraction = 0.0;
    double edge_risk_fraction = 0.0;
    double min_edge_clearance = 0.0;
    double steep_fraction = 0.0;
    int turns = 0;
    double turns_per_min = 0.0;
    int input_changes = 0;
    double input_changes_per_min = 0.0;
    double mean_intensity = 0.0;
    double peak_intensity = 0.0;
    double difficulty_stddev = 0.0;
    std::vector<std::string> balls_used;
    std::vector<PlaytestWindow> windows;
    std::vector<FlatStretch> flat_stretches;
    std::vector<DifficultySpike> difficulty_spikes;
    RepetitionProfile repetition;
    std::vector<std::string> findings;

    std::string to_json(bool pretty = true) const;
};

/// Analyzes difficulty pacing, edge exposure, airborne sections, and structural/input repetition along a trace.
PlaytestProfileReport analyze_playtest_profile(
    const std::vector<extract::SceneObject>& scene,
    const std::vector<TraceRow>& rows,
    const PlaytestOptions& opts = {});

} // namespace btk::verify
