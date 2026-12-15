#pragma once

#include <string>

namespace btk::game {

inline constexpr double kBallRadius = 2.0;
inline constexpr double kRoadAboveMarker = 1.26;
inline constexpr double kFunnelLength = 5.0;
inline constexpr double kFirstResetAbove = 3.65;
inline constexpr double kResetAbove = 3.33;

struct DeathZoneCalibration {
    double frame_ms = 16.666666;
    double gravity_per_frame2 = 0.0138889;
    double max_horiz_speed_per_frame = 0.72;
    int iterator_overhead_frames = 1;
    int safety_frames = 2;
    double min_layer_gap = 6.0;
    double upper_ball_clearance = 2.0;
    double lower_ball_clearance = 2.0;
    double layer_merge_band = 1.5;
};

/// Returns physics calibration defaults loaded from embedded specs.
const DeathZoneCalibration& death_zone_calibration();

struct DeathZoneTimingBudget {
    int box_count = 0;
    double slab_thickness = 0.0;
    double drop_height = 0.0;
    double initial_vy = 0.0;
    double gravity_per_frame2 = 0.0;
    bool include_ball_aabb = true;
    int revisit_frames = 0;
    int safety_frames = 0;
    double entry_vy = 0.0;
    double exit_vy = 0.0;
    double fall_frames_to_slab = 0.0;
    double dwell_frames = 0.0;
    double min_required_thickness = 0.0;
    double horizontal_escape_pad = 0.0;
    bool passes = false;
    std::string recommendation;
};

struct DeathSlabEvalParams {
    int box_count = 1;
    double slab_thickness = 1.0;
    double drop_height = 0.0;
    double initial_vy = 0.0;
    double gravity_per_frame2 = -1.0; // < 0 uses calibration default
    double max_horiz_speed = -1.0;    // < 0 uses calibration default
    double ball_radius = kBallRadius;
    bool include_ball_aabb = true;
    int iterator_overhead_frames = -1; // < 0 uses calibration default
    int safety_frames = -1;            // < 0 uses calibration default
};

DeathZoneTimingBudget evaluate_death_slab_timing(const DeathSlabEvalParams& params);

} // namespace btk::game
