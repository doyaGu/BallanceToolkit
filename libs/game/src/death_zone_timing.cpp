#include "btk/game/death_zone_timing.hpp"
#include "btk/core/registry.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace btk::game {
namespace {

DeathZoneCalibration load_calibration() {
    DeathZoneCalibration c;
    auto pdoc = btk::core::load_spec("physics_calibration");
    auto gdoc = btk::core::load_spec("game_rules");
    if (yyjson_val* env = yyjson_obj_get(pdoc.root(), "measurement_environment")) {
        c.frame_ms = btk::core::json_num(env, "frame_ms").value_or(c.frame_ms);
        c.gravity_per_frame2 = btk::core::json_num(env, "gravity_per_frame2").value_or(c.gravity_per_frame2);
        c.max_horiz_speed_per_frame =
            btk::core::json_num(env, "max_horiz_speed_per_frame").value_or(c.max_horiz_speed_per_frame);
    }
    if (yyjson_val* dz = yyjson_obj_get(gdoc.root(), "death_zone_timing")) {
        c.iterator_overhead_frames =
            static_cast<int>(btk::core::json_int(dz, "iterator_overhead_frames").value_or(c.iterator_overhead_frames));
        c.safety_frames =
            static_cast<int>(btk::core::json_int(dz, "safety_frames").value_or(c.safety_frames));
        c.min_layer_gap = btk::core::json_num(dz, "min_layer_gap").value_or(c.min_layer_gap);
        c.upper_ball_clearance =
            btk::core::json_num(dz, "upper_ball_clearance").value_or(c.upper_ball_clearance);
        c.lower_ball_clearance =
            btk::core::json_num(dz, "lower_ball_clearance").value_or(c.lower_ball_clearance);
        c.layer_merge_band = btk::core::json_num(dz, "layer_merge_band").value_or(c.layer_merge_band);
    }
    return c;
}

} // namespace

const DeathZoneCalibration& death_zone_calibration() {
    static const DeathZoneCalibration instance = load_calibration();
    return instance;
}

DeathZoneTimingBudget evaluate_death_slab_timing(const DeathSlabEvalParams& p) {
    const auto& cal = death_zone_calibration();
    const double g = p.gravity_per_frame2 < 0.0 ? cal.gravity_per_frame2 : p.gravity_per_frame2;
    const double max_h = p.max_horiz_speed < 0.0 ? cal.max_horiz_speed_per_frame : p.max_horiz_speed;
    const int overhead = p.iterator_overhead_frames < 0 ? cal.iterator_overhead_frames : p.iterator_overhead_frames;
    const int safety = p.safety_frames < 0 ? cal.safety_frames : p.safety_frames;

    if (p.box_count < 1) throw std::invalid_argument("box_count must be >= 1");
    if (p.slab_thickness <= 0.0) throw std::invalid_argument("slab_thickness must be positive");
    if (p.drop_height < 0.0) throw std::invalid_argument("drop_height must be non-negative");
    if (g <= 0.0) throw std::invalid_argument("gravity_per_frame2 must be positive");

    const double v0 = std::max(0.0, p.initial_vy);
    const double entry_vy = std::sqrt(v0 * v0 + 2.0 * g * p.drop_height);
    const double fall_frames = (entry_vy - v0) / g;

    const double ball_span = p.include_ball_aabb ? (2.0 * p.ball_radius) : 0.0;
    const double eff_span = p.slab_thickness + ball_span;
    const double exit_vy = std::sqrt(entry_vy * entry_vy + 2.0 * g * eff_span);
    const double dwell_frames = (exit_vy - entry_vy) / g;

    const int revisit = p.box_count + overhead;
    const int needed = revisit + safety;
    const double needed_eff_span = entry_vy * needed + 0.5 * g * static_cast<double>(needed) * needed;
    const double min_req = std::max(0.1, needed_eff_span - ball_span);
    const double horiz_pad = std::max(0.0, max_h) * fall_frames;
    const bool passes = dwell_frames > static_cast<double>(needed);

    std::string rec = "slab_ok";
    if (!passes) {
        char buf[256];
        std::snprintf(
            buf, sizeof(buf),
            "increase thickness >= %.2fu, reduce DepthTestCubes count (currently %d), or replace with solid rails/walls",
            min_req, p.box_count);
        rec = buf;
    }

    return DeathZoneTimingBudget{
        p.box_count, p.slab_thickness, p.drop_height, v0, g, p.include_ball_aabb,
        revisit, safety, entry_vy, exit_vy, fall_frames, dwell_frames,
        min_req, horiz_pad, passes, std::move(rec),
    };
}

} // namespace btk::game
