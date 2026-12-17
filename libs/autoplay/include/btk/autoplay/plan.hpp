#pragma once

#include "btk/autoplay/steer.hpp"
#include "btk/core/json_util.hpp"
#include "btk/extract/scene.hpp"

#include <array>
#include <functional>
#include <string>
#include <vector>

namespace btk::autoplay {

inline constexpr double kPlanAvoidReach = 5.0;
inline constexpr int kPlanOffGroundReach = 30;

/// Replaces the `run`-th contiguous segment of `points` inside `box = [x0, x1, z0, z1]`
/// with `replacement`, matching `ballance.autoplay.steer.fix`.
std::vector<SteerPoint> fix_steer_points(
    const std::vector<SteerPoint>& points,
    std::array<double, 4> box_xz,
    const std::vector<SteerPoint>& replacement,
    int run = 0);

/// Returns a JSON plan from `PR_Resetpoint_01` through all `PC_TwoFlames_*` checkpoints to `PE_Balloon_*`.
std::string default_autopilot_plan_json(const std::vector<btk::extract::SceneObject>& scene);

/// Executes an autopilot plan JSON against `scene`, returning formatted steer points (throws on missing path).
std::vector<SteerPoint> play_autopilot_plan(
    const std::vector<btk::extract::SceneObject>& scene,
    yyjson_val* plan_root,
    const std::function<void(const std::string&)>& log = {});

} // namespace btk::autoplay
