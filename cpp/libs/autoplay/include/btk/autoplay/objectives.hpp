#pragma once

#include "btk/autoplay/pool.hpp"
#include "btk/autoplay/search.hpp"
#include "btk/autoplay/terrain.hpp"
#include "btk/core/types.hpp"
#include "btk/extract/scene.hpp"
#include "btk/runtime/control.hpp"

#include <array>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <tuple>
#include <vector>

namespace btk::autoplay {

/// 9 discrete player key masks: coast, 4 cardinals, 4 diagonals.
inline constexpr std::array<int, 9> kActionKeys = {
    0,
    btk::runtime::kKeyUp,
    btk::runtime::kKeyDown,
    btk::runtime::kKeyLeft,
    btk::runtime::kKeyRight,
    btk::runtime::kKeyUp | btk::runtime::kKeyLeft,
    btk::runtime::kKeyUp | btk::runtime::kKeyRight,
    btk::runtime::kKeyDown | btk::runtime::kKeyLeft,
    btk::runtime::kKeyDown | btk::runtime::kKeyRight,
};

struct SemanticSubgoal {
    std::string subgoal_id;
    std::string kind; // "reach" | "push_box" | "checkpoint" | "finish"
    btk::core::Vec3d target{};
    double radius = 2.6;
    std::optional<std::string> box_name;
    std::optional<btk::core::Vec3d> stand_target;
    std::optional<std::string> required_ball;
    int sector = 1;
    std::string label;
    std::optional<btk::core::Vec3d> box_spawn;
    std::optional<int> body_id;
    std::optional<int> checkpoint_sector;
    std::optional<int> event_count;

    void validate() const;
};

struct GoalPlan {
    std::vector<SemanticSubgoal> goals;
    int node_budget = 240;
    std::optional<int> max_frames = 3600;
    int step_frames = 20;
    int beam_width = 1;

    void validate() const;
};

/// Populates `event_count` for checkpoint subgoals relative to `opening` state and starting `sector`.
void bind_checkpoints(
    std::vector<SemanticSubgoal>& goals,
    const btk::runtime::State& opening,
    int sector);

/// Binds box body IDs in `goals` for boxes belonging to sectors `<= sector`.
/// Returns true if any box in `sector` remains unbound.
bool bind_goals(
    std::vector<SemanticSubgoal>& goals,
    const btk::runtime::State& state,
    int sector);

/// Checks whether `subgoal` is satisfied in `state`.
bool subgoal_satisfied(
    const SemanticSubgoal& subgoal,
    const btk::runtime::State& state,
    int base_checkpoints);

/// Coarse spatial discretization bucket `(x, y, z, bx, bz)` for best-first deduplication.
using SubgoalBucket = std::array<int, 5>;
SubgoalBucket subgoal_state_bucket(
    const SemanticSubgoal& subgoal,
    const btk::runtime::State& state);

/// Heuristic distance from `state` to `subgoal`.
double subgoal_heuristic(
    const SemanticSubgoal& subgoal,
    const btk::runtime::State& state);

/// Lazily builds `Terrain` + `ClearanceMap` once per solve and plans multi-waypoint steer macros.
class TerrainPlanner {
public:
    explicit TerrainPlanner(
        std::function<std::vector<btk::extract::SceneObject>()> load_scene,
        std::function<Terrain()> load_terrain = nullptr);

    std::optional<std::string> plan_steer_command(
        btk::core::Vec3d start_pos,
        btk::core::Vec3d target_pos,
        int max_step_frames);

private:
    std::function<std::vector<btk::extract::SceneObject>()> load_scene_;
    std::function<Terrain()> load_terrain_;
    bool loaded_ = false;
    std::optional<Terrain> terrain_;
    std::optional<ClearanceMap> clearance_;
};

/// Builds a two-step observation-bound push macro for `push_box` subgoals.
std::optional<std::vector<std::string>> push_box_macro_commands(
    const SemanticSubgoal& subgoal,
    const btk::runtime::State& start_state,
    int max_step_frames);

struct GoalExpandItem {
    std::shared_ptr<PoolSim> parent;
    std::string cmd;
    std::vector<std::string> parent_cmds;
};

struct GoalExpandResult {
    std::shared_ptr<PoolSim> sim;
    btk::runtime::State state;
    std::vector<std::string> cmds;
};

/// Forks and executes `work_items` in deterministic submission order on `SimPool`.
std::vector<GoalExpandResult> expand_goal_batch(
    const std::vector<GoalExpandItem>& work_items,
    int workers);

struct SearchGoalResult {
    std::shared_ptr<PoolSim> win_sim;
    btk::runtime::State best_state;
    std::vector<std::string> win_commands;
    int nodes_used = 0;
    double best_dist = 0.0;
};

/// Bounded physical search for one `SemanticSubgoal` from `start_sim`.
/// Never closes `start_sim` on failure.
SearchGoalResult search_goal(
    std::shared_ptr<PoolSim> start_sim,
    const SemanticSubgoal& subgoal,
    int workers,
    int node_budget,
    int max_frames,
    int step_frames,
    TerrainPlanner* terrain_planner = nullptr,
    int beam_width = 1);

} // namespace btk::autoplay
