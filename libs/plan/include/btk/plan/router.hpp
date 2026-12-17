#pragma once

#include "btk/core/geometry.hpp"
#include "btk/core/types.hpp"
#include "btk/plan/archetypes.hpp"
#include "btk/route/falls.hpp"

#include <array>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace btk::plan {

class PlanFailure : public std::runtime_error {
public:
    PlanFailure(std::string error_class, std::string msg, std::vector<std::string> conflicting_edges = {})
        : std::runtime_error(msg),
          error_class_(std::move(error_class)),
          conflicting_edges_(std::move(conflicting_edges)) {}

    const std::string& error_class() const noexcept { return error_class_; }
    const std::vector<std::string>& conflicting_edges() const noexcept { return conflicting_edges_; }

private:
    std::string error_class_;
    std::vector<std::string> conflicting_edges_;
};

struct CorridorStep {
    btk::core::Vec3d pos{};
    int heading_idx = 0; // 0:+X, 1:-Z, 2:-X, 3:+Z
};

struct RoutedCorridor {
    std::vector<CorridorStep> steps;
    int expansions = 0;
    double cost = 0.0;
};

/// Fast 3D A* corridor router over `(ix, iy, iz, heading)` avoiding occupied keepout boxes.
std::optional<RoutedCorridor> route_corridor_3d(
    btk::core::Vec3d start_pos,
    int start_heading_idx,
    btk::core::Vec3d goal_pos,
    int goal_heading_idx,
    const std::vector<btk::route::Box6>& occupied = {},
    const RouterProfile& profile = PlanCatalog::instance().router_profile(),
    int max_expansions_override = 0);

struct PortPose {
    double x = 0.0, y = 0.0, z = 0.0;
    btk::core::Heading2 heading{1.0, 0.0};
    double slope = 0.0;
    std::string section = "floor";
    double width = 5.0;
};

struct SpaceVolume {
    std::string owner;
    std::string rule = "obstacle";
    btk::route::Box6 box{};
};

struct CorridorRequest {
    std::string edge_id;
    int priority = 1;
    PortPose start{};
    PortPose goal{};
    std::string ball_kind = "Wood";
    std::string surface = "floor_path";
    double grid_step = 5.0;
    double vert_step = 2.5;
    double clearance_margin = 0.5;
    std::set<std::string> ignore_owners;
    double sightline_penalty = 0.0;
    bool forbid_blind_spots = false;
    std::vector<btk::core::Vec3d> sightline_targets;
};

struct FreeCorridor {
    std::string edge_id;
    std::string segments_json; // JSON array of path segments (`line`, `arc`, `bezier`)
    std::vector<btk::core::Vec3d> world_points;
    std::vector<SpaceVolume> volumes;
    int expansions_used = 0;
    double width = 5.0;
    PortPose end_pose{};
    int sightline_hits = 0;
};

struct RerouteEntry {
    std::string action;
    std::string promoted_edge;
    std::string yielded_edge;
    std::string reason;
};

/// Routes a single freeform 3D corridor with cubic Bezier certification, A* detours,
/// vertical step sizing, and optional 4-direction InGameCam sightline checks.
FreeCorridor route_free_segment(
    const CorridorRequest& req,
    const std::vector<SpaceVolume>& space,
    int max_expansions = 2500);

/// Routes a batch of corridors in `(priority, edge_id)` order with 1-step deterministic
/// local-undo priority swap when a lower-priority corridor is blocked by an earlier one.
std::pair<std::vector<FreeCorridor>, std::vector<RerouteEntry>> plan_corridor_set(
    const std::vector<CorridorRequest>& requests,
    const std::vector<SpaceVolume>& obstacles,
    int max_expansions = 2500);

} // namespace btk::plan
