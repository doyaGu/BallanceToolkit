#pragma once

#include "btk/core/types.hpp"
#include "btk/plan/archetypes.hpp"
#include "btk/route/falls.hpp"

#include <optional>
#include <vector>

namespace btk::plan {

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

} // namespace btk::plan
