#pragma once

#include "btk/core/json_util.hpp"
#include "btk/core/types.hpp"

#include <optional>
#include <string>
#include <vector>

namespace btk::plan {

struct ReturnPreview {
    std::string edge_id;
    std::string source;
    std::string target;
    std::string side;
    std::string target_side;
    std::vector<btk::core::Vec3d> points;
    int expanded = 0;
    double length = 0.0;
};

struct ReturnPlanResult {
    std::string updated_route_json;
    ReturnPreview preview;
};

/// Plans a collision-free return corridor between two named areas (`source` in a later sector back
/// to `target` in an earlier sector) and returns the updated `route.json` + preview metadata.
ReturnPlanResult plan_return(
    yyjson_val* route_obj,
    const std::string& source_name,
    const std::string& target_name,
    const std::string& edge_id,
    const std::optional<std::string>& side = std::nullopt,
    const std::optional<std::string>& target_side = std::nullopt,
    int max_expansions = 1200);

} // namespace btk::plan
