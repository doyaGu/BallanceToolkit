#pragma once

#include "btk/core/json_util.hpp"
#include "btk/plan/archetypes.hpp"
#include "btk/plan/router.hpp"

#include <filesystem>
#include <map>
#include <string>
#include <vector>

namespace btk::plan {

struct PlanResult {
    std::string route_json;
    std::string graph_sha256;
    std::string planner_id;
    std::string planner_meta_json;
    int sectors = 0;
    std::map<std::string, RoutedCorridor> corridors;
    std::map<std::string, FreeCorridor> free_corridors;
    std::vector<RerouteEntry> reroute_log;
};

/// Compiles a `level_graph.json` file into a deterministic `route.json` document with full
/// calibration validation, node/edge/branch/decoy emitters, overrides, and Tier-2 verification.
PlanResult plan_level_graph_file(
    const std::filesystem::path& graph_json_path,
    int max_expansions = 4000,
    bool verify_exact = true);

PlanResult plan_level_graph_text(
    std::string_view graph_json_text,
    int max_expansions = 4000,
    bool verify_exact = true);

} // namespace btk::plan
