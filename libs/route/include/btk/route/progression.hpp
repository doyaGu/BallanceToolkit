#pragma once

#include "btk/core/json_util.hpp"

#include <optional>
#include <set>
#include <string>
#include <vector>

namespace btk::route {

struct ProgressionTrapExample {
    std::string region;
    int sector = 0;
    std::vector<std::string> flags;
    std::vector<std::string> path;
};

struct ProgressionReport {
    std::string status; // "passed" | "failed" | "unavailable"
    std::string scope;
    std::string reason;
    int states = 0;
    int transitions = 0;
    int finishes = 0;
    std::optional<std::vector<std::string>> shortest;
    std::vector<std::string> unreachable_regions;
    std::vector<std::string> unreachable_edges;
    int trapped_states = 0;
    std::optional<std::vector<std::string>> shortest_trap;
    std::vector<ProgressionTrapExample> examples;

    std::string to_json(bool pretty = true) const;
};

struct ProgressionQuery {
    // Match a prefix of the selected operations, ignoring unobserved walking edges.
    std::vector<std::string> order;
    std::set<std::string> observed, disabled;
};

/// Checks an authored puzzle progression graph via exact state-space BFS & reverse reachability.
ProgressionReport analyze_progression(
    yyjson_val* spec_obj,
    std::optional<int> sectors = std::nullopt,
    int limit = 50000, const ProgressionQuery& query = {});

} // namespace btk::route
