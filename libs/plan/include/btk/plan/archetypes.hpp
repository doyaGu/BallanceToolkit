#pragma once

#include "btk/core/json_util.hpp"

#include <map>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace btk::plan {

struct NodeKindSpec {
    std::string kind;
    bool emits_piece = false;
    std::optional<std::string> role;
    std::optional<std::pair<double, double>> default_area;
    std::optional<std::string> default_railings;
    std::optional<std::string> default_ball;
};

struct EdgeKindSpec {
    std::string kind;
    std::set<std::string> allowed_roles;
    std::string category;
};

struct RouterProfile {
    double grid_step = 5.0;
    double vertical_step = 2.5;
    int max_expansions = 4000;
    int max_local_undos = 1;
    double turn_penalty = 1.5;
    double vertical_heuristic_weight = 2.0;
    double detour_window = 60.0;
    double close_window = 35.0;
    std::vector<double> handle_scales{1.0 / 3.0, 0.3905, 0.25, 0.5, 0.75, 0.2, 1.0};
    double default_min_radius = 8.0;
    double default_max_grade = 0.35;
};

class PlanCatalog {
public:
    static const PlanCatalog& instance();
    explicit PlanCatalog(yyjson_val* root);

    std::vector<std::string> node_kinds() const;
    std::vector<std::string> edge_kinds() const;
    const std::vector<std::string>& edge_roles() const noexcept { return edge_roles_; }
    std::vector<std::string> branch_archetype_names() const;
    std::string branch_defaults_json(std::string_view archetype) const;
    const RouterProfile& router_profile() const noexcept { return router_profile_; }

    const NodeKindSpec& require_node_kind(std::string_view kind) const;
    const EdgeKindSpec& require_edge_kind(std::string_view kind) const;

private:
    std::map<std::string, NodeKindSpec> node_kinds_;
    std::vector<std::string> edge_roles_;
    std::map<std::string, EdgeKindSpec> edge_kinds_;
    std::set<std::string> branch_archetypes_;
    std::map<std::string, std::string> branch_defaults_json_;
    RouterProfile router_profile_;
};

/// Loads raw JSON string of `specs/physics_calibration.json`.
std::string load_calibration_json();

/// Returns canonical planner identity string (`ballance-plan-v1`).
std::string planner_identity();

} // namespace btk::plan
