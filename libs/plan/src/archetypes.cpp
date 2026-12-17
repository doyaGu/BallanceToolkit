#include "btk/plan/archetypes.hpp"

#include "btk/core/embedded_assets.hpp"

#include <stdexcept>

namespace btk::plan {

PlanCatalog::PlanCatalog(yyjson_val* root) {
    if (!root || !yyjson_is_obj(root)) {
        throw std::runtime_error("plan_archetypes.json root must be an object");
    }
    if (yyjson_val* nks = yyjson_obj_get(root, "node_kinds"); nks && yyjson_is_obj(nks)) {
        std::size_t i, m;
        yyjson_val *k, *v;
        yyjson_obj_foreach(nks, i, m, k, v) {
            if (!yyjson_is_obj(v)) continue;
            NodeKindSpec s;
            s.kind.assign(yyjson_get_str(k), yyjson_get_len(k));
            s.emits_piece = btk::core::json_bool(v, "emits_piece").value_or(false);
            if (auto r = btk::core::json_str(v, "role"); r.has_value()) s.role = std::string(*r);
            if (yyjson_val* a = yyjson_obj_get(v, "default_area"); a && yyjson_is_arr(a) && yyjson_arr_size(a) == 2) {
                s.default_area = {yyjson_get_num(yyjson_arr_get(a, 0)), yyjson_get_num(yyjson_arr_get(a, 1))};
            }
            if (auto r = btk::core::json_str(v, "default_railings"); r.has_value()) s.default_railings = std::string(*r);
            if (auto b = btk::core::json_str(v, "default_ball"); b.has_value()) s.default_ball = std::string(*b);
            node_kinds_.emplace(s.kind, std::move(s));
        }
    }
    if (yyjson_val* er = yyjson_obj_get(root, "edge_roles"); er && yyjson_is_arr(er)) {
        std::size_t i, m;
        yyjson_val* v;
        yyjson_arr_foreach(er, i, m, v) {
            if (yyjson_is_str(v)) edge_roles_.emplace_back(yyjson_get_str(v), yyjson_get_len(v));
        }
    }
    if (yyjson_val* eks = yyjson_obj_get(root, "edge_kinds"); eks && yyjson_is_obj(eks)) {
        std::size_t i, m;
        yyjson_val *k, *v;
        yyjson_obj_foreach(eks, i, m, k, v) {
            if (!yyjson_is_obj(v)) continue;
            EdgeKindSpec s;
            s.kind.assign(yyjson_get_str(k), yyjson_get_len(k));
            s.category = std::string(btk::core::json_str(v, "category").value_or(""));
            if (yyjson_val* ar = yyjson_obj_get(v, "allowed_roles"); ar && yyjson_is_arr(ar)) {
                std::size_t ri, rm;
                yyjson_val* rv;
                yyjson_arr_foreach(ar, ri, rm, rv) {
                    if (yyjson_is_str(rv)) s.allowed_roles.emplace(yyjson_get_str(rv), yyjson_get_len(rv));
                }
            }
            edge_kinds_.emplace(s.kind, std::move(s));
        }
    }
    if (yyjson_val* ba = yyjson_obj_get(root, "branch_archetypes"); ba && yyjson_is_obj(ba)) {
        std::size_t i, m;
        yyjson_val *k, *v;
        yyjson_obj_foreach(ba, i, m, k, v) {
            std::string name(yyjson_get_str(k), yyjson_get_len(k));
            branch_archetypes_.insert(name);
            if (yyjson_val* defs = yyjson_obj_get(v, "defaults"); defs && yyjson_is_obj(defs)) {
                std::size_t len = 0;
                char* raw = yyjson_val_write(defs, 0, &len);
                if (raw) {
                    branch_defaults_json_.emplace(std::move(name), std::string(raw, len));
                    std::free(raw);
                }
            } else {
                branch_defaults_json_.emplace(std::move(name), "{}");
            }
        }
    }
    if (yyjson_val* rp = yyjson_obj_get(root, "router_profile"); rp && yyjson_is_obj(rp)) {
        router_profile_.grid_step = btk::core::json_num(rp, "grid_step").value_or(5.0);
        router_profile_.vertical_step = btk::core::json_num(rp, "vertical_step").value_or(2.5);
        router_profile_.max_expansions = static_cast<int>(btk::core::json_int(rp, "max_expansions").value_or(4000));
        router_profile_.max_local_undos = static_cast<int>(btk::core::json_int(rp, "max_local_undos").value_or(1));
        router_profile_.turn_penalty = btk::core::json_num(rp, "turn_penalty").value_or(1.5);
        router_profile_.vertical_heuristic_weight = btk::core::json_num(rp, "vertical_heuristic_weight").value_or(2.0);
        router_profile_.detour_window = btk::core::json_num(rp, "detour_window").value_or(60.0);
        router_profile_.close_window = btk::core::json_num(rp, "close_window").value_or(35.0);
        router_profile_.default_min_radius = btk::core::json_num(rp, "default_min_radius").value_or(8.0);
        router_profile_.default_max_grade = btk::core::json_num(rp, "default_max_grade").value_or(0.35);
        if (yyjson_val* hs = yyjson_obj_get(rp, "handle_scales"); hs && yyjson_is_arr(hs)) {
            router_profile_.handle_scales.clear();
            std::size_t i, m;
            yyjson_val* v;
            yyjson_arr_foreach(hs, i, m, v) {
                if (yyjson_is_num(v)) router_profile_.handle_scales.push_back(yyjson_get_num(v));
            }
        }
    }
}

const PlanCatalog& PlanCatalog::instance() {
    static const PlanCatalog kCat = []() {
        const auto text = btk::core::load_asset_text("specs/plan_archetypes.json");
        if (!text.has_value()) throw std::runtime_error("embedded asset specs/plan_archetypes.json not found");
        auto doc = btk::core::JsonDoc::parse(*text);
        return PlanCatalog(doc.root());
    }();
    return kCat;
}

std::vector<std::string> PlanCatalog::node_kinds() const {
    std::vector<std::string> out;
    out.reserve(node_kinds_.size());
    for (const auto& [k, _] : node_kinds_) out.push_back(k);
    return out;
}

std::vector<std::string> PlanCatalog::edge_kinds() const {
    std::vector<std::string> out;
    out.reserve(edge_kinds_.size());
    for (const auto& [k, _] : edge_kinds_) out.push_back(k);
    return out;
}

std::vector<std::string> PlanCatalog::branch_archetype_names() const {
    return {branch_archetypes_.begin(), branch_archetypes_.end()};
}

std::string PlanCatalog::branch_defaults_json(std::string_view archetype) const {
    auto it = branch_defaults_json_.find(std::string(archetype));
    if (it == branch_defaults_json_.end()) {
        throw std::invalid_argument("unknown plan branch archetype: " + std::string(archetype));
    }
    return it->second;
}

const NodeKindSpec& PlanCatalog::require_node_kind(std::string_view kind) const {
    auto it = node_kinds_.find(std::string(kind));
    if (it == node_kinds_.end()) throw std::invalid_argument("unknown plan node kind: " + std::string(kind));
    return it->second;
}

const EdgeKindSpec& PlanCatalog::require_edge_kind(std::string_view kind) const {
    auto it = edge_kinds_.find(std::string(kind));
    if (it == edge_kinds_.end()) throw std::invalid_argument("unknown plan edge kind: " + std::string(kind));
    return it->second;
}

std::string load_calibration_json() {
    const auto txt = btk::core::load_asset_text("specs/physics_calibration.json");
    if (!txt.has_value()) throw std::runtime_error("embedded asset specs/physics_calibration.json not found");
    return *txt;
}

std::string planner_identity() {
    return "ballance-plan-v1";
}

} // namespace btk::plan
