#include "btk/verify/constraints.hpp"
#include <algorithm>
#include <map>
#include <set>
#include <cmath>
namespace btk::verify {
namespace {
using V = yyjson_val*;
void need(bool condition, const std::string& reason) {
    if (!condition) throw std::invalid_argument("constraints: " + reason);
}
std::string text(V v, const char* key) {
    auto s = core::json_str(v, key);
    need(s && !s->empty(), std::string("expected ") + key);
    return std::string(*s);
}
core::Vec3d xyz(V v) {
    need(yyjson_arr_size(v) == 3, "expected XYZ");
    core::Vec3d p;
    for (int i = 0; i < 3; ++i) {
        auto x = yyjson_arr_get(v, i);
        need(yyjson_is_num(x) && std::isfinite(yyjson_get_num(x)), "non-finite coordinate");
        p[i] = yyjson_get_num(x);
    }
    return p;
}
void keys(V v, std::set<std::string> allowed) {
    size_t i, n;
    V k, value;
    yyjson_obj_foreach(v, i, n, k, value)
        need(allowed.erase(yyjson_get_str(k)) == 1,
             "unexpected or duplicate field " + std::string(yyjson_get_str(k)));
}
core::Vec3d surface(const std::string& name, const std::vector<extract::SceneObject>& scene) {
    std::optional<core::Vec3d> found;
    for (auto& mesh : scene) {
        if (mesh.name != name) continue;
        auto& p = mesh.packed.positions;
        need(!found && p.size() >= 3, "ambiguous or empty surface " + name);
        core::Vec3d lo{p[0], p[1], p[2]}, hi = lo;
        for (size_t i = 0; i < p.size(); ++i) {
            auto axis = i % 3;
            lo[axis] = std::min(lo[axis], double(p[i]));
            hi[axis] = std::max(hi[axis], double(p[i]));
        }
        found = core::Vec3d{(lo.x + hi.x) / 2, hi.y, (lo.z + hi.z) / 2};
    }
    need(found.has_value(), "unknown passage or surface " + name);
    return *found;
}
} // namespace
Objectives read_constraints(const std::filesystem::path& file, const std::string& map_digest,
                            const std::vector<extract::SceneObject>& scene) {
    auto doc = core::JsonDoc::parse_file(file);
    auto root = doc.root();
    keys(root, {"map_sha256", "checks", "branches", "goals"});
    if (yyjson_obj_get(root, "map_sha256")) need(text(root, "map_sha256") == map_digest, "wrong map");
    auto load = [&](const char* field) {
        return yyjson_obj_get(root, field)
                   ? core::JsonDoc::parse_file(file.parent_path() / text(root, field))
                   : core::JsonDoc{};
    };
    auto checks = load("checks"), branches = load("branches");
    auto ports = yyjson_obj_get(yyjson_obj_get(checks.root(), "surface_checks"), "ports");
    auto edges =
        yyjson_obj_get(yyjson_obj_get(yyjson_obj_get(checks.root(), "journey"), "progression"), "edges");
    std::map<std::string, std::pair<std::string, std::string>> passages;
    size_t i, n;
    V v;
    yyjson_arr_foreach(edges, i, n, v)
        need(passages.emplace(text(v, "id"), std::pair{text(v, "from"), text(v, "to")}).second,
             "duplicate edge");
    Objectives out;
    auto rows = yyjson_obj_get(root, "goals");
    need(yyjson_arr_size(rows) > 0, "empty goals");
    yyjson_arr_foreach(rows, i, n, v) {
        keys(v, {"id", "sector", "radius", "height_tolerance", "ball", "at", "port", "branch", "body",
                 "stand"});
        autoplay::SemanticSubgoal g;
        g.kind = "reach";
        auto sector = core::json_int(v, "sector").value_or(0);
        need(sector >= 1 && sector <= 10000 && (out.empty() || sector >= out.back().sector),
             "expected positive ordered sectors");
        g.sector = int(sector);
        g.radius = yyjson_obj_get(v, "radius") ? core::json_num(v, "radius").value_or(-1) : 2.;
        g.height_tolerance =
            yyjson_obj_get(v, "height_tolerance") ? core::json_num(v, "height_tolerance").value_or(-1) : .5;
        if (yyjson_obj_get(v, "ball")) {
            g.required_ball = text(v, "ball");
            need(g.required_ball == "Wood" || g.required_ball == "Paper" || g.required_ball == "Stone",
                 "bad ball");
        }
        auto pos = yyjson_obj_get(v, "at");
        bool named = yyjson_obj_get(v, "port"), branch = yyjson_obj_get(v, "branch"),
             body = yyjson_obj_get(v, "body");
        need(named + branch + bool(pos) == 1 && (!body || pos) && (!yyjson_obj_get(v, "stand") || body),
             "choose one of port, branch, at or body with at");
        auto label = yyjson_obj_get(v, "id") ? text(v, "id") : std::to_string(i + 1);
        auto add = [&](const std::string& name, core::Vec3d p) {
            g.subgoal_id = label + "/" + name;
            g.target = p;
            g.validate();
            out.push_back(g);
        };
        auto port = [&](const std::string& name) {
            auto p = xyz(yyjson_obj_get(yyjson_obj_get(ports, name.c_str()), "at"));
            p.y += 2.;
            add(name, p);
        };
        if (branch) {
            g.label = text(v, "branch");
            auto via = yyjson_obj_get(branches.root(), g.label.c_str());
            need(yyjson_arr_size(via) > 0, "unknown branch " + g.label);
            std::string last;
            size_t j, m;
            V entry;
            yyjson_arr_foreach(via, j, m, entry) {
                need(yyjson_is_str(entry) && yyjson_get_len(entry), "empty branch step");
                std::string key = yyjson_get_str(entry);
                if (auto it = passages.find(key); it != passages.end()) {
                    auto& [from, to] = it->second;
                    need(last.empty() || last == from, "disconnected directed passages");
                    if (last.empty()) port(from);
                    port(to);
                    last = to;
                } else {
                    auto p = surface(key, scene);
                    p.y += 2.;
                    add(key, p);
                    last.clear();
                }
            }
        } else if (named)
            port(text(v, "port"));
        else {
            if (body) {
                g.kind = "push_box";
                g.box_name = text(v, "body");
                if (auto stand = yyjson_obj_get(v, "stand")) g.stand_target = xyz(stand);
            }
            add(g.box_name.value_or("waypoint"), xyz(pos));
        }
    }
    return out;
}
bool check_legs(const Objectives& goals, const std::vector<size_t>& ends,
                const std::vector<runtime::State>& states, std::vector<int>& frames) {
    frames.clear();
    if (goals.empty() || goals.size() != ends.size() || states.empty() || ends.back() != states.size() - 1)
        return false;
    for (size_t i = 0; i < goals.size(); ++i) {
        auto goal = goals[i];
        goal.body_id.reset();
        if (ends[i] >= states.size() || (i && ends[i] < ends[i - 1]) ||
            !autoplay::subgoal_satisfied(goal, states[ends[i]], states.front().checkpoints))
            return false;
        frames.push_back(states[ends[i]].frame);
    }
    return true;
}
} // namespace btk::verify
