#include "btk/verify/constraints.hpp"
#include <algorithm>
#include <map>
#include <set>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <sstream>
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

bool Visits::complete() const {
    return std::all_of(frames.begin(), frames.end(), [](int f) { return f > 0; });
}
std::vector<int> native_checkpoints(const std::filesystem::path& log, int expected) {
    std::ifstream file(log);
    std::vector<int> result;
    std::string line;
    const std::string prefix = "[ToolkitProbe] checkpoint-tick ";
    while (std::getline(file, line)) {
        auto i = line.find(prefix);
        if (i != std::string::npos) result.push_back(std::stoi(line.substr(i + prefix.size())));
    }
    need(int(result.size()) == expected, "checkpoint samples differ from native events");
    return result;
}
Visits scan_visits(const Objectives& goals, const std::filesystem::path& motion, int first, int last,
                   const std::vector<int>& ticks) {
    need(first >= 1 && last >= first && std::is_sorted(ticks.begin(), ticks.end()) &&
             std::adjacent_find(ticks.begin(), ticks.end()) == ticks.end() &&
             (ticks.empty() || (ticks.front() >= first && ticks.back() <= last)),
         "bad motion range");
    Visits result;
    result.frames.resize(goals.size());
    result.observed.resize(goals.size());
    if (goals.empty()) return result;
    std::set<std::string> watched;
    for (auto& goal : goals)
        if (goal.box_name) watched.insert(*goal.box_name);
    std::ifstream file(motion);
    std::string line;
    need(bool(std::getline(file, line)) && line.starts_with("frame,id,name,m0,"), "missing motion");
    int frame = 0;
    runtime::State st;
    std::map<std::string, int> names;
    size_t next = 0;
    auto accept = [&] {
        if (!frame) return;
        int sector = 1 + int(std::lower_bound(ticks.begin(), ticks.end(), frame) - ticks.begin());
        for (size_t i = 0; i < goals.size(); ++i) {
            auto g = goals[i];
            g.body_id.reset();
            if (g.sector != sector) continue;

            if (g.box_name ? names[*g.box_name] == 1 : !st.ball.empty()) result.observed[i] = true;
            if (i == next && (g.box_name || !st.ball.empty()) && autoplay::subgoal_satisfied(g, st, 0)) {
                result.frames[i] = frame;
                ++next;
            }
        }
    };
    while (std::getline(file, line)) {
        std::istringstream in(line);
        int f, id;
        char c;
        std::string name;
        need(bool(in >> f >> c) && c == ',' && bool(in >> id >> c) && c == ',' &&
                 bool(in >> std::quoted(name)),
             "bad matrix row");
        if (f < first || f > last) continue;
        bool player = name == "Ball_Wood" || name == "Ball_Paper" || name == "Ball_Stone";
        if (!player && !watched.contains(name)) continue;
        need(f >= frame, "unordered motion");
        if (frame != f) {
            accept();
            frame = f;
            st = {};
            names.clear();
            st.frame = f;
            st.bodies_decoded = true;
            st.bodies_cache.emplace();
        }
        core::Mat4d matrix;
        for (auto& x : matrix)
            need(bool(in >> c >> x) && c == ',' && std::isfinite(x), "invalid matrix");
        core::Vec3d pos{matrix[12], matrix[13], matrix[14]};
        if (player) {
            need(st.ball.empty(), "ambiguous player");
            st.ball = name.substr(5);
            st.at = pos;
        } else {
            need(++names[name] == 1 && st.bodies_cache->emplace(id, runtime::BodyState{name, pos}).second,
                 "ambiguous body");
        }
    }
    accept();
    return result;
}
} // namespace btk::verify
