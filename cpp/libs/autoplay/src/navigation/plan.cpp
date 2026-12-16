#include "btk/autoplay/plan.hpp"

#include "btk/autoplay/search.hpp"
#include "btk/autoplay/space.hpp"
#include "btk/core/obj.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <sstream>
#include <stdexcept>

namespace btk::autoplay {

namespace {

btk::extract::SceneObject make_floor_box_obj(
    double x0, double x1, double z0, double z1, double y) {
    if (x0 > x1) std::swap(x0, x1);
    if (z0 > z1) std::swap(z0, z1);
    btk::extract::SceneObject obj;
    obj.name = "PlanFloor";
    obj.visible = true;
    obj.groups = {"Phys_Floors"};
    obj.at = {(x0 + x1) * 0.5, y, (z0 + z1) * 0.5};

    btk::core::Triangle t1;
    t1.points = {btk::core::Vec3d{x0, y, z0}, btk::core::Vec3d{x1, y, z0}, btk::core::Vec3d{x1, y, z1}};
    btk::core::Triangle t2;
    t2.points = {btk::core::Vec3d{x0, y, z0}, btk::core::Vec3d{x1, y, z1}, btk::core::Vec3d{x0, y, z1}};
    obj.packed = btk::core::pack_triangles({t1, t2});
    return obj;
}

Terrain remove_ground_disk(const Terrain& src, double cx, double cz, double reach) {
    Terrain out;
    out.rails = src.rails;
    out.marks = src.marks;
    out.spans = src.spans;
    for (std::size_t col = 0; col < src.layers.cell_count(); ++col) {
        const uint64_t key = src.layers.cell_keys[col];
        const Cell c = unpack_cell(key);
        const double dx = cell_centre(c.i) - cx;
        const double dz = cell_centre(c.j) - cz;
        if (std::hypot(dx, dz) < reach) continue;
        out.layers.push_cell(key, src.layers.col_values(col));
    }
    return out;
}

btk::core::Vec3d resolve_place(const Terrain& ground, yyjson_val* v) {
    if (yyjson_is_str(v)) {
        const std::string name(yyjson_get_str(v), yyjson_get_len(v));
        auto it = ground.marks.find(name);
        if (it == ground.marks.end()) {
            throw std::invalid_argument("unknown plan marker: " + name);
        }
        return it->second;
    }
    if (yyjson_is_arr(v) && yyjson_arr_size(v) >= 3) {
        return {
            yyjson_get_num(yyjson_arr_get(v, 0)),
            yyjson_get_num(yyjson_arr_get(v, 1)),
            yyjson_get_num(yyjson_arr_get(v, 2)),
        };
    }
    throw std::invalid_argument("plan place must be a marker name or [x, y, z]");
}

std::string format_place_label(yyjson_val* v) {
    if (yyjson_is_str(v)) return std::string(yyjson_get_str(v), yyjson_get_len(v));
    if (yyjson_is_arr(v) && yyjson_arr_size(v) >= 3) {
        std::ostringstream oss;
        oss << "(" << yyjson_get_num(yyjson_arr_get(v, 0)) << ", "
            << yyjson_get_num(yyjson_arr_get(v, 1)) << ", "
            << yyjson_get_num(yyjson_arr_get(v, 2)) << ")";
        return oss.str();
    }
    return "?";
}

} // namespace

std::vector<SteerPoint> fix_steer_points(
    const std::vector<SteerPoint>& points,
    std::array<double, 4> box_xz,
    const std::vector<SteerPoint>& replacement,
    int run) {
    const double x0 = std::min(box_xz[0], box_xz[1]);
    const double x1 = std::max(box_xz[0], box_xz[1]);
    const double z0 = std::min(box_xz[2], box_xz[3]);
    const double z1 = std::max(box_xz[2], box_xz[3]);

    auto inside = [&](const SteerPoint& p) {
        return p.x >= x0 && p.x <= x1 && p.z >= z0 && p.z <= z1;
    };

    std::vector<std::pair<std::size_t, std::size_t>> runs;
    std::size_t i = 0;
    while (i < points.size()) {
        if (!inside(points[i])) {
            ++i;
            continue;
        }
        std::size_t j = i;
        while (j < points.size() && inside(points[j])) ++j;
        runs.emplace_back(i, j);
        i = j;
    }
    if (run < 0 || static_cast<std::size_t>(run) >= runs.size()) {
        return points;
    }
    const auto [a, b] = runs[static_cast<std::size_t>(run)];
    std::vector<SteerPoint> out;
    out.reserve(points.size() - (b - a) + replacement.size());
    out.insert(out.end(), points.begin(), points.begin() + static_cast<std::ptrdiff_t>(a));
    out.insert(out.end(), replacement.begin(), replacement.end());
    out.insert(out.end(), points.begin() + static_cast<std::ptrdiff_t>(b), points.end());
    return out;
}

std::string default_autopilot_plan_json(const std::vector<btk::extract::SceneObject>& scene) {
    std::vector<std::string> checkpoints;
    std::vector<std::string> balloons;
    bool has_reset1 = false;
    std::string fallback_start;
    for (const auto& obj : scene) {
        if (obj.name == "PR_Resetpoint_01") has_reset1 = true;
        if (fallback_start.empty() && obj.name.rfind("PS_", 0) == 0) fallback_start = obj.name;
        if (obj.name.rfind("PC_TwoFlames_", 0) == 0 || obj.name.rfind("PC_CheckPoints_", 0) == 0) {
            checkpoints.push_back(obj.name);
        } else if (obj.name.rfind("PE_Balloon_", 0) == 0) {
            balloons.push_back(obj.name);
        }
    }
    std::sort(checkpoints.begin(), checkpoints.end());
    checkpoints.erase(std::unique(checkpoints.begin(), checkpoints.end()), checkpoints.end());
    std::sort(balloons.begin(), balloons.end());
    balloons.erase(std::unique(balloons.begin(), balloons.end()), balloons.end());

    const std::string start_marker = has_reset1 ? "PR_Resetpoint_01"
                                                : (fallback_start.empty() ? "PR_Resetpoint_01" : fallback_start);
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_strcpy(doc.get(), root, "start", start_marker.c_str());
    yyjson_mut_val* legs = yyjson_mut_arr(doc.get());
    for (const auto& cp : checkpoints) {
        yyjson_mut_val* leg = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_strcpy(doc.get(), leg, "to", cp.c_str());
        yyjson_mut_arr_append(legs, leg);
    }
    for (const auto& bl : balloons) {
        yyjson_mut_val* leg = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_strcpy(doc.get(), leg, "to", bl.c_str());
        yyjson_mut_arr_append(legs, leg);
    }
    yyjson_mut_obj_add_val(doc.get(), root, "legs", legs);
    return doc.dump(true);
}

std::vector<SteerPoint> play_autopilot_plan(
    const std::vector<btk::extract::SceneObject>& scene,
    yyjson_val* plan_root,
    const std::function<void(const std::string&)>& log) {
    if (!plan_root || !yyjson_is_obj(plan_root)) {
        throw std::invalid_argument("autopilot plan must be a JSON object");
    }
    yyjson_val* start_v = yyjson_obj_get(plan_root, "start");
    yyjson_val* legs_v = yyjson_obj_get(plan_root, "legs");
    if (!start_v || !legs_v || !yyjson_is_arr(legs_v)) {
        throw std::invalid_argument("autopilot plan requires 'start' and 'legs'");
    }

    struct CachedGround {
        Terrain ground;
        ClearanceMap clear;
    };
    std::map<std::string, CachedGround> cache;

    auto get_ground = [&](yyjson_val* leg) -> const CachedGround& {
        std::string key;
        if (yyjson_val* fl = yyjson_obj_get(leg, "floors")) {
            char* raw = yyjson_val_write(fl, 0, nullptr);
            if (raw) { key += raw; std::free(raw); }
        }
        key += "|";
        if (yyjson_val* av = yyjson_obj_get(leg, "avoid")) {
            char* raw = yyjson_val_write(av, 0, nullptr);
            if (raw) { key += raw; std::free(raw); }
        }
        auto it = cache.find(key);
        if (it != cache.end()) return it->second;

        std::vector<btk::extract::SceneObject> aug = scene;
        if (yyjson_val* fl = yyjson_obj_get(leg, "floors"); fl && yyjson_is_arr(fl)) {
            std::size_t fi = 0, fm = 0;
            yyjson_val* fv = nullptr;
            yyjson_arr_foreach(fl, fi, fm, fv) {
                if (yyjson_is_arr(fv) && yyjson_arr_size(fv) >= 5) {
                    aug.push_back(make_floor_box_obj(
                        yyjson_get_num(yyjson_arr_get(fv, 0)),
                        yyjson_get_num(yyjson_arr_get(fv, 1)),
                        yyjson_get_num(yyjson_arr_get(fv, 2)),
                        yyjson_get_num(yyjson_arr_get(fv, 3)),
                        yyjson_get_num(yyjson_arr_get(fv, 4))));
                }
            }
        }
        Terrain g = build_ground(aug);
        if (yyjson_val* av = yyjson_obj_get(leg, "avoid"); av && yyjson_is_arr(av)) {
            std::size_t ai = 0, am = 0;
            yyjson_val* avv = nullptr;
            yyjson_arr_foreach(av, ai, am, avv) {
                if (yyjson_is_str(avv)) {
                    const std::string nm(yyjson_get_str(avv), yyjson_get_len(avv));
                    auto mit = g.marks.find(nm);
                    if (mit != g.marks.end()) {
                        g = remove_ground_disk(g, mit->second.x, mit->second.z, kPlanAvoidReach);
                    }
                } else if (yyjson_is_arr(avv) && yyjson_arr_size(avv) >= 2) {
                    const double ax = yyjson_get_num(yyjson_arr_get(avv, 0));
                    const double az = yyjson_get_num(yyjson_arr_get(avv, 1));
                    const double ar = yyjson_arr_size(avv) >= 3
                                          ? yyjson_get_num(yyjson_arr_get(avv, 2))
                                          : kPlanAvoidReach;
                    g = remove_ground_disk(g, ax, az, ar);
                }
            }
        }
        auto cl = terrain_clearance(g);
        return cache.emplace(std::move(key), CachedGround{std::move(g), std::move(cl)}).first->second;
    };

    std::vector<SteerPoint> points;
    std::optional<btk::core::Vec3d> cur_pos;
    yyjson_val* cur_place_val = start_v;
    std::string cur_label = format_place_label(start_v);

    std::size_t li = 0, lm = 0;
    yyjson_val* leg = nullptr;
    yyjson_arr_foreach(legs_v, li, lm, leg) {
        if (!yyjson_is_obj(leg)) continue;
        if (auto steer_str = btk::core::json_str(leg, "steer"); steer_str.has_value()) {
            auto given = parse_steer_points(*steer_str);
            if (!given.empty()) {
                points.insert(points.end(), given.begin(), given.end());
                const double y = btk::core::json_num(leg, "y").value_or(0.0);
                cur_pos = btk::core::Vec3d{given.back().x, y, given.back().z};
                cur_place_val = nullptr;
                cur_label = "(" + std::to_string(given.back().x) + "," + std::to_string(given.back().z) + ")";
            }
            continue;
        }
        yyjson_val* to_v = yyjson_obj_get(leg, "to");
        if (!to_v) throw std::invalid_argument("plan leg requires 'to' or 'steer'");
        const auto& cg = get_ground(leg);
        const btk::core::Vec3d from_pt = cur_pos.has_value()
                                             ? *cur_pos
                                             : resolve_place(cg.ground, cur_place_val);
        const btk::core::Vec3d target = resolve_place(cg.ground, to_v);
        auto start_n = terrain_nearest(cg.ground, from_pt);
        auto goal_n = terrain_nearest(cg.ground, target);
        const bool off_ground = !goal_n.has_value();
        if (off_ground) {
            goal_n = terrain_nearest(cg.ground, target, kPlanOffGroundReach);
        }
        std::optional<std::vector<btk::core::Vec3d>> path;
        if (start_n.has_value() && goal_n.has_value()) {
            path = terrain_find_path(cg.ground, cg.clear, *start_n, *goal_n);
        }
        const std::string to_label = format_place_label(to_v);
        if (log) {
            log(cur_label + " -> " + to_label + ": " +
                (path.has_value() ? std::to_string(path->size()) : "no") + " cells");
        }
        if (!path.has_value()) {
            throw std::runtime_error("no path from " + cur_label + " to " + to_label);
        }
        auto found = simplify_steer(*path);
        if (points.empty()) {
            points.insert(points.end(), found.begin(), found.end());
        } else if (found.size() > 1) {
            points.insert(points.end(), found.begin() + 1, found.end());
        }
        if (off_ground) {
            SteerPoint tp;
            tp.x = target.x;
            tp.z = target.z;
            points.push_back(tp);
        }
        cur_pos = std::nullopt;
        cur_place_val = to_v;
        cur_label = to_label;
    }

    if (yyjson_val* fixes = yyjson_obj_get(plan_root, "fixes"); fixes && yyjson_is_arr(fixes)) {
        std::size_t fi = 0, fm = 0;
        yyjson_val* f = nullptr;
        yyjson_arr_foreach(fixes, fi, fm, f) {
            yyjson_val* bv = yyjson_obj_get(f, "box");
            auto pts_s = btk::core::json_str(f, "points");
            if (!bv || !yyjson_is_arr(bv) || yyjson_arr_size(bv) < 4 || !pts_s.has_value()) continue;
            std::array<double, 4> bx{
                yyjson_get_num(yyjson_arr_get(bv, 0)),
                yyjson_get_num(yyjson_arr_get(bv, 1)),
                yyjson_get_num(yyjson_arr_get(bv, 2)),
                yyjson_get_num(yyjson_arr_get(bv, 3)),
            };
            const int run = static_cast<int>(btk::core::json_int(f, "run").value_or(0));
            points = fix_steer_points(points, bx, parse_steer_points(*pts_s), run);
        }
    }
    return points;
}

} // namespace btk::autoplay
