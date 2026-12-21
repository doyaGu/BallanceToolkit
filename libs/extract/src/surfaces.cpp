#include "btk/extract/surfaces.hpp"

#include "btk/core/geometry.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <set>
#include <stdexcept>
#include <tuple>

namespace btk::extract {

namespace {

using btk::core::Vec3d;

bool has_group(const SceneObject& obj, std::string_view g) {
    return std::find(obj.groups.begin(), obj.groups.end(), g) != obj.groups.end();
}

bool is_block_or_wall_name(std::string_view name) {
    // Matches A[0-9]+_(Block|Wall)_[0-9]+(_Part[0-9]+)?
    if (name.size() < 9 || name[0] != 'A') return false;
    std::size_t i = 1;
    while (i < name.size() && std::isdigit(static_cast<unsigned char>(name[i]))) ++i;
    if (i == 1 || i >= name.size() || name[i] != '_') return false;
    ++i;
    std::string_view rest = name.substr(i);
    if (rest.starts_with("Block_")) rest.remove_prefix(6);
    else if (rest.starts_with("Wall_")) rest.remove_prefix(5);
    else return false;
    std::size_t d = 0;
    while (d < rest.size() && std::isdigit(static_cast<unsigned char>(rest[d]))) ++d;
    if (d == 0) return false;
    rest.remove_prefix(d);
    if (rest.empty()) return true;
    if (!rest.starts_with("_Part")) return false;
    rest.remove_prefix(5);
    if (rest.empty()) return false;
    for (char c : rest) if (!std::isdigit(static_cast<unsigned char>(c))) return false;
    return true;
}

struct WalkingFace {
    std::string detail;
    double projected_area = 0;
    bool broad = false;
};

WalkingFace walking_face(const SceneObject& obj) {
    WalkingFace face;
    if (is_block_or_wall_name(obj.name)) return face;
    auto lo = obj.packed.bbox_min, hi = obj.packed.bbox_max;
    // A scripted upright stopper can have wood on its narrow top. Only infer
    // a deck from a low, broad span. Explicit roles bypass this heuristic.
    face.broad = std::min(hi.x - lo.x, hi.z - lo.z) > hi.y - lo.y;
    const auto& pos = obj.packed.positions;
    const std::size_t n_tris = pos.size() / 9;
    for (std::size_t t = 0; t < n_tris; ++t) {
        std::string mat;
        if (t < obj.packed.tri_material_id.size()) {
            auto it = obj.packed.material_names_by_id.find(obj.packed.tri_material_id[t]);
            if (it != obj.packed.material_names_by_id.end()) mat = it->second;
        }
        const bool walk_mat = mat.empty() ||
                              mat.starts_with("Floor_Top") ||
                              mat.starts_with("Floor_Trafo") ||
                              mat.starts_with("Floor_Wood");
        if (!walk_mat) continue;
        const float* p = pos.data() + t * 9;
        const Vec3d a{p[0], p[1], p[2]}, b{p[3], p[4], p[5]}, c{p[6], p[7], p[8]};
        const auto normal = v_cross(v_sub(b, a), v_sub(c, a));
        if (normal.y <= 1e-10) continue;
        const double area = normal.y * .5;
        if (area > face.projected_area) {
            face.projected_area = area;
            face.detail = "triangle[" + std::to_string(t) + "] material=" + (mat.empty() ? "unknown" : mat) +
                          " normal_y=" + std::to_string(normal.y / v_len(normal)) +
                          " projected_area=" + std::to_string(area);
        }
    }
    return face;
}

std::vector<std::string> parse_names(yyjson_val* val) {
    std::vector<std::string> out;
    if (!val) return out;
    if (yyjson_is_str(val) && yyjson_get_len(val) > 0) {
        out.emplace_back(yyjson_get_str(val), yyjson_get_len(val));
        return out;
    }
    if (yyjson_is_arr(val)) {
        std::size_t i = 0, m = 0;
        yyjson_val* v = nullptr;
        yyjson_arr_foreach(val, i, m, v) {
            if (yyjson_is_str(v) && yyjson_get_len(v) > 0) {
                out.emplace_back(yyjson_get_str(v), yyjson_get_len(v));
            }
        }
    }
    return out;
}

std::optional<Vec3d> parse_vec3(yyjson_val* v) {
    if (!v || !yyjson_is_arr(v) || yyjson_arr_size(v) != 3) return std::nullopt;
    for (std::size_t i = 0; i < 3; ++i)
        if (!yyjson_is_num(yyjson_arr_get(v, i))) return std::nullopt;
    return Vec3d{
        yyjson_get_num(yyjson_arr_get(v, 0)),
        yyjson_get_num(yyjson_arr_get(v, 1)),
        yyjson_get_num(yyjson_arr_get(v, 2)),
    };
}

std::optional<Vec3d> sweep_hit(Vec3d start, Vec3d end, const std::array<double, 6>& box, double gap) {
    const double d[3] = {end.x - start.x, end.y - start.y, end.z - start.z};
    const double s[3] = {start.x, start.y, start.z};
    double tmin = 0.0, tmax = 1.0;
    for (int ax = 0; ax < 3; ++ax) {
        const double lo = box[static_cast<std::size_t>(ax * 2)] - gap;
        const double hi = box[static_cast<std::size_t>(ax * 2 + 1)] + gap;
        if (std::abs(d[ax]) < 1e-12) {
            if (s[ax] < lo || s[ax] > hi) return std::nullopt;
        } else {
            double t0 = (lo - s[ax]) / d[ax];
            double t1 = (hi - s[ax]) / d[ax];
            if (t0 > t1) std::swap(t0, t1);
            tmin = std::max(tmin, t0);
            tmax = std::min(tmax, t1);
            if (tmin > tmax) return std::nullopt;
        }
    }
    return Vec3d{start.x + d[0] * tmin, start.y + d[1] * tmin, start.z + d[2] * tmin};
}

std::array<int64_t, 3> quant_pt(Vec3d p) {
    return {
        static_cast<int64_t>(std::llround(p.x * 1e4)),
        static_cast<int64_t>(std::llround(p.y * 1e4)),
        static_cast<int64_t>(std::llround(p.z * 1e4)),
    };
}

double dist_seg_seg_3d(Vec3d p1, Vec3d q1, Vec3d p2, Vec3d q2) {
    const Vec3d d1 = btk::core::v_sub(q1, p1);
    const Vec3d d2 = btk::core::v_sub(q2, p2);
    const Vec3d r = btk::core::v_sub(p1, p2);
    const double a = btk::core::v_dot(d1, d1);
    const double e = btk::core::v_dot(d2, d2);
    const double f = btk::core::v_dot(d2, r);
    double s = 0.0, t = 0.0;
    if (a <= 1e-12 && e <= 1e-12) return btk::core::v_dist(p1, p2);
    if (a <= 1e-12) {
        t = std::clamp(f / e, 0.0, 1.0);
    } else {
        const double c = btk::core::v_dot(d1, r);
        if (e <= 1e-12) {
            s = std::clamp(-c / a, 0.0, 1.0);
        } else {
            const double b = btk::core::v_dot(d1, d2);
            const double denom = a * e - b * b;
            s = denom > 1e-12 ? std::clamp((b * f - c * e) / denom, 0.0, 1.0) : 0.0;
            t = (b * s + f) / e;
            if (t < 0.0) {
                t = 0.0;
                s = std::clamp(-c / a, 0.0, 1.0);
            } else if (t > 1.0) {
                t = 1.0;
                s = std::clamp((b - c) / a, 0.0, 1.0);
            }
        }
    }
    const Vec3d c1 = btk::core::v_add(p1, btk::core::v_scale(d1, s));
    const Vec3d c2 = btk::core::v_add(p2, btk::core::v_scale(d2, t));
    return btk::core::v_dist(c1, c2);
}

bool edge_covered_by_segments(
    Vec3d a, Vec3d b, const std::vector<std::pair<Vec3d, Vec3d>>& segs, double eps) {
    const double len = btk::core::v_dist(a, b);
    if (len <= eps) return true;
    const Vec3d unit = btk::core::v_scale(btk::core::v_sub(b, a), 1.0 / len);
    std::vector<std::pair<double, double>> ivs;
    for (const auto& [st, en] : segs) {
        if (btk::core::v_dist(st, en) <= eps) continue;
        const Vec3d vs = btk::core::v_sub(st, a);
        const Vec3d ve = btk::core::v_sub(en, a);
        const double ds = btk::core::v_len(btk::core::v_cross(vs, unit));
        const double de = btk::core::v_len(btk::core::v_cross(ve, unit));
        if (std::max(ds, de) > eps) continue;
        const double ts = btk::core::v_dot(vs, unit);
        const double te = btk::core::v_dot(ve, unit);
        const double lo = std::max(0.0, std::min(ts, te));
        const double hi = std::min(len, std::max(ts, te));
        if (hi > lo + 1e-9) ivs.emplace_back(lo, hi);
    }
    if (ivs.empty()) return false;
    std::sort(ivs.begin(), ivs.end());
    double cur = 0.0;
    for (const auto& [lo, hi] : ivs) {
        if (lo > cur + eps) return false;
        cur = std::max(cur, hi);
    }
    return cur + eps >= len;
}

bool point_in_tri_xz(double x, double z, Vec3d a, Vec3d b, Vec3d c, double& y_out) {
    const double det = (b.z - c.z) * (a.x - c.x) + (c.x - b.x) * (a.z - c.z);
    if (std::abs(det) <= 1e-10) return false;
    const double l1 = ((b.z - c.z) * (x - c.x) + (c.x - b.x) * (z - c.z)) / det;
    const double l2 = ((c.z - a.z) * (x - c.x) + (a.x - c.x) * (z - c.z)) / det;
    const double l3 = 1.0 - l1 - l2;
    if (l1 < -1e-6 || l2 < -1e-6 || l3 < -1e-6) return false;
    y_out = l1 * a.y + l2 * b.y + l3 * c.y;
    return true;
}

struct FaceKey {
    std::string material;
    std::array<float, 9> points{};
    std::array<float, 6> uvs{};

    bool operator==(const FaceKey& o) const noexcept = default;
    bool operator<(const FaceKey& o) const noexcept {
        if (material != o.material) return material < o.material;
        if (points != o.points) return points < o.points;
        return uvs < o.uvs;
    }
};

std::string tri_material_name(const btk::core::PackedGeometry& packed, std::size_t t) {
    if (t < packed.tri_material_id.size()) {
        const uint32_t mid = packed.tri_material_id[t];
        if (mid != 0) {
            auto it = packed.material_names_by_id.find(mid);
            if (it != packed.material_names_by_id.end()) return it->second;
            if (t < packed.tri_material_slot.size()) {
                return "material_" + std::to_string(packed.tri_material_slot[t]);
            }
        }
    }
    if (t < packed.tri_material_slot.size() && packed.tri_material_slot[t] != 0xFFFFFFFFu) {
        auto it = packed.material_names_by_id.find(
            t < packed.tri_material_id.size() ? packed.tri_material_id[t] : 0u);
        if (it != packed.material_names_by_id.end()) return it->second;
    }
    return {};
}

std::map<FaceKey, int> face_multiset(const SceneObject& obj) {
    std::map<FaceKey, int> counts;
    const auto& pos = obj.packed.positions;
    const auto& uvs = obj.packed.uvs;
    const std::size_t nt = pos.size() / 9;
    for (std::size_t t = 0; t < nt; ++t) {
        FaceKey fk;
        fk.material = tri_material_name(obj.packed, t);
        for (std::size_t k = 0; k < 9; ++k) {
            float v = pos[t * 9 + k];
            fk.points[k] = (v == 0.0f) ? 0.0f : v;
        }
        if (t * 6 + 5 < uvs.size()) {
            for (std::size_t k = 0; k < 6; ++k) {
                float v = uvs[t * 6 + k];
                fk.uvs[k] = (v == 0.0f) ? 0.0f : v;
            }
        }
        counts[std::move(fk)]++;
    }
    return counts;
}

} // namespace

SurfaceReport inspect_surfaces(
    const std::vector<SceneObject>& scene,
    yyjson_val* spec_obj,
    yyjson_val* props_arr) {
    if (spec_obj && yyjson_is_null(spec_obj)) {
        spec_obj = nullptr;
    }
    if (spec_obj && !yyjson_is_obj(spec_obj)) {
        throw std::invalid_argument("surface_checks must be a JSON object or null");
    }

    SurfaceReport rep;
    std::map<std::string, const SceneObject*> objects;
    std::set<std::string> duplicates;
    for (const auto& obj : scene) {
        if (objects.count(obj.name)) duplicates.insert(obj.name);
        objects[obj.name] = &obj;
    }
    for (const auto& dup : duplicates) objects.erase(dup);

    if (spec_obj && yyjson_is_obj(spec_obj)) {
        rep.tolerance = btk::core::json_num(spec_obj, "tolerance").value_or(1e-4);
    }
    const double eps = rep.tolerance;
    if (!(eps > 0.0 && eps <= 0.1)) {
        throw std::invalid_argument("Joint tolerance must be positive and <= 0.1");
    }

    for (auto key : {"joints", "sweeps", "gaps"}) {
        if (auto* list = yyjson_obj_get(spec_obj, key); list && !yyjson_is_arr(list))
            throw std::invalid_argument(std::string("surface_checks.") + key + " must be an array");
    }
    auto valid_names = [&](yyjson_val* value, const std::vector<std::string>& names) {
        if (names.empty() || (yyjson_is_arr(value) && names.size() != yyjson_arr_size(value))) return false;
        return std::all_of(names.begin(), names.end(), [&](const auto& name) {
            auto it = objects.find(name);
            return it != objects.end() && !it->second->packed.empty();
        });
    };

    // 1. Sweeps
    if (spec_obj && yyjson_is_obj(spec_obj)) {
        if (yyjson_val* sweeps = yyjson_obj_get(spec_obj, "sweeps"); sweeps && yyjson_is_arr(sweeps)) {
            rep.declared_sweeps = yyjson_arr_size(sweeps);
            std::size_t si = 0, sm = 0;
            yyjson_val* sv = nullptr;
            yyjson_arr_foreach(sweeps, si, sm, sv) {
                auto target = std::string(btk::core::json_str(sv, "target").value_or(""));
                auto to = parse_vec3(yyjson_obj_get(sv, "to"));
                double gap = btk::core::json_num(sv, "clearance").value_or(0.0);
                auto it = objects.find(target);
                auto* avoid_list = yyjson_obj_get(sv, "avoid");
                const auto avoids = parse_names(avoid_list);
                auto* clearance = yyjson_obj_get(sv, "clearance");
                if (it == objects.end() || !to || it->second->packed.empty() ||
                    !valid_names(avoid_list, avoids) || std::find(avoids.begin(), avoids.end(), target) != avoids.end() ||
                    (clearance && !yyjson_is_num(clearance)) || gap < 0) {
                    rep.findings.push_back({"invalid_sweep", "error", target,
                        "sweeps[" + std::to_string(si) + "] requires a unique moving mesh, destination, "
                        "nonnegative clearance and known obstacle meshes"});
                    continue;
                }
                const auto bounds = btk::core::json_str(sv, "obstacle_bounds").value_or("object");
                if (bounds != "object" && bounds != "triangles")
                    throw std::invalid_argument("obstacle_bounds must be object or triangles");
                const auto touch = btk::core::json_bool(sv, "allow_touch").value_or(false);
                if (touch && gap != 0.0)
                    throw std::invalid_argument("allow_touch requires zero clearance");
                ++rep.sweeps;
                const auto* moving = it->second;
                const std::array<double, 6> hull = {
                    moving->packed.bbox_min.x, moving->packed.bbox_max.x,
                    moving->packed.bbox_min.y, moving->packed.bbox_max.y,
                    moving->packed.bbox_min.z, moving->packed.bbox_max.z,
                };
                for (const auto& avoid : avoids) {
                    auto oit = objects.find(avoid);
                    const auto* obs = oit->second;
                    const std::array<double, 6> ob = {
                        obs->packed.bbox_min.x, obs->packed.bbox_max.x,
                        obs->packed.bbox_min.y, obs->packed.bbox_max.y,
                        obs->packed.bbox_min.z, obs->packed.bbox_max.z,
                    };
                    const double mat[3] = {moving->at.x, moving->at.y, moving->at.z};
                    auto contact = [&](std::array<double, 6> box) {
                        for (std::size_t k = 0; k < 6; ++k)
                            box[k] += mat[k / 2] - hull[k ^ 1];
                        // A flush sliding lid may touch a wall without penetrating it.
                        // Cap tolerance independently of the authoring joint tolerance.
                        const double margin = touch ? -std::min(eps, 1e-4) : gap;
                        return sweep_hit(moving->at, *to, box, margin).has_value();
                    };
                    if (!contact(ob)) continue;
                    // A single mesh can contain disconnected walls on either
                    // side of the lane. Keep the moving hull conservative.
                    bool hit = bounds == "object";
                    const auto& vertices = obs->packed.positions;
                    for (std::size_t t = 0; !hit && t + 8 < vertices.size(); t += 9) {
                        std::array<double, 6> box;
                        for (std::size_t k = 0; k < 3; ++k) {
                            const auto [lo, hi] = std::minmax(
                                {vertices[t+k], vertices[t+3+k], vertices[t+6+k]});
                            box[2*k] = lo;
                            box[2*k+1] = hi;
                        }
                        hit = contact(box);
                    }
                    if (hit) {
                        rep.findings.push_back(SurfaceFinding{
                            "swept_bounds_contact", "error", target,
                            "swept AABB contacts obstacle " + avoid});
                    }
                }
            }
        }
    }

    // 2. Joints
    std::set<std::pair<std::string, std::string>> joint_pairs;
    std::set<std::pair<std::string, std::string>> failed_joint_pairs;
    std::map<std::string, std::vector<std::pair<Vec3d, Vec3d>>> perimeter_joints_by_obj;
    if (spec_obj && yyjson_is_obj(spec_obj)) {
        if (yyjson_val* joints = yyjson_obj_get(spec_obj, "joints"); joints && yyjson_is_arr(joints)) {
            rep.declared_joints = yyjson_arr_size(joints);
            std::size_t ji = 0, jm = 0;
            yyjson_val* jv = nullptr;
            yyjson_arr_foreach(joints, ji, jm, jv) {
                const auto scope = btk::core::json_str(jv, "scope").value_or("top");
                if (scope != "top" && scope != "perimeter")
                    throw std::invalid_argument("joint scope must be top or perimeter");
                auto st = parse_vec3(yyjson_obj_get(jv, "start"));
                auto en = parse_vec3(yyjson_obj_get(jv, "end"));
                struct Span { int sign; double lo; double hi; };
                std::array<std::vector<Span>, 2> spans;
                std::array<std::vector<std::string>, 2> sides = {
                    parse_names(yyjson_obj_get(jv, "left")),
                    parse_names(yyjson_obj_get(jv, "right")),
                };
                yyjson_val* pos_map = yyjson_obj_get(jv, "positions");
                bool valid_positions = !pos_map || yyjson_is_obj(pos_map);
                if (yyjson_is_obj(pos_map)) {
                    std::size_t pi, pn;
                    yyjson_val *pk, *pv;
                    yyjson_obj_foreach(pos_map, pi, pn, pk, pv) {
                        const std::string key(yyjson_get_str(pk), yyjson_get_len(pk));
                        if (!objects.contains(key) || !parse_vec3(pv)) valid_positions = false;
                    }
                }
                if (!st || !en || btk::core::v_dist(*st, *en) <= eps || !valid_positions ||
                    !valid_names(yyjson_obj_get(jv, "left"), sides[0]) ||
                    !valid_names(yyjson_obj_get(jv, "right"), sides[1])) {
                    rep.findings.push_back({"invalid_joint", "error",
                        std::string(btk::core::json_str(jv, "id").value_or("")),
                        "joints[" + std::to_string(ji) + "] requires a nonzero segment, valid positions "
                        "and known meshes on both sides"});
                    continue;
                }
                ++rep.joints;
                for (const auto& l : sides[0]) {
                    for (const auto& r : sides[1]) {
                        if (l != r) joint_pairs.insert(l < r ? std::make_pair(l, r) : std::make_pair(r, l));
                    }
                }
                const double len = btk::core::v_dist(*st, *en);
                const Vec3d unit = btk::core::v_scale(btk::core::v_sub(*en, *st), 1.0 / len);
                for (int sidx = 0; sidx < 2; ++sidx) {
                    for (const auto& name : sides[static_cast<std::size_t>(sidx)]) {
                        auto oit = objects.find(name);
                        if (oit == objects.end()) continue;
                        const auto* obj = oit->second;
                        Vec3d dock = obj->at;
                        if (pos_map && yyjson_is_obj(pos_map)) {
                            if (auto pv = parse_vec3(yyjson_obj_get(pos_map, name.c_str()))) dock = *pv;
                        }
                        const Vec3d offset = btk::core::v_sub(dock, obj->at);
                        const Vec3d origin = btk::core::v_sub(*st, offset);
                        if (scope == "perimeter") {
                            perimeter_joints_by_obj[name].emplace_back(origin, btk::core::v_sub(*en, offset));
                        }
                        const auto& pos = obj->packed.positions;
                        const std::size_t nt = pos.size() / 9;
                        for (std::size_t t = 0; t < nt; ++t) {
                            const float* p = pos.data() + t * 9;
                            Vec3d pts[3] = {{p[0], p[1], p[2]}, {p[3], p[4], p[5]}, {p[6], p[7], p[8]}};
                            const auto normal = btk::core::v_cross(btk::core::v_sub(pts[1], pts[0]),
                                                                   btk::core::v_sub(pts[2], pts[0]));
                            if (scope == "top" ? normal.y <= 1e-10 : btk::core::v_len(normal) <= 1e-10) {
                                continue;
                            }
                            for (int e = 0; e < 3; ++e) {
                                const Vec3d v = btk::core::v_sub(pts[e], origin);
                                const Vec3d w = btk::core::v_sub(pts[(e + 1) % 3], origin);
                                const double tv = btk::core::v_dot(v, unit);
                                const double tw = btk::core::v_dot(w, unit);
                                if (std::max(tv, tw) <= 0.0 || std::min(tv, tw) >= len) continue;
                                const double dv = btk::core::v_len(btk::core::v_cross(v, unit));
                                const double dw = btk::core::v_len(btk::core::v_cross(w, unit));
                                if (std::max(dv, dw) <= eps) {
                                    spans[static_cast<std::size_t>(sidx)].push_back(Span{
                                        tv < tw ? 1 : -1,
                                        std::max(0.0, std::min(tv, tw)),
                                        std::min(len, std::max(tv, tw)),
                                    });
                                }
                            }
                        }
                    }
                }
                auto gap_sum = [&](int sign) {
                    double total = 0.0;
                    for (int sidx = 0; sidx < 2; ++sidx) {
                        const int dir = (sidx == 0) ? sign : -sign;
                        std::vector<std::pair<double, double>> ivs;
                        for (const auto& sp : spans[static_cast<std::size_t>(sidx)]) {
                            if (sp.sign == dir) ivs.emplace_back(sp.lo, sp.hi);
                        }
                        std::sort(ivs.begin(), ivs.end());
                        double cur = 0.0;
                        for (const auto& [lo, hi] : ivs) {
                            if (lo > cur + eps) total += (lo - cur);
                            cur = std::max(cur, hi);
                        }
                        if (len > cur + eps) total += (len - cur);
                    }
                    return total;
                };
                const double best_gap = std::min(gap_sum(1), gap_sum(-1));
                if (best_gap > eps) {
                    for (const auto& l : sides[0]) {
                        for (const auto& r : sides[1]) {
                            if (l != r) failed_joint_pairs.insert(l < r ? std::make_pair(l, r) : std::make_pair(r, l));
                        }
                    }
                    const std::string jid = std::string(
                        btk::core::json_str(jv, "id").value_or(std::to_string(ji)));
                    rep.findings.push_back(SurfaceFinding{
                        "open_joint", "error", jid,
                        "joint has open gap of " + std::to_string(best_gap)});
                }
            }
        }
    }

    // 3. Receivers
    std::vector<const SceneObject*> receivers;
    std::set<std::string> explicit_receivers;
    if (spec_obj && yyjson_is_obj(spec_obj) && yyjson_obj_get(spec_obj, "receivers") != nullptr &&
        !yyjson_is_null(yyjson_obj_get(spec_obj, "receivers"))) {
        for (const auto& name : parse_names(yyjson_obj_get(spec_obj, "receivers"))) {
            auto it = objects.find(name);
            if (it == objects.end()) {
                throw std::invalid_argument("Unknown or ambiguous receiver '" + name + "'");
            }
            if (explicit_receivers.insert(name).second) receivers.push_back(it->second);
        }
    }
    auto names = [&](const char* key) {
        auto list = parse_names(yyjson_obj_get(spec_obj, key));
        return std::set<std::string>(list.begin(), list.end());
    };
    auto scripted = names("script_physics");
    auto previous = names("previous_receivers");
    rep.script_inventory = yyjson_is_arr(yyjson_obj_get(spec_obj, "script_physics"));
    rep.script_targets = scripted.size();
    rep.unresolved_physics = yyjson_get_uint(yyjson_obj_get(spec_obj, "unresolved_physics"));
    std::map<std::string, std::string> roles;
    if (auto raw = yyjson_obj_get(spec_obj, "roles")) {
        if (!yyjson_is_obj(raw)) throw std::invalid_argument("surface_checks.roles must map object names to roles");
        const std::set<std::string> allowed{"deck", "moving_deck", "rail", "barrier", "rolling_weight", "hidden_collider", "decoration"};
        size_t i, n;
        yyjson_val *key, *value;
        yyjson_obj_foreach(raw, i, n, key, value) {
            std::string name(yyjson_get_str(key));
            if (!objects.contains(name) || !yyjson_is_str(value) || !allowed.contains(yyjson_get_str(value)) ||
                !roles.emplace(name, yyjson_get_str(value)).second)
                throw std::invalid_argument("invalid or ambiguous surface role for " + name);
        }
    }
    rep.roles = roles.size();
    for (const auto& [_, role] : roles) {
        if (role == "moving_deck" || role == "rolling_weight") rep.has_dynamic_roles = true;
    }
    std::map<std::string, std::string> reasons;
    for (const auto& name : previous)
        if (!objects.contains(name))
            rep.findings.push_back({"lost_receiver", "warning", name, "baseline receiver missing or ambiguous"});
    for (const auto& obj : scene) {
        const auto& name = obj.name;
        const bool floor = has_group(obj, "Phys_Floors"), bound = scripted.contains(name);
        const bool physical = bound || std::any_of(obj.groups.begin(), obj.groups.end(),
                                                  [](const auto& g) { return g.starts_with("Phys_"); });
        if (auto it = roles.find(name); it != roles.end()) {
            const auto& role = it->second;
            const bool deck = role == "deck" || role == "moving_deck";
            if (role == "decoration" ? physical : (!physical || obj.packed.empty()))
                rep.findings.push_back({"role_physics", "error", name, role + " conflicts with physics or mesh"});
            if (role != "decoration" && (role == "hidden_collider") == obj.visible)
                rep.findings.push_back({"role_visibility", "error", name, role + " conflicts with visibility"});
            if (role == "moving_deck" && !bound && rep.script_inventory)
                rep.findings.push_back({"missing_binding", "error", name, "moving_deck requires a Physicalize target"});
            if (!deck) continue;
            if (explicit_receivers.insert(name).second) receivers.push_back(&obj);
            reasons[name] = "declared " + role;
            continue;
        }
        if (explicit_receivers.contains(name)) continue;
        if (previous.contains(name)) {
            receivers.push_back(&obj);
            reasons[name] = "previous receiver";
            if (!physical)
                rep.findings.push_back({"lost_physics", "warning", name, "baseline receiver has no physical binding"});
            continue;
        }
        if (!obj.visible || (!floor && !bound)) continue;
        auto face = walking_face(obj);
        if (face.detail.empty() || (!floor && !face.broad)) continue;
        receivers.push_back(&obj);
        reasons[name] = (floor ? "Phys_Floors " : "Physicalize target, broad top ") + face.detail;
    }
    if (props_arr && yyjson_is_arr(props_arr)) {
        std::size_t pi = 0, pm = 0;
        yyjson_val* pv = nullptr;
        yyjson_arr_foreach(props_arr, pi, pm, pv) {
            if (btk::core::json_str(pv, "shadow").value_or("") == "deck") {
                const auto pname = std::string(btk::core::json_str(pv, "name").value_or(""));
                explicit_receivers.insert(pname);
                auto it = objects.find(pname);
                if (it == objects.end()) {
                    rep.findings.push_back(SurfaceFinding{"missing_deck", "error", pname, "deck prop missing"});
                } else if (std::find(receivers.begin(), receivers.end(), it->second) == receivers.end()) {
                    receivers.push_back(it->second);
                }
            }
        }
    }
    rep.receivers = receivers.size();
    for (const auto* obj : receivers) {
        if (!obj->visible || !has_group(*obj, "Shadow") || obj->packed.empty()) {
            const bool is_exp = explicit_receivers.count(obj->name) > 0;
            rep.findings.push_back(SurfaceFinding{
                "missing_receiver", is_exp ? "error" : "warning", obj->name,
                "walking surface missing Shadow receiver group or geometry; " +
                    (reasons.contains(obj->name) ? reasons.at(obj->name) : "declared receiver")});
        }
    }

    // 4. Layered shadow views
    std::map<std::string, std::vector<const SceneObject*>> views;
    for (const auto& [name, obj] : objects) {
        auto pos = name.rfind("_View");
        if (pos != std::string::npos && pos + 5 < name.size()) {
            const std::string base = name.substr(0, pos);
            const std::string suffix = name.substr(pos + 5);
            const bool digits = std::all_of(suffix.begin(), suffix.end(), [](unsigned char c) {
                return std::isdigit(c) != 0;
            });
            auto bit = objects.find(base);
            if (digits && bit != objects.end() && !bit->second->visible) {
                views[base].push_back(obj);
            }
        }
    }
    std::map<std::string, yyjson_val*> required_layered;
    if (props_arr && yyjson_is_arr(props_arr)) {
        std::size_t pi = 0, pm = 0;
        yyjson_val* pv = nullptr;
        yyjson_arr_foreach(props_arr, pi, pm, pv) {
            if (btk::core::json_str(pv, "shadow").value_or("") == "layered") {
                if (auto pname = btk::core::json_str(pv, "name"); pname && !pname->empty()) {
                    required_layered[std::string(*pname)] = pv;
                }
            }
        }
    }
    std::set<std::string> layered_names;
    for (const auto& [base, _] : views) layered_names.insert(base);
    for (const auto& [base, _] : required_layered) layered_names.insert(base);

    rep.layered_objects = views.size();
    for (const auto& base : layered_names) {
        auto orig_it = objects.find(base);
        auto vit = views.find(base);
        const std::vector<const SceneObject*> empty_parts;
        const auto& parts = (vit != views.end()) ? vit->second : empty_parts;
        bool any_shadow = false;
        for (const auto* part : parts) {
            if (has_group(*part, "Shadow")) {
                any_shadow = true;
                break;
            }
        }
        if (orig_it == objects.end() || orig_it->second->visible || !any_shadow) {
            rep.findings.push_back(SurfaceFinding{"missing_layered_views", "error", base, "no Shadow view layer"});
            continue;
        }
        const auto* orig = orig_it->second;
        auto expected = face_multiset(*orig);
        std::map<FaceKey, int> actual;
        for (const auto* part : parts) {
            for (const auto& [fk, cnt] : face_multiset(*part)) {
                actual[fk] += cnt;
            }
        }
        if (expected != actual) {
            rep.findings.push_back(SurfaceFinding{
                "changed_surface", "error", base,
                "layered views surface differs from original"});
        } else {
            rep.triangles_matched += orig->triangle_count();
        }

        auto req_it = required_layered.find(base);
        std::optional<std::set<std::string>> shadow_mats;
        if (req_it != required_layered.end()) {
            if (yyjson_val* sm = yyjson_obj_get(req_it->second, "shadow_materials"); sm && yyjson_is_arr(sm)) {
                shadow_mats.emplace();
                std::size_t mi = 0, mm = 0;
                yyjson_val* mv = nullptr;
                yyjson_arr_foreach(sm, mi, mm, mv) {
                    if (yyjson_is_str(mv)) {
                        shadow_mats->emplace(yyjson_get_str(mv), yyjson_get_len(mv));
                    }
                }
            }
        }
        for (const auto* part : parts) {
            if (!part->visible || has_group(*part, "Phys_Floors")) {
                rep.findings.push_back(SurfaceFinding{
                    "invalid_display_layer", "error", part->name,
                    "layered view must be visible and not in Phys_Floors"});
            }
            if (req_it != required_layered.end()) {
                const bool part_shadow = has_group(*part, "Shadow");
                const auto& pos = part->packed.positions;
                const std::size_t nt = pos.size() / 9;
                for (std::size_t t = 0; t < nt; ++t) {
                    const std::string mat = tri_material_name(part->packed, t);
                    const bool mat_ok = !shadow_mats.has_value() || (!mat.empty() && shadow_mats->count(mat) > 0);
                    const float* p = pos.data() + t * 9;
                    const Vec3d a{p[0], p[1], p[2]}, b{p[3], p[4], p[5]}, c{p[6], p[7], p[8]};
                    const bool upward = btk::core::v_cross(btk::core::v_sub(b, a), btk::core::v_sub(c, a)).y > 1e-10;
                    const bool receives = mat_ok && upward;
                    if (receives != part_shadow) {
                        rep.findings.push_back(SurfaceFinding{
                            "incorrect_receiver_layer", "error", part->name,
                            "layered view triangle shadow receiver mismatch"});
                        break;
                    }
                }
            }
        }
    }

    // 5. Solids manifold check
    std::set<std::string> declared_solid_names;
    if (spec_obj && yyjson_is_obj(spec_obj)) {
        auto solids = parse_names(yyjson_obj_get(spec_obj, "solids"));
        rep.solids = solids.size();
        for (const auto& name : solids) {
            declared_solid_names.insert(name);
            auto oit = objects.find(name);
            if (oit == objects.end()) {
                throw std::invalid_argument("Unknown or ambiguous solid '" + name + "'");
            }
            const auto& pos = oit->second->packed.positions;
            const std::size_t nt = pos.size() / 9;
            using QPt = std::array<int64_t, 3>;
            std::map<std::pair<QPt, QPt>, int> edges;
            std::map<std::array<QPt, 3>, int> faces;
            for (std::size_t t = 0; t < nt; ++t) {
                const float* p = pos.data() + t * 9;
                QPt pts[3] = {
                    quant_pt({p[0], p[1], p[2]}),
                    quant_pt({p[3], p[4], p[5]}),
                    quant_pt({p[6], p[7], p[8]}),
                };
                std::array<QPt, 3> fkey = {pts[0], pts[1], pts[2]};
                std::sort(fkey.begin(), fkey.end());
                faces[fkey]++;
                for (int e = 0; e < 3; ++e) {
                    auto u = pts[e], v = pts[(e + 1) % 3];
                    if (v < u) std::swap(u, v);
                    edges[{u, v}]++;
                }
            }
            int nonmanifold = 0;
            for (const auto& [_, c] : edges) if (c != 2) ++nonmanifold;
            int dup_faces = 0;
            for (const auto& [_, c] : faces) if (c > 1) dup_faces += (c - 1);
            if (nonmanifold > 0 || dup_faces > 0 || faces.empty()) {
                rep.findings.push_back(SurfaceFinding{
                    "invalid_solid", "error", name,
                    "nonmanifold_edges=" + std::to_string(nonmanifold) +
                    ", duplicate_faces=" + std::to_string(dup_faces)});
            }
        }
    }

    // 6. Intentional gaps, adjacent floor splices, and open-shell missing faces
    std::vector<const SceneObject*> floor_objs;
    for (const auto& obj : scene) {
        if (!has_group(obj, "Phys_Floors") || obj.packed.empty()) continue;
        floor_objs.push_back(&obj);
    }

    struct GapSpan {
        Vec3d start{};
        Vec3d end{};
        double width = 5.0;
    };
    std::vector<GapSpan> valid_gaps;
    if (spec_obj && yyjson_is_obj(spec_obj)) {
        if (yyjson_val* gaps = yyjson_obj_get(spec_obj, "gaps"); gaps && yyjson_is_arr(gaps)) {
            rep.declared_gaps = yyjson_arr_size(gaps);
            std::size_t gi = 0, gm = 0;
            yyjson_val* gv = nullptr;
            yyjson_arr_foreach(gaps, gi, gm, gv) {
                const auto gid = std::string(btk::core::json_str(gv, "id").value_or(""));
                const auto st = parse_vec3(yyjson_obj_get(gv, "start"));
                const auto en = parse_vec3(yyjson_obj_get(gv, "end"));
                const double w = btk::core::json_num(gv, "width").value_or(5.0);
                if (gid.empty() || !st || !en || btk::core::v_dist(*st, *en) <= eps || !(w > 0.0)) {
                    rep.findings.push_back({"invalid_gap", "error", gid,
                        "gaps[" + std::to_string(gi) + "] requires non-empty id, nonzero start/end span and positive width"});
                    continue;
                }
                ++rep.gaps;
                valid_gaps.push_back({*st, *en, w});
                const Vec3d mid = btk::core::v_scale(btk::core::v_add(*st, *en), 0.5);
                for (const auto* fobj : floor_objs) {
                    if (mid.x < fobj->packed.bbox_min.x - 1e-4 || mid.x > fobj->packed.bbox_max.x + 1e-4 ||
                        mid.z < fobj->packed.bbox_min.z - 1e-4 || mid.z > fobj->packed.bbox_max.z + 1e-4) {
                        continue;
                    }
                    const auto& pos = fobj->packed.positions;
                    const std::size_t nt = pos.size() / 9;
                    bool bridged = false;
                    for (std::size_t t = 0; t < nt; ++t) {
                        const float* p = pos.data() + t * 9;
                        const Vec3d a{p[0], p[1], p[2]}, b{p[3], p[4], p[5]}, c{p[6], p[7], p[8]};
                        const auto n = btk::core::v_cross(btk::core::v_sub(b, a), btk::core::v_sub(c, a));
                        if (n.y <= 1e-10) continue;
                        double y_hit = 0.0;
                        if (point_in_tri_xz(mid.x, mid.z, a, b, c, y_hit) && std::abs(y_hit - mid.y) <= 1.0) {
                            rep.findings.push_back({"bridged_gap", "error", gid,
                                "intentional gap midpoint is bridged by floor " + fobj->name});
                            bridged = true;
                            break;
                        }
                    }
                    if (bridged) break;
                }
            }
        }
    }

    // 6b. Detect adjacent static Phys_Floors splices (touching/near-touching upward rims)
    constexpr double kSpliceRadius = 0.25;
    struct FloorRim {
        const SceneObject* obj = nullptr;
        std::vector<std::pair<Vec3d, Vec3d>> edges;
        Vec3d bmin{1e30, 1e30, 1e30};
        Vec3d bmax{-1e30, -1e30, -1e30};
    };
    std::vector<FloorRim> floor_rims;
    floor_rims.reserve(floor_objs.size());
    using QPt = std::array<int64_t, 3>;
    for (const auto* fobj : floor_objs) {
        FloorRim rim;
        rim.obj = fobj;
        const auto& pos = fobj->packed.positions;
        const std::size_t nt = pos.size() / 9;
        std::map<std::pair<QPt, QPt>, int> up_edges;
        std::map<std::pair<QPt, QPt>, std::pair<Vec3d, Vec3d>> edge_pts;
        for (std::size_t t = 0; t < nt; ++t) {
            const float* p = pos.data() + t * 9;
            Vec3d pts[3] = {{p[0], p[1], p[2]}, {p[3], p[4], p[5]}, {p[6], p[7], p[8]}};
            const auto n = btk::core::v_cross(btk::core::v_sub(pts[1], pts[0]), btk::core::v_sub(pts[2], pts[0]));
            if (n.y <= 1e-10) continue;
            QPt qpts[3] = {quant_pt(pts[0]), quant_pt(pts[1]), quant_pt(pts[2])};
            for (int e = 0; e < 3; ++e) {
                auto u = qpts[e], v = qpts[(e + 1) % 3];
                auto pu = pts[e], pv = pts[(e + 1) % 3];
                if (v < u) { std::swap(u, v); std::swap(pu, pv); }
                up_edges[{u, v}]++;
                edge_pts.emplace(std::make_pair(u, v), std::make_pair(pu, pv));
            }
        }
        for (const auto& [k, cnt] : up_edges) {
            if (cnt != 1) continue;
            const auto& seg = edge_pts.at(k);
            rim.edges.push_back(seg);
            for (const auto& pt : {seg.first, seg.second}) {
                rim.bmin.x = std::min(rim.bmin.x, pt.x);
                rim.bmin.y = std::min(rim.bmin.y, pt.y);
                rim.bmin.z = std::min(rim.bmin.z, pt.z);
                rim.bmax.x = std::max(rim.bmax.x, pt.x);
                rim.bmax.y = std::max(rim.bmax.y, pt.y);
                rim.bmax.z = std::max(rim.bmax.z, pt.z);
            }
        }
        if (!rim.edges.empty()) floor_rims.push_back(std::move(rim));
    }

    auto boxes_near = [](Vec3d a0, Vec3d a1, Vec3d b0, Vec3d b1, double pad) {
        return a0.x <= b1.x + pad && b0.x <= a1.x + pad &&
               a0.y <= b1.y + pad && b0.y <= a1.y + pad &&
               a0.z <= b1.z + pad && b0.z <= a1.z + pad;
    };
    for (std::size_t i = 0; i < floor_rims.size(); ++i) {
        for (std::size_t j = i + 1; j < floor_rims.size(); ++j) {
            const auto& A = floor_rims[i];
            const auto& B = floor_rims[j];
            if (!boxes_near(A.bmin, A.bmax, B.bmin, B.bmax, kSpliceRadius)) continue;
            bool touching = false;
            for (const auto& ea : A.edges) {
                const Vec3d ea0{std::min(ea.first.x, ea.second.x), std::min(ea.first.y, ea.second.y), std::min(ea.first.z, ea.second.z)};
                const Vec3d ea1{std::max(ea.first.x, ea.second.x), std::max(ea.first.y, ea.second.y), std::max(ea.first.z, ea.second.z)};
                if (!boxes_near(ea0, ea1, B.bmin, B.bmax, kSpliceRadius)) continue;
                for (const auto& eb : B.edges) {
                    const Vec3d eb0{std::min(eb.first.x, eb.second.x), std::min(eb.first.y, eb.second.y), std::min(eb.first.z, eb.second.z)};
                    const Vec3d eb1{std::max(eb.first.x, eb.second.x), std::max(eb.first.y, eb.second.y), std::max(eb.first.z, eb.second.z)};
                    if (!boxes_near(ea0, ea1, eb0, eb1, kSpliceRadius)) continue;
                    if (dist_seg_seg_3d(ea.first, ea.second, eb.first, eb.second) <= kSpliceRadius) {
                        touching = true;
                        break;
                    }
                }
                if (touching) break;
            }
            if (!touching) continue;
            const auto key = A.obj->name < B.obj->name
                ? std::make_pair(A.obj->name, B.obj->name)
                : std::make_pair(B.obj->name, A.obj->name);
            ++rep.detected_splices;
            if (joint_pairs.contains(key)) {
                ++rep.declared_splices;
                if (!failed_joint_pairs.contains(key)) ++rep.checked_splices;
            } else {
                rep.uncovered_splices.push_back({key.first, key.second});
            }
        }
    }

    // 6c. Missing faces / open shells on static Phys_Floors and declared solids
    std::set<std::string> shell_names;
    for (const auto* fobj : floor_objs) shell_names.insert(fobj->name);
    for (const auto& name : declared_solid_names) shell_names.insert(name);
    rep.shell_objects = shell_names.size();
    for (const auto& name : shell_names) {
        auto oit = objects.find(name);
        if (oit == objects.end()) continue;
        const auto& pos = oit->second->packed.positions;
        const std::size_t nt = pos.size() / 9;
        std::map<std::pair<QPt, QPt>, int> edges;
        std::map<std::pair<QPt, QPt>, std::pair<Vec3d, Vec3d>> edge_pts;
        for (std::size_t t = 0; t < nt; ++t) {
            const float* p = pos.data() + t * 9;
            Vec3d pts[3] = {{p[0], p[1], p[2]}, {p[3], p[4], p[5]}, {p[6], p[7], p[8]}};
            QPt qpts[3] = {quant_pt(pts[0]), quant_pt(pts[1]), quant_pt(pts[2])};
            for (int e = 0; e < 3; ++e) {
                auto u = qpts[e], v = qpts[(e + 1) % 3];
                auto pu = pts[e], pv = pts[(e + 1) % 3];
                if (v < u) { std::swap(u, v); std::swap(pu, pv); }
                edges[{u, v}]++;
                edge_pts.emplace(std::make_pair(u, v), std::make_pair(pu, pv));
            }
        }
        const auto pjit = perimeter_joints_by_obj.find(name);
        std::size_t open_edges = 0;
        for (const auto& [k, cnt] : edges) {
            if (cnt == 2) continue;
            if (cnt == 1 && pjit != perimeter_joints_by_obj.end()) {
                const auto& seg = edge_pts.at(k);
                if (edge_covered_by_segments(seg.first, seg.second, pjit->second, eps)) continue;
            }
            ++open_edges;
        }
        if (nt > 0 && open_edges == 0) {
            ++rep.closed_shells;
        } else {
            rep.open_shells.push_back({name, open_edges});
        }
    }

    bool any_error = false;
    for (const auto& f : rep.findings) {
        if (f.severity != "warning") { any_error = true; break; }
    }
    rep.status = any_error ? "failed" : (rep.findings.empty() ? "passed" : "review");
    return rep;
}

std::string SurfaceReport::to_json(bool pretty) const {
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_strcpy(doc.get(), root, "status", status.c_str());
    auto* coverage = yyjson_mut_obj_add_obj(doc.get(), root, "coverage");
    auto add = [&](const char* key, std::size_t declared, std::size_t checked, bool applicable = true) {
        auto* part = yyjson_mut_obj_add_obj(doc.get(), coverage, key);
        yyjson_mut_obj_add_uint(doc.get(), part, "declared", declared);
        yyjson_mut_obj_add_uint(doc.get(), part, "checked", checked);
        yyjson_mut_obj_add_str(doc.get(), part, "status",
            (!declared && !applicable) ? "not_applicable"
            : !declared ? "unchecked"
            : checked < declared ? "incomplete" : "checked");
    };
    add("joints", declared_joints, joints, true);
    const bool sweeps_applicable = declared_sweeps > 0 || script_targets > 0 || has_dynamic_roles;
    add("sweeps", declared_sweeps, sweeps, sweeps_applicable);
    add("intentional_gaps", declared_gaps, gaps, false);

    auto* splices_obj = yyjson_mut_obj_add_obj(doc.get(), coverage, "splices");
    yyjson_mut_obj_add_uint(doc.get(), splices_obj, "detected", detected_splices);
    yyjson_mut_obj_add_uint(doc.get(), splices_obj, "declared", declared_splices);
    yyjson_mut_obj_add_uint(doc.get(), splices_obj, "checked", checked_splices);
    yyjson_mut_obj_add_str(doc.get(), splices_obj, "status",
        detected_splices == 0 ? "not_applicable"
        : declared_splices == 0 ? "unchecked"
        : checked_splices < detected_splices ? "incomplete" : "checked");
    auto* uncov_arr = yyjson_mut_obj_add_arr(doc.get(), splices_obj, "uncovered");
    for (const auto& sp : uncovered_splices) {
        auto* item = yyjson_mut_arr_add_obj(doc.get(), uncov_arr);
        yyjson_mut_obj_add_strcpy(doc.get(), item, "left", sp.left.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), item, "right", sp.right.c_str());
    }

    auto* missing_obj = yyjson_mut_obj_add_obj(doc.get(), coverage, "missing_faces");
    yyjson_mut_obj_add_uint(doc.get(), missing_obj, "inspected", shell_objects);
    yyjson_mut_obj_add_uint(doc.get(), missing_obj, "closed", closed_shells);
    yyjson_mut_obj_add_str(doc.get(), missing_obj, "status",
        shell_objects == 0 ? "not_applicable"
        : open_shells.empty() ? "checked" : "incomplete");
    auto* open_arr = yyjson_mut_obj_add_arr(doc.get(), missing_obj, "open_shells");
    for (const auto& os : open_shells) {
        auto* item = yyjson_mut_arr_add_obj(doc.get(), open_arr);
        yyjson_mut_obj_add_strcpy(doc.get(), item, "object", os.object.c_str());
        yyjson_mut_obj_add_uint(doc.get(), item, "open_edges", os.open_edges);
    }

    auto* solids_obj = yyjson_mut_obj_add_obj(doc.get(), coverage, "solids");
    yyjson_mut_obj_add_uint(doc.get(), solids_obj, "declared", solids);
    yyjson_mut_obj_add_uint(doc.get(), solids_obj, "floor_objects", shell_objects);
    yyjson_mut_obj_add_str(doc.get(), solids_obj, "status",
        shell_objects == 0 && solids == 0 ? "not_applicable"
        : solids == 0 ? "unchecked"
        : solids < shell_objects ? "incomplete" : "checked");

    auto* recv_obj = yyjson_mut_obj_add_obj(doc.get(), coverage, "receivers");
    yyjson_mut_obj_add_uint(doc.get(), recv_obj, "checked", receivers);
    yyjson_mut_obj_add_str(doc.get(), recv_obj, "status", receivers == 0 ? "not_applicable" : "checked");

    auto* layered_obj = yyjson_mut_obj_add_obj(doc.get(), coverage, "layered_views");
    yyjson_mut_obj_add_uint(doc.get(), layered_obj, "checked", layered_objects);
    yyjson_mut_obj_add_uint(doc.get(), layered_obj, "triangles_matched", triangles_matched);
    yyjson_mut_obj_add_str(doc.get(), layered_obj, "status", layered_objects == 0 ? "not_applicable" : "checked");

    yyjson_mut_obj_add_uint(doc.get(), coverage, "roles", roles);
    yyjson_mut_obj_add_uint(doc.get(), coverage, "script_targets", script_targets);
    yyjson_mut_obj_add_uint(doc.get(), coverage, "unresolved_physics", unresolved_physics);
    yyjson_mut_obj_add_str(doc.get(), coverage, "script_physics",
                           !script_inventory ? "unchecked"
                           : unresolved_physics ? "incomplete"
                           : script_targets == 0 ? "not_applicable" : "checked");
    yyjson_mut_obj_add_uint(doc.get(), root, "joints", joints);
    yyjson_mut_obj_add_uint(doc.get(), root, "sweeps", sweeps);
    yyjson_mut_obj_add_uint(doc.get(), root, "gaps", gaps);
    yyjson_mut_obj_add_uint(doc.get(), root, "receivers", receivers);
    yyjson_mut_obj_add_uint(doc.get(), root, "solids", solids);
    yyjson_mut_obj_add_real(doc.get(), root, "tolerance", tolerance);
    yyjson_mut_obj_add_uint(doc.get(), root, "layered_objects", layered_objects);
    yyjson_mut_obj_add_uint(doc.get(), root, "triangles_matched", triangles_matched);
    yyjson_mut_val* farr = yyjson_mut_arr(doc.get());
    for (const auto& f : findings) {
        yyjson_mut_val* fo = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_strcpy(doc.get(), fo, "kind", f.kind.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), fo, "severity", f.severity.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), fo, "object", f.object.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), fo, "detail", f.detail.c_str());
        yyjson_mut_arr_append(farr, fo);
    }
    yyjson_mut_obj_add_val(doc.get(), root, "findings", farr);
    return doc.dump(pretty);
}

} // namespace btk::extract
