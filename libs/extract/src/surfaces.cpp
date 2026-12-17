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

bool is_walking_surface(const SceneObject& obj) {
    if (is_block_or_wall_name(obj.name)) return false;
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
        if (btk::core::v_cross(btk::core::v_sub(b, a), btk::core::v_sub(c, a)).y > 1e-10) {
            return true;
        }
    }
    return false;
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
    if (!v || !yyjson_is_arr(v) || yyjson_arr_size(v) < 3) return std::nullopt;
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

} // namespace

SurfaceReport inspect_surfaces(
    const std::vector<SceneObject>& scene,
    yyjson_val* spec_obj,
    yyjson_val* props_arr) {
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

    // 1. Sweeps
    if (spec_obj && yyjson_is_obj(spec_obj)) {
        if (yyjson_val* sweeps = yyjson_obj_get(spec_obj, "sweeps"); sweeps && yyjson_is_arr(sweeps)) {
            rep.sweeps = yyjson_arr_size(sweeps);
            std::size_t si = 0, sm = 0;
            yyjson_val* sv = nullptr;
            yyjson_arr_foreach(sweeps, si, sm, sv) {
                auto target = std::string(btk::core::json_str(sv, "target").value_or(""));
                auto to = parse_vec3(yyjson_obj_get(sv, "to"));
                double gap = btk::core::json_num(sv, "clearance").value_or(0.0);
                auto it = objects.find(target);
                if (it == objects.end() || !to.has_value() || it->second->packed.empty()) continue;
                const auto* moving = it->second;
                const std::array<double, 6> hull = {
                    moving->packed.bbox_min.x, moving->packed.bbox_max.x,
                    moving->packed.bbox_min.y, moving->packed.bbox_max.y,
                    moving->packed.bbox_min.z, moving->packed.bbox_max.z,
                };
                for (const auto& avoid : parse_names(yyjson_obj_get(sv, "avoid"))) {
                    auto oit = objects.find(avoid);
                    if (oit == objects.end() || avoid == target || oit->second->packed.empty()) continue;
                    const auto* obs = oit->second;
                    const std::array<double, 6> ob = {
                        obs->packed.bbox_min.x, obs->packed.bbox_max.x,
                        obs->packed.bbox_min.y, obs->packed.bbox_max.y,
                        obs->packed.bbox_min.z, obs->packed.bbox_max.z,
                    };
                    const double mat[3] = {moving->at.x, moving->at.y, moving->at.z};
                    std::array<double, 6> expanded{};
                    for (std::size_t k = 0; k < 6; ++k) {
                        expanded[k] = ob[k] - hull[k ^ 1] + mat[k / 2];
                    }
                    if (sweep_hit(moving->at, *to, expanded, gap).has_value()) {
                        rep.findings.push_back(SurfaceFinding{
                            "swept_bounds_contact", "error", target,
                            "swept AABB contacts obstacle " + avoid});
                    }
                }
            }
        }
    }

    // 2. Joints
    if (spec_obj && yyjson_is_obj(spec_obj)) {
        if (yyjson_val* joints = yyjson_obj_get(spec_obj, "joints"); joints && yyjson_is_arr(joints)) {
            rep.joints = yyjson_arr_size(joints);
            std::size_t ji = 0, jm = 0;
            yyjson_val* jv = nullptr;
            yyjson_arr_foreach(joints, ji, jm, jv) {
                auto st = parse_vec3(yyjson_obj_get(jv, "start"));
                auto en = parse_vec3(yyjson_obj_get(jv, "end"));
                if (!st.has_value() || !en.has_value()) continue;
                const double len = btk::core::v_dist(*st, *en);
                if (len <= eps) continue;
                const Vec3d unit = btk::core::v_scale(btk::core::v_sub(*en, *st), 1.0 / len);

                struct Span { int sign; double lo; double hi; };
                std::array<std::vector<Span>, 2> spans;
                std::array<std::vector<std::string>, 2> sides = {
                    parse_names(yyjson_obj_get(jv, "left")),
                    parse_names(yyjson_obj_get(jv, "right")),
                };
                yyjson_val* pos_map = yyjson_obj_get(jv, "positions");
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
                        const auto& pos = obj->packed.positions;
                        const std::size_t nt = pos.size() / 9;
                        for (std::size_t t = 0; t < nt; ++t) {
                            const float* p = pos.data() + t * 9;
                            Vec3d pts[3] = {{p[0], p[1], p[2]}, {p[3], p[4], p[5]}, {p[6], p[7], p[8]}};
                            if (btk::core::v_cross(btk::core::v_sub(pts[1], pts[0]), btk::core::v_sub(pts[2], pts[0])).y <= 1e-10) {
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
    if (spec_obj && yyjson_is_obj(spec_obj) && yyjson_obj_get(spec_obj, "receivers") != nullptr) {
        for (const auto& name : parse_names(yyjson_obj_get(spec_obj, "receivers"))) {
            explicit_receivers.insert(name);
            if (auto it = objects.find(name); it != objects.end()) receivers.push_back(it->second);
        }
    } else {
        for (const auto& obj : scene) {
            if (obj.visible && has_group(obj, "Phys_Floors") && is_walking_surface(obj)) {
                receivers.push_back(&obj);
            }
        }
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
                "walking surface missing Shadow receiver group or geometry"});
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
    rep.layered_objects = views.size();
    for (const auto& [base, parts] : views) {
        const auto* orig = objects.at(base);
        bool any_shadow = false;
        std::size_t part_tris = 0;
        for (const auto* part : parts) {
            if (has_group(*part, "Shadow")) any_shadow = true;
            if (!part->visible || has_group(*part, "Phys_Floors")) {
                rep.findings.push_back(SurfaceFinding{
                    "invalid_display_layer", "error", part->name,
                    "layered view must be visible and not in Phys_Floors"});
            }
            part_tris += part->triangle_count();
        }
        if (!any_shadow) {
            rep.findings.push_back(SurfaceFinding{"missing_layered_views", "error", base, "no Shadow view layer"});
        } else if (part_tris != orig->triangle_count()) {
            rep.findings.push_back(SurfaceFinding{
                "changed_surface", "error", base,
                "layered views triangle count differs from original"});
        } else {
            rep.triangles_matched += part_tris;
        }
    }

    // 5. Solids manifold check
    if (spec_obj && yyjson_is_obj(spec_obj)) {
        auto solids = parse_names(yyjson_obj_get(spec_obj, "solids"));
        rep.solids = solids.size();
        for (const auto& name : solids) {
            auto oit = objects.find(name);
            if (oit == objects.end()) continue;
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
    yyjson_mut_obj_add_uint(doc.get(), root, "joints", joints);
    yyjson_mut_obj_add_uint(doc.get(), root, "sweeps", sweeps);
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
