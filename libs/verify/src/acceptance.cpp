#include "btk/verify/acceptance.hpp"
#include "face_distance.hpp"

#include "btk/autoplay/solve.hpp"
#include "btk/core/json_util.hpp"
#include "btk/core/project.hpp"
#include "btk/core/shadow.hpp"
#include "btk/extract/release.hpp"
#include "btk/extract/scene.hpp"
#include "btk/verify/models.hpp"
#include "btk/verify/movie.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>

namespace btk::verify {
namespace {

bool point_in_tri_xz(double px, double pz, const core::ShadowTri3& tri, double& out_y) {
    const double x0 = tri[0].x, z0 = tri[0].z;
    const double x1 = tri[1].x, z1 = tri[1].z;
    const double x2 = tri[2].x, z2 = tri[2].z;
    const double denom = (z1 - z2) * (x0 - x2) + (x2 - x1) * (z0 - z2);
    if (std::abs(denom) < 1e-10) return false;
    const double u = ((z1 - z2) * (px - x2) + (x2 - x1) * (pz - z2)) / denom;
    const double v = ((z2 - z0) * (px - x2) + (x0 - x2) * (pz - z2)) / denom;
    const double w = 1.0 - u - v;
    if (u < -1e-6 || v < -1e-6 || w < -1e-6) return false;
    out_y = u * tri[0].y + v * tri[1].y + w * tri[2].y;
    return true;
}

void push_defect_frame(std::vector<FrameDefectSpan>& spans, const std::string& kind,
                       int frame, const std::string& object, double val) {
    if (!spans.empty()) {
        auto& back = spans.back();
        if (back.kind == kind && back.object == object && frame <= back.end_frame + 1) {
            back.end_frame = std::max(back.end_frame, frame);
            back.peak_value = std::max(back.peak_value, val);
            return;
        }
    }
    spans.push_back(FrameDefectSpan{kind, frame, frame, object, val});
}

void write_defect_spans(yyjson_mut_doc* d, yyjson_mut_val* parent, const char* key,
                        const std::vector<FrameDefectSpan>& spans) {
    auto* arr = yyjson_mut_obj_add_arr(d, parent, key);
    for (const auto& s : spans) {
        auto* o = yyjson_mut_arr_add_obj(d, arr);
        yyjson_mut_obj_add_strcpy(d, o, "kind", s.kind.c_str());
        yyjson_mut_obj_add_int(d, o, "start_frame", s.start_frame);
        yyjson_mut_obj_add_int(d, o, "end_frame", s.end_frame);
        if (!s.object.empty()) yyjson_mut_obj_add_strcpy(d, o, "object", s.object.c_str());
        yyjson_mut_obj_add_real(d, o, "peak_value", s.peak_value);
    }
}

struct StaticTri {
    std::array<core::Vec3d, 3> tri;
    core::Vec3d normal;
    std::array<double, 6> bbox; // minx, maxx, miny, maxy, minz, maxz
    const std::string* object = nullptr;
};

struct StaticColliderGrid {
    static constexpr double kCell = 8.0;
    std::vector<StaticTri> tris;
    std::map<std::pair<int, int>, std::vector<std::size_t>> grid;
    std::vector<std::size_t> oversized;

    static StaticColliderGrid build(const std::vector<extract::SceneObject>& scene, bool check_rails) {
        StaticColliderGrid g;
        for (const auto& obj : scene) {
            if (obj.packed.empty()) continue;
            // In retail Ballance, Phys_FloorStopper blocks boxes/mechanisms, not the player ball.
            const bool is_floor = obj.has_group("Phys_Floors");
            const bool is_rail = check_rails && obj.has_group("Phys_FloorRails");
            if (!is_floor && !is_rail) continue;
            const auto& pos = obj.packed.positions;
            for (std::size_t i = 0; i + 8 < pos.size(); i += 9) {
                StaticTri st;
                st.tri[0] = {pos[i + 0], pos[i + 1], pos[i + 2]};
                st.tri[1] = {pos[i + 3], pos[i + 4], pos[i + 5]};
                st.tri[2] = {pos[i + 6], pos[i + 7], pos[i + 8]};
                const auto n = v_cross(v_sub(st.tri[1], st.tri[0]), v_sub(st.tri[2], st.tri[0]));
                const double nlen = v_len(n);
                if (nlen < 1e-8) continue;
                st.normal = v_scale(n, 1.0 / nlen);
                st.bbox = {
                    std::min({st.tri[0].x, st.tri[1].x, st.tri[2].x}),
                    std::max({st.tri[0].x, st.tri[1].x, st.tri[2].x}),
                    std::min({st.tri[0].y, st.tri[1].y, st.tri[2].y}),
                    std::max({st.tri[0].y, st.tri[1].y, st.tri[2].y}),
                    std::min({st.tri[0].z, st.tri[1].z, st.tri[2].z}),
                    std::max({st.tri[0].z, st.tri[1].z, st.tri[2].z}),
                };
                st.object = &obj.name;
                const std::size_t idx = g.tris.size();
                g.tris.push_back(st);

                const int x0 = static_cast<int>(std::floor(st.bbox[0] / kCell));
                const int x1 = static_cast<int>(std::floor(st.bbox[1] / kCell));
                const int z0 = static_cast<int>(std::floor(st.bbox[4] / kCell));
                const int z1 = static_cast<int>(std::floor(st.bbox[5] / kCell));
                if ((x1 - x0 + 1) * (z1 - z0 + 1) > 64) {
                    g.oversized.push_back(idx);
                } else {
                    for (int cx = x0; cx <= x1; ++cx) {
                        for (int cz = z0; cz <= z1; ++cz) {
                            g.grid[{cx, cz}].push_back(idx);
                        }
                    }
                }
            }
        }
        return g;
    }

    std::pair<double, std::string> max_penetration_at(core::Vec3d p, double radius) const {
        double best_depth = 0.0;
        std::string best_obj;
        std::vector<std::size_t> seen;
        auto check = [&](std::size_t idx) {
            const auto& st = tris[idx];
            if (p.x < st.bbox[0] - radius || p.x > st.bbox[1] + radius ||
                p.y < st.bbox[2] - radius || p.y > st.bbox[3] + radius ||
                p.z < st.bbox[4] - radius || p.z > st.bbox[5] + radius) {
                return;
            }
            // Only test outward-facing side (front side or shallow entry) so closed solid backfaces never trigger.
            const double signed_plane = v_dot(st.normal, v_sub(p, st.tri[0]));
            if (signed_plane < -0.5 * radius) return;
            // Skip downward-facing underside faces when ball is above them.
            if (st.normal.y < -0.5 && signed_plane < 0.0) return;

            const double dist = detail::face_distance(p, st.tri);
            const double depth = radius - dist;
            if (depth > best_depth) {
                best_depth = depth;
                best_obj = *st.object;
            }
        };

        const int x0 = static_cast<int>(std::floor((p.x - radius) / kCell));
        const int x1 = static_cast<int>(std::floor((p.x + radius) / kCell));
        const int z0 = static_cast<int>(std::floor((p.z - radius) / kCell));
        const int z1 = static_cast<int>(std::floor((p.z + radius) / kCell));
        for (int cx = x0; cx <= x1; ++cx) {
            for (int cz = z0; cz <= z1; ++cz) {
                auto it = grid.find({cx, cz});
                if (it == grid.end()) continue;
                for (std::size_t idx : it->second) check(idx);
            }
        }
        for (std::size_t idx : oversized) check(idx);
        return {best_depth, best_obj};
    }
};

struct IndexedObjectUpward {
    const extract::SceneObject* obj = nullptr;
    core::UpwardTriIndex idx;
    double ymin = 0.0;
    double ymax = 0.0;
};

void collect_heights_at(const core::UpwardTriIndex& idx, double x, double z, std::vector<double>& out_ys) {
    out_ys.clear();
    if (idx.up_tris.empty()) return;
    auto check = [&](std::size_t id) {
        const auto& e = idx.up_tris[id];
        if (x < e.bbox[0] - 1e-4 || x > e.bbox[1] + 1e-4 ||
            z < e.bbox[4] - 1e-4 || z > e.bbox[5] + 1e-4) {
            return;
        }
        double ty = 0.0;
        if (point_in_tri_xz(x, z, e.tri, ty)) out_ys.push_back(ty);
    };
    const int cx = static_cast<int>(std::floor(x / core::kShadowDefaultCellSize));
    const int cz = static_cast<int>(std::floor(z / core::kShadowDefaultCellSize));
    if (auto it = idx.tri_grid.find({cx, cz}); it != idx.tri_grid.end()) {
        for (auto id : it->second) check(id);
    }
    for (auto id : idx.oversized) check(id);
}

std::string normalize_ball(std::string_view name) {
    if (name.starts_with("Ball_")) name.remove_prefix(5);
    return std::string(name);
}

} // namespace

std::string FramePhysicsReport::to_json(bool pretty) const {
    core::JsonMutDoc doc;
    auto* d = doc.get();
    auto* root = yyjson_mut_obj(d);
    yyjson_mut_doc_set_root(d, root);
    yyjson_mut_obj_add_strcpy(d, root, "status", status.c_str());
    yyjson_mut_obj_add_int(d, root, "frames_checked", frames_checked);
    yyjson_mut_obj_add_int(d, root, "non_finite_frames", non_finite_frames);
    yyjson_mut_obj_add_int(d, root, "frame_gaps", frame_gaps);
    yyjson_mut_obj_add_int(d, root, "teleport_frames", teleport_frames);
    yyjson_mut_obj_add_int(d, root, "penetration_frames", penetration_frames);
    yyjson_mut_obj_add_real(d, root, "max_frame_step_observed", max_frame_step_observed);
    yyjson_mut_obj_add_real(d, root, "max_penetration_depth", max_penetration_depth);
    yyjson_mut_obj_add_int(d, root, "worst_penetration_frame", worst_penetration_frame);
    if (!worst_penetration_object.empty()) {
        yyjson_mut_obj_add_strcpy(d, root, "worst_penetration_object", worst_penetration_object.c_str());
    }
    yyjson_mut_obj_add_strcpy(d, root, "dynamic_penetration_status", dynamic_penetration_status.c_str());
    yyjson_mut_obj_add_real(d, root, "dynamic_peak_depth", dynamic_peak_depth);
    write_defect_spans(d, root, "defect_spans", defect_spans);
    auto* farr = yyjson_mut_obj_add_arr(d, root, "findings");
    for (const auto& f : findings) yyjson_mut_arr_add_strcpy(d, farr, f.c_str());
    return doc.dump(pretty ? YYJSON_WRITE_PRETTY : 0);
}

FramePhysicsReport inspect_frame_physics(
    const std::vector<extract::SceneObject>& scene,
    const std::vector<TraceRow>& rows,
    const FramePhysicsOptions& opts) {
    if (rows.empty()) throw std::invalid_argument("frame physics inspection requires non-empty trace");
    if (!(opts.ball_radius > 0.0) || opts.max_penetration < 0.0 || !(opts.max_frame_step > 0.0)) {
        throw std::invalid_argument("invalid frame physics options");
    }

    const auto collider = StaticColliderGrid::build(scene, opts.check_rails);
    FramePhysicsReport rep;
    rep.frames_checked = static_cast<int>(rows.size());

    for (std::size_t i = 0; i < rows.size(); ++i) {
        const auto& r = rows[i];
        if (!std::isfinite(r.pos.x) || !std::isfinite(r.pos.y) || !std::isfinite(r.pos.z) ||
            std::abs(r.pos.x) > 1e7 || std::abs(r.pos.y) > 1e7 || std::abs(r.pos.z) > 1e7) {
            ++rep.non_finite_frames;
            push_defect_frame(rep.defect_spans, "non_finite", r.frame, r.object_name, 0.0);
            continue;
        }
        if (i > 0) {
            const auto& prev = rows[i - 1];
            const bool same_ball = (r.object_name == prev.object_name);
            if (same_ball && r.frame != prev.frame + 1) {
                ++rep.frame_gaps;
            } else if (same_ball && std::isfinite(prev.pos.x) && std::isfinite(prev.pos.y) &&
                       std::isfinite(prev.pos.z)) {
                const double step = v_dist(r.pos, prev.pos);
                rep.max_frame_step_observed = std::max(rep.max_frame_step_observed, step);
                if (step > opts.max_frame_step) {
                    ++rep.teleport_frames;
                    push_defect_frame(rep.defect_spans, "teleport", r.frame, r.object_name, step);
                }
            }
        }
        const auto [depth, obj_name] = collider.max_penetration_at(r.pos, opts.ball_radius);
        if (depth > rep.max_penetration_depth) {
            rep.max_penetration_depth = depth;
            rep.worst_penetration_frame = r.frame;
            rep.worst_penetration_object = obj_name;
        }
        if (depth > opts.max_penetration) {
            ++rep.penetration_frames;
            push_defect_frame(rep.defect_spans, "penetration", r.frame, obj_name, depth);
        }
    }

    if (opts.motion_csv && std::filesystem::is_regular_file(*opts.motion_csv)) {
        try {
            const auto dyn = inspect_penetration(scene, *opts.motion_csv, {}, opts.ball_radius, opts.max_penetration);
            rep.dynamic_penetration_status = dyn.status;
            auto ddoc = core::JsonDoc::parse(dyn.json);
            if (auto* bodies = yyjson_obj_get(ddoc.root(), "bodies"); bodies && yyjson_is_arr(bodies)) {
                std::size_t bi = 0, bn = 0;
                yyjson_val* bv = nullptr;
                yyjson_arr_foreach(bodies, bi, bn, bv) {
                    if (auto pk = core::json_num(bv, "peak_penetration")) {
                        rep.dynamic_peak_depth = std::max(rep.dynamic_peak_depth, *pk);
                    }
                }
            }
        } catch (const std::exception& ex) {
            rep.dynamic_penetration_status = "skipped";
            rep.findings.push_back(std::string("dynamic penetration skipped: ") + ex.what());
        }
    }

    if (rep.non_finite_frames > 0) {
        rep.status = "failed";
        rep.findings.push_back(std::to_string(rep.non_finite_frames) + " non-finite pose frame(s)");
    }
    if (rep.teleport_frames > 0) {
        rep.status = "failed";
        rep.findings.push_back(std::to_string(rep.teleport_frames) + " frame(s) exceeded max_frame_step");
    }
    if (rep.penetration_frames > 0) {
        rep.status = "failed";
        rep.findings.push_back(std::to_string(rep.penetration_frames) +
                               " frame(s) exceeded max_penetration (peak " +
                               std::to_string(rep.max_penetration_depth) + " on " +
                               rep.worst_penetration_object + ")");
    }
    if (rep.dynamic_penetration_status == "failed") {
        rep.status = "failed";
        rep.findings.push_back("dynamic body penetration check failed");
    }
    return rep;
}

std::string FrameShadowReport::to_json(bool pretty) const {
    core::JsonMutDoc doc;
    auto* d = doc.get();
    auto* root = yyjson_mut_obj(d);
    yyjson_mut_doc_set_root(d, root);
    yyjson_mut_obj_add_strcpy(d, root, "status", status.c_str());
    yyjson_mut_obj_add_strcpy(d, root, "evidence", evidence.c_str());
    yyjson_mut_obj_add_int(d, root, "grounded_frames", grounded_frames);
    yyjson_mut_obj_add_int(d, root, "airborne_frames", airborne_frames);
    yyjson_mut_obj_add_int(d, root, "covered_frames", covered_frames);
    yyjson_mut_obj_add_int(d, root, "missing_receiver_frames", missing_receiver_frames);
    yyjson_mut_obj_add_int(d, root, "overlap_frames", overlap_frames);
    yyjson_mut_obj_add_int(d, root, "bleed_frames", bleed_frames);
    yyjson_mut_obj_add_real(d, root, "coverage_ratio", coverage_ratio);
    auto* rmap = yyjson_mut_obj_add_obj(d, root, "receivers_hit");
    for (const auto& [name, count] : receivers_hit) {
        yyjson_mut_obj_add_int(d, rmap, name.c_str(), count);
    }
    write_defect_spans(d, root, "defect_spans", defect_spans);
    auto* farr = yyjson_mut_obj_add_arr(d, root, "findings");
    for (const auto& f : findings) yyjson_mut_arr_add_strcpy(d, farr, f.c_str());
    return doc.dump(pretty ? YYJSON_WRITE_PRETTY : 0);
}

FrameShadowReport inspect_frame_shadows(
    const std::vector<extract::SceneObject>& scene,
    const std::vector<TraceRow>& rows,
    const FrameShadowOptions& opts) {
    if (rows.empty()) throw std::invalid_argument("frame shadow inspection requires non-empty trace");

    std::vector<IndexedObjectUpward> phys_floors;
    std::vector<IndexedObjectUpward> shadow_meshes;

    auto index_obj = [](const extract::SceneObject& obj) -> IndexedObjectUpward {
        const auto& pos = obj.packed.positions;
        std::vector<core::ShadowTri3> tris;
        tris.reserve(pos.size() / 9);
        for (std::size_t i = 0; i + 8 < pos.size(); i += 9) {
            tris.push_back({
                core::Vec3d{pos[i + 0], pos[i + 1], pos[i + 2]},
                core::Vec3d{pos[i + 3], pos[i + 4], pos[i + 5]},
                core::Vec3d{pos[i + 6], pos[i + 7], pos[i + 8]},
            });
        }
        return IndexedObjectUpward{
            &obj,
            core::index_upward_triangles(tris),
            obj.packed.bbox_min.y,
            obj.packed.bbox_max.y,
        };
    };

    for (const auto& obj : scene) {
        if (obj.packed.empty()) continue;
        if (obj.has_group("Phys_Floors")) {
            auto idx = index_obj(obj);
            if (!idx.idx.up_tris.empty()) phys_floors.push_back(std::move(idx));
        }
        if (obj.visible && obj.has_group("Shadow")) {
            auto idx = index_obj(obj);
            if (!idx.idx.up_tris.empty()) shadow_meshes.push_back(std::move(idx));
        }
    }

    FrameShadowReport rep;
    std::vector<double> ys;
    ys.reserve(8);

    for (const auto& r : rows) {
        if (!std::isfinite(r.pos.x) || !std::isfinite(r.pos.y) || !std::isfinite(r.pos.z)) continue;
        const double max_y = r.pos.y - opts.ball_radius + 0.65;
        const double min_y = r.pos.y - opts.ball_radius - 0.65;

        double best_phys_y = -1e30;
        const std::string* phys_name = nullptr;
        for (const auto& pf : phys_floors) {
            if (r.pos.x < pf.obj->packed.bbox_min.x - 1e-3 || r.pos.x > pf.obj->packed.bbox_max.x + 1e-3 ||
                r.pos.z < pf.obj->packed.bbox_min.z - 1e-3 || r.pos.z > pf.obj->packed.bbox_max.z + 1e-3 ||
                pf.ymin > max_y + 0.1 || pf.ymax < min_y - 0.1) {
                continue;
            }
            collect_heights_at(pf.idx, r.pos.x, r.pos.z, ys);
            for (double y : ys) {
                if (y <= max_y && y >= min_y && y > best_phys_y) {
                    best_phys_y = y;
                    phys_name = &pf.obj->name;
                }
            }
        }
        if (!phys_name) {
            ++rep.airborne_frames;
            continue;
        }

        ++rep.grounded_frames;
        const IndexedObjectUpward* matched_shadow = nullptr;
        bool has_overlap = false;
        bool has_bleed = false;
        std::string bleed_obj;

        for (const auto& sm : shadow_meshes) {
            if (r.pos.x < sm.obj->packed.bbox_min.x - 1e-3 || r.pos.x > sm.obj->packed.bbox_max.x + 1e-3 ||
                r.pos.z < sm.obj->packed.bbox_min.z - 1e-3 || r.pos.z > sm.obj->packed.bbox_max.z + 1e-3) {
                continue;
            }
            collect_heights_at(sm.idx, r.pos.x, r.pos.z, ys);
            if (ys.empty()) continue;

            bool matches_this = false;
            bool upper_in_same = false;
            for (double sy : ys) {
                if (std::abs(sy - best_phys_y) <= opts.receiver_height_tol) {
                    matches_this = true;
                } else if (sy > best_phys_y + opts.vertical_gap) {
                    upper_in_same = true;
                }
            }
            if (matches_this) {
                matched_shadow = &sm;
                if (upper_in_same) has_overlap = true;
            } else if (upper_in_same && sm.ymin <= best_phys_y + opts.ball_height) {
                has_bleed = true;
                bleed_obj = sm.obj->name;
            }
        }

        if (!matched_shadow) {
            ++rep.missing_receiver_frames;
            push_defect_frame(rep.defect_spans, "missing_receiver", r.frame, *phys_name, 0.0);
        } else {
            ++rep.receivers_hit[matched_shadow->obj->name];
            if (has_overlap) {
                ++rep.overlap_frames;
                push_defect_frame(rep.defect_spans, "intra_overlap", r.frame, matched_shadow->obj->name, 0.0);
            } else if (has_bleed) {
                ++rep.bleed_frames;
                push_defect_frame(rep.defect_spans, "cross_bleed", r.frame, bleed_obj, 0.0);
            } else {
                ++rep.covered_frames;
            }
        }
    }

    if (rep.grounded_frames > 0) {
        rep.coverage_ratio = static_cast<double>(rep.covered_frames) / static_cast<double>(rep.grounded_frames);
    } else {
        rep.coverage_ratio = 1.0;
    }

    if (rep.missing_receiver_frames > 0) {
        rep.status = "failed";
        rep.findings.push_back(std::to_string(rep.missing_receiver_frames) +
                               " grounded frame(s) lacked a visible Shadow receiver");
    }
    if (rep.overlap_frames > 0) {
        rep.status = "failed";
        rep.findings.push_back(std::to_string(rep.overlap_frames) +
                               " grounded frame(s) hit a Shadow mesh with intra-mesh vertical overlap");
    }
    if (rep.bleed_frames > 0) {
        rep.status = "failed";
        rep.findings.push_back(std::to_string(rep.bleed_frames) +
                               " grounded frame(s) exposed to upward cross-mesh shadow bleed");
    }
    return rep;
}

std::string BranchCoverageReport::to_json(bool pretty) const {
    core::JsonMutDoc doc;
    auto* d = doc.get();
    auto* root = yyjson_mut_obj(d);
    yyjson_mut_doc_set_root(d, root);
    yyjson_mut_obj_add_strcpy(d, root, "status", status.c_str());
    yyjson_mut_obj_add_strcpy(d, root, "original_client_alignment", original_client_alignment.c_str());
    yyjson_mut_obj_add_int(d, root, "branches_total", branches_total);
    yyjson_mut_obj_add_int(d, root, "branches_covered", branches_covered);
    yyjson_mut_obj_add_bool(d, root, "all_covered", all_covered);
    yyjson_mut_obj_add_bool(d, root, "physics_passed", physics_passed);
    yyjson_mut_obj_add_bool(d, root, "shadows_passed", shadows_passed);

    auto* unc = yyjson_mut_obj_add_arr(d, root, "uncovered_branches");
    for (const auto& u : uncovered_branches) yyjson_mut_arr_add_strcpy(d, unc, u.c_str());

    auto* parr = yyjson_mut_obj_add_arr(d, root, "proofs");
    for (const auto& p : proofs) {
        auto* o = yyjson_mut_arr_add_obj(d, parr);
        yyjson_mut_obj_add_strcpy(d, o, "branch_id", p.branch_id.c_str());
        yyjson_mut_obj_add_bool(d, o, "covered", p.covered);
        if (!p.trace_id.empty()) yyjson_mut_obj_add_strcpy(d, o, "trace_id", p.trace_id.c_str());
        if (!p.runtime.empty()) yyjson_mut_obj_add_strcpy(d, o, "runtime", p.runtime.c_str());
        auto* wf = yyjson_mut_obj_add_arr(d, o, "waypoint_frames");
        for (int f : p.waypoint_frames) yyjson_mut_arr_add_int(d, wf, f);
    }

    auto* tarr = yyjson_mut_obj_add_arr(d, root, "traces");
    for (const auto& t : traces) {
        auto* o = yyjson_mut_arr_add_obj(d, tarr);
        yyjson_mut_obj_add_strcpy(d, o, "id", t.id.c_str());
        yyjson_mut_obj_add_strcpy(d, o, "runtime", t.runtime.c_str());
        yyjson_mut_obj_add_int(d, o, "frames", t.frames);
        yyjson_mut_obj_add_bool(d, o, "finished", t.finished);
        yyjson_mut_obj_add_int(d, o, "falls", t.falls);
        auto pdoc = core::JsonDoc::parse(t.physics.to_json(false));
        yyjson_mut_obj_add_val(d, o, "physics", yyjson_val_mut_copy(d, pdoc.root()));
        auto sdoc = core::JsonDoc::parse(t.shadows.to_json(false));
        yyjson_mut_obj_add_val(d, o, "shadows", yyjson_val_mut_copy(d, sdoc.root()));
    }

    auto* farr = yyjson_mut_obj_add_arr(d, root, "findings");
    for (const auto& f : findings) yyjson_mut_arr_add_strcpy(d, farr, f.c_str());
    return doc.dump(pretty ? YYJSON_WRITE_PRETTY : 0);
}

BranchCoverageReport verify_branch_coverage(
    const std::vector<extract::SceneObject>& scene,
    const std::vector<TopologyBranchSpec>& branches,
    const std::vector<BranchTraceInput>& traces,
    const BranchCoverageOptions& opts) {
    BranchCoverageReport rep;
    rep.branches_total = static_cast<int>(branches.size());

    for (const auto& t : traces) {
        TraceAcceptanceSummary ts;
        ts.id = t.id;
        ts.runtime = t.runtime;
        ts.frames = static_cast<int>(t.rows.size());
        ts.finished = t.finished;
        ts.falls = t.falls;

        auto popts = opts.physics_opts;
        if (t.motion_csv.has_value()) popts.motion_csv = t.motion_csv;
        ts.physics = inspect_frame_physics(scene, t.rows, popts);
        ts.shadows = inspect_frame_shadows(scene, t.rows, opts.shadow_opts);
        if (ts.physics.status != "passed") rep.physics_passed = false;
        if (ts.shadows.status != "passed") rep.shadows_passed = false;
        rep.traces.push_back(std::move(ts));
    }

    auto match_branch = [&](const TopologyBranchSpec& br, const BranchTraceInput& tr,
                            std::vector<int>& out_frames) -> bool {
        if (tr.falls > 0 || (opts.require_finish && !tr.finished) || br.waypoints.empty()) {
            return false;
        }
        out_frames.clear();
        const double xz_tol = std::max(2.0, br.radius);
        const double y_tol = std::max(2.5, br.radius);
        std::size_t wi = 0;
        for (const auto& r : tr.rows) {
            if (wi >= br.waypoints.size()) break;
            if (br.required_ball.has_value() && normalize_ball(r.object_name) != *br.required_ball) {
                continue;
            }
            const auto& wp = br.waypoints[wi];
            const double dxz = std::hypot(r.pos.x - wp.x, r.pos.z - wp.z);
            const double dy_floor = std::abs(r.pos.y - (wp.y + opts.ball_radius));
            const double dy_raw = std::abs(r.pos.y - wp.y);
            if (dxz <= xz_tol && std::min(dy_floor, dy_raw) <= y_tol) {
                out_frames.push_back(r.frame);
                ++wi;
            }
        }
        return wi == br.waypoints.size();
    };

    bool all_native = !branches.empty();
    for (const auto& br : branches) {
        BranchProof pr;
        pr.branch_id = br.id;
        for (std::size_t ti = 0; ti < traces.size(); ++ti) {
            if (rep.traces[ti].physics.status != "passed" || rep.traces[ti].shadows.status != "passed") {
                continue;
            }
            std::vector<int> wf;
            if (match_branch(br, traces[ti], wf)) {
                pr.covered = true;
                pr.trace_id = traces[ti].id;
                pr.runtime = traces[ti].runtime;
                pr.waypoint_frames = std::move(wf);
                if (traces[ti].runtime == "native_client") break;
            }
        }
        if (pr.covered) {
            ++rep.branches_covered;
            if (pr.runtime != "native_client") all_native = false;
        } else {
            rep.uncovered_branches.push_back(br.id);
            all_native = false;
        }
        rep.proofs.push_back(std::move(pr));
    }

    rep.all_covered = rep.uncovered_branches.empty();
    rep.original_client_alignment = all_native ? "native_covered" : "unverified";

    if (!rep.all_covered) {
        rep.status = "failed";
        rep.findings.push_back(std::to_string(rep.uncovered_branches.size()) + " branch(es) uncovered");
    }
    if (!rep.physics_passed) {
        rep.status = "failed";
        rep.findings.push_back("frame-by-frame physics acceptance failed on one or more traces");
    }
    if (!rep.shadows_passed) {
        rep.status = "failed";
        rep.findings.push_back("frame-by-frame shadow acceptance failed on one or more traces");
    }
    return rep;
}

std::string AcceptanceSuiteReport::to_json(bool pretty) const {
    core::JsonMutDoc doc;
    auto* d = doc.get();
    auto* root = yyjson_mut_obj(d);
    yyjson_mut_doc_set_root(d, root);
    yyjson_mut_obj_add_strcpy(d, root, "status", status.c_str());
    yyjson_mut_obj_add_strcpy(d, root, "source", source.c_str());
    yyjson_mut_obj_add_strcpy(d, root, "original_client_alignment", original_client_alignment.c_str());

    auto sg = core::JsonDoc::parse(shadow_geometry.to_json(false));
    yyjson_mut_obj_add_val(d, root, "shadow_geometry", yyjson_val_mut_copy(d, sg.root()));

    auto tp = core::JsonDoc::parse(topology.to_json(false));
    yyjson_mut_obj_add_val(d, root, "topology", yyjson_val_mut_copy(d, tp.root()));

    if (playtest.has_value()) {
        auto pt = core::JsonDoc::parse(playtest->to_json(false));
        yyjson_mut_obj_add_val(d, root, "playtest", yyjson_val_mut_copy(d, pt.root()));
    }
    if (branch_coverage.has_value()) {
        auto bc = core::JsonDoc::parse(branch_coverage->to_json(false));
        yyjson_mut_obj_add_val(d, root, "branch_coverage", yyjson_val_mut_copy(d, bc.root()));
    }
    if (revisit_occlusion.has_value()) {
        auto ro = core::JsonDoc::parse(revisit_occlusion->to_json(false));
        yyjson_mut_obj_add_val(d, root, "revisit_occlusion", yyjson_val_mut_copy(d, ro.root()));
    }

    auto* farr = yyjson_mut_obj_add_arr(d, root, "findings");
    for (const auto& f : findings) yyjson_mut_arr_add_strcpy(d, farr, f.c_str());
    return doc.dump(pretty ? YYJSON_WRITE_PRETTY : 0);
}

std::string AcceptanceSuiteReport::to_text_summary() const {
    std::ostringstream os;
    os << "Acceptance [" << status << "] " << source
       << " (client_alignment=" << original_client_alignment << ")\n";
    os << "  [shadow_geometry] " << shadow_geometry.status
       << " (objects=" << shadow_geometry.shadow_objects
       << ", findings=" << shadow_geometry.findings.size() << ")\n";
    os << "  [topology] " << topology.status
       << " (nodes=" << topology.nodes
       << ", max_layers=" << topology.max_layers
       << ", traps=" << topology.traps.size()
       << ", drops=" << topology.drop_shortcuts.size() << ")\n";
    if (playtest.has_value()) {
        os << "  [playtest] " << playtest->status
           << " (seconds=" << playtest->observed_seconds
           << ", mean_intensity=" << playtest->mean_intensity
           << ", motif_rep=" << playtest->repetition.motif_repetition_ratio << ")\n";
    }
    if (branch_coverage.has_value()) {
        os << "  [branch_coverage] " << branch_coverage->status
           << " (branches=" << branch_coverage->branches_covered
           << "/" << branch_coverage->branches_total
           << ", traces=" << branch_coverage->traces.size()
           << ", physics=" << (branch_coverage->physics_passed ? "passed" : "failed")
           << ", shadows=" << (branch_coverage->shadows_passed ? "passed" : "failed") << ")\n";
    }
    if (revisit_occlusion.has_value()) {
        os << "  [revisit_occlusion] " << revisit_occlusion->status
           << " (visits=" << revisit_occlusion->visits_checked
           << ", occluded=" << revisit_occlusion->occluded_visits << ")\n";
    }
    for (const auto& f : findings) os << "  finding: " << f << "\n";
    return os.str();
}

AcceptanceSuiteReport run_acceptance_suite(
    const std::filesystem::path& level_or_project,
    const AcceptanceSuiteOptions& opts) {
    AcceptanceSuiteReport rep;
    rep.source = level_or_project.string();

    const bool is_dir = std::filesystem::is_directory(level_or_project);
    const auto scene = extract::load_scene(level_or_project, opts.nmo, true);

    // 1. Static shadow geometry acceptance.
    rep.shadow_geometry = verify_shadow_geometry(scene);

    // 2. 3D topology, softlocks, branch reachability, and drop shortcuts.
    TopologyOptions topts;
    topts.cell_size = opts.cell_size;
    topts.start_ball = opts.start_ball;
    topts.branches = opts.branches;
    if (opts.game.has_value() && !is_dir) {
        try {
            topts.parts = autoplay::ground_parts(level_or_project, *opts.game, opts.nmo, {}, true);
            topts.fans = autoplay::fan_fields(level_or_project, *opts.game, opts.nmo);
        } catch (...) {
        }
    }
    rep.topology = analyze_topology(scene, topts);

    // 3. Gather traces (supplied and/or generated via live autoplay solve).
    std::vector<BranchTraceInput> traces = opts.traces;
    if (opts.run_play) {
        if (!opts.game.has_value()) {
            throw std::invalid_argument("run_acceptance_suite with run_play requires --game");
        }
        const auto work = opts.out_dir
                              ? (*opts.out_dir / "playtest_solve")
                              : (std::filesystem::temp_directory_path() / "btk-acceptance-solve");
        std::filesystem::create_directories(work);

        std::filesystem::path level_nmo = level_or_project;
        if (is_dir) {
            level_nmo = work / "_packed_level.nmo";
            extract::ReleasePackOptions popts;
            popts.check = false;
            extract::pack_release(level_or_project, level_nmo, opts.nmo, popts);
        }

        autoplay::SolverConfig scfg;
        scfg.nmo = opts.nmo;
        scfg.game = *opts.game;
        scfg.level_nmo = level_nmo;
        scfg.work = work / "solver";
        std::filesystem::create_directories(scfg.work);
        scfg.workers = std::max(1, opts.workers);
        autoplay::Solver solver(scfg);

        autoplay::SolveOptions sopts;
        sopts.first = opts.sector;
        sopts.tries = opts.tries;
        if (opts.quick) {
            sopts.shorten = false;
            sopts.sure = false;
            sopts.race = false;
        }
        const auto sol = solver.solve(sopts);
        if (!sol.finished) {
            rep.findings.push_back("integrated autoplay playtest failed to finish");
            rep.status = "failed";
        } else {
            const auto phys_log = work / "playtest_physics.csv";
            const auto trace_csv = work / "playtest_trace.csv";
            std::vector<runtime::State> states;
            (void)replay_movie(scfg, sol, solver.start_ball(), phys_log, states);
            const int first_f = states.empty() ? 1 : states.front().frame;
            extract_ball_trace_csv(phys_log, trace_csv, first_f);
            BranchTraceInput bt;
            bt.id = "autoplay_solve";
            bt.runtime = "libnmo";
            bt.rows = read_trace_csv(trace_csv);
            bt.finished = sol.finished;
            bt.falls = 0;
            bt.map_sha256 = core::sha256_file(level_nmo);
            bt.motion_csv = phys_log;
            traces.push_back(std::move(bt));
        }
    }

    // 4. Difficulty/repetition profile, full branch coverage, frame-by-frame physics & shadows, revisit occlusion.
    if (!traces.empty()) {
        rep.playtest = analyze_playtest_profile(scene, traces.front().rows);

        BranchCoverageOptions bopts;
        rep.branch_coverage = verify_branch_coverage(scene, opts.branches, traces, bopts);
        rep.original_client_alignment = rep.branch_coverage->original_client_alignment;

        if (!opts.areas.empty()) {
            CameraOcclusion4WayOptions cam_opts;
            cam_opts.strict = opts.strict;
            rep.revisit_occlusion = analyze_revisit_occlusion(scene, traces.front().rows, opts.areas, cam_opts);
        }
    } else if (!opts.branches.empty()) {
        BranchCoverageOptions bopts;
        rep.branch_coverage = verify_branch_coverage(scene, opts.branches, {}, bopts);
    }

    // Aggregate status.
    if (rep.shadow_geometry.status == "failed") {
        rep.status = "failed";
        rep.findings.push_back("static shadow geometry check failed");
    }
    if (rep.topology.status == "failed") {
        rep.status = "failed";
        for (const auto& f : rep.topology.findings) rep.findings.push_back("topology: " + f);
    }
    if (rep.branch_coverage && rep.branch_coverage->status == "failed") {
        rep.status = "failed";
        for (const auto& f : rep.branch_coverage->findings) rep.findings.push_back("coverage: " + f);
    }
    if (rep.revisit_occlusion && rep.revisit_occlusion->status == "failed") {
        rep.status = "failed";
        rep.findings.push_back("per-visit 4-way camera occlusion found blind spots");
    }

    if (rep.status != "failed") {
        if (rep.playtest && rep.playtest->status == "review") {
            rep.status = "review";
            for (const auto& f : rep.playtest->findings) rep.findings.push_back("playtest: " + f);
        }
        if (rep.revisit_occlusion && rep.revisit_occlusion->status == "review") {
            rep.status = "review";
            rep.findings.push_back("per-visit camera occlusion needs review");
        }
        if (rep.topology.status == "review") {
            rep.status = "review";
        }
    }

    if (opts.out_dir.has_value()) {
        std::filesystem::create_directories(*opts.out_dir);
        rep.report_path = *opts.out_dir / "acceptance.json";
        core::write_text_atomic(rep.report_path, rep.to_json(true) + "\n");
    }
    return rep;
}

} // namespace btk::verify
