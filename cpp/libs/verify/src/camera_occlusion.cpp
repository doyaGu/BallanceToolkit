#include "btk/verify/camera_occlusion.hpp"

#include "btk/core/json_util.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <set>
#include <tuple>

namespace btk::verify {

namespace {

bool ray_aabb_hit(
    btk::core::Vec3d orig,
    btk::core::Vec3d inv_dir,
    double t_max,
    btk::core::Vec3d bmin,
    btk::core::Vec3d bmax) noexcept {
    double tmin = 0.0;
    double tmax = t_max;
    auto slab = [&](double o, double inv, double mn, double mx) noexcept {
        double t0 = (mn - o) * inv;
        double t1 = (mx - o) * inv;
        if (t0 > t1) std::swap(t0, t1);
        tmin = std::max(tmin, t0);
        tmax = std::min(tmax, t1);
    };
    slab(orig.x, inv_dir.x, bmin.x, bmax.x);
    slab(orig.y, inv_dir.y, bmin.y, bmax.y);
    slab(orig.z, inv_dir.z, bmin.z, bmax.z);
    return tmax >= tmin;
}

bool ray_tri_hit(
    btk::core::Vec3d orig,
    btk::core::Vec3d dir,
    btk::core::Vec3d a,
    btk::core::Vec3d b,
    btk::core::Vec3d c,
    double t_min,
    double t_max,
    double& out_t) noexcept {
    const auto e1 = btk::core::v_sub(b, a);
    const auto e2 = btk::core::v_sub(c, a);
    const auto pvec = btk::core::v_cross(dir, e2);
    const double det = btk::core::v_dot(e1, pvec);
    if (std::abs(det) < 1e-8) return false;
    const double inv_det = 1.0 / det;
    const auto tvec = btk::core::v_sub(orig, a);
    const double u = btk::core::v_dot(tvec, pvec) * inv_det;
    if (u < 0.0 || u > 1.0) return false;
    const auto qvec = btk::core::v_cross(tvec, e1);
    const double v = btk::core::v_dot(dir, qvec) * inv_det;
    if (v < 0.0 || u + v > 1.0) return false;
    const double t = btk::core::v_dot(e2, qvec) * inv_det;
    if (t > t_min && t < t_max) {
        out_t = t;
        return true;
    }
    return false;
}

struct TriRef {
    const std::string* obj_name = nullptr;
    btk::core::Vec3d a{};
    btk::core::Vec3d b{};
    btk::core::Vec3d c{};
    btk::core::Vec3d bmin{};
    btk::core::Vec3d bmax{};
    btk::core::Vec3d centroid{};
};

struct BvhNode {
    btk::core::Vec3d bmin{};
    btk::core::Vec3d bmax{};
    int left = -1;
    int right = -1;
    std::size_t first = 0;
    std::size_t count = 0;
};

int build_bvh(std::vector<TriRef>& tris, std::vector<BvhNode>& nodes, std::size_t first, std::size_t count) {
    const int idx = static_cast<int>(nodes.size());
    nodes.emplace_back();
    btk::core::Vec3d bmin{1e30, 1e30, 1e30};
    btk::core::Vec3d bmax{-1e30, -1e30, -1e30};
    btk::core::Vec3d cmin{1e30, 1e30, 1e30};
    btk::core::Vec3d cmax{-1e30, -1e30, -1e30};
    for (std::size_t i = first; i < first + count; ++i) {
        const auto& t = tris[i];
        bmin.x = std::min(bmin.x, t.bmin.x); bmin.y = std::min(bmin.y, t.bmin.y); bmin.z = std::min(bmin.z, t.bmin.z);
        bmax.x = std::max(bmax.x, t.bmax.x); bmax.y = std::max(bmax.y, t.bmax.y); bmax.z = std::max(bmax.z, t.bmax.z);
        cmin.x = std::min(cmin.x, t.centroid.x); cmin.y = std::min(cmin.y, t.centroid.y); cmin.z = std::min(cmin.z, t.centroid.z);
        cmax.x = std::max(cmax.x, t.centroid.x); cmax.y = std::max(cmax.y, t.centroid.y); cmax.z = std::max(cmax.z, t.centroid.z);
    }
    nodes[static_cast<std::size_t>(idx)].bmin = bmin;
    nodes[static_cast<std::size_t>(idx)].bmax = bmax;
    if (count <= 8) {
        nodes[static_cast<std::size_t>(idx)].first = first;
        nodes[static_cast<std::size_t>(idx)].count = count;
        return idx;
    }
    const double dx = cmax.x - cmin.x, dy = cmax.y - cmin.y, dz = cmax.z - cmin.z;
    int axis = (dx >= dy && dx >= dz) ? 0 : (dy >= dz ? 1 : 2);
    const std::size_t mid = first + count / 2;
    std::nth_element(
        tris.begin() + static_cast<std::ptrdiff_t>(first),
        tris.begin() + static_cast<std::ptrdiff_t>(mid),
        tris.begin() + static_cast<std::ptrdiff_t>(first + count),
        [axis](const TriRef& u, const TriRef& v) {
            if (axis == 0) return u.centroid.x < v.centroid.x;
            if (axis == 1) return u.centroid.y < v.centroid.y;
            return u.centroid.z < v.centroid.z;
        });
    const int left = build_bvh(tris, nodes, first, mid - first);
    const int right = build_bvh(tris, nodes, mid, first + count - mid);
    nodes[static_cast<std::size_t>(idx)].left = left;
    nodes[static_cast<std::size_t>(idx)].right = right;
    return idx;
}

} // namespace

CameraOcclusionReport analyze_camera_occlusion(
    const std::vector<btk::extract::SceneObject>& scene,
    const std::vector<CameraSample>& samples,
    double ball_margin,
    double max_occluded_fraction) {
    CameraOcclusionReport rep;
    rep.total_samples = samples.size();
    if (samples.empty()) return rep;

    std::vector<TriRef> tris;
    for (const auto& obj : scene) {
        if (!obj.visible || obj.packed.empty()) continue;
        if (obj.name.starts_with("Ball_")) continue;
        const auto& pos = obj.packed.positions;
        const std::size_t n_tris = pos.size() / 9;
        tris.reserve(tris.size() + n_tris);
        for (std::size_t ti = 0; ti < n_tris; ++ti) {
            const float* p = pos.data() + ti * 9;
            TriRef r;
            r.obj_name = &obj.name;
            r.a = {p[0], p[1], p[2]};
            r.b = {p[3], p[4], p[5]};
            r.c = {p[6], p[7], p[8]};
            r.bmin = {std::min({r.a.x, r.b.x, r.c.x}), std::min({r.a.y, r.b.y, r.c.y}), std::min({r.a.z, r.b.z, r.c.z})};
            r.bmax = {std::max({r.a.x, r.b.x, r.c.x}), std::max({r.a.y, r.b.y, r.c.y}), std::max({r.a.z, r.b.z, r.c.z})};
            r.centroid = {(r.a.x + r.b.x + r.c.x) / 3.0, (r.a.y + r.b.y + r.c.y) / 3.0, (r.a.z + r.b.z + r.c.z) / 3.0};
            tris.push_back(r);
        }
    }

    std::vector<BvhNode> nodes;
    int root = -1;
    if (!tris.empty()) {
        nodes.reserve(tris.size() / 2 + 16);
        root = build_bvh(tris, nodes, 0, tris.size());
    }

    std::vector<int> stack;
    stack.reserve(64);
    for (std::size_t si = 0; si < samples.size(); ++si) {
        const auto& s = samples[si];
        const auto delta = btk::core::v_sub(s.ball_pos, s.camera_pos);
        const double dist = btk::core::v_len(delta);
        if (dist <= ball_margin + 0.5 || root < 0) continue;
        const auto dir = btk::core::v_scale(delta, 1.0 / dist);
        const btk::core::Vec3d inv_dir{
            std::abs(dir.x) > 1e-12 ? (1.0 / dir.x) : 1e30,
            std::abs(dir.y) > 1e-12 ? (1.0 / dir.y) : 1e30,
            std::abs(dir.z) > 1e-12 ? (1.0 / dir.z) : 1e30,
        };
        const double t_limit = dist - ball_margin;

        double best_t = t_limit;
        const std::string* hit_name = nullptr;

        stack.clear();
        stack.push_back(root);
        while (!stack.empty()) {
            const BvhNode& node = nodes[static_cast<std::size_t>(stack.back())];
            stack.pop_back();
            if (!ray_aabb_hit(s.camera_pos, inv_dir, best_t, node.bmin, node.bmax)) continue;
            if (node.count > 0) {
                for (std::size_t i = node.first; i < node.first + node.count; ++i) {
                    const auto& tr = tris[i];
                    double t = 0.0;
                    if (ray_tri_hit(s.camera_pos, dir, tr.a, tr.b, tr.c, 0.5, best_t, t)) {
                        best_t = t;
                        hit_name = tr.obj_name;
                    }
                }
            } else {
                if (node.left >= 0) stack.push_back(node.left);
                if (node.right >= 0) stack.push_back(node.right);
            }
        }
        if (hit_name != nullptr) {
            ++rep.occluded_samples;
            rep.hits.push_back(OcclusionHit{
                static_cast<int>(si), s.frame, *hit_name, best_t, dist});
        }
    }

    rep.occluded_fraction = static_cast<double>(rep.occluded_samples) / static_cast<double>(rep.total_samples);
    rep.status = (rep.occluded_fraction <= max_occluded_fraction) ? "passed" : "failed";
    return rep;
}

std::string CameraOcclusionReport::to_json(bool pretty) const {
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_strcpy(doc.get(), root, "status", status.c_str());
    yyjson_mut_obj_add_uint(doc.get(), root, "total_samples", total_samples);
    yyjson_mut_obj_add_uint(doc.get(), root, "occluded_samples", occluded_samples);
    yyjson_mut_obj_add_real(doc.get(), root, "occluded_fraction", occluded_fraction);
    yyjson_mut_val* ha = yyjson_mut_arr(doc.get());
    for (const auto& h : hits) {
        yyjson_mut_val* ho = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_int(doc.get(), ho, "sample_index", h.sample_index);
        yyjson_mut_obj_add_int(doc.get(), ho, "frame", h.frame);
        yyjson_mut_obj_add_strcpy(doc.get(), ho, "blocker_object", h.blocker_object.c_str());
        yyjson_mut_obj_add_real(doc.get(), ho, "hit_distance", h.hit_distance);
        yyjson_mut_obj_add_real(doc.get(), ho, "ray_length", h.ray_length);
        yyjson_mut_arr_append(ha, ho);
    }
    yyjson_mut_obj_add_val(doc.get(), root, "hits", ha);
    return doc.dump(pretty ? YYJSON_WRITE_PRETTY : 0);
}

std::vector<TrackCameraSample> extract_camera_samples(
    const std::vector<btk::extract::SceneObject>& scene,
    double sample_step) {
    std::vector<TrackCameraSample> out;
    const double cell = std::max(2.0, sample_step);
    std::set<std::tuple<int64_t, int64_t, int64_t>> seen;

    auto has_any = [](const std::vector<std::string>& groups, std::initializer_list<const char*> targets) {
        for (const auto& g : groups) {
            for (const char* t : targets) {
                if (g == t) return true;
            }
        }
        return false;
    };
    auto is_drivable = [](const std::vector<std::string>& groups) {
        for (const auto& g : groups) {
            if (g == "Shadow" || g.rfind("Sound_RollID_", 0) == 0) return true;
        }
        return false;
    };

    for (const auto& obj : scene) {
        if (has_any(obj.groups, {"PS_Levelstart", "PC_Checkpoints", "PR_Resetpoints", "PE_Levelende"})) {
            const auto key = std::make_tuple(
                static_cast<int64_t>(std::llround(obj.at.x / cell)),
                static_cast<int64_t>(std::llround(obj.at.y / cell)),
                static_cast<int64_t>(std::llround(obj.at.z / cell)));
            if (seen.insert(key).second) {
                out.push_back(TrackCameraSample{obj.at, obj.name, "track", std::nullopt, 0.0});
            }
        }
    }

    bool has_drivable_tags = false;
    for (const auto& obj : scene) {
        if (obj.visible && has_any(obj.groups, {"Phys_Floors", "Phys_FloorRails"}) && is_drivable(obj.groups)) {
            has_drivable_tags = true;
            break;
        }
    }

    for (const auto& obj : scene) {
        if (!obj.visible || obj.packed.empty()) continue;
        const bool is_track = has_any(obj.groups, {"Phys_Floors", "Phys_FloorRails"});
        if (!is_track) continue;
        if (has_drivable_tags && !is_drivable(obj.groups)) continue;
        const auto& pos = obj.packed.positions;
        for (std::size_t t = 0; t + 8 < pos.size(); t += 9) {
            const btk::core::Vec3d a{pos[t], pos[t + 1], pos[t + 2]};
            const btk::core::Vec3d b{pos[t + 3], pos[t + 4], pos[t + 5]};
            const btk::core::Vec3d c{pos[t + 6], pos[t + 7], pos[t + 8]};
            const double ux = b.x - a.x, uy = b.y - a.y, uz = b.z - a.z;
            const double vx = c.x - a.x, vy = c.y - a.y, vz = c.z - a.z;
            const double nx = uy * vz - uz * vy;
            const double ny = uz * vx - ux * vz;
            const double nz = ux * vy - uy * vx;
            const double nlen = std::sqrt(nx * nx + ny * ny + nz * nz);
            if (nlen * 0.5 < 0.35 || (ny / std::max(1e-9, nlen)) <= 0.5) continue;
            const btk::core::Vec3d ctr{(a.x + b.x + c.x) / 3.0, (a.y + b.y + c.y) / 3.0, (a.z + b.z + c.z) / 3.0};
            const auto key = std::make_tuple(
                static_cast<int64_t>(std::llround(ctr.x / cell)),
                static_cast<int64_t>(std::llround(ctr.y / cell)),
                static_cast<int64_t>(std::llround(ctr.z / cell)));
            if (seen.insert(key).second) {
                out.push_back(TrackCameraSample{ctr, obj.name, "track", std::nullopt, 0.0});
            }
        }
    }
    return out;
}

CameraOcclusion4WayReport analyze_camera_occlusion_4way(
    const std::vector<btk::extract::SceneObject>& scene,
    const std::vector<TrackCameraSample>& input_samples,
    const CameraOcclusion4WayOptions& opts) {
    CameraOcclusion4WayReport rep;
    const auto samples = input_samples.empty() ? extract_camera_samples(scene, opts.sample_step) : input_samples;
    rep.samples_tested = samples.size();
    if (samples.empty()) return rep;

    std::vector<TriRef> tris;
    for (const auto& obj : scene) {
        if (!obj.visible || obj.packed.empty()) continue;
        if (obj.name.rfind("SkyLayer", 0) == 0 || obj.name.rfind("DepthTestCube", 0) == 0 ||
            obj.name.rfind("PS_", 0) == 0 || obj.name.rfind("PC_", 0) == 0 ||
            obj.name.rfind("PR_", 0) == 0 || obj.name.rfind("PE_", 0) == 0) {
            continue;
        }
        bool is_ignored_grp = false;
        bool is_track_grp = false;
        for (const auto& g : obj.groups) {
            if (g == "DepthTestCubes" || g == "Phys_FloorStopper") is_ignored_grp = true;
            if (g == "Phys_Floors" || g == "Phys_FloorRails") is_track_grp = true;
        }
        if (is_ignored_grp && !is_track_grp) continue;
        const auto& pos = obj.packed.positions;
        for (std::size_t t = 0; t + 8 < pos.size(); t += 9) {
            const btk::core::Vec3d a{pos[t], pos[t + 1], pos[t + 2]};
            const btk::core::Vec3d b{pos[t + 3], pos[t + 4], pos[t + 5]};
            const btk::core::Vec3d c{pos[t + 6], pos[t + 7], pos[t + 8]};
            TriRef tr;
            tr.obj_name = &obj.name;
            tr.a = a; tr.b = b; tr.c = c;
            tr.bmin = {std::min({a.x, b.x, c.x}), std::min({a.y, b.y, c.y}), std::min({a.z, b.z, c.z})};
            tr.bmax = {std::max({a.x, b.x, c.x}), std::max({a.y, b.y, c.y}), std::max({a.z, b.z, c.z})};
            tr.centroid = {(a.x + b.x + c.x) / 3.0, (a.y + b.y + c.y) / 3.0, (a.z + b.z + c.z) / 3.0};
            tris.push_back(tr);
        }
    }
    if (tris.empty()) return rep;

    std::vector<BvhNode> nodes;
    const int root = build_bvh(tris, nodes, 0, tris.size());
    std::vector<int> stack;
    stack.reserve(64);

    auto cast_ray = [&](btk::core::Vec3d orig, btk::core::Vec3d target, double t_max_margin) -> const std::string* {
        const btk::core::Vec3d delta{target.x - orig.x, target.y - orig.y, target.z - orig.z};
        const double dist = std::sqrt(delta.x * delta.x + delta.y * delta.y + delta.z * delta.z);
        if (dist <= t_max_margin + 0.1) return nullptr;
        const btk::core::Vec3d dir{delta.x / dist, delta.y / dist, delta.z / dist};
        const btk::core::Vec3d inv_dir{
            std::abs(dir.x) > 1e-12 ? (1.0 / dir.x) : 1e30,
            std::abs(dir.y) > 1e-12 ? (1.0 / dir.y) : 1e30,
            std::abs(dir.z) > 1e-12 ? (1.0 / dir.z) : 1e30,
        };
        double best_t = dist - t_max_margin;
        const std::string* hit = nullptr;
        stack.clear();
        stack.push_back(root);
        while (!stack.empty()) {
            const BvhNode& node = nodes[static_cast<std::size_t>(stack.back())];
            stack.pop_back();
            if (!ray_aabb_hit(orig, inv_dir, best_t, node.bmin, node.bmax)) continue;
            if (node.count > 0) {
                for (std::size_t i = node.first; i < node.first + node.count; ++i) {
                    double t = 0.0;
                    if (ray_tri_hit(orig, dir, tris[i].a, tris[i].b, tris[i].c, 0.05, best_t, t)) {
                        best_t = t;
                        hit = tris[i].obj_name;
                    }
                }
            } else {
                if (node.left >= 0) stack.push_back(node.left);
                if (node.right >= 0) stack.push_back(node.right);
            }
        }
        return hit;
    };

    static constexpr std::array<btk::core::Vec3d, 4> kDirOffsets = {{
        {22.0, 35.0, 0.0},
        {0.0, 35.0, 22.0},
        {-22.0, 35.0, 0.0},
        {0.0, 35.0, -22.0},
    }};
    const double ray_r = 2.0 * opts.ball_ray_radius_scale; // 1.4u

    std::vector<uint8_t> clear_masks(samples.size(), 0);
    for (std::size_t si = 0; si < samples.size(); ++si) {
        const auto& s = samples[si];
        const btk::core::Vec3d ball{s.position.x, s.position.y + 2.0, s.position.z};
        int occ_dirs = 0;
        std::string primary_occ;

        for (int di = 0; di < 4; ++di) {
            const btk::core::Vec3d cam{ball.x + kDirOffsets[di].x, ball.y + kDirOffsets[di].y, ball.z + kDirOffsets[di].z};
            // Perpendicular right vector in XZ for 5-ray bundle
            const double hl = std::hypot(kDirOffsets[di].x, kDirOffsets[di].z);
            const btk::core::Vec3d rx{-kDirOffsets[di].z / hl * ray_r, 0.0, kDirOffsets[di].x / hl * ray_r};
            const std::array<btk::core::Vec3d, 5> targets = {{
                ball,
                {ball.x + rx.x, ball.y, ball.z + rx.z},
                {ball.x - rx.x, ball.y, ball.z - rx.z},
                {ball.x, ball.y + ray_r, ball.z},
                {ball.x, ball.y - ray_r, ball.z},
            }};
            int blocked = 0;
            bool center_blocked = false;
            for (int r = 0; r < 5; ++r) {
                if (const std::string* h = cast_ray(cam, targets[r], opts.self_clearance)) {
                    ++blocked;
                    if (r == 0) center_blocked = true;
                    if (primary_occ.empty()) primary_occ = *h;
                }
            }
            const bool dir_occ = (static_cast<double>(blocked) / 5.0 >= opts.occluded_ray_fraction) ||
                                 (center_blocked && blocked >= 2);
            if (dir_occ) ++occ_dirs;
            else clear_masks[si] |= static_cast<uint8_t>(1u << di);
        }

        if (occ_dirs == 4) {
            ++rep.blind_spots;
            ++rep.occluded_samples;
            rep.blind_spot_positions.push_back(s.position);
            rep.all_findings.push_back(CameraHotspot{"blind_spot", s.position, s.label, primary_occ, 1.0});
        } else if (occ_dirs > 0) {
            ++rep.occluded_samples;
            rep.partial_occlusion_positions.push_back(s.position);
            rep.all_findings.push_back(CameraHotspot{
                "partial_occlusion", s.position, s.label, primary_occ, static_cast<double>(occ_dirs) / 4.0});
        }

        // Lookahead check when heading is known and at least one clear direction exists
        if (s.heading.has_value() && clear_masks[si] != 0) {
            const btk::core::Vec3d ahead{
                ball.x + s.heading->x * opts.lookahead_distance,
                ball.y + s.slope * opts.lookahead_distance,
                ball.z + s.heading->y * opts.lookahead_distance};
            bool any_clear_lookahead = false;
            for (int di = 0; di < 4; ++di) {
                if (!(clear_masks[si] & (1u << di))) continue;
                const btk::core::Vec3d cam{ball.x + kDirOffsets[di].x, ball.y + kDirOffsets[di].y, ball.z + kDirOffsets[di].z};
                if (!cast_ray(cam, ahead, opts.self_clearance)) {
                    any_clear_lookahead = true;
                    break;
                }
            }
            if (!any_clear_lookahead) {
                ++rep.lookahead_blocked_samples;
                rep.all_findings.push_back(CameraHotspot{"lookahead_blocked", s.position, s.label, primary_occ, 1.0});
            }
        }
    }

    // Chain continuity: forced switches + exact DP min_switches
    for (std::size_t i = 1; i < samples.size(); ++i) {
        if (samples[i].chain_id != samples[i - 1].chain_id) continue;
        const double d = btk::core::v_dist(samples[i].position, samples[i - 1].position);
        if (d <= opts.max_chain_gap && clear_masks[i - 1] != 0 && clear_masks[i] != 0 &&
            (clear_masks[i - 1] & clear_masks[i]) == 0) {
            ++rep.forced_switches;
            rep.all_findings.push_back(CameraHotspot{"forced_switch", samples[i].position, samples[i].label, "", 1.0});
        }
    }

    std::array<int, 4> dp{0, 0, 0, 0};
    constexpr int kInf = 1000000000;
    for (std::size_t i = 0; i < samples.size(); ++i) {
        if (clear_masks[i] == 0) continue;
        std::array<int, 4> next{kInf, kInf, kInf, kInf};
        for (int d = 0; d < 4; ++d) {
            if (!(clear_masks[i] & (1u << d))) continue;
            for (int pd = 0; pd < 4; ++pd) {
                if (dp[pd] < kInf) next[d] = std::min(next[d], dp[pd] + (d == pd ? 0 : 1));
            }
        }
        dp = next;
    }
    const int best = *std::min_element(dp.begin(), dp.end());
    rep.min_switches = (best < kInf) ? best : 0;

    if (rep.blind_spots > 0 || rep.forced_switches > 0 ||
        (opts.strict && (rep.occluded_samples > 0 || rep.lookahead_blocked_samples > 0))) {
        rep.status = "failed";
    } else if (rep.occluded_samples > 0 || rep.lookahead_blocked_samples > 0) {
        rep.status = "review";
    }
    return rep;
}

std::vector<CameraHotspot> hotspot_points(
    const CameraOcclusion4WayReport& report,
    std::size_t limit,
    double min_separation) {
    auto rank_of = [](const std::string& k) {
        if (k == "blind_spot") return 0;
        if (k == "forced_switch" || k == "lookahead_blocked" || k == "head_on_only") return 1;
        return 2;
    };
    auto sorted = report.all_findings;
    std::stable_sort(sorted.begin(), sorted.end(), [&](const CameraHotspot& a, const CameraHotspot& b) {
        return rank_of(a.kind) < rank_of(b.kind);
    });
    std::vector<CameraHotspot> out;
    for (const auto& h : sorted) {
        if (out.size() >= limit) break;
        bool too_close = false;
        for (const auto& prev : out) {
            if (btk::core::v_dist(h.position, prev.position) < min_separation) {
                too_close = true;
                break;
            }
        }
        if (!too_close) out.push_back(h);
    }
    return out;
}

std::string CameraOcclusion4WayReport::to_json(bool pretty) const {
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_strcpy(doc.get(), root, "status", status.c_str());
    yyjson_mut_obj_add_uint(doc.get(), root, "samples_tested", samples_tested);
    yyjson_mut_obj_add_uint(doc.get(), root, "occluded_samples", occluded_samples);
    yyjson_mut_obj_add_uint(doc.get(), root, "blind_spots", blind_spots);
    yyjson_mut_obj_add_uint(doc.get(), root, "forced_switches", forced_switches);
    yyjson_mut_obj_add_uint(doc.get(), root, "lookahead_blocked_samples", lookahead_blocked_samples);
    yyjson_mut_obj_add_int(doc.get(), root, "min_switches", min_switches);
    return doc.dump(pretty ? YYJSON_WRITE_PRETTY : 0);
}

} // namespace btk::verify
