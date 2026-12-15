#include "btk/verify/camera_occlusion.hpp"

#include "btk/core/json_util.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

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
    return doc.dump(pretty);
}

} // namespace btk::verify
