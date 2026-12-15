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

} // namespace

CameraOcclusionReport analyze_camera_occlusion(
    const std::vector<btk::extract::SceneObject>& scene,
    const std::vector<CameraSample>& samples,
    double ball_margin,
    double max_occluded_fraction) {
    CameraOcclusionReport rep;
    rep.total_samples = samples.size();
    if (samples.empty()) return rep;

    std::vector<const btk::extract::SceneObject*> blockers;
    for (const auto& obj : scene) {
        if (!obj.visible || obj.packed.empty()) continue;
        if (obj.name.starts_with("Ball_")) continue;
        blockers.push_back(&obj);
    }

    for (std::size_t si = 0; si < samples.size(); ++si) {
        const auto& s = samples[si];
        const auto delta = btk::core::v_sub(s.ball_pos, s.camera_pos);
        const double dist = btk::core::v_len(delta);
        if (dist <= ball_margin + 0.5) continue;
        const auto dir = btk::core::v_scale(delta, 1.0 / dist);
        const btk::core::Vec3d inv_dir{
            std::abs(dir.x) > 1e-12 ? (1.0 / dir.x) : 1e30,
            std::abs(dir.y) > 1e-12 ? (1.0 / dir.y) : 1e30,
            std::abs(dir.z) > 1e-12 ? (1.0 / dir.z) : 1e30,
        };
        const double t_limit = dist - ball_margin;

        double best_t = t_limit;
        const std::string* hit_name = nullptr;

        for (const auto* obj : blockers) {
            if (!ray_aabb_hit(s.camera_pos, inv_dir, best_t, obj->packed.bbox_min, obj->packed.bbox_max)) {
                continue;
            }
            const auto& pos = obj->packed.positions;
            const std::size_t n_tris = pos.size() / 9;
            for (std::size_t ti = 0; ti < n_tris; ++ti) {
                const float* p = pos.data() + ti * 9;
                double t = 0.0;
                if (ray_tri_hit(
                        s.camera_pos, dir,
                        {p[0], p[1], p[2]}, {p[3], p[4], p[5]}, {p[6], p[7], p[8]},
                        0.5, best_t, t)) {
                    best_t = t;
                    hit_name = &obj->name;
                }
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
