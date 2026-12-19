#pragma once
#include "btk/core/types.hpp"
#include <algorithm>
#include <cmath>
namespace btk::verify::detail {
inline bool ray_aabb_hit(btk::core::Vec3d orig, btk::core::Vec3d inv_dir, double t_max,
                         btk::core::Vec3d bmin, btk::core::Vec3d bmax) noexcept {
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

inline bool ray_tri_hit(btk::core::Vec3d orig, btk::core::Vec3d dir, btk::core::Vec3d a, btk::core::Vec3d b,
                        btk::core::Vec3d c, double t_min, double t_max, double& out_t) noexcept {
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

} // namespace btk::verify::detail
