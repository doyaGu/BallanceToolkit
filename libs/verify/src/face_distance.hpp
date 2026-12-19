#pragma once
#include "btk/core/types.hpp"
#include <algorithm>
#include <array>
#include <cmath>
namespace btk::verify::detail {
inline double face_distance(core::Vec3d p, const std::array<core::Vec3d, 3>& f,
                            core::Vec3d* closest = nullptr) {
    auto n = v_cross(v_sub(f[1], f[0]), v_sub(f[2], f[0]));
    bool inside = v_len(n) > 1e-10;
    double best = 1e20;
    for (int i = 0; i < 3; ++i) {
        auto e = v_sub(f[(i + 1) % 3], f[i]), r = v_sub(p, f[i]);
        if (v_dot(v_cross(e, r), n) < 0) inside = false;
        auto t = std::clamp(v_dot(r, e) / std::max(1e-18, v_dot(e, e)), 0., 1.);
        auto distance = v_dist(r, v_scale(e, t));
        if (distance < best) {
            best = distance;
            if (closest) *closest = v_add(f[i], v_scale(e, t));
        }
    }
    if (!inside) return best;
    auto axis = v_unit(n);
    auto signed_distance = v_dot(v_sub(p, f[0]), axis);
    if (closest) *closest = v_sub(p, v_scale(axis, signed_distance));
    return std::abs(signed_distance);
}

} // namespace btk::verify::detail
