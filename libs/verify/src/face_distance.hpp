#pragma once
#include "btk/core/types.hpp"
#include <algorithm>
#include <array>
#include <cmath>
namespace btk::verify::detail {
inline double face_distance(core::Vec3d p, const std::array<core::Vec3d, 3>& f) {
    auto n = v_cross(v_sub(f[1], f[0]), v_sub(f[2], f[0]));
    bool inside = v_len(n) > 1e-10;
    double best = 1e20;
    for (int i = 0; i < 3; ++i) {
        auto e = v_sub(f[(i + 1) % 3], f[i]), r = v_sub(p, f[i]);
        if (v_dot(v_cross(e, r), n) < 0) inside = false;
        auto t = std::clamp(v_dot(r, e) / std::max(1e-18, v_dot(e, e)), 0., 1.);
        best = std::min(best, v_dist(r, v_scale(e, t)));
    }
    return inside ? std::abs(v_dot(v_sub(p, f[0]), v_unit(n))) : best;
}

} // namespace btk::verify::detail
