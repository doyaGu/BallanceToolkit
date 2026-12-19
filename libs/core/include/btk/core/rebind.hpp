#pragma once
#include "btk/core/types.hpp"
#include <cmath>
#include <stdexcept>
namespace btk::core {
inline Vec3d rebind_point(Vec3d p, const Mat4d& rest, const Mat4d& live) {
    auto a = core::turn_vec(rest, {1, 0, 0}), b = core::turn_vec(rest, {0, 1, 0}),
         c = core::turn_vec(rest, {0, 0, 1});
    auto det = v_dot(a, v_cross(b, c));
    if (std::abs(det) <= 1e-10) throw std::invalid_argument("singular mesh transform");
    auto d = v_sub(p, Vec3d{rest[12], rest[13], rest[14]});
    return core::place_point(live, {v_dot(d, v_cross(b, c)) / det, v_dot(d, v_cross(c, a)) / det,
                                    v_dot(d, v_cross(a, b)) / det});
}
} // namespace btk::core
