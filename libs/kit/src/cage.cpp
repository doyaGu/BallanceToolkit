#include "btk/kit/sculpt.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace btk::kit {
using core::Vec2d;
using core::Vec3d;
void SculptMesh::add_cage(std::string_view material, std::string_view rim, Vec3d center, Vec3d axis,
                          const RibCage& c) {
    if (!(c.ribs >= 3 && c.ribs <= 24 && c.bays >= 1 && c.bays <= 12 && c.open >= 0 && c.open < c.ribs &&
          c.lobes >= 1 && c.lobes <= c.ribs && std::abs(c.twist) <= 360 && std::isfinite(c.phase) &&
          c.thickness > 1e-4 && c.length > 1e-3 && std::isfinite(c.length) && std::isfinite(c.radius) &&
          c.radius - std::abs(c.flare) - std::abs(c.wave) - std::max(0., c.waist) > c.thickness &&
          std::isfinite(c.waist) && v_len(axis) > 1e-6 && std::isfinite(v_len(axis)) &&
          std::isfinite(v_len(center))))
        throw std::invalid_argument("invalid cage dimensions, axis or window pattern");
    axis = v_unit(axis);
    auto x = v_unit(v_cross(axis, std::abs(axis.z) < .9 ? Vec3d{0, 0, 1} : Vec3d{1, 0, 0}));
    auto y = v_cross(axis, x);
    constexpr double tau = 2 * std::numbers::pi;
    // Each bay begins with a collar. Subdivide the apertures enough to follow the twist.
    const int step = 1 + std::max(5, int(std::ceil(std::abs(c.twist) / (8 * c.bays))));
    const int rows = c.bays * step + 1, cols = c.ribs * 5;
    auto filled = [&](int i, int j) {
        j = (j + cols) % cols;
        if (i < 0 || i >= rows || (c.open && j >= (c.ribs - c.open) * 5 + 1)) return false;
        return i % step == 0 || j % 5 == 0;
    };
    auto position = [&](int i, int j, bool inside) {
        double t = double(i) / rows, s = 2 * t - 1, a = tau * (j % cols) / cols;
        double r = c.radius + c.flare * s - c.waist * (1 - s * s) + c.wave * std::cos(c.lobes * a);
        if (inside) r -= c.thickness;
        double angle = a + tau * (std::remainder(c.phase, 360.) + c.twist * t) / 360;
        auto dir = v_add(v_scale(x, std::cos(angle)), v_scale(y, std::sin(angle)));
        return v_add(center, v_add(v_scale(axis, s * c.length * .5), v_scale(dir, r)));
    };
    // Retain the parameter-space winding, including along both lips of an open shell.
    auto quad = [&](std::string_view mat, Vec3d a, Vec3d b, Vec3d d, Vec3d e, double u, double v, double w,
                    double h) {
        auto front = v_cross(v_sub(b, a), v_sub(d, a)), back = v_cross(v_sub(d, a), v_sub(e, a));
        if (!(v_dot(front, back) > 0 && v_len(front) > 1e-10 && v_len(back) > 1e-10))
            throw std::invalid_argument("folded cage face, decrease twist or wave");
        add_quad(mat, a, b, d, e, front,
                 std::array{Vec2d{u, v}, Vec2d{u + w, v}, Vec2d{u + w, v + h}, Vec2d{u, v + h}});
    };
    const double du = tau * c.radius / cols / 5, dv = c.length / rows / 5;
    for (int i = 0; i < rows; ++i)
        for (int j = 0; j < cols; ++j) {
            if (!filled(i, j)) continue;
            auto corners = [&](bool inside) {
                return std::array{position(i, j, inside), position(i, j + 1, inside),
                                  position(i + 1, j + 1, inside), position(i + 1, j, inside)};
            };
            auto a = corners(false), b = corners(true);
            quad(material, a[0], a[1], a[2], a[3], j * du, i * dv, du, dv);
            quad(material, b[1], b[0], b[3], b[2], (j + 1) * du, i * dv, -du, dv);
            auto adjacent =
                std::array{filled(i - 1, j), filled(i, j + 1), filled(i + 1, j), filled(i, j - 1)};
            for (int k = 0; k < 4; ++k)
                if (!adjacent[k]) {
                    int l = (k + 1) % 4;
                    quad(rim, a[l], a[k], b[k], b[l], 0, 0, v_len(v_sub(a[l], a[k])) / 5, c.thickness / 5);
                }
        }
}
} // namespace btk::kit
