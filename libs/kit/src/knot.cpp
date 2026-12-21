#include "btk/kit/sculpt.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>
#include <numeric>
#include <stdexcept>

namespace btk::kit {
using core::Vec2d;
using core::Vec3d;

void SculptMesh::add_knot(std::string_view material, std::string_view trim, Vec3d center, Vec3d axis,
                          const TorusKnot& k) {
    const int m = k.segments, n = k.sides;
    const double r = std::max(k.width, k.height);
    if (!(k.p >= 1 && k.p <= 32 && k.q >= 1 && k.q <= 32 && std::gcd(k.p, k.q) == 1 && k.twists >= -32 &&
          k.twists <= 32 && m >= 8 * (k.p + k.q + std::abs(k.twists)) && m <= 4096 && n >= 6 && n <= 128 &&
          (m + 1) * (n + 1) <= 60000 && k.repeats >= 1 && k.repeats <= 4096))
        throw std::invalid_argument("knot needs coprime windings and sufficient, bounded sampling");
    if (!(std::isfinite(k.major) && k.major > k.orbit + r && k.orbit > 0 &&
          (k.p == 1 || k.orbit * std::sin(std::numbers::pi / k.p) > r) && k.width > 1e-4 && k.height > 1e-4 &&
          std::isfinite(k.phase) && std::isfinite(v_len(axis)) && v_len(axis) > 1e-6 &&
          std::isfinite(v_len(center))))
        throw std::invalid_argument("invalid knot dimensions, position or axis");
    if (!(k.opening >= 0 && k.opening <= 300 && std::isfinite(k.opening_angle)) ||
        (k.opening && (m % k.p || k.opening < 360. * k.p / m)))
        throw std::invalid_argument("knot opening needs at least one segment and equal sampling per winding");
    axis = v_unit(axis);
    auto x = v_unit(v_cross(axis, std::abs(axis.z) < .9 ? Vec3d{0, 0, 1} : Vec3d{1, 0, 0}));
    auto y = v_cross(axis, x);
    constexpr double tau = 2 * std::numbers::pi;
    auto turn = [](Vec3d a, Vec3d b, double angle) {
        return v_add(v_scale(a, std::cos(angle)), v_scale(b, std::sin(angle)));
    };
    std::vector<Vec3d> spine(m), points(m * n), normals(m * n);
    std::vector<double> distance(m + 1);
    auto id = [=](int i, int j) { return ((i + m) % m) * n + (j + n) % n; };
    for (int i = 0; i < m; ++i) {
        const double t = tau * i / m, angle = k.q * t + std::remainder(k.phase, 360.) * tau / 360.;
        const auto radial = turn(x, y, k.p * t);
        // The torus normal is periodic and perpendicular to the analytic tangent, even at inflections.
        const auto normal = turn(radial, axis, angle);
        spine[i] = v_add(center, v_add(v_scale(radial, k.major), v_scale(normal, k.orbit)));
        auto tangent =
            v_unit(v_add(v_scale(v_cross(axis, radial), k.p * (k.major + k.orbit * std::cos(angle))),
                         v_scale(turn(axis, radial, -angle), k.orbit * k.q)));
        auto a = turn(normal, v_cross(tangent, normal), k.twists * t);
        auto b = v_cross(tangent, a);
        for (int j = 0; j < n; ++j)
            points[id(i, j)] = v_add(spine[i], turn(v_scale(a, k.width), v_scale(b, k.height), tau * j / n));
    }
    for (int i = 0; i < m; ++i) {
        distance[i + 1] = distance[i] + v_len(v_sub(spine[(i + 1) % m], spine[i]));
        for (int j = 0; j < n; ++j) {
            auto dv = v_sub(points[id(i, j + 1)], points[id(i, j - 1)]);
            auto du = v_sub(points[id(i + 1, j)], points[id(i - 1, j)]);
            auto out = v_cross(dv, du);
            if (!(v_dot(out, v_sub(points[id(i, j)], spine[i])) > 0))
                throw std::invalid_argument("folded knot section");
            normals[id(i, j)] = v_unit(out);
        }
    }
    auto uv = [&](int i, int j) { return Vec2d{distance[i] / distance.back() * k.repeats, double(j) / n}; };
    // Snap the cut to section boundaries, including across the periodic UV seam.
    auto cut = [&](int i) {
        double angle = 360. * k.p * (i + .5) / m;
        double delta = std::remainder(angle - std::remainder(k.opening_angle, 360.), 360.);
        return delta >= -.5 * k.opening && delta < .5 * k.opening;
    };
    for (int i = 0; i < m; ++i) {
        if (cut(i)) continue;
        bool start = cut((i + m - 1) % m), end = cut((i + 1) % m);
        for (int j = 0; j < n; ++j) {
            auto face = [&](int a, int b, int c, Vec2d u, Vec2d v, Vec2d w) {
                auto out = v_cross(v_sub(points[b], points[a]), v_sub(points[c], points[a]));
                for (int corner : {a, b, c})
                    if (!(v_dot(out, normals[corner]) > 1e-10))
                        throw std::invalid_argument(
                            "knot face folds over, increase sampling or reduce section");
                add_triangle(j == 0 || j == n / 2 ? trim : material, points[a], points[b], points[c], out,
                             std::array{u, v, w}, std::array{normals[a], normals[b], normals[c]});
            };
            int a = id(i, j), b = id(i, j + 1), c = id(i + 1, j + 1), d = id(i + 1, j);
            face(a, b, c, uv(i, j), uv(i, j + 1), uv(i + 1, j + 1));
            face(a, c, d, uv(i, j), uv(i + 1, j + 1), uv(i + 1, j));
            auto cap = [&](int row, int left, int right) {
                auto mid = spine[row % m];
                auto normal = v_cross(v_sub(points[left], mid), v_sub(points[right], mid));
                add_triangle(trim, mid, points[left], points[right], normal);
            };
            if (start) cap(i, b, a);
            if (end) cap(i + 1, d, c);
        }
    }
}
} // namespace btk::kit
