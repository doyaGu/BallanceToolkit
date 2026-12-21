#include "btk/kit/sculpt.hpp"
#include "btk/kit/shapes.hpp"
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace btk::kit {
using core::Vec2d;
using core::Vec3d;
namespace {
void require(bool valid, const char* message) {
    if (!valid) throw std::invalid_argument(message);
}
} // namespace
void SculptMesh::add_lathe(std::string_view material, Vec3d center, Vec3d axis, const SculptProfile& profile,
                           int sides, int repeats, double crease, const std::vector<std::string>& bands) {
    require(profile.size() >= 2 && profile.size() <= 256 && sides >= 3 && sides <= 256 && repeats > 0 &&
                repeats <= 1024 && crease >= 0 && crease <= 90,
            "invalid lathe resolution or crease");
    require(bands.empty() || bands.size() + 1 == profile.size(), "lathe needs one material per band");
    require(v_len(axis) > 1e-6 && std::isfinite(v_len(axis)), "invalid lathe axis");
    axis = v_unit(axis);
    auto x = v_unit(v_cross(axis, std::abs(axis.z) < .9 ? Vec3d{0, 0, 1} : Vec3d{1, 0, 0}));
    auto z = v_cross(axis, x);
    auto radial = [&](int j) {
        const double t = 2 * std::numbers::pi * (j % sides) / sides;
        return v_add(v_scale(x, std::cos(t)), v_scale(z, std::sin(t)));
    };
    std::vector<double> length{0};
    std::vector<Vec2d> slopes;
    for (size_t i = 0; i < profile.size(); ++i) {
        auto [h, r] = profile[i];
        require(std::isfinite(h) && std::isfinite(r) && r > 1e-4, "invalid lathe radius or height");
        if (!i) continue;
        auto dh = h - profile[i - 1].first, dr = r - profile[i - 1].second;
        auto ds = std::hypot(dh, dr);
        require(dh >= 0 && ds > 1e-4 && (dh > 0 || (i > 1 && i + 1 < profile.size() && slopes.back().x > 0)),
                "invalid or overlapping lathe profile");
        slopes.push_back({dh / ds, -dr / ds});
        length.push_back(length.back() + ds);
    }
    const double threshold = std::cos(crease * std::numbers::pi / 180);
    auto normal = [&](size_t band, size_t row, int j) {
        auto a = slopes[band];
        auto n = [&](Vec2d b) { return v_add(v_scale(radial(j), b.x), v_scale(axis, b.y)); };
        if (row && row < slopes.size()) {
            auto b = slopes[row == band ? row - 1 : row];
            if (a.x * b.x + a.y * b.y >= threshold) return v_unit(v_add(n(a), n(b)));
        }
        return n(a);
    };
    auto point = [&](size_t i, int j) {
        return v_add(center, v_add(v_scale(axis, profile[i].first), v_scale(radial(j), profile[i].second)));
    };
    for (size_t i = 0; i < slopes.size(); ++i) {
        std::string_view mat = bands.empty() ? material : std::string_view(bands[i]);
        for (int j = 0; j < sides; ++j) {
            auto corner = [&](size_t row, int side) {
                return core::MeshCorner{point(row, side),
                                        {double(side) * repeats / sides, length[row] * uv_scale_},
                                        normal(i, row, side)};
            };
            auto tri = [&](auto a, auto b, auto c) {
                add_triangle(mat, a.point, b.point, c.point, *a.normal, std::array{a.uv, b.uv, c.uv},
                             std::array{*a.normal, *b.normal, *c.normal});
            };
            auto a = corner(i, j), b = corner(i, j + 1), c = corner(i + 1, j + 1), d = corner(i + 1, j);
            tri(a, b, c);
            tri(a, c, d);
        }
    }
    for (size_t i : {size_t(0), profile.size() - 1}) {
        auto origin = v_add(center, v_scale(axis, profile[i].first));
        auto uv = [&](Vec3d p) {
            auto v = v_sub(p, origin);
            return Vec2d{v_dot(x, v) * uv_scale_, v_dot(z, v) * uv_scale_};
        };
        for (int j = 0; j < sides; ++j) {
            auto a = point(i, j), b = point(i, j + 1);
            add_triangle(material, origin, a, b, v_scale(axis, i ? 1 : -1),
                         std::array{Vec2d{}, uv(a), uv(b)});
        }
    }
}

void SculptMesh::add_panel(std::string_view material, std::string_view edge, Vec3d center, Vec3d normal,
                           Vec3d right, const Polygon2D& outline, double thickness, double bevel) {
    require(std::isfinite(thickness) && thickness > 1e-4 && bevel >= 0 && 2 * bevel < thickness,
            "panel bevel must leave a positive web");
    require(v_len(normal) > 1e-6 && std::isfinite(v_len(normal)), "invalid panel normal");
    normal = v_unit(normal);
    auto up = v_cross(normal, right);
    require(v_len(up) > 1e-6 && std::isfinite(v_len(up)), "invalid panel right axis");
    up = v_unit(up);
    right = v_cross(up, normal);
    auto outer = validate_polygon(outline);
    double area = 0;
    for (size_t i = 0; i < outer.size(); ++i) {
        auto a = outer[i], b = outer[(i + 1) % outer.size()];
        area += a.x * b.y - b.x * a.y;
    }
    if (area < 0) std::reverse(outer.begin(), outer.end());
    auto inner = bevel > 0 ? inset_outline(outer, bevel) : outer;
    auto point = [&](Vec2d p, double h) {
        return v_add(center, v_add(v_scale(normal, h), v_add(v_scale(right, p.x), v_scale(up, p.y))));
    };
    const double half = thickness * .5, web = half - bevel;
    auto uv = [&](Vec2d p) { return Vec2d{p.x * uv_scale_, p.y * uv_scale_}; };
    for (auto tri : triangulate_polygon(inner)) {
        auto a = inner[tri[0]], b = inner[tri[1]], c = inner[tri[2]];
        for (int dir : {-1, 1}) {
            auto h = dir * half;
            add_triangle(material, point(a, h), point(b, h), point(c, h), v_scale(normal, dir),
                         std::array{uv(a), uv(b), uv(c)});
        }
    }
    // Unroll the web by perimeter and map each bevel at its true slant height.
    double u = 0;
    for (size_t i = 0; i < outer.size(); ++i) {
        auto j = (i + 1) % outer.size();
        auto a = outer[i], b = outer[j];
        auto tangent = v_sub(point(b, 0), point(a, 0));
        require(v_dot(tangent, v_sub(point(inner[j], 0), point(inner[i], 0))) > 1e-8,
                "panel bevel collapses an edge");
        auto outward = v_unit(v_cross(tangent, normal));
        double end = u + v_len(tangent) * uv_scale_, v = web * uv_scale_;
        add_quad(edge, point(a, -web), point(b, -web), point(b, web), point(a, web), outward,
                 std::array<Vec2d, 4>{{{u, -v}, {end, -v}, {end, v}, {u, v}}});
        if (bevel > 0)
            for (int dir : {-1, 1}) {
                auto along = [&](Vec2d p) {
                    return u + uv_scale_ * v_dot(v_sub(point(p, 0), point(a, 0)), v_unit(tangent));
                };
                double w = dir * (v + bevel * std::numbers::sqrt2 * uv_scale_);
                add_quad(edge, point(a, dir * web), point(b, dir * web), point(inner[j], dir * half),
                         point(inner[i], dir * half), v_add(outward, v_scale(normal, dir)),
                         std::array<Vec2d, 4>{
                             {{u, dir * v}, {end, dir * v}, {along(inner[j]), w}, {along(inner[i]), w}}});
            }
        u = end;
    }
}
} // namespace btk::kit
