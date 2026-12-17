#include "btk/kit/architecture.hpp"

#include <array>
#include <cmath>
#include <numbers>
#include <optional>

namespace btk::kit {

void add_bar(
    btk::core::MeshBuilder& mesh,
    btk::core::Vec3d a,
    btk::core::Vec3d b,
    double radius) {
    const auto delta = btk::core::v_sub(b, a);
    const double length = btk::core::v_len(delta);
    if (length < 1e-8) return;
    const auto dir = btk::core::v_scale(delta, 1.0 / length);
    const btk::core::Vec3d ref = (std::abs(dir.y) < 0.9)
        ? btk::core::Vec3d{0.0, 1.0, 0.0}
        : btk::core::Vec3d{1.0, 0.0, 0.0};
    auto u = btk::core::v_cross(dir, ref);
    u = btk::core::v_scale(u, 1.0 / btk::core::v_len(u));
    const auto v = btk::core::v_cross(dir, u);

    std::array<btk::core::Vec3d, 8> normals{};
    std::array<btk::core::Vec3d, 8> r0{};
    std::array<btk::core::Vec3d, 8> r1{};
    for (std::size_t k = 0; k < 8; ++k) {
        const double ang = static_cast<double>(k) * std::numbers::pi / 4.0;
        normals[k] = btk::core::v_add(
            btk::core::v_scale(u, std::cos(ang)),
            btk::core::v_scale(v, std::sin(ang)));
        r0[k] = btk::core::v_add(a, btk::core::v_scale(normals[k], radius));
        r1[k] = btk::core::v_add(b, btk::core::v_scale(normals[k], radius));
    }
    for (std::size_t k = 0; k < 8; ++k) {
        const std::size_t n = (k + 1) % 8;
        mesh.add_quad(
            "Rail",
            normals[k],
            {r0[k], {0.0, 0.0}, normals[k]},
            {r0[n], {1.0, 0.0}, normals[n]},
            {r1[n], {1.0, length / 5.0}, normals[n]},
            {r1[k], {0.0, length / 5.0}, normals[k]});
    }
}

void add_rail_ribs(
    btk::core::MeshBuilder& mesh,
    const std::vector<Ring>& rings,
    double spacing,
    double depth,
    bool keel) {
    double distance = 0.0;
    double next_at = spacing / 2.0;
    std::optional<btk::core::Vec3d> previous;
    for (std::size_t i = 0; i + 1 < rings.size(); ++i) {
        const auto& a = rings[i];
        const auto& b = rings[i + 1];
        const double length = btk::core::v_dist({a.x, a.y, a.z}, {b.x, b.y, b.z});
        while (next_at <= distance + length && length > 1e-12) {
            const double t = (next_at - distance) / length;
            Ring r;
            r.x = a.x + (b.x - a.x) * t;
            r.y = a.y + (b.y - a.y) * t;
            r.z = a.z + (b.z - a.z) * t;
            r.dx = a.dx + (b.dx - a.dx) * t;
            r.dz = a.dz + (b.dz - a.dz) * t;
            r.bank = a.bank + (b.bank - a.bank) * t;
            r.gauge = a.gauge + (b.gauge - a.gauge) * t;
            r.radius = a.radius + (b.radius - a.radius) * t;
            const double norm = std::hypot(r.dx, r.dz);
            if (norm > 1e-12) { r.dx /= norm; r.dz /= norm; }
            const auto [right, up] = r.axes();
            auto pt = [&](double side, double down) {
                return btk::core::v_sub(
                    btk::core::v_add({r.x, r.y, r.z}, btk::core::v_scale(right, side)),
                    btk::core::v_scale(up, down));
            };
            const auto left = pt(-r.gauge / 2.0, 0.45);
            const auto right_end = pt(r.gauge / 2.0, 0.45);
            const auto bottom = pt(0.0, depth);
            add_bar(mesh, left, right_end);
            add_bar(mesh, left, bottom);
            add_bar(mesh, bottom, right_end);
            if (keel && previous.has_value()) {
                add_bar(mesh, *previous, bottom, 0.22);
            }
            previous = bottom;
            next_at += spacing;
        }
        distance += length;
    }
}

} // namespace btk::kit
