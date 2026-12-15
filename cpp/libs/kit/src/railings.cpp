#include "btk/kit/railings.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <optional>
#include <stdexcept>

namespace btk::kit {

namespace {

btk::core::Vec3d unit_vec(btk::core::Vec3d a) noexcept {
    const double n = btk::core::v_len(a);
    return (n > 0.0) ? btk::core::v_scale(a, 1.0 / n) : a;
}

} // namespace

std::vector<btk::core::Vec3d> railing_centre_line(const std::vector<btk::core::Vec3d>& path) {
    if (path.empty()) return {};
    std::vector<btk::core::Vec3d> corners;
    corners.reserve(path.size() + 2);
    corners.push_back({path.front().x, path.front().y - kRailingFoot, path.front().z});
    for (const auto& p : path) corners.push_back({p.x, p.y + kRailingTop, p.z});
    corners.push_back({path.back().x, path.back().y - kRailingFoot, path.back().z});

    std::vector<btk::core::Vec3d> line;
    line.push_back(corners.front());
    for (std::size_t i = 0; i + 2 < corners.size(); ++i) {
        const auto a = corners[i];
        const auto b = corners[i + 1];
        const auto c = corners[i + 2];
        const auto ab = btk::core::v_sub(a, b);
        const auto cb = btk::core::v_sub(c, b);
        const double la = btk::core::v_len(ab);
        const double lc = btk::core::v_len(cb);
        if (la <= 1e-9 || lc <= 1e-9) continue;
        const auto u = unit_vec(ab);
        const auto v = unit_vec(cb);
        const double angle = std::acos(std::clamp(btk::core::v_dot(u, v), -1.0, 1.0));
        if (angle <= 1e-6) {
            throw std::invalid_argument("railing path cannot reverse 180 degrees onto itself");
        }
        if (angle > std::numbers::pi - 1e-6) {
            line.push_back(b);
            continue;
        }
        const double max_back = 0.49 * std::min(la, lc);
        const double back = std::min(kRailingBend / std::tan(angle / 2.0), max_back);
        const double eff_bend = back * std::tan(angle / 2.0);
        const auto start = btk::core::v_add(b, btk::core::v_scale(u, back));
        const auto end = btk::core::v_add(b, btk::core::v_scale(v, back));
        const auto middle = btk::core::v_add(
            b, btk::core::v_scale(unit_vec(btk::core::v_add(u, v)), eff_bend / std::sin(angle / 2.0)));
        const double turn = std::numbers::pi - angle;
        if (std::abs(std::sin(turn)) <= 1e-9) {
            line.push_back(b);
            continue;
        }
        const int steps = std::max(1, static_cast<int>(std::llround(kRailingBendSteps * turn / (std::numbers::pi / 2.0))));
        const auto r0 = btk::core::v_sub(start, middle);
        const auto r1 = btk::core::v_sub(end, middle);
        const double sin_turn = std::sin(turn);
        for (int k = 0; k <= steps; ++k) {
            const double t = static_cast<double>(k) / static_cast<double>(steps);
            const double w0 = std::sin((1.0 - t) * turn) / sin_turn;
            const double w1 = std::sin(t * turn) / sin_turn;
            line.push_back(btk::core::v_add(
                btk::core::v_add(middle, btk::core::v_scale(r0, w0)),
                btk::core::v_scale(r1, w1)));
        }
    }
    line.push_back(corners.back());
    return line;
}

void add_railing(btk::core::MeshBuilder& mesh, const std::vector<btk::core::Vec3d>& path) {
    const auto line = railing_centre_line(path);
    if (line.size() < 2) return;
    using RingPt = std::pair<btk::core::Vec3d, btk::core::Vec3d>;
    std::vector<std::array<RingPt, kRailingSides>> rings;
    rings.reserve(line.size());
    std::optional<btk::core::Vec3d> normal;

    for (std::size_t k = 0; k < line.size(); ++k) {
        const auto ahead = btk::core::v_sub(
            line[std::min(k + 1, line.size() - 1)],
            line[k > 0 ? k - 1 : 0]);
        const auto t = unit_vec(ahead);
        if (!normal.has_value()) {
            const btk::core::Vec3d seed = (std::abs(t.x) < 0.9)
                ? btk::core::Vec3d{1.0, 0.0, 0.0}
                : btk::core::Vec3d{0.0, 0.0, 1.0};
            normal = unit_vec(btk::core::v_cross(t, seed));
        }
        normal = unit_vec(btk::core::v_add(*normal, btk::core::v_scale(t, -btk::core::v_dot(*normal, t))));
        const auto side = btk::core::v_cross(t, *normal);
        std::array<RingPt, kRailingSides> ring{};
        for (int i = 0; i < kRailingSides; ++i) {
            const double a = 2.0 * std::numbers::pi * static_cast<double>(i) / static_cast<double>(kRailingSides);
            const auto n = btk::core::v_add(
                btk::core::v_scale(*normal, std::cos(a)),
                btk::core::v_scale(side, std::sin(a)));
            ring[static_cast<std::size_t>(i)] = {
                btk::core::v_add(line[k], btk::core::v_scale(n, kRailingRadius)),
                n,
            };
        }
        rings.push_back(ring);
    }

    for (std::size_t s = 0; s + 1 < rings.size(); ++s) {
        const auto& ra = rings[s];
        const auto& rb = rings[s + 1];
        for (int i = 0; i < kRailingSides; ++i) {
            const int j = (i + 1) % kRailingSides;
            const auto& p0 = ra[static_cast<std::size_t>(i)];
            const auto& p1 = ra[static_cast<std::size_t>(j)];
            const auto& p2 = rb[static_cast<std::size_t>(j)];
            const auto& p3 = rb[static_cast<std::size_t>(i)];
            mesh.add_quad(
                "Rail",
                p0.second,
                {p0.first, {0.0, 0.0}, p0.second},
                {p1.first, {0.0, 0.0}, p1.second},
                {p2.first, {0.0, 0.0}, p2.second},
                {p3.first, {0.0, 0.0}, p3.second});
        }
    }
}

} // namespace btk::kit
