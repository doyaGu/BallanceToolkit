#include "scene_deck.hpp"

#include "btk/kit/floors.hpp"
#include "btk/kit/shapes.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace btk::route::detail {
namespace {
using core::Vec3d;
struct Rim {
    Vec3d point;
    double depth, derivative;
    bool wall;
};

Vec3d below(Vec3d p, double depth) { return {p.x, p.y - depth, p.z}; }

core::MeshCorner corner(Vec3d p) { return {p, {p.x / kit::kFloorRepeat, p.z / kit::kFloorRepeat}, {}}; }

void panel(core::MeshBuilder& mesh, Vec3d a, Vec3d b, Vec3d c, bool top, double limit) {
    auto n = v_cross(v_sub(b, a), v_sub(c, a));
    if (std::abs(n.y) < 1e-9 || (top && std::hypot(n.x, n.z) > limit * std::abs(n.y) + 1e-8))
        throw std::invalid_argument("degenerate or steep junction panel; spread "
                                    "ports or reduce height differences");
    mesh.add_triangle(top ? "Floor_Top_Boderless" : "Floor_Side", {0, top ? 1. : -1., 0}, corner(a), corner(b),
                      corner(c));
}
} // namespace

core::MeshBuilder build_deck(const Deck& deck) {
    auto ports = deck.ports;
    const auto center = deck.center;
    auto angle = [&](const DeckPort& p) { return std::atan2(p.outward.z - center.z, p.outward.x - center.x); };
    std::sort(ports.begin(), ports.end(), [&](auto& a, auto& b) { return angle(a) < angle(b); });

    // Each port contributes two open half edges and one wall to the next port.
    // Homothetic sections keep every projected strip disjoint.
    std::vector<Rim> rim;
    kit::Polygon2D outline;
    double steps = 2;
    for (const auto& port : ports) {
        const auto& r = port.outward;
        const double run = ((r.x - center.x) * r.dx + (r.z - center.z) * r.dz) * (1 - deck.core_ratio);
        if (run <= 1e-4) throw std::invalid_argument("junction port faces away from the deck");
        const double derivative = run * port.grade;
        const double curvature = 6 * std::abs(r.y - center.y) + 4 * std::abs(derivative);
        steps = std::max(steps, std::ceil(std::sqrt(curvature / (8 * deck.tolerance))));
        auto points = kit::section_points(r, port.width, kit::flat_section());
        for (std::size_t k = points.size(); k-- > 0;) {
            rim.push_back({points[k], port.depth, derivative, k == 0});
            outline.push_back({points[k].x, points[k].z});
        }
    }
    kit::validate_polygon(outline);
    if (steps > 256 || steps * rim.size() > 12000)
        throw std::invalid_argument("excessive junction subdivision");
    for (std::size_t i = 0; i < rim.size(); ++i)
        if (kit::cross2d({center.x, center.z}, outline[i], outline[(i + 1) % rim.size()]) <= 1e-6)
            throw std::invalid_argument("junction center must see every edge in port order");

    auto row = [&](double t) {
        std::vector<Rim> result;
        const double f = std::lerp(deck.core_ratio, 1., t);
        for (auto edge : rim) {
            auto& p = edge.point;
            p.x = std::lerp(center.x, p.x, f);
            p.z = std::lerp(center.z, p.z, f);
            p.y = std::lerp(center.y, p.y, t * t * (3 - 2 * t)) + edge.derivative * t * t * (t - 1);
            edge.depth = std::lerp(deck.depth, edge.depth, t);
            result.push_back(edge);
        }
        return result;
    };
    core::MeshBuilder mesh;
    auto prev = row(0);
    for (std::size_t i = 0; i < rim.size(); ++i) {
        const auto a = prev[i].point, b = prev[(i + 1) % rim.size()].point;
        panel(mesh, center, a, b, true, deck.max_grade);
        panel(mesh, below(center, deck.depth), below(a, deck.depth), below(b, deck.depth), false,
              deck.max_grade);
    }
    for (int k = 1; k <= steps; ++k) {
        auto next = row(k / steps);
        for (std::size_t i = 0; i < rim.size(); ++i) {
            const auto j = (i + 1) % rim.size();
            const auto a = prev[i], b = prev[j], c = next[j], d = next[i];
            for (bool top : {true, false}) {
                auto at = [&](Rim r) { return top ? r.point : below(r.point, r.depth); };
                panel(mesh, at(a), at(b), at(c), top, deck.max_grade);
                panel(mesh, at(a), at(c), at(d), top, deck.max_grade);
            }
            if (a.wall) {
                const auto delta = v_sub(c.point, d.point);
                const auto u = std::hypot(delta.x, delta.z) / kit::kFloorRepeat;
                mesh.add_quad("Floor_Side", {delta.z, 0, -delta.x}, {d.point, {0, 0}, {}},
                              {c.point, {u, 0}, {}},
                              {below(c.point, c.depth), {u, c.depth / kit::kFloorRepeat}, {}},
                              {below(d.point, d.depth), {0, d.depth / kit::kFloorRepeat}, {}});
            }
        }
        prev = std::move(next);
    }
    return mesh;
}
} // namespace btk::route::detail
