#include "scene_deck.hpp"

#include "btk/kit/floors.hpp"
#include "btk/kit/polygons.hpp"
#include <set>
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

// Match the slab tessellator's boundary subdivisions on both wall loops
// and the first strip of each graded approach.
using Boundary = std::vector<std::vector<Vec3d>>;
Boundary plate(core::MeshBuilder& mesh, const Deck& deck, kit::Polygon2D outline, bool standalone) {
    // Mirrored trigonometric vertices can differ by a few ulps. Use the
    // same abscissas for the slab triangulation and the side walls.
    auto holes = deck.openings;
    auto snap = [](kit::Polygon2D& loop) {
        for (auto& p : loop) p.x = std::round(p.x * 1e10) / 1e10;
        kit::validate_polygon(loop);
    };
    snap(outline);
    for (auto& hole : holes) snap(hole);
    const auto tris = kit::tessellate_domain(outline, holes);
    if (tris.size() > 16000) throw std::invalid_argument("deck tessellation exceeds mesh budget");
    auto point = [&](core::Vec2d p) { return Vec3d{p.x, deck.center.y, p.y}; };
    for (const auto& tri : tris) {
        const auto a = point(tri[0]), b = point(tri[1]), c = point(tri[2]);
        panel(mesh, a, b, c, true, deck.max_grade);
        panel(mesh, below(a, deck.depth), below(b, deck.depth), below(c, deck.depth), false, deck.max_grade);
    }
    std::set<double> cuts;
    for (const auto& p : outline) cuts.insert(p.x);
    for (const auto& hole : holes)
        for (const auto& p : hole) cuts.insert(p.x);
    auto boundary = [&](const kit::Polygon2D& loop, bool inner) {
        double area = 0;
        for (std::size_t i = 0; i < loop.size(); ++i)
            area += kit::cross2d({0, 0}, loop[i], loop[(i + 1) % loop.size()]);
        const double sign = ((area > 0) != inner) ? 1 : -1;
        Boundary edges;
        double distance = 0;
        for (std::size_t i = 0; i < loop.size(); ++i) {
            auto a = point(loop[i]), b = point(loop[(i + 1) % loop.size()]);
            auto& edge = edges.emplace_back();
            if (a.x > b.x) std::swap(a, b);
            edge.push_back(a);
            for (auto it = cuts.upper_bound(a.x + 1e-10); it != cuts.end() && *it < b.x - 1e-10; ++it)
                edge.push_back({*it, a.y, std::lerp(a.z, b.z, (*it - a.x) / (b.x - a.x))});
            edge.push_back(b);
            if (loop[i].x > loop[(i + 1) % loop.size()].x) std::reverse(edge.begin(), edge.end());
            if (!inner && !standalone) continue;
            for (std::size_t j = 1; j < edge.size(); ++j) {
                const auto p = edge[j - 1], q = edge[j];
                const auto d = v_sub(q, p);
                const auto u = distance / kit::kFloorRepeat, v = deck.depth / kit::kFloorRepeat;
                distance += v_dist(p, q);
                const auto w = distance / kit::kFloorRepeat;
                mesh.add_quad("Floor_Side", {sign * d.z, 0, -sign * d.x}, {p, {u, 0}, {}}, {q, {w, 0}, {}},
                              {below(q, deck.depth), {w, v}, {}}, {below(p, deck.depth), {u, v}, {}});
            }
        }
        return edges;
    };
    for (const auto& hole : holes) boundary(hole, true);
    return boundary(outline, false);
}
} // namespace

core::MeshBuilder build_deck(const Deck& deck) {
    core::MeshBuilder mesh;
    if (!deck.outline.empty()) {
        plate(mesh, deck, deck.outline, true);
        return mesh;
    }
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
    auto prev = row(0);
    Boundary shared;
    if (!deck.openings.empty()) {
        kit::Polygon2D core;
        for (auto p : prev) core.push_back({p.point.x, p.point.z});
        shared = plate(mesh, deck, core, false);
    } else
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
                if (k == 1 && !shared.empty()) {
                    const auto& edge = shared[i];
                    auto surface = [&](Vec3d p) { return top ? p : below(p, deck.depth); };
                    for (std::size_t m = 1; m < edge.size(); ++m)
                        panel(mesh, surface(edge[m - 1]), surface(edge[m]), at(c), top, deck.max_grade);
                } else {
                    panel(mesh, at(a), at(b), at(c), top, deck.max_grade);
                }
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
