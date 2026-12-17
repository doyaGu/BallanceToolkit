#include "btk/kit/polygons.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <stdexcept>

namespace btk::kit {

namespace {

using Edge2D = std::pair<btk::core::Vec2d, btk::core::Vec2d>;

std::vector<Edge2D> loop_edges(const Polygon2D& loop) {
    std::vector<Edge2D> out;
    out.reserve(loop.size());
    for (std::size_t i = 0; i < loop.size(); ++i) {
        out.emplace_back(loop[i], loop[(i + 1) % loop.size()]);
    }
    return out;
}

double edge_height(const Edge2D& e, double x) noexcept {
    return e.first.y + (e.second.y - e.first.y) * (x - e.first.x) / (e.second.x - e.first.x);
}

} // namespace

std::vector<Polygon2D> validate_domain_holes(
    const Polygon2D& outline, const std::vector<Polygon2D>& raw_holes) {
    if (raw_holes.size() > 32) {
        throw std::invalid_argument("polygon holes must be a list of at most 32 contours");
    }
    std::vector<Polygon2D> holes;
    holes.reserve(raw_holes.size());
    for (const auto& h : raw_holes) holes.push_back(validate_polygon(h));

    const auto out_edges = loop_edges(outline);
    for (std::size_t i = 0; i < holes.size(); ++i) {
        const auto& hole = holes[i];
        const auto h_edges = loop_edges(hole);
        bool bad = !point_in_polygon(hole[0], outline);
        if (!bad) {
            for (const auto& [a, b] : h_edges) {
                for (const auto& [c, d] : out_edges) {
                    if (segments_intersect(a, b, c, d)) { bad = true; break; }
                }
                if (bad) break;
            }
        }
        if (bad) {
            throw std::invalid_argument("polygon hole must be strictly inside the outline");
        }
        for (std::size_t j = 0; j < i; ++j) {
            const auto& other = holes[j];
            bool overlap = point_in_polygon(hole[0], other) || point_in_polygon(other[0], hole);
            if (!overlap) {
                const auto o_edges = loop_edges(other);
                for (const auto& [a, b] : h_edges) {
                    for (const auto& [c, d] : o_edges) {
                        if (segments_intersect(a, b, c, d)) { overlap = true; break; }
                    }
                    if (overlap) break;
                }
            }
            if (overlap) {
                throw std::invalid_argument("polygon holes must not touch, overlap or nest");
            }
        }
    }
    return holes;
}

bool domain_contains(
    btk::core::Vec2d point,
    const Polygon2D& outline,
    const std::vector<Polygon2D>& holes) noexcept {
    if (!point_in_polygon(point, outline)) return false;
    for (const auto& h : holes) {
        if (point_in_polygon(point, h)) return false;
    }
    return true;
}

std::pair<std::vector<Polygon2D>, std::vector<BorderPatch>> hole_borders(
    const std::vector<Polygon2D>& holes, double width) {
    std::vector<Polygon2D> expanded;
    std::vector<BorderPatch> patches;
    for (const auto& hole : holes) {
        const Polygon2D outer = (width != 0.0) ? inset_outline(hole, -width) : hole;
        expanded.push_back(outer);
        if (width == 0.0) continue;
        const std::size_t n = hole.size();
        for (std::size_t i = 0; i < n; ++i) {
            const auto a = hole[i];
            const auto b = hole[(i + 1) % n];
            const auto c = outer[(i + 1) % n];
            const auto d = outer[i];
            const double len = std::hypot(a.x - b.x, a.y - b.y);
            const std::array<btk::core::Vec2d, 4> pts = {a, b, c, d};
            const std::array<btk::core::Vec2d, 4> uvs = {{
                {0.0, 0.0},
                {0.0, len / 5.0},
                {width / 5.0, len / 5.0},
                {width / 5.0, 0.0},
            }};
            for (const auto& idx : {std::array<std::size_t, 3>{0, 1, 2}, std::array<std::size_t, 3>{0, 2, 3}}) {
                if (std::abs(cross2d(pts[idx[0]], pts[idx[1]], pts[idx[2]])) > 1e-10) {
                    patches.push_back(BorderPatch{
                        {pts[idx[0]], pts[idx[1]], pts[idx[2]]},
                        {uvs[idx[0]], uvs[idx[1]], uvs[idx[2]]},
                    });
                }
            }
        }
    }
    return {std::move(expanded), std::move(patches)};
}

std::vector<std::array<btk::core::Vec2d, 3>> tessellate_domain(
    const Polygon2D& outline, const std::vector<Polygon2D>& holes) {
    (void)validate_domain_holes(outline, holes);
    std::vector<Edge2D> all_edges;
    std::set<double> cut_set;
    auto collect = [&](const Polygon2D& loop) {
        const auto es = loop_edges(loop);
        all_edges.insert(all_edges.end(), es.begin(), es.end());
        for (const auto& p : loop) cut_set.insert(p.x);
    };
    collect(outline);
    for (const auto& h : holes) collect(h);

    std::vector<double> cuts(cut_set.begin(), cut_set.end());
    std::map<double, std::vector<double>> levels;
    for (double x : cuts) {
        std::set<double> ys;
        for (const auto& [a, b] : all_edges) {
            if (std::min(a.x, b.x) - 1e-9 <= x && x <= std::max(a.x, b.x) + 1e-9) {
                auto round12 = [](double v) { return std::round(v * 1e12) * 1e-12; };
                if (std::abs(a.x - b.x) < 1e-12) {
                    ys.insert(round12(a.y));
                    ys.insert(round12(b.y));
                } else {
                    ys.insert(round12(edge_height({a, b}, x)));
                }
            }
        }
        levels[x].assign(ys.begin(), ys.end());
    }

    std::vector<std::array<btk::core::Vec2d, 3>> triangles;
    for (std::size_t ci = 0; ci + 1 < cuts.size(); ++ci) {
        const double left = cuts[ci];
        const double right = cuts[ci + 1];
        if (right - left < 1e-10) continue;
        const double mid = (left + right) / 2.0;
        std::vector<Edge2D> active;
        for (const auto& e : all_edges) {
            if (std::min(e.first.x, e.second.x) < mid && mid < std::max(e.first.x, e.second.x)) {
                active.push_back(e);
            }
        }
        std::sort(active.begin(), active.end(), [mid](const Edge2D& a, const Edge2D& b) {
            return edge_height(a, mid) < edge_height(b, mid);
        });
        if (active.size() % 2 != 0) {
            throw std::invalid_argument("polygon domain has an unpaired boundary");
        }
        const auto& r_levels = levels[right];
        const auto& l_levels = levels[left];
        for (std::size_t k = 0; k < active.size(); k += 2) {
            const auto& low = active[k];
            const auto& high = active[k + 1];
            const double la = edge_height(low, left);
            const double lb = edge_height(high, left);
            const double ra = edge_height(low, right);
            const double rb = edge_height(high, right);
            Polygon2D boundary;
            boundary.push_back({left, la});
            boundary.push_back({right, ra});
            for (double y : r_levels) {
                if (ra + 1e-9 < y && y < rb - 1e-9) boundary.push_back({right, y});
            }
            boundary.push_back({right, rb});
            boundary.push_back({left, lb});
            for (auto it = l_levels.rbegin(); it != l_levels.rend(); ++it) {
                if (la + 1e-9 < *it && *it < lb - 1e-9) boundary.push_back({left, *it});
            }
            const btk::core::Vec2d centre{mid, (edge_height(low, mid) + edge_height(high, mid)) / 2.0};
            for (const auto& [a, b] : loop_edges(boundary)) {
                if (std::abs(cross2d(centre, a, b)) > 1e-10) {
                    triangles.push_back({centre, a, b});
                }
            }
        }
    }
    return triangles;
}

} // namespace btk::kit
