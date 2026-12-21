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

DomainMesh tessellate_domain_mesh(
    const Polygon2D& outline,
    const std::vector<Polygon2D>& holes,
    double max_step,
    std::size_t max_triangles) {
    if (!std::isfinite(max_step) || max_step < 0.0) {
        throw std::invalid_argument("domain tessellation step must be finite and nonnegative");
    }
    (void)validate_domain_holes(outline, holes);

    auto canon = [](Edge2D e) -> Edge2D {
        if (e.first.x > e.second.x ||
            (std::abs(e.first.x - e.second.x) <= 1e-12 && e.first.y > e.second.y)) {
            std::swap(e.first, e.second);
        }
        return e;
    };
    auto eval_edge_y = [](const Edge2D& e, double x) noexcept -> double {
        if (std::abs(x - e.first.x) <= 1e-12) return e.first.y;
        if (std::abs(x - e.second.x) <= 1e-12) return e.second.y;
        return e.first.y + (e.second.y - e.first.y) * (x - e.first.x) / (e.second.x - e.first.x);
    };

    std::vector<Edge2D> all_edges;
    std::set<double> cut_set;
    double min_y = outline[0].y;
    double max_y = outline[0].y;
    auto collect = [&](const Polygon2D& loop) {
        for (const auto& e : loop_edges(loop)) all_edges.push_back(canon(e));
        for (const auto& p : loop) {
            cut_set.insert(p.x);
            min_y = std::min(min_y, p.y);
            max_y = std::max(max_y, p.y);
        }
    };
    collect(outline);
    for (const auto& h : holes) collect(h);

    auto near_any = [](const std::set<double>& s, double v, double tol) {
        auto it = s.lower_bound(v);
        if (it != s.end() && std::abs(*it - v) <= tol) return true;
        if (it != s.begin() && std::abs(*std::prev(it) - v) <= tol) return true;
        return false;
    };

    if (max_step > 0.0) {
        std::vector<double> extra_x;
        // Subdivide slanted boundary edges whose 2D length exceeds max_step.
        for (const auto& e : all_edges) {
            const double dx = e.second.x - e.first.x;
            if (dx <= 1e-10) continue;
            const double len = std::hypot(dx, e.second.y - e.first.y);
            if (len <= max_step) continue;
            const int divs = static_cast<int>(std::ceil(len / max_step));
            if (divs > 4096) throw std::invalid_argument("domain tessellation exceeds edge subdivision budget");
            for (int m = 1; m < divs; ++m) {
                extra_x.push_back(e.first.x + dx * static_cast<double>(m) / static_cast<double>(divs));
            }
        }
        for (double x : extra_x) {
            if (!near_any(cut_set, x, 1e-4)) cut_set.insert(x);
        }
        // Subdivide any remaining wide vertical slabs.
        std::vector<double> base_cuts(cut_set.begin(), cut_set.end());
        for (std::size_t ci = 0; ci + 1 < base_cuts.size(); ++ci) {
            const double dx = base_cuts[ci + 1] - base_cuts[ci];
            if (dx <= max_step) continue;
            const int divs = static_cast<int>(std::ceil(dx / max_step));
            if (divs > 4096) throw std::invalid_argument("domain tessellation exceeds slab subdivision budget");
            for (int m = 1; m < divs; ++m) {
                const double x = base_cuts[ci] + dx * static_cast<double>(m) / static_cast<double>(divs);
                if (!near_any(cut_set, x, 1e-4)) cut_set.insert(x);
            }
        }
    }

    std::vector<double> cuts(cut_set.begin(), cut_set.end());
    std::vector<double> y_grid;
    if (max_step > 0.0 && max_y - min_y > max_step) {
        const int divs = static_cast<int>(std::ceil((max_y - min_y) / max_step));
        if (divs > 4096) throw std::invalid_argument("domain tessellation exceeds grid subdivision budget");
        y_grid.reserve(static_cast<std::size_t>(divs));
        for (int m = 1; m < divs; ++m) {
            y_grid.push_back(min_y + (max_y - min_y) * static_cast<double>(m) / static_cast<double>(divs));
        }
    }

    std::map<double, std::vector<double>> levels;
    for (double x : cuts) {
        std::vector<double> raw;
        for (const auto& e : all_edges) {
            if (e.first.x - 1e-9 <= x && x <= e.second.x + 1e-9) {
                if (e.second.x - e.first.x <= 1e-12) {
                    raw.push_back(e.first.y);
                    raw.push_back(e.second.y);
                } else {
                    raw.push_back(eval_edge_y(e, x));
                }
            }
        }
        std::sort(raw.begin(), raw.end());
        std::vector<double> uniq;
        for (double y : raw) {
            if (uniq.empty() || y - uniq.back() > 1e-9) uniq.push_back(y);
        }
        if (!y_grid.empty()) {
            std::vector<double> merged = uniq;
            for (double yk : y_grid) {
                bool close = false;
                for (double y : uniq) {
                    if (std::abs(y - yk) <= 1e-4) {
                        close = true;
                        break;
                    }
                }
                if (!close) merged.push_back(yk);
            }
            std::sort(merged.begin(), merged.end());
            uniq = std::move(merged);
        }
        levels.emplace(x, std::move(uniq));
    }

    DomainMesh out;
    for (std::size_t ci = 0; ci + 1 < cuts.size(); ++ci) {
        const double left = cuts[ci];
        const double right = cuts[ci + 1];
        if (right - left < 1e-10) continue;
        const double mid = (left + right) * 0.5;
        std::vector<Edge2D> active;
        for (const auto& e : all_edges) {
            if (e.first.x < mid && mid < e.second.x) {
                active.push_back(e);
            }
        }
        std::sort(active.begin(), active.end(), [&](const Edge2D& a, const Edge2D& b) {
            return eval_edge_y(a, mid) < eval_edge_y(b, mid);
        });
        if (active.size() % 2 != 0) {
            throw std::invalid_argument("polygon domain has an unpaired boundary");
        }
        const auto& l_levels = levels.at(left);
        const auto& r_levels = levels.at(right);
        for (std::size_t k = 0; k < active.size(); k += 2) {
            const auto& low = active[k];
            const auto& high = active[k + 1];
            const double la = eval_edge_y(low, left);
            const double lb = eval_edge_y(high, left);
            const double ra = eval_edge_y(low, right);
            const double rb = eval_edge_y(high, right);

            std::vector<btk::core::Vec2d> L;
            L.push_back({left, la});
            for (double y : l_levels) {
                if (la + 1e-9 < y && y < lb - 1e-9) L.push_back({left, y});
            }
            if (lb - la > 1e-9) L.push_back({left, lb});

            std::vector<btk::core::Vec2d> R;
            R.push_back({right, ra});
            for (double y : r_levels) {
                if (ra + 1e-9 < y && y < rb - 1e-9) R.push_back({right, y});
            }
            if (rb - ra > 1e-9) R.push_back({right, rb});

            std::size_t i = 0;
            std::size_t j = 0;
            const std::size_t p = L.size() - 1;
            const std::size_t q = R.size() - 1;
            while (i < p || j < q) {
                bool step_right = false;
                if (i == p) {
                    step_right = true;
                } else if (j == q) {
                    step_right = false;
                } else {
                    const double d_right = std::hypot(R[j + 1].x - L[i].x, R[j + 1].y - L[i].y);
                    const double d_left = std::hypot(L[i + 1].x - R[j].x, L[i + 1].y - R[j].y);
                    if (std::abs(d_right - d_left) > 1e-9) {
                        step_right = d_right < d_left;
                    } else {
                        step_right = R[j + 1].y < L[i + 1].y;
                    }
                }
                if (step_right) {
                    if (std::abs(cross2d(L[i], R[j], R[j + 1])) > 1e-10) {
                        out.triangles.push_back({L[i], R[j], R[j + 1]});
                    }
                    ++j;
                } else {
                    if (std::abs(cross2d(L[i], R[j], L[i + 1])) > 1e-10) {
                        out.triangles.push_back({L[i], R[j], L[i + 1]});
                    }
                    ++i;
                }
                if (out.triangles.size() > max_triangles) {
                    throw std::invalid_argument("domain tessellation exceeds mesh budget");
                }
            }
        }
    }

    auto extract_loop = [&](const Polygon2D& loop) {
        std::vector<std::vector<btk::core::Vec2d>> edges;
        edges.reserve(loop.size());
        for (std::size_t i = 0; i < loop.size(); ++i) {
            const auto a = loop[i];
            const auto b = loop[(i + 1) % loop.size()];
            const bool rev = (a.x > b.x) || (std::abs(a.x - b.x) <= 1e-12 && a.y > b.y);
            const auto p0 = rev ? b : a;
            const auto p1 = rev ? a : b;
            auto& poly = edges.emplace_back();
            poly.push_back(p0);
            if (std::abs(p1.x - p0.x) <= 1e-12) {
                auto it = levels.lower_bound(p0.x - 1e-9);
                if (it != levels.end() && std::abs(it->first - p0.x) <= 1e-9) {
                    for (double y : it->second) {
                        if (p0.y + 1e-9 < y && y < p1.y - 1e-9) poly.push_back({p0.x, y});
                    }
                }
            } else {
                const Edge2D e{p0, p1};
                for (double x : cuts) {
                    if (p0.x + 1e-10 < x && x < p1.x - 1e-10) {
                        poly.push_back({x, eval_edge_y(e, x)});
                    }
                }
            }
            poly.push_back(p1);
            if (rev) std::reverse(poly.begin(), poly.end());
        }
        return edges;
    };

    out.outline_edges = extract_loop(outline);
    out.hole_edges.reserve(holes.size());
    for (const auto& h : holes) out.hole_edges.push_back(extract_loop(h));
    return out;
}

} // namespace btk::kit
