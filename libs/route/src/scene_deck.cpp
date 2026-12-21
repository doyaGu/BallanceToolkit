#include "scene_deck.hpp"

#include "btk/kit/floors.hpp"
#include "btk/kit/polygons.hpp"
#include <set>
#include "btk/kit/shapes.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <numbers>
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

struct UvProjector {
    core::Vec2d origin{0.0, 0.0};
    core::Vec2d u_axis{1.0, 0.0};
    core::Vec2d v_axis{0.0, 1.0};
    core::Vec2d offset{0.0, 0.0};
    core::Vec2d scale{1.0, 1.0};

    core::Vec2d eval(Vec3d p) const noexcept {
        const double dx = p.x - origin.x;
        const double dz = p.z - origin.y;
        const double u = offset.x + (dx * u_axis.x + dz * u_axis.y) / (kit::kFloorRepeat * scale.x);
        const double v = offset.y + (dx * v_axis.x + dz * v_axis.y) / (kit::kFloorRepeat * scale.y);
        return {u, v};
    }

    static UvProjector from_deck(const Deck& deck) {
        UvProjector proj;
        if (deck.uv.mode == DeckUv::Mode::World) return proj;
        if (deck.uv.mode == DeckUv::Mode::Custom) {
            const double rad = deck.uv.angle_deg * std::numbers::pi / 180.0;
            const double c = std::cos(rad), s = std::sin(rad);
            proj.u_axis = {c, s};
            proj.v_axis = {-s, c};
            proj.offset = deck.uv.offset;
            proj.scale = deck.uv.scale;
            return proj;
        }
        // Mode::Port: match the exact transverse (U) and longitudinal (V) UV frame of the reference port sweep.
        const DeckPort* ref = nullptr;
        if (!deck.uv.align_port.empty()) {
            for (const auto& port : deck.ports) {
                if (port.source_mesh == deck.uv.align_port) {
                    ref = &port;
                    break;
                }
            }
            if (!ref) throw std::invalid_argument("platform uv.align must name a connected port mesh");
        } else if (!deck.ports.empty()) {
            ref = &deck.ports.front();
        } else {
            throw std::invalid_argument("platform uv='port' requires at least one connected port");
        }
        proj.origin = {ref->outward.x, ref->outward.z};
        proj.u_axis = ref->road_right;
        proj.v_axis = ref->road_forward;
        proj.offset = {0.5, ref->uv_v};
        proj.scale = deck.uv.scale;
        return proj;
    }
};

core::MeshCorner corner(Vec3d p, const UvProjector& uv = {}) { return {p, uv.eval(p), {}}; }

void panel(core::MeshBuilder& mesh, Vec3d a, Vec3d b, Vec3d c, bool top, double limit,
           std::string_view top_material = "Floor_Top_Boderless", const UvProjector& uv = {}) {
    auto n = v_cross(v_sub(b, a), v_sub(c, a));
    if (std::abs(n.y) < 1e-9 || (top && std::hypot(n.x, n.z) > limit * std::abs(n.y) + 1e-8))
        throw std::invalid_argument("degenerate or steep junction panel; spread "
                                    "ports or reduce height differences");
    mesh.add_triangle(top ? top_material : "Floor_Side", {0, top ? 1. : -1., 0}, corner(a, uv), corner(b, uv),
                      corner(c, uv));
}

double snap10(double v) { return std::round(v * 1e10) / 1e10; }

double dist_point_segment(core::Vec2d p, core::Vec2d a, core::Vec2d b) {
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double len2 = dx * dx + dy * dy;
    if (len2 <= 1e-18) return std::hypot(p.x - a.x, p.y - a.y);
    const double t = std::clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / len2, 0.0, 1.0);
    return std::hypot(p.x - (a.x + dx * t), p.y - (a.y + dy * t));
}

double dist_segments(core::Vec2d a0, core::Vec2d a1, core::Vec2d b0, core::Vec2d b1) {
    if (kit::segments_intersect(a0, a1, b0, b1)) return 0.0;
    return std::min({
        dist_point_segment(a0, b0, b1),
        dist_point_segment(a1, b0, b1),
        dist_point_segment(b0, a0, a1),
        dist_point_segment(b1, a0, a1),
    });
}

struct PortRim {
    core::Vec2d a{};
    core::Vec2d mid{};
    core::Vec2d b{};
    core::Vec2d inward{};
    double y = 0.0;
    double grade = 0.0;
    double depth = 0.0;
    double blend = 6.0;
};

struct SplitOutline {
    kit::Polygon2D outline;
    std::vector<int> edge_port; // -1 for closed wall, >= 0 for open port index
    std::vector<PortRim> rims;
};

SplitOutline attach_ports_to_outline(kit::Polygon2D outline, const std::vector<DeckPort>& ports, double port_blend) {
    SplitOutline out;
    for (auto& p : outline) p.x = snap10(p.x);
    outline = kit::validate_polygon(outline);

    if (ports.empty()) {
        out.edge_port.assign(outline.size(), -1);
        out.outline = std::move(outline);
        return out;
    }

    double area = 0.0;
    for (std::size_t i = 0; i < outline.size(); ++i)
        area += kit::cross2d({0, 0}, outline[i], outline[(i + 1) % outline.size()]);
    const double sign = area > 0.0 ? 1.0 : -1.0;

    struct EdgeAttachment {
        double lo = 0.0;
        double hi = 0.0;
        core::Vec2d p_lo{};
        core::Vec2d p_mid{};
        core::Vec2d p_hi{};
        int port_idx = -1;
    };
    std::vector<std::vector<EdgeAttachment>> by_edge(outline.size());

    out.rims.reserve(ports.size());
    for (std::size_t pi = 0; pi < ports.size(); ++pi) {
        const auto& port = ports[pi];
        const auto pts = kit::section_points(port.outward, port.width, kit::flat_section());
        core::Vec2d pa{snap10(pts[0].x), pts[0].z};
        core::Vec2d pm{snap10(pts[1].x), pts[1].z};
        core::Vec2d pb{snap10(pts[2].x), pts[2].z};
        const core::Vec2d pout{port.outward.dx, port.outward.dz};

        int matched = -1;
        EdgeAttachment att;
        for (std::size_t e = 0; e < outline.size(); ++e) {
            const auto v0 = outline[e];
            const auto v1 = outline[(e + 1) % outline.size()];
            const double ex = v1.x - v0.x;
            const double ey = v1.y - v0.y;
            const double len = std::hypot(ex, ey);
            if (len < 1e-8) continue;
            const core::Vec2d dir{ex / len, ey / len};
            const core::Vec2d out_n{sign * dir.y, -sign * dir.x};
            if (out_n.x * pout.x + out_n.y * pout.y < 0.999) continue;

            const auto perp_dist = [&](core::Vec2d p) {
                return std::abs((p.x - v0.x) * out_n.x + (p.y - v0.y) * out_n.y);
            };
            if (perp_dist(pa) > 1e-4 || perp_dist(pb) > 1e-4) continue;
            const double ta = ((pa.x - v0.x) * dir.x + (pa.y - v0.y) * dir.y) / len;
            const double tb = ((pb.x - v0.x) * dir.x + (pb.y - v0.y) * dir.y) / len;
            if (std::min(ta, tb) < -1e-4 || std::max(ta, tb) > 1.0 + 1e-4) continue;

            if (matched >= 0) throw std::invalid_argument("platform port matches multiple outline edges");
            matched = static_cast<int>(e);
            if (ta < tb) {
                att = {std::clamp(ta, 0.0, 1.0), std::clamp(tb, 0.0, 1.0), pa, pm, pb, static_cast<int>(pi)};
            } else {
                att = {std::clamp(tb, 0.0, 1.0), std::clamp(ta, 0.0, 1.0), pb, pm, pa, static_cast<int>(pi)};
            }
        }
        if (matched < 0) {
            throw std::invalid_argument("platform port rim must lie on an outward outline edge");
        }
        by_edge[static_cast<std::size_t>(matched)].push_back(att);
        out.rims.push_back({pa, pm, pb, {-pout.x, -pout.y}, port.outward.y, port.grade, port.depth, port_blend});
    }

    for (std::size_t i = 0; i < out.rims.size(); ++i) {
        double min_sep = port_blend / 0.9;
        for (std::size_t j = 0; j < out.rims.size(); ++j) {
            if (i == j) continue;
            const double d = dist_segments(out.rims[i].a, out.rims[i].b, out.rims[j].a, out.rims[j].b);
            if (d <= 1e-4) throw std::invalid_argument("platform ports must be separated along the boundary");
            min_sep = std::min(min_sep, d);
        }
        out.rims[i].blend = std::min(port_blend, 0.9 * min_sep);
    }

    for (auto& list : by_edge) {
        std::sort(list.begin(), list.end(), [](const auto& x, const auto& y) { return x.lo < y.lo; });
        for (std::size_t k = 1; k < list.size(); ++k) {
            if (list[k - 1].hi + 1e-5 >= list[k].lo) {
                throw std::invalid_argument("platform ports overlap on the same outline edge");
            }
        }
    }

    const std::size_t n = outline.size();
    for (std::size_t e = 0; e < n; ++e) {
        const auto& curr = by_edge[e];
        const auto& next = by_edge[(e + 1) % n];
        if (!curr.empty() && !next.empty() && curr.back().hi > 1.0 - 1e-4 && next.front().lo < 1e-4) {
            throw std::invalid_argument("platform ports cannot touch at a shared outline corner");
        }
    }

    // Snap original outline corners if a port touches a corner.
    std::vector<core::Vec2d> corners = outline;
    for (std::size_t e = 0; e < n; ++e) {
        if (by_edge[e].empty()) continue;
        if (std::hypot(by_edge[e].front().p_lo.x - corners[e].x, by_edge[e].front().p_lo.y - corners[e].y) <= 1e-4) {
            corners[e] = by_edge[e].front().p_lo;
        }
        const std::size_t en = (e + 1) % n;
        if (std::hypot(by_edge[e].back().p_hi.x - corners[en].x, by_edge[e].back().p_hi.y - corners[en].y) <= 1e-4) {
            corners[en] = by_edge[e].back().p_hi;
        }
    }

    for (std::size_t e = 0; e < n; ++e) {
        const auto v0 = corners[e];
        const auto v1 = corners[(e + 1) % n];
        const auto& list = by_edge[e];
        auto push_seg = [&](core::Vec2d start, int port_id) {
            out.outline.push_back(start);
            out.edge_port.push_back(port_id);
        };
        if (list.empty()) {
            push_seg(v0, -1);
            continue;
        }
        core::Vec2d cur = v0;
        for (const auto& att : list) {
            if (std::hypot(att.p_lo.x - cur.x, att.p_lo.y - cur.y) > 1e-4) {
                push_seg(cur, -1);
            }
            push_seg(att.p_lo, att.port_idx);
            push_seg(att.p_mid, att.port_idx);
            cur = att.p_hi;
        }
        if (std::hypot(v1.x - cur.x, v1.y - cur.y) > 1e-4) {
            push_seg(cur, -1);
        }
    }

    out.outline = kit::validate_polygon(out.outline);
    return out;
}

std::vector<double> solve_linear_system(std::vector<std::vector<double>> a, std::vector<double> b) {
    const std::size_t n = b.size();
    for (std::size_t col = 0; col < n; ++col) {
        std::size_t piv = col;
        double best = std::abs(a[col][col]);
        for (std::size_t r = col + 1; r < n; ++r) {
            if (std::abs(a[r][col]) > best) {
                best = std::abs(a[r][col]);
                piv = r;
            }
        }
        if (best < 1e-11 || !std::isfinite(best)) {
            throw std::invalid_argument("degenerate control-point surface system");
        }
        if (piv != col) {
            std::swap(a[piv], a[col]);
            std::swap(b[piv], b[col]);
        }
        const double diag = a[col][col];
        for (std::size_t r = col + 1; r < n; ++r) {
            const double f = a[r][col] / diag;
            if (f == 0.0) continue;
            for (std::size_t c = col; c < n; ++c) a[r][c] -= f * a[col][c];
            b[r] -= f * b[col];
        }
    }
    std::vector<double> x(n, 0.0);
    for (std::size_t i = n; i-- > 0;) {
        double sum = b[i];
        for (std::size_t c = i + 1; c < n; ++c) sum -= a[i][c] * x[c];
        x[i] = sum / a[i][i];
        if (!std::isfinite(x[i])) throw std::invalid_argument("non-finite control-point surface solution");
    }
    return x;
}

struct PreparedSpline {
    enum class Mode { None, Constant, Line1D, Tps2D };
    Mode mode = Mode::None;
    double constant = 0.0;
    core::Vec2d line_origin{};
    core::Vec2d line_axis{};
    std::vector<double> s_coords;
    std::vector<core::Vec2d> pts;
    std::vector<double> weights;
    double c0 = 0.0, c1 = 0.0, c2 = 0.0;

    static PreparedSpline build(const std::vector<core::Vec3d>& raw, double smoothness) {
        PreparedSpline sp;
        if (raw.empty()) return sp;
        const std::size_t n = raw.size();
        for (std::size_t i = 0; i < n; ++i) {
            for (std::size_t j = i + 1; j < n; ++j) {
                if (std::hypot(raw[i].x - raw[j].x, raw[i].z - raw[j].z) < 1e-3) {
                    throw std::invalid_argument("surface.points must have distinct XZ coordinates");
                }
            }
        }
        if (n == 1) {
            sp.mode = Mode::Constant;
            sp.constant = raw[0].y;
            return sp;
        }
        // Check if points are collinear in XZ
        double max_cross = 0.0;
        const double ux = raw[1].x - raw[0].x;
        const double uz = raw[1].z - raw[0].z;
        const double ulen = std::hypot(ux, uz);
        const core::Vec2d axis{ux / ulen, uz / ulen};
        for (std::size_t i = 2; i < n; ++i) {
            const double cr = std::abs((raw[i].x - raw[0].x) * axis.y - (raw[i].z - raw[0].z) * axis.x);
            max_cross = std::max(max_cross, cr);
        }
        if (n == 2 || max_cross < 1e-4) {
            // 1D natural cubic thin-plate spline along `axis`: f(s) = c0 + c1*s + sum w_i |s - s_i|^3
            sp.mode = Mode::Line1D;
            sp.line_origin = {raw[0].x, raw[0].z};
            sp.line_axis = axis;
            sp.s_coords.reserve(n);
            for (const auto& p : raw) {
                sp.s_coords.push_back((p.x - sp.line_origin.x) * axis.x + (p.z - sp.line_origin.y) * axis.y);
            }
            const std::size_t m = n + 2;
            std::vector<std::vector<double>> A(m, std::vector<double>(m, 0.0));
            std::vector<double> rhs(m, 0.0);
            for (std::size_t i = 0; i < n; ++i) {
                rhs[i] = raw[i].y;
                A[i][i] = smoothness;
                for (std::size_t j = 0; j < n; ++j) {
                    if (i == j) continue;
                    const double d = std::abs(sp.s_coords[i] - sp.s_coords[j]);
                    A[i][j] = d * d * d;
                }
                A[i][n] = 1.0;
                A[i][n + 1] = sp.s_coords[i];
                A[n][i] = 1.0;
                A[n + 1][i] = sp.s_coords[i];
            }
            const auto sol = solve_linear_system(std::move(A), std::move(rhs));
            sp.weights.assign(sol.begin(), sol.begin() + static_cast<std::ptrdiff_t>(n));
            sp.c0 = sol[n];
            sp.c1 = sol[n + 1];
            return sp;
        }
        // 2D thin-plate spline: f(x,z) = c0 + c1*x + c2*z + sum w_i r_i^2 ln(r_i)
        sp.mode = Mode::Tps2D;
        sp.pts.reserve(n);
        for (const auto& p : raw) sp.pts.push_back({p.x, p.z});
        const std::size_t m = n + 3;
        std::vector<std::vector<double>> A(m, std::vector<double>(m, 0.0));
        std::vector<double> rhs(m, 0.0);
        auto phi = [](double r2) { return r2 > 1e-24 ? 0.5 * r2 * std::log(r2) : 0.0; };
        for (std::size_t i = 0; i < n; ++i) {
            rhs[i] = raw[i].y;
            A[i][i] = smoothness;
            for (std::size_t j = 0; j < n; ++j) {
                if (i == j) continue;
                const double dx = sp.pts[i].x - sp.pts[j].x;
                const double dz = sp.pts[i].y - sp.pts[j].y;
                A[i][j] = phi(dx * dx + dz * dz);
            }
            A[i][n] = 1.0;
            A[i][n + 1] = sp.pts[i].x;
            A[i][n + 2] = sp.pts[i].y;
            A[n][i] = 1.0;
            A[n + 1][i] = sp.pts[i].x;
            A[n + 2][i] = sp.pts[i].y;
        }
        const auto sol = solve_linear_system(std::move(A), std::move(rhs));
        sp.weights.assign(sol.begin(), sol.begin() + static_cast<std::ptrdiff_t>(n));
        sp.c0 = sol[n];
        sp.c1 = sol[n + 1];
        sp.c2 = sol[n + 2];
        return sp;
    }

    double eval(core::Vec2d p) const noexcept {
        if (mode == Mode::None) return 0.0;
        if (mode == Mode::Constant) return constant;
        if (mode == Mode::Line1D) {
            const double s = (p.x - line_origin.x) * line_axis.x + (p.y - line_origin.y) * line_axis.y;
            double v = c0 + c1 * s;
            for (std::size_t i = 0; i < s_coords.size(); ++i) {
                const double d = std::abs(s - s_coords[i]);
                v += weights[i] * d * d * d;
            }
            return v;
        }
        double v = c0 + c1 * p.x + c2 * p.y;
        for (std::size_t i = 0; i < pts.size(); ++i) {
            const double dx = p.x - pts[i].x;
            const double dz = p.y - pts[i].y;
            const double r2 = dx * dx + dz * dz;
            if (r2 > 1e-24) v += weights[i] * 0.5 * r2 * std::log(r2);
        }
        return v;
    }
};

double catmull_rom(double p0, double p1, double p2, double p3, double t) noexcept {
    const double t2 = t * t;
    const double t3 = t2 * t;
    return 0.5 * ((2.0 * p1) + (-p0 + p2) * t + (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * t2 +
                  (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * t3);
}

double eval_surface_grid(const SurfaceGrid& g, core::Vec2d p) noexcept {
    if (!g.enabled || g.rows < 2 || g.cols < 2) return 0.0;
    const double u = std::clamp((p.x - g.min.x) / (g.max.x - g.min.x), 0.0, 1.0) * static_cast<double>(g.cols - 1);
    const double v = std::clamp((p.y - g.min.y) / (g.max.y - g.min.y), 0.0, 1.0) * static_cast<double>(g.rows - 1);
    const int c1 = std::min(static_cast<int>(std::floor(u)), static_cast<int>(g.cols) - 2);
    const int r1 = std::min(static_cast<int>(std::floor(v)), static_cast<int>(g.rows) - 2);
    const double tx = u - static_cast<double>(c1);
    const double tz = v - static_cast<double>(r1);
    auto at = [&](int r, int c) -> double {
        auto get = [&](int rr, int cc) {
            return g.heights[static_cast<std::size_t>(rr) * g.cols + static_cast<std::size_t>(cc)];
        };
        if (r < 0) return 2.0 * get(0, std::clamp(c, 0, static_cast<int>(g.cols) - 1)) -
                          get(1, std::clamp(c, 0, static_cast<int>(g.cols) - 1));
        if (r >= static_cast<int>(g.rows))
            return 2.0 * get(static_cast<int>(g.rows) - 1, std::clamp(c, 0, static_cast<int>(g.cols) - 1)) -
                   get(static_cast<int>(g.rows) - 2, std::clamp(c, 0, static_cast<int>(g.cols) - 1));
        if (c < 0) return 2.0 * get(r, 0) - get(r, 1);
        if (c >= static_cast<int>(g.cols))
            return 2.0 * get(r, static_cast<int>(g.cols) - 1) - get(r, static_cast<int>(g.cols) - 2);
        return get(r, c);
    };
    double row_vals[4];
    for (int dr = -1; dr <= 2; ++dr) {
        const int r = r1 + dr;
        row_vals[dr + 1] = catmull_rom(at(r, c1 - 1), at(r, c1), at(r, c1 + 1), at(r, c1 + 2), tx);
    }
    return catmull_rom(row_vals[0], row_vals[1], row_vals[2], row_vals[3], tz);
}

std::pair<double, double> sample_platform_surface(
    core::Vec2d p, const Deck& deck, const std::vector<PortRim>& rims, const PreparedSpline& spline) {
    double h0 = deck.center.y;
    if (deck.surface.enabled) {
        h0 += deck.surface.grade.x * (p.x - deck.surface.origin.x) +
              deck.surface.grade.y * (p.y - deck.surface.origin.y);
        h0 += spline.eval(p);
        h0 += eval_surface_grid(deck.surface.grid, p);
        for (const auto& f : deck.surface.features) {
            if (f.kind == SurfaceFeature::Kind::Bowl) {
                const double ux = (p.x - f.a.x) / f.b.x;
                const double uz = (p.y - f.a.y) / f.b.y;
                const double u2 = ux * ux + uz * uz;
                if (f.parabolic) {
                    h0 -= f.value * (1.0 - u2);
                } else if (u2 < 1.0) {
                    const double s = 1.0 - u2;
                    h0 -= f.value * s * s;
                }
            } else if (f.kind == SurfaceFeature::Kind::Trough) {
                const double d = dist_point_segment(p, f.a, f.b);
                if (d < f.width) {
                    const double u = d / f.width;
                    const double s = 1.0 - u * u;
                    h0 -= f.value * s * s;
                }
            } else if (f.kind == SurfaceFeature::Kind::Ramp) {
                const double dx = f.b.x - f.a.x;
                const double dy = f.b.y - f.a.y;
                const double len2 = dx * dx + dy * dy;
                const double t = std::clamp(((p.x - f.a.x) * dx + (p.y - f.a.y) * dy) / len2, 0.0, 1.0);
                h0 += f.value * t * t * (3.0 - 2.0 * t);
            }
        }
    }
    if (rims.empty()) return {h0, deck.depth};

    double weight_sum = 0.0;
    double height_num = 0.0;
    double depth_num = 0.0;
    double prod_complement = 1.0;
    for (const auto& rim : rims) {
        const double d = dist_point_segment(p, rim.a, rim.b);
        if (d <= 1e-6) return {rim.y, rim.depth};
        if (d >= rim.blend) continue;
        const double u = d / rim.blend;
        const double w = (1.0 - u) * (1.0 - u) * (1.0 + 2.0 * u);
        const double inward_dist = (p.x - rim.mid.x) * rim.inward.x + (p.y - rim.mid.y) * rim.inward.y;
        const double target_y = rim.y - rim.grade * inward_dist;
        weight_sum += w;
        height_num += w * target_y;
        depth_num += w * rim.depth;
        prod_complement *= (1.0 - w);
    }
    if (weight_sum <= 0.0) return {h0, deck.depth};
    const double alpha = 1.0 - prod_complement;
    const double h = std::lerp(h0, height_num / weight_sum, alpha);
    const double depth = std::lerp(deck.depth, depth_num / weight_sum, alpha);
    return {h, depth};
}

kit::Polygon2D synthesize_port_outline(const std::vector<DeckPort>& ports, double flare, double tolerance) {
    if (ports.size() < 2) {
        throw std::invalid_argument("auto-outlined split/merge platform requires at least 2 ports");
    }
    struct OrientedPort {
        core::Vec2d start{};
        core::Vec2d mid{};
        core::Vec2d end{};
        core::Vec2d inward{};
        double angle = 0.0;
    };
    core::Vec2d centroid{0.0, 0.0};
    std::vector<OrientedPort> items;
    items.reserve(ports.size());
    for (const auto& port : ports) {
        const auto pts = kit::section_points(port.outward, port.width, kit::flat_section());
        core::Vec2d pa{snap10(pts[0].x), pts[0].z};
        core::Vec2d pm{snap10(pts[1].x), pts[1].z};
        core::Vec2d pb{snap10(pts[2].x), pts[2].z};
        const core::Vec2d pout{port.outward.dx, port.outward.dz};
        // For CCW outer loop (area > 0), outward normal is (+dir.y, -dir.x), so CCW tangent is (-out.y, +out.x).
        const core::Vec2d ccw_tan{-pout.y, pout.x};
        const double proj = (pb.x - pa.x) * ccw_tan.x + (pb.y - pa.y) * ccw_tan.y;
        if (proj < 0.0) std::swap(pa, pb);
        centroid.x += pm.x;
        centroid.y += pm.y;
        items.push_back({pa, pm, pb, {-pout.x, -pout.y}, 0.0});
    }
    centroid.x /= static_cast<double>(items.size());
    centroid.y /= static_cast<double>(items.size());
    for (auto& it : items) {
        it.angle = std::atan2(it.mid.y - centroid.y, it.mid.x - centroid.x);
    }
    std::sort(items.begin(), items.end(), [](const auto& a, const auto& b) { return a.angle < b.angle; });

    kit::Polygon2D poly;
    for (std::size_t k = 0; k < items.size(); ++k) {
        const auto& cur = items[k];
        const auto& nxt = items[(k + 1) % items.size()];
        auto push_pt = [&](core::Vec2d p) {
            p.x = snap10(p.x);
            if (poly.empty() || std::hypot(poly.back().x - p.x, poly.back().y - p.y) > 1e-5) {
                poly.push_back(p);
            }
        };
        push_pt(cur.start);
        push_pt(cur.end);

        const double chord = std::hypot(nxt.start.x - cur.end.x, nxt.start.y - cur.end.y);
        if (chord <= 1e-4) {
            throw std::invalid_argument("adjacent split/merge ports touch at boundary");
        }
        if (flare <= 1e-6) continue;

        const double handle = flare * chord;
        const core::Vec2d b0 = cur.end;
        const core::Vec2d b1{b0.x + cur.inward.x * handle, b0.y + cur.inward.y * handle};
        const core::Vec2d b3 = nxt.start;
        const core::Vec2d b2{b3.x + nxt.inward.x * handle, b3.y + nxt.inward.y * handle};

        // Estimate cubic Bezier flatness for adaptive subdivision count
        const double d1 = std::hypot(b1.x - (2.0 * b0.x + b3.x) / 3.0, b1.y - (2.0 * b0.y + b3.y) / 3.0);
        const double d2 = std::hypot(b2.x - (b0.x + 2.0 * b3.x) / 3.0, b2.y - (b0.y + 2.0 * b3.y) / 3.0);
        const double dev = std::max(d1, d2);
        const int segs = std::clamp(
            static_cast<int>(std::ceil(std::sqrt(std::max(0.0, 3.0 * dev / std::max(tolerance, 0.01))))),
            4, 24);
        for (int s = 1; s < segs; ++s) {
            const double t = static_cast<double>(s) / static_cast<double>(segs);
            const double u = 1.0 - t;
            const double w0 = u * u * u;
            const double w1 = 3.0 * u * u * t;
            const double w2 = 3.0 * u * t * t;
            const double w3 = t * t * t;
            push_pt({w0 * b0.x + w1 * b1.x + w2 * b2.x + w3 * b3.x,
                     w0 * b0.y + w1 * b1.y + w2 * b2.y + w3 * b3.y});
        }
    }
    if (poly.size() >= 2 && std::hypot(poly.front().x - poly.back().x, poly.front().y - poly.back().y) <= 1e-5) {
        poly.pop_back();
    }
    return kit::validate_polygon(poly);
}

// Match the slab tessellator's boundary subdivisions on both wall loops
// and the first strip of each graded approach.
using Boundary = std::vector<std::vector<Vec3d>>;
Boundary plate(core::MeshBuilder& mesh, const Deck& deck, kit::Polygon2D outline, bool standalone) {
    // Mirrored trigonometric vertices can differ by a few ulps. Use the
    // same abscissas for the slab triangulation and the side walls.
    auto holes = deck.openings;
    auto snap = [](kit::Polygon2D& loop) {
        for (auto& p : loop) p.x = snap10(p.x);
        kit::validate_polygon(loop);
    };
    for (auto& hole : holes) snap(hole);

    const auto uv_proj = UvProjector::from_deck(deck);
    const bool use_refined = standalone && (deck.surface.enabled || !deck.ports.empty() || !deck.cuts.empty());
    if (use_refined) {
        auto split = attach_ports_to_outline(std::move(outline), deck.ports, deck.port_blend);
        double step = deck.surface.step;
        if (step <= 0.0) {
            bool needs_subdivision = deck.surface.enabled;
            if (!needs_subdivision) {
                for (const auto& rim : split.rims) {
                    if (std::abs(rim.y - deck.center.y) > 1e-7 || std::abs(rim.grade) > 1e-7 ||
                        std::abs(rim.depth - deck.depth) > 1e-7) {
                        needs_subdivision = true;
                        break;
                    }
                }
            }
            step = needs_subdivision ? 2.0 : 0.0;
        }
        const auto spline = PreparedSpline::build(deck.surface.points, deck.surface.smoothness);
        auto eval_with_cuts = [&](core::Vec2d p) {
            auto [h, d] = sample_platform_surface(p, deck, split.rims, spline);
            for (const auto& c : deck.cuts) {
                if (c.drop == 0.0) continue;
                const double dx = c.to.x - c.from.x;
                const double dz = c.to.y - c.from.y;
                const double len = std::hypot(dx, dz);
                const core::Vec2d n{-dz / len, dx / len};
                const double signed_d = (p.x - c.from.x) * n.x + (p.y - c.from.y) * n.y;
                if (signed_d > 0.0) h += c.drop;
            }
            return std::make_pair(h, d);
        };

        if (!deck.cuts.empty()) {
            std::vector<kit::CutBand> bands;
            bands.reserve(deck.cuts.size());
            for (const auto& c : deck.cuts) {
                const double dx = c.to.x - c.from.x;
                const double dz = c.to.y - c.from.y;
                const double len = std::hypot(dx, dz);
                if (len <= 1e-4 || c.width <= 1e-4) {
                    throw std::invalid_argument("platform cut requires distinct endpoints and positive width");
                }
                const core::Vec2d n{-dz / len, dx / len};
                const double hw = 0.5 * c.width;
                for (const auto& rim : split.rims) {
                    const double da = (rim.a.x - c.from.x) * n.x + (rim.a.y - c.from.y) * n.y;
                    const double db = (rim.b.x - c.from.x) * n.x + (rim.b.y - c.from.y) * n.y;
                    if (std::min(std::abs(da), std::abs(db)) <= hw + 1e-4 || (da * db < 0.0)) {
                        throw std::invalid_argument("platform cut cannot intersect a connected port rim");
                    }
                    if (c.drop != 0.0 && da > 0.0) {
                        throw std::invalid_argument("platform cut drop cannot shift a connected port rim");
                    }
                }
                bands.push_back({c.from, c.to, c.width});
            }
            const auto sliced = kit::tessellate_sliced_domain(split.outline, holes, bands, step, 16000);
            if (sliced.triangles.empty()) {
                throw std::invalid_argument("platform cuts leave no rollable surface");
            }
            for (const auto& tri : sliced.triangles) {
                const auto [ha, da] = eval_with_cuts(tri[0]);
                const auto [hb, db] = eval_with_cuts(tri[1]);
                const auto [hc, dc] = eval_with_cuts(tri[2]);
                const Vec3d a{tri[0].x, ha, tri[0].y};
                const Vec3d b{tri[1].x, hb, tri[1].y};
                const Vec3d c{tri[2].x, hc, tri[2].y};
                panel(mesh, a, b, c, true, deck.max_grade, deck.material, uv_proj);
                panel(mesh, below(a, da), below(b, db), below(c, dc), false, deck.max_grade, deck.material, uv_proj);
            }
            auto on_open_port = [&](core::Vec2d u, core::Vec2d v) {
                for (const auto& rim : split.rims) {
                    if (dist_point_segment(u, rim.a, rim.b) <= 1e-4 &&
                        dist_point_segment(v, rim.a, rim.b) <= 1e-4) {
                        return true;
                    }
                }
                return false;
            };
            // Chain boundary edges into contiguous loops for seamless horizontal wall UVs across every shard.
            using QPt = std::pair<int64_t, int64_t>;
            auto qpt = [](core::Vec2d p) -> QPt {
                return {static_cast<int64_t>(std::llround(p.x * 1e6)), static_cast<int64_t>(std::llround(p.y * 1e6))};
            };
            std::map<QPt, std::vector<std::size_t>> outgoing;
            for (std::size_t ei = 0; ei < sliced.boundary_edges.size(); ++ei) {
                outgoing[qpt(sliced.boundary_edges[ei].first)].push_back(ei);
            }
            std::vector<bool> visited(sliced.boundary_edges.size(), false);
            for (std::size_t start_ei = 0; start_ei < sliced.boundary_edges.size(); ++start_ei) {
                if (visited[start_ei]) continue;
                double distance = 0.0;
                std::size_t cur = start_ei;
                while (!visited[cur]) {
                    visited[cur] = true;
                    const auto [u2, v2] = sliced.boundary_edges[cur];
                    const auto [hp, dp] = eval_with_cuts(u2);
                    const auto [hq, dq] = eval_with_cuts(v2);
                    const Vec3d p{u2.x, hp, u2.y};
                    const Vec3d q{v2.x, hq, v2.y};
                    const double u_uv = distance / kit::kFloorRepeat;
                    distance += v_dist(p, q);
                    if (!on_open_port(u2, v2)) {
                        const double w_uv = distance / kit::kFloorRepeat;
                        const auto d = v_sub(q, p);
                        mesh.add_quad("Floor_Side", {d.z, 0, -d.x}, {p, {u_uv, 0}, {}}, {q, {w_uv, 0}, {}},
                                      {below(q, dq), {w_uv, dq / kit::kFloorRepeat}, {}},
                                      {below(p, dp), {u_uv, dp / kit::kFloorRepeat}, {}});
                    }
                    auto it = outgoing.find(qpt(v2));
                    if (it == outgoing.end()) break;
                    std::size_t next_ei = cur;
                    for (std::size_t cand : it->second) {
                        if (!visited[cand]) { next_ei = cand; break; }
                    }
                    if (next_ei == cur) break;
                    cur = next_ei;
                }
            }
            return {};
        }

        const auto domain = kit::tessellate_domain_mesh(split.outline, holes, step, 16000);
        auto eval = [&](core::Vec2d p) { return sample_platform_surface(p, deck, split.rims, spline); };

        for (const auto& tri : domain.triangles) {
            const auto [ha, da] = eval(tri[0]);
            const auto [hb, db] = eval(tri[1]);
            const auto [hc, dc] = eval(tri[2]);
            const Vec3d a{tri[0].x, ha, tri[0].y};
            const Vec3d b{tri[1].x, hb, tri[1].y};
            const Vec3d c{tri[2].x, hc, tri[2].y};
            panel(mesh, a, b, c, true, deck.max_grade, deck.material, uv_proj);
            panel(mesh, below(a, da), below(b, db), below(c, dc), false, deck.max_grade, deck.material, uv_proj);
        }

        auto emit_walls = [&](const kit::Polygon2D& loop, const std::vector<std::vector<core::Vec2d>>& edge_polys,
                              bool inner, const std::vector<int>* edge_port) {
            double area = 0.0;
            for (std::size_t i = 0; i < loop.size(); ++i)
                area += kit::cross2d({0, 0}, loop[i], loop[(i + 1) % loop.size()]);
            const double sign = ((area > 0.0) != inner) ? 1.0 : -1.0;
            double distance = 0.0;
            for (std::size_t i = 0; i < edge_polys.size(); ++i) {
                const auto& poly = edge_polys[i];
                const bool open = edge_port && (*edge_port)[i] >= 0;
                for (std::size_t j = 1; j < poly.size(); ++j) {
                    const auto [hp, dp] = eval(poly[j - 1]);
                    const auto [hq, dq] = eval(poly[j]);
                    const Vec3d p{poly[j - 1].x, hp, poly[j - 1].y};
                    const Vec3d q{poly[j].x, hq, poly[j].y};
                    const double u = distance / kit::kFloorRepeat;
                    distance += v_dist(p, q);
                    if (open) continue;
                    const double w = distance / kit::kFloorRepeat;
                    const auto d = v_sub(q, p);
                    mesh.add_quad("Floor_Side", {sign * d.z, 0, -sign * d.x}, {p, {u, 0}, {}}, {q, {w, 0}, {}},
                                  {below(q, dq), {w, dq / kit::kFloorRepeat}, {}},
                                  {below(p, dp), {u, dp / kit::kFloorRepeat}, {}});
                }
            }
        };
        for (std::size_t h = 0; h < holes.size(); ++h) emit_walls(holes[h], domain.hole_edges[h], true, nullptr);
        emit_walls(split.outline, domain.outline_edges, false, &split.edge_port);
        return {};
    }

    snap(outline);
    const auto tris = kit::tessellate_domain(outline, holes);
    if (tris.size() > 16000) throw std::invalid_argument("deck tessellation exceeds mesh budget");
    auto point = [&](core::Vec2d p) { return Vec3d{p.x, deck.center.y, p.y}; };
    for (const auto& tri : tris) {
        const auto a = point(tri[0]), b = point(tri[1]), c = point(tri[2]);
        panel(mesh, a, b, c, true, deck.max_grade, deck.material, uv_proj);
        panel(mesh, below(a, deck.depth), below(b, deck.depth), below(c, deck.depth), false, deck.max_grade,
              deck.material, uv_proj);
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
    if (deck.is_platform || !deck.outline.empty()) {
        Deck eff = deck;
        if (eff.outline.empty()) {
            eff.outline = synthesize_port_outline(eff.ports, eff.flare, eff.tolerance);
            if (eff.auto_height && !eff.ports.empty()) {
                double sum_y = 0.0;
                for (const auto& p : eff.ports) sum_y += p.outward.y;
                eff.center.y = sum_y / static_cast<double>(eff.ports.size());
            }
        }
        plate(mesh, eff, eff.outline, true);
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

std::pair<core::Vec3d, core::Vec3d> deck_cut_gap(const Deck& deck, std::size_t cut_index) {
    const auto& c = deck.cuts.at(cut_index);
    const double dx = c.to.x - c.from.x;
    const double dz = c.to.y - c.from.y;
    const double len = std::hypot(dx, dz);
    const core::Vec2d n{-dz / len, dx / len};
    const core::Vec2d mid{0.5 * (c.from.x + c.to.x), 0.5 * (c.from.y + c.to.y)};
    const double hw = 0.5 * c.width;
    const core::Vec2d a{mid.x - n.x * hw, mid.y - n.y * hw};
    const core::Vec2d b{mid.x + n.x * hw, mid.y + n.y * hw};
    Deck eff = deck;
    if (eff.outline.empty() && eff.ports.size() >= 2) {
        eff.outline = synthesize_port_outline(eff.ports, eff.flare, eff.tolerance);
        if (eff.auto_height) {
            double sum_y = 0.0;
            for (const auto& p : eff.ports) sum_y += p.outward.y;
            eff.center.y = sum_y / static_cast<double>(eff.ports.size());
        }
    }
    const auto split = attach_ports_to_outline(eff.outline, eff.ports, eff.port_blend);
    const auto spline = PreparedSpline::build(eff.surface.points, eff.surface.smoothness);
    const double ha = sample_platform_surface(a, eff, split.rims, spline).first;
    const double hb = sample_platform_surface(b, eff, split.rims, spline).first + c.drop;
    return {{a.x, ha, a.y}, {b.x, hb, b.y}};
}
} // namespace btk::route::detail
