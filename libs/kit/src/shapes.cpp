#include "btk/kit/shapes.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace btk::kit {

namespace {

double dist2d(btk::core::Vec2d a, btk::core::Vec2d b) noexcept {
    return std::hypot(a.x - b.x, a.y - b.y);
}

double interp_coord(
    double value,
    const std::vector<double>& source,
    const std::vector<double>& destination) noexcept {
    for (std::size_t i = 0; i + 1 < source.size(); ++i) {
        if (value <= source[i + 1]) {
            const double t = (value - source[i]) / (source[i + 1] - source[i]);
            return destination[i] + t * (destination[i + 1] - destination[i]);
        }
    }
    return destination.back();
}

} // namespace

const SectionProfile& v_section() {
    static const SectionProfile kV = {{-0.5, kFloorRise}, {0.0, 0.0}, {0.5, kFloorRise}};
    return kV;
}

const SectionProfile& flat_section() {
    static const SectionProfile kFlat = {{-0.5, 0.0}, {0.0, 0.0}, {0.5, 0.0}};
    return kFlat;
}

SectionProfile trough_section(double depth, int segments, double bias) {
    if (!std::isfinite(depth) || std::abs(depth) > 20.0) {
        throw std::invalid_argument("trough depth must be finite and within [-20, 20]");
    }
    if (segments < 2 || segments > 32) {
        throw std::invalid_argument("trough segments must be in [2, 32]");
    }
    if (!std::isfinite(bias) || std::abs(bias) > 0.45) {
        throw std::invalid_argument("trough bias must be in [-0.45, 0.45]");
    }
    SectionProfile out;
    out.reserve(static_cast<std::size_t>(segments) + 1);
    const double span_left = std::max(0.05, 0.5 + bias);
    const double span_right = std::max(0.05, 0.5 - bias);
    for (int i = 0; i <= segments; ++i) {
        const double f = -0.5 + static_cast<double>(i) / static_cast<double>(segments);
        const double rel = f < bias ? (f - bias) / span_left : (f - bias) / span_right;
        out.emplace_back(f, depth * rel * rel);
    }
    return out;
}

const SectionProfile& u_section() {
    static const SectionProfile kU = trough_section(1.2, 8, 0.0);
    return kU;
}

const SectionProfile& chute_section() {
    static const SectionProfile kChute = [] {
        constexpr int kSegs = 10;
        constexpr double kMaxAngle = 0.42 * 3.14159265358979323846;
        const double denom = 1.0 - std::cos(kMaxAngle);
        SectionProfile out;
        out.reserve(kSegs + 1);
        for (int i = 0; i <= kSegs; ++i) {
            const double f = -0.5 + static_cast<double>(i) / static_cast<double>(kSegs);
            const double ang = 2.0 * f * kMaxAngle;
            out.emplace_back(f, 2.0 * (1.0 - std::cos(ang)) / denom);
        }
        return out;
    }();
    return kChute;
}

SectionProfile interpolate_section(const SectionProfile& a, const SectionProfile& b, double t) {
    t = std::clamp(t, 0.0, 1.0);
    if (t <= 1e-12) return a;
    if (t >= 1.0 - 1e-12) return b;
    if (a == b) return a;
    std::vector<double> us;
    us.reserve(a.size() + b.size());
    for (const auto& [u, _] : a) us.push_back(u);
    for (const auto& [u, _] : b) us.push_back(u);
    std::sort(us.begin(), us.end());
    std::vector<double> uniq;
    for (double u : us) {
        if (uniq.empty() || std::abs(u - uniq.back()) > 1e-9) uniq.push_back(u);
    }
    auto sample = [](const SectionProfile& prof, double u) {
        if (u <= prof.front().first) return prof.front().second;
        if (u >= prof.back().first) return prof.back().second;
        for (std::size_t k = 0; k + 1 < prof.size(); ++k) {
            if (u <= prof[k + 1].first) {
                const double span = prof[k + 1].first - prof[k].first;
                const double alpha = (std::abs(span) > 1e-12) ? (u - prof[k].first) / span : 0.0;
                return prof[k].second + alpha * (prof[k + 1].second - prof[k].second);
            }
        }
        return prof.back().second;
    };
    const double s = t * t * (3.0 - 2.0 * t);
    SectionProfile out;
    out.reserve(uniq.size());
    for (double u : uniq) {
        out.emplace_back(u, std::lerp(sample(a, u), sample(b, u), s));
    }
    return out;
}

SectionProfile section_by_name(std::string_view name) {
    if (name == "v") return v_section();
    if (name == "flat") return flat_section();
    if (name == "u") return u_section();
    if (name == "chute") return chute_section();
    throw std::invalid_argument("section needs 'v', 'flat', 'u', 'chute', trough, or [width fraction, height] pairs");
}

SectionProfile validate_section_points(const SectionProfile& raw) {
    if (raw.size() < 2) {
        throw std::invalid_argument("section needs 'v', 'flat', or [width fraction, height] pairs");
    }
    for (const auto& [x, y] : raw) {
        if (!std::isfinite(x) || !std::isfinite(y)) {
            throw std::invalid_argument("section points must be finite");
        }
    }
    if (raw.front().first != -0.5 || raw.back().first != 0.5) {
        throw std::invalid_argument("section fractions must increase from -0.5 to 0.5");
    }
    for (std::size_t i = 0; i + 1 < raw.size(); ++i) {
        if (raw[i].first >= raw[i + 1].first) {
            throw std::invalid_argument("section fractions must increase from -0.5 to 0.5");
        }
    }
    return raw;
}

std::vector<btk::core::Vec3d> section_points(
    const Ring& ring, double width, const SectionProfile& profile) {
    const auto [right, up] = ring.axes();
    std::vector<btk::core::Vec3d> out;
    out.reserve(profile.size());
    for (const auto& [frac, height] : profile) {
        out.push_back({
            ring.x + right.x * frac * width + up.x * height,
            ring.y + right.y * frac * width + up.y * height,
            ring.z + right.z * frac * width + up.z * height,
        });
    }
    return out;
}

void add_bordered_sweep(
    btk::core::MeshBuilder& mesh,
    const Ring& a,
    const Ring& b,
    double wa,
    double wb,
    const SectionProfile& pa,
    const SectionProfile& pb,
    double va,
    double vb,
    btk::core::Vec3d top,
    double paving_columns) {
    auto boundaries = [](double width) -> std::vector<double> {
        const double edge = std::min(0.75 / width, 0.25);
        return {-0.5, -0.5 + edge, 0.5 - edge, 0.5};
    };
    const std::vector<double> bands = {0.0, 1.0, 2.0, 3.0};
    const auto ba = boundaries(wa);
    const auto bb = boundaries(wb);

    std::vector<double> raw_knots = bands;
    for (const auto& [u, _] : pa) raw_knots.push_back(interp_coord(u, ba, bands));
    for (const auto& [u, _] : pb) raw_knots.push_back(interp_coord(u, bb, bands));
    std::sort(raw_knots.begin(), raw_knots.end());
    std::vector<double> knots;
    for (double k : raw_knots) {
        if (knots.empty() || k - knots.back() > 1e-9) knots.push_back(k);
    }

    auto profile_height = [](const SectionProfile& prof, double u) {
        std::vector<double> xs, ys;
        xs.reserve(prof.size());
        ys.reserve(prof.size());
        for (const auto& [x, y] : prof) { xs.push_back(x); ys.push_back(y); }
        return interp_coord(u, xs, ys);
    };

    auto make_corners = [&](const Ring& ring, double width, const SectionProfile& prof,
                            const std::vector<double>& bounds, double distance, double lo, double hi) {
        const std::array<double, 2> fracs = {
            interp_coord(lo, bands, bounds),
            interp_coord(hi, bands, bounds),
        };
        const auto pts = section_points(ring, width, {
            {fracs[0], profile_height(prof, fracs[0])},
            {fracs[1], profile_height(prof, fracs[1])},
        });
        auto dist_across = [&](double u) {
            double len = 0.0;
            for (std::size_t i = 0; i + 1 < prof.size(); ++i) {
                const double left = prof[i].first, low = prof[i].second;
                const double right = prof[i + 1].first, high = prof[i + 1].second;
                const double frac = std::clamp((u - left) / (right - left), 0.0, 1.0);
                len += frac * std::hypot((right - left) * width, high - low);
            }
            return len;
        };
        std::array<double, 2> tex = {dist_across(fracs[0]) / 5.0, dist_across(fracs[1]) / 5.0};
        if (lo >= 2.0) {
            const double total = dist_across(0.5) / 5.0;
            tex[0] = total - tex[0];
            tex[1] = total - tex[1];
        }
        // The inner strip spans an integral number of tiles. The original
        // border texture stays at stock world width, including through tapers.
        if (paving_columns > 0 && lo >= 1 && hi <= 2)
            tex = {(lo-1)*paving_columns,(hi-1)*paving_columns};
        return std::array<btk::core::MeshCorner, 2>{{
            {pts[0], {tex[0], distance}, std::nullopt},
            {pts[1], {tex[1], distance}, std::nullopt},
        }};
    };

    for (std::size_t i = 0; i + 1 < knots.size(); ++i) {
        const double lo = knots[i];
        const double hi = knots[i + 1];
        const auto ca = make_corners(a, wa, pa, ba, va, lo, hi);
        const auto cb = make_corners(b, wb, pb, bb, vb, lo, hi);
        const std::string_view material = (hi <= 1.0 || lo >= 2.0)
            ? "Floor_Top_Border"
            : "Floor_Top_Boderless";
        mesh.add_quad(material, top, ca[0], ca[1], cb[1], cb[0]);
    }
}

void add_sweep(
    btk::core::MeshBuilder& mesh,
    const Ring& a,
    const Ring& b,
    double wa,
    double wb,
    const SectionProfile& pa,
    const SectionProfile& pb,
    double va,
    double vb,
    double depth,
    bool cap_start,
    bool cap_end,
    std::optional<double> end_depth_opt,
    std::string_view flat_material,
    double paving_columns) {
    if (pa.size() < 2 || pb.size() < 2) {
        return;
    }
    const double end_depth = end_depth_opt.value_or(depth);
    // Resample onto a shared sorted u grid whenever pa and pb differ in length so
    // aa, bb, low_a, low_b always have identical size (preventing OOB indexing).
    SectionProfile pa_eff = pa;
    SectionProfile pb_eff = pb;
    if (pa.size() != pb.size()) {
        std::vector<double> us;
        us.reserve(pa.size() + pb.size());
        for (const auto& [u, _] : pa) us.push_back(u);
        for (const auto& [u, _] : pb) us.push_back(u);
        std::sort(us.begin(), us.end());
        std::vector<double> uniq;
        for (double u : us) {
            if (uniq.empty() || std::abs(u - uniq.back()) > 1e-9) uniq.push_back(u);
        }
        auto sample_prof = [](const SectionProfile& prof, double u) {
            if (u <= prof.front().first) return prof.front().second;
            if (u >= prof.back().first) return prof.back().second;
            for (std::size_t k = 0; k + 1 < prof.size(); ++k) {
                if (u <= prof[k + 1].first) {
                    const double span = prof[k + 1].first - prof[k].first;
                    const double t = (std::abs(span) > 1e-12) ? (u - prof[k].first) / span : 0.0;
                    return prof[k].second + t * (prof[k + 1].second - prof[k].second);
                }
            }
            return prof.back().second;
        };
        pa_eff.clear();
        pb_eff.clear();
        pa_eff.reserve(uniq.size());
        pb_eff.reserve(uniq.size());
        for (double u : uniq) {
            pa_eff.emplace_back(u, sample_prof(pa, u));
            pb_eff.emplace_back(u, sample_prof(pb, u));
        }
    }
    const auto aa = section_points(a, wa, pa_eff);
    const auto bb = section_points(b, wb, pb_eff);
    const auto au = a.axes().second;
    const auto bu = b.axes().second;
    std::vector<btk::core::Vec3d> low_a, low_b;
    low_a.reserve(aa.size());
    low_b.reserve(bb.size());
    for (const auto& p : aa) low_a.push_back(btk::core::v_sub(p, btk::core::v_scale(au, depth)));
    for (const auto& p : bb) low_b.push_back(btk::core::v_sub(p, btk::core::v_scale(bu, end_depth)));

    const auto top = btk::core::v_add(au, bu);
    const auto bottom = btk::core::v_scale(top, -1.0);
    const bool is_v_a = (pa == v_section());
    const bool is_v_b = (pb == v_section());
    const bool is_f_a = (pa == flat_section());
    const bool is_f_b = (pb == flat_section());
    const bool profile = is_v_a && is_v_b;
    const bool adapter = (is_v_a || is_f_a) && (is_v_b || is_f_b) && (pa != pb);
    const std::string_view material = profile
        ? "Floor_Top_Profile"
        : (adapter ? "Floor_Top_ProfileFlat" : "Floor_Top_Boderless");
    const bool banded = (profile || adapter) && std::max(wa, wb) > 5.0;
    const bool custom = !profile && !adapter;

    if (!flat_material.empty()) {
        // Compute transverse U coordinates: bordered flat stone spans [0,1];
        // unbordered/wood materials advance by true 3D transverse arc length so curved channels do not stretch.
        auto arc_us = [&](const std::vector<btk::core::Vec3d>& pts, const SectionProfile& prof, double width) {
            std::vector<double> us(pts.size(), 0.0);
            if (is_f_a && is_f_b) {
                for (std::size_t i = 0; i < pts.size(); ++i) {
                    us[i] = 0.5 + prof[i].first * (flat_material == "Floor_Top_Flat" ? 1.0 : width / kFloorRepeat);
                }
                return us;
            }
            std::vector<double> dist(pts.size(), 0.0);
            for (std::size_t i = 1; i < pts.size(); ++i) {
                dist[i] = dist[i - 1] + btk::core::v_dist(pts[i - 1], pts[i]);
            }
            const double total = dist.back();
            for (std::size_t i = 0; i < pts.size(); ++i) {
                if (flat_material == "Floor_Top_Flat" && total > 1e-9) {
                    us[i] = dist[i] / total;
                } else {
                    us[i] = 0.5 + (dist[i] - 0.5 * total) / kFloorRepeat;
                }
            }
            return us;
        };
        const auto ua = arc_us(aa, pa_eff, wa);
        const auto ub = arc_us(bb, pb_eff, wb);
        for (std::size_t i = 0; i + 1 < aa.size(); ++i) {
            const auto j = i + 1;
            mesh.add_quad(flat_material, top,
                {aa[i], {ua[i], va}, {}}, {aa[j], {ua[j], va}, {}},
                {bb[j], {ub[j], vb}, {}}, {bb[i], {ub[i], vb}, {}});
        }
    } else if (custom) {
        add_bordered_sweep(mesh, a, b, wa, wb, pa_eff, pb_eff, va, vb, top, paving_columns);
    }
    if (banded) {
        auto make_bands = [&](const Ring& ring, double width, bool is_v) {
            const double inner = std::max(0.0, 0.5 - 2.5 / width);
            const std::array<double, 5> fracs = {-0.5, -inner, 0.0, inner, 0.5};
            SectionProfile prof;
            prof.reserve(5);
            for (double u : fracs) prof.emplace_back(u, is_v ? (std::abs(u) * 2.0 * kFloorRise) : 0.0);
            return std::make_pair(fracs, section_points(ring, width, prof));
        };
        const auto [fa, ca] = make_bands(a, wa, is_v_a);
        const auto [fb, cb] = make_bands(b, wb, is_v_b);
        const double ta = (adapter && is_f_a) ? (1.0 - va) : va;
        const double tb = (adapter && is_f_a) ? (1.0 - vb) : vb;
        for (std::size_t i = 0; i < 4; ++i) {
            const bool edge = (i == 0 || i == 3);
            std::array<btk::core::Vec2d, 2> uv_a{}, uv_b{};
            for (std::size_t k = 0; k < 2; ++k) {
                uv_a[k] = edge
                    ? btk::core::Vec2d{(i == 0 ? 0.5 * static_cast<double>(k) : 0.5 + 0.5 * static_cast<double>(k)), ta}
                    : btk::core::Vec2d{fa[i + k] * wa / 5.0, va};
                uv_b[k] = edge
                    ? btk::core::Vec2d{(i == 0 ? 0.5 * static_cast<double>(k) : 0.5 + 0.5 * static_cast<double>(k)), tb}
                    : btk::core::Vec2d{fb[i + k] * wb / 5.0, vb};
            }
            const std::array<btk::core::MeshCorner, 4> corners = {{
                {ca[i], uv_a[0], std::nullopt},
                {ca[i + 1], uv_a[1], std::nullopt},
                {cb[i + 1], uv_b[1], std::nullopt},
                {cb[i], uv_b[0], std::nullopt},
            }};
            for (const auto& idx : {std::array<int, 3>{0, 1, 2}, std::array<int, 3>{0, 2, 3}}) {
                const auto p = corners[static_cast<std::size_t>(idx[0])].point;
                const auto q = corners[static_cast<std::size_t>(idx[1])].point;
                const auto r = corners[static_cast<std::size_t>(idx[2])].point;
                const auto cr = btk::core::v_cross(btk::core::v_sub(q, p), btk::core::v_sub(r, p));
                if (btk::core::v_dot(cr, cr) > 1e-16) {
                    mesh.add_triangle(
                        edge ? material : "Floor_Top_Boderless",
                        top,
                        corners[static_cast<std::size_t>(idx[0])],
                        corners[static_cast<std::size_t>(idx[1])],
                        corners[static_cast<std::size_t>(idx[2])]);
                }
            }
        }
    }

    for (std::size_t i = 0; i + 1 < pa_eff.size(); ++i) {
        const double u0 = pa_eff[i].first + 0.5;
        const double u1 = pa_eff[i + 1].first + 0.5;
        if (!banded && !custom) {
            const double ua0 = (profile || adapter) ? u0 : (u0 * wa / 5.0);
            const double ua1 = (profile || adapter) ? u1 : (u1 * wa / 5.0);
            const double ub0 = (profile || adapter) ? u0 : (u0 * wb / 5.0);
            const double ub1 = (profile || adapter) ? u1 : (u1 * wb / 5.0);
            const double v0 = (adapter && is_f_a) ? (1.0 - va) : va;
            const double v1 = (adapter && is_f_a) ? (1.0 - vb) : vb;
            const std::array<btk::core::MeshCorner, 4> corners = {{
                {aa[i], {ua0, v0}, std::nullopt},
                {aa[i + 1], {ua1, v0}, std::nullopt},
                {bb[i + 1], {ub1, v1}, std::nullopt},
                {bb[i], {ub0, v1}, std::nullopt},
            }};
            const bool flip = adapter && ((is_v_a && i == 0) || (is_v_b && i == 1));
            if (flip) {
                mesh.add_triangle(material, top, corners[1], corners[2], corners[3]);
                mesh.add_triangle(material, top, corners[1], corners[3], corners[0]);
            } else {
                mesh.add_triangle(material, top, corners[0], corners[1], corners[2]);
                mesh.add_triangle(material, top, corners[0], corners[2], corners[3]);
            }
        }
        mesh.add_quad(
            "Floor_Side",
            bottom,
            {low_a[i], {u0, va}, std::nullopt},
            {low_a[i + 1], {u1, va}, std::nullopt},
            {low_b[i + 1], {u1, vb}, std::nullopt},
            {low_b[i], {u0, vb}, std::nullopt});
    }

    const auto right = a.axes().first;
    for (const auto& [idx, sign] : {std::make_pair(std::size_t{0}, -1.0), std::make_pair(pa_eff.size() - 1, 1.0)}) {
        mesh.add_quad(
            "Floor_Side",
            btk::core::v_scale(right, sign),
            {aa[idx], {0.0, va}, std::nullopt},
            {bb[idx], {0.0, vb}, std::nullopt},
            {low_b[idx], {end_depth / 5.0, vb}, std::nullopt},
            {low_a[idx], {depth / 5.0, va}, std::nullopt});
    }

    auto emit_cap = [&](const Ring& ring, const std::vector<btk::core::Vec3d>& high,
                        const std::vector<btk::core::Vec3d>& low, const SectionProfile& prof,
                        double sign, double thickness) {
        double dist = 0.0;
        for (std::size_t i = 0; i + 1 < prof.size(); ++i) {
            const double v0 = dist / 5.0;
            dist += btk::core::v_dist(high[i], high[i + 1]);
            const double v1 = dist / 5.0;
            mesh.add_quad(
                "Floor_Side",
                {sign * ring.dx, 0.0, sign * ring.dz},
                {high[i], {0.0, v0}, std::nullopt},
                {high[i + 1], {0.0, v1}, std::nullopt},
                {low[i + 1], {thickness / 5.0, v1}, std::nullopt},
                {low[i], {thickness / 5.0, v0}, std::nullopt});
        }
    };
    if (cap_start) emit_cap(a, aa, low_a, pa_eff, -1.0, depth);
    if (cap_end) emit_cap(b, bb, low_b, pb_eff, 1.0, end_depth);
}

double cross2d(btk::core::Vec2d a, btk::core::Vec2d b, btk::core::Vec2d c) noexcept {
    return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

bool point_in_polygon(btk::core::Vec2d p, const Polygon2D& points) noexcept {
    bool result = false;
    const std::size_t n = points.size();
    for (std::size_t i = 0; i < n; ++i) {
        const auto a = points[i];
        const auto b = points[(i + 1) % n];
        if (std::abs(cross2d(a, b, p)) < 1e-8 &&
            std::min(a.x, b.x) - 1e-8 <= p.x && p.x <= std::max(a.x, b.x) + 1e-8 &&
            std::min(a.y, b.y) - 1e-8 <= p.y && p.y <= std::max(a.y, b.y) + 1e-8) {
            return true;
        }
        if ((a.y > p.y) != (b.y > p.y)) {
            if (p.x < a.x + (b.x - a.x) * (p.y - a.y) / (b.y - a.y)) {
                result = !result;
            }
        }
    }
    return result;
}

bool segments_intersect(btk::core::Vec2d a, btk::core::Vec2d b, btk::core::Vec2d c, btk::core::Vec2d d) noexcept {
    const double ac = cross2d(a, b, c);
    const double ad = cross2d(a, b, d);
    const double ca = cross2d(c, d, a);
    const double cb = cross2d(c, d, b);
    if (ac * ad < -1e-12 && ca * cb < -1e-12) return true;
    auto on_seg = [](double area, btk::core::Vec2d p, btk::core::Vec2d u, btk::core::Vec2d v) noexcept {
        return std::abs(area) < 1e-8 &&
               std::min(u.x, v.x) - 1e-8 <= p.x && p.x <= std::max(u.x, v.x) + 1e-8 &&
               std::min(u.y, v.y) - 1e-8 <= p.y && p.y <= std::max(u.y, v.y) + 1e-8;
    };
    return on_seg(ac, c, a, b) || on_seg(ad, d, a, b) || on_seg(ca, a, c, d) || on_seg(cb, b, c, d);
}

Polygon2D validate_polygon(const Polygon2D& points) {
    if (points.size() < 3 || points.size() > 512) {
        throw std::invalid_argument("polygon outline needs 3 to 512 vertices");
    }
    for (const auto& p : points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y)) {
            throw std::invalid_argument("polygon vertices must be finite");
        }
    }
    const std::size_t n = points.size();
    double signed_area2 = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        const auto a = points[i];
        const auto b = points[(i + 1) % n];
        if (dist2d(a, b) < 1e-6) {
            throw std::invalid_argument("polygon has a repeated vertex");
        }
        const auto c = points[(i + 2) % n];
        if (std::abs(cross2d(a, b, c)) < 1e-8 &&
            (b.x - a.x) * (c.x - b.x) + (b.y - a.y) * (c.y - b.y) < 0.0) {
            throw std::invalid_argument("polygon has overlapping adjacent edges");
        }
        for (std::size_t j = i + 1; j < n; ++j) {
            if (j == i + 1 || (i == 0 && j == n - 1)) continue;
            if (segments_intersect(a, b, points[j], points[(j + 1) % n])) {
                throw std::invalid_argument("polygon outline intersects itself");
            }
        }
        signed_area2 += a.x * b.y - b.x * a.y;
    }
    if (std::abs(signed_area2) < 1e-6) {
        throw std::invalid_argument("polygon has no area");
    }
    return points;
}

std::vector<std::array<std::size_t, 3>> triangulate_polygon(const Polygon2D& points) {
    const std::size_t n = points.size();
    double sign = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        const auto a = points[i];
        const auto b = points[(i + 1) % n];
        sign += a.x * b.y - b.x * a.y;
    }
    std::vector<std::size_t> remaining(n);
    for (std::size_t i = 0; i < n; ++i) remaining[i] = i;
    if (sign < 0.0) std::reverse(remaining.begin(), remaining.end());

    const auto orig = remaining;
    for (std::size_t idx : orig) {
        auto it = std::find(remaining.begin(), remaining.end(), idx);
        if (it == remaining.end() || remaining.size() <= 3) continue;
        const std::size_t j = static_cast<std::size_t>(it - remaining.begin());
        const std::size_t prev = remaining[(j + remaining.size() - 1) % remaining.size()];
        const std::size_t next = remaining[(j + 1) % remaining.size()];
        if (std::abs(cross2d(points[prev], points[idx], points[next])) < 1e-10) {
            remaining.erase(it);
        }
    }

    std::vector<std::array<std::size_t, 3>> result;
    while (remaining.size() > 3) {
        bool clipped = false;
        const std::size_t m = remaining.size();
        for (std::size_t j = 0; j < m; ++j) {
            const std::size_t a = remaining[(j + m - 1) % m];
            const std::size_t b = remaining[j];
            const std::size_t c = remaining[(j + 1) % m];
            if (cross2d(points[a], points[b], points[c]) <= 1e-10) continue;
            bool contains_other = false;
            for (std::size_t k : remaining) {
                if (k == a || k == b || k == c) continue;
                if (cross2d(points[a], points[b], points[k]) >= -1e-10 &&
                    cross2d(points[b], points[c], points[k]) >= -1e-10 &&
                    cross2d(points[c], points[a], points[k]) >= -1e-10) {
                    contains_other = true;
                    break;
                }
            }
            if (contains_other) continue;
            result.push_back({a, b, c});
            remaining.erase(remaining.begin() + static_cast<std::ptrdiff_t>(j));
            clipped = true;
            break;
        }
        if (!clipped) {
            throw std::invalid_argument("cannot triangulate polygon; remove redundant collinear vertices");
        }
    }
    if (remaining.size() == 3) {
        result.push_back({remaining[0], remaining[1], remaining[2]});
    }
    return result;
}

Polygon2D inset_outline(const Polygon2D& outline, double width) {
    const std::size_t n = outline.size();
    double signed_area = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        signed_area += outline[i].x * outline[(i + 1) % n].y - outline[(i + 1) % n].x * outline[i].y;
    }
    const double sign = (signed_area > 0.0) ? 1.0 : -1.0;

    Polygon2D inset;
    inset.reserve(n);
    for (std::size_t i = 0; i < n; ++i) {
        const auto a = outline[(i + n - 1) % n];
        const auto p = outline[i];
        const auto b = outline[(i + 1) % n];
        const double l1 = dist2d(a, p);
        const double l2 = dist2d(p, b);
        const btk::core::Vec2d n1{sign * (a.y - p.y) / l1, sign * (p.x - a.x) / l1};
        const btk::core::Vec2d n2{sign * (p.y - b.y) / l2, sign * (b.x - p.x) / l2};
        const double denom = 1.0 + n1.x * n2.x + n1.y * n2.y;
        if (denom < 1e-8) {
            throw std::invalid_argument("polygon border has an acute reversal; reduce the corner angle");
        }
        inset.push_back({p.x + width * (n1.x + n2.x) / denom, p.y + width * (n1.y + n2.y) / denom});
    }
    try {
        inset = validate_polygon(inset);
    } catch (const std::invalid_argument&) {
        throw std::invalid_argument("polygon border intersects itself; reduce border width");
    }
    bool valid = true;
    if (width >= 0.0) {
        for (const auto& p : inset) {
            if (!point_in_polygon(p, outline)) { valid = false; break; }
        }
    } else {
        for (const auto& p : outline) {
            if (!point_in_polygon(p, inset)) { valid = false; break; }
        }
    }
    if (!valid) {
        throw std::invalid_argument("polygon border leaves the outline; reduce border width");
    }
    return inset;
}

std::pair<Polygon2D, std::vector<BorderPatch>> bordered_outline(
    const Polygon2D& outline,
    double width,
    const std::map<std::size_t, std::pair<double, double>>& openings) {
    if (width == 0.0) return {outline, {}};
    const auto inset = inset_outline(outline, width);
    Polygon2D contour;
    std::vector<BorderPatch> patches;

    auto add_quad_patch = [&](const std::array<btk::core::Vec2d, 4>& pts,
                              const std::array<btk::core::Vec2d, 4>& uvs) {
        for (const auto& idx : {std::array<std::size_t, 3>{0, 1, 2}, std::array<std::size_t, 3>{0, 2, 3}}) {
            if (std::abs(cross2d(pts[idx[0]], pts[idx[1]], pts[idx[2]])) > 1e-10) {
                patches.push_back(BorderPatch{
                    {pts[idx[0]], pts[idx[1]], pts[idx[2]]},
                    {uvs[idx[0]], uvs[idx[1]], uvs[idx[2]]},
                });
            }
        }
    };
    auto add_tri_patch = [&](const std::array<btk::core::Vec2d, 3>& pts,
                             const std::array<btk::core::Vec2d, 3>& uvs) {
        if (std::abs(cross2d(pts[0], pts[1], pts[2])) > 1e-10) {
            patches.push_back(BorderPatch{pts, uvs});
        }
    };

    const std::size_t n = outline.size();
    double signed_area = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        signed_area += outline[i].x * outline[(i + 1) % n].y - outline[(i + 1) % n].x * outline[i].y;
    }
    const double sign = (signed_area > 0.0) ? 1.0 : -1.0;

    for (std::size_t k = 0; k < n; ++k) {
        const auto a = outline[k];
        const auto b = outline[(k + 1) % n];
        const auto ia = inset[k];
        const auto ib = inset[(k + 1) % n];
        contour.push_back(ia);
        const double length = dist2d(a, b);
        const btk::core::Vec2d e{(b.x - a.x) / length, (b.y - a.y) / length};
        const btk::core::Vec2d nv{-sign * e.y, sign * e.x};

        const auto oit = openings.find(k);
        if (oit == openings.end()) {
            add_quad_patch(
                {a, b, ib, ia},
                {{{0.0, 0.0}, {0.0, length / 5.0}, {width / 5.0, length / 5.0}, {width / 5.0, 0.0}}});
            continue;
        }
        const auto [lo, hi] = oit->second;
        if ((hi - lo) * length <= 2.0 * width) {
            throw std::invalid_argument("polygon border closes its port; reduce border width");
        }
        const btk::core::Vec2d left{a.x + e.x * lo * length, a.y + e.y * lo * length};
        const btk::core::Vec2d right{a.x + e.x * hi * length, a.y + e.y * hi * length};
        const btk::core::Vec2d ml{left.x + e.x * width, left.y + e.y * width};
        const btk::core::Vec2d mr{right.x - e.x * width, right.y - e.y * width};
        const btk::core::Vec2d il{ml.x + nv.x * width, ml.y + nv.y * width};
        const btk::core::Vec2d ir{mr.x + nv.x * width, mr.y + nv.y * width};
        if ((il.x - ia.x) * e.x + (il.y - ia.y) * e.y < -1e-6 ||
            (ib.x - ir.x) * e.x + (ib.y - ir.y) * e.y < -1e-6) {
            throw std::invalid_argument(
                "polygon port intrudes into an acute corner border miter; move the port away from the corner");
        }
        contour.push_back(il);
        contour.push_back(ml);
        contour.push_back(mr);
        contour.push_back(ir);
        add_quad_patch(
            {a, left, il, ia},
            {{{0.0, 0.0}, {0.0, lo * length / 5.0}, {width / 5.0, lo * length / 5.0}, {width / 5.0, 0.0}}});
        add_quad_patch(
            {right, b, ib, ir},
            {{{0.0, hi * length / 5.0}, {0.0, length / 5.0}, {width / 5.0, length / 5.0}, {width / 5.0, hi * length / 5.0}}});
        add_tri_patch(
            {left, ml, il},
            {{{0.0, 1.0}, {width / 5.0, 1.0}, {width / 5.0, 1.0 + width / 5.0}}});
        add_tri_patch(
            {right, mr, ir},
            {{{0.0, 1.0}, {width / 5.0, 1.0}, {width / 5.0, 1.0 + width / 5.0}}});
    }

    Polygon2D clean;
    for (std::size_t k = 0; k < contour.size(); ++k) {
        const auto prev = contour[(k + contour.size() - 1) % contour.size()];
        if (dist2d(contour[k], prev) > 1e-8) clean.push_back(contour[k]);
    }
    return {validate_polygon(clean), std::move(patches)};
}

std::array<btk::core::Vec2d, 3> platform_texture(
    const std::array<btk::core::Vec3d, 3>& vertices,
    const std::optional<std::array<btk::core::Vec2d, 3>>& uvs) {
    const auto& a = vertices[0];
    const auto& b = vertices[1];
    const auto& c = vertices[2];
    const auto ab = btk::core::v_sub(b, a);
    const auto ac = btk::core::v_sub(c, a);
    if (std::abs(ab.y) + std::abs(ac.y) < 1e-12) {
        if (uvs.has_value()) return *uvs;
        return {{{a.x / 5.0, a.z / 5.0}, {b.x / 5.0, b.z / 5.0}, {c.x / 5.0, c.z / 5.0}}};
    }
    if (!uvs.has_value()) {
        const double det = ab.x * ac.z - ab.z * ac.x;
        if (std::abs(det) < 1e-12) {
            return {{{a.x / 5.0, a.z / 5.0}, {b.x / 5.0, b.z / 5.0}, {c.x / 5.0, c.z / 5.0}}};
        }
        const double gx = (ab.y * ac.z - ab.z * ac.y) / det;
        const double gz = (ab.x * ac.y - ab.y * ac.x) / det;
        const double scale = std::hypot(1.0, gx);
        const double across = std::sqrt(1.0 + gx * gx + gz * gz) / scale;
        std::array<btk::core::Vec2d, 3> out{};
        for (std::size_t i = 0; i < 3; ++i) {
            out[i] = {
                (vertices[i].x * scale + vertices[i].z * gx * gz / scale) / 5.0,
                vertices[i].z * across / 5.0,
            };
        }
        return out;
    }
    const auto& uv = *uvs;
    const btk::core::Vec2d du{uv[1].x - uv[0].x, uv[1].y - uv[0].y};
    const btk::core::Vec2d dv{uv[2].x - uv[0].x, uv[2].y - uv[0].y};
    const double det = du.x * dv.y - du.y * dv.x;
    if (std::abs(det) < 1e-12) return uv;
    const btk::core::Vec3d tu{
        (ab.x * dv.y - ac.x * du.y) / det,
        (ab.y * dv.y - ac.y * du.y) / det,
        (ab.z * dv.y - ac.z * du.y) / det,
    };
    const btk::core::Vec3d tv{
        (ac.x * du.x - ab.x * dv.x) / det,
        (ac.y * du.x - ab.y * dv.x) / det,
        (ac.z * du.x - ab.z * dv.x) / det,
    };
    const double hz_u = std::hypot(tu.x, tu.z);
    const double hz_v = std::hypot(tv.x, tv.z);
    const double scale_u = (hz_u > 1e-12) ? (btk::core::v_len(tu) / hz_u) : 1.0;
    const double scale_v = (hz_v > 1e-12) ? (btk::core::v_len(tv) / hz_v) : 1.0;
    return {{
        {uv[0].x * scale_u, uv[0].y * scale_v},
        {uv[1].x * scale_u, uv[1].y * scale_v},
        {uv[2].x * scale_u, uv[2].y * scale_v},
    }};
}

void add_platform_triangle(
    btk::core::MeshBuilder& mesh,
    const std::array<btk::core::Vec3d, 3>& vertices,
    double depth,
    std::string_view material,
    const std::optional<std::array<btk::core::Vec2d, 3>>& uvs) {
    const auto tex = platform_texture(vertices, uvs);
    mesh.add_triangle(
        material,
        {0.0, 1.0, 0.0},
        {vertices[0], tex[0], std::nullopt},
        {vertices[1], tex[1], std::nullopt},
        {vertices[2], tex[2], std::nullopt});
    mesh.add_triangle(
        "Floor_Side",
        {0.0, -1.0, 0.0},
        {{vertices[0].x, vertices[0].y - depth, vertices[0].z}, tex[0], std::nullopt},
        {{vertices[1].x, vertices[1].y - depth, vertices[1].z}, tex[1], std::nullopt},
        {{vertices[2].x, vertices[2].y - depth, vertices[2].z}, tex[2], std::nullopt});
}

void add_platform_wall(
    btk::core::MeshBuilder& mesh,
    btk::core::Vec3d a,
    btk::core::Vec3d b,
    btk::core::Vec3d outward,
    double depth) {
    const double length = btk::core::v_dist(a, b) / 5.0;
    mesh.add_quad(
        "Floor_Side",
        outward,
        {a, {0.0, 0.0}, std::nullopt},
        {b, {0.0, length}, std::nullopt},
        {{b.x, b.y - depth, b.z}, {depth / 5.0, length}, std::nullopt},
        {{a.x, a.y - depth, a.z}, {depth / 5.0, 0.0}, std::nullopt});
}

} // namespace btk::kit
