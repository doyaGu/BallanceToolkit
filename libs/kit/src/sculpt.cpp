#include "btk/kit/sculpt.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace btk::kit {

namespace {

double check_finite(double v, const char* label) {
    if (!std::isfinite(v)) {
        throw std::invalid_argument(std::string(label) + " must be a finite number");
    }
    return v;
}

double req_num(yyjson_val* obj, const char* key, const char* label) {
    yyjson_val* v = yyjson_obj_get(obj, key);
    if (!v || !yyjson_is_num(v)) {
        throw std::invalid_argument(std::string(label) + " must be a finite number");
    }
    return check_finite(yyjson_get_num(v), label);
}

double opt_num(yyjson_val* obj, const char* key, double fallback, const char* label) {
    yyjson_val* v = yyjson_obj_get(obj, key);
    if (!v || yyjson_is_null(v)) return fallback;
    if (!yyjson_is_num(v)) {
        throw std::invalid_argument(std::string(label) + " must be a finite number");
    }
    return check_finite(yyjson_get_num(v), label);
}

int opt_int(yyjson_val* obj, const char* key, int fallback, const char* label) {
    yyjson_val* v = yyjson_obj_get(obj, key);
    if (!v || yyjson_is_null(v)) return fallback;
    if (!yyjson_is_int(v)) {
        throw std::invalid_argument(std::string(label) + " must be an integer");
    }
    return static_cast<int>(yyjson_get_sint(v));
}

bool opt_bool(yyjson_val* obj, const char* key, bool fallback, const char* label) {
    yyjson_val* v = yyjson_obj_get(obj, key);
    if (!v || yyjson_is_null(v)) return fallback;
    if (!yyjson_is_bool(v)) {
        throw std::invalid_argument(std::string(label) + " must be a boolean");
    }
    return yyjson_get_bool(v);
}

btk::core::Vec3d norm_vec(
    btk::core::Vec3d a,
    btk::core::Vec3d fallback = {0.0, 1.0, 0.0}) noexcept {
    const double len = btk::core::v_len(a);
    return (len > 1e-12) ? btk::core::v_scale(a, 1.0 / len) : fallback;
}

btk::core::Vec3d turn_y_opt(btk::core::Vec3d p, double yaw_deg) noexcept {
    if (std::fmod(yaw_deg, 360.0) == 0.0) return p;
    return btk::core::v_turn_y(p, yaw_deg);
}

btk::core::Vec3d json_vec3(yyjson_val* parent, const char* key, const char* label) {
    yyjson_val* v = yyjson_obj_get(parent, key);
    if (!v || !yyjson_is_arr(v) || yyjson_arr_size(v) != 3) {
        throw std::invalid_argument(std::string(label) + " must be a 3-number list");
    }
    auto get_d = [&](std::size_t i) {
        yyjson_val* el = yyjson_arr_get(v, i);
        if (!el || !yyjson_is_num(el)) {
            throw std::invalid_argument(std::string(label) + " must be a 3-number list");
        }
        return check_finite(yyjson_get_num(el), label);
    };
    return {get_d(0), get_d(1), get_d(2)};
}

std::pair<double, double> json_pair2(yyjson_val* v, const char* label) {
    if (!v || !yyjson_is_arr(v) || yyjson_arr_size(v) != 2) {
        throw std::invalid_argument(std::string(label) + " must be a 2-number list");
    }
    yyjson_val* e0 = yyjson_arr_get(v, 0);
    yyjson_val* e1 = yyjson_arr_get(v, 1);
    if (!e0 || !e1 || !yyjson_is_num(e0) || !yyjson_is_num(e1)) {
        throw std::invalid_argument(std::string(label) + " must be a 2-number list");
    }
    return {check_finite(yyjson_get_num(e0), label), check_finite(yyjson_get_num(e1), label)};
}

} // namespace

SculptProfile beveled_rect(double rx, double ry, double chamfer) {
    if (rx <= 0.0 || ry <= 0.0) {
        throw std::invalid_argument("profile half-extents must be positive");
    }
    if (chamfer < 0.0 || chamfer >= 1.0) {
        throw std::invalid_argument("chamfer must lie in [0, 1)");
    }
    if (chamfer == 0.0) {
        return {{-rx, -ry}, {rx, -ry}, {rx, ry}, {-rx, ry}};
    }
    const double c = 1.0 - chamfer;
    return {
        {-rx, -ry * c},
        {-rx * c, -ry},
        {rx * c, -ry},
        {rx, -ry * c},
        {rx, ry * c},
        {rx * c, ry},
        {-rx * c, ry},
        {-rx, ry * c},
    };
}

SculptMesh::SculptMesh(double uv_scale) : uv_scale_(uv_scale) {
    if (uv_scale <= 0.0) {
        throw std::invalid_argument("uv_scale must be positive");
    }
}

btk::core::Vec2d SculptMesh::box_uv(btk::core::Vec3d point, btk::core::Vec3d normal) const noexcept {
    const double ax = std::abs(normal.x);
    const double ay = std::abs(normal.y);
    const double az = std::abs(normal.z);
    if (ay >= ax && ay >= az) return {point.x * uv_scale_, point.z * uv_scale_};
    if (ax >= az) return {point.z * uv_scale_, point.y * uv_scale_};
    return {point.x * uv_scale_, point.y * uv_scale_};
}

void SculptMesh::add_triangle(
    std::string_view material,
    btk::core::Vec3d a,
    btk::core::Vec3d b,
    btk::core::Vec3d c,
    btk::core::Vec3d facing,
    const std::optional<std::array<btk::core::Vec2d, 3>>& uvs,
    const std::optional<std::array<btk::core::Vec3d, 3>>& normals) {
    const auto raw = btk::core::v_cross(btk::core::v_sub(b, a), btk::core::v_sub(c, a));
    if (btk::core::v_len(raw) <= 1e-10) return;
    const auto oriented = norm_vec(
        (btk::core::v_dot(raw, facing) >= 0.0) ? raw : btk::core::v_scale(raw, -1.0),
        norm_vec(facing));
    const auto uva = uvs.has_value() ? (*uvs)[0] : box_uv(a, oriented);
    const auto uvb = uvs.has_value() ? (*uvs)[1] : box_uv(b, oriented);
    const auto uvc = uvs.has_value() ? (*uvs)[2] : box_uv(c, oriented);
    mesh_.add_triangle(
        material,
        facing,
        {a, uva, normals ? (*normals)[0] : oriented},
        {b, uvb, normals ? (*normals)[1] : oriented},
        {c, uvc, normals ? (*normals)[2] : oriented});
    materials_.emplace(material);
    boxes_.push_back({
        std::min({a.x, b.x, c.x}),
        std::max({a.x, b.x, c.x}),
        std::min({a.y, b.y, c.y}),
        std::max({a.y, b.y, c.y}),
        std::min({a.z, b.z, c.z}),
        std::max({a.z, b.z, c.z}),
    });
}

void SculptMesh::add_quad(
    std::string_view material,
    btk::core::Vec3d a,
    btk::core::Vec3d b,
    btk::core::Vec3d c,
    btk::core::Vec3d d,
    btk::core::Vec3d facing,
    const std::optional<std::array<btk::core::Vec2d, 4>>& uvs) {
    if (!uvs.has_value()) {
        add_triangle(material, a, b, c, facing);
        add_triangle(material, a, c, d, facing);
    } else {
        add_triangle(material, a, b, c, facing, std::array<btk::core::Vec2d, 3>{(*uvs)[0], (*uvs)[1], (*uvs)[2]});
        add_triangle(material, a, c, d, facing, std::array<btk::core::Vec2d, 3>{(*uvs)[0], (*uvs)[2], (*uvs)[3]});
    }
}

void SculptMesh::add_box(
    std::string_view material,
    btk::core::Vec3d center,
    btk::core::Vec3d half,
    double yaw_deg) {
    if (!std::isfinite(half.x) || !std::isfinite(half.y) || !std::isfinite(half.z) ||
        half.x <= 0.0 || half.y <= 0.0 || half.z <= 0.0 ||
        !std::isfinite(center.x) || !std::isfinite(center.y) || !std::isfinite(center.z) ||
        !std::isfinite(yaw_deg)) {
        throw std::invalid_argument("box half-extents must be positive");
    }
    auto xf = [&](double lx, double ly, double lz) {
        const auto r = turn_y_opt({lx, ly, lz}, yaw_deg);
        return btk::core::Vec3d{center.x + r.x, center.y + r.y, center.z + r.z};
    };
    const std::array<btk::core::Vec3d, 8> pts = {{
        xf(-half.x, -half.y, -half.z),
        xf(half.x, -half.y, -half.z),
        xf(half.x, -half.y, half.z),
        xf(-half.x, -half.y, half.z),
        xf(-half.x, half.y, -half.z),
        xf(half.x, half.y, -half.z),
        xf(half.x, half.y, half.z),
        xf(-half.x, half.y, half.z),
    }};
    const std::array<std::pair<std::array<int, 4>, btk::core::Vec3d>, 6> faces = {{
        {{0, 3, 2, 1}, {0.0, -1.0, 0.0}},
        {{4, 5, 6, 7}, {0.0, 1.0, 0.0}},
        {{0, 1, 5, 4}, turn_y_opt({0.0, 0.0, -1.0}, yaw_deg)},
        {{2, 3, 7, 6}, turn_y_opt({0.0, 0.0, 1.0}, yaw_deg)},
        {{1, 2, 6, 5}, turn_y_opt({1.0, 0.0, 0.0}, yaw_deg)},
        {{3, 0, 4, 7}, turn_y_opt({-1.0, 0.0, 0.0}, yaw_deg)},
    }};
    for (const auto& [idx, out] : faces) {
        add_quad(
            material,
            pts[static_cast<std::size_t>(idx[0])],
            pts[static_cast<std::size_t>(idx[1])],
            pts[static_cast<std::size_t>(idx[2])],
            pts[static_cast<std::size_t>(idx[3])],
            out);
    }
}

void SculptMesh::add_cylinder(
    std::string_view material,
    btk::core::Vec3d start,
    btk::core::Vec3d end,
    double r0,
    std::optional<double> r1_opt,
    int sides,
    bool cap) {
    if (sides < 3) throw std::invalid_argument("cylinder sides must be at least 3");
    const double r1 = r1_opt.value_or(r0);
    if (!std::isfinite(r0) || !std::isfinite(r1) || r0 < 0.0 || r1 < 0.0 || (r0 <= 1e-6 && r1 <= 1e-6)) {
        throw std::invalid_argument("cylinder radii must be non-negative and not both zero");
    }
    const auto axis = btk::core::v_sub(end, start);
    const double len = btk::core::v_len(axis);
    if (len <= 1e-6) return;
    const auto t = btk::core::v_scale(axis, 1.0 / len);
    const btk::core::Vec3d ref = (std::abs(t.y) < 0.9)
        ? btk::core::Vec3d{0.0, 1.0, 0.0}
        : btk::core::Vec3d{1.0, 0.0, 0.0};
    const auto u = norm_vec(btk::core::v_cross(t, ref));
    const auto v = norm_vec(btk::core::v_cross(t, u));

    std::vector<btk::core::Vec3d> ring0, ring1;
    ring0.reserve(static_cast<std::size_t>(sides));
    ring1.reserve(static_cast<std::size_t>(sides));
    for (int k = 0; k < sides; ++k) {
        const double ang = 2.0 * std::numbers::pi * static_cast<double>(k) / static_cast<double>(sides);
        const auto radial = btk::core::v_add(btk::core::v_scale(u, std::cos(ang)), btk::core::v_scale(v, std::sin(ang)));
        ring0.push_back(btk::core::v_add(start, btk::core::v_scale(radial, r0)));
        ring1.push_back(btk::core::v_add(end, btk::core::v_scale(radial, r1)));
    }
    const auto mid = btk::core::v_scale(btk::core::v_add(start, end), 0.5);
    for (int k = 0; k < sides; ++k) {
        const int kn = (k + 1) % sides;
        const auto p0 = ring0[static_cast<std::size_t>(k)];
        const auto p1 = ring0[static_cast<std::size_t>(kn)];
        const auto q1 = ring1[static_cast<std::size_t>(kn)];
        const auto q0 = ring1[static_cast<std::size_t>(k)];
        const auto fmid = btk::core::v_scale(btk::core::v_add(btk::core::v_add(p0, p1), btk::core::v_add(q1, q0)), 0.25);
        add_quad(material, p0, p1, q1, q0, btk::core::v_sub(fmid, mid));
    }
    if (cap) {
        if (r0 > 1e-5) {
            for (int k = 0; k < sides; ++k) {
                add_triangle(
                    material, start, ring0[static_cast<std::size_t>(k)],
                    ring0[static_cast<std::size_t>((k + 1) % sides)], btk::core::v_scale(t, -1.0));
            }
        }
        if (r1 > 1e-5) {
            for (int k = 0; k < sides; ++k) {
                add_triangle(
                    material, end, ring1[static_cast<std::size_t>(k)],
                    ring1[static_cast<std::size_t>((k + 1) % sides)], t);
            }
        }
    }
}

void SculptMesh::add_ring_prism(
    std::string_view material,
    double y_bottom,
    double y_top,
    double r_in,
    double r_out,
    int segments,
    double phase_deg,
    std::pair<double, double> center) {
    if (segments < 3) throw std::invalid_argument("ring_prism segments must be at least 3");
    if (!std::isfinite(y_bottom) || !std::isfinite(y_top) || !std::isfinite(r_in) ||
        !std::isfinite(r_out) || !std::isfinite(phase_deg) ||
        !std::isfinite(center.first) || !std::isfinite(center.second) ||
        r_in <= 0.0 || r_out <= r_in || y_top <= y_bottom) {
        throw std::invalid_argument("ring_prism requires 0 < r_in < r_out and y_bottom < y_top");
    }
    const double cx = center.first;
    const double cz = center.second;
    const double phase = phase_deg * std::numbers::pi / 180.0;
    auto pt = [&](double r, double ang, double y) -> btk::core::Vec3d {
        return {cx + r * std::cos(ang), y, cz + r * std::sin(ang)};
    };
    for (int k = 0; k < segments; ++k) {
        const double a0 = phase + 2.0 * std::numbers::pi * static_cast<double>(k) / static_cast<double>(segments);
        const double a1 = phase + 2.0 * std::numbers::pi * static_cast<double>(k + 1) / static_cast<double>(segments);
        const double am = 0.5 * (a0 + a1);
        const btk::core::Vec3d out_dir{std::cos(am), 0.0, std::sin(am)};
        const btk::core::Vec3d in_dir{-out_dir.x, 0.0, -out_dir.z};

        const auto ib0 = pt(r_in, a0, y_bottom), ib1 = pt(r_in, a1, y_bottom);
        const auto it0 = pt(r_in, a0, y_top), it1 = pt(r_in, a1, y_top);
        const auto ob0 = pt(r_out, a0, y_bottom), ob1 = pt(r_out, a1, y_bottom);
        const auto ot0 = pt(r_out, a0, y_top), ot1 = pt(r_out, a1, y_top);

        add_quad(material, it0, ot0, ot1, it1, {0.0, 1.0, 0.0});
        add_quad(material, ib0, ib1, ob1, ob0, {0.0, -1.0, 0.0});
        add_quad(material, ob0, ob1, ot1, ot0, out_dir);
        add_quad(material, ib0, it0, it1, ib1, in_dir);
    }
}

void SculptMesh::add_bipyramid(
    std::string_view material,
    btk::core::Vec3d center,
    double radius,
    double half_height,
    int sides) {
    if (sides < 3 || !std::isfinite(radius) || !std::isfinite(half_height) ||
        radius <= 0.0 || half_height <= 0.0) {
        throw std::invalid_argument("bipyramid requires sides >= 3 and positive radius/half_height");
    }
    const btk::core::Vec3d top{center.x, center.y + half_height, center.z};
    const btk::core::Vec3d bot{center.x, center.y - half_height, center.z};
    std::vector<btk::core::Vec3d> ring;
    ring.reserve(static_cast<std::size_t>(sides));
    for (int k = 0; k < sides; ++k) {
        const double ang = 2.0 * std::numbers::pi * static_cast<double>(k) / static_cast<double>(sides);
        ring.push_back({center.x + radius * std::cos(ang), center.y, center.z + radius * std::sin(ang)});
    }
    for (int k = 0; k < sides; ++k) {
        const int kn = (k + 1) % sides;
        const auto mid_u = btk::core::v_scale(
            btk::core::v_add(btk::core::v_add(top, ring[static_cast<std::size_t>(k)]), ring[static_cast<std::size_t>(kn)]),
            1.0 / 3.0);
        add_triangle(material, top, ring[static_cast<std::size_t>(k)], ring[static_cast<std::size_t>(kn)], btk::core::v_sub(mid_u, center));
        const auto mid_d = btk::core::v_scale(
            btk::core::v_add(btk::core::v_add(bot, ring[static_cast<std::size_t>(k)]), ring[static_cast<std::size_t>(kn)]),
            1.0 / 3.0);
        add_triangle(material, bot, ring[static_cast<std::size_t>(kn)], ring[static_cast<std::size_t>(k)], btk::core::v_sub(mid_d, center));
    }
}

void SculptMesh::add_sweep(
    std::string_view material,
    const std::vector<btk::core::Vec3d>& spine,
    const std::function<SculptProfile(double)>& profile_fn,
    bool cap,
    std::optional<btk::core::Vec3d> reference) {
    std::vector<btk::core::Vec3d> clean;
    clean.reserve(spine.size());
    for (const auto& pt : spine) {
        if (clean.empty() || btk::core::v_len(btk::core::v_sub(pt, clean.back())) > 1e-6) {
            clean.push_back(pt);
        }
    }
    if (clean.size() < 2) return;

    const std::size_t n_pts = clean.size();
    std::vector<std::pair<btk::core::Vec3d, std::vector<btk::core::Vec3d>>> rings;
    rings.reserve(n_pts);

    for (std::size_t i = 0; i < n_pts; ++i) {
        const auto& pt = clean[i];
        btk::core::Vec3d t;
        if (i == 0) t = norm_vec(btk::core::v_sub(clean[1], clean[0]));
        else if (i + 1 == n_pts) t = norm_vec(btk::core::v_sub(clean[n_pts - 1], clean[n_pts - 2]));
        else t = norm_vec(btk::core::v_sub(clean[i + 1], clean[i - 1]));

        btk::core::Vec3d rad;
        if (reference.has_value()) {
            rad = norm_vec(*reference);
        } else {
            rad = {pt.x, 0.0, pt.z};
            if (std::hypot(rad.x, rad.z) < 1e-4) rad = {1.0, 0.0, 0.0};
            rad = norm_vec(rad);
        }
        auto side = btk::core::v_cross(t, rad);
        if (btk::core::v_len(side) < 1e-5) {
            const btk::core::Vec3d alt = (std::abs(t.y) < 0.9)
                ? btk::core::Vec3d{0.0, 1.0, 0.0}
                : btk::core::Vec3d{0.0, 0.0, 1.0};
            side = btk::core::v_cross(t, alt);
        }
        side = norm_vec(side);
        const auto out_n = norm_vec(btk::core::v_cross(side, t));
        const double frac = static_cast<double>(i) / static_cast<double>(std::max<std::size_t>(1, n_pts - 1));
        const auto pts_2d = profile_fn(frac);
        if (pts_2d.size() < 3) {
            throw std::invalid_argument("sweep profile needs at least 3 points");
        }
        std::vector<btk::core::Vec3d> ring;
        ring.reserve(pts_2d.size());
        for (const auto& [u, v] : pts_2d) {
            ring.push_back(btk::core::v_add(pt, btk::core::v_add(btk::core::v_scale(out_n, u), btk::core::v_scale(side, v))));
        }
        rings.emplace_back(pt, std::move(ring));
    }

    for (std::size_t i = 0; i + 1 < n_pts; ++i) {
        const auto& [c0, r0] = rings[i];
        const auto& [c1, r1] = rings[i + 1];
        const std::size_t m = r0.size();
        if (r1.size() != m) throw std::invalid_argument("sweep profile vertex count must remain constant");
        const auto mid_c = btk::core::v_scale(btk::core::v_add(c0, c1), 0.5);
        for (std::size_t k = 0; k < m; ++k) {
            const std::size_t kn = (k + 1) % m;
            const auto a = r0[k], b = r0[kn], c = r1[kn], d = r1[k];
            const auto mid_f = btk::core::v_scale(btk::core::v_add(btk::core::v_add(a, b), btk::core::v_add(c, d)), 0.25);
            add_quad(material, a, b, c, d, btk::core::v_sub(mid_f, mid_c));
        }
    }

    if (cap) {
        const auto& [c0, r0] = rings.front();
        const auto t0 = norm_vec(btk::core::v_sub(clean[0], clean[1]));
        for (std::size_t k = 0; k < r0.size(); ++k) {
            add_triangle(material, c0, r0[k], r0[(k + 1) % r0.size()], t0);
        }
        const auto& [c1, r1] = rings.back();
        const auto t1 = norm_vec(btk::core::v_sub(clean.back(), clean[clean.size() - 2]));
        for (std::size_t k = 0; k < r1.size(); ++k) {
            add_triangle(material, c1, r1[k], r1[(k + 1) % r1.size()], t1);
        }
    }
}

void SculptMesh::add_sweep(
    std::string_view material,
    const std::vector<btk::core::Vec3d>& spine,
    const SculptProfile& profile,
    bool cap,
    std::optional<btk::core::Vec3d> reference) {
    add_sweep(material, spine, [&](double) { return profile; }, cap, reference);
}

void SculptMesh::add_arch(
    std::string_view material,
    btk::core::Vec3d center,
    double span_radius,
    double height,
    std::pair<double, double> profile,
    int segments,
    double yaw_deg,
    double chamfer,
    bool cap) {
    if (!std::isfinite(span_radius) || !std::isfinite(height) || !std::isfinite(yaw_deg) ||
        !std::isfinite(chamfer) || span_radius <= 0.0 || height <= 0.0 || segments < 3) {
        throw std::invalid_argument("arch requires positive span_radius/height and segments >= 3");
    }
    std::vector<btk::core::Vec3d> spine;
    spine.reserve(static_cast<std::size_t>(segments + 1));
    for (int i = 0; i <= segments; ++i) {
        const double ang = std::numbers::pi * (1.0 - static_cast<double>(i) / static_cast<double>(segments));
        const auto rot = turn_y_opt({span_radius * std::cos(ang), height * std::sin(ang), 0.0}, yaw_deg);
        spine.push_back(btk::core::v_add(center, rot));
    }
    const auto ref = turn_y_opt({0.0, 0.0, 1.0}, yaw_deg);
    add_sweep(material, spine, beveled_rect(profile.first, profile.second, chamfer), cap, ref);
}

void SculptMesh::add_tunnel_shell(
    std::string_view material,
    btk::core::Vec3d start,
    btk::core::Vec3d end,
    double half_width,
    double wall_height,
    double arch_height,
    double thickness,
    int segments) {
    if (!std::isfinite(half_width) || !std::isfinite(wall_height) ||
        !std::isfinite(arch_height) || !std::isfinite(thickness) ||
        half_width <= 0.0 || thickness <= 0.0 || segments < 2) {
        throw std::invalid_argument("tunnel_shell requires positive half_width/thickness and segments >= 2");
    }
    if (wall_height < 0.0 || arch_height < 0.0 || (wall_height == 0.0 && arch_height == 0.0)) {
        throw std::invalid_argument("tunnel_shell requires positive wall_height or arch_height");
    }
    const auto axis = btk::core::v_sub(end, start);
    const double len = btk::core::v_len(axis);
    if (len <= 1e-6) return;
    const auto fwd = btk::core::v_scale(axis, 1.0 / len);
    const auto raw_right = btk::core::v_cross({0.0, 1.0, 0.0}, fwd);
    if (btk::core::v_len(raw_right) < 1e-5) {
        throw std::invalid_argument("tunnel_shell cannot run purely vertically");
    }
    const auto right = norm_vec(raw_right);
    const auto up = norm_vec(btk::core::v_cross(fwd, right));

    std::vector<std::pair<double, double>> inner, outer;
    if (wall_height > 0.0) {
        inner.emplace_back(-half_width, 0.0);
        outer.emplace_back(-(half_width + thickness), 0.0);
    }
    for (int i = 0; i <= segments; ++i) {
        const double ang = std::numbers::pi * (1.0 - static_cast<double>(i) / static_cast<double>(segments));
        const double ca = std::cos(ang), sa = std::sin(ang);
        inner.emplace_back(half_width * ca, wall_height + arch_height * sa);
        outer.emplace_back((half_width + thickness) * ca, wall_height + (arch_height + thickness) * sa);
    }
    if (wall_height > 0.0) {
        inner.emplace_back(half_width, 0.0);
        outer.emplace_back(half_width + thickness, 0.0);
    }

    auto to_world = [&](btk::core::Vec3d origin, std::pair<double, double> uv) {
        return btk::core::v_add(origin, btk::core::v_add(btk::core::v_scale(right, uv.first), btk::core::v_scale(up, uv.second)));
    };
    const std::size_t n = inner.size();
    std::vector<btk::core::Vec3d> in_a(n), in_b(n), out_a(n), out_b(n);
    for (std::size_t i = 0; i < n; ++i) {
        in_a[i] = to_world(start, inner[i]);
        in_b[i] = to_world(end, inner[i]);
        out_a[i] = to_world(start, outer[i]);
        out_b[i] = to_world(end, outer[i]);
    }
    for (std::size_t k = 0; k + 1 < n; ++k) {
        const auto d_mid = btk::core::v_sub(btk::core::v_add(out_a[k], out_a[k + 1]), btk::core::v_add(in_a[k], in_a[k + 1]));
        add_quad(material, out_a[k], out_a[k + 1], out_b[k + 1], out_b[k], d_mid);
        add_quad(material, in_a[k], in_b[k], in_b[k + 1], in_a[k + 1], btk::core::v_scale(d_mid, -1.0));
        add_quad(material, in_a[k], in_a[k + 1], out_a[k + 1], out_a[k], btk::core::v_scale(fwd, -1.0));
        add_quad(material, in_b[k], out_b[k], out_b[k + 1], in_b[k + 1], fwd);
    }
    add_quad(material, in_a.front(), out_a.front(), out_b.front(), in_b.front(), btk::core::v_scale(up, -1.0));
    add_quad(material, in_a.back(), in_b.back(), out_b.back(), out_a.back(), btk::core::v_scale(up, -1.0));
}

uint32_t SculptMesh::write(const std::filesystem::path& path) const {
    mesh_.write_obj(path);
    return mesh_.face_count();
}

SculptMesh build_sculpt_from_spec(yyjson_val* parts_arr, double uv_scale) {
    if (!parts_arr || !yyjson_is_arr(parts_arr) || yyjson_arr_size(parts_arr) == 0) {
        throw std::invalid_argument("prop parts must be a non-empty list");
    }
    SculptMesh mesh(uv_scale);
    std::size_t idx, max;
    yyjson_val* raw;
    yyjson_arr_foreach(parts_arr, idx, max, raw) {
        if (!yyjson_is_obj(raw) || yyjson_obj_size(raw) != 1) {
            throw std::invalid_argument("prop part #" + std::to_string(idx) + " must be a single-key object");
        }
        yyjson_obj_iter it = yyjson_obj_iter_with(raw);
        yyjson_val* k = yyjson_obj_iter_next(&it);
        yyjson_val* cfg = yyjson_obj_iter_get_val(k);
        const std::string_view kind(yyjson_get_str(k), yyjson_get_len(k));
        if (!cfg || !yyjson_is_obj(cfg)) {
            throw std::invalid_argument("prop part #" + std::to_string(idx) + " requires object config");
        }
        const auto mat_opt = btk::core::json_str(cfg, "material");
        if (!mat_opt.has_value()) {
            throw std::invalid_argument("prop part #" + std::to_string(idx) + " requires a string material");
        }
        const std::string_view mat = *mat_opt;

        if (kind == "cage") {
            RibCage cage{req_num(cfg, "length", "cage.length"), req_num(cfg, "radius", "cage.radius"),
                         req_num(cfg, "thickness", "cage.thickness")};
            cage.waist = opt_num(cfg, "waist", 0, "cage.waist");
            cage.flare = opt_num(cfg, "flare", 0, "cage.flare");
            cage.wave = opt_num(cfg, "wave", 0, "cage.wave");
            cage.twist = opt_num(cfg, "twist", 0, "cage.twist");
            cage.phase = opt_num(cfg, "phase", 0, "cage.phase");
            cage.ribs = opt_int(cfg, "ribs", cage.ribs, "cage.ribs");
            cage.bays = opt_int(cfg, "bays", cage.bays, "cage.bays");
            cage.lobes = opt_int(cfg, "lobes", cage.lobes, "cage.lobes");
            cage.open = opt_int(cfg, "open", 0, "cage.open");
            mesh.add_cage(mat, core::json_str(cfg, "rim").value_or(mat),
                          json_vec3(cfg, "center", "cage.center"), json_vec3(cfg, "axis", "cage.axis"), cage);
        } else if (kind == "knot") {
            const double width = req_num(cfg, "width", "knot.width");
            TorusKnot knot{req_num(cfg, "major", "knot.major"), req_num(cfg, "orbit", "knot.orbit"),
                           width, opt_num(cfg, "height", width, "knot.height")};
            knot.p = opt_int(cfg, "p", knot.p, "knot.p");
            knot.q = opt_int(cfg, "q", knot.q, "knot.q");
            knot.twists = opt_int(cfg, "twists", knot.twists, "knot.twists");
            knot.segments = opt_int(cfg, "segments", knot.segments, "knot.segments");
            knot.sides = opt_int(cfg, "sides", knot.sides, "knot.sides");
            knot.repeats = opt_int(cfg, "repeats", knot.repeats, "knot.repeats");
            knot.phase = opt_num(cfg, "phase", 0, "knot.phase");
            knot.opening = opt_num(cfg, "opening", 0, "knot.opening");
            knot.opening_angle = opt_num(cfg, "opening_angle", 180, "knot.opening_angle");
            mesh.add_knot(mat, core::json_str(cfg, "trim").value_or(mat),
                          json_vec3(cfg, "center", "knot.center"), json_vec3(cfg, "axis", "knot.axis"), knot);
        } else if (kind == "panel") {
            std::vector<core::Vec2d> points;
            size_t i, n;
            yyjson_val* item;
            yyjson_arr_foreach(yyjson_obj_get(cfg, "outline"), i, n, item) {
                auto [x, y] = json_pair2(item, "panel.outline");
                points.push_back({x, y});
            }
            auto edge = core::json_str(cfg, "edge");
            if (yyjson_obj_get(cfg, "edge") && (!edge || edge->empty()))
                throw std::invalid_argument("expected panel edge material");
            mesh.add_panel(mat, edge.value_or(mat), json_vec3(cfg, "center", "panel.center"),
                           json_vec3(cfg, "normal", "panel.normal"), json_vec3(cfg, "right", "panel.right"),
                           points, req_num(cfg, "thickness", "panel.thickness"),
                           opt_num(cfg, "bevel", 0, "panel.bevel"));
        } else if (kind == "lathe") {
            SculptProfile profile;
            std::vector<std::string> bands;
            size_t i, n;
            yyjson_val* item;
            yyjson_arr_foreach(yyjson_obj_get(cfg,"profile"),i,n,item)
                profile.push_back(json_pair2(item,"lathe.profile"));
            if (auto list = yyjson_obj_get(cfg,"bands")) {
                if (!yyjson_arr_size(list)) throw std::invalid_argument("expected lathe bands");
                yyjson_arr_foreach(list,i,n,item) {
                    if (!yyjson_get_len(item) || !yyjson_is_str(item))
                        throw std::invalid_argument("expected lathe band material");
                    bands.emplace_back(yyjson_get_str(item),yyjson_get_len(item));
                }
            }
            mesh.add_lathe(mat, json_vec3(cfg,"center","lathe.center"),
                           yyjson_obj_get(cfg,"axis") ? json_vec3(cfg,"axis","lathe.axis") : core::Vec3d{0,1,0},
                           profile,opt_int(cfg,"sides",24,"lathe.sides"),
                           opt_int(cfg,"repeats",1,"lathe.repeats"),opt_num(cfg,"crease",35,"lathe.crease"),bands);
        } else if (kind == "box") {
            mesh.add_box(
                mat,
                json_vec3(cfg, "center", "box.center"),
                json_vec3(cfg, "half", "box.half"),
                opt_num(cfg, "yaw", 0.0, "box.yaw"));
        } else if (kind == "cylinder") {
            yyjson_val* rv = yyjson_obj_get(cfg, "radius");
            double r0 = 0.0;
            std::optional<double> r1;
            if (rv && yyjson_is_arr(rv) && yyjson_arr_size(rv) == 2) {
                auto p = json_pair2(rv, "cylinder.radius");
                r0 = p.first;
                r1 = p.second;
            } else if (rv && yyjson_is_num(rv)) {
                r0 = check_finite(yyjson_get_num(rv), "cylinder.radius");
            } else {
                throw std::invalid_argument("cylinder.radius must be a finite number or 2-number list");
            }
            mesh.add_cylinder(
                mat,
                json_vec3(cfg, "from", "cylinder.from"),
                json_vec3(cfg, "to", "cylinder.to"),
                r0, r1,
                opt_int(cfg, "sides", 8, "cylinder.sides"),
                opt_bool(cfg, "cap", true, "cylinder.cap"));
        } else if (kind == "ring") {
            std::pair<double, double> center{0.0, 0.0};
            if (yyjson_val* cv = yyjson_obj_get(cfg, "center"); cv && !yyjson_is_null(cv)) {
                center = json_pair2(cv, "ring.center");
            }
            mesh.add_ring_prism(
                mat,
                req_num(cfg, "y_bottom", "ring.y_bottom"),
                req_num(cfg, "y_top", "ring.y_top"),
                req_num(cfg, "r_in", "ring.r_in"),
                req_num(cfg, "r_out", "ring.r_out"),
                opt_int(cfg, "segments", 24, "ring.segments"),
                opt_num(cfg, "phase", 0.0, "ring.phase"),
                center);
        } else if (kind == "bipyramid") {
            mesh.add_bipyramid(
                mat,
                json_vec3(cfg, "center", "bipyramid.center"),
                req_num(cfg, "radius", "bipyramid.radius"),
                req_num(cfg, "half_height", "bipyramid.half_height"),
                opt_int(cfg, "sides", 8, "bipyramid.sides"));
        } else if (kind == "arch") {
            std::pair<double, double> prof{1.0, 1.0};
            if (yyjson_val* pv = yyjson_obj_get(cfg, "profile"); pv && !yyjson_is_null(pv)) {
                prof = json_pair2(pv, "arch.profile");
            }
            mesh.add_arch(
                mat,
                json_vec3(cfg, "center", "arch.center"),
                req_num(cfg, "span_radius", "arch.span_radius"),
                req_num(cfg, "height", "arch.height"),
                prof,
                opt_int(cfg, "segments", 18, "arch.segments"),
                opt_num(cfg, "yaw", 0.0, "arch.yaw"),
                opt_num(cfg, "chamfer", 0.35, "arch.chamfer"),
                opt_bool(cfg, "cap", true, "arch.cap"));
        } else if (kind == "sweep") {
            yyjson_val* sv = yyjson_obj_get(cfg, "spine");
            if (!sv || !yyjson_is_arr(sv) || yyjson_arr_size(sv) == 0) {
                throw std::invalid_argument("sweep.spine must be a non-empty array");
            }
            std::vector<btk::core::Vec3d> spine;
            std::size_t si, sm;
            yyjson_val* sp;
            yyjson_arr_foreach(sv, si, sm, sp) {
                if (!yyjson_is_arr(sp) || yyjson_arr_size(sp) != 3) {
                    throw std::invalid_argument("sweep.spine[] must be a 3-number list");
                }
                yyjson_val* e0 = yyjson_arr_get(sp, 0);
                yyjson_val* e1 = yyjson_arr_get(sp, 1);
                yyjson_val* e2 = yyjson_arr_get(sp, 2);
                if (!e0 || !e1 || !e2 || !yyjson_is_num(e0) || !yyjson_is_num(e1) || !yyjson_is_num(e2)) {
                    throw std::invalid_argument("sweep.spine[] must be a 3-number list");
                }
                spine.push_back({
                    check_finite(yyjson_get_num(e0), "sweep.spine[]"),
                    check_finite(yyjson_get_num(e1), "sweep.spine[]"),
                    check_finite(yyjson_get_num(e2), "sweep.spine[]"),
                });
            }
            yyjson_val* pv = yyjson_obj_get(cfg, "profile");
            if (!pv || !yyjson_is_arr(pv) || yyjson_arr_size(pv) == 0) {
                throw std::invalid_argument("sweep.profile must be a non-empty array");
            }
            SculptProfile prof;
            if (yyjson_arr_size(pv) == 2 && yyjson_is_num(yyjson_arr_get(pv, 0)) && yyjson_is_num(yyjson_arr_get(pv, 1))) {
                prof = beveled_rect(
                    check_finite(yyjson_get_num(yyjson_arr_get(pv, 0)), "sweep.profile"),
                    check_finite(yyjson_get_num(yyjson_arr_get(pv, 1)), "sweep.profile"),
                    opt_num(cfg, "chamfer", 0.35, "sweep.chamfer"));
            } else {
                std::size_t pi, pm;
                yyjson_val* pp;
                yyjson_arr_foreach(pv, pi, pm, pp) {
                    prof.push_back(json_pair2(pp, "sweep.profile[]"));
                }
            }
            std::optional<btk::core::Vec3d> ref;
            if (yyjson_obj_get(cfg, "reference")) ref = json_vec3(cfg, "reference", "sweep.reference");
            mesh.add_sweep(mat, spine, prof, opt_bool(cfg, "cap", true, "sweep.cap"), ref);
        } else if (kind == "tunnel") {
            mesh.add_tunnel_shell(
                mat,
                json_vec3(cfg, "from", "tunnel.from"),
                json_vec3(cfg, "to", "tunnel.to"),
                req_num(cfg, "half_width", "tunnel.half_width"),
                opt_num(cfg, "wall_height", 4.0, "tunnel.wall_height"),
                opt_num(cfg, "arch_height", 6.0, "tunnel.arch_height"),
                opt_num(cfg, "thickness", 1.0, "tunnel.thickness"),
                opt_int(cfg, "segments", 12, "tunnel.segments"));
        } else {
            throw std::invalid_argument("unknown prop part kind: " + std::string(kind));
        }
    }
    return mesh;
}

} // namespace btk::kit
