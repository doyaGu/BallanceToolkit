#include "btk/rooms/primitives.hpp"

#include <algorithm>
#include <cmath>

namespace btk::rooms {

namespace {

bool is_directional_mat(std::string_view mat) noexcept {
    return mat == "Floor_Top_Flat" || mat == "Floor_Top_Profile" || mat == "Floor_Top_ProfileFlat";
}

void emit_vertical_side_quad(
    btk::core::MeshBuilder& mesh,
    std::string_view side_mat,
    btk::core::Vec3d normal,
    double ax, double az,
    double bx, double bz,
    double y0, double y1,
    double along0, double along1,
    double uv_scale) {
    btk::core::Vec2d u0{}, u1{}, u2{}, u3{};
    if (side_mat == "Floor_Side") {
        const double u_top = 0.0;
        const double u_bot = std::min(0.99, (y1 - y0) * uv_scale);
        const double v0 = along0 * uv_scale;
        const double v1 = along1 * uv_scale;
        u0 = {u_bot, v0};
        u1 = {u_top, v0};
        u2 = {u_top, v1};
        u3 = {u_bot, v1};
    } else {
        u0 = {along0 * uv_scale, y0 * uv_scale};
        u1 = {along0 * uv_scale, y1 * uv_scale};
        u2 = {along1 * uv_scale, y1 * uv_scale};
        u3 = {along1 * uv_scale, y0 * uv_scale};
    }
    mesh.add_quad(
        side_mat, normal,
        {{ax, y0, az}, u0, normal},
        {{ax, y1, az}, u1, normal},
        {{bx, y1, bz}, u2, normal},
        {{bx, y0, bz}, u3, normal});
}

void emit_box_bottom_and_sides(
    btk::core::MeshBuilder& mesh,
    double x0, double x1,
    double y0, double y1,
    double z0, double z1,
    std::string_view side_mat,
    std::optional<std::string_view> bottom_mat,
    double uv_scale) {
    const std::string_view bmat = bottom_mat.value_or(side_mat);
    const btk::core::Vec3d dn{0.0, -1.0, 0.0};
    mesh.add_quad(
        bmat, dn,
        {{x0, y0, z0}, {x0 * uv_scale, z0 * uv_scale}, dn},
        {{x1, y0, z0}, {x1 * uv_scale, z0 * uv_scale}, dn},
        {{x1, y0, z1}, {x1 * uv_scale, z1 * uv_scale}, dn},
        {{x0, y0, z1}, {x0 * uv_scale, z1 * uv_scale}, dn});

    emit_vertical_side_quad(mesh, side_mat, {0, 0, -1}, x0, z0, x1, z0, y0, y1, x0, x1, uv_scale);
    emit_vertical_side_quad(mesh, side_mat, {0, 0, 1}, x1, z1, x0, z1, y0, y1, x1, x0, uv_scale);
    emit_vertical_side_quad(mesh, side_mat, {-1, 0, 0}, x0, z1, x0, z0, y0, y1, z1, z0, uv_scale);
    emit_vertical_side_quad(mesh, side_mat, {1, 0, 0}, x1, z0, x1, z1, y0, y1, z0, z1, uv_scale);
}

double u_from_edge(double coord, double edge, double far, double repeat) noexcept {
    const double dist = far - edge;
    if (std::abs(dist) <= 1e-6) return 0.0;
    const double span = std::max(repeat, std::abs(dist) / 0.98);
    return dist > 0.0 ? (coord - edge) / span : (edge - coord) / span;
}

} // namespace

void add_textured_box(
    btk::core::MeshBuilder& mesh,
    double x0, double x1,
    double y0, double y1,
    double z0, double z1,
    std::string_view top_mat,
    std::string_view side_mat,
    std::optional<std::string_view> bottom_mat,
    double uv_scale,
    std::vector<SolidBox>* solids,
    std::string_view label,
    std::string_view top_uv_axis) {
    if (x1 - x0 <= 1e-6 || y1 - y0 <= 1e-6 || z1 - z0 <= 1e-6) return;
    if (solids) solids->push_back(SolidBox{x0, x1, y0, y1, z0, z1, std::string(label)});

    auto top_uv = [&](double x, double z) -> btk::core::Vec2d {
        if (top_uv_axis == "x") return {(z - z0) / (z1 - z0), x * uv_scale};
        if (top_uv_axis == "z") return {(x - x0) / (x1 - x0), z * uv_scale};
        return {x * uv_scale, z * uv_scale};
    };
    const btk::core::Vec3d up{0.0, 1.0, 0.0};
    mesh.add_quad(
        top_mat, up,
        {{x0, y1, z0}, top_uv(x0, z0), up},
        {{x0, y1, z1}, top_uv(x0, z1), up},
        {{x1, y1, z1}, top_uv(x1, z1), up},
        {{x1, y1, z0}, top_uv(x1, z0), up});
    emit_box_bottom_and_sides(mesh, x0, x1, y0, y1, z0, z1, side_mat, bottom_mat, uv_scale);
}

void add_bordered_floor_box(
    btk::core::MeshBuilder& mesh,
    double x0, double x1,
    double y0, double y1,
    double z0, double z1,
    const std::set<std::string>& bordered_sides,
    const std::map<std::string, double>& wall_insets,
    std::string_view interior_mat,
    std::string_view border_mat,
    std::string_view flat_mat,
    std::string_view side_mat,
    double uv_scale,
    char travel_axis,
    std::vector<SolidBox>* solids,
    std::string_view label) {
    if (x1 - x0 <= 1e-6 || y1 - y0 <= 1e-6 || z1 - z0 <= 1e-6) return;
    if (bordered_sides.empty()) {
        add_textured_box(mesh, x0, x1, y0, y1, z0, z1, interior_mat, side_mat, std::nullopt, uv_scale, solids, label);
        return;
    }
    if (solids) solids->push_back(SolidBox{x0, x1, y0, y1, z0, z1, std::string(label)});

    auto inset_of = [&](const std::string& k) {
        auto it = wall_insets.find(k);
        return it == wall_insets.end() ? 0.0 : std::max(0.0, it->second);
    };
    const double vx0 = std::min(x1, x0 + inset_of("-x"));
    const double vx1 = std::max(vx0, x1 - inset_of("+x"));
    const double vz0 = std::min(z1, z0 + inset_of("-z"));
    const double vz1 = std::max(vz0, z1 - inset_of("+z"));
    const double repeat = 1.0 / std::max(1e-9, uv_scale);
    const btk::core::Vec3d up{0.0, 1.0, 0.0};

    auto border_uv = [&](std::string_view side, double x, double z) -> btk::core::Vec2d {
        if (side == "-x") return {u_from_edge(x, vx0, x1, repeat), z * uv_scale};
        if (side == "+x") return {u_from_edge(x, vx1, x0, repeat), z * uv_scale};
        if (side == "-z") return {u_from_edge(z, vz0, z1, repeat), x * uv_scale};
        return {u_from_edge(z, vz1, z0, repeat), x * uv_scale};
    };

    auto emit_single_border = [&](std::string_view side) {
        mesh.add_quad(
            border_mat, up,
            {{x0, y1, z0}, border_uv(side, x0, z0), up},
            {{x0, y1, z1}, border_uv(side, x0, z1), up},
            {{x1, y1, z1}, border_uv(side, x1, z1), up},
            {{x1, y1, z0}, border_uv(side, x1, z0), up});
    };
    auto emit_flat_across = [&](char across) {
        if (across == 'x' && vx1 - vx0 > 1e-5) {
            auto uv = [&](double x, double z) -> btk::core::Vec2d { return {(x - vx0) / (vx1 - vx0), z * uv_scale}; };
            mesh.add_quad(flat_mat, up, {{x0, y1, z0}, uv(x0, z0), up}, {{x0, y1, z1}, uv(x0, z1), up},
                          {{x1, y1, z1}, uv(x1, z1), up}, {{x1, y1, z0}, uv(x1, z0), up});
        } else if (across == 'z' && vz1 - vz0 > 1e-5) {
            auto uv = [&](double x, double z) -> btk::core::Vec2d { return {(z - vz0) / (vz1 - vz0), x * uv_scale}; };
            mesh.add_quad(flat_mat, up, {{x0, y1, z0}, uv(x0, z0), up}, {{x0, y1, z1}, uv(x0, z1), up},
                          {{x1, y1, z1}, uv(x1, z1), up}, {{x1, y1, z0}, uv(x1, z0), up});
        } else {
            mesh.add_quad(interior_mat, up,
                          {{x0, y1, z0}, {x0 * uv_scale, z0 * uv_scale}, up},
                          {{x0, y1, z1}, {x0 * uv_scale, z1 * uv_scale}, up},
                          {{x1, y1, z1}, {x1 * uv_scale, z1 * uv_scale}, up},
                          {{x1, y1, z0}, {x1 * uv_scale, z0 * uv_scale}, up});
        }
    };

    const bool nx = bordered_sides.contains("-x");
    const bool px = bordered_sides.contains("+x");
    const bool nz = bordered_sides.contains("-z");
    const bool pz = bordered_sides.contains("+z");
    const std::size_t n = bordered_sides.size();

    if (n == 1) {
        emit_single_border(*bordered_sides.begin());
    } else if (n == 2 && ((nx && px) || (nz && pz))) {
        emit_flat_across((nx && px) ? 'x' : 'z');
    } else if (n == 2) {
        const double w = x1 - x0, d = z1 - z0;
        const bool is_sw = nx && nz;
        const bool is_ne = px && pz;
        if ((!is_sw && !is_ne) || std::max(w, d) > 2.0 * std::min(w, d)) {
            const std::string_view xs = nx ? "-x" : "+x";
            const std::string_view zs = nz ? "-z" : "+z";
            if (std::max(w, d) > 2.0 * std::min(w, d)) {
                emit_single_border(d > w ? xs : zs);
            } else {
                emit_single_border(inset_of(std::string(zs)) >= inset_of(std::string(xs)) ? zs : xs);
            }
        } else if (is_sw) {
            // Exact 2-triangle split T0=(p00,p01,p11) uses -x, T1=(p00,p11,p10) uses -z
            mesh.add_triangle(border_mat, up,
                              {{x0, y1, z0}, border_uv("-x", x0, z0), up},
                              {{x0, y1, z1}, border_uv("-x", x0, z1), up},
                              {{x1, y1, z1}, border_uv("-x", x1, z1), up});
            mesh.add_triangle(border_mat, up,
                              {{x0, y1, z0}, border_uv("-z", x0, z0), up},
                              {{x1, y1, z1}, border_uv("-z", x1, z1), up},
                              {{x1, y1, z0}, border_uv("-z", x1, z0), up});
        } else {
            // NE: T0=(p00,p01,p11) uses +z, T1=(p00,p11,p10) uses +x
            mesh.add_triangle(border_mat, up,
                              {{x0, y1, z0}, border_uv("+z", x0, z0), up},
                              {{x0, y1, z1}, border_uv("+z", x0, z1), up},
                              {{x1, y1, z1}, border_uv("+z", x1, z1), up});
            mesh.add_triangle(border_mat, up,
                              {{x0, y1, z0}, border_uv("+x", x0, z0), up},
                              {{x1, y1, z1}, border_uv("+x", x1, z1), up},
                              {{x1, y1, z0}, border_uv("+x", x1, z0), up});
        }
    } else if (n == 3) {
        emit_flat_across((nx && px) ? 'x' : 'z');
    } else {
        emit_flat_across(travel_axis == 'z' ? 'x' : 'z');
    }

    emit_box_bottom_and_sides(mesh, x0, x1, y0, y1, z0, z1, side_mat, std::nullopt, uv_scale);
}

void add_convex_quad_prism(
    btk::core::MeshBuilder& mesh,
    std::array<std::pair<double, double>, 4> pts_xz,
    double y0, double y1,
    std::string_view top_mat,
    std::string_view side_mat,
    double uv_scale,
    std::vector<SolidBox>* solids,
    std::string_view label) {
    if (y1 - y0 <= 1e-6) return;
    double area2 = 0.0;
    double x0 = 1e30, x1 = -1e30, z0 = 1e30, z1 = -1e30;
    for (int i = 0; i < 4; ++i) {
        const auto [ax, az] = pts_xz[i];
        const auto [bx, bz] = pts_xz[(i + 1) % 4];
        area2 += ax * bz - bx * az;
        x0 = std::min(x0, ax); x1 = std::max(x1, ax);
        z0 = std::min(z0, az); z1 = std::max(z1, az);
    }
    if (area2 <= 0.0) std::reverse(pts_xz.begin(), pts_xz.end());
    if (solids) solids->push_back(SolidBox{x0, x1, y0, y1, z0, z1, std::string(label)});

    const btk::core::Vec3d up{0, 1, 0}, dn{0, -1, 0};
    mesh.add_quad(
        top_mat, up,
        {{pts_xz[0].first, y1, pts_xz[0].second}, {pts_xz[0].first * uv_scale, pts_xz[0].second * uv_scale}, up},
        {{pts_xz[1].first, y1, pts_xz[1].second}, {pts_xz[1].first * uv_scale, pts_xz[1].second * uv_scale}, up},
        {{pts_xz[2].first, y1, pts_xz[2].second}, {pts_xz[2].first * uv_scale, pts_xz[2].second * uv_scale}, up},
        {{pts_xz[3].first, y1, pts_xz[3].second}, {pts_xz[3].first * uv_scale, pts_xz[3].second * uv_scale}, up});
    mesh.add_quad(
        side_mat, dn,
        {{pts_xz[3].first, y0, pts_xz[3].second}, {pts_xz[3].first * uv_scale, pts_xz[3].second * uv_scale}, dn},
        {{pts_xz[2].first, y0, pts_xz[2].second}, {pts_xz[2].first * uv_scale, pts_xz[2].second * uv_scale}, dn},
        {{pts_xz[1].first, y0, pts_xz[1].second}, {pts_xz[1].first * uv_scale, pts_xz[1].second * uv_scale}, dn},
        {{pts_xz[0].first, y0, pts_xz[0].second}, {pts_xz[0].first * uv_scale, pts_xz[0].second * uv_scale}, dn});
    for (int i = 0; i < 4; ++i) {
        const auto [ax, az] = pts_xz[i];
        const auto [bx, bz] = pts_xz[(i + 1) % 4];
        const double ex = bx - ax, ez = bz - az;
        const double elen = std::hypot(ex, ez);
        if (elen <= 1e-9) continue;
        emit_vertical_side_quad(mesh, side_mat, {ez / elen, 0.0, -ex / elen}, ax, az, bx, bz, y0, y1, 0.0, elen, uv_scale);
    }
}

std::vector<MeshOverlap> check_mesh_overlaps(const std::vector<SolidBox>& solids, double eps) {
    std::vector<MeshOverlap> out;
    for (std::size_t i = 0; i < solids.size(); ++i) {
        for (std::size_t j = i + 1; j < solids.size(); ++j) {
            const double ox = std::min(solids[i].x1, solids[j].x1) - std::max(solids[i].x0, solids[j].x0);
            const double oy = std::min(solids[i].y1, solids[j].y1) - std::max(solids[i].y0, solids[j].y0);
            const double oz = std::min(solids[i].z1, solids[j].z1) - std::max(solids[i].z0, solids[j].z0);
            if (ox > eps && oy > eps && oz > eps) {
                out.push_back(MeshOverlap{solids[i].label, solids[j].label, ox, oy, oz});
            }
        }
    }
    return out;
}

void add_oriented_box(
    btk::core::MeshBuilder& mesh,
    double ox, double oz,
    double dx, double dz,
    double a0, double a1,
    double y0, double y1,
    double c0, double c1,
    std::string_view top_mat,
    std::string_view side_mat,
    std::vector<SolidBox>* solids,
    std::string_view label) {
    const double rx = dz, rz = -dx;
    double x0 = 1e30, x1 = -1e30, z0 = 1e30, z1 = -1e30;
    for (double a : {a0, a1}) {
        for (double c : {c0, c1}) {
            const double px = ox + dx * a + rx * c;
            const double pz = oz + dz * a + rz * c;
            x0 = std::min(x0, px); x1 = std::max(x1, px);
            z0 = std::min(z0, pz); z1 = std::max(z1, pz);
        }
    }
    const std::string_view axis = is_directional_mat(top_mat)
        ? (std::abs(dx) >= std::abs(dz) ? "x" : "z")
        : "world";
    add_textured_box(mesh, x0, x1, y0, y1, z0, z1, top_mat, side_mat, std::nullopt, 0.2, solids, label, axis);
}

void add_bridge_corridor(
    btk::core::MeshBuilder& floor_mesh,
    btk::core::MeshBuilder& wall_mesh,
    double sx, double sz,
    double dx, double dz,
    double length,
    double y,
    double width,
    bool walls,
    std::string_view top_mat,
    std::vector<SolidBox>* solids,
    std::string_view label) {
    if (length <= 1e-6) return;
    const double hw = width * 0.5;
    add_oriented_box(floor_mesh, sx, sz, dx, dz, 0.0, length, y - kRoomFloorD, y, -hw, hw,
                     top_mat, "Floor_Side", solids, std::string(label) + ":floor");
    if (walls) {
        add_oriented_box(wall_mesh, sx, sz, dx, dz, 0.0, length, y, y + kRoomWallH, -hw - kRoomWallT, -hw,
                         "Floor_Top_Boderless", "Floor_Side", solids, std::string(label) + ":wL");
        add_oriented_box(wall_mesh, sx, sz, dx, dz, 0.0, length, y, y + kRoomWallH, hw, hw + kRoomWallT,
                         "Floor_Top_Boderless", "Floor_Side", solids, std::string(label) + ":wR");
    }
}

void add_sloped_box(
    btk::core::MeshBuilder& mesh,
    double ox, double oz,
    double dx, double dz,
    double a0, double a1,
    double y_bot0, double y_top0,
    double y_bot1, double y_top1,
    double c0, double c1,
    std::string_view top_mat,
    std::string_view side_mat,
    double uv_scale,
    std::vector<SolidBox>* solids,
    std::string_view label) {
    const double len = a1 - a0;
    if (len <= 1e-6 || c1 - c0 <= 1e-6) return;
    const double rx = dz, rz = -dx;
    auto pt = [&](double a, double yy, double c) -> btk::core::Vec3d {
        return {ox + dx * a + rx * c, yy, oz + dz * a + rz * c};
    };
    const auto b00 = pt(a0, y_bot0, c0), b10 = pt(a1, y_bot1, c0);
    const auto b11 = pt(a1, y_bot1, c1), b01 = pt(a0, y_bot0, c1);
    const auto t00 = pt(a0, y_top0, c0), t10 = pt(a1, y_top1, c0);
    const auto t11 = pt(a1, y_top1, c1), t01 = pt(a0, y_top0, c1);

    if (solids) {
        double x0 = 1e30, x1 = -1e30, z0 = 1e30, z1 = -1e30;
        for (const auto& p : {b00, b10, b11, b01, t00, t10, t11, t01}) {
            x0 = std::min(x0, p.x); x1 = std::max(x1, p.x);
            z0 = std::min(z0, p.z); z1 = std::max(z1, p.z);
        }
        solids->push_back(SolidBox{x0, x1, std::min(y_bot0, y_bot1), std::max(y_top0, y_top1), z0, z1, std::string(label)});
    }

    const double dy_t = y_top1 - y_top0;
    const double dy_b = y_bot1 - y_bot0;
    const double st = std::hypot(len, dy_t);
    const double sb = std::hypot(len, dy_b);
    const btk::core::Vec3d nt{-dy_t * dx / st, len / st, -dy_t * dz / st};
    const btk::core::Vec3d nb{dy_b * dx / sb, -len / sb, dy_b * dz / sb};

    auto top_uv = [&](double a, double c, btk::core::Vec3d p) -> btk::core::Vec2d {
        if (is_directional_mat(top_mat)) {
            return {(c - c0) / (c1 - c0), ((a - a0) / len) * st * uv_scale};
        }
        return {p.x * uv_scale, p.z * uv_scale};
    };
    mesh.add_quad(top_mat, nt, {t00, top_uv(a0, c0, t00), nt}, {t10, top_uv(a1, c0, t10), nt},
                  {t11, top_uv(a1, c1, t11), nt}, {t01, top_uv(a0, c1, t01), nt});
    mesh.add_quad(side_mat, nb, {b00, {b00.x * uv_scale, b00.z * uv_scale}, nb},
                  {b01, {b01.x * uv_scale, b01.z * uv_scale}, nb},
                  {b11, {b11.x * uv_scale, b11.z * uv_scale}, nb},
                  {b10, {b10.x * uv_scale, b10.z * uv_scale}, nb});

    auto side_uv = [&](double along, double yy, double y_top_loc) -> btk::core::Vec2d {
        if (side_mat == "Floor_Side") {
            return {std::min(0.98, std::max(0.0, (y_top_loc - yy) * uv_scale)), along * uv_scale};
        }
        return {along * uv_scale, yy * uv_scale};
    };
    const btk::core::Vec3d n_near{-dx, 0, -dz}, n_far{dx, 0, dz}, n_left{-rx, 0, -rz}, n_right{rx, 0, rz};
    mesh.add_quad(side_mat, n_near, {b00, side_uv(c0, y_bot0, y_top0), n_near},
                  {t00, side_uv(c0, y_top0, y_top0), n_near},
                  {t01, side_uv(c1, y_top0, y_top0), n_near},
                  {b01, side_uv(c1, y_bot0, y_top0), n_near});
    mesh.add_quad(side_mat, n_far, {b11, side_uv(c1, y_bot1, y_top1), n_far},
                  {t11, side_uv(c1, y_top1, y_top1), n_far},
                  {t10, side_uv(c0, y_top1, y_top1), n_far},
                  {b10, side_uv(c0, y_bot1, y_top1), n_far});
    mesh.add_quad(side_mat, n_left, {b10, side_uv(a1, y_bot1, y_top1), n_left},
                  {t10, side_uv(a1, y_top1, y_top1), n_left},
                  {t00, side_uv(a0, y_top0, y_top0), n_left},
                  {b00, side_uv(a0, y_bot0, y_top0), n_left});
    mesh.add_quad(side_mat, n_right, {b01, side_uv(a0, y_bot0, y_top0), n_right},
                  {t01, side_uv(a0, y_top0, y_top0), n_right},
                  {t11, side_uv(a1, y_top1, y_top1), n_right},
                  {b11, side_uv(a1, y_bot1, y_top1), n_right});
}

void add_sloped_corridor(
    btk::core::MeshBuilder& floor_mesh,
    btk::core::MeshBuilder& wall_mesh,
    double sx, double sz,
    double dx, double dz,
    double length,
    double y0, double y1,
    double width,
    bool walls,
    double wall_h,
    std::string_view top_mat,
    std::vector<SolidBox>* solids,
    std::string_view label) {
    if (length <= 1e-6) return;
    const double hw = width * 0.5;
    add_sloped_box(floor_mesh, sx, sz, dx, dz, 0.0, length,
                   y0 - kRoomFloorD, y0, y1 - kRoomFloorD, y1, -hw, hw,
                   top_mat, "Floor_Side", 0.2, solids, std::string(label) + ":floor");
    if (walls) {
        add_sloped_box(wall_mesh, sx, sz, dx, dz, 0.0, length,
                       y0, y0 + wall_h, y1, y1 + wall_h, -hw - kRoomWallT, -hw,
                       "Floor_Top_Boderless", "Floor_Side", 0.2, solids, std::string(label) + ":wL");
        add_sloped_box(wall_mesh, sx, sz, dx, dz, 0.0, length,
                       y0, y0 + wall_h, y1, y1 + wall_h, hw, hw + kRoomWallT,
                       "Floor_Top_Boderless", "Floor_Side", 0.2, solids, std::string(label) + ":wR");
    }
}

} // namespace btk::rooms
