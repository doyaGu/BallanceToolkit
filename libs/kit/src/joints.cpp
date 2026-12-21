#include "btk/kit/joints.hpp"

#include "btk/core/shadow.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace btk::kit {

btk::core::MeshBuilder build_transition(
    const std::array<btk::core::Vec3d, 2>& entry,
    const std::array<btk::core::Vec3d, 2>& exit,
    double depth,
    std::string_view top,
    std::string_view side,
    double tile) {
    if (!std::isfinite(depth) || !std::isfinite(tile) || std::min(depth, tile) <= 0.0) {
        throw std::invalid_argument("A transition needs two pairs of points and positive depth and tile size");
    }
    std::array<btk::core::Vec3d, 4> rim = {entry[0], entry[1], exit[1], exit[0]};
    std::array<double, 4> turns{};
    for (std::size_t i = 0; i < 4; ++i) {
        const auto p0 = rim[(i + 2) % 4];
        const auto p1 = rim[(i + 3) % 4];
        const auto p2 = rim[i];
        turns[i] = btk::core::v_cross(btk::core::v_sub(p1, p0), btk::core::v_sub(p2, p1)).y;
    }
    const double max_turn = *std::max_element(turns.begin(), turns.end());
    const double min_turn = *std::min_element(turns.begin(), turns.end());
    if (max_turn < 0.0) {
        rim = {rim[1], rim[0], rim[3], rim[2]};
    } else if (min_turn <= 0.0) {
        throw std::invalid_argument("Ports must bound a convex, non-crossing transition");
    }

    std::array<btk::core::Vec3d, 4> base{};
    for (std::size_t i = 0; i < 4; ++i) {
        base[i] = {rim[i].x, rim[i].y - depth, rim[i].z};
    }

    btk::core::MeshBuilder mesh;
    mesh.add_quad(
        top,
        {0.0, 1.0, 0.0},
        {rim[0], {rim[0].x / tile, rim[0].z / tile}, std::nullopt},
        {rim[1], {rim[1].x / tile, rim[1].z / tile}, std::nullopt},
        {rim[2], {rim[2].x / tile, rim[2].z / tile}, std::nullopt},
        {rim[3], {rim[3].x / tile, rim[3].z / tile}, std::nullopt});
    mesh.add_quad(
        side,
        {0.0, -1.0, 0.0},
        {base[0], {base[0].x / tile, base[0].z / tile}, std::nullopt},
        {base[1], {base[1].x / tile, base[1].z / tile}, std::nullopt},
        {base[2], {base[2].x / tile, base[2].z / tile}, std::nullopt},
        {base[3], {base[3].x / tile, base[3].z / tile}, std::nullopt});

    for (std::size_t i = 0; i < 4; ++i) {
        const std::size_t prev = (i + 3) % 4;
        const auto a = rim[i];
        const auto b = rim[prev];
        const double end = btk::core::v_dist(a, b) / tile;
        mesh.add_quad(
            side,
            {b.z - a.z, 0.0, a.x - b.x},
            {b, {0.0, 0.0}, std::nullopt},
            {a, {end, 0.0}, std::nullopt},
            {base[i], {end, depth / tile}, std::nullopt},
            {base[prev], {0.0, depth / tile}, std::nullopt});
    }
    return mesh;
}

btk::core::MeshBuilder project_marking(
    const std::vector<btk::core::Triangle>& marking,
    const std::vector<btk::core::Triangle>& support,
    double lift,
    double reach, bool* complete) {
    if (complete) *complete = true;
    if (!std::isfinite(lift) || !std::isfinite(reach) || !(0.0 < lift && lift < reach)) {
        throw std::invalid_argument("Marking needs 0 < lift < reach");
    }
    btk::core::MeshBuilder mesh;
    std::vector<btk::core::ShadowTri3> floors;
    for (const auto& face : support) {
        const auto& a = face.points[0];
        const auto& b = face.points[1];
        const auto& c = face.points[2];
        if (btk::core::v_cross(btk::core::v_sub(b, a), btk::core::v_sub(c, a)).y > 1e-10) {
            floors.push_back(face.points);
        }
    }
    for (const auto& tri : marking) {
        if (!tri.uvs.has_value() || !tri.material.has_value() || tri.material->empty()) {
            throw std::invalid_argument("Marking needs UVs and a material");
        }
        const auto& pts = tri.points;
        const auto& uvs = *tri.uvs;
        if (btk::core::xz_poly_area({{pts[0].x, pts[0].z}, {pts[1].x, pts[1].z}, {pts[2].x, pts[2].z}}) < 1e-10) {
            continue;
        }
        const btk::core::ShadowTri3 u_tri = {{
            {pts[0].x, uvs[0].x, pts[0].z},
            {pts[1].x, uvs[1].x, pts[1].z},
            {pts[2].x, uvs[2].x, pts[2].z},
        }};
        const btk::core::ShadowTri3 v_tri = {{
            {pts[0].x, uvs[0].y, pts[0].z},
            {pts[1].x, uvs[1].y, pts[1].z},
            {pts[2].x, uvs[2].y, pts[2].z},
        }};
        double covered = 0;
        for (const auto& floor : floors) {
            const auto poly = btk::core::xz_tri_intersection(pts, floor, 1e-10);
            if (poly.empty()) continue;
            bool out_of_reach = false;
            for (const auto& p : poly) {
                if (std::abs(btk::core::tri_y_at(floor, p.x, p.y) - btk::core::tri_y_at(pts, p.x, p.y)) > reach) {
                    out_of_reach = true;
                    break;
                }
            }
            if (out_of_reach) continue;
            if (complete) covered += btk::core::xz_poly_area(poly);
            std::vector<btk::core::MeshCorner> corners;
            corners.reserve(poly.size());
            for (const auto& p : poly) {
                corners.push_back({
                    {p.x, btk::core::tri_y_at(floor, p.x, p.y) + lift, p.y},
                    {btk::core::tri_y_at(u_tri, p.x, p.y), btk::core::tri_y_at(v_tri, p.x, p.y)},
                    std::nullopt,
                });
            }
            for (std::size_t i = 2; i < poly.size(); ++i) {
                if (btk::core::xz_poly_area({poly[0], poly[i - 1], poly[i]}) > 1e-10) {
                    mesh.add_triangle(*tri.material, {0.0, 1.0, 0.0}, corners[0], corners[i - 1], corners[i]);
                }
            }
        }
        if (complete) {
            const double area = std::abs(btk::core::v_cross(btk::core::v_sub(pts[1], pts[0]),
                                                           btk::core::v_sub(pts[2], pts[0])).y) * .5;
            if (std::abs(covered - area) > 1e-5 * area) *complete = false;
        }
    }
    return mesh;
}

} // namespace btk::kit
