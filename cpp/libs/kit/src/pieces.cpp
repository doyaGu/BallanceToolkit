#include "btk/kit/pieces.hpp"

#include "btk/kit/floors.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace btk::kit {

void add_funnel(
    btk::core::MeshBuilder& mesh,
    double x,
    double z,
    std::pair<int, int> toward,
    double edge,
    std::optional<double> gap,
    bool end_wall) {
    const int dx = toward.first;
    const int dz = toward.second;
    const double half = kFloorNarrow / 2.0;

    auto at = [&](double a, double c, double y, double u, double v) -> btk::core::MeshCorner {
        return {
            {x + dx * a + std::abs(dz) * c, y, z + dz * a + std::abs(dx) * c},
            {u, v},
            std::nullopt,
        };
    };
    auto flat = [&](double c) {
        return at(0.0, c, edge, 0.5 - c / kFloorNarrow, 1.0);
    };

    const auto bottom = at(kFloorRepeat, 0.0, edge - kFloorRise, 0.5, 0.0);
    for (double c : {-half, half}) {
        mesh.add_triangle(
            "Floor_Top_ProfileFlat",
            kFloorUp,
            at(kFloorRepeat, c, edge, 0.5 - c / kFloorNarrow, 0.0),
            bottom,
            flat(c));
    }

    std::vector<double> rim;
    if (!gap.has_value()) {
        rim = {-half, half};
    } else {
        rim = {-half, -*gap, *gap, half};
    }
    for (std::size_t i = 0; i + 1 < rim.size(); ++i) {
        mesh.add_triangle("Floor_Top_ProfileFlat", kFloorUp, flat(rim[i]), flat(rim[i + 1]), bottom);
    }

    for (double c : {-half, half}) {
        const btk::core::Vec3d out{std::abs(dz) * c, 0.0, std::abs(dx) * c};
        std::array<btk::core::MeshCorner, 4> corners{};
        const std::array<std::pair<double, double>, 4> pts = {{
            {0.0, edge},
            {kFloorRepeat, edge},
            {kFloorRepeat, edge - kFloorWall},
            {0.0, edge - kFloorWall},
        }};
        for (std::size_t k = 0; k < 4; ++k) {
            auto mc = at(pts[k].first, c, pts[k].second, 0.0, 0.0);
            const double along = (dx == 0) ? mc.point.z : mc.point.x;
            mc.uv = {(edge - pts[k].second) / kFloorRepeat, along / kFloorRepeat};
            corners[k] = mc;
        }
        mesh.add_quad("Floor_Side", out, corners[0], corners[1], corners[2], corners[3]);
    }

    if (end_wall) {
        std::array<btk::core::MeshCorner, 4> corners{};
        const std::array<std::pair<double, double>, 4> pts = {{
            {-half, edge},
            {half, edge},
            {half, edge - kFloorWall},
            {-half, edge - kFloorWall},
        }};
        for (std::size_t k = 0; k < 4; ++k) {
            auto mc = at(0.0, pts[k].first, pts[k].second, 0.0, 0.0);
            const double along = (dx != 0) ? mc.point.z : mc.point.x;
            mc.uv = {(edge - pts[k].second) / kFloorRepeat, along / kFloorRepeat};
            corners[k] = mc;
        }
        mesh.add_quad(
            "Floor_Side",
            {-static_cast<double>(dx), 0.0, -static_cast<double>(dz)},
            corners[0], corners[1], corners[2], corners[3]);
    }
}

void add_strip(
    btk::core::MeshBuilder& mesh,
    double x,
    double z,
    std::pair<int, int> toward,
    double length,
    double top) {
    const int dx = toward.first;
    const int dz = toward.second;
    const double half = kFloorNarrow / 2.0;

    auto at = [&](double a, double c, double y) -> btk::core::Vec3d {
        return {x + dx * a + std::abs(dz) * c, y, z + dz * a + std::abs(dx) * c};
    };

    const int full = static_cast<int>(std::floor(length / kFloorNarrow));
    for (int k = 0; k < full; ++k) {
        const double a0 = k * kFloorNarrow;
        const double a1 = (k + 1) * kFloorNarrow;
        mesh.add_quad(
            "Floor_Top_Flat",
            kFloorUp,
            {at(a0, -half, top), {0.0, 0.0}, std::nullopt},
            {at(a1, -half, top), {0.0, 1.0}, std::nullopt},
            {at(a1, half, top), {1.0, 1.0}, std::nullopt},
            {at(a0, half, top), {1.0, 0.0}, std::nullopt});
    }
    const double rem = length - full * kFloorNarrow;
    if (rem > 1e-6) {
        const double a0 = full * kFloorNarrow;
        const double a1 = length;
        const double v_end = rem / kFloorNarrow;
        mesh.add_quad(
            "Floor_Top_Flat",
            kFloorUp,
            {at(a0, -half, top), {0.0, 0.0}, std::nullopt},
            {at(a1, -half, top), {0.0, v_end}, std::nullopt},
            {at(a1, half, top), {1.0, v_end}, std::nullopt},
            {at(a0, half, top), {1.0, 0.0}, std::nullopt});
    }
    for (double c : {-half, half}) {
        const btk::core::Vec3d out{std::abs(dz) * c, 0.0, std::abs(dx) * c};
        std::array<btk::core::MeshCorner, 4> corners{};
        const std::array<std::pair<double, double>, 4> pts = {{
            {0.0, top},
            {length, top},
            {length, top - kFloorWall},
            {0.0, top - kFloorWall},
        }};
        for (std::size_t k = 0; k < 4; ++k) {
            const auto pt = at(pts[k].first, c, pts[k].second);
            const double along = (dx == 0) ? pt.z : pt.x;
            corners[k] = {pt, {(top - pts[k].second) / kFloorRepeat, along / kFloorRepeat}, std::nullopt};
        }
        mesh.add_quad("Floor_Side", out, corners[0], corners[1], corners[2], corners[3]);
    }
}

void add_channel(
    btk::core::MeshBuilder& mesh,
    double x,
    double z,
    std::pair<int, int> toward,
    double length,
    double edge) {
    const int dx = toward.first;
    const int dz = toward.second;
    const double half = kFloorNarrow / 2.0;

    auto at = [&](double a, double c, double y) -> btk::core::Vec3d {
        return {x + dx * a + std::abs(dz) * c, y, z + dz * a + std::abs(dx) * c};
    };
    auto along = [&](btk::core::Vec3d p) noexcept {
        return ((dx == 0) ? p.z : p.x) / kFloorRepeat;
    };

    const std::array<std::pair<double, double>, 2> sides = {{{-half, 0.0}, {half, 1.0}}};
    for (const auto& [c, u] : sides) {
        const std::array<btk::core::Vec3d, 4> pts = {{
            at(0.0, c, edge),
            at(length, c, edge),
            at(length, 0.0, edge - kFloorRise),
            at(0.0, 0.0, edge - kFloorRise),
        }};
        const std::array<double, 4> us = {u, u, 0.5, 0.5};
        mesh.add_quad(
            "Floor_Top_Profile",
            kFloorUp,
            {pts[0], {us[0], along(pts[0])}, std::nullopt},
            {pts[1], {us[1], along(pts[1])}, std::nullopt},
            {pts[2], {us[2], along(pts[2])}, std::nullopt},
            {pts[3], {us[3], along(pts[3])}, std::nullopt});

        const btk::core::Vec3d out{std::abs(dz) * c, 0.0, std::abs(dx) * c};
        const std::array<std::pair<double, double>, 4> wpts = {{
            {0.0, edge},
            {length, edge},
            {length, edge - kFloorWall},
            {0.0, edge - kFloorWall},
        }};
        std::array<btk::core::MeshCorner, 4> wc{};
        for (std::size_t k = 0; k < 4; ++k) {
            const auto pt = at(wpts[k].first, c, wpts[k].second);
            wc[k] = {pt, {(edge - wpts[k].second) / kFloorRepeat, along(pt)}, std::nullopt};
        }
        mesh.add_quad("Floor_Side", out, wc[0], wc[1], wc[2], wc[3]);
    }
}

void add_pad(
    btk::core::MeshBuilder& mesh,
    double x,
    double z,
    double top,
    std::string_view material) {
    const double half = kFloorNarrow / 2.0;
    const std::array<std::pair<double, double>, 4> corners = {{
        {x - half, z - half},
        {x + half, z - half},
        {x + half, z + half},
        {x - half, z + half},
    }};
    const std::array<btk::core::Vec2d, 4> uvs = {{{0.0, 1.0}, {1.0, 1.0}, {1.0, 0.0}, {0.0, 0.0}}};
    mesh.add_quad(
        material,
        kFloorUp,
        {{corners[0].first, top, corners[0].second}, uvs[0], std::nullopt},
        {{corners[1].first, top, corners[1].second}, uvs[1], std::nullopt},
        {{corners[2].first, top, corners[2].second}, uvs[2], std::nullopt},
        {{corners[3].first, top, corners[3].second}, uvs[3], std::nullopt});
    for (std::size_t k = 0; k < 4; ++k) {
        const auto [ax, az] = corners[k];
        const auto [bx, bz] = corners[(k + 1) % 4];
        const btk::core::Vec3d out{(ax + bx) / 2.0 - x, 0.0, (az + bz) / 2.0 - z};
        mesh.add_quad(
            material,
            out,
            {{ax, top, az}, {0.0, 0.0}, std::nullopt},
            {{bx, top, bz}, {1.0, 0.0}, std::nullopt},
            {{bx, top - kFloorWall, bz}, {1.0, 1.0}, std::nullopt},
            {{ax, top - kFloorWall, az}, {0.0, 1.0}, std::nullopt});
    }
}

void add_block(
    btk::core::MeshBuilder& mesh,
    double x,
    double z,
    double bottom,
    double top) {
    constexpr btk::core::Vec2d kTopMiddle{0.63, 0.471};
    constexpr double kTopEdge0 = 0.874;
    constexpr double kTopEdge1 = 0.068;
    const double half = kFloorNarrow / 2.0;
    const std::array<std::pair<double, double>, 4> corners = {{
        {x - half, z - half},
        {x + half, z - half},
        {x + half, z + half},
        {x - half, z + half},
    }};
    const btk::core::MeshCorner middle{{x, top, z}, kTopMiddle, std::nullopt};
    for (std::size_t k = 0; k < 4; ++k) {
        const auto [ax, az] = corners[k];
        const auto [bx, bz] = corners[(k + 1) % 4];
        mesh.add_triangle(
            "Floor_Top_Flat",
            kFloorUp,
            {{ax, top, az}, {0.0, kTopEdge0}, std::nullopt},
            {{bx, top, bz}, {0.0, kTopEdge1}, std::nullopt},
            middle);
        const btk::core::Vec3d out{(ax + bx) / 2.0 - x, 0.0, (az + bz) / 2.0 - z};
        double y = top;
        while (y > bottom + 1e-6) {
            const double low = std::max(bottom, y - kFloorRepeat);
            mesh.add_quad(
                "Floor_Side",
                out,
                {{ax, y, az}, {0.0, 0.0}, std::nullopt},
                {{bx, y, bz}, {0.0, 1.0}, std::nullopt},
                {{bx, low, bz}, {(y - low) / kFloorRepeat, 1.0}, std::nullopt},
                {{ax, low, az}, {(y - low) / kFloorRepeat, 0.0}, std::nullopt});
            y = low;
        }
    }
}

} // namespace btk::kit
