#pragma once

#include "btk/core/flat_map.hpp"
#include "btk/core/types.hpp"

#include <array>
#include <cstdint>
#include <map>
#include <string>
#include <utility>
#include <vector>

namespace btk::core {

inline constexpr double kShadowDefaultCellSize = 8.0;
inline constexpr double kShadowDefaultVerticalGap = 2.5;
inline constexpr double kShadowDefaultBallHeight = 4.0;
inline constexpr int kShadowOversizedCellLimit = 4096;

using ShadowTri3 = std::array<Vec3d, 3>;
using ShadowBBox6 = std::array<double, 6>; // xmin, xmax, ymin, ymax, zmin, zmax

struct ShadowTriEntry {
    ShadowTri3 tri{};
    ShadowBBox6 bbox{};
};

struct UpwardTriIndex {
    std::vector<ShadowTriEntry> up_tris;
    std::map<std::pair<int, int>, std::vector<std::size_t>> tri_grid;
    std::vector<std::size_t> oversized;
};

double xz_poly_area(const std::vector<Vec2d>& poly) noexcept;

std::vector<Vec2d> xz_tri_intersection(const ShadowTri3& ta, const ShadowTri3& tb, double min_area = 1e-4);

double tri_y_at(const ShadowTri3& tri, double x, double z) noexcept;

std::vector<Vec2d> clip_poly_linear_ge(
    const std::vector<Vec2d>& poly,
    const ShadowTri3& tri,
    double threshold,
    double eps = 1e-7);

bool tris_vertical_overlap(
    const ShadowTri3& ta,
    const ShadowTri3& tb,
    double gap = kShadowDefaultVerticalGap);

bool tris_bleed_upward(
    const std::vector<Vec2d>& poly,
    const ShadowTri3& upper_tri,
    const ShadowTri3& lower_tri,
    double upper_ymin,
    double gap = kShadowDefaultVerticalGap,
    double ball_height = kShadowDefaultBallHeight);

UpwardTriIndex index_upward_triangles(
    const std::vector<ShadowTri3>& tris,
    double cell_size = kShadowDefaultCellSize);

bool has_intra_vertical_overlap(
    const UpwardTriIndex& index,
    double cell_size = kShadowDefaultCellSize,
    double gap = kShadowDefaultVerticalGap);

/// Lossless canonical SHA-256 hex fingerprint of vertices and triangle indices.
std::string geometry_digest(
    const std::vector<Vec3d>& points,
    const std::vector<uint32_t>& indices);

} // namespace btk::core
