#pragma once

#include "btk/core/obj.hpp"
#include "btk/core/types.hpp"

#include <array>
#include <filesystem>
#include <string>
#include <vector>

namespace btk::route {

using Box6 = std::array<double, 6>; // x0, x1, y0, y1, z0, z1

inline constexpr double kFallTile = 20.0;
inline constexpr double kFallTop = 25.0;
inline constexpr double kFallBottom = 55.0;
inline constexpr double kFallStep = 5.0;
inline constexpr double kFallMargin = 100.0;

/// Exact axis-aligned box difference `a \ b` (returns 0..6 disjoint sub-boxes).
std::vector<Box6> subtract_box(const Box6& a, const Box6& b);

/// Subtracts a list of keepout boxes from `boxes`.
std::vector<Box6> subtract_boxes(const std::vector<Box6>& boxes, const std::vector<Box6>& keepouts);

/// Computes merged under-level fall zone boxes covering `points` (2-axis minimum-box sweep).
std::vector<Box6> compute_fall_boxes(
    const std::vector<btk::core::Vec3d>& points,
    double tile_size = kFallTile,
    double clearance = kFallTop,
    double depth = kFallBottom - kFallTop,
    double quantum = kFallStep,
    double margin = kFallMargin);

/// Writes a closed axis-aligned box OBJ mesh (`QuaderNN.obj`).
void write_box_obj(const std::filesystem::path& path, const Box6& box);

} // namespace btk::route
