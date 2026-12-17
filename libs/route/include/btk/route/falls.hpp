#pragma once

#include "btk/core/geometry.hpp"
#include "btk/core/obj.hpp"
#include "btk/core/types.hpp"

#include <array>
#include <filesystem>
#include <string>
#include <vector>

namespace btk::route {

using Box6 = std::array<double, 6>; // x0, x1, y0, y1, z0, z1

inline constexpr double kFallTile = 100.0;
inline constexpr double kFallTop = 25.0;
inline constexpr double kFallBottom = 60.0;
inline constexpr double kFallStep = 30.0;
inline constexpr double kFallMargin = 60.0;

struct FallSurfaceObject {
    std::string name;
    std::vector<std::string> groups;
    std::vector<btk::core::Triangle> triangles;
};

/// Exact axis-aligned box difference `a \ b` (returns 0..6 disjoint sub-boxes).
std::vector<Box6> subtract_box(const Box6& a, const Box6& b);

/// Subtracts a list of keepout boxes from `boxes`.
std::vector<Box6> subtract_boxes(const std::vector<Box6>& boxes, const std::vector<Box6>& keepouts);

/// Transforms local mesh triangles by world position and Virtools Y-yaw (`turn_deg`).
std::vector<btk::core::Triangle> transform_triangles(
    const std::vector<btk::core::Triangle>& tris,
    btk::core::Vec3d position,
    double turn_deg = 0.0);

/// Rasterizes triangle footprints (±4u XZ padding) into `tile_size` cell sample points.
std::vector<btk::core::Vec3d> surface_cells(
    const std::vector<btk::core::Triangle>& tris,
    double tile_size = kFallTile);

/// Rasterizes surface cells from manifest-like physical objects (excluding decorative towers).
std::vector<btk::core::Vec3d> surface_cells(
    const std::vector<FallSurfaceObject>& objects,
    double tile_size = kFallTile);

/// Computes merged under-level fall zone boxes covering `points` (2-axis minimum-box sweep).
std::vector<Box6> compute_fall_boxes(
    const std::vector<btk::core::Vec3d>& points,
    double tile_size = kFallTile,
    double clearance = kFallTop,
    double depth = kFallBottom - kFallTop,
    double quantum = kFallStep,
    double margin = kFallMargin);

/// Computes merged under-level fall zone boxes via `surface_cells` over triangle footprints.
std::vector<Box6> compute_fall_boxes_from_triangles(
    const std::vector<btk::core::Triangle>& tris,
    double tile_size = kFallTile,
    double clearance = kFallTop,
    double depth = kFallBottom - kFallTop,
    double quantum = kFallStep,
    double margin = kFallMargin);

/// Conservative world keepout boxes for the player ball riding the departing finish balloon.
std::vector<Box6> ball_keepout_boxes(
    btk::core::Vec3d balloon_pos,
    btk::core::Heading2 balloon_heading);

/// Writes a closed axis-aligned box OBJ mesh (`QuaderNN.obj`).
void write_box_obj(const std::filesystem::path& path, const Box6& box);

} // namespace btk::route
