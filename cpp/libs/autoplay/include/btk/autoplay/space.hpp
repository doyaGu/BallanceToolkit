#pragma once

#include "btk/autoplay/terrain.hpp"
#include "btk/core/flat_map.hpp"
#include "btk/core/types.hpp"
#include "btk/extract/scene.hpp"

#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace btk::autoplay {

inline constexpr double kSpaceRadius = 1.98;
inline constexpr double kSpaceSqueeze = 0.35;
inline constexpr double kSpaceFlat = 0.77;
inline constexpr double kSpaceNearLo = -1.5;
inline constexpr double kSpaceNearHi = 1.2;
inline constexpr double kSpaceSlide = 0.2;
inline constexpr int kSpaceFlow = 10;
inline constexpr double kSpaceSide = 0.15;
inline constexpr double kSpaceCradle = 0.3;
inline constexpr double kSpaceAlong = 1.0;
inline constexpr double kSpaceWall = 4.0;
inline constexpr double kSpaceSame = 0.4;

struct RawTri3d {
    btk::core::Vec3d a{};
    btk::core::Vec3d b{};
    btk::core::Vec3d c{};
};

struct RoomAndTops {
    /// cell_key -> (min_under - radius, max_top - radius)
    btk::core::FlatU64Map<SpanRange> room;
    /// Flat top rests: (cell, height - radius)
    std::vector<std::pair<Cell, double>> tops;
};

/// Evaluates `(top, under, facing)` for a ball of radius `r` over column `(x, z)` on one triangle.
struct RestSpanHit {
    double top = -std::numeric_limits<double>::infinity();
    double under = std::numeric_limits<double>::infinity();
    double facing = 0.0;
};

struct GroundWithResult {
    Terrain terrain;
    /// Nodes blocked by a loose part: node -> part name
    std::map<Node, std::string> in_way;
    /// Nodes sitting on top of a loose part: node -> part name
    std::map<Node, std::string> on_top;
};

RestSpanHit eval_rest_span(const RawTri3d& tri, double x, double z, double r = kSpaceRadius) noexcept;

/// Computes `(room(triangles, radius), tops(triangles, radius))` in a single pass.
RoomAndTops room_and_tops(std::span<const RawTri3d> triangles, double radius = kSpaceRadius);

/// Builds the full playable Terrain from scene objects and optional mechanism parts.
Terrain build_ground(
    const std::vector<btk::extract::SceneObject>& scene,
    const std::vector<btk::extract::SceneObject>& parts = {},
    double radius = kSpaceRadius);

/// Incremental ground build separating fixed vs loose mechanism parts.
/// When `full` is provided (with attached GroundCache), only dirty cells and their
/// `kSpaceFlow + 2` halo are recomputed.
GroundWithResult ground_with(
    const std::vector<btk::extract::SceneObject>& scene,
    const std::vector<btk::extract::SceneObject>& fixed,
    const std::vector<btk::extract::SceneObject>& loose,
    double radius = kSpaceRadius,
    const Terrain* full = nullptr);

} // namespace btk::autoplay
