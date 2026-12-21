#pragma once

#include "btk/kit/shapes.hpp"

#include <array>
#include <utility>
#include <vector>

namespace btk::kit {

std::vector<Polygon2D> validate_domain_holes(
    const Polygon2D& outline, const std::vector<Polygon2D>& raw_holes);

bool domain_contains(
    btk::core::Vec2d point,
    const Polygon2D& outline,
    const std::vector<Polygon2D>& holes) noexcept;

std::pair<std::vector<Polygon2D>, std::vector<BorderPatch>> hole_borders(
    const std::vector<Polygon2D>& holes, double width);

/// Even/odd vertical slab tessellation of a polygon with holes (no T-junctions).
std::vector<std::array<btk::core::Vec2d, 3>> tessellate_domain(
    const Polygon2D& outline, const std::vector<Polygon2D>& holes);

struct DomainMesh {
    std::vector<std::array<btk::core::Vec2d, 3>> triangles;
    std::vector<std::vector<btk::core::Vec2d>> outline_edges;
    std::vector<std::vector<std::vector<btk::core::Vec2d>>> hole_edges;
};

/// Vertical slab tessellation with optional X/Y refinement (max_step > 0) and
/// matched boundary polylines for every outline and hole edge (no T-junctions).
DomainMesh tessellate_domain_mesh(
    const Polygon2D& outline,
    const std::vector<Polygon2D>& holes,
    double max_step = 0.0,
    std::size_t max_triangles = 16000);

struct CutBand {
    btk::core::Vec2d from{};
    btk::core::Vec2d to{};
    double width = 0.0;
};

struct SlicedDomainMesh {
    std::vector<std::array<btk::core::Vec2d, 3>> triangles;
    /// Oriented CCW boundary edges (u -> v) around every surviving shard (outer, holes, and cut walls).
    std::vector<std::pair<btk::core::Vec2d, btk::core::Vec2d>> boundary_edges;
};

/// Slices a polygon with holes by one or more straight cut bands into watertight shards (no T-junctions).
SlicedDomainMesh tessellate_sliced_domain(
    const Polygon2D& outline,
    const std::vector<Polygon2D>& holes,
    const std::vector<CutBand>& cuts,
    double max_step = 0.0,
    std::size_t max_triangles = 16000);

} // namespace btk::kit
