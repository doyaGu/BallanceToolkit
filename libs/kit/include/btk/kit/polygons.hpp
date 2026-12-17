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

} // namespace btk::kit
