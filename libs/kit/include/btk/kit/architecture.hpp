#pragma once

#include "btk/core/obj.hpp"
#include "btk/core/types.hpp"
#include "btk/kit/rails.hpp"

#include <vector>

namespace btk::kit {

void add_bar(
    btk::core::MeshBuilder& mesh,
    btk::core::Vec3d a,
    btk::core::Vec3d b,
    double radius = 0.16);

void add_rail_ribs(
    btk::core::MeshBuilder& mesh,
    const std::vector<Ring>& rings,
    double spacing,
    double depth,
    bool keel = false);

} // namespace btk::kit
