#pragma once

#include "btk/core/obj.hpp"
#include "btk/core/types.hpp"

#include <array>
#include <string_view>
#include <vector>

namespace btk::kit {

/// Joins two oriented pairs of rim points keeping exact edge endpoints at both ports.
btk::core::MeshBuilder build_transition(
    const std::array<btk::core::Vec3d, 2>& entry,
    const std::array<btk::core::Vec3d, 2>& exit,
    double depth = 5.0,
    std::string_view top = "Floor_Top_Border",
    std::string_view side = "Floor_Side",
    double tile = 5.0);

/// Clips decal triangles onto nearby upward floor faces preserving UV mapping.
btk::core::MeshBuilder project_marking(
    const std::vector<btk::core::Triangle>& marking,
    const std::vector<btk::core::Triangle>& support,
    double lift = 0.016,
    double reach = 0.2,
    bool* complete = nullptr);

} // namespace btk::kit
