#pragma once

#include "btk/core/obj.hpp"
#include "btk/core/types.hpp"

#include <vector>

namespace btk::kit {

inline constexpr double kRailingRadius = 0.245;
inline constexpr int kRailingSides = 8;
inline constexpr double kRailingTop = 2.855;
inline constexpr double kRailingFoot = 1.77;
inline constexpr double kRailingBend = 1.06;
inline constexpr double kRailingOut = 0.24;
inline constexpr int kRailingBendSteps = 6;

std::vector<btk::core::Vec3d> railing_centre_line(const std::vector<btk::core::Vec3d>& path);
void add_railing(btk::core::MeshBuilder& mesh, const std::vector<btk::core::Vec3d>& path);

} // namespace btk::kit
