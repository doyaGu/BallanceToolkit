#pragma once

#include "btk/core/nmo.hpp"

#include <filesystem>
#include <string>

namespace btk::extract {

/// Measures native PH mechanism templates (`3D Entities/PH/P_Modul_*.nmo`) for hinge/slider/ball-joint
/// kinematics and bounding boxes, returning canonical `motion_catalog.json` text.
std::string measure_motions_json(
    const std::filesystem::path& game,
    const btk::core::Nmo& nmo,
    bool pretty = true);

} // namespace btk::extract
