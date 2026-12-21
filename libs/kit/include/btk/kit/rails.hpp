#pragma once

#include "btk/core/obj.hpp"
#include "btk/core/types.hpp"

#include <filesystem>
#include <utility>
#include <vector>

namespace btk::kit {

inline constexpr double kRailGauge = 3.8;
inline constexpr double kRailTube = 0.35;
inline constexpr double kRailBendRadius = 8.1;
inline constexpr double kRailBendStep = 10.0;
inline constexpr double kRailAboveV = 0.14;
inline constexpr double kRailRepeat = 5.0;

struct Ring {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double dx = 1.0;
    double dz = 0.0;
    double bank = 0.0;
    double gauge = kRailGauge;
    double radius = kRailTube;
    double frame_slope = 0.0; // Pitch of the section normal, dy per horizontal unit.

    /// Returns banked `(right, up)` unit vectors; positive bank raises the right tube.
    std::pair<btk::core::Vec3d, btk::core::Vec3d> axes() const noexcept;
};

struct RailRun {
    std::vector<Ring> rings;
    bool is_beam = false;
    bool cap_start = true;
    bool cap_end = true;
    double distance_offset = 0;
    double distance_scale = 1;
};

class Rails {
public:
    std::vector<RailRun> runs;

    btk::core::MeshBuilder build_mesh() const;
    void write(const std::filesystem::path& path) const;
};

/// 90-degree rail bend matching the original Ballance geometry.
std::vector<Ring> rail_bend(
    double x,
    double y,
    double z,
    std::pair<int, int> dir,
    std::pair<int, int> side,
    double drop = 0.0);

/// Height of a rail/beam centerline `back` units back from its end.
double rail_height_back(const std::vector<Ring>& run, double back) noexcept;

} // namespace btk::kit
