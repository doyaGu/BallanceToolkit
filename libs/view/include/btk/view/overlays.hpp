#pragma once

#include "btk/core/types.hpp"
#include "btk/extract/scene.hpp"
#include "btk/view/canvas.hpp"

#include <array>
#include <functional>
#include <string>
#include <vector>

namespace btk::view {

struct OverlayItem {
    enum class Kind { Line, Dot, Text, Label };
    Kind kind = Kind::Dot;
    std::vector<btk::core::Vec3d> points;
    Rgba colour{255, 230, 60, 255};
    int width_or_radius = 2;
    std::string text;
};

struct TraceSample {
    int frame = 0;
    btk::core::Vec3d pos{};
    double speed = 0.0;
};

/// Projects a 3D world point to 2D canvas pixel coordinates `(px, py, visible)`.
using ProjectFn = std::function<std::array<double, 3>(btk::core::Vec3d)>;

/// Draws overlays onto `canvas` using `project`.
void draw_overlays(
    Canvas& canvas,
    const std::vector<OverlayItem>& items,
    const ProjectFn& project);

/// Generates speed-colored ball trajectory overlays with 100-frame labels.
std::vector<OverlayItem> trace_overlays(const std::vector<TraceSample>& samples);

/// Generates spatially clustered partial-occlusion (amber) and 4-way blind-spot (red) markers.
std::vector<OverlayItem> occlusion_overlays(
    const std::vector<btk::core::Vec3d>& partial_points,
    const std::vector<btk::core::Vec3d>& blind_spot_points,
    double partial_cluster_cell = 10.0,
    double blind_cluster_cell = 8.0);

/// Generates boxed mechanism/element labels for objects inside `box = [x0, x1, z0, z1]`.
std::pair<std::vector<OverlayItem>, std::map<std::string, int>> mechanism_labels(
    const std::vector<btk::extract::SceneObject>& scene,
    std::array<double, 4> box_xz);

} // namespace btk::view
