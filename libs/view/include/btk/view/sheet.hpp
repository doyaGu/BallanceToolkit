#pragma once

#include "btk/core/types.hpp"
#include "btk/extract/scene.hpp"
#include "btk/view/canvas.hpp"
#include "btk/view/overlays.hpp"

#include <array>
#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace btk::view {

struct RoutePointEntry {
    double x = 0.0;
    double z = 0.0;
    std::optional<double> lift_y;
    std::optional<int> hold_frames;
};

struct ViewFrame {
    double x0 = 0.0;
    double x1 = 0.0;
    double z0 = 0.0;
    double z1 = 0.0;
    double y0 = -8.0;
    double y1 = 12.0;
    std::vector<btk::core::Vec3d> floor_points;

    std::array<double, 6> bounds() const noexcept { return {x0, x1, y0, y1, z0, z1}; }
    std::array<double, 4> box() const noexcept { return {x0, x1, z0, z1}; }

    /// Just above the highest floor near (x, z), or the middle height.
    double floor_y(double x, double z) const noexcept;
};

struct MapViewOptions {
    std::vector<std::string> views{"top", "front", "side", "iso"};
    std::optional<std::array<double, 4>> box;     // [x0, x1, z0, z1]
    std::optional<std::string> around_name;
    double around_reach = 30.0;
    std::optional<std::array<double, 2>> heights; // [y0, y1]
    double yaw = 30.0;
    double pitch = 40.0;
    double scale = 8.0;                           // pixels per unit (clamped for huge levels)
    int max_panel_dim = 1600;
    std::vector<RoutePointEntry> route_points;
    std::vector<TraceSample> trace_samples;
    std::optional<std::filesystem::path> textures_dir{};
    std::optional<std::filesystem::path> game_dir{};
};

struct MapViewResult {
    Canvas image;
    ViewFrame framed;
    std::map<std::string, int> mechanisms_present;
    std::size_t panel_count = 0;
};

/// Returns `[cx-reach, cx+reach, cz-reach, cz+reach]` around `name`, or nullopt if not found.
std::optional<std::array<double, 4>> around_box(
    const std::vector<btk::extract::SceneObject>& scene,
    std::string_view name,
    double reach = 30.0);

/// Computes the framed bounds for `scene` + optional `route_points`, `box`, and `heights`.
ViewFrame compute_view_frame(
    const std::vector<btk::extract::SceneObject>& scene,
    const std::vector<RoutePointEntry>& route_points = {},
    const std::optional<std::array<double, 4>>& box = std::nullopt,
    const std::optional<std::array<double, 2>>& heights = std::nullopt);

/// Builds route polyline + numbered stop overlays matching `ballance.view.overlays.route_overlays`.
std::vector<OverlayItem> route_overlays(
    const std::vector<RoutePointEntry>& route_points,
    const ViewFrame& frame);

/// Renders a multi-panel orthographic contact sheet (`top`, `front`, `side`, `iso`, `view`) with
/// axis titles, overlays, and mechanism legend matching `ballance.view.sheet` / `ballance_map_view.py`.
MapViewResult render_map_view_sheet(
    const std::vector<btk::extract::SceneObject>& scene,
    const MapViewOptions& opts = {});

} // namespace btk::view
