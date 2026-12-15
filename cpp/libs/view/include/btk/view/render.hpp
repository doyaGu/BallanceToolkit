#pragma once

#include "btk/core/types.hpp"
#include "btk/extract/scene.hpp"
#include "btk/view/canvas.hpp"

#include <filesystem>
#include <string>
#include <vector>

namespace btk::view {

struct RenderOptions {
    int width = 800;
    int height = 600;
    double margin = 0.08;
    Rgba background{18, 22, 28, 255};
};

/// Fast software orthographic top-down (XZ) rasterizer with Z-buffer and directional shading.
Canvas render_scene_ortho(
    const std::vector<btk::extract::SceneObject>& scene,
    const RenderOptions& opts = {});

/// Fast software perspective 3D rasterizer from `eye` looking at `target` (Y-up).
Canvas render_scene_perspective(
    const std::vector<btk::extract::SceneObject>& scene,
    btk::core::Vec3d eye,
    btk::core::Vec3d target,
    double fov_deg = 55.0,
    const RenderOptions& opts = {});

/// Generates a preview bundle (`top.png`, `iso.png`, `sheet.png`) for a scene.
std::vector<std::filesystem::path> render_preview_bundle(
    const std::vector<btk::extract::SceneObject>& scene,
    const std::filesystem::path& out_dir,
    const RenderOptions& opts = {});

} // namespace btk::view
