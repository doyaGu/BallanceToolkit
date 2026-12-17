#pragma once

#include "btk/core/types.hpp"
#include "btk/extract/scene.hpp"
#include "btk/view/canvas.hpp"

#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace btk::view {

struct RenderOptions {
    int width = 800;
    int height = 600;
    double margin = 0.08;
    Rgba background{18, 22, 28, 255};
    std::optional<std::filesystem::path> textures_dir{};
    std::optional<std::filesystem::path> game_dir{};
    double near_plane = 0.25;
    double far_plane = 1200.0;
    bool horizontal_fov = false;
    bool skip_pov_ignored_groups = false;
};

/// Material-to-texture cache loaded from embedded `data/level_materials.json` and a texture folder.
class TextureBank {
public:
    TextureBank() = default;

    static TextureBank load(
        const std::optional<std::filesystem::path>& textures_dir,
        const std::optional<std::filesystem::path>& game_dir = std::nullopt);

    TextureView get(std::string_view material) const;
    bool empty() const noexcept { return files_by_name_.empty() && direct_paths_.empty(); }

private:
    struct DecodedTexture {
        int width = 0;
        int height = 0;
        int channels = 3;
        std::vector<uint8_t> pixels;
    };
    std::map<std::string, std::filesystem::path> files_by_name_;
    std::map<std::string, std::filesystem::path> files_by_stem_;
    std::map<std::string, std::filesystem::path> direct_paths_;
    std::map<std::string, std::string> material_to_file_;
    mutable std::map<std::string, std::optional<DecodedTexture>> cache_;
};

/// Canonical object/material base colour matching `ballance.view.render.colour_of`.
Rgba colour_of_object(const btk::extract::SceneObject& obj, std::string_view material = "");

/// Whether an object/material is rendered as polished steel rail with specular highlights.
bool is_rail_material(const btk::extract::SceneObject& obj, std::string_view material = "");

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
