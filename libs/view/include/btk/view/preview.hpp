#pragma once

#include "btk/core/types.hpp"
#include "btk/extract/scene.hpp"
#include "btk/view/overlays.hpp"

#include <array>
#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace btk::view {

struct PreviewBundleOptions {
    int width = 1280;
    int height = 720;
    std::optional<double> scale;
    double yaw = 35.0;
    double pitch = 38.0;
    bool include_overview = true;
    bool include_iso_4way = false;
    std::vector<btk::core::Vec3d> partial_occlusion_points;
    std::vector<btk::core::Vec3d> blind_spot_points;
    std::optional<std::filesystem::path> trace_csv;
    std::optional<std::filesystem::path> textures_dir{};
    std::optional<std::filesystem::path> game_dir{};
};

struct PreviewBundleManifest {
    std::filesystem::path manifest_path;
    std::map<std::string, std::filesystem::path> files;
    std::size_t scene_objects = 0;
    std::size_t trace_frames = 0;
    std::map<std::string, int> mechanisms_present;

    std::string to_json(bool pretty = true) const;
};

/// Generates standardized review previews (`panorama.png`, `overview.png`, optional `iso_4way.png`)
/// plus `preview_manifest.json` matching `ballance.view.preview.render_preview_bundle`.
PreviewBundleManifest render_review_bundle(
    const std::vector<btk::extract::SceneObject>& scene,
    const std::filesystem::path& out_dir,
    const PreviewBundleOptions& opts = {});

struct CameraPovDirDetail {
    double occluded_fraction = 1.0;
    std::string primary_occluder;
    bool blocked = true;
};

/// Renders a 2x2 retail-FOV (`InGameCam` 58 deg, +22/+35) player-POV diagnostic sheet for
/// `+X`, `+Z`, `-X`, `-Z` centered on `target_position`.
std::filesystem::path render_camera_pov_sheet(
    const std::vector<btk::extract::SceneObject>& scene,
    btk::core::Vec3d target_position,
    const std::filesystem::path& out_path,
    std::string_view label = "",
    std::string_view kind = "hotspot",
    const std::map<std::string, CameraPovDirDetail>& details = {},
    int panel_w = 320,
    int panel_h = 240,
    std::optional<std::filesystem::path> game_dir = std::nullopt,
    std::optional<std::filesystem::path> textures_dir = std::nullopt);

} // namespace btk::view
