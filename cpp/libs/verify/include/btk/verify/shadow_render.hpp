#pragma once

#include "btk/core/nmo.hpp"
#include "btk/core/types.hpp"
#include "btk/extract/scene.hpp"

#include <array>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace btk::verify {

struct ShadowFinding {
    std::string kind; // "intra_vertical_overlap" | "cross_mesh_bleed"
    std::string object;
    std::string other_object;
};

struct ShadowVerifyReport {
    std::string status = "passed";
    std::size_t shadow_objects = 0;
    std::vector<ShadowFinding> findings;

    std::string to_json(bool pretty = true) const;
};

/// Audits all `Shadow`-group meshes in `scene` for Virtools planar shadow bleed hazards.
ShadowVerifyReport verify_shadow_geometry(
    const std::vector<btk::extract::SceneObject>& scene,
    double vertical_gap = 2.5,
    double ball_height = 4.0);

/// Projects a 3D world point through a row-major Virtools camera matrix (`fov_rad = 58 deg` horizontal).
std::optional<std::array<double, 3>> project_world_point(
    btk::core::Vec3d world_point,
    const std::array<double, 16>& cam_matrix,
    int width,
    int height,
    double fov_rad = 1.0122909545898438);

struct ShadowDiffMetrics {
    int roi_pixels = 0;
    double peak_delta = 0.0;
    double mean_delta = 0.0;
    int changed_pixels = 0;
};

struct ShadowDifferentialReport {
    std::string status = "passed"; // "passed" | "failed"
    std::vector<std::string> codes;
    bool active_shadow_ok = false;
    bool bleed_checked = false;
    bool bleed_detected = false;
    ShadowDiffMetrics active_shadow{};
    ShadowDiffMetrics upper_bleed{};

    std::string to_json(bool pretty = true) const;
};

/// Positive-control differential shadow check on two RGB image buffers (`width * height * 3` bytes)
/// and boolean ROI masks (`width * height` bytes), matching `ballance.verify.shadow_render`.
ShadowDifferentialReport evaluate_shadow_differential(
    const std::vector<uint8_t>& subject_rgb,
    const std::vector<uint8_t>& shadow_off_rgb,
    const std::vector<uint8_t>& lower_mask,
    const std::vector<uint8_t>& upper_mask,
    double pixel_delta_threshold = 15.0,
    double active_min_peak = 25.0,
    int active_min_pixels = 40,
    double bleed_max_peak = 20.0,
    int bleed_max_pixels = 20);

/// Runs headless `nmo behavior run --headless --shot` to capture a rendered frame.
std::filesystem::path render_headless_shot(
    const std::filesystem::path& level_nmo,
    const btk::core::Nmo& nmo,
    const std::filesystem::path& game_dir,
    const std::filesystem::path& shot_path,
    int frame = 400,
    int seed = 1,
    std::string* observations = nullptr);

} // namespace btk::verify
