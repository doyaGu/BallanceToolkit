#pragma once

#include "btk/core/types.hpp"
#include "btk/extract/scene.hpp"

#include <string>
#include <vector>

namespace btk::verify {

struct CameraSample {
    btk::core::Vec3d ball_pos{};
    btk::core::Vec3d camera_pos{};
    int frame = 0;
};

struct OcclusionHit {
    int sample_index = 0;
    int frame = 0;
    std::string blocker_object;
    double hit_distance = 0.0;
    double ray_length = 0.0;
};

struct CameraOcclusionReport {
    std::string status = "passed"; // "passed" | "failed"
    std::size_t total_samples = 0;
    std::size_t occluded_samples = 0;
    double occluded_fraction = 0.0;
    std::vector<OcclusionHit> hits;

    std::string to_json(bool pretty = true) const;
};

/// Fast Möller-Trumbore sightline occlusion test over all visible `SceneObject`s in `scene`.
CameraOcclusionReport analyze_camera_occlusion(
    const std::vector<btk::extract::SceneObject>& scene,
    const std::vector<CameraSample>& samples,
    double ball_margin = 2.2,
    double max_occluded_fraction = 0.05);

} // namespace btk::verify
