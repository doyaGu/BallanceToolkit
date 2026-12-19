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
    bool estimated_camera = false;

    std::string to_json(bool pretty = true) const;
};

/// Fast Möller-Trumbore sightline occlusion test over all visible `SceneObject`s in `scene`.
CameraOcclusionReport analyze_camera_occlusion(
    const std::vector<btk::extract::SceneObject>& scene,
    const std::vector<CameraSample>& samples,
    double ball_margin = 2.2,
    double max_occluded_fraction = 0.05);

// --- Full 4-way overhead InGameCam analyzer (`ballance.verify.camera_occlusion`) ---
struct TrackCameraSample {
    btk::core::Vec3d position{}; // surface point (ball center is +2.0 Y)
    std::string label;
    std::string chain_id;
    std::optional<btk::core::Vec2d> heading;
    double slope = 0.0;
    int frame = -1;
};

struct CameraDestination {
    std::string area;
    core::Vec3d position;
    int frame;
};

struct CameraOverlook {
    CameraDestination target;
    int frame;
    std::vector<std::string> directions;
};

struct CameraHotspot {
    std::string kind; // "blind_spot" | "forced_switch" | "lookahead_blocked" | "partial_occlusion"
    btk::core::Vec3d position{};
    std::string label;
    std::string primary_occluder;
    double occluded_fraction = 1.0;
    std::vector<std::string> blocked{};
};

struct CameraCue {
    CameraDestination target;
    int first, last;
    std::string object;
};

struct CameraOcclusion4WayOptions {
    double sample_step = 2.5;
    double self_clearance = 1.65;
    double occluded_ray_fraction = 0.5;
    double ball_ray_radius_scale = 0.7; // 1.4u
    double lookahead_distance = 5.0;
    double max_chain_gap = 6.5;
    bool strict = false;
    std::vector<CameraDestination> destinations;
    double frame_ms = 16.667;
    std::vector<CameraCue> cues;
};

struct CameraOcclusion4WayReport {
    std::string status = "passed"; // "passed" | "review" | "failed" | "unavailable"
    bool ordered_path = false;
    std::size_t transitions_tested = 0;
    std::size_t samples_tested = 0;
    std::size_t occluded_samples = 0;
    std::size_t blind_spots = 0;
    std::size_t forced_switches = 0;
    std::size_t lookahead_blocked_samples = 0;
    int min_switches = 0;
    std::vector<btk::core::Vec3d> blind_spot_positions;
    std::vector<btk::core::Vec3d> partial_occlusion_positions;
    std::vector<CameraHotspot> all_findings;
    std::vector<CameraOverlook> overlooks;
    std::vector<CameraOverlook> cue_views;

    std::string to_json(bool pretty = true) const;
};

std::vector<TrackCameraSample> sample_camera_path(const std::vector<btk::core::Vec3d>& points, double step);

/// Extracts surface sample points from visible drivable floor/rail triangles in `scene`.
std::vector<TrackCameraSample> extract_camera_samples(
    const std::vector<btk::extract::SceneObject>& scene,
    double sample_step = 2.5);

/// Full 4-direction overhead InGameCam (`+X/+Z/-X/-Z`, `(±22, 35, ±22)`) 5-ray bundle occlusion,
/// forced-switch continuity, and lookahead analysis.
CameraOcclusion4WayReport analyze_camera_occlusion_4way(
    const std::vector<btk::extract::SceneObject>& scene,
    const std::vector<TrackCameraSample>& samples = {},
    const CameraOcclusion4WayOptions& opts = {});

/// Ranks and spatially deduplicates top camera hotspots (`min_separation = 18.0u`).
std::vector<CameraHotspot> hotspot_points(
    const CameraOcclusion4WayReport& report,
    std::size_t limit = 3,
    double min_separation = 18.0);

} // namespace btk::verify
