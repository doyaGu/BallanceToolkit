#pragma once

#include "btk/autoplay/guide.hpp"
#include "btk/autoplay/modules.hpp"
#include "btk/core/types.hpp"
#include "btk/extract/scene.hpp"
#include "btk/verify/camera_occlusion.hpp"
#include "btk/verify/traces.hpp"

#include <map>
#include <optional>
#include <string>
#include <vector>

namespace btk::verify {

struct TopologyBranchSpec {
    std::string id;
    std::vector<core::Vec3d> waypoints;
    std::optional<std::string> required_ball;
    double radius = 3.5;
};

struct TopologyMarker {
    std::string id;
    std::string kind; // "start" | "checkpoint" | "finish"
    core::Vec3d position{};
    int sector = 1;
};

struct TopologyOptions {
    std::string start_ball = "Wood";
    std::vector<std::string> finish_balls{"Wood", "Paper"};
    double cell_size = 10.0;
    double layer_separation = 5.0;
    double min_shortcut_drop = 5.0;
    int min_trap_nodes = 4;
    std::vector<TopologyBranchSpec> branches;
    std::vector<TopologyMarker> markers; // auto-extracted from scene if empty
    std::vector<extract::SceneObject> parts; // optional retail ground_parts (PS/PE/P_Modul meshes)
    std::vector<autoplay::FanField> fans;
    std::map<std::string, core::Vec3d> trafos; // auto-extracted from scene if empty
};

struct TopologyTrap {
    std::string kind; // "checkpoint_softlock" | "ball_lock" | "one_way_dead_end"
    std::string ball;
    int node_count = 0;
    core::Vec3d centroid{};
    core::Vec3d sample{};
    std::string detail;
};

struct TopologyBranchResult {
    std::string id;
    std::string status; // "passed" | "failed"
    bool reachable_from_start = false;
    bool reaches_finish = false;
    int waypoints_reached = 0;
    int total_waypoints = 0;
    std::string reason;
};

struct TopologyDropShortcut {
    core::Vec3d from{};
    core::Vec3d to{};
    std::string ball;
    double drop = 0.0;
    double horizontal_span = 0.0;
    int rolling_detour_steps = 0;
    bool skips_checkpoint = false;
    int skipped_sector = 0;
};

struct TopologyReport {
    std::string status = "passed"; // "passed" | "failed"
    int nodes = 0;
    int reachable_states = 0;
    int coreachable_states = 0;
    bool finish_reachable = false;
    int columns = 0;
    int stacked_columns = 0;     // >= 2 vertical layers
    int multi_layer_columns = 0; // >= 3 vertical layers
    int max_layers = 0;
    std::vector<TopologyTrap> traps;
    std::vector<TopologyBranchResult> branches;
    std::vector<TopologyDropShortcut> drop_shortcuts;
    std::vector<std::string> findings;

    std::string to_json(bool pretty = true) const;
};

/// Builds a 3D navigation state graph from static level geometry, fans, and transformers,
/// checking reachability, geometric softlocks (one-way dead ends, ball locks, checkpoint locks),
/// branch completeness, vertical stacked-layer counts, and vertical drop shortcuts.
TopologyReport analyze_topology(
    const std::vector<extract::SceneObject>& scene,
    const TopologyOptions& opts = {});

struct RevisitVisitOcclusion {
    std::string area;
    int visit_index = 0;
    int first_frame = 0;
    int last_frame = 0;
    double mean_y = 0.0;
    std::string ball;
    std::string status = "passed"; // "passed" | "review" | "failed"
    std::size_t samples_tested = 0;
    std::size_t occluded_samples = 0;
    std::size_t blind_spots = 0;
    std::size_t forced_switches = 0;
    std::vector<std::string> primary_occluders;
};

struct RevisitOcclusionReport {
    std::string status = "passed"; // "passed" | "review" | "failed"
    int areas_checked = 0;
    int multi_visit_areas = 0;
    int visits_checked = 0;
    int occluded_visits = 0;
    std::vector<RevisitVisitOcclusion> visits;

    std::string to_json(bool pretty = true) const;
};

/// Evaluates vanilla 4-way camera occlusion separately for each pass through named
/// multi-visit 3D areas so occluded lower layers are pinpointed by visit index and elevation.
RevisitOcclusionReport analyze_revisit_occlusion(
    const std::vector<extract::SceneObject>& scene,
    const std::vector<TraceRow>& trace,
    const std::vector<TraceArea>& areas,
    const CameraOcclusion4WayOptions& cam_opts = {});

} // namespace btk::verify
