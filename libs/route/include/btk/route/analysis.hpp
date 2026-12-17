#pragma once

#include "btk/core/gltf.hpp"
#include "btk/core/json_util.hpp"
#include "btk/core/types.hpp"
#include "btk/route/falls.hpp"
#include "btk/route/layout.hpp"

#include <array>
#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace btk::route {

// --- 1. Template expansion & mirroring ---
/// Expands `definitions` / `use` (with `${param}` substitution, `repeat`, `mirror`) and applies
/// `overrides`, returning a newly serialized expanded route JSON string.
std::string expand_route_templates(yyjson_val* route_obj);

// --- 2. Geometry clash detection ---
struct ClashWarning {
    std::string message;
    std::string pointer;
    double overlap = 0.0;
};

std::vector<ClashWarning> detect_clashes(const RouteLayout& layout);

// --- 3. Layered death zones ---
struct SupportLayerInput {
    std::string owner;
    int sector = 1;
    bool is_rail = false;
    std::vector<btk::core::Triangle> triangles;
};

struct LayeredFallPolicy {
    bool enabled = false;
    double tile = 25.0;
    double clearance = 18.0;
    double depth = 35.0;
    double quantum = 5.0;
    double margin = 60.0;
    double min_layer_gap = 6.0;
    double upper_ball_clearance = 2.0;
    double lower_ball_clearance = 2.0;
    double max_horiz_speed = 0.72;
    double gravity_per_frame2 = 0.0138889;
    int safety_frames = 2;
    int iterator_overhead_frames = 1;
    int extra_box_count = 0;
    std::string slab_order = "first"; // "first" or "last"
    bool strict_budget = true;
    std::vector<Box6> keepouts;
};

struct LayerDecision {
    int upper_layer = 0;
    std::string upper_owner;
    int lower_layer = 0;
    std::string lower_owner;
    double vertical_gap = 0.0;
    std::string decision; // enclosed_by_walls, legal_transition_only, intercepted_by_death_slab, rejected
    std::string reason;
    double slab_thickness = 0.0;
    double drop_to_slab = 0.0;
    double dwell_frames = 0.0;
    double needed_frames = 0.0;
    int fragment_count = 0;
};

struct LayeredFallResult {
    bool layered = false;
    std::vector<Box6> boxes;
    int under_box_count = 0;
    int inter_layer_box_count = 0;
    int rejected_count = 0;
    std::vector<LayerDecision> decisions;
    std::string death_zones_json;
};

LayeredFallPolicy parse_fall_policy(yyjson_val* route_obj, bool has_vertical_pieces);
LayeredFallPolicy parse_fall_policy(
    yyjson_val* route_obj,
    bool has_vertical_pieces,
    const std::optional<MarkerPlacement>& balloon);

LayeredFallResult compute_layered_fall_boxes(
    const std::vector<SupportLayerInput>& layers,
    const std::vector<Box6>& legal_corridors,
    const LayeredFallPolicy& policy);

// --- 4. Proximity hazard scan & routes_witness.json ---
struct ProximityHazard {
    std::string kind;
    std::string owner;
    int sector = 1;
    std::string target;
    double distance_3d = 0.0;
    double effective_distance = 0.0;
    double threshold = 0.0;
};

struct ProximityScan {
    std::vector<ProximityHazard> hazards;
};

ProximityScan scan_proximity_hazards(const RouteLayout& layout, bool fail_on_hazard = false);
std::string compile_routes_witness_json(const RouteLayout& layout, const ProximityScan& scan);

// --- 5. Scripts & Physics Elevators ---
struct GeneratedPropObject {
    std::string name;
    std::string mesh_file;
    btk::core::Vec3d position{};
    double turn = 0.0;
    std::vector<std::string> groups;
    bool visible = true;
};

struct ScriptsCompileResult {
    bool has_scripts = false;
    std::string scripts_json;
    std::string keyframes_json;
    std::vector<GeneratedPropObject> generated_objects;
    std::vector<ElevatorPlacement> elevators;
    std::vector<Box6> vertical_corridors;
};

ScriptsCompileResult compile_scripts_and_elevators(
    yyjson_val* route_obj,
    const std::filesystem::path& out_dir);

// --- 6. Props & glTF import + semantic anchors + layered shadow receivers ---
struct GltfAnchor {
    std::string prop;
    std::string source_file;
    std::string node;
    std::string kind;
    std::string source;
    btk::core::Vec3d position{};
    btk::core::Vec3d forward{1.0, 0.0, 0.0};
    double yaw = 0.0;
};

struct PropsImportResult {
    std::vector<GeneratedPropObject> objects;
    std::vector<GltfAnchor> anchors;
    std::string props_json;
    std::string gltf_anchors_json;
    std::vector<SupportLayerInput> support_layers;
    std::vector<Box6> shadow_receiver_boxes;
};

/// Collects walkable/solid support layers from sectors, start/checkpoint pads, module_floors, props, and elevators.
std::vector<SupportLayerInput> collect_support_layers(
    const RouteLayout& layout,
    const std::filesystem::path& out_dir,
    const std::optional<std::filesystem::path>& elements_dir = std::nullopt,
    const std::vector<GeneratedPropObject>& extra_objects = {});

PropsImportResult import_props_and_gltf(
    yyjson_val* route_obj,
    const std::filesystem::path& route_dir,
    const std::filesystem::path& out_dir);

// --- 7. Gameplay contracts, scenery, spatial constraints, source map, connections, resources ---
std::string compile_gameplay_contracts_json(yyjson_val* route_obj, const RouteLayout& layout);
std::string compile_scenery_placement_json(yyjson_val* route_obj, const RouteLayout& layout);
std::string compile_spatial_constraints_json(yyjson_val* route_obj, const RouteLayout& layout);
std::string compile_source_map_json(const RouteLayout& layout);
std::string compile_connections_json(const RouteLayout& layout);
std::string compile_resources_json(const RouteLayout& layout, bool native_assets);

} // namespace btk::route
