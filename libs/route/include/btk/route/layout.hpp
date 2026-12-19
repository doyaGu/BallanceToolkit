#pragma once

#include "btk/core/geometry.hpp"
#include "btk/core/json_util.hpp"
#include "btk/core/obj.hpp"
#include "btk/core/types.hpp"
#include "btk/kit/floors.hpp"
#include "btk/kit/rails.hpp"
#include "btk/kit/shapes.hpp"
#include "btk/route/falls.hpp"

#include <array>
#include <filesystem>
#include <functional>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace btk::route {

// Measured retail Ballance constants (matching ballance/game/measures.py)
inline constexpr double kRoadAboveMarker = 1.26;
inline constexpr double kStartOpening = 7.39;
inline constexpr double kStartGap = 1.30;
inline constexpr double kCheckpointOpening = 4.92;
inline constexpr double kCheckpointGap = 0.87;
inline constexpr double kFunnelLength = 5.0;
inline constexpr double kBalloonReach = 22.08;
inline constexpr double kBalloonBelowRoad = 0.01;
inline constexpr double kFirstResetAbove = 3.65;
inline constexpr double kResetAbove = 3.33;
inline constexpr double kSkyBelow = 180.0;

inline constexpr double kFloorWide = 10.0;
inline constexpr double kRailRingStep = 5.0;
inline constexpr double kHairpinGap = 1.3;
inline constexpr double kRailingArm = 4.76;
inline constexpr double kRailingInset = 0.24;
inline constexpr double kRailingBridge = 5.64;

inline constexpr double kBeamJoin = 11.4;
inline constexpr double kBeamBelow = 0.935;
inline constexpr double kBeamTurnGap = 8.0;
inline constexpr double kBeamTurnRun = 6.75;

inline constexpr double kPillarInset = 2.5;
inline constexpr double kBallRadius = 2.0;
inline constexpr double kBoxPile = 5.4;
inline constexpr double kClashHeadroom = 4.5;
inline constexpr double kClashRailRoom = 3.6;
inline constexpr double kFanBelow = 0.35;
inline constexpr double kFanReach = 16.0;

struct PortSection {
    std::string kind = "floor"; // "floor" or "rail"
    double bank = 0.0;
    double width = btk::kit::kFloorNarrow;
    btk::kit::SectionProfile profile = btk::kit::v_section();
    double depth = btk::kit::kFloorWall;
    double gauge = btk::kit::kRailGauge;
    double radius = btk::kit::kRailTube;

    bool is_standard_floor() const noexcept;
    bool is_standard_rail() const noexcept;
};

struct Port {
    std::string role = "exit";
    btk::core::Vec3d position{}; // (x, h, z)
    btk::core::Heading2 heading{-1.0, 0.0};
    PortSection section{};
    double distance = 0.0;
    double slope = 0.0;
    bool smooth = false;
};

enum class FloorKind {
    Road,
    Wide,
    Area,
    Turn,
    Rail,
    Beam,
    Fall,
    Log,
    Trough,
    Node,
    Trafo,
    Module,
};

struct PlacedElement {
    std::string kind;
    int sector = 1;
    btk::core::Vec3d position{};
    double turn = 0.0;
};

struct PlacedModuleFloor {
    std::string kind;
    int sector = 1;
    btk::core::Vec3d position{};
    double turn = 0.0;
};

struct PillarPlacement {
    int sector = 1;
    btk::core::Vec3d position{};
};

struct HousingPlacement {
    int sector = 1;
    btk::core::Vec3d position{};
};

struct SwitchNode {
    std::string name;
    int sector = 1;
    btk::core::Vec3d position{};
    btk::core::Heading2 heading{1.0, 0.0};
    double rail_y = 0.0;
};

struct NamedLocation {
    std::string name;
    int sector = 1;
    btk::core::Vec3d position{};
    btk::core::Heading2 heading{1.0, 0.0};
    double width = btk::kit::kFloorNarrow;
    std::map<std::string, Port> ports;
};

struct NamedNodeMeta {
    std::optional<std::size_t> grid_idx;
    std::size_t step = 0;
    std::size_t first_point = 0;
    std::vector<std::pair<std::pair<double, double>, btk::core::Heading2>> free_sides;
};

struct ElementRuntimeMeta {
    std::string runtime_variant;
    std::string entity_id;
    std::string native_name;
};

struct RoutePointEntry {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    std::optional<double> lift_y;
    std::optional<int> hold_frames;
    std::optional<std::string> hint;
    std::optional<std::string> hint_json;
    std::optional<double> wait_seat;
    std::optional<std::array<double, 2>> wait_target_xz;
    std::optional<double> wait_reach;
};

struct ElevatorPlacement {
    std::string id;
    std::string script_name;
    std::string platform_name;
    std::string anchor;
    std::string axis_start;
    std::string axis_end;
    btk::core::Vec3d rest_position{};
    btk::core::Vec3d size{5.0, 1.0, 5.0};
    double yaw = 0.0;
    double rise = 10.0;
    double top_surface_bottom_y = 0.0;
    double top_surface_top_y = 10.0;
    std::optional<int> sector;
    Box6 corridor{};
    std::string mesh_file;
    std::vector<std::string> groups;
};

struct PlacementPose {
    btk::core::Vec3d position{};
    btk::core::Heading2 heading{-1.0, 0.0};
};

struct OpenConnection {
    std::string from_entity;
    std::string to_entity;
    std::string reason;
    double distance = 0.0;
};

struct DetachedMechanism {
    std::string id;
    std::string kind;
    int sector = 1;
    btk::core::Vec3d position{};
    double yaw = 0.0;
    bool include_housing = false;
    std::string host;
};

struct SceneryPlacement {
    std::string id;
    std::string kind;
    std::string role;
    std::string parent;
    int sector = 1;
    btk::core::Vec3d position{};
    double turn = 0.0;
    std::string source = "auto";
    bool omitted = false;
};

struct SceneryBinding {
    std::string id;
    std::string kind;
    std::string role;
    std::string parent;
    std::string action;
    std::string source;
    btk::core::Vec3d from{};
    btk::core::Vec3d to{};
    double turn = 0.0;
    bool braced = false;
    std::string rule_json;
};

struct BranchRecord {
    std::string id;
    std::string role;
    std::string end_mode;
    int sector = 1;
    std::size_t from_step = 0;
    std::size_t from_piece_index = 0;
    std::string to_node;
    std::string to_port;
    std::optional<int> to_sector;
    bool visit = false;
    bool take = false;
    bool cross_sector = false;
    std::optional<int> deck;
    std::optional<double> rise;
    btk::core::Vec3d entry_pos{};
    btk::core::Heading2 entry_heading{-1.0, 0.0};
    btk::core::Vec3d exit_pos{};
    btk::core::Heading2 exit_heading{-1.0, 0.0};
    std::string entry_ball = "Wood";
    std::string exit_ball = "Wood";
    std::vector<btk::core::Vec3d> waypoints_3d;
    std::string metadata_json;
};

struct MarkerPlacement {
    btk::core::Vec3d position{};
    btk::core::Heading2 heading{-1.0, 0.0};
};

struct PartRecord {
    std::size_t step = 0;
    int sector = 1;
    std::string what;
    std::size_t index = 0;
    std::size_t branch = 0;
    std::optional<std::size_t> after;
    std::optional<std::size_t> joins;
    std::string entity_id;
    std::string pointer;
    std::optional<int> deck;
    std::vector<std::size_t> grid_indices;
    std::vector<PlacedModuleFloor> module_floors;
    std::vector<PlacedElement> elements;
    std::vector<PlacedElement> modules;
    std::vector<PillarPlacement> pillars;
    std::vector<MarkerPlacement> marks;
    std::vector<std::string> mark_kinds;
    std::optional<btk::core::Vec3d> end_pos;
    std::optional<btk::core::Heading2> end_heading;
};

struct SectorData {
    std::vector<btk::kit::Floors> grids;
    btk::core::MeshBuilder extras_mesh;
    btk::core::MeshBuilder blocks_mesh;
    btk::core::MeshBuilder stopper_mesh;
    btk::core::MeshBuilder decoration_mesh;
    btk::kit::Rails rails;
    std::vector<std::vector<btk::core::Vec3d>> railings;

    std::vector<std::string> floor_files;
    std::vector<std::string> block_files;
    std::vector<std::string> stopper_files;
    std::vector<std::string> rail_files;
    std::vector<std::string> rib_files;
    std::vector<std::string> railing_files;
    std::map<std::string, std::vector<std::string>> stopper_chunk_owners;
    std::vector<std::pair<std::vector<std::string>, btk::core::MeshBuilder>> tagged_stopper_meshes;

    btk::kit::Floors& add_grid(double ox, double oz) {
        grids.emplace_back(std::make_pair(ox, oz));
        return grids.back();
    }
};

struct SectorStartInfo {
    std::string ball = "Wood";
    std::size_t point_index = 0;
};

struct TrackCursor {
    double x = 0.0;
    double z = 0.0;
    double h = 0.0;
    btk::core::Heading2 d{-1.0, 0.0};
    double width = btk::kit::kFloorNarrow;
    std::optional<int> deck;
    std::optional<std::vector<btk::kit::Ring>> active_run;
    bool active_beam = false;
    std::size_t grid_idx = 0;
    FloorKind floor = FloorKind::Road;
    double trough_len = 0.0;
    double railed = 0.0;
    bool off_floor = false;
    std::optional<Port> free_port;
    std::optional<double> slope;
    std::optional<std::size_t> element_grid_idx;
    double last_road_len = 0.0;
    std::optional<std::size_t> step;
};

struct RouteLayout {
    std::string name;
    std::pair<double, double> start{0.0, 0.0};
    btk::core::Heading2 heading{-1.0, 0.0};
    double marker_y = -kRoadAboveMarker;
    std::vector<SectorData> sectors;
    std::vector<std::string> room_semantics;
    std::vector<PlacedElement> elements;
    std::vector<PlacedElement> modules;
    std::map<std::string, std::size_t> mechanism_ids;
    std::vector<PlacedModuleFloor> module_floors;
    std::vector<PlacedModuleFloor> supports;
    std::vector<PillarPlacement> pillars;
    std::vector<HousingPlacement> housings;
    std::vector<ElevatorPlacement> elevators;
    std::vector<Box6> vertical_corridors;
    bool has_vertical_pieces = false;
    std::map<std::string, SwitchNode> switches;
    std::set<std::string> used_switches;
    std::map<std::string, NamedLocation> exit_poses;
    std::map<std::string, NamedLocation> entry_poses;
    std::map<std::string, NamedLocation> named;
    std::map<std::string, NamedNodeMeta> node_meta;
    std::map<std::size_t, ElementRuntimeMeta> element_meta;
    std::map<std::size_t, ElementRuntimeMeta> module_meta;
    std::vector<MarkerPlacement> checkpoints;
    std::optional<MarkerPlacement> balloon;
    std::set<std::string> trafos;
    std::string last_ball = "Wood";
    std::vector<SectorStartInfo> sector_starts;
    std::vector<std::array<double, 2>> points;
    std::vector<btk::core::Vec3d> points3d;
    std::vector<RoutePointEntry> point_entries;
    std::vector<std::string> warnings;
    std::vector<std::optional<std::string>> warning_pointers;
    std::map<std::pair<int, int>, std::string> piece_pointers;
    std::map<std::string, PlacementPose> placements;
    std::vector<OpenConnection> open_connections;
    std::vector<DetachedMechanism> detached_mechanisms;
    std::vector<SceneryPlacement> scenery_items;
    std::vector<SceneryBinding> scenery_bindings;
    std::map<std::string, std::pair<std::string, std::string>> lamp_anchors;
    std::map<std::pair<int, std::string>, std::string> native_stopper_names;
    std::vector<BranchRecord> branch_records;
    bool has_branch_roles = false;
    std::vector<std::string> auto_passages_json;
    std::vector<PartRecord> parts;

    std::array<double, 4> bounds_xz() const noexcept;
    double min_y() const noexcept;
    std::string plan_summary() const;
};

/// Lays out a parsed `route.json` document into geometry grids, rails, elements, and markers.
/// Supports all 31 piece kinds in `specs/piece_catalog.json`.
RouteLayout layout_route(yyjson_val* route_obj);

struct BuildRouteOptions {
    std::string name = "Level";
    std::optional<std::filesystem::path> elements_dir;
    std::optional<std::filesystem::path> route_dir;
    bool incremental = false;
    // A workspace draft may live apart from its immutable input assets.
    std::optional<std::filesystem::path> scene_asset_root;
    // Alternate, immutable generation for draft-to-draft mesh reuse.
    std::optional<std::filesystem::path> scene_reuse_from;
    bool fail_on_proximity_hazard = false;
    // Scene packs are validated inside the build transaction before either output is replaced.
    std::optional<std::filesystem::path> scene_package;
    std::function<void(const std::filesystem::path&, const std::filesystem::path&)> pack_scene;
};

struct BuildRouteResult {
    int exit_code = 0;
    std::filesystem::path manifest_path;
    std::vector<std::string> warnings;
    std::size_t sector_count = 0;
    std::size_t object_count = 0;
    std::size_t reused_meshes = 0;
    std::size_t rebuilt_meshes = 0;
};

/// Compiles `route.json` into a packable level directory (`manifest.json`, OBJs, `route_points.json`,
/// `route_sectors.json`, `route_plan.txt`, `build_warnings.json`, fall zones).
BuildRouteResult build_route_file(
    const std::filesystem::path& route_json_path,
    const std::filesystem::path& out_dir,
    const BuildRouteOptions& opts = {});

BuildRouteResult build_route_doc(
    yyjson_val* route_obj,
    const std::filesystem::path& out_dir,
    const BuildRouteOptions& opts = {});

} // namespace btk::route
