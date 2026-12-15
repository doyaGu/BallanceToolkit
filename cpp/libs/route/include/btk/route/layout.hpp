#pragma once

#include "btk/core/geometry.hpp"
#include "btk/core/json_util.hpp"
#include "btk/core/obj.hpp"
#include "btk/core/types.hpp"
#include "btk/kit/floors.hpp"
#include "btk/kit/rails.hpp"
#include "btk/route/falls.hpp"

#include <array>
#include <filesystem>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace btk::route {

inline constexpr double kRoadAboveMarker = 0.0;
inline constexpr double kStartOpening = 2.5;
inline constexpr double kStartGap = 2.5;
inline constexpr double kCheckpointOpening = 2.5;
inline constexpr double kCheckpointGap = 2.5;
inline constexpr double kFunnelLength = 5.0;
inline constexpr double kBalloonReach = 7.5;
inline constexpr double kBalloonBelowRoad = 1.0;
inline constexpr double kFirstResetAbove = 3.0;
inline constexpr double kResetAbove = 3.0;
inline constexpr double kSkyBelow = 40.0;

struct SectorData {
    std::vector<btk::kit::Floors> grids;
    btk::core::MeshBuilder extras_mesh;
    btk::core::MeshBuilder blocks_mesh;
    btk::core::MeshBuilder decoration_mesh;
    btk::kit::Rails rails;
    std::vector<std::vector<btk::core::Vec3d>> railings;

    std::vector<std::string> floor_files;
    std::vector<std::string> block_files;
    std::vector<std::string> rail_files;
    std::vector<std::string> rib_files;
    std::vector<std::string> railing_files;

    btk::kit::Floors& add_grid(double ox, double oz) {
        grids.emplace_back(std::make_pair(ox, oz));
        return grids.back();
    }
};

struct PlacedElement {
    std::string kind;
    int sector = 1;
    btk::core::Vec3d position{};
    double turn = 0.0;
};

struct MarkerPlacement {
    btk::core::Vec3d position{};
    btk::core::Heading2 heading{-1.0, 0.0};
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
    int deck = 0;
    std::optional<std::vector<btk::kit::Ring>> active_run;
    bool active_beam = false;
    std::size_t grid_idx = 0;
};

struct RouteLayout {
    std::string name;
    std::pair<double, double> start{0.0, 0.0};
    btk::core::Heading2 heading{-1.0, 0.0};
    double marker_y = -kRoadAboveMarker;
    std::vector<SectorData> sectors;
    std::vector<PlacedElement> elements;
    std::vector<PlacedElement> modules;
    std::vector<MarkerPlacement> checkpoints;
    std::optional<MarkerPlacement> balloon;
    std::set<std::string> trafos;
    std::string last_ball = "Wood";
    std::vector<SectorStartInfo> sector_starts;
    std::vector<std::array<double, 2>> points;
    std::vector<std::string> warnings;

    std::array<double, 4> bounds_xz() const noexcept;
    double min_y() const noexcept;
    std::string plan_summary() const;
};

/// Lays out a parsed `route.json` document into geometry grids, rails, elements, and markers.
RouteLayout layout_route(yyjson_val* route_obj);

struct BuildRouteOptions {
    std::string name = "Level";
    std::optional<std::filesystem::path> elements_dir;
    bool incremental = false;
};

struct BuildRouteResult {
    int exit_code = 0;
    std::filesystem::path manifest_path;
    std::vector<std::string> warnings;
    std::size_t sector_count = 0;
    std::size_t object_count = 0;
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
