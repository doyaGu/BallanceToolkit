#pragma once

#include "btk/route/layout.hpp"
#include "btk/core/obj.hpp"

#include <array>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace btk::route::detail {

btk::core::MeshBuilder floor_underside(const std::filesystem::path& file);
BuildRouteResult build_scene(yyjson_val* source, const std::filesystem::path& file, std::string_view digest,
                             const std::filesystem::path& out, const BuildRouteOptions& opts);

struct RampSpec {
    double y0 = 0.0;
    double y1 = 0.0;
    double len = 0.0;
};

inline std::pair<double, double> at_local(
    double x, double z, btk::core::Heading2 d, double along, double right = 0.0) noexcept {
    // Virtools LH Y-up: right(d) = (d.y, -d.x)
    return {x + d.x * along + d.y * right, z + d.y * along - d.x * right};
}

inline std::array<double, 4> rect_of(
    double x, double z, btk::core::Heading2 d, double len, double width) noexcept {
    const auto [a0, b0] = at_local(x, z, d, 0.0, -width / 2.0);
    const auto [a1, b1] = at_local(x, z, d, len, width / 2.0);
    return {a0, b0, a1, b1};
}

inline std::array<double, 4> across_of(
    double x, double z, btk::core::Heading2 d, double width) noexcept {
    const auto [a0, b0] = at_local(x, z, d, 0.0, -width / 2.0);
    const auto [a1, b1] = at_local(x, z, d, 0.0, width / 2.0);
    return {a0, b0, a1, b1};
}

inline std::pair<int, int> heading_i(btk::core::Heading2 d) noexcept {
    return {static_cast<int>(std::llround(d.x)), static_cast<int>(std::llround(d.y))};
}

inline btk::core::Heading2 snap_cardinal(btk::core::Heading2 d) {
    if (std::abs(d.x) >= std::abs(d.y)) {
        if (std::abs(d.y) > 1e-4) {
            throw std::invalid_argument("heading must be cardinal (+x/-x/+z/-z) for grid pieces");
        }
        return {d.x >= 0.0 ? 1.0 : -1.0, 0.0};
    }
    if (std::abs(d.x) > 1e-4) {
        throw std::invalid_argument("heading must be cardinal (+x/-x/+z/-z) for grid pieces");
    }
    return {0.0, d.y >= 0.0 ? 1.0 : -1.0};
}

btk::core::Heading2 parse_heading_str(std::string_view s);
double element_lift(std::string_view kind);

void record_point(RouteLayout& layout, double x, double y, double z);

inline void sync_point_entries(RouteLayout& layout) {
    while (layout.point_entries.size() < layout.points.size()) {
        const std::size_t idx = layout.point_entries.size();
        const auto& xz = layout.points[idx];
        const double py = (idx < layout.points3d.size()) ? layout.points3d[idx].y : 0.0;
        RoutePointEntry entry;
        entry.x = xz[0];
        entry.y = py;
        entry.z = xz[1];
        layout.point_entries.push_back(std::move(entry));
    }
}

inline void record_point(RouteLayout& layout, const RoutePointEntry& entry) {
    sync_point_entries(layout);
    record_point(layout, entry.x, entry.y, entry.z);
    if (layout.point_entries.size() < layout.points.size()) {
        layout.point_entries.push_back(entry);
    } else if (!layout.point_entries.empty()) {
        layout.point_entries.back() = entry;
    }
}

inline void record_point(
    RouteLayout& layout,
    double x,
    double y,
    double z,
    std::optional<double> lift_y,
    std::optional<std::string> hint = std::nullopt,
    std::optional<std::string> hint_json = std::nullopt) {
    RoutePointEntry entry;
    entry.x = x;
    entry.y = y;
    entry.z = z;
    entry.lift_y = lift_y;
    entry.hint = std::move(hint);
    entry.hint_json = std::move(hint_json);
    record_point(layout, entry);
}

inline void record_point(
    RouteLayout& layout,
    double x,
    double y,
    double z,
    std::optional<double> lift_y,
    int hold_frames,
    std::optional<std::string> hint = std::nullopt) {
    RoutePointEntry entry;
    entry.x = x;
    entry.y = y;
    entry.z = z;
    entry.lift_y = lift_y;
    entry.hold_frames = hold_frames;
    entry.hint = std::move(hint);
    record_point(layout, entry);
}
void open_grid_edge(btk::kit::Floors& grid, double x, double z, btk::core::Heading2 d, double width);
void dock_grid_edge(btk::kit::Floors& grid, double x, double z, btk::core::Heading2 d);
void flush_active_run(SectorData& sec, TrackCursor& tr);

void prepare_grid(RouteLayout& layout, int sec_idx, SectorData& sec, TrackCursor& tr, std::string_view incoming_kind);
void dock_wide_enter(RouteLayout& layout, int sec_idx, SectorData& sec, TrackCursor& tr);
void dock_wide_exit(RouteLayout& layout, int sec_idx, SectorData& sec, TrackCursor& tr);

void lay_railing(
    RouteLayout& layout,
    int sec_idx,
    SectorData& sec,
    const std::vector<std::pair<double, double>>& posts,
    const std::vector<double>& rims,
    btk::core::Heading2 in0,
    btk::core::Heading2 in1);

void lay_corner_railing(
    RouteLayout& layout,
    int sec_idx,
    SectorData& sec,
    std::pair<double, double> corner,
    btk::core::Heading2 u,
    btk::core::Heading2 v,
    double rim);

void lay_side_railings(
    RouteLayout& layout,
    int sec_idx,
    SectorData& sec,
    std::pair<double, double> start,
    btk::core::Heading2 d,
    double len,
    double width,
    double rim0,
    double rim1,
    std::string_view sides,
    double inset = kRailingInset);

void place_elements(
    RouteLayout& layout,
    int sec_idx,
    SectorData& sec,
    yyjson_val* elems,
    std::pair<double, double> start_p,
    btk::core::Heading2 start_d,
    const RampSpec& ramp,
    std::optional<std::size_t> area_grid_idx);

std::string detect_piece_kind(yyjson_val* piece);

void lay_piece_dispatch(
    RouteLayout& layout,
    int sec_idx,
    SectorData& sec,
    yyjson_val* piece,
    TrackCursor& tr,
    yyjson_val* defs);

void lay_branches(
    RouteLayout& layout,
    int sec_idx,
    SectorData& sec,
    yyjson_val* branches,
    const std::map<std::string, std::pair<std::pair<double, double>, btk::core::Heading2>>& sides,
    double base_h,
    yyjson_val* defs);

// Family 1-3 (pieces.cpp)
std::optional<RampSpec> lay_road(RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val* piece, TrackCursor& tr);
std::optional<RampSpec> lay_turn(RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val* piece, TrackCursor& tr);
std::optional<RampSpec> lay_area(RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val* piece, TrackCursor& tr, yyjson_val* defs);
std::optional<RampSpec> lay_trafo(RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val* piece, TrackCursor& tr);
std::optional<RampSpec> lay_node(RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val* piece, TrackCursor& tr, yyjson_val* defs);
std::optional<RampSpec> lay_fall(RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val* piece, TrackCursor& tr);
std::optional<RampSpec> lay_rail(RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val* piece, TrackCursor& tr);
std::optional<RampSpec> lay_rail_turn(RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val* piece, TrackCursor& tr);
std::optional<RampSpec> lay_beam(RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val* piece, TrackCursor& tr);
std::optional<RampSpec> lay_beam_turn(RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val* piece, TrackCursor& tr);
std::optional<RampSpec> lay_module(RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val* piece, TrackCursor& tr);
std::optional<RampSpec> lay_fan(RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val* piece, TrackCursor& tr);
std::optional<RampSpec> lay_tower(RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val* piece, TrackCursor& tr);
std::optional<RampSpec> lay_cradle(RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val* piece, TrackCursor& tr);
std::optional<RampSpec> lay_log(RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val* piece, TrackCursor& tr);
std::optional<RampSpec> lay_trough(RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val* piece, TrackCursor& tr);
std::optional<RampSpec> lay_walkway(RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val* piece, TrackCursor& tr);
std::optional<RampSpec> lay_plank(RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val* piece, TrackCursor& tr);
std::optional<RampSpec> lay_twist(RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val* piece, TrackCursor& tr);
std::optional<RampSpec> lay_jump(RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val* piece, TrackCursor& tr);
std::optional<RampSpec> lay_spiral(RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val* piece, TrackCursor& tr);

// Family 4 (freeform.cpp)
void lay_freeform(
    RouteLayout& layout,
    int sec_idx,
    SectorData& sec,
    std::string_view kind,
    yyjson_val* piece,
    TrackCursor& tr,
    yyjson_val* defs);

void lay_floor_path_spec(
    RouteLayout& layout,
    int sec_idx,
    SectorData& sec,
    yyjson_val* spec,
    yyjson_val* elems,
    TrackCursor& tr);

void lay_rail_path_spec(
    RouteLayout& layout,
    int sec_idx,
    SectorData& sec,
    yyjson_val* spec,
    yyjson_val* elems,
    TrackCursor& tr);

// Family 5 (vertical.cpp)
std::optional<RampSpec> lay_vertical(
    RouteLayout& layout,
    int sec_idx,
    SectorData& sec,
    std::string_view kind,
    yyjson_val* piece,
    TrackCursor& tr,
    yyjson_val* defs);

// Family 6 (room_slice.cpp)
void lay_room(
    RouteLayout& layout,
    int sec_idx,
    SectorData& sec,
    yyjson_val* piece,
    TrackCursor& tr);

} // namespace btk::route::detail
