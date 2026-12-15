#pragma once

#include "btk/core/obj.hpp"
#include "btk/core/types.hpp"

#include <array>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace btk::rooms {

inline constexpr double kRoomTile = 7.5;
inline constexpr double kRoomWallT = 0.5;
inline constexpr double kRoomWallH = 6.0;
inline constexpr double kRoomFloorD = 5.0;
inline constexpr double kRoomLintelBottom = 4.45;
inline constexpr double kRoomLintelTop = 6.5;
inline constexpr double kRoomBoxSize = 5.0;
inline constexpr double kRoomPitWidth = 6.2;
inline constexpr double kRoomPitDepth = 5.08;
inline constexpr double kRoomDeckH = 12.0;
inline constexpr double kRoomStopperT = 0.3;
inline constexpr double kRoomStopperYBot = 0.1;
inline constexpr double kRoomStopperYTop = 4.5;
inline constexpr double kRoomBorderWidth = 1.25;

struct SolidBox {
    double x0 = 0.0, x1 = 0.0;
    double y0 = 0.0, y1 = 0.0;
    double z0 = 0.0, z1 = 0.0;
    std::string label;
};

struct MeshOverlap {
    std::string a;
    std::string b;
    double ox = 0.0;
    double oy = 0.0;
    double oz = 0.0;
};

void add_textured_box(
    btk::core::MeshBuilder& mesh,
    double x0, double x1,
    double y0, double y1,
    double z0, double z1,
    std::string_view top_mat = "Floor_Top_Boderless",
    std::string_view side_mat = "Floor_Side",
    std::optional<std::string_view> bottom_mat = std::nullopt,
    double uv_scale = 0.2,
    std::vector<SolidBox>* solids = nullptr,
    std::string_view label = "",
    std::string_view top_uv_axis = "world");

void add_bordered_floor_box(
    btk::core::MeshBuilder& mesh,
    double x0, double x1,
    double y0, double y1,
    double z0, double z1,
    const std::set<std::string>& bordered_sides,
    const std::map<std::string, double>& wall_insets = {},
    std::string_view interior_mat = "Floor_Top_Boderless",
    std::string_view border_mat = "Floor_Top_Border",
    std::string_view flat_mat = "Floor_Top_Flat",
    std::string_view side_mat = "Floor_Side",
    double uv_scale = 0.2,
    char travel_axis = 'x',
    std::vector<SolidBox>* solids = nullptr,
    std::string_view label = "");

void add_convex_quad_prism(
    btk::core::MeshBuilder& mesh,
    std::array<std::pair<double, double>, 4> pts_xz,
    double y0, double y1,
    std::string_view top_mat = "Floor_Top_Boderless",
    std::string_view side_mat = "Floor_Side",
    double uv_scale = 0.2,
    std::vector<SolidBox>* solids = nullptr,
    std::string_view label = "");

std::vector<MeshOverlap> check_mesh_overlaps(
    const std::vector<SolidBox>& solids,
    double eps = 1e-3);

void add_oriented_box(
    btk::core::MeshBuilder& mesh,
    double ox, double oz,
    double dx, double dz,
    double a0, double a1,
    double y0, double y1,
    double c0, double c1,
    std::string_view top_mat = "Floor_Top_Boderless",
    std::string_view side_mat = "Floor_Side",
    std::vector<SolidBox>* solids = nullptr,
    std::string_view label = "");

void add_bridge_corridor(
    btk::core::MeshBuilder& floor_mesh,
    btk::core::MeshBuilder& wall_mesh,
    double sx, double sz,
    double dx, double dz,
    double length,
    double y,
    double width = 5.6,
    bool walls = true,
    std::string_view top_mat = "Floor_Top_Flat",
    std::vector<SolidBox>* solids = nullptr,
    std::string_view label = "");

void add_sloped_box(
    btk::core::MeshBuilder& mesh,
    double ox, double oz,
    double dx, double dz,
    double a0, double a1,
    double y_bot0, double y_top0,
    double y_bot1, double y_top1,
    double c0, double c1,
    std::string_view top_mat = "Floor_Top_Flat",
    std::string_view side_mat = "Floor_Side",
    double uv_scale = 0.2,
    std::vector<SolidBox>* solids = nullptr,
    std::string_view label = "");

void add_sloped_corridor(
    btk::core::MeshBuilder& floor_mesh,
    btk::core::MeshBuilder& wall_mesh,
    double sx, double sz,
    double dx, double dz,
    double length,
    double y0, double y1,
    double width = 5.0,
    bool walls = true,
    double wall_h = kRoomWallH,
    std::string_view top_mat = "Floor_Top_Flat",
    std::vector<SolidBox>* solids = nullptr,
    std::string_view label = "");

} // namespace btk::rooms
