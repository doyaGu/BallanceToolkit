#pragma once

#include "btk/core/obj.hpp"
#include "btk/core/types.hpp"
#include "btk/kit/floors.hpp"
#include "btk/kit/rails.hpp"

#include <array>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace btk::kit {

using SectionProfile = std::vector<std::pair<double, double>>;
using Polygon2D = std::vector<btk::core::Vec2d>;

const SectionProfile& v_section();
const SectionProfile& flat_section();
const SectionProfile& u_section();
const SectionProfile& chute_section();
SectionProfile trough_section(double depth, int segments = 8, double bias = 0.0);
SectionProfile interpolate_section(const SectionProfile& a, const SectionProfile& b, double t);

SectionProfile validate_section_points(const SectionProfile& raw);
SectionProfile section_by_name(std::string_view name);

std::vector<btk::core::Vec3d> section_points(
    const Ring& ring, double width, const SectionProfile& profile);

void add_sweep(
    btk::core::MeshBuilder& mesh,
    const Ring& a,
    const Ring& b,
    double wa,
    double wb,
    const SectionProfile& pa,
    const SectionProfile& pb,
    double va,
    double vb,
    double depth = kFloorWall,
    bool cap_start = false,
    bool cap_end = false,
    std::optional<double> end_depth = std::nullopt,
    std::string_view flat_material = {},
    double paving_columns = 0);

void add_bordered_sweep(
    btk::core::MeshBuilder& mesh,
    const Ring& a,
    const Ring& b,
    double wa,
    double wb,
    const SectionProfile& pa,
    const SectionProfile& pb,
    double va,
    double vb,
    btk::core::Vec3d top,
    double paving_columns = 0);

double cross2d(btk::core::Vec2d a, btk::core::Vec2d b, btk::core::Vec2d c) noexcept;
bool point_in_polygon(btk::core::Vec2d p, const Polygon2D& points) noexcept;
bool segments_intersect(btk::core::Vec2d a, btk::core::Vec2d b, btk::core::Vec2d c, btk::core::Vec2d d) noexcept;

Polygon2D validate_polygon(const Polygon2D& raw);
std::vector<std::array<std::size_t, 3>> triangulate_polygon(const Polygon2D& points);
Polygon2D inset_outline(const Polygon2D& outline, double width);

struct BorderPatch {
    std::array<btk::core::Vec2d, 3> points{};
    std::array<btk::core::Vec2d, 3> uvs{};
};

std::pair<Polygon2D, std::vector<BorderPatch>> bordered_outline(
    const Polygon2D& outline,
    double width,
    const std::map<std::size_t, std::pair<double, double>>& openings);

std::array<btk::core::Vec2d, 3> platform_texture(
    const std::array<btk::core::Vec3d, 3>& vertices,
    const std::optional<std::array<btk::core::Vec2d, 3>>& uvs = std::nullopt);

void add_platform_triangle(
    btk::core::MeshBuilder& mesh,
    const std::array<btk::core::Vec3d, 3>& vertices,
    double depth,
    std::string_view material = "Floor_Top_Boderless",
    const std::optional<std::array<btk::core::Vec2d, 3>>& uvs = std::nullopt);

void add_platform_wall(
    btk::core::MeshBuilder& mesh,
    btk::core::Vec3d a,
    btk::core::Vec3d b,
    btk::core::Vec3d outward,
    double depth);

} // namespace btk::kit
