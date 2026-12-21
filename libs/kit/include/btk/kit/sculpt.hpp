#pragma once

#include "btk/core/json_util.hpp"
#include "btk/core/obj.hpp"
#include "btk/core/types.hpp"

#include <array>
#include <filesystem>
#include <functional>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace btk::kit {

using SculptProfile = std::vector<std::pair<double, double>>;
using SculptBox = std::array<double, 6>; // xmin, xmax, ymin, ymax, zmin, zmax

struct RibCage {
    double length, radius, thickness;
    double waist = 0, flare = 0, wave = 0, twist = 0, phase = 0;
    int ribs = 9, bays = 3, lobes = 3, open = 0;
};

struct TorusKnot {
    double major, orbit, width, height; // radii of the torus and elliptic section
    int p = 2, q = 3, twists = 0, segments = 144, sides = 12, repeats = 12;
    double phase = 0; // degrees
    double opening = 0, opening_angle = 180; // optional angular gap in every winding
};

/// Eight-point beveled rectangular cross section centred at the origin.
SculptProfile beveled_rect(double rx, double ry, double chamfer = 0.35);

/// Watertight procedural 3D architectural mesh builder with explicit normals and per-triangle AABBs.
class SculptMesh {
public:
    explicit SculptMesh(double uv_scale = 0.2);

    uint32_t vertex_count() const noexcept { return mesh_.vertex_count(); }
    uint32_t face_count() const noexcept { return mesh_.face_count(); }
    const btk::core::MeshBuilder& mesh() const noexcept { return mesh_; }
    btk::core::MeshBuilder& mesh() noexcept { return mesh_; }
    const std::set<std::string>& materials() const noexcept { return materials_; }
    const std::vector<SculptBox>& boxes() const noexcept { return boxes_; }

    void add_triangle(
        std::string_view material,
        btk::core::Vec3d a,
        btk::core::Vec3d b,
        btk::core::Vec3d c,
        btk::core::Vec3d facing,
        const std::optional<std::array<btk::core::Vec2d, 3>>& uvs = std::nullopt,
        const std::optional<std::array<btk::core::Vec3d, 3>>& normals = std::nullopt);

    // Profile pairs run from bottom to top as (height, radius).
    void add_lathe(std::string_view material, core::Vec3d center, core::Vec3d axis,
                   const SculptProfile& profile, int sides, int repeats, double crease,
                   const std::vector<std::string>& bands = {});

    void add_cage(std::string_view material, std::string_view rim, core::Vec3d center,
                  core::Vec3d axis, const RibCage& cage);

    void add_knot(std::string_view material, std::string_view trim, core::Vec3d center,
                  core::Vec3d axis, const TorusKnot& knot);

    void add_panel(std::string_view material, std::string_view edge, core::Vec3d center,
                   core::Vec3d normal, core::Vec3d right, const std::vector<core::Vec2d>& outline,
                   double thickness, double bevel);

    void add_quad(
        std::string_view material,
        btk::core::Vec3d a,
        btk::core::Vec3d b,
        btk::core::Vec3d c,
        btk::core::Vec3d d,
        btk::core::Vec3d facing,
        const std::optional<std::array<btk::core::Vec2d, 4>>& uvs = std::nullopt);

    void add_box(
        std::string_view material,
        btk::core::Vec3d center,
        btk::core::Vec3d half,
        double yaw_deg = 0.0);

    void add_cylinder(
        std::string_view material,
        btk::core::Vec3d start,
        btk::core::Vec3d end,
        double r0,
        std::optional<double> r1 = std::nullopt,
        int sides = 8,
        bool cap = true);

    void add_ring_prism(
        std::string_view material,
        double y_bottom,
        double y_top,
        double r_in,
        double r_out,
        int segments = 24,
        double phase_deg = 0.0,
        std::pair<double, double> center = {0.0, 0.0});

    void add_bipyramid(
        std::string_view material,
        btk::core::Vec3d center,
        double radius,
        double half_height,
        int sides = 8);

    void add_sweep(
        std::string_view material,
        const std::vector<btk::core::Vec3d>& spine,
        const std::function<SculptProfile(double)>& profile_fn,
        bool cap = true,
        std::optional<btk::core::Vec3d> reference = std::nullopt);

    void add_sweep(
        std::string_view material,
        const std::vector<btk::core::Vec3d>& spine,
        const SculptProfile& profile,
        bool cap = true,
        std::optional<btk::core::Vec3d> reference = std::nullopt);

    void add_arch(
        std::string_view material,
        btk::core::Vec3d center,
        double span_radius,
        double height,
        std::pair<double, double> profile = {1.0, 1.0},
        int segments = 18,
        double yaw_deg = 0.0,
        double chamfer = 0.35,
        bool cap = true);

    void add_tunnel_shell(
        std::string_view material,
        btk::core::Vec3d start,
        btk::core::Vec3d end,
        double half_width,
        double wall_height,
        double arch_height,
        double thickness = 1.0,
        int segments = 12);

    uint32_t write(const std::filesystem::path& path) const;

private:
    btk::core::Vec2d box_uv(btk::core::Vec3d point, btk::core::Vec3d normal) const noexcept;

    double uv_scale_ = 0.2;
    btk::core::MeshBuilder mesh_;
    std::set<std::string> materials_;
    std::vector<SculptBox> boxes_;
};

/// Builds a SculptMesh from declarative JSON prop part specs (`[{"box": {...}}, ...]`).
SculptMesh build_sculpt_from_spec(yyjson_val* parts_arr, double uv_scale = 0.2);

} // namespace btk::kit
