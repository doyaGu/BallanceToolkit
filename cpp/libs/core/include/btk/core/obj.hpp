#pragma once

#include "btk/core/types.hpp"

#include <array>
#include <cstdint>
#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace btk::core {

inline constexpr uint32_t kMaxMeshVertices = 65535;

/// Format a floating-point coordinate matching ballance.core.obj.decimal().
std::string obj_decimal(double value);

/// Unit vector with fallback matching ballance.core.obj.unit().
Vec3d obj_unit(Vec3d v, Vec3d fallback = {0.0, 1.0, 0.0}) noexcept;

struct Triangle {
    std::optional<std::string> material;
    std::array<Vec3d, 3> points{};
    std::optional<std::array<Vec2d, 3>> uvs;
    std::optional<std::array<Vec3d, 3>> normals;
};

/// Flat, contiguous triangle buffer layout matching SceneObject.packed (PackedGeometry).
struct PackedGeometry {
    /// T * 9 floats: triangle t, corner c in [0..2], xyz -> positions[t*9 + c*3 + k]
    std::vector<float> positions;
    /// T * 9 floats (same layout as positions; empty if unavailable)
    std::vector<float> normals;
    /// T * 6 floats: triangle t, corner c, uv -> uvs[t*6 + c*2 + k]
    std::vector<float> uvs;
    std::vector<uint32_t> tri_material_id;
    std::vector<uint32_t> tri_material_slot;
    std::map<uint32_t, std::string> material_names_by_id;
    Vec3d bbox_min{0.0, 0.0, 0.0};
    Vec3d bbox_max{0.0, 0.0, 0.0};

    std::size_t triangle_count() const noexcept { return positions.size() / 9; }
    bool empty() const noexcept { return positions.empty(); }
};

/// Reads Wavefront OBJ faces, fanning polygons into triangles.
std::vector<Triangle> read_obj(const std::filesystem::path& path);
std::vector<Triangle> read_obj_text(std::string_view text);

/// Converts a Triangle vector into a flat PackedGeometry buffer.
PackedGeometry pack_triangles(const std::vector<Triangle>& triangles);

struct MeshCorner {
    Vec3d point{};
    Vec2d uv{};
    std::optional<Vec3d> normal;
};

/// Wavefront OBJ mesh builder matching ballance.core.obj.Mesh.
class MeshBuilder {
public:
    void add_triangle(
        std::string_view material,
        Vec3d facing,
        const MeshCorner& c0,
        const MeshCorner& c1,
        const MeshCorner& c2);

    void add_quad(
        std::string_view material,
        Vec3d facing,
        const MeshCorner& c0,
        const MeshCorner& c1,
        const MeshCorner& c2,
        const MeshCorner& c3);

    std::vector<MeshBuilder> split(uint32_t max_vertices = kMaxMeshVertices) const;

    std::string to_obj_text() const;
    void write_obj(const std::filesystem::path& path) const;

    uint32_t vertex_count() const noexcept { return count_; }
    uint32_t face_count() const noexcept { return face_count_; }

private:
    struct CornerKey {
        std::string v_line;
        std::string vt_line;
        std::string vn_line;
        bool operator<(const CornerKey& o) const noexcept {
            if (v_line != o.v_line) return v_line < o.v_line;
            if (vt_line != o.vt_line) return vt_line < o.vt_line;
            return vn_line < o.vn_line;
        }
    };

    std::vector<std::string> lines_;
    uint32_t count_ = 0;
    uint32_t face_count_ = 0;
    std::optional<std::string> material_;
    std::map<CornerKey, uint32_t> corners_;
};

} // namespace btk::core
