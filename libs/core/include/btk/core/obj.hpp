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

    /// Smooths vertex normals across shared positions whose geometric face normals
    /// satisfy dot(n_a, n_b) >= min_cos_angle (default ~41.4 deg), preserving sharp creases.
    MeshBuilder smooth_normals(double min_cos_angle = 0.75) const;

    std::string to_obj_text() const;
    void write_obj(const std::filesystem::path& path) const;

    uint32_t vertex_count() const noexcept { return count_; }
    uint32_t face_count() const noexcept { return face_count_; }

private:
    friend std::optional<std::array<double, 6>> mesh_bbox(const MeshBuilder& mesh);
    friend struct FaceRecord;
    friend std::vector<struct FaceRecord> extract_faces(const MeshBuilder& mesh);
    friend void append_faces(MeshBuilder& dst, const std::vector<struct FaceRecord>& faces);

    std::vector<std::string> lines_;
    uint32_t count_ = 0;
    uint32_t face_count_ = 0;
    std::optional<std::string> material_;
    std::map<CornerKey, uint32_t> corners_;
};

using Box = std::array<double, 6>; // x0, x1, y0, y1, z0, z1

struct FaceRecord {
    std::optional<std::string> material;
    std::vector<MeshBuilder::CornerKey> keys;
    std::vector<Vec3d> points;
};

struct TaggedMesh {
    std::vector<std::string> owner_ids;
    MeshBuilder mesh;
};

struct PackedTaggedMesh {
    MeshBuilder mesh;
    std::vector<std::string> owner_ids;
};

/// Returns axis-aligned bounds (x0, x1, y0, y1, z0, z1) of all vertices in mesh, or nullopt if empty.
std::optional<Box> mesh_bbox(const MeshBuilder& mesh);

/// Extracts every face in a MeshBuilder with its material, corner keys, and vertex positions.
std::vector<FaceRecord> extract_faces(const MeshBuilder& mesh);

/// Appends extracted FaceRecords into dst, preserving materials and deduplicating corners.
void append_faces(MeshBuilder& dst, const std::vector<FaceRecord>& faces);

/// Packs tagged sub-meshes into <= max_vertices chunks, preserving sorted unique owner IDs.
std::vector<PackedTaggedMesh> pack_tagged_meshes(
    const std::vector<TaggedMesh>& items,
    uint32_t max_vertices = kMaxMeshVertices);

/// True if two 3D AABBs strictly intersect (shrunk by eps along each axis).
bool box_intersects(const Box& a, const Box& b, double eps = 0.0) noexcept;

/// Shrinks each axis of box by eps when its span exceeds 2 * eps.
Box inset_box(const Box& box, double eps = 1e-3) noexcept;

/// Subtracts axis-aligned volume `keep` from `box`, yielding up to 6 disjoint boxes.
std::vector<Box> subtract_box(const Box& box, const Box& keep);

/// Writes boxes as closed quad meshes with no material or UVs.
void write_boxes(const std::filesystem::path& path, const std::vector<Box>& boxes);
void write_box(const std::filesystem::path& path, const Box& box);

/// Drops `vn` lines from an OBJ if Virtools CKMesh::BuildNormals() reproduces them within tolerance.
/// Preserves all-zero normals. Returns true if the file was rewritten.
bool drop_derivable_normals(const std::filesystem::path& path, double tolerance = 5e-4);

} // namespace btk::core
