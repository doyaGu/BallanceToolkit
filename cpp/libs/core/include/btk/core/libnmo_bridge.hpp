#pragma once

#include "btk/core/json_util.hpp"
#include "btk/core/types.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <list>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace btk::core {

inline constexpr uint32_t kNmoExpectedAbiMajor = 0;
inline constexpr uint32_t kNmoExpectedAbiMinor = 3;
inline constexpr uint32_t kVxMeshPrelitMode = 0x00000080u;
inline constexpr uint32_t kNmoCkObjectVisible = 0x01u;
inline constexpr uint32_t kSceneExtractIncludeHidden = 1u << 0;
inline constexpr uint32_t kSceneExtractDeriveNormals = 1u << 1;
inline constexpr uint32_t kSceneExtractAll3dEntities = 1u << 2;

class NativeNmoError : public std::runtime_error {
public:
    NativeNmoError(int status, const std::string& msg)
        : std::runtime_error(msg), status_(status) {}
    int status() const noexcept { return status_; }

private:
    int status_;
};

struct NmoObjectSummary {
    uint32_t id = 0;
    uint32_t class_id = 0;
    std::string class_name;
    std::string name;
};

struct NmoFileInfo {
    uint32_t file_version = 0;
    uint32_t file_version2 = 0;
    uint32_t ck_version = 0;
    uint32_t product_version = 0;
    uint32_t product_build = 0;
    std::size_t file_size = 0;
    uint32_t object_count = 0;
    uint32_t manager_count = 0;
    uint32_t write_mode = 0;
    int crc_status = 0;
    uint32_t crc_stored = 0;
    uint32_t crc_computed = 0;
};

struct NativeMeshView {
    uint32_t id = 0;
    std::string name;
    uint32_t flags = 0;
    uint32_t vertex_count = 0;
    uint32_t face_count = 0;
    uint32_t material_group_count = 0;
    /// Packed vertex_count * 8 floats: (px, py, pz, nx, ny, nz, u, v)
    std::vector<float> vertices;
    /// Packed face_count * 3 uint16 indices
    std::vector<uint16_t> indices;
    std::vector<uint32_t> face_materials;
    std::vector<uint32_t> material_ids;

    bool prelit() const noexcept { return (flags & kVxMeshPrelitMode) != 0; }
};

struct NativeSceneEntity {
    uint32_t entity_id = 0;
    std::string name;
    uint32_t mesh_id = 0;
    uint32_t first_triangle = 0;
    uint32_t triangle_count = 0;
    bool visible = true;
    uint32_t visibility_flags = 0;
    Mat4f world_matrix{};
    Vec3f bbox_min{};
    Vec3f bbox_max{};
    std::vector<std::string> groups;
};

struct NativeSceneGeometry {
    std::vector<NativeSceneEntity> entities;
    /// T * 9 floats: world-space triangle positions
    std::vector<float> positions_xyz;
    /// T * 9 floats: world-space triangle normals
    std::vector<float> normals_xyz;
    /// T * 6 floats: triangle UVs
    std::vector<float> uvs_uv;
    std::vector<uint32_t> tri_entity_index;
    std::vector<uint32_t> tri_material_id;
    std::vector<uint32_t> tri_material_slot;
    std::map<uint32_t, std::string> material_names_by_id;

    std::size_t triangle_count() const noexcept { return positions_xyz.size() / 9; }
};

/// Runtime dlopen/LoadLibrary wrapper around libnmo's consumer C API (ABI 0.3).
/// Owns an nmo_context_t and an LRU cache of loaded nmo_document_t handles.
class LibNmoBridge {
public:
    LibNmoBridge(
        const std::filesystem::path& library_path,
        const std::optional<std::filesystem::path>& data_dir = std::nullopt,
        std::size_t max_cached_docs = 8);
    ~LibNmoBridge();

    LibNmoBridge(const LibNmoBridge&) = delete;
    LibNmoBridge& operator=(const LibNmoBridge&) = delete;

    std::string version_string() const;
    uint32_t version_int() const noexcept;
    bool has_scene_extract() const noexcept;
    bool has_scene_query() const noexcept;
    bool has_scene_raster() const noexcept;
    bool has_sim_pool() const noexcept;

    void invalidate(const std::optional<std::filesystem::path>& path = std::nullopt);

    NmoFileInfo file_info(const std::filesystem::path& path);
    std::vector<NmoObjectSummary> object_list(const std::filesystem::path& path);
    JsonDoc export_object_json(const std::filesystem::path& path, uint32_t object_id);
    std::vector<JsonDoc> export_class_json(
        const std::filesystem::path& path, std::string_view class_name, bool derived = true);
    std::vector<NmoObjectSummary> group_list(const std::filesystem::path& path);
    std::vector<NmoObjectSummary> group_members(const std::filesystem::path& path, uint32_t group_id);
    std::map<std::string, std::vector<NmoObjectSummary>> groups(const std::filesystem::path& path);

    std::optional<NativeMeshView> mesh_view(const std::filesystem::path& path, uint32_t mesh_id);
    NativeSceneGeometry extract_scene_geometry(
        const std::filesystem::path& path,
        uint32_t flags = kSceneExtractIncludeHidden | kSceneExtractDeriveNormals);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

/// Returns a process-shared LibNmoBridge for (library_path, data_dir).
std::shared_ptr<LibNmoBridge> get_shared_libnmo(
    const std::filesystem::path& library_path,
    const std::optional<std::filesystem::path>& data_dir = std::nullopt);

} // namespace btk::core
