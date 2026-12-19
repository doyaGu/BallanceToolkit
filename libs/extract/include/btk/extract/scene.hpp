#pragma once

#include "btk/core/nmo.hpp"
#include "btk/core/obj.hpp"
#include "btk/core/types.hpp"

#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace btk::extract {

struct SceneObject {
    std::string name;
    std::vector<std::string> groups;
    btk::core::Vec3d at{};
    bool visible = true;
    btk::core::PackedGeometry packed;
    core::Mat4d bind = core::kIdentityMat4d;

    std::size_t triangle_count() const noexcept { return packed.triangle_count(); }

    bool has_group(std::string_view g) const noexcept {
        for (const auto& item : groups) {
            if (item == g) return true;
        }
        return false;
    }
};

struct LevelObjectInfo {
    uint32_t id = 0;
    std::string name;
    std::optional<uint32_t> mesh_id;
    btk::core::Mat4d matrix = btk::core::kIdentityMat4d;
    bool visible = false;
    std::vector<std::string> groups;
};

/// Parses a Virtools text world_matrix field into 16 doubles (matching ballance.core.nmo.matrix_of).
btk::core::Mat4d parse_matrix_text(std::string_view text);

/// Returns every CK3dObject of a level file (hidden or not, with or without a mesh).
std::vector<LevelObjectInfo> level_objects(
    const std::filesystem::path& path, const btk::core::Nmo& nmo);

/// Loads all scene objects of an `.nmo` file via in-process libnmo extraction.
std::vector<SceneObject> load_level(
    const std::filesystem::path& path, const btk::core::Nmo& nmo, bool hidden = false);

/// Loads scene objects of a level file (filtering out SkyLayer, matching ballance.extract.scene.load).
std::vector<SceneObject> load_scene(
    const std::filesystem::path& source, const btk::core::Nmo& nmo, bool hidden = false);

} // namespace btk::extract
