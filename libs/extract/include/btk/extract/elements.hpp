#pragma once

#include "btk/core/nmo.hpp"
#include "btk/core/obj.hpp"
#include "btk/core/types.hpp"

#include <filesystem>
#include <functional>
#include <map>
#include <string>
#include <vector>

namespace btk::extract {
std::filesystem::path game_elements_cache_dir(const std::filesystem::path& game);

/// Lists all retail `Level_*.NMO` files under `<game>/3D Entities/Level` and caches object metadata.
class RetailLevels {
public:
    RetailLevels(std::filesystem::path game, const btk::core::Nmo& nmo);

    const std::filesystem::path& game() const noexcept { return game_; }
    const btk::core::Nmo& nmo() const noexcept { return nmo_; }
    const std::vector<std::filesystem::path>& files() const noexcept { return files_; }
    std::optional<std::filesystem::path> by_name(std::string_view lower_name) const;

    struct ObjMeta {
        uint32_t id = 0;
        uint32_t current_mesh = 0;
        btk::core::Mat4d matrix = btk::core::kIdentityMat4d;
        std::string visibility;
    };
    const std::map<std::string, ObjMeta>& objects(const std::filesystem::path& level_path);

private:
    std::filesystem::path game_;
    const btk::core::Nmo& nmo_;
    std::vector<std::filesystem::path> files_;
    std::map<std::string, std::filesystem::path> by_name_;
    std::map<std::string, std::map<std::string, ObjMeta>> cache_;
};

/// Exports a single mesh by ID from `level_path` into `<out>/<kind>.obj` (+ `.mtl`), rewriting `mtllib`.
void copy_mesh_asset(
    const btk::core::Nmo& nmo,
    const std::filesystem::path& level_path,
    uint32_t mesh_id,
    std::string_view kind,
    const std::filesystem::path& out_dir);

/// Exports all native elements and resource cuts into `out_dir` and writes `resource_index.json`.
std::map<std::string, std::string> export_elements(
    RetailLevels& levels,
    const std::filesystem::path& out_dir);

/// Verify catalog coverage, exported meshes and, when supplied, retail sources.
std::vector<std::string> stale_resources(
    const std::filesystem::path& folder, const std::filesystem::path& game = {});

/// Returns cached native elements directory for `game`, extracting atomically on first use or staleness.
std::filesystem::path cached_elements(
    const std::filesystem::path& game,
    const btk::core::Nmo& nmo,
    const std::function<void(const std::string&)>& log = {});

} // namespace btk::extract
