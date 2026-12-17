#pragma once

#include "btk/core/nmo.hpp"

#include <filesystem>
#include <map>
#include <string>
#include <vector>

namespace btk::extract {

struct UnpackOptions {
    bool overwrite = false;
    bool allow_unsupported = false;
};

struct UnpackCounts {
    std::size_t objects = 0;
    std::size_t meshes = 0;
    std::size_t shared_mesh_objects = 0;
    std::size_t materials = 0;
    std::size_t textures_embedded = 0;
    std::size_t textures_external = 0;
    std::size_t groups = 0;
    std::size_t scripts = 0;
    std::size_t behaviors = 0;
    std::size_t data_arrays = 0;
};

struct UnpackResult {
    std::string source_name;
    std::filesystem::path out_dir;
    UnpackCounts counts;
    std::map<std::string, int> skipped_classes;
    std::vector<std::string> warnings;

    std::string to_json(bool pretty = true) const;
};

/// Unpacks a .nmo file into an editable project folder (`manifest.json`, `unpack_info.json`,
/// `meshes/*.obj`, `textures/*.png`, optional `data_arrays.json`) atomically.
UnpackResult unpack_level(
    const std::filesystem::path& source,
    const std::filesystem::path& out_dir,
    const btk::core::Nmo& nmo,
    const UnpackOptions& opts = {});

} // namespace btk::extract
