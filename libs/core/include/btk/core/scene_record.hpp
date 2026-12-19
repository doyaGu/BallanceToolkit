#pragma once
#include "btk/core/json_util.hpp"
#include <filesystem>

namespace btk::core {
void record_scene_build(const std::filesystem::path& folder, yyjson_val* provenance, bool native_assets);
}
