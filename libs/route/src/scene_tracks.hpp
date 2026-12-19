#pragma once

#include "btk/core/json_util.hpp"

#include <filesystem>

namespace btk::route::detail {

void build_scene_tracks(yyjson_val* meshes, yyjson_val* scenes, const std::filesystem::path& stage);

}
