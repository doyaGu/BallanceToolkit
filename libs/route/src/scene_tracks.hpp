#pragma once

#include "btk/core/json_util.hpp"

#include <filesystem>
#include <set>
#include <string>

namespace btk::route::detail {

std::set<std::string> build_scene_tracks(yyjson_val* meshes, yyjson_val* scenes, const std::filesystem::path& stage);

}
