#pragma once

#include "btk/core/json_util.hpp"

#include <filesystem>
#include <map>
#include <set>
#include <string>

namespace btk::route::detail {

struct SceneTracks {
    std::set<std::string> materials;
    std::map<std::string, std::string> group_presets;
};

SceneTracks build_scene_tracks(yyjson_val* meshes, yyjson_val* scenes, const std::filesystem::path& stage);

}
