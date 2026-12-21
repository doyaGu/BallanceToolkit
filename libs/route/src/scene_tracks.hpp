#pragma once

#include "btk/core/json_util.hpp"
#include "btk/core/types.hpp"

#include <filesystem>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace btk::route::detail {

struct AttachmentEdge {
    std::string left, right;
    core::Vec3d start, end;
};

struct DeclaredGap {
    std::string id, object;
    core::Vec3d start, end;
    double width = 5.0;
};

struct SceneTracks {
    std::vector<AttachmentEdge> joints;
    std::vector<DeclaredGap> gaps;
    std::set<std::string> materials;
    std::map<std::string, std::string> group_presets;
};

struct DetailFrame {
    core::Vec3d at, forward, up;
};
std::vector<DetailFrame> detail_frames(yyjson_val* scene, yyjson_val* detail);

class SceneEvidence;
class SceneTransaction;
SceneTracks build_scene_tracks(yyjson_val* meshes, yyjson_val* scenes, const std::filesystem::path& stage,
                               SceneEvidence& evidence, SceneTransaction& transaction);

}
