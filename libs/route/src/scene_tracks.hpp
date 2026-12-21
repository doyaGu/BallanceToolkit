#pragma once

#include "btk/core/json_util.hpp"
#include "btk/core/types.hpp"
#include "btk/game/ballistics.hpp"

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

struct SolvedJumpRecord {
    std::string id, object, ball;
    core::Vec3d lip{}, target{}, landing{};
    double ramp_length = 0.0;
    double entry_grade = 0.0;
    double lip_grade = 0.0;
    double entry_speed = 0.0;
    double takeoff_speed = 0.0;
    double flight_frames = 0.0;
    double apex_y = 0.0;
    double miss_distance = 0.0;
    double speed_min = 0.0;
    double speed_max = 0.0;
    int bounces = 0;
    int wind_steps = 0;
    std::vector<game::BallJumpCheck> ball_checks;
};

struct SceneTracks {
    std::vector<AttachmentEdge> joints;
    std::vector<DeclaredGap> gaps;
    std::vector<SolvedJumpRecord> jumps;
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
