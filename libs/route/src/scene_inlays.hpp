#pragma once
#include "scene_rooms.hpp"
#include "scene_tracks.hpp"

namespace btk::route::detail {
void build_inlays(const RoomParts& parts, yyjson_val* scenes, const SceneTracks& tracks,
                  SceneEvidence& evidence, SceneTransaction& transaction);
}
