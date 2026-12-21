#pragma once
#include "btk/core/json_util.hpp"
#include "btk/core/obj.hpp"
#include <map>
#include <set>

namespace btk::route::detail {
struct Inlay {
    std::string support, material;
    core::Vec3d at{};
    std::vector<core::Vec2d> outline;
    double inner = 0, outer = 0, yaw = 0, reach = 1, min_scale = 1;
};
struct RoomParts {
    std::map<std::string, Inlay> inlays;
    core::JsonDoc expanded;
    std::map<std::string, core::MeshBuilder> shapes;
    std::set<std::string> materials;
    std::map<std::string, std::string> fields;
};
core::JsonDoc compile_expanded_journey(yyjson_val* scene);
RoomParts expand_rooms(yyjson_val* source);
} // namespace btk::route::detail
