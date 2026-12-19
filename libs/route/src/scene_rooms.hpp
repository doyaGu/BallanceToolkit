#pragma once
#include "btk/core/json_util.hpp"
#include "btk/core/obj.hpp"
#include <map>
#include <set>

namespace btk::route::detail {
struct RoomParts {
    core::JsonDoc expanded;
    std::map<std::string, core::MeshBuilder> shapes;
    std::set<std::string> materials;
    std::map<std::string, std::string> fields;
};
RoomParts expand_rooms(yyjson_val* source);
} // namespace btk::route::detail
