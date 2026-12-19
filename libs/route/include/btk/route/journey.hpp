#pragma once
#include "btk/core/json_util.hpp"
namespace btk::route {
// Compile the traversable subset of a scene to progression + native event bindings.
core::JsonDoc compile_journey(yyjson_val* scene);
} // namespace btk::route
