#pragma once
#include "btk/core/json_util.hpp"
#include "btk/core/obj.hpp"

namespace btk::route::detail {
core::MeshBuilder sculpt_model(yyjson_val* spec);
}
