#pragma once

#include "btk/core/json_util.hpp"

namespace btk::route::detail {

yyjson_mut_val* instantiate_graph(yyjson_mut_doc* doc, yyjson_val* graph, yyjson_val* instance,
                                  yyjson_val* scenes);

}
