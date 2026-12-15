#pragma once

#include <string>

namespace btk::route {

/// Generates the JSON Schema (draft 2020-12) for `route.json` directly from `PieceCatalog` and `resource_catalog`.
std::string build_route_schema_json(bool pretty = true);

} // namespace btk::route
