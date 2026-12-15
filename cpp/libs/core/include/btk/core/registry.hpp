#pragma once

#include "btk/core/json_util.hpp"

#include <string_view>

namespace btk::core {

/// Loads a named declarative spec from embedded assets (e.g. "game_rules" -> "specs/game_rules.json").
JsonDoc load_spec(std::string_view spec_name);

/// Loads a named data catalog from embedded assets (e.g. "resource_catalog" -> "data/resource_catalog.json").
JsonDoc load_data_catalog(std::string_view catalog_name);

} // namespace btk::core
