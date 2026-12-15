#pragma once

#include "btk/core/json_util.hpp"

#include <map>
#include <string>
#include <string_view>

namespace btk::core {

/// Returns the 1-based line number where each JSON value starts, keyed by RFC 6901 JSON Pointer
/// ("" is the document root). Throws std::runtime_error on invalid JSON.
std::map<std::string, int> json_pointer_lines(std::string_view text);

/// Resolves an RFC 6901 JSON Pointer against `root`, returning nullptr if missing.
yyjson_val* json_pointer_value(yyjson_val* root, std::string_view pointer) noexcept;

} // namespace btk::core
