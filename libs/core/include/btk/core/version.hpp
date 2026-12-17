#pragma once

#include <string_view>

namespace btk::core {

#ifdef BTK_VERSION_STRING
inline constexpr std::string_view kToolkitVersion = BTK_VERSION_STRING;
#else
inline constexpr std::string_view kToolkitVersion = "0.1.0";
#endif
inline constexpr std::string_view kLayerName = "core";

} // namespace btk::core
