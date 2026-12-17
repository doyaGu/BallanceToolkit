#pragma once

#include "btk/runtime/control.hpp"

#include <array>

namespace btk::autoplay {

/// 9 discrete player key masks: coast, 4 cardinals, 4 diagonals.
inline constexpr std::array<int, 9> kActionKeys = {
    0,
    btk::runtime::kKeyUp,
    btk::runtime::kKeyDown,
    btk::runtime::kKeyLeft,
    btk::runtime::kKeyRight,
    btk::runtime::kKeyUp | btk::runtime::kKeyLeft,
    btk::runtime::kKeyUp | btk::runtime::kKeyRight,
    btk::runtime::kKeyDown | btk::runtime::kKeyLeft,
    btk::runtime::kKeyDown | btk::runtime::kKeyRight,
};

} // namespace btk::autoplay
