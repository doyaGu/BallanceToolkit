#pragma once

#include "btk/core/types.hpp"
#include "btk/runtime/control.hpp"

#include <optional>
#include <string_view>

namespace btk::runtime {

/// Binds an authored box name to its unique IVP body ID in `state`.
/// Falls back to matching `P_Box_MF[0-9]{3,}?` within 1.5 units of `spawn` when `name` starts with `P_Box_`.
std::optional<int> bind_box(
    const State& state,
    std::string_view name,
    const std::optional<btk::core::Vec3d>& spawn = std::nullopt);

/// Returns the live position of the bound (or lazily bound) box body in `state`.
std::optional<btk::core::Vec3d> box_position(
    const State& state,
    std::string_view name,
    std::optional<int> body_id = std::nullopt);

} // namespace btk::runtime
