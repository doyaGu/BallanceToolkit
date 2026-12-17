#pragma once

#include "btk/core/types.hpp"

#include <array>
#include <cmath>
#include <string_view>

namespace btk::core {

/// Headings and points on the XZ plane in Virtools' left-handed Y-up space.
using Heading2 = Vec2d;
using Point2 = Vec2d;

inline constexpr Heading2 right_of(Heading2 d) noexcept { return {d.y, -d.x}; }
inline constexpr Heading2 left_of(Heading2 d) noexcept { return {-d.y, d.x}; }
inline constexpr Heading2 back_of(Heading2 d) noexcept { return {-d.x, -d.y}; }

inline constexpr Heading2 side_of(Heading2 d, std::string_view side) noexcept {
    return side == "right" ? right_of(d) : left_of(d);
}

inline double turn_of(Heading2 d) noexcept {
    constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
    double deg = std::fmod(std::atan2(-d.y, d.x) * kRadToDeg, 360.0);
    if (deg < 0.0) deg += 360.0;
    return deg;
}

inline constexpr char axis_of(Heading2 d) noexcept {
    return d.x != 0.0 ? 'x' : 'z';
}

inline constexpr Point2 at_xz(Point2 p, Heading2 d, double along, double right = 0.0) noexcept {
    const Heading2 r = right_of(d);
    return {p.x + d.x * along + r.x * right, p.y + d.y * along + r.y * right};
}

inline constexpr std::array<double, 4> rect_xz(
    Point2 p, Heading2 d, double length, double width) noexcept {
    const Point2 a = at_xz(p, d, 0.0, -width * 0.5);
    const Point2 b = at_xz(p, d, length, width * 0.5);
    return {a.x, a.y, b.x, b.y};
}

inline constexpr std::array<double, 4> across_xz(
    Point2 p, Heading2 d, double width) noexcept {
    const Point2 a = at_xz(p, d, 0.0, -width * 0.5);
    const Point2 b = at_xz(p, d, 0.0, width * 0.5);
    return {a.x, a.y, b.x, b.y};
}

} // namespace btk::core
