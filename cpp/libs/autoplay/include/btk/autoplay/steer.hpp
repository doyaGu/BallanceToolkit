#pragma once

#include "btk/core/types.hpp"

#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace btk::autoplay {

inline constexpr double kSteerTolerance = 0.4;

struct SteerWait {
    std::string object_name;
    double wx = 0.0;
    double wz = 0.0;
    double reach = 0.0;
    bool operator==(const SteerWait&) const noexcept = default;
};

struct SteerPoint {
    double x = 0.0;
    double z = 0.0;
    std::optional<double> y;
    int hold = 0; // frames to push there; -1 = rush
    std::optional<SteerWait> wait;
    bool precision = false;
    int push = 0; // frames to head for it, reached or not

    std::string format() const;
};

std::vector<SteerPoint> parse_steer_points(std::string_view text);
std::string format_steer_points(const std::vector<SteerPoint>& points);
double steer_path_length(const std::vector<SteerPoint>& points) noexcept;
std::vector<btk::core::Vec3d> simplify_path_3d(
    const std::vector<btk::core::Vec3d>& path, double tolerance = kSteerTolerance);
std::vector<SteerPoint> simplify_steer(
    const std::vector<btk::core::Vec3d>& path, double tolerance = kSteerTolerance);

} // namespace btk::autoplay
