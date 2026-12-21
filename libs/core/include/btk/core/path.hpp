#pragma once

#include "btk/core/json_util.hpp"
#include "btk/core/types.hpp"

#include <array>
#include <optional>
#include <utility>
#include <vector>

namespace btk::core {

struct PathSample {
    double fwd = 0.0;
    double right = 0.0;
    double up = 0.0;
    double dx = 1.0; // local tangent along forward
    double dz = 0.0; // local tangent along right
    double distance = 0.0;
    double slope = 0.0; // d(up) / d(horiz_dist)
    double u = 0.0;     // normalized arc parameter in [0, 1]
};

/// Scalar or piecewise-linear station series `[[0, v0], ..., [1, v1]]`.
struct StationSeries {
    std::vector<std::pair<double, double>> knots; // sorted by u in [0, 1]

    static StationSeries constant(double v) { return StationSeries{{{0.0, v}, {1.0, v}}}; }
    static StationSeries parse(yyjson_val* v, double default_val);

    double at(double u) const noexcept;
    double start() const noexcept { return knots.empty() ? 0.0 : knots.front().second; }
    double end() const noexcept { return knots.empty() ? 0.0 : knots.back().second; }
    std::vector<double> station_us() const;
};

/// Samples a `segments` JSON array (`line`, `bezier`, `arc`) in local piece coordinates.
/// Enforces tangential continuity between consecutive segments and inserts exact cuts at `extra_stations`.
std::vector<PathSample> sample_path(
    yyjson_val* segments,
    double step = 2.0,
    double tolerance = 0.025,
    const std::vector<double>& extra_stations = {},
    yyjson_val* elevation = nullptr);

struct SolvedBezier {
    std::array<double, 3> p1{};
    std::array<double, 3> p2{};
    std::array<double, 3> end{};
    double min_radius = 0.0;
    double max_grade = 0.0;
};

/// Solves a smooth cubic Bezier from local origin `(0,0,0)` with heading `(1,0)` and `start_slope`
/// to `target_local` with unit 2D heading `(end_fwd, end_right)` and `end_slope`, satisfying
/// `radius >= min_radius` and `|grade| <= max_grade`.
SolvedBezier solve_connector_bezier(
    std::array<double, 3> target_local,
    std::pair<double, double> end_dir_local,
    double start_slope = 0.0,
    double end_slope = 0.0,
    double min_radius = 8.0,
    double max_grade = 1.0,
    std::optional<std::pair<double, double>> explicit_handles = std::nullopt);

} // namespace btk::core
