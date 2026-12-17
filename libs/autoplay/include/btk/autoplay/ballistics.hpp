#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace btk::autoplay {

struct BallFlightParams {
    std::string ball;
    double gravity = 0.018;    // u / frame^2
    double drag = 0.005;       // 1 / frame
    double air_accel = 0.003;  // single-key horizontal acceleration (u / frame^2)

    double terminal_speed() const noexcept { return gravity / drag; }
    double step_decay() const noexcept { return std::exp(-drag); }
    double air_cruise_1key() const noexcept { return air_accel / drag; }
};

/// Returns calibrated airborne dynamics for "Wood", "Stone", or "Paper"
/// loaded from embedded `specs/physics_calibration.json`.
const BallFlightParams& ball_flight_params(std::string_view ball);

/// Computes `A(t) = (1 - exp(-k * t)) / k` safely for small or large `k * t`.
inline double decay_integral(double t, double drag) noexcept {
    const double kt = std::min(t * drag, 700.0);
    return -std::expm1(-kt) / drag;
}

/// Directional factor `1 / max(|ux|, |uz|)` for the world-axis square key hull.
inline double hull_gain(double dx, double dz) noexcept {
    const double norm = std::hypot(dx, dz);
    if (norm <= 1e-12) return 1.0;
    const double ux = std::abs(dx) / norm;
    const double uz = std::abs(dz) / norm;
    const double denom = std::max(ux, uz);
    return 1.0 / std::max(denom, 1e-12);
}

/// Solves descending-branch flight duration `T >= 0` (frames) where `y0 - y(T) = fall`.
/// Returns NaN for unreachable climbs (`fall + h_apex < 0`).
double fall_time_frames(
    double fall, double vy0, const BallFlightParams& params, int iterations = 8) noexcept;

/// Returns `(v_req, T_frames)` along `(dx, dz)` to cover horizontal `reach` dropping `fall`.
std::pair<double, double> required_launch_speed(
    double reach,
    double fall,
    double lip_slope,
    double dx,
    double dz,
    const BallFlightParams& params,
    double sag = 1.0,
    double thrust_scale = 1.0) noexcept;

/// Upper bound on horizontal travel (units) after dropping `fall` from speed `v0`.
double max_horizontal_reach(
    double fall,
    double v0,
    const BallFlightParams& params,
    double vy0 = 0.0,
    double sag = 1.0,
    bool diagonal = true,
    double thrust_scale = 1.0) noexcept;

struct ArcSample {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

/// Samples `samples` interior time fractions along the damped flight arc.
void damped_arc_points(
    double x0, double y0, double z0,
    double x1, double z1,
    double v0, double vy0, double t_total,
    const BallFlightParams& params,
    int samples,
    double thrust_scale,
    std::vector<ArcSample>& out);

} // namespace btk::autoplay
