#pragma once

#include "btk/core/types.hpp"

#include <cmath>
#include <cstddef>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace btk::game {

inline constexpr double kBallRadius = 2.0;
inline constexpr double kRollingInertiaFactor = 5.0 / 7.0;
inline constexpr double kDefaultAirThrustScale = 0.85;

struct BallFlightParams {
    std::string ball;
    double gravity = 0.018;          // u / frame^2
    double drag = 0.005;             // 1 / frame
    double air_accel = 0.003;        // single-key horizontal acceleration (u / frame^2)
    double entry_speed_min = 0.0;    // u / frame
    double entry_speed_max = 0.65;   // u / frame
    double max_climb_grade = 0.35;   // floor_path calibrated max climb grade
    double max_descend_grade = 0.45; // floor_path calibrated max descend grade
    double fan_rise_max = 0.0;       // max vertical rise on stock P_Modul_18 fan

    double terminal_speed() const noexcept { return gravity / drag; }
    double step_decay() const noexcept { return std::exp(-drag); }
    double air_cruise_1key() const noexcept { return air_accel / drag; }
    double nominal_entry_speed() const noexcept { return 0.72 * entry_speed_max; }
};

/// Returns calibrated airborne and approach dynamics for "Wood", "Stone", or "Paper"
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

/// Axis-aligned wind or fan updraft column (such as stock P_Modul_18).
struct WindColumn {
    btk::core::Vec3d min{};
    btk::core::Vec3d max{};
    btk::core::Vec3d accel{0.0, 0.036, 0.0}; // u / frame^2 added to gravity
    double max_up_speed = 0.28;              // vertical speed cap inside column (<=0 uncapped)
    std::string affected_ball = "Paper";     // empty affects all balls
};

/// Builds a calibrated stock P_Modul_18 fan updraft column centered in XZ at `base_center`.
WindColumn make_fan_column(
    btk::core::Vec3d base_center,
    double half_width = 4.5,
    double height = 18.0,
    double lift_accel = 0.036,
    double max_up_speed = 0.28) noexcept;

/// Finite planar rebound surface (banked deflector wall or bounce pad).
struct BounceSurface {
    btk::core::Vec3d point{};
    btk::core::Vec3d normal{0.0, 1.0, 0.0}; // outward unit normal
    double radius = 6.0;                   // <=0 for infinite plane
    double restitution = 0.55;             // normal rebound ratio [0, 1]
    double tangential_retain = 0.90;       // tangential velocity retention [0, 1]
};

struct FlightState {
    btk::core::Vec3d pos{};
    btk::core::Vec3d vel{};
    double t_frames = 0.0;
    int bounces = 0;
    int wind_steps = 0;
};

struct FlightSimOptions {
    btk::core::Vec3d air_thrust_dir{};
    double thrust_scale = kDefaultAirThrustScale;
    double dt_frames = 0.25;
    double max_frames = 300.0;
    double stop_y = -1e9;
    bool record_samples = true;
    std::vector<WindColumn> winds;
    std::vector<BounceSurface> bounces;
};

struct FlightSimResult {
    std::vector<FlightState> samples;
    FlightState end{};
    bool crossed_stop_y = false;
    double apex_y = 0.0;
    int bounces = 0;
    int wind_steps = 0;
};

/// Integrates exact exponential-drag airborne motion with optional wind columns and elastic bounces.
FlightSimResult simulate_flight(
    std::string_view ball,
    btk::core::Vec3d start_pos,
    btk::core::Vec3d start_vel,
    const FlightSimOptions& opts);

struct RampSample {
    double s = 0.0;
    double y = 0.0;
    double grade = 0.0;
};

struct BallJumpCheck {
    std::string ball;
    bool feasible = false;
    double entry_speed = 0.0;
    double takeoff_speed = 0.0;
    double miss_distance = 0.0;
    double flight_frames = 0.0;
    double apex_y = 0.0;
    int bounces = 0;
    int wind_steps = 0;
    btk::core::Vec3d landing_pos{};
};

struct JumpRampQuery {
    std::string ball = "Wood";
    btk::core::Vec3d origin{};
    btk::core::Vec3d forward{1.0, 0.0, 0.0};
    btk::core::Vec3d target{};
    double ramp_length = 10.0;
    double entry_speed = 0.0; // <=0 uses ball nominal_entry_speed()
    double entry_grade = 0.0;
    double min_lip_grade = -0.35;
    double max_lip_grade = 0.55;
    double thrust_scale = kDefaultAirThrustScale;
    double sag = 0.0;
    double target_radius = 2.5;
    double drive_compensation = 0.55;
    std::vector<WindColumn> winds;
    std::vector<BounceSurface> bounces;
    bool require_bounce = false;
    bool require_wind = false;
};

struct JumpRampSolution {
    bool feasible = false;
    std::string reason;
    std::string ball;
    double ramp_length = 0.0;
    double entry_grade = 0.0;
    double lip_grade = 0.0;
    double ramp_rise = 0.0;
    btk::core::Vec3d lip_pos{};
    btk::core::Vec3d landing_pos{};
    double entry_speed = 0.0;
    double takeoff_speed = 0.0;
    double horizontal_speed = 0.0;
    double vertical_speed = 0.0;
    double flight_frames = 0.0;
    double apex_y = 0.0;
    double miss_distance = 0.0;
    double speed_min = 0.0;
    double speed_max = 0.0;
    int bounces = 0;
    int wind_steps = 0;
    std::vector<RampSample> profile;
    std::vector<btk::core::Vec3d> arc;
    std::vector<BallJumpCheck> ball_checks;
};

/// Evaluates a concrete ramp lip grade for a given ball and entry speed.
BallJumpCheck evaluate_ramp_jump(
    const JumpRampQuery& query,
    double lip_grade,
    std::string_view eval_ball,
    double eval_entry_speed,
    FlightSimResult* sim_out = nullptr);

/// Inverse-solves a smooth curved jump ramp from `origin` along `forward` to land on `target`.
JumpRampSolution solve_jump_ramp(const JumpRampQuery& query);

/// Solves for the unit outward normal of a rebound plane at `bounce_pos` that deflects
/// a ball arriving with `incoming_vel` so its post-bounce damped flight lands on `target_pos`.
std::optional<btk::core::Vec3d> solve_bounce_normal(
    btk::core::Vec3d incoming_vel,
    btk::core::Vec3d bounce_pos,
    btk::core::Vec3d target_pos,
    std::string_view ball,
    double restitution = 0.55,
    double tangential_retain = 0.90,
    double thrust_scale = 0.0);

} // namespace btk::game
