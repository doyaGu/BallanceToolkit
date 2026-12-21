#include "btk/game/ballistics.hpp"
#include "btk/core/json_util.hpp"
#include "btk/core/registry.hpp"

#include <algorithm>
#include <array>
#include <limits>
#include <map>
#include <numbers>
#include <stdexcept>

namespace btk::game {
namespace {

using btk::core::Vec3d;

inline Vec3d add(Vec3d a, Vec3d b) noexcept { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3d sub(Vec3d a, Vec3d b) noexcept { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3d mul(Vec3d a, double s) noexcept { return {a.x * s, a.y * s, a.z * s}; }
inline double dot(Vec3d a, Vec3d b) noexcept { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline double len(Vec3d a) noexcept { return std::sqrt(dot(a, a)); }
inline Vec3d normalize(Vec3d a) noexcept {
    const double n = len(a);
    return n > 1e-12 ? mul(a, 1.0 / n) : Vec3d{0.0, 0.0, 0.0};
}

const std::map<std::string, BallFlightParams, std::less<>>& load_flight_table() {
    static const std::map<std::string, BallFlightParams, std::less<>> table = [] {
        std::map<std::string, BallFlightParams, std::less<>> m;
        auto doc = btk::core::load_spec("physics_calibration");
        yyjson_val* root = doc.root();
        yyjson_val* fd = root ? yyjson_obj_get(root, "flight_dynamics") : nullptr;
        yyjson_val* balls = fd ? yyjson_obj_get(fd, "balls") : nullptr;
        yyjson_val* ball_caps = root ? yyjson_obj_get(root, "balls") : nullptr;
        if (!balls || !yyjson_is_obj(balls)) {
            throw std::runtime_error("physics_calibration missing flight_dynamics.balls");
        }
        std::size_t idx, max;
        yyjson_val* k;
        yyjson_val* v;
        yyjson_obj_foreach(balls, idx, max, k, v) {
            BallFlightParams p;
            p.ball = std::string(yyjson_get_str(k), yyjson_get_len(k));
            p.gravity = btk::core::json_num(v, "gravity_per_frame2").value_or(0.018);
            p.drag = btk::core::json_num(v, "linear_drag_per_frame").value_or(0.005);
            p.air_accel = btk::core::json_num(v, "air_key_accel_per_frame2").value_or(0.003);
            if (ball_caps && yyjson_is_obj(ball_caps)) {
                if (yyjson_val* bc = yyjson_obj_get(ball_caps, p.ball.c_str())) {
                    if (yyjson_val* er = yyjson_obj_get(bc, "entry_speed_range_u_per_frame");
                        er && yyjson_is_arr(er) && yyjson_arr_size(er) >= 2) {
                        p.entry_speed_min = yyjson_get_num(yyjson_arr_get(er, 0));
                        p.entry_speed_max = yyjson_get_num(yyjson_arr_get(er, 1));
                    }
                    if (yyjson_val* surf = yyjson_obj_get(bc, "surfaces")) {
                        if (yyjson_val* fp = yyjson_obj_get(surf, "floor_path")) {
                            p.max_climb_grade = btk::core::json_num(fp, "max_climb_grade").value_or(p.max_climb_grade);
                            p.max_descend_grade = btk::core::json_num(fp, "max_descend_grade").value_or(p.max_descend_grade);
                        }
                    }
                    if (yyjson_val* vp = yyjson_obj_get(bc, "vertical_primitives")) {
                        if (yyjson_val* fr = yyjson_obj_get(vp, "fan_shaft_rise_range");
                            fr && yyjson_is_arr(fr) && yyjson_arr_size(fr) >= 2) {
                            p.fan_rise_max = yyjson_get_num(yyjson_arr_get(fr, 1));
                        }
                    }
                }
            }
            m.emplace(p.ball, std::move(p));
        }
        return m;
    }();
    return table;
}

bool inside_wind(const WindColumn& w, Vec3d pos, std::string_view ball) noexcept {
    if (!w.affected_ball.empty() && w.affected_ball != ball) return false;
    return pos.x >= w.min.x && pos.x <= w.max.x &&
           pos.y >= w.min.y && pos.y <= w.max.y &&
           pos.z >= w.min.z && pos.z <= w.max.z;
}

Vec3d unit_xz(Vec3d v) noexcept {
    const double n = std::hypot(v.x, v.z);
    return n > 1e-12 ? Vec3d{v.x / n, 0.0, v.z / n} : Vec3d{0.0, 0.0, 0.0};
}

double ramp_takeoff_speed(
    double entry_speed,
    double ramp_rise,
    const BallFlightParams& params,
    double drive_compensation) noexcept {
    const double comp = std::clamp(drive_compensation, 0.0, 1.0);
    if (ramp_rise >= 0.0) {
        const double eff_loss = 2.0 * kRollingInertiaFactor * params.gravity * ramp_rise * (1.0 - 0.65 * comp);
        const double v2 = entry_speed * entry_speed - eff_loss;
        return v2 > 0.0 ? std::sqrt(v2) : 0.0;
    }
    const double eff_gain = 2.0 * kRollingInertiaFactor * params.gravity * (-ramp_rise) * (0.45 + 0.25 * comp);
    const double v = std::sqrt(entry_speed * entry_speed + eff_gain);
    return std::min(v, params.entry_speed_max * 1.15);
}

void exact_exp_step(
    Vec3d& pos, Vec3d& vel, Vec3d accel, double drag, double dt) noexcept {
    const double kd = drag * dt;
    const double e = kd < 700.0 ? std::exp(-kd) : 0.0;
    const double A = decay_integral(dt, drag);
    const double B = (dt - A) / drag;
    pos = {
        pos.x + vel.x * A + accel.x * B,
        pos.y + vel.y * A + accel.y * B,
        pos.z + vel.z * A + accel.z * B,
    };
    vel = {
        vel.x * e + accel.x * A,
        vel.y * e + accel.y * A,
        vel.z * e + accel.z * A,
    };
}

} // namespace

const BallFlightParams& ball_flight_params(std::string_view ball) {
    const auto& tbl = load_flight_table();
    auto it = tbl.find(ball);
    if (it == tbl.end()) {
        throw std::out_of_range("Unknown ball flight params: " + std::string(ball));
    }
    return it->second;
}

double fall_time_frames(
    double fall, double vy0, const BallFlightParams& params, int iterations) noexcept {
    const double g = params.gravity;
    const double k = params.drag;
    const double vt = g / k;

    double t_offset = 0.0;
    double drop = fall;
    double vy = vy0;
    if (vy > 0.0) {
        const double ta = std::log1p(vy / vt) / k;
        const double ea = -std::expm1(-k * ta);
        const double ha = (vy + vt) * (ea / k) - vt * ta;
        t_offset = ta;
        drop += ha;
        vy = 0.0;
    }
    if (!std::isfinite(drop) || drop < 0.0) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    if (drop <= 0.0) {
        return t_offset;
    }

    const double t_bal = (vy + std::sqrt(std::max(0.0, vy * vy + 2.0 * g * drop))) / g;
    const double t_term = drop / vt + std::max(0.0, (vt + vy) / g);
    double tv = (k * t_bal > 0.8) ? std::max(t_bal, t_term) : t_bal;
    if (tv < 0.0) tv = 0.0;

    const double coef = vy + vt;
    for (int iter = 0; iter < iterations; ++iter) {
        const double kt = std::min(k * tv, 700.0);
        const double e = std::exp(-kt);
        const double A = -std::expm1(-kt) / k;
        const double f = coef * A - vt * tv + drop;
        const double df = coef * e - vt;
        if (std::abs(df) < 1e-15) break;
        const double step = -f / df;
        tv = std::max(0.0, tv + step);
        if (std::abs(step) < 1e-7) break;
    }
    return t_offset + tv;
}

std::pair<double, double> required_launch_speed(
    double reach,
    double fall,
    double lip_slope,
    double dx,
    double dz,
    const BallFlightParams& params,
    double sag,
    double thrust_scale) noexcept {
    const double f_eff = fall + sag;
    const double gain = hull_gain(dx, dz);
    const double a_eff = params.air_accel * thrust_scale * gain;
    const double k = params.drag;
    constexpr double kInf = std::numeric_limits<double>::infinity();

    double t = fall_time_frames(f_eff, 0.0, params);
    double v_req = kInf;
    if (std::isfinite(t)) {
        const double A = decay_integral(t, k);
        if (A > 1e-9) {
            const double S = a_eff * (t - A) / k;
            v_req = std::max(0.0, (reach - S) / A);
        }
    }

    if (lip_slope > 0.0) {
        for (int iter = 0; iter < 2; ++iter) {
            const double v_seed = std::isfinite(v_req) ? std::min(v_req, 1.5) : 0.75;
            const double vy0 = v_seed * lip_slope;
            t = fall_time_frames(f_eff, vy0, params);
            if (std::isfinite(t)) {
                const double A = decay_integral(t, k);
                if (A > 1e-9) {
                    const double S = a_eff * (t - A) / k;
                    v_req = std::max(0.0, (reach - S) / A);
                } else {
                    v_req = kInf;
                }
            } else {
                v_req = kInf;
            }
        }
    }
    return {v_req, t};
}

double max_horizontal_reach(
    double fall,
    double v0,
    const BallFlightParams& params,
    double vy0,
    double sag,
    bool diagonal,
    double thrust_scale) noexcept {
    const double t = fall_time_frames(fall + sag, vy0, params);
    if (!std::isfinite(t) || t <= 0.0) return 0.0;
    const double k = params.drag;
    const double A = -std::expm1(-std::min(k * t, 700.0)) / k;
    const double gain = diagonal ? std::sqrt(2.0) : 1.0;
    const double S = params.air_accel * thrust_scale * gain * (t - A) / k;
    return std::max(0.0, v0 * A + S);
}

void damped_arc_points(
    double x0, double y0, double z0,
    double x1, double z1,
    double v0, double vy0, double t_total,
    const BallFlightParams& params,
    int samples,
    double thrust_scale,
    std::vector<ArcSample>& out) {
    out.clear();
    if (samples <= 0 || t_total <= 0.0) return;
    out.reserve(static_cast<std::size_t>(samples));

    const double dx = x1 - x0;
    const double dz = z1 - z0;
    const double dist = std::hypot(dx, dz);
    const double k = params.drag;
    const double vt = params.gravity / k;
    const double step = t_total / static_cast<double>(samples + 1);

    double ux = 0.0, uz = 0.0, a_used = 0.0;
    const bool has_horiz = dist > 1e-12;
    if (has_horiz) {
        ux = dx / dist;
        uz = dz / dist;
        const double A_tot = -std::expm1(-std::min(k * t_total, 700.0)) / k;
        const double B_tot = (t_total - A_tot) / k;
        const double max_a = params.air_accel * thrust_scale / std::max(std::abs(ux), std::abs(uz));
        if (B_tot > 1e-12) {
            a_used = std::clamp((dist - v0 * A_tot) / B_tot, 0.0, max_a);
        }
    }

    for (int i = 1; i <= samples; ++i) {
        const double ts = step * static_cast<double>(i);
        const double A_t = -std::expm1(-std::min(k * ts, 700.0)) / k;
        const double y = y0 + (vy0 + vt) * A_t - vt * ts;
        if (!has_horiz) {
            out.push_back(ArcSample{x0, y, z0});
        } else {
            const double rs = v0 * A_t + a_used * (ts - A_t) / k;
            out.push_back(ArcSample{x0 + ux * rs, y, z0 + uz * rs});
        }
    }
}

WindColumn make_fan_column(
    Vec3d base_center,
    double half_width,
    double height,
    double lift_accel,
    double max_up_speed) noexcept {
    WindColumn col;
    col.min = {base_center.x - half_width, base_center.y, base_center.z - half_width};
    col.max = {base_center.x + half_width, base_center.y + height, base_center.z + half_width};
    col.accel = {0.0, lift_accel, 0.0};
    col.max_up_speed = max_up_speed;
    col.affected_ball = "Paper";
    return col;
}

FlightSimResult simulate_flight(
    std::string_view ball,
    Vec3d start_pos,
    Vec3d start_vel,
    const FlightSimOptions& opts) {
    const auto& params = ball_flight_params(ball);
    const double dt = std::clamp(opts.dt_frames, 0.02, 2.0);
    const int max_steps = std::max(1, static_cast<int>(std::ceil(opts.max_frames / dt)));

    const Vec3d thrust_dir = unit_xz(opts.air_thrust_dir);
    const double thrust_mag = (len(thrust_dir) > 0.5 && opts.thrust_scale > 0.0)
        ? params.air_accel * opts.thrust_scale * hull_gain(thrust_dir.x, thrust_dir.z)
        : 0.0;
    const Vec3d base_thrust{thrust_dir.x * thrust_mag, 0.0, thrust_dir.z * thrust_mag};

    std::vector<BounceSurface> bounces = opts.bounces;
    for (auto& b : bounces) {
        b.normal = normalize(b.normal);
        b.restitution = std::clamp(b.restitution, 0.0, 1.0);
        b.tangential_retain = std::clamp(b.tangential_retain, 0.0, 1.0);
    }

    FlightSimResult result;
    FlightState st{start_pos, start_vel, 0.0, 0, 0};
    result.apex_y = start_pos.y;
    if (opts.record_samples) {
        result.samples.reserve(static_cast<std::size_t>(std::min(max_steps + 1, 2048)));
        result.samples.push_back(st);
    }

    for (int step = 0; step < max_steps; ++step) {
        const Vec3d prev_pos = st.pos;
        const Vec3d prev_vel = st.vel;
        const double prev_t = st.t_frames;

        Vec3d accel{base_thrust.x, -params.gravity, base_thrust.z};
        bool in_wind = false;
        double cap_up = 0.0;
        for (const auto& w : opts.winds) {
            if (inside_wind(w, st.pos, ball)) {
                accel = add(accel, w.accel);
                in_wind = true;
                if (w.max_up_speed > 0.0) {
                    cap_up = cap_up > 0.0 ? std::max(cap_up, w.max_up_speed) : w.max_up_speed;
                }
            }
        }
        if (in_wind) ++st.wind_steps;

        Vec3d next_pos = prev_pos;
        Vec3d next_vel = prev_vel;
        exact_exp_step(next_pos, next_vel, accel, params.drag, dt);
        if (in_wind && cap_up > 0.0 && next_vel.y > cap_up) {
            next_vel.y = cap_up;
        }

        // Check earliest bounce contact in this step.
        int hit_idx = -1;
        double hit_alpha = 2.0;
        for (std::size_t bi = 0; bi < bounces.size(); ++bi) {
            const auto& b = bounces[bi];
            if (len(b.normal) < 0.5) continue;
            const double vn = dot(prev_vel, b.normal);
            if (vn >= -1e-9) continue;
            const double d0 = dot(sub(prev_pos, b.point), b.normal) - kBallRadius;
            const double d1 = dot(sub(next_pos, b.point), b.normal) - kBallRadius;
            if (d0 >= -1e-4 && d1 <= 0.0 && d0 - d1 > 1e-12) {
                const double alpha = std::clamp(d0 / (d0 - d1), 0.0, 1.0);
                const Vec3d hit_p = add(prev_pos, mul(sub(next_pos, prev_pos), alpha));
                const Vec3d rel = sub(hit_p, b.point);
                const Vec3d in_plane = sub(rel, mul(b.normal, dot(rel, b.normal)));
                if (b.radius <= 0.0 || len(in_plane) <= b.radius + kBallRadius) {
                    if (alpha < hit_alpha) {
                        hit_alpha = alpha;
                        hit_idx = static_cast<int>(bi);
                    }
                }
            }
        }

        if (hit_idx >= 0) {
            const auto& b = bounces[static_cast<std::size_t>(hit_idx)];
            const double dt1 = dt * hit_alpha;
            const double dt2 = dt - dt1;
            Vec3d p_hit = prev_pos;
            Vec3d v_hit = prev_vel;
            if (dt1 > 1e-9) exact_exp_step(p_hit, v_hit, accel, params.drag, dt1);
            const double vn = dot(v_hit, b.normal);
            const Vec3d v_norm = mul(b.normal, vn);
            const Vec3d v_tang = sub(v_hit, v_norm);
            v_hit = add(mul(v_norm, -b.restitution), mul(v_tang, b.tangential_retain));
            // Keep center cleanly outside plane to avoid re-triggering.
            const double d_after = dot(sub(p_hit, b.point), b.normal) - kBallRadius;
            if (d_after < 1e-4) {
                p_hit = add(p_hit, mul(b.normal, (1e-4 - d_after)));
            }
            ++st.bounces;
            if (dt2 > 1e-9) exact_exp_step(p_hit, v_hit, accel, params.drag, dt2);
            next_pos = p_hit;
            next_vel = v_hit;
        }

        st.pos = next_pos;
        st.vel = next_vel;
        st.t_frames = prev_t + dt;
        result.apex_y = std::max(result.apex_y, st.pos.y);

        // Stop on descending crossing of stop_y (when no longer climbing).
        if (st.pos.y <= opts.stop_y && prev_pos.y >= opts.stop_y &&
            (st.vel.y <= 0.0 || prev_vel.y <= 0.0) &&
            (prev_pos.y - st.pos.y) > 1e-12) {
            const double alpha = std::clamp((prev_pos.y - opts.stop_y) / (prev_pos.y - st.pos.y), 0.0, 1.0);
            const double dt_hit = dt * alpha;
            Vec3d p_cross = prev_pos;
            Vec3d v_cross = prev_vel;
            if (hit_idx < 0 && dt_hit > 1e-9) {
                exact_exp_step(p_cross, v_cross, accel, params.drag, dt_hit);
                p_cross.y = opts.stop_y;
            } else {
                p_cross = add(prev_pos, mul(sub(st.pos, prev_pos), alpha));
                v_cross = add(prev_vel, mul(sub(st.vel, prev_vel), alpha));
                p_cross.y = opts.stop_y;
            }
            st.pos = p_cross;
            st.vel = v_cross;
            st.t_frames = prev_t + dt_hit;
            result.crossed_stop_y = true;
            if (opts.record_samples) result.samples.push_back(st);
            break;
        }

        if (opts.record_samples) result.samples.push_back(st);
        if (st.t_frames >= opts.max_frames) break;
    }

    result.end = st;
    result.bounces = st.bounces;
    result.wind_steps = st.wind_steps;
    return result;
}

BallJumpCheck evaluate_ramp_jump(
    const JumpRampQuery& query,
    double lip_grade,
    std::string_view eval_ball,
    double eval_entry_speed,
    FlightSimResult* sim_out) {
    const auto& params = ball_flight_params(eval_ball);
    const Vec3d fwd = unit_xz(query.forward);
    if (len(fwd) < 0.5) throw std::invalid_argument("jump ramp forward vector cannot be vertical or zero");

    const double L = query.ramp_length;
    const double rise = 0.5 * (query.entry_grade + lip_grade) * L;
    const Vec3d lip_surface{
        query.origin.x + fwd.x * L,
        query.origin.y + rise,
        query.origin.z + fwd.z * L,
    };

    const double v_in = eval_entry_speed > 0.0 ? eval_entry_speed : params.nominal_entry_speed();
    const double v_lip = ramp_takeoff_speed(v_in, rise, params, query.drive_compensation);

    BallJumpCheck chk;
    chk.ball = std::string(eval_ball);
    chk.entry_speed = v_in;
    chk.takeoff_speed = v_lip;

    if (v_lip <= 1e-4) {
        chk.feasible = false;
        chk.miss_distance = std::hypot(query.target.x - lip_surface.x, query.target.z - lip_surface.z);
        chk.landing_pos = lip_surface;
        return chk;
    }

    const double theta = std::atan(lip_grade);
    const double vh = v_lip * std::cos(theta);
    const double vy = v_lip * std::sin(theta);

    // Ball center starts kBallRadius above the takeoff lip surface.
    const Vec3d start_center{lip_surface.x, lip_surface.y + kBallRadius, lip_surface.z};
    const Vec3d start_vel{fwd.x * vh, vy, fwd.z * vh};

    // Landing target center height accounts for ball radius minus optional sag (negative sag adds clearance).
    const double land_center_y = query.target.y + kBallRadius - query.sag;

    FlightSimOptions sim_opts;
    sim_opts.air_thrust_dir = fwd;
    sim_opts.thrust_scale = query.thrust_scale;
    sim_opts.dt_frames = 0.25;
    sim_opts.max_frames = 360.0;
    sim_opts.stop_y = land_center_y;
    sim_opts.record_samples = (sim_out != nullptr);
    sim_opts.winds = query.winds;
    sim_opts.bounces = query.bounces;

    // If bounce surfaces are present, steer toward the target only when no bounce has happened yet
    // or coast/steer along the approach direction.
    auto sim = simulate_flight(eval_ball, start_center, start_vel, sim_opts);
    const Vec3d land_surface{sim.end.pos.x, sim.end.pos.y - kBallRadius + query.sag, sim.end.pos.z};

    chk.landing_pos = land_surface;
    chk.flight_frames = sim.end.t_frames;
    chk.apex_y = sim.apex_y - kBallRadius;
    chk.bounces = sim.bounces;
    chk.wind_steps = sim.wind_steps;

    const double dx = land_surface.x - query.target.x;
    const double dz = land_surface.z - query.target.z;
    const double dy = land_surface.y - query.target.y;
    const bool reached_elevation = sim.crossed_stop_y && std::abs(dy) <= 0.5;

    if (reached_elevation) {
        chk.miss_distance = std::hypot(dx, dz);
    } else {
        // Never rose above or reached target elevation.
        chk.miss_distance = std::hypot(std::hypot(dx, dz), std::abs(dy) + 10.0);
    }

    const bool bounce_ok = !query.require_bounce || sim.bounces > 0;
    const bool wind_ok = !query.require_wind || sim.wind_steps > 0;
    chk.feasible = reached_elevation && bounce_ok && wind_ok && (chk.miss_distance <= query.target_radius);

    if (sim_out) *sim_out = std::move(sim);
    return chk;
}

JumpRampSolution solve_jump_ramp(const JumpRampQuery& query) {
    JumpRampSolution sol;
    sol.ball = query.ball;
    sol.ramp_length = query.ramp_length;
    sol.entry_grade = query.entry_grade;

    if (query.ramp_length < 2.0 || query.ramp_length > 80.0) {
        sol.reason = "ramp_length must be within [2, 80]";
        return sol;
    }
    if (query.target_radius <= 0.0) {
        sol.reason = "target_radius must be positive";
        return sol;
    }
    const Vec3d fwd = unit_xz(query.forward);
    if (len(fwd) < 0.5) {
        sol.reason = "forward heading must have non-zero XZ component";
        return sol;
    }
    const auto& params = ball_flight_params(query.ball);
    const double v_in = query.entry_speed > 0.0 ? query.entry_speed : params.nominal_entry_speed();
    if (v_in <= 0.01 || v_in > 1.5) {
        sol.reason = "entry_speed out of physical range";
        return sol;
    }
    const double g_lo = std::max(-0.55, query.min_lip_grade);
    const double g_hi = std::min(0.65, query.max_lip_grade);
    if (g_lo > g_hi) {
        sol.reason = "min_lip_grade exceeds max_lip_grade";
        return sol;
    }

    // Check convex-crest liftoff safety: if ramp bends downward sharply (lip_grade < entry_grade),
    // downward curvature magnitude kappa = (entry_grade - lip_grade) / L must satisfy v^2 * kappa < 0.9 * g.
    auto crest_safe = [&](double g) -> bool {
        if (g >= query.entry_grade) return true;
        const double kappa = (query.entry_grade - g) / query.ramp_length;
        return v_in * v_in * kappa <= 0.95 * params.gravity;
    };

    auto eval_signed = [&](double g, BallJumpCheck& out) -> double {
        out = evaluate_ramp_jump(query, g, query.ball, v_in, nullptr);
        // Signed along-track overshoot for 1D bracket finding (when no bounces redirect laterally).
        const Vec3d lip{
            query.origin.x + fwd.x * query.ramp_length,
            query.origin.y + 0.5 * (query.entry_grade + g) * query.ramp_length,
            query.origin.z + fwd.z * query.ramp_length,
        };
        const double req_proj = (query.target.x - lip.x) * fwd.x + (query.target.z - lip.z) * fwd.z;
        const double got_proj = (out.landing_pos.x - lip.x) * fwd.x + (out.landing_pos.z - lip.z) * fwd.z;
        return got_proj - req_proj;
    };

    constexpr int kSteps = 96;
    struct GridPt {
        double g;
        double err;
        BallJumpCheck chk;
        bool safe;
    };
    std::vector<GridPt> grid;
    grid.reserve(kSteps + 1);
    for (int i = 0; i <= kSteps; ++i) {
        const double g = g_lo + (g_hi - g_lo) * (static_cast<double>(i) / static_cast<double>(kSteps));
        BallJumpCheck chk;
        const double err = eval_signed(g, chk);
        grid.push_back({g, err, chk, crest_safe(g)});
    }

    std::vector<double> candidates;
    // Collect sign-change brackets (when straight/non-bouncing) AND local minima of miss_distance.
    for (int i = 0; i < kSteps; ++i) {
        const auto& a = grid[static_cast<std::size_t>(i)];
        const auto& b = grid[static_cast<std::size_t>(i + 1)];
        if (!a.safe && !b.safe) continue;
        if (query.bounces.empty() && ((a.err <= 0.0 && b.err >= 0.0) || (a.err >= 0.0 && b.err <= 0.0))) {
            // Bisect signed error.
            double lo = a.g, hi = b.g, elo = a.err;
            for (int iter = 0; iter < 24; ++iter) {
                const double mid = 0.5 * (lo + hi);
                BallJumpCheck mc;
                const double em = eval_signed(mid, mc);
                if ((elo <= 0.0 && em <= 0.0) || (elo >= 0.0 && em >= 0.0)) {
                    lo = mid;
                    elo = em;
                } else {
                    hi = mid;
                }
            }
            const double gm = 0.5 * (lo + hi);
            if (crest_safe(gm)) candidates.push_back(gm);
        }
    }

    // Golden-section polish around local minima of miss_distance (essential for bounces & wind).
    for (int i = 0; i <= kSteps; ++i) {
        if (!grid[static_cast<std::size_t>(i)].safe) continue;
        const double m = grid[static_cast<std::size_t>(i)].chk.miss_distance;
        const bool lo_ok = (i == 0) || (m <= grid[static_cast<std::size_t>(i - 1)].chk.miss_distance);
        const bool hi_ok = (i == kSteps) || (m <= grid[static_cast<std::size_t>(i + 1)].chk.miss_distance);
        if (!lo_ok || !hi_ok) continue;

        double a = (i == 0) ? g_lo : grid[static_cast<std::size_t>(i - 1)].g;
        double b = (i == kSteps) ? g_hi : grid[static_cast<std::size_t>(i + 1)].g;
        constexpr double kPhi = 0.6180339887498949;
        double c = b - kPhi * (b - a);
        double d = a + kPhi * (b - a);
        double fc = evaluate_ramp_jump(query, c, query.ball, v_in).miss_distance;
        double fd = evaluate_ramp_jump(query, d, query.ball, v_in).miss_distance;
        for (int iter = 0; iter < 24; ++iter) {
            if (fc < fd) {
                b = d;
                d = c;
                fd = fc;
                c = b - kPhi * (b - a);
                fc = evaluate_ramp_jump(query, c, query.ball, v_in).miss_distance;
            } else {
                a = c;
                c = d;
                fc = fd;
                d = a + kPhi * (b - a);
                fd = evaluate_ramp_jump(query, d, query.ball, v_in).miss_distance;
            }
        }
        const double gm = 0.5 * (a + b);
        if (crest_safe(gm)) candidates.push_back(gm);
    }

    // Score candidates: prefer feasible, lowest miss (within tight band), then gentlest |lip_grade|.
    bool has_best = false;
    double best_g = 0.0;
    BallJumpCheck best_chk;
    for (double g : candidates) {
        const auto chk = evaluate_ramp_jump(query, g, query.ball, v_in);
        if (!has_best) {
            has_best = true;
            best_g = g;
            best_chk = chk;
            continue;
        }
        if (chk.feasible != best_chk.feasible) {
            if (chk.feasible) {
                best_g = g;
                best_chk = chk;
            }
            continue;
        }
        if (chk.feasible) {
            // Both feasible: if both land very close to target center, prefer gentler ramp grade.
            const double tight = std::max(0.25, 0.15 * query.target_radius);
            const bool a_tight = chk.miss_distance <= tight;
            const bool b_tight = best_chk.miss_distance <= tight;
            if (a_tight && b_tight) {
                if (std::abs(g) < std::abs(best_g)) {
                    best_g = g;
                    best_chk = chk;
                }
            } else if (chk.miss_distance < best_chk.miss_distance) {
                best_g = g;
                best_chk = chk;
            }
        } else if (chk.miss_distance < best_chk.miss_distance) {
            best_g = g;
            best_chk = chk;
        }
    }

    if (!has_best) {
        sol.reason = "no safe lip grade in requested range";
        return sol;
    }

    FlightSimResult full_sim;
    best_chk = evaluate_ramp_jump(query, best_g, query.ball, v_in, &full_sim);

    sol.feasible = best_chk.feasible;
    sol.lip_grade = best_g;
    sol.ramp_rise = 0.5 * (query.entry_grade + best_g) * query.ramp_length;
    sol.lip_pos = {
        query.origin.x + fwd.x * query.ramp_length,
        query.origin.y + sol.ramp_rise,
        query.origin.z + fwd.z * query.ramp_length,
    };
    sol.landing_pos = best_chk.landing_pos;
    sol.entry_speed = best_chk.entry_speed;
    sol.takeoff_speed = best_chk.takeoff_speed;
    const double theta = std::atan(best_g);
    sol.horizontal_speed = best_chk.takeoff_speed * std::cos(theta);
    sol.vertical_speed = best_chk.takeoff_speed * std::sin(theta);
    sol.flight_frames = best_chk.flight_frames;
    sol.apex_y = best_chk.apex_y;
    sol.miss_distance = best_chk.miss_distance;
    sol.bounces = best_chk.bounces;
    sol.wind_steps = best_chk.wind_steps;

    if (!sol.feasible) {
        if (query.require_bounce && sol.bounces == 0) {
            sol.reason = "trajectory did not contact bounce surface";
        } else if (query.require_wind && sol.wind_steps == 0) {
            sol.reason = "trajectory did not enter wind column";
        } else {
            sol.reason = "target unreachable within lip grade and speed limits";
        }
    }

    // Build smooth quadratic elevation profile: y'(s) = g0 + (g1 - g0) * (s / L).
    const int n_prof = std::max(8, static_cast<int>(std::ceil(query.ramp_length * 1.5)));
    sol.profile.reserve(static_cast<std::size_t>(n_prof + 1));
    for (int i = 0; i <= n_prof; ++i) {
        const double u = static_cast<double>(i) / static_cast<double>(n_prof);
        const double s = u * query.ramp_length;
        const double grade = query.entry_grade + (best_g - query.entry_grade) * u;
        const double y = query.origin.y + query.entry_grade * s +
                         0.5 * (best_g - query.entry_grade) * s * u;
        sol.profile.push_back(RampSample{s, y, grade});
    }

    // Record world-space trajectory arc (ball bottom / surface contact equivalent).
    sol.arc.reserve(full_sim.samples.size());
    for (const auto& st : full_sim.samples) {
        sol.arc.push_back({st.pos.x, st.pos.y - kBallRadius, st.pos.z});
    }

    // Compute entry speed tolerance window [speed_min, speed_max] around v_in.
    if (sol.feasible) {
        double lo = v_in;
        for (double dv = 0.01; v_in - dv >= 0.02; dv += 0.01) {
            if (evaluate_ramp_jump(query, best_g, query.ball, v_in - dv).feasible) {
                lo = v_in - dv;
            } else {
                break;
            }
        }
        double hi = v_in;
        const double max_probe = std::max(params.entry_speed_max * 1.25, v_in + 0.25);
        for (double dv = 0.01; v_in + dv <= max_probe; dv += 0.01) {
            if (evaluate_ramp_jump(query, best_g, query.ball, v_in + dv).feasible) {
                hi = v_in + dv;
            } else {
                break;
            }
        }
        sol.speed_min = lo;
        sol.speed_max = hi;
    }

    // Evaluate Wood, Stone, and Paper on the solved ramp at their respective nominal speeds
    // (or queried entry_speed for the queried ball).
    constexpr std::array<std::string_view, 3> kAllBalls = {"Wood", "Stone", "Paper"};
    sol.ball_checks.reserve(3);
    for (const auto b : kAllBalls) {
        const auto& bp = ball_flight_params(b);
        const double vb = (b == query.ball) ? v_in : std::min(v_in, bp.entry_speed_max);
        sol.ball_checks.push_back(evaluate_ramp_jump(query, best_g, b, vb));
    }

    return sol;
}

std::optional<Vec3d> solve_bounce_normal(
    Vec3d incoming_vel,
    Vec3d bounce_pos,
    Vec3d target_pos,
    std::string_view ball,
    double restitution,
    double tangential_retain,
    double thrust_scale) {
    const double v_in_len = len(incoming_vel);
    if (v_in_len < 1e-4) return std::nullopt;
    const auto& params = ball_flight_params(ball);
    const double e = std::clamp(restitution, 0.05, 1.0);
    const double mt = std::clamp(tangential_retain, 0.05, 1.0);

    const Vec3d d = sub(target_pos, bounce_pos);
    const double horiz = std::hypot(d.x, d.z);
    if (horiz < 1e-4 && std::abs(d.y) < 1e-4) return std::nullopt;

    // Parameterize candidate unit normals on the hemisphere facing -incoming_vel
    // via azimuth phi (around Y) and elevation alpha, then Nelder-Mead / coordinate refine.
    const Vec3d back = normalize(mul(incoming_vel, -1.0));
    Vec3d best_n{};
    double best_miss = 1e30;

    auto eval_normal = [&](Vec3d n) -> double {
        n = normalize(n);
        if (len(n) < 0.5) return 1e30;
        const double vn = dot(incoming_vel, n);
        if (vn >= -1e-4) return 1e30; // must strike front face
        const Vec3d v_norm = mul(n, vn);
        const Vec3d v_tang = sub(incoming_vel, v_norm);
        const Vec3d v_out = add(mul(v_norm, -e), mul(v_tang, mt));

        FlightSimOptions sim_opts;
        sim_opts.air_thrust_dir = unit_xz(d);
        sim_opts.thrust_scale = thrust_scale;
        sim_opts.dt_frames = 0.25;
        sim_opts.max_frames = 240.0;
        sim_opts.stop_y = target_pos.y;
        sim_opts.record_samples = false;
        const auto sim = simulate_flight(ball, bounce_pos, v_out, sim_opts);
        if (!sim.crossed_stop_y) {
            return std::hypot(sim.end.pos.x - target_pos.x, sim.end.pos.z - target_pos.z) +
                   std::abs(sim.end.pos.y - target_pos.y) + 50.0;
        }
        return std::hypot(sim.end.pos.x - target_pos.x, sim.end.pos.z - target_pos.z);
    };

    // Coarse spherical grid over hemisphere facing back.
    constexpr int kAz = 36;
    constexpr int kEl = 19;
    double best_az = 0.0, best_el = 0.0;
    for (int ia = 0; ia < kAz; ++ia) {
        const double az = -std::numbers::pi + (2.0 * std::numbers::pi * ia) / kAz;
        for (int ie = 0; ie < kEl; ++ie) {
            const double el = -0.35 * std::numbers::pi + (0.85 * std::numbers::pi * ie) / (kEl - 1);
            const Vec3d n{std::cos(el) * std::cos(az), std::sin(el), std::cos(el) * std::sin(az)};
            if (dot(n, back) <= 0.05) continue;
            const double miss = eval_normal(n);
            if (miss < best_miss) {
                best_miss = miss;
                best_n = n;
                best_az = az;
                best_el = el;
            }
        }
    }

    if (best_miss > 1e10) return std::nullopt;

    // Multi-scale pattern search refinement in (az, el).
    double step_az = (2.0 * std::numbers::pi) / kAz;
    double step_el = (0.85 * std::numbers::pi) / (kEl - 1);
    for (int round = 0; round < 14; ++round) {
        bool improved = false;
        for (int da : {-1, 0, 1}) {
            for (int de : {-1, 0, 1}) {
                if (da == 0 && de == 0) continue;
                const double az = best_az + da * step_az;
                const double el = std::clamp(best_el + de * step_el, -0.45 * std::numbers::pi, 0.49 * std::numbers::pi);
                const Vec3d n{std::cos(el) * std::cos(az), std::sin(el), std::cos(el) * std::sin(az)};
                const double miss = eval_normal(n);
                if (miss < best_miss) {
                    best_miss = miss;
                    best_n = n;
                    best_az = az;
                    best_el = el;
                    improved = true;
                }
            }
        }
        if (!improved) {
            step_az *= 0.45;
            step_el *= 0.45;
        }
    }

    (void)params;
    if (best_miss > 1.5) return std::nullopt;
    return normalize(best_n);
}

} // namespace btk::game
