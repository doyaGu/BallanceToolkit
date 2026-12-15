#include "btk/autoplay/ballistics.hpp"
#include "btk/core/json_util.hpp"
#include "btk/core/registry.hpp"

#include <algorithm>
#include <limits>
#include <map>
#include <stdexcept>

namespace btk::autoplay {
namespace {

const std::map<std::string, BallFlightParams, std::less<>>& load_flight_table() {
    static const std::map<std::string, BallFlightParams, std::less<>> table = [] {
        std::map<std::string, BallFlightParams, std::less<>> m;
        auto doc = btk::core::load_spec("physics_calibration");
        yyjson_val* root = doc.root();
        yyjson_val* fd = root ? yyjson_obj_get(root, "flight_dynamics") : nullptr;
        yyjson_val* balls = fd ? yyjson_obj_get(fd, "balls") : nullptr;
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
            m.emplace(p.ball, std::move(p));
        }
        return m;
    }();
    return table;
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

} // namespace btk::autoplay
