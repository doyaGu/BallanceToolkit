#include "btk/core/path.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

namespace btk::core {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr std::size_t kMaxSamples = 20000;

std::array<double, 3> read_vec3_arr(yyjson_val* v, const char* what) {
    if (!v || !yyjson_is_arr(v) || yyjson_arr_size(v) != 3) {
        throw std::invalid_argument(std::string(what) + " must be a 3-number array");
    }
    std::array<double, 3> out{};
    for (std::size_t i = 0; i < 3; ++i) {
        yyjson_val* el = yyjson_arr_get(v, i);
        if (!el || !yyjson_is_num(el)) {
            throw std::invalid_argument(std::string(what) + " must be a 3-number array");
        }
        const double val = yyjson_get_num(el);
        if (!std::isfinite(val)) {
            throw std::invalid_argument(std::string(what) + " contains non-finite coordinate");
        }
        out[i] = val;
    }
    return out;
}

std::array<double, 3> bezier_eval(
    const std::array<double, 3>& p0,
    const std::array<double, 3>& p1,
    const std::array<double, 3>& p2,
    const std::array<double, 3>& p3,
    double t) noexcept {
    const double mt = 1.0 - t;
    const double b0 = mt * mt * mt;
    const double b1 = 3.0 * mt * mt * t;
    const double b2 = 3.0 * mt * t * t;
    const double b3 = t * t * t;
    return {
        b0 * p0[0] + b1 * p1[0] + b2 * p2[0] + b3 * p3[0],
        b0 * p0[1] + b1 * p1[1] + b2 * p2[1] + b3 * p3[1],
        b0 * p0[2] + b1 * p1[2] + b2 * p2[2] + b3 * p3[2],
    };
}

std::array<double, 3> bezier_deriv(
    const std::array<double, 3>& p0,
    const std::array<double, 3>& p1,
    const std::array<double, 3>& p2,
    const std::array<double, 3>& p3,
    double t) noexcept {
    const double mt = 1.0 - t;
    return {
        3.0 * mt * mt * (p1[0] - p0[0]) + 6.0 * mt * t * (p2[0] - p1[0]) + 3.0 * t * t * (p3[0] - p2[0]),
        3.0 * mt * mt * (p1[1] - p0[1]) + 6.0 * mt * t * (p2[1] - p1[1]) + 3.0 * t * t * (p3[1] - p2[1]),
        3.0 * mt * mt * (p1[2] - p0[2]) + 6.0 * mt * t * (p2[2] - p1[2]) + 3.0 * t * t * (p3[2] - p2[2]),
    };
}

std::array<double, 3> bezier_deriv2(
    const std::array<double, 3>& p0,
    const std::array<double, 3>& p1,
    const std::array<double, 3>& p2,
    const std::array<double, 3>& p3,
    double t) noexcept {
    const double mt = 1.0 - t;
    return {
        6.0 * mt * (p2[0] - 2.0 * p1[0] + p0[0]) + 6.0 * t * (p3[0] - 2.0 * p2[0] + p1[0]),
        6.0 * mt * (p2[1] - 2.0 * p1[1] + p0[1]) + 6.0 * t * (p3[1] - 2.0 * p2[1] + p1[1]),
        6.0 * mt * (p2[2] - 2.0 * p1[2] + p0[2]) + 6.0 * t * (p3[2] - 2.0 * p2[2] + p1[2]),
    };
}

double point_to_seg_dist3(
    const std::array<double, 3>& p,
    const std::array<double, 3>& a,
    const std::array<double, 3>& b) noexcept {
    const double vx = b[0] - a[0], vy = b[1] - a[1], vz = b[2] - a[2];
    const double wx = p[0] - a[0], wy = p[1] - a[1], wz = p[2] - a[2];
    const double vv = vx * vx + vy * vy + vz * vz;
    if (vv <= 1e-18) return std::sqrt(wx * wx + wy * wy + wz * wz);
    const double t = std::clamp((wx * vx + wy * vy + wz * vz) / vv, 0.0, 1.0);
    const double dx = p[0] - (a[0] + t * vx);
    const double dy = p[1] - (a[1] + t * vy);
    const double dz = p[2] - (a[2] + t * vz);
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

void collect_bezier_ts(
    const std::array<double, 3>& a,
    const std::array<double, 3>& c1,
    const std::array<double, 3>& c2,
    const std::array<double, 3>& d,
    double t0,
    double t1,
    double step,
    double tol,
    int depth,
    std::vector<double>& ts) {
    auto dist3 = [](const std::array<double, 3>& u, const std::array<double, 3>& v) noexcept {
        return std::hypot(u[0] - v[0], u[1] - v[1], u[2] - v[2]);
    };
    const double polygon = dist3(a, c1) + dist3(c1, c2) + dist3(c2, d);
    const double off1 = point_to_seg_dist3(c1, a, d);
    const double off2 = point_to_seg_dist3(c2, a, d);
    if (polygon <= step && std::max(off1, off2) <= tol) {
        if (ts.size() >= kMaxSamples) {
            throw std::invalid_argument("path exceeded maximum sample count (20000)");
        }
        ts.push_back(t1);
        return;
    }
    if (depth >= 20) {
        throw std::invalid_argument("Bezier cannot be sampled: degenerate controls or excessive scale");
    }
    auto mid3 = [](const std::array<double, 3>& u, const std::array<double, 3>& v) noexcept {
        return std::array<double, 3>{0.5 * (u[0] + v[0]), 0.5 * (u[1] + v[1]), 0.5 * (u[2] + v[2])};
    };
    const auto ab = mid3(a, c1);
    const auto bc = mid3(c1, c2);
    const auto cd = mid3(c2, d);
    const auto abc = mid3(ab, bc);
    const auto bcd = mid3(bc, cd);
    const auto mid = mid3(abc, bcd);
    const double tm = 0.5 * (t0 + t1);
    collect_bezier_ts(a, ab, abc, mid, t0, tm, step, tol, depth + 1, ts);
    collect_bezier_ts(mid, bcd, cd, d, tm, t1, step, tol, depth + 1, ts);
}

bool certify_bezier(
    const std::array<double, 3>& p0,
    const std::array<double, 3>& p1,
    const std::array<double, 3>& p2,
    const std::array<double, 3>& p3,
    double radius,
    double grade,
    int depth) {
    const std::array<std::array<double, 3>, 3> vel = {{
        {3.0 * (p1[0] - p0[0]), 3.0 * (p1[1] - p0[1]), 3.0 * (p1[2] - p0[2])},
        {3.0 * (p2[0] - p1[0]), 3.0 * (p2[1] - p1[1]), 3.0 * (p2[2] - p1[2])},
        {3.0 * (p3[0] - p2[0]), 3.0 * (p3[1] - p2[1]), 3.0 * (p3[2] - p2[2])},
    }};
    const std::array<std::array<double, 3>, 2> acc = {{
        {2.0 * (vel[1][0] - vel[0][0]), 2.0 * (vel[1][1] - vel[0][1]), 2.0 * (vel[1][2] - vel[0][2])},
        {2.0 * (vel[2][0] - vel[1][0]), 2.0 * (vel[2][1] - vel[1][1]), 2.0 * (vel[2][2] - vel[1][2])},
    }};
    const std::array<double, 3> mid = {
        (vel[0][0] + 2.0 * vel[1][0] + vel[2][0]) * 0.25,
        (vel[0][1] + 2.0 * vel[1][1] + vel[2][1]) * 0.25,
        (vel[0][2] + 2.0 * vel[1][2] + vel[2][2]) * 0.25,
    };
    const double speed = std::hypot(mid[0], mid[1]);
    if (speed < 1e-12) return false;
    const std::array<double, 3> acm = {
        0.5 * (acc[0][0] + acc[1][0]),
        0.5 * (acc[0][1] + acc[1][1]),
        0.5 * (acc[0][2] + acc[1][2]),
    };
    auto cross2 = [](const std::array<double, 3>& a, const std::array<double, 3>& b) noexcept {
        return a[0] * b[1] - a[1] * b[0];
    };
    if (std::abs(mid[2]) > grade * speed + 1e-12 ||
        std::abs(cross2(mid, acm)) * radius > speed * speed * speed + 1e-12) {
        return false;
    }
    double lower_speed = std::numeric_limits<double>::infinity();
    double max_vz = 0.0;
    for (const auto& v : vel) {
        const double proj = (v[0] * mid[0] + v[1] * mid[1]) / speed;
        lower_speed = std::min(lower_speed, proj);
        max_vz = std::max(max_vz, std::abs(v[2]));
    }
    double cross_ctrl[4] = {0.0, 0.0, 0.0, 0.0};
    static constexpr double kComb2[3] = {1.0, 2.0, 1.0};
    static constexpr double kComb3[4] = {1.0, 3.0, 3.0, 1.0};
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 2; ++j) {
            cross_ctrl[i + j] += (kComb2[i] / kComb3[i + j]) * cross2(vel[i], acc[j]);
        }
    }
    double max_cross = 0.0;
    for (double c : cross_ctrl) max_cross = std::max(max_cross, std::abs(c));
    if (lower_speed > 0.0 &&
        max_vz <= grade * lower_speed + 1e-12 &&
        max_cross * radius <= lower_speed * lower_speed * lower_speed + 1e-12) {
        return true;
    }
    if (depth >= 14) return false;
    auto mid3 = [](const std::array<double, 3>& a, const std::array<double, 3>& b) noexcept {
        return std::array<double, 3>{0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1]), 0.5 * (a[2] + b[2])};
    };
    const auto ab = mid3(p0, p1);
    const auto bc = mid3(p1, p2);
    const auto cd = mid3(p2, p3);
    const auto abc = mid3(ab, bc);
    const auto bcd = mid3(bc, cd);
    const auto middle = mid3(abc, bcd);
    return certify_bezier(p0, ab, abc, middle, radius, grade, depth + 1) &&
           certify_bezier(middle, bcd, cd, p3, radius, grade, depth + 1);
}

double smoothstep01(double u) noexcept {
    return u * u * (3.0 - 2.0 * u);
}

using FormulaEval = std::function<std::array<double, 3>(double)>;

FormulaEval build_formula_eval(std::string_view kind, yyjson_val* spec) {
    if (!spec || !yyjson_is_obj(spec)) {
        throw std::invalid_argument(std::string(kind) + " segment must be an object");
    }
    const double length = json_num(spec, "length").value_or(100.0);
    const double rise = json_num(spec, "rise").value_or(0.0);
    if (length < 5.0 || length > 2000.0 || std::abs(rise) > 500.0) {
        throw std::invalid_argument("formula length must be 5..2000 and rise within +/-500");
    }

    auto check_keys = [&](std::initializer_list<const char*> allowed) {
        std::size_t ki = 0, km = 0;
        yyjson_val* k = nullptr;
        yyjson_val* v = nullptr;
        yyjson_obj_foreach(spec, ki, km, k, v) {
            std::string_view ks(yyjson_get_str(k), yyjson_get_len(k));
            bool ok = false;
            for (const char* a : allowed) {
                if (ks == a) { ok = true; break; }
            }
            if (!ok) {
                throw std::invalid_argument("unknown " + std::string(kind) + " formula option: " + std::string(ks));
            }
        }
    };

    if (kind == "wave") {
        check_keys({"length", "amplitude", "cycles", "rise", "crest"});
        const double amplitude = json_num(spec, "amplitude").value_or(12.0);
        const double cycles_d = json_num(spec, "cycles").value_or(1.0);
        const double crest = json_num(spec, "crest").value_or(0.0);
        if (std::abs(amplitude) > 200.0 || cycles_d < 1.0 || cycles_d > 8.0 ||
            std::floor(cycles_d) != cycles_d || std::abs(crest) > 100.0) {
            throw std::invalid_argument("wave needs integer cycles 1..8, amplitude +/-200 and crest +/-100");
        }
        return [length, rise, amplitude, cycles_d, crest](double u) -> std::array<double, 3> {
            const double t = 2.0 * kPi * cycles_d * u;
            const double st = std::sin(t);
            const double sp = std::sin(kPi * u);
            return {
                length * u,
                amplitude * st * st * st,
                rise * smoothstep01(u) + crest * sp * sp,
            };
        };
    }

    if (kind == "weave") {
        check_keys({"length", "width", "lift", "rise", "hand"});
        const double width = json_num(spec, "width").value_or(45.0);
        const double lift = json_num(spec, "lift").value_or(14.0);
        const double hand = json_num(spec, "hand").value_or(1.0);
        if (width < 10.0 || width > 500.0 || std::abs(lift) > 100.0 ||
            (hand != -1.0 && hand != 1.0)) {
            throw std::invalid_argument("weave needs width 10..500, lift +/-100, hand +/-1");
        }
        const double a = length / 2.0;
        const double b = hand * width / 2.0;
        const double norm = std::hypot(a, 2.0 * b);
        const double c = a / norm;
        const double s = (2.0 * b) / norm;
        return [a, b, c, s, lift, rise](double u) -> std::array<double, 3> {
            const double t = 2.0 * kPi * u;
            const double x = a * std::sin(t);
            const double y = b * std::sin(2.0 * t);
            return {
                x * c + y * s,
                -x * s + y * c,
                lift * (1.0 - std::cos(t)) + rise * smoothstep01(u),
            };
        };
    }

    if (kind == "eased_turn") {
        check_keys({"length", "angle", "rise"});
        const double angle_deg = json_num(spec, "angle").value_or(90.0);
        const double angle = angle_deg * (kPi / 180.0);
        if (std::abs(angle) <= 1e-12 || std::abs(angle) > 2.0 * kPi + 1e-9) {
            throw std::invalid_argument("eased_turn angle must be nonzero and within +/-360");
        }
        constexpr int kCount = 4096;
        auto xs = std::make_shared<std::vector<double>>();
        auto ys = std::make_shared<std::vector<double>>();
        xs->reserve(kCount + 1);
        ys->reserve(kCount + 1);
        xs->push_back(0.0);
        ys->push_back(0.0);
        auto interval = [angle, length](double a, double b) -> std::pair<double, double> {
            const double a0 = angle * smoothstep01(a);
            const double am = angle * smoothstep01(0.5 * (a + b));
            const double a1 = angle * smoothstep01(b);
            const double scale = length * (b - a) / 6.0;
            return {
                scale * (std::cos(a0) + 4.0 * std::cos(am) + std::cos(a1)),
                scale * (std::sin(a0) + 4.0 * std::sin(am) + std::sin(a1)),
            };
        };
        for (int i = 0; i < kCount; ++i) {
            const auto [dx, dy] = interval(
                static_cast<double>(i) / static_cast<double>(kCount),
                static_cast<double>(i + 1) / static_cast<double>(kCount));
            xs->push_back(xs->back() + dx);
            ys->push_back(ys->back() + dy);
        }
        return [xs, ys, interval, rise, kCount](double u) -> std::array<double, 3> {
            const int i = std::clamp(static_cast<int>(u * static_cast<double>(kCount)), 0, kCount);
            const auto [dx, dy] = interval(static_cast<double>(i) / static_cast<double>(kCount), u);
            return {(*xs)[static_cast<std::size_t>(i)] + dx, (*ys)[static_cast<std::size_t>(i)] + dy, rise * smoothstep01(u)};
        };
    }

    throw std::invalid_argument("unknown formula kind: " + std::string(kind));
}

void collect_formula_points(
    const FormulaEval& eval,
    double a,
    const std::array<double, 3>& pa,
    double b,
    const std::array<double, 3>& pb,
    double step,
    double tolerance,
    int depth,
    std::vector<std::pair<double, std::array<double, 3>>>& pts) {
    const double m = 0.5 * (a + b);
    const auto pm = eval(m);
    const std::array<double, 3> mid = {
        0.5 * (pa[0] + pb[0]),
        0.5 * (pa[1] + pb[1]),
        0.5 * (pa[2] + pb[2]),
    };
    const double chord = std::hypot(pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]);
    const double err = std::hypot(pm[0] - mid[0], pm[1] - mid[1], pm[2] - mid[2]);
    if (chord <= step && err <= tolerance) {
        pts.emplace_back(b, pb);
        return;
    }
    if (depth >= 20 || pts.size() > 19900) {
        throw std::invalid_argument("formula exceeds the sampling budget");
    }
    collect_formula_points(eval, a, pa, m, pm, step, tolerance, depth + 1, pts);
    collect_formula_points(eval, m, pm, b, pb, step, tolerance, depth + 1, pts);
}

void add_unique_sample(std::vector<PathSample>& out, const PathSample& s) {
    if (!out.empty()) {
        const auto& prev = out.back();
        const double d = std::hypot(s.fwd - prev.fwd, s.right - prev.right, s.up - prev.up);
        if (d < 1e-7) {
            out.back().dx = s.dx;
            out.back().dz = s.dz;
            out.back().slope = s.slope;
            return;
        }
    }
    if (out.size() >= kMaxSamples) {
        throw std::invalid_argument("path exceeded maximum sample count (20000)");
    }
    out.push_back(s);
}

// Elevation stations use normalized plan distance and physical grades dy/ds.
// The same derivative is used on both sides of each station.
struct VerticalCurve {
    double u0, u1, run, a, b, c, d;

    void apply(PathSample& p) const {
        const double t = std::clamp((p.u-u0)/(u1-u0), 0., 1.);
        p.up = ((a*t+b)*t+c)*t+d;
        p.slope = ((3*a*t+2*b)*t+c)/run;
    }
};

std::vector<VerticalCurve> vertical_curves(yyjson_val* elevation, double length,
                                           double step, double tolerance, std::vector<double>& cuts) {
    if (yyjson_arr_size(elevation) < 2 || yyjson_arr_size(elevation) > 512)
        throw std::invalid_argument("elevation requires 2 to 512 [station,height,grade] entries");
    auto prev = read_vec3_arr(yyjson_arr_get_first(elevation), "elevation");
    if (prev[0] != 0 || prev[1] != 0)
        throw std::invalid_argument("elevation must start at station and height zero");
    std::vector<VerticalCurve> curves;
    for (std::size_t i = 1; i < yyjson_arr_size(elevation); ++i) {
        const auto next = read_vec3_arr(yyjson_arr_get(elevation,i), "elevation");
        const double run = (next[0]-prev[0])*length;
        if (run < 1e-5 || next[0] > 1)
            throw std::invalid_argument("elevation stations must increase from 0 to 1");
        const double rise = next[1]-prev[1], c = run*prev[2], end = run*next[2];
        const double a = c+end-2*rise, b = 3*rise-2*c-end;
        // Bound chord error by max |h''| / (8*n^2). Bound h' by its
        // quadratic Bernstein controls to enforce the spatial step as well.
        const double curvature = std::max(std::abs(2*b), std::abs(6*a+2*b));
        const double speed = std::max({std::abs(c), std::abs(3*rise-c-end), std::abs(end)});
        const double n = std::ceil(std::max(std::sqrt(curvature/(8*tolerance)), std::hypot(run,speed)/step));
        if (!std::isfinite(n) || !std::isfinite(a+b) || cuts.size()+n > kMaxSamples)
            throw std::invalid_argument("elevation exceeds path sampling budget");
        for (int j = 1; j <= n; ++j) cuts.push_back(std::lerp(prev[0],next[0],j/n));
        curves.push_back({prev[0],next[0],run,a,b,c,prev[1]});
        prev = next;
    }
    if (prev[0] != 1) throw std::invalid_argument("elevation must end at station one");
    return curves;
}

} // namespace

StationSeries StationSeries::parse(yyjson_val* v, double default_val) {
    if (!v || yyjson_is_null(v)) return constant(default_val);
    if (yyjson_is_num(v)) {
        const double dv = yyjson_get_num(v);
        if (!std::isfinite(dv)) throw std::invalid_argument("station value must be finite");
        return constant(dv);
    }
    if (yyjson_is_arr(v)) {
        const std::size_t n = yyjson_arr_size(v);
        if (n < 2 || n > 2048) {
            throw std::invalid_argument("station array must have 2 to 2048 [u, value] entries");
        }
        StationSeries s;
        s.knots.reserve(n);
        std::size_t i = 0, m = 0;
        yyjson_val* item = nullptr;
        yyjson_arr_foreach(v, i, m, item) {
            if (!yyjson_is_arr(item) || yyjson_arr_size(item) != 2) {
                throw std::invalid_argument("station entry must be [u, value]");
            }
            yyjson_val* uv = yyjson_arr_get(item, 0);
            yyjson_val* vv = yyjson_arr_get(item, 1);
            if (!uv || !vv || !yyjson_is_num(uv) || !yyjson_is_num(vv)) {
                throw std::invalid_argument("station entry must be [u, value] numbers");
            }
            const double u = yyjson_get_num(uv);
            const double val = yyjson_get_num(vv);
            if (!std::isfinite(u) || !std::isfinite(val)) {
                throw std::invalid_argument("station entry must be finite");
            }
            if (u < -1e-9 || u > 1.0 + 1e-9) {
                throw std::invalid_argument("station u must be in [0, 1]");
            }
            if (!s.knots.empty() && u <= s.knots.back().first + 1e-9) {
                throw std::invalid_argument("stations must strictly increase from 0 to 1");
            }
            s.knots.emplace_back(std::clamp(u, 0.0, 1.0), val);
        }
        if (std::abs(s.knots.front().first) > 1e-9 || std::abs(s.knots.back().first - 1.0) > 1e-9) {
            throw std::invalid_argument("stations must start at u=0 and end at u=1");
        }
        s.knots.front().first = 0.0;
        s.knots.back().first = 1.0;
        return s;
    }
    throw std::invalid_argument("station property must be a number or [[u, value], ...] array");
}

double StationSeries::at(double u) const noexcept {
    if (knots.empty()) return 0.0;
    if (u <= knots.front().first) return knots.front().second;
    if (u >= knots.back().first) return knots.back().second;
    for (std::size_t i = 0; i + 1 < knots.size(); ++i) {
        const auto [u0, v0] = knots[i];
        const auto [u1, v1] = knots[i + 1];
        if (u <= u1 + 1e-12) {
            const double span = u1 - u0;
            if (span <= 1e-12) return v1;
            const double t = std::clamp((u - u0) / span, 0.0, 1.0);
            return v0 + (v1 - v0) * t;
        }
    }
    return knots.back().second;
}

std::vector<double> StationSeries::station_us() const {
    std::vector<double> us;
    us.reserve(knots.size());
    for (const auto& [u, _] : knots) us.push_back(u);
    return us;
}

std::vector<PathSample> sample_path(
    yyjson_val* segments,
    double step,
    double tolerance,
    const std::vector<double>& extra_stations,
    yyjson_val* elevation) {
    if (!segments || !yyjson_is_arr(segments) || yyjson_arr_size(segments) == 0) {
        throw std::invalid_argument("path segments must be a non-empty array");
    }
    if (yyjson_arr_size(segments) > 512) {
        throw std::invalid_argument("path cannot exceed 512 segments");
    }
    if (step < 0.1 || step > 10.0) {
        throw std::invalid_argument("path step must be in [0.1, 10]");
    }
    if (tolerance < 0.001 || tolerance > 0.5) {
        throw std::invalid_argument("path tolerance must be in [0.001, 0.5]");
    }

    std::vector<PathSample> raw;
    std::array<double, 3> cur{0.0, 0.0, 0.0};
    double cur_dx = 1.0, cur_dz = 0.0;

    using Point = std::array<double, 3>;
    auto append_cubic = [&](const Point& p1, const Point& p2, const Point& p3) {
        const auto p0 = cur;
        const auto d0 = bezier_deriv(p0, p1, p2, p3, 0.0);
        const double h0 = std::hypot(d0[0], d0[1]);
        if (h0 < 1e-6) throw std::invalid_argument("bezier start tangent is degenerate");
        const double sdx = d0[0] / h0, sdz = d0[1] / h0;
        if ((sdx * cur_dx + sdz * cur_dz) < 1.0 - 1e-5) {
            throw std::invalid_argument("bezier segment is not tangent to previous segment");
        }
        std::vector<double> ts{0.0};
        collect_bezier_ts(p0, p1, p2, p3, 0.0, 1.0, step, tolerance, 0, ts);
        for (double t : ts) {
            const auto pt = bezier_eval(p0, p1, p2, p3, t);
            const auto dv = bezier_deriv(p0, p1, p2, p3, t);
            const double hv = std::hypot(dv[0], dv[1]);
            if (hv < 1e-8) {
                throw std::invalid_argument("a path cannot have a vertical or zero horizontal tangent");
            }
            const double dx = dv[0] / hv;
            const double dz = dv[1] / hv;
            const double slope = dv[2] / hv;
            add_unique_sample(raw, PathSample{pt[0], pt[1], pt[2], dx, dz, 0.0, slope, 0.0});
        }
        const auto d1 = bezier_deriv(p0, p1, p2, p3, 1.0);
        const double h1 = std::hypot(d1[0], d1[1]);
        if (h1 < 1e-6) throw std::invalid_argument("bezier end tangent is degenerate");
        cur = p3;
        cur_dx = d1[0] / h1;
        cur_dz = d1[1] / h1;
    };

    std::size_t si = 0, sm = 0;
    yyjson_val* seg = nullptr;
    yyjson_arr_foreach(segments, si, sm, seg) {
        if (!yyjson_is_obj(seg) || yyjson_obj_size(seg) != 1) {
            throw std::invalid_argument("each path segment must be a single-key object");
        }
        if (yyjson_val* line_v = yyjson_obj_get(seg, "line")) {
            const auto end = read_vec3_arr(line_v, "line");
            const double df = end[0] - cur[0];
            const double dr = end[1] - cur[1];
            const double du = end[2] - cur[2];
            const double hlen = std::hypot(df, dr);
            if (hlen < 1e-6) {
                throw std::invalid_argument("line segment must have positive horizontal length");
            }
            const double dx = df / hlen;
            const double dz = dr / hlen;
            if ((dx * cur_dx + dz * cur_dz) < 1.0 - 1e-5) {
                throw std::invalid_argument("segments must meet tangentially");
            }
            const double slope = du / hlen;
            const double len3 = std::hypot(hlen, du);
            const int n = std::max(1, static_cast<int>(std::ceil(len3 / step)));
            for (int k = 0; k <= n; ++k) {
                const double t = static_cast<double>(k) / static_cast<double>(n);
                add_unique_sample(raw, PathSample{
                    cur[0] + df * t, cur[1] + dr * t, cur[2] + du * t,
                    dx, dz, 0.0, slope, 0.0});
            }
            cur = end;
            cur_dx = dx;
            cur_dz = dz;
            continue;
        }

        if (auto* spline = yyjson_obj_get(seg, "spline")) {
            // Centripetal Catmull-Rom. Clamp the incoming derivative to the
            // previous frame and use a one-sided derivative at the far end.
            const auto count = yyjson_arr_size(spline);
            if (count < 2 || count > 512)
                throw std::invalid_argument("spline requires 2 to 512 waypoints");
            std::vector<Point> points{cur};
            std::vector<double> dt;
            for (std::size_t i = 0; i < count; ++i) {
                const auto p = read_vec3_arr(yyjson_arr_get(spline, i), "spline waypoint");
                const auto& a = points.back();
                const double run = std::hypot(p[0]-a[0], p[1]-a[1]);
                if (run < 1e-5) throw std::invalid_argument("spline needs distinct horizontal waypoints");
                dt.push_back(std::sqrt(std::hypot(run, p[2]-a[2])));
                points.push_back(p);
            }
            std::vector<Point> tangent(count + 1);
            const double grade = raw.empty() ? 0 : raw.back().slope;
            const double speed = dt.front() / std::hypot(1., grade);
            tangent.front() = {cur_dx*speed, cur_dz*speed, grade*speed};
            for (std::size_t i = 1; i <= count; ++i) {
                for (int j = 0; j < 3; ++j) {
                    double v = (points[i][j]-points[i-1][j])/dt[i-1];
                    if (i < count) {
                        const double w = (points[i+1][j]-points[i][j])/dt[i];
                        v = (v*dt[i] + w*dt[i-1]) / (dt[i-1]+dt[i]);
                    }
                    tangent[i][j] = v;
                }
            }
            for (std::size_t i = 0; i < count; ++i) {
                Point a{}, b{};
                for (int j = 0; j < 3; ++j) {
                    a[j] = points[i][j] + tangent[i][j]*dt[i]/3;
                    b[j] = points[i+1][j] - tangent[i+1][j]*dt[i]/3;
                }
                append_cubic(a, b, points[i+1]);
            }
            continue;
        }

        if (yyjson_val* bez_v = yyjson_obj_get(seg, "bezier")) {
            if (!yyjson_is_arr(bez_v) || yyjson_arr_size(bez_v) != 3) {
                throw std::invalid_argument("bezier segment must be [p1, p2, end]");
            }
            const auto p1 = read_vec3_arr(yyjson_arr_get(bez_v, 0), "bezier p1");
            const auto p2 = read_vec3_arr(yyjson_arr_get(bez_v, 1), "bezier p2");
            const auto p3 = read_vec3_arr(yyjson_arr_get(bez_v, 2), "bezier end");

            append_cubic(p1, p2, p3);
            continue;
        }

        if (yyjson_val* arc_v = yyjson_obj_get(seg, "arc")) {
            if (!yyjson_is_obj(arc_v)) {
                throw std::invalid_argument("arc segment must be an object");
            }
            const double radius = json_num(arc_v, "radius").value_or(0.0);
            const double angle_deg = json_num(arc_v, "angle").value_or(0.0);
            const double rise = json_num(arc_v, "rise").value_or(0.0);
            if (radius <= 0.0) throw std::invalid_argument("arc radius must be > 0");
            if (std::abs(angle_deg) < 1e-6 || std::abs(angle_deg) > 1440.0) {
                throw std::invalid_argument("arc angle must be in [-1440, 1440] \\ {0}");
            }
            // Positive angle turns right (+right in local (fwd, right) frame).
            // Right normal of (cur_dx, cur_dz) in (fwd, right) is (-cur_dz, cur_dx).
            const double sign = angle_deg > 0.0 ? 1.0 : -1.0;
            const double total_rad = std::abs(angle_deg) * (kPi / 180.0);
            const double nx = -sign * cur_dz;
            const double nz = sign * cur_dx;
            const double cx = cur[0] + nx * radius;
            const double cz = cur[1] + nz * radius;

            const double arc_h = radius * total_rad;
            const double arc_3d = std::hypot(arc_h, rise);
            const double slope = rise / arc_h;
            const double max_dtheta_tol = (tolerance < radius)
                ? 2.0 * std::acos(std::clamp(1.0 - tolerance / radius, -1.0, 1.0))
                : kPi / 4.0;
            const int n_step = std::max(1, static_cast<int>(std::ceil(arc_3d / step)));
            const int n_tol = std::max(1, static_cast<int>(std::ceil(total_rad / std::max(1e-4, max_dtheta_tol))));
            const int n = std::max({n_step, n_tol, static_cast<int>(std::ceil(std::abs(angle_deg) / 15.0))});

            for (int k = 0; k <= n; ++k) {
                const double frac = static_cast<double>(k) / static_cast<double>(n);
                const double theta = frac * total_rad;
                const double ct = std::cos(theta);
                const double st = std::sin(theta);
                // Vector from center to start is (-nx, -nz); rotate towards (cur_dx, cur_dz)
                const double pf = cx + (-nx * ct + cur_dx * st) * radius;
                const double pr = cz + (-nz * ct + cur_dz * st) * radius;
                const double pu = cur[2] + rise * frac;
                const double tdx = cur_dx * ct + nx * st;
                const double tdz = cur_dz * ct + nz * st;
                add_unique_sample(raw, PathSample{pf, pr, pu, tdx, tdz, 0.0, slope, 0.0});
            }
            const auto& last = raw.back();
            cur = {last.fwd, last.right, last.up};
            cur_dx = last.dx;
            cur_dz = last.dz;
            continue;
        }

        // Analytic formula segments: wave, weave, eased_turn
        const char* formula_kind = nullptr;
        yyjson_val* formula_v = nullptr;
        for (const char* fk : {"wave", "weave", "eased_turn"}) {
            if (yyjson_val* fv = yyjson_obj_get(seg, fk)) {
                formula_kind = fk;
                formula_v = fv;
                break;
            }
        }
        if (formula_kind && formula_v) {
            const auto eval = build_formula_eval(formula_kind, formula_v);
            std::vector<std::pair<double, std::array<double, 3>>> pts;
            pts.reserve(256);
            pts.emplace_back(0.0, eval(0.0));
            for (int k = 0; k < 128; ++k) {
                const double u0 = static_cast<double>(k) / 128.0;
                const double u1 = static_cast<double>(k + 1) / 128.0;
                collect_formula_points(eval, u0, eval(u0), u1, eval(u1), step, tolerance, 0, pts);
            }
            const double rx = -cur_dz;
            const double rz = cur_dx;
            for (const auto& [u, p] : pts) {
                const double lo = std::max(0.0, u - 1e-6);
                const double hi = std::min(1.0, u + 1e-6);
                const auto a = eval(lo);
                const auto b = eval(hi);
                const double ldx = b[0] - a[0];
                const double ldy = b[1] - a[1];
                const double ldz = b[2] - a[2];
                const double h = std::hypot(ldx, ldy);
                if (h < 1e-12) {
                    throw std::invalid_argument("formula has a stationary horizontal tangent");
                }
                const double ux = ldx / h;
                const double uy = ldy / h;
                const double pf = cur[0] + p[0] * cur_dx + p[1] * rx;
                const double pr = cur[1] + p[0] * cur_dz + p[1] * rz;
                const double pu = cur[2] + p[2];
                const double tdx = ux * cur_dx + uy * rx;
                const double tdz = ux * cur_dz + uy * rz;
                const double slope = ldz / h;
                add_unique_sample(raw, PathSample{pf, pr, pu, tdx, tdz, 0.0, slope, 0.0});
            }
            const auto& last = raw.back();
            cur = {last.fwd, last.right, last.up};
            cur_dx = last.dx;
            cur_dz = last.dz;
            continue;
        }

        throw std::invalid_argument(
            "unsupported path segment kind (expected line, bezier, spline, arc, wave, weave, or eased_turn)");
    }

    if (raw.size() < 2) {
        throw std::invalid_argument("path produced fewer than 2 samples");
    }

    // Compute cumulative arc length and normalized u
    raw[0].distance = 0.0;
    for (std::size_t i = 1; i < raw.size(); ++i) {
        const double d = std::hypot(
            raw[i].fwd - raw[i - 1].fwd,
            raw[i].right - raw[i - 1].right,
            raw[i].up - raw[i - 1].up);
        raw[i].distance = raw[i - 1].distance + d;
    }
    const double total = raw.back().distance;
    if (total <= 1e-9) {
        throw std::invalid_argument("path has zero length");
    }
    for (auto& s : raw) s.u = s.distance / total;
    raw.back().u = 1.0;

    auto cuts = extra_stations;
    std::vector<VerticalCurve> curves;
    if (elevation) {
        for (const auto& p : raw)
            if (std::abs(p.up) > 1e-9 || std::abs(p.slope) > 1e-9)
                throw std::invalid_argument("elevation requires a horizontal base path");
        curves = vertical_curves(elevation,total,step,tolerance,cuts);
    }

    // Merge ordered cuts without repeatedly moving all subsequent samples.
    if (!cuts.empty()) {
        std::sort(cuts.begin(), cuts.end());
        std::vector<PathSample> merged;
        auto it = raw.begin();
        const double epsilon = elevation ? 1e-12 : 1e-5;
        for (double target_u : cuts) {
            if (!(target_u > 0 && target_u < 1)) continue;
            while (it != raw.end() && it->u < target_u) merged.push_back(*it++);
            if (it == raw.begin() || it == raw.end() ||
                it->u-target_u < epsilon || target_u-merged.back().u < epsilon) continue;
            const auto& a = *(it - 1);
            const auto& b = *it;
            const double span = b.u - a.u;
            if (span <= 1e-9) continue;
            const double t = (target_u - a.u) / span;
            PathSample mid;
            mid.fwd = a.fwd + (b.fwd - a.fwd) * t;
            mid.right = a.right + (b.right - a.right) * t;
            mid.up = a.up + (b.up - a.up) * t;
            const double dx = a.dx + (b.dx - a.dx) * t;
            const double dz = a.dz + (b.dz - a.dz) * t;
            const double h = std::hypot(dx, dz);
            mid.dx = h > 1e-9 ? dx / h : a.dx;
            mid.dz = h > 1e-9 ? dz / h : a.dz;
            mid.distance = a.distance + (b.distance - a.distance) * t;
            mid.slope = a.slope + (b.slope - a.slope) * t;
            mid.u = target_u;
            merged.push_back(mid);
            if (merged.size() > kMaxSamples) throw std::invalid_argument("excessive station cuts");
        }
        merged.insert(merged.end(), it, raw.end());
        if (merged.size() > kMaxSamples) throw std::invalid_argument("excessive station cuts");
        raw.swap(merged);
    }
    if (elevation) {
        auto curve = curves.begin();
        for (std::size_t i = 0; i < raw.size(); ++i) {
            auto& p = raw[i];
            while (p.u > curve->u1) ++curve;
            curve->apply(p);
            if (i) {
                const auto& prev = raw[i-1];
                p.distance = prev.distance + std::hypot(p.fwd-prev.fwd, p.right-prev.right, p.up-prev.up);
            }
        }
    }

    return raw;
}

SolvedBezier solve_connector_bezier(
    std::array<double, 3> target_local,
    std::pair<double, double> end_dir_local,
    double start_slope,
    double end_slope,
    double min_radius,
    double max_grade,
    std::optional<std::pair<double, double>> explicit_handles) {
    if (!std::isfinite(min_radius) || min_radius <= 0.0 ||
        !std::isfinite(max_grade) || max_grade <= 0.0) {
        throw std::invalid_argument("connector min_radius and max_grade must be positive");
    }
    if (!std::isfinite(start_slope) || !std::isfinite(end_slope)) {
        throw std::invalid_argument("connector slopes must be finite");
    }
    if (std::max(std::abs(start_slope), std::abs(end_slope)) > max_grade + 1e-9) {
        throw std::invalid_argument("connector endpoint slope exceeds maximum grade");
    }
    const double elen = std::hypot(end_dir_local.first, end_dir_local.second);
    if (!std::isfinite(elen) || elen < 1e-9) {
        throw std::invalid_argument("connector end heading is zero");
    }
    const double edx = end_dir_local.first / elen;
    const double edz = end_dir_local.second / elen;

    const double span = std::hypot(target_local[0], target_local[1]);
    if (!std::isfinite(span) || !std::isfinite(target_local[2]) || span < 1e-6) {
        throw std::invalid_argument("connector endpoints need finite horizontal separation");
    }

    std::vector<std::pair<double, double>> candidates;
    if (explicit_handles.has_value()) {
        if (!std::isfinite(explicit_handles->first) || !std::isfinite(explicit_handles->second) ||
            explicit_handles->first <= 0.0 || explicit_handles->second <= 0.0) {
            throw std::invalid_argument("connector handles must be positive");
        }
        candidates.push_back(*explicit_handles);
    } else {
        for (double s : {1.0 / 3.0, 0.3905, 0.25, 0.2, 0.5, 0.75, 1.0, 1.5}) {
            candidates.emplace_back(span * s, span * s);
        }
        for (auto [a, b] : std::vector<std::pair<double, double>>{{0.2, 0.5}, {0.5, 0.2}, {0.5, 1.0}, {1.0, 0.5}}) {
            candidates.emplace_back(span * a, span * b);
        }
    }

    const std::array<double, 3> p0{0.0, 0.0, 0.0};
    SolvedBezier best{};
    bool have_best = false;
    double best_score = -std::numeric_limits<double>::infinity();

    for (const auto [l0, l1] : candidates) {
        const std::array<double, 3> p1{l0, 0.0, l0 * start_slope};
        const std::array<double, 3> p2{
            target_local[0] - l1 * edx,
            target_local[1] - l1 * edz,
            target_local[2] - l1 * end_slope,
        };
        const auto& p3 = target_local;

        // Compute sampled metrics for reporting
        double worst_r = std::numeric_limits<double>::infinity();
        double worst_g = 0.0;
        bool sample_ok = true;
        constexpr int kSteps = 128;
        for (int i = 0; i <= kSteps; ++i) {
            const double t = static_cast<double>(i) / static_cast<double>(kSteps);
            const auto d1 = bezier_deriv(p0, p1, p2, p3, t);
            const auto d2 = bezier_deriv2(p0, p1, p2, p3, t);
            const double hspeed = std::hypot(d1[0], d1[1]);
            if (hspeed < 1e-4) { sample_ok = false; break; }
            const double grade = std::abs(d1[2]) / hspeed;
            worst_g = std::max(worst_g, grade);
            const double cross_h = std::abs(d1[0] * d2[1] - d1[1] * d2[0]);
            const double kappa = cross_h / (hspeed * hspeed * hspeed);
            if (kappa > 1e-9) {
                worst_r = std::min(worst_r, 1.0 / kappa);
            }
        }

        if (sample_ok && certify_bezier(p0, p1, p2, p3, min_radius, max_grade, 0)) {
            return SolvedBezier{p1, p2, p3, worst_r, worst_g};
        }
        const double score = (sample_ok ? 1.0 : 0.0) * worst_r - worst_g * 10.0;
        if (!have_best || score > best_score) {
            have_best = true;
            best_score = score;
            best = SolvedBezier{p1, p2, p3, worst_r, worst_g};
        }
    }

    if (explicit_handles.has_value()) {
        throw std::invalid_argument(
            "connector Bezier failed constraints (min_radius=" + std::to_string(best.min_radius) +
            ", max_grade=" + std::to_string(best.max_grade) + ")");
    }
    throw std::invalid_argument(
        "no certified connector Bezier found for endpoint (best min_radius=" +
        std::to_string(best.min_radius) + ", max_grade=" + std::to_string(best.max_grade) + ")");
}

} // namespace btk::core
