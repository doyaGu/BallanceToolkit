#include "btk/autoplay/steer.hpp"

#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <utility>

namespace btk::autoplay {
namespace {

std::string fmt_g(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%g", v);
    return std::string(buf);
}

std::vector<std::string_view> split_sv(std::string_view s, char delim) {
    std::vector<std::string_view> out;
    std::size_t pos = 0;
    while (pos <= s.size()) {
        std::size_t next = s.find(delim, pos);
        if (next == std::string_view::npos) {
            out.push_back(s.substr(pos));
            break;
        }
        out.push_back(s.substr(pos, next - pos));
        pos = next + 1;
    }
    return out;
}

} // namespace

std::string SteerPoint::format() const {
    std::string text = fmt_g(x) + "," + fmt_g(z);
    const bool has_tail = y.has_value() || hold != 0 || wait.has_value() || precision || push != 0;
    if (has_tail) {
        text += ",";
        if (y.has_value()) text += fmt_g(*y);
    }
    if (hold != 0 || wait.has_value() || precision || push != 0) {
        text += ",";
        if (precision) {
            text += "precision";
        } else if (push != 0) {
            text += "push:" + std::to_string(push);
        } else if (hold < 0) {
            text += "rush";
        } else if (hold != 0) {
            text += std::to_string(hold);
        }
    }
    if (wait.has_value()) {
        text += "," + wait->object_name + "," + fmt_g(wait->wx) + "," +
                fmt_g(wait->wz) + "," + fmt_g(wait->reach);
    }
    return text;
}

std::vector<SteerPoint> parse_steer_points(std::string_view text) {
    std::vector<SteerPoint> out;
    if (text.empty()) return out;
    for (auto part : split_sv(text, ';')) {
        auto f = split_sv(part, ',');
        if (f.size() < 2) {
            throw std::invalid_argument("Invalid steer point: " + std::string(part));
        }
        SteerPoint pt;
        pt.x = std::stod(std::string(f[0]));
        pt.z = std::stod(std::string(f[1]));
        if (f.size() > 2 && !f[2].empty()) {
            pt.y = std::stod(std::string(f[2]));
        }
        if (f.size() > 3 && !f[3].empty()) {
            if (f[3] == "precision") {
                pt.precision = true;
            } else if (f[3].starts_with("push:")) {
                pt.push = std::stoi(std::string(f[3].substr(5)));
            } else if (f[3] == "rush") {
                pt.hold = -1;
            } else {
                pt.hold = std::stoi(std::string(f[3]));
            }
        }
        if (f.size() > 7) {
            pt.wait = SteerWait{
                std::string(f[4]),
                std::stod(std::string(f[5])),
                std::stod(std::string(f[6])),
                std::stod(std::string(f[7])),
            };
        }
        out.push_back(std::move(pt));
    }
    return out;
}

std::string format_steer_points(const std::vector<SteerPoint>& points) {
    std::string out;
    for (std::size_t i = 0; i < points.size(); ++i) {
        if (i > 0) out.push_back(';');
        out += points[i].format();
    }
    return out;
}

double steer_path_length(const std::vector<SteerPoint>& points) noexcept {
    double total = 0.0;
    for (std::size_t i = 1; i < points.size(); ++i) {
        total += std::hypot(points[i].x - points[i - 1].x, points[i].z - points[i - 1].z);
    }
    return total;
}

std::vector<btk::core::Vec3d> simplify_path_3d(
    const std::vector<btk::core::Vec3d>& path, double tolerance) {
    const std::size_t n = path.size();
    if (n < 3) return path;

    std::vector<btk::core::Vec3d> out;
    out.reserve(n);
    out.push_back(path[0]);

    std::vector<std::pair<std::size_t, std::size_t>> stack;
    stack.reserve(64);
    stack.emplace_back(0, n - 1);
    const double tol2 = tolerance * 2.0;

    while (!stack.empty()) {
        auto [lo, hi] = stack.back();
        stack.pop_back();
        if (hi - lo <= 1) {
            out.push_back(path[hi]);
            continue;
        }
        const auto& a = path[lo];
        const auto& b = path[hi];
        const double dx = b.x - a.x;
        const double dy = b.y - a.y;
        const double dz = b.z - a.z;
        double length = std::hypot(dx, dz);
        if (length == 0.0) length = 1e-9;
        const double inv_len = 1.0 / length;
        const double inv_span = 1.0 / static_cast<double>(hi - lo);

        double worst = 0.0;
        std::size_t at = lo;
        for (std::size_t k = lo + 1; k < hi; ++k) {
            const auto& p = path[k];
            double off = std::abs(dx * (a.z - p.z) - (a.x - p.x) * dz) * inv_len;
            const double interp_y = a.y + dy * (static_cast<double>(k - lo) * inv_span);
            if (std::abs(p.y - interp_y) > 1.5 && tol2 > off) {
                off = tol2;
            }
            if (off > worst) {
                worst = off;
                at = k;
            }
        }
        if (worst <= tolerance) {
            out.push_back(b);
        } else {
            stack.emplace_back(at, hi);
            stack.emplace_back(lo, at);
        }
    }
    return out;
}

std::vector<SteerPoint> simplify_steer(
    const std::vector<btk::core::Vec3d>& path, double tolerance) {
    auto pts = simplify_path_3d(path, tolerance);
    std::vector<SteerPoint> out;
    out.reserve(pts.size());
    for (const auto& p : pts) {
        SteerPoint sp;
        sp.x = p.x;
        sp.z = p.z;
        out.push_back(sp);
    }
    return out;
}

} // namespace btk::autoplay
