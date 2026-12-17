#include "refine_detail.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

namespace btk::autoplay {

using refine_detail::parse_step_cmd;
using refine_detail::strip_steer_body;

std::vector<std::string> coalesce_steps(const std::vector<std::string>& commands) {
    std::vector<std::string> merged;
    merged.reserve(commands.size());
    for (const auto& cmd : commands) {
        const auto parsed = parse_step_cmd(cmd);
        if (!parsed.has_value()) {
            merged.push_back(cmd);
            continue;
        }
        const auto [frames, mask] = *parsed;
        if (frames <= 0) continue;
        if (!merged.empty()) {
            const auto prev = parse_step_cmd(merged.back());
            if (prev.has_value() && prev->second == mask && prev->first + frames <= 10000) {
                merged.back() = "step " + std::to_string(prev->first + frames) + " " + std::to_string(mask);
                continue;
            }
        }
        merged.push_back("step " + std::to_string(frames) + " " + std::to_string(mask));
    }
    return merged;
}

std::map<int, btk::core::Vec3d> parse_trace_places(const std::filesystem::path& trace_csv) {
    std::map<int, btk::core::Vec3d> found;
    std::ifstream in(trace_csv);
    if (!in) return found;
    std::string line;
    std::vector<std::string> cols;
    cols.reserve(20);
    while (std::getline(in, line)) {
        if (line.empty()) continue;
        cols.clear();
        std::size_t start = 0;
        while (start <= line.size()) {
            std::size_t comma = line.find(',', start);
            if (comma == std::string::npos) {
                cols.push_back(line.substr(start));
                break;
            }
            cols.push_back(line.substr(start, comma - start));
            start = comma + 1;
        }
        if (cols.size() < 18 || cols[0] == "frame") continue;
        if (cols[2].size() >= 2 && cols[2].front() == '"' && cols[2].back() == '"')
            cols[2] = cols[2].substr(1, cols[2].size() - 2);
        if (cols[2] != "Ball_Wood" && cols[2] != "Ball_Stone" && cols[2] != "Ball_Paper") continue;
        try {
            const int frame = std::stoi(cols[0]);
            if (found.contains(frame)) continue;
            found.emplace(frame, btk::core::Vec3d{
                std::stod(cols[15]),
                std::stod(cols[16]),
                std::stod(cols[17]),
            });
        } catch (...) {
        }
    }
    return found;
}

std::vector<btk::core::Vec3d> build_road(
    const std::map<int, btk::core::Vec3d>& where,
    int first,
    int last) {
    std::vector<btk::core::Vec3d> points;
    for (int frame = first; frame <= last; ++frame) {
        auto it = where.find(frame);
        if (it == where.end()) continue;
        if (points.empty() || btk::core::v_dist(it->second, points.back()) >= kRefineApart) {
            points.push_back(it->second);
        }
    }
    if (points.size() > 6) {
        std::vector<btk::core::Vec3d> cleaned;
        cleaned.reserve(points.size());
        std::size_t i = 0;
        while (i < points.size()) {
            cleaned.push_back(points[i]);
            std::optional<std::size_t> jump;
            const std::size_t hi = std::min(points.size() - 1, i + 25);
            for (std::size_t j = hi; j > i + 2; --j) {
                if (std::abs(points[i].y - points[j].y) < 1.5 &&
                    btk::core::v_dist(points[i], points[j]) < 3.5) {
                    jump = j;
                    break;
                }
            }
            i = jump.value_or(i + 1);
        }
        return cleaned;
    }
    return points;
}

std::pair<double, double> along_with_offset(
    const std::vector<btk::core::Vec3d>& road,
    btk::core::Vec3d at,
    double hint,
    bool far) {
    if (road.empty()) return {0.0, 0.0};
    const int n_pts = static_cast<int>(road.size());
    const int low = std::max(0, std::min(n_pts - 1, static_cast<int>(hint) - 4));
    const int high = far ? n_pts : std::min(n_pts, static_cast<int>(hint) + 60);

    auto off = [](btk::core::Vec3d a, btk::core::Vec3d b) noexcept {
        const double dx = a.x - b.x;
        const double dy = (a.y - b.y) * 1.5;
        const double dz = a.z - b.z;
        return std::sqrt(dx * dx + dy * dy + dz * dz);
    };

    int best_idx = low;
    double best_d = off(at, road[static_cast<std::size_t>(low)]);
    for (int i = low + 1; i < high; ++i) {
        const double d = off(at, road[static_cast<std::size_t>(i)]);
        if (d < best_d) {
            best_d = d;
            best_idx = i;
        }
    }
    double best_off = best_d;
    double best_prog = static_cast<double>(best_idx);
    for (int a : {best_idx - 1, best_idx}) {
        if (a < 0 || a + 1 >= n_pts) continue;
        const auto p = road[static_cast<std::size_t>(a)];
        const auto q = road[static_cast<std::size_t>(a + 1)];
        const double dx = q.x - p.x;
        const double dy = q.y - p.y;
        const double dz = q.z - p.z;
        double len2 = dx * dx + dy * dy + dz * dz;
        if (len2 == 0.0) len2 = 1.0;
        const double t = std::clamp(
            ((at.x - p.x) * dx + (at.y - p.y) * dy + (at.z - p.z) * dz) / len2,
            0.0, 1.0);
        const btk::core::Vec3d foot{p.x + dx * t, p.y + dy * t, p.z + dz * t};
        const double d = off(at, foot);
        if (d < best_off || (d == best_off && static_cast<double>(a) + t < best_prog)) {
            best_off = d;
            best_prog = static_cast<double>(a) + t;
        }
    }
    return {best_prog, best_off};
}

double along_road(
    const std::vector<btk::core::Vec3d>& road,
    btk::core::Vec3d at,
    double hint,
    bool far) {
    return along_with_offset(road, at, hint, far).first;
}

bool is_plain_command(std::string_view command) {
    std::vector<std::string_view> words;
    std::size_t i = 0;
    while (i < command.size() && words.size() < 4) {
        while (i < command.size() && command[i] == ' ') ++i;
        if (i >= command.size()) break;
        std::size_t j = i;
        while (j < command.size() && command[j] != ' ') ++j;
        words.push_back(command.substr(i, j - i));
        i = j;
    }
    if (words.size() < 3) return false;
    if (words[0] == "step") {
        if (words[2] == "0") return false;
        try {
            const int n = std::stoi(std::string(words[1]));
            return n >= 1 && n <= kRefineMaxStepHold;
        } catch (...) {
            return false;
        }
    }
    return words[0] == "steer" && words[2] != "0" && command.find("push") == std::string_view::npos;
}

bool is_idle_settle(std::string_view command) {
    const auto p = parse_step_cmd(command);
    return p.has_value() && p->second == 0 && p->first >= 1 && p->first <= kRefineMaxIdleAbsorb;
}

std::map<int, int> find_stretches(
    const std::vector<std::string>& commands,
    const std::vector<bool>* absorbable) {
    std::vector<bool> flags;
    flags.reserve(commands.size());
    for (const auto& cmd : commands) flags.push_back(is_plain_command(cmd));
    if (absorbable != nullptr) {
        const std::size_t n = std::min(commands.size(), absorbable->size());
        for (std::size_t i = 1; i + 1 < n; ++i) {
            if ((*absorbable)[i] && !flags[i] && flags[i - 1] && flags[i + 1]) {
                flags[i] = true;
            }
        }
    }
    std::map<int, int> stretches;
    std::size_t n = 0;
    while (n < commands.size()) {
        std::size_t m = n;
        while (m < commands.size() && flags[m]) ++m;
        if (m > n) stretches[static_cast<int>(n)] = static_cast<int>(m);
        n = std::max(m, n + 1);
    }
    return stretches;
}

double Refiner::along(btk::core::Vec3d at, double hint, bool far) const {
    return along_road(road_, at, hint, far);
}

std::pair<double, double> Refiner::along_offset(btk::core::Vec3d at, double hint, bool far) const {
    return along_with_offset(road_, at, hint, far);
}

double Refiner::road_y(double prog) const noexcept {
    if (road_.empty()) return 0.0;
    const int n = static_cast<int>(road_.size());
    const int idx = std::clamp(static_cast<int>(prog), 0, n - 1);
    const int nxt = std::min(n - 1, idx + 1);
    const double frac = std::clamp(prog - static_cast<double>(idx), 0.0, 1.0);
    return road_[static_cast<std::size_t>(idx)].y * (1.0 - frac) +
           road_[static_cast<std::size_t>(nxt)].y * frac;
}

void Refiner::build_steer_guides(const std::vector<GuideSpan>& spans) {
    steer_guides_.clear();
    cmd_spans_.clear();
    if (road_.empty()) return;
    double cursor = 0.0;
    for (const auto& sp : spans) {
        const double k_start = along(sp.start_at, cursor);
        const double k_end = along(sp.end_at, k_start);
        cmd_spans_.push_back(CmdSpan{k_start, k_end, sp.command});
        if (k_end > cursor) cursor = k_end;
        if (!sp.command.starts_with("steer ") || k_end <= k_start + 0.5) continue;
        std::string body = strip_steer_body(sp.command);
        while (body.starts_with("pace=") || body.starts_with("miny=") || body.starts_with("stall=")) {
            const auto pos = body.find(' ');
            if (pos == std::string::npos) {
                body.clear();
                break;
            }
            body = body.substr(pos + 1);
            while (!body.empty() && body.front() == ' ') body.erase(body.begin());
        }
        if (body.empty()) continue;
        try {
            auto pts = parse_steer_points(body);
            if (!pts.empty()) {
                steer_guides_.push_back(SteerGuide{k_start, k_end, std::move(pts)});
            }
        } catch (...) {
        }
    }
}

} // namespace btk::autoplay
