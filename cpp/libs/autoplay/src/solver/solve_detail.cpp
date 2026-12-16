#include "solve_detail.hpp"
#include "btk/autoplay/sector_policy.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <unordered_set>
#include <utility>
#include <vector>

namespace btk::autoplay::solve_detail {

double elapsed_sec(Clock::time_point start) {
    return std::chrono::duration<double>(Clock::now() - start).count();
}

std::string fmt_g(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%g", v == 0.0 ? 0.0 : v);
    return std::string(buf);
}

std::string fmt_2f(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.2f", v == 0.0 ? 0.0 : v);
    return std::string(buf);
}

std::vector<SectorCandidate> select_sector_frontier(
    std::vector<SectorCandidate>& candidates,
    int width,
    const std::optional<std::pair<double, double>>& next_dir,
    const std::array<TransitionCost, 3>* ball_rank,
    TasMode mode) {
    if (mode != TasMode::frames) {
        std::stable_sort(candidates.begin(), candidates.end(), [mode](const auto& a, const auto& b) {
            return better_run(mode, a.final_state, b.final_state);
        });
        while (static_cast<int>(candidates.size()) > width) {
            candidates.back().close();
            candidates.pop_back();
        }
        return std::move(candidates);
    }
    std::vector<SectorExit> exits;
    exits.reserve(candidates.size());
    for (const auto& candidate : candidates) {
        const auto& state = candidate.final_state;
        const double speed = next_dir
            ? state.velocity.x * next_dir->first + state.velocity.z * next_dir->second
            : state.speed();
        TransitionCost remaining{0, 0.0};
        if (ball_rank && !state.ball.empty()) {
            const int idx = ball_to_lex(state.ball);
            remaining = idx < 0 ? TransitionCost{} : (*ball_rank)[static_cast<std::size_t>(idx)];
        }
        exits.push_back({candidate.frame, state.ball, speed, remaining});
    }
    const auto selected = rank_sector_exits(exits, width);
    std::vector<SectorCandidate> out;
    out.reserve(selected.keep.size());
    for (auto idx : selected.keep) out.push_back(std::move(candidates[idx]));
    for (auto idx : selected.discard) candidates[idx].close();
    return out;
}

std::string split_module_prefix(std::string_view part_name) {
    const std::size_t col = part_name.find(':');
    return std::string(col == std::string_view::npos ? part_name : part_name.substr(0, col));
}

std::optional<int> ball_opt_to_lex(const std::optional<std::string>& b) {
    if (!b.has_value() || b->empty()) return std::nullopt;
    const int idx = ball_to_lex(*b);
    return (idx >= 0) ? std::optional<int>(idx) : std::nullopt;
}

double ft_cost_with_ball(const ForwardTree& ft, btk::core::Vec3d goal, const std::optional<std::string>& goal_ball) {
    if (goal_ball.has_value() && !goal_ball->empty()) return ft.cost(goal, *goal_ball);
    double best = std::numeric_limits<double>::infinity();
    for (std::string_view b : kBallsLex) best = std::min(best, ft.cost(goal, b));
    return best;
}

bool has_rail(const Terrain& g, int32_t ci, int32_t cj, double h) noexcept {
    const RailNode rn{ci, cj, h};
    return std::binary_search(g.rails.begin(), g.rails.end(), rn);
}

std::map<std::pair<int, int>, int> probe_key_axes(const std::shared_ptr<PoolSim>& sim) {
    using btk::runtime::kKeyDown;
    using btk::runtime::kKeyLeft;
    using btk::runtime::kKeyRight;
    using btk::runtime::kKeyUp;
    const std::map<std::pair<int, int>, int> def_map{
        {{0, -1}, kKeyUp}, {{0, 1}, kKeyDown}, {{1, 0}, kKeyLeft}, {{-1, 0}, kKeyRight},
    };
    const auto base_v = sim->state().velocity;
    btk::runtime::State st;
    {
        auto br = sim->fork();
        st = br->run("step 6 " + std::to_string(kKeyUp));
        br->close();
    }
    const double dvx = st.velocity.x - base_v.x;
    const double dvz = st.velocity.z - base_v.z;
    if (std::hypot(dvx, dvz) < 1e-3) return def_map;
    std::pair<int, int> u = (std::abs(dvz) >= std::abs(dvx))
        ? std::make_pair(0, dvz < 0.0 ? -1 : 1)
        : std::make_pair(dvx < 0.0 ? -1 : 1, 0);
    std::pair<int, int> d{-u.first, -u.second};

    btk::runtime::State st2;
    {
        auto br2 = sim->fork();
        st2 = br2->run("step 6 " + std::to_string(kKeyLeft));
        br2->close();
    }
    const double lvx = st2.velocity.x - base_v.x;
    const double lvz = st2.velocity.z - base_v.z;
    std::pair<int, int> l_dir = (std::abs(lvx) >= std::abs(lvz))
        ? std::make_pair(lvx > 0.0 ? 1 : -1, 0)
        : std::make_pair(0, lvz > 0.0 ? 1 : -1);
    if (l_dir == u || l_dir == d) return def_map;
    std::pair<int, int> r_dir{-l_dir.first, -l_dir.second};
    return {{u, kKeyUp}, {d, kKeyDown}, {l_dir, kKeyLeft}, {r_dir, kKeyRight}};
}

} // namespace btk::autoplay::solve_detail
