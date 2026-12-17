#pragma once

#include "btk/autoplay/solve.hpp"

#include <array>
#include <chrono>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace btk::autoplay::solve_detail {

using Clock = std::chrono::steady_clock;

double elapsed_sec(Clock::time_point start);

std::string fmt_g(double v);

std::string fmt_2f(double v);

std::vector<SectorCandidate> select_sector_frontier(
    std::vector<SectorCandidate>& candidates,
    int width,
    const std::optional<std::pair<double, double>>& next_dir = std::nullopt,
    const std::array<TransitionCost, 3>* ball_rank = nullptr,
    TasMode mode = TasMode::frames);

std::string split_module_prefix(std::string_view part_name);

std::optional<int> ball_opt_to_lex(const std::optional<std::string>& b);

double ft_cost_with_ball(const ForwardTree& ft, btk::core::Vec3d goal, const std::optional<std::string>& goal_ball);

bool has_rail(const Terrain& g, int32_t ci, int32_t cj, double h) noexcept;

std::map<std::pair<int, int>, int> probe_key_axes(const std::shared_ptr<PoolSim>& sim);

} // namespace btk::autoplay::solve_detail
