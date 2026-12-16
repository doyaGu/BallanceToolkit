#pragma once

#include "btk/autoplay/refine.hpp"

#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace btk::autoplay::refine_detail {

std::optional<std::pair<int, int>> parse_step_cmd(std::string_view command);

std::string fmt2(double v);

void close_many_sims(const std::vector<std::shared_ptr<PoolSim>>& sims);

void wait_all_sims(const std::vector<std::shared_ptr<PoolSim>>& sims);

std::vector<std::vector<btk::runtime::Probe>> probe_many_reqs(
    const std::vector<SimPool::ProbeRequest>& reqs);

std::pair<std::vector<std::string>, bool> clamp_tail_for_probe(
    const std::vector<std::string>& tail,
    std::optional<int> max_frames);

std::vector<std::string> dedup_strings(const std::vector<std::string>& items);

std::string strip_steer_body(std::string_view cmd);

} // namespace btk::autoplay::refine_detail
