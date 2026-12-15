#pragma once

#include "btk/autoplay/guide.hpp"

#include <array>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace btk::autoplay {

struct SectorBallPlan {
    /// sector (2..n_sectors) -> (entry_bidx, exit_bidx) -> TransitionCost
    std::map<int, std::map<SectorTransitionKey, TransitionCost>> transitions;
    /// sector (2..n_sectors+1) -> ball_lex -> optimal tail TransitionCost
    std::map<int, std::array<TransitionCost, 3>> tail_value;
    /// sector (1..n_sectors) -> allowed exit ball lex indices (nullopt = all 3 allowed)
    std::map<int, std::optional<std::set<int>>> allowed_exit_balls;
};

std::optional<std::set<int>> default_finish_balls(const std::vector<std::string>& goals);

SectorBallPlan plan_level_balls(
    const Ways& ways,
    const std::map<std::string, btk::core::Vec3d>& marks,
    const std::vector<std::string>& goals,
    double carryover_gap = 300.0,
    const std::optional<std::set<int>>& finish_allowed = std::nullopt,
    bool use_join = true,
    int join_break_slack = 0,
    int min_sector = 1);

struct RegionInfo {
    std::string region_id;
    int bidx = kBallWood;
    std::size_t size = 0;
    btk::core::Vec3d representative{};
    std::vector<std::string> trafos;
    bool has_rim = false;
};

struct RollingRegions {
    /// Per ball_lex (0=Paper, 1=Stone, 2=Wood): nid -> region_id
    std::array<std::vector<std::string>, 3> nid_region;
    std::array<std::map<std::string, RegionInfo>, 3> regions;
    std::array<std::map<std::string, std::vector<uint32_t>>, 3> members;
    std::array<std::map<std::string, std::set<std::string>>, 3> rolling_in;

    std::optional<std::string> region_at(
        btk::core::Vec3d at, std::string_view ball, const Ways& ways, int reach = 3) const;
};

RollingRegions compute_rolling_regions(const Ways& ways);

} // namespace btk::autoplay
