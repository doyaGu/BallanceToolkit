#pragma once

#include <optional>
#include <vector>

namespace btk::autoplay {

inline constexpr int kPortfolioSlice = 400;
inline constexpr int kRetryTries = 3 * kPortfolioSlice;
inline constexpr int kLazySeedAt = 2 * kRetryTries;
inline constexpr int kTerrainProbeTries = 2 * kRetryTries;
inline constexpr int kWorldRetryAt = 3 * kRetryTries;

/// A capped terrain probe starts only one seeker. The first seeker's guide
/// then determines whether the schedule needs world retries.
struct GoalBudget {
    int limit;
    int first_seed;
    int initial_seeds;
    int total_seeds;
    bool probe;
};

GoalBudget goal_budget(int tries, int seeds, std::optional<int> cap, bool previous_probe_clipped);

struct GoalContext {
    bool at_checkpoint = false;
    bool mechanisms_tried = false;
    bool blocked_terrain = false;
    bool has_helix = false;
};

enum class GoalAction { seek, helix, checkpoint, expand_seeds, retry_world };

struct GoalStage {
    GoalAction action;
    int limit = 0; // Absolute per-seeker cap for seek and checkpoint.
    bool operator==(const GoalStage&) const = default;
};

/// Execute in order until an attempt succeeds. Caps are cumulative, so a
/// repeated cap can revisit the same frontier with a different retry action.
std::vector<GoalStage> goal_stages(const GoalBudget& budget, GoalContext context);

} // namespace btk::autoplay
