#include "btk/autoplay/goal_policy.hpp"

#include <algorithm>

namespace btk::autoplay {

GoalBudget goal_budget(int tries, int seeds, std::optional<int> cap, bool previous_probe_clipped) {
    const int limit = std::min(tries, cap.value_or(tries));
    const bool probe = limit < tries;
    // A solo full retry after clipped probes uses a more goal-biased seed
    // instead of spending the same budget on the prefix already explored.
    const int first = seeds == 1 && previous_probe_clipped && !probe ? 2 : 0;
    const int initial = seeds > 1 && (probe || limit > kLazySeedAt) ? 1 : seeds;
    return {limit, first, initial, seeds, probe};
}

std::vector<GoalStage> goal_stages(const GoalBudget& budget, GoalContext context) {
    const bool expand = budget.initial_seeds < budget.total_seeds && !budget.probe;
    const bool world = context.blocked_terrain && budget.limit > kWorldRetryAt;
    int first = budget.limit;
    if (context.at_checkpoint) first = std::min(first, kRetryTries);
    else if (expand) first = kLazySeedAt;
    else if (world) first = kWorldRetryAt;

    std::vector<GoalStage> stages;
    stages.reserve(20);
    stages.push_back({GoalAction::seek, first});
    if (context.has_helix) stages.push_back({GoalAction::helix});
    if (context.at_checkpoint && !context.mechanisms_tried) {
        stages.push_back({GoalAction::checkpoint, first});
    }
    if (expand) {
        if (first < kLazySeedAt) stages.push_back({GoalAction::seek, kLazySeedAt});
        stages.push_back({GoalAction::expand_seeds});
    }
    if (world) {
        for (int cap : {kWorldRetryAt, 2 * kWorldRetryAt}) {
            if (cap >= budget.limit) break;
            stages.push_back({GoalAction::seek, cap});
            stages.push_back({GoalAction::retry_world});
        }
    }
    if (context.has_helix) {
        for (int cap : {4000, 8000, 12000, 16000}) {
            if (cap >= budget.limit) break;
            stages.push_back({GoalAction::seek, cap});
            stages.push_back({GoalAction::helix});
        }
    }
    stages.push_back({GoalAction::seek, budget.limit});
    if (context.has_helix) stages.push_back({GoalAction::helix});
    return stages;
}

} // namespace btk::autoplay
