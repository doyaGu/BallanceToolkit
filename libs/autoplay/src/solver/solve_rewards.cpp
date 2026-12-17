#include "btk/autoplay/solve.hpp"
#include "btk/autoplay/goal_policy.hpp"

#include <algorithm>
#include <string>

namespace btk::autoplay {
namespace {

constexpr int kMinLegTries = 32;
constexpr int kMinTourTries = 3 * kMinLegTries;
constexpr int kLifeDetourTries = 500;

void append_path(Attempt& a, const SeekNode* node) {
    const auto commands = node_commands(node);
    const auto labels = node_labels(node);
    a.approach.insert(a.approach.end(), commands.begin(), commands.end());
    a.approach_labels.insert(a.approach_labels.end(), labels.begin(), labels.end());
}

} // namespace

// All competing routes draw from the same sector budget. The selected
// attempt records the other searches once, after the comparison.
struct Solver::RewardBudget {
    int limit;
    int spent = 0;
    int pruned = 0;

    int remaining() const { return limit - spent; }

    SeekNode* search(Seeker& seeker, int tries, std::optional<int64_t> floor) {
        if (floor) seeker.set_score_floor(*floor);
        auto* goal = seeker.seek(tries);
        spent += seeker.tries;
        pruned += seeker.pruned();
        return goal;
    }
};

const RewardPlan& Solver::rewards() {
    if (!reward_plan_) reward_plan_ = RewardPlan::from_scene(scene());
    return *reward_plan_;
}

std::unique_ptr<Attempt> Solver::collect_sector(
    int sector, const std::shared_ptr<PoolSim>& sim, int tries, int seeds) {
    if (tries < kMinTourTries) return nullptr;
    const auto exit = ground().marks.at(goals().at(sector - 1));
    const auto tour = rewards().order(sector, sim->state(), exit);
    if (tour.empty()) return nullptr;

    // Keep any lives on the way in. Once the first point is hit, group point
    // chains before the life detours so followers have time to catch up.
    auto chain = tour;
    auto first = std::find_if(chain.begin(), chain.end(), [](const Reward& r) { return !r.life; });
    std::stable_partition(first, chain.end(), [](const Reward& r) { return !r.life; });
    RewardBudget budget{tries};
    auto best = follow_rewards(sector, sim, chain, budget, std::nullopt);
    auto consider = [&](std::unique_ptr<Attempt> other) {
        if (!other) return;
        if (other->goal && (!best || better_run(mode_, other->goal->state, best->goal->state)))
            best.swap(other);
        if (other) other->close();
    };
    auto floor = [&]() -> std::optional<int64_t> {
        if (!best) return std::nullopt;
        return require_energy(best->goal->state).score();
    };
    if ((!best || seeds > 1) && budget.remaining() >= kMinTourTries &&
        !std::equal(chain.begin(), chain.end(), tour.begin(),
                    [](const Reward& a, const Reward& b) { return a.bit == b.bit; })) {
        consider(follow_rewards(sector, sim, tour, budget, floor()));
    }
    // A direct route can collect the same rewards more cheaply. Compete
    // against an actual arrival, retaining ties for the active-clock rule.
    if (best && budget.remaining() >= kMinLegTries) {
        auto direct = std::make_unique<Attempt>();
        direct->seeker = make_seeker(sector, bodies_of(sim), sim, 0, true);
        direct->goal = budget.search(*direct->seeker, budget.remaining(), floor());
        consider(std::move(direct));
    }
    log_msg("  HR sector " + std::to_string(sector) + ": " + std::to_string(tour.size()) +
            " targets, " + std::to_string(budget.spent) + " tries, pruned " + std::to_string(budget.pruned));
    if (best) best->prior_tries = budget.spent - best->seeker->tries;
    return best;
}

std::unique_ptr<Attempt> Solver::follow_rewards(
    int sector, const std::shared_ptr<PoolSim>& sim, const std::vector<Reward>& route,
    RewardBudget& budget, std::optional<int64_t> floor) {
    const int leg_cap = budget.remaining() / 3;
    auto att = std::make_unique<Attempt>();
    att->entry = sim->fork();
    for (const auto& r : route) {
        const auto& st = att->entry->state();
        if (rewards().mask(st).hit & r.bit) continue;
        int tries = std::min(leg_cap, budget.remaining() / 2);
        if (tries < kMinLegTries) break;
        // Leave room for operating a bridge if a life cannot be reached directly.
        if (r.life && !att->approach.empty()) tries = std::min(kLifeDetourTries, tries);
        auto there = bodies_of(att->entry);
        auto guide = std::make_shared<Guide>(ways(there), r.at);
        auto leg = make_seeker(sector, there, att->entry, 0, false, guide, std::nullopt, r.bit);
        auto* hit = budget.search(*leg, tries, floor);
        if (hit && hit->sim && hit->state.checkpoints == st.checkpoints && !hit->state.finished) {
            append_path(*att, hit);
            att->entry = hit->sim->fork();
        }
        leg->close();
    }
    if (att->approach.empty()) return nullptr;
    const auto got = rewards().mask(att->entry->state());
    if (budget.remaining() > 0 && std::any_of(route.begin(), route.end(),
            [&](const Reward& r) { return !(got.hit & r.bit); })) {
        // Pairs of pushers may guard the return path to an uncollected life.
        const bool prev = pushers_at_hand_;
        pushers_at_hand_ = true;
        std::unique_ptr<Attempt> via;
        try {
            via = try_mechanisms(sector, bodies_of(att->entry), att->entry, budget.remaining(), false);
        } catch (...) {
            pushers_at_hand_ = prev;
            throw;
        }
        pushers_at_hand_ = prev;
        if (via) {
            budget.spent += via->prior_tries + (via->seeker ? via->seeker->tries : 0);
            if (via->goal) {
                via->approach.insert(via->approach.begin(), att->approach.begin(), att->approach.end());
                via->approach_labels.insert(via->approach_labels.begin(), att->approach_labels.begin(),
                                            att->approach_labels.end());
                if (!via->entry) via->entry = std::move(att->entry);
                return via;
            }
            via->close();
        }
    }
    // Retry without the flight penalty if the pickup left us on a lower floor.
    for (int i = 0; i < 2 && budget.remaining() > 0; ++i) {
        att->seeker = make_seeker(sector, bodies_of(att->entry), att->entry, 0, i != 0);
        const int tries = i ? budget.remaining() : std::min(budget.remaining(), kRetryTries);
        att->goal = budget.search(*att->seeker, tries, floor);
        if (att->goal) return att;
        att->seeker->close();
    }
    return nullptr;
}

} // namespace btk::autoplay
