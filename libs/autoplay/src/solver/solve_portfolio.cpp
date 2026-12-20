#include "solve_detail.hpp"
#include "btk/autoplay/goal_policy.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <unordered_set>
#include <utility>
#include <vector>

namespace btk::autoplay {

using solve_detail::fmt_g;

namespace {

std::string fmt_0f(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.0f", v == 0.0 ? 0.0 : v);
    return std::string(buf);
}

} // namespace

// ---------------------------------------------------------------------------
// Reporting, seeker factory, portfolio and retries
// ---------------------------------------------------------------------------

void Solver::report_failure(const Seeker& seeker, std::optional<int> sector) {
    if (seeker.nodes().empty()) return;
    std::vector<SeekNode*> nearest;
    nearest.reserve(seeker.nodes().size());
    for (const auto& [_, n] : seeker.nodes()) nearest.push_back(n);
    std::sort(nearest.begin(), nearest.end(), [](const SeekNode* a, const SeekNode* b) {
        return a->left < b->left;
    });
    const SeekNode* near = nearest[0];
    const auto& p = near->state.at;
    log_msg(
        "  no way in " + std::to_string(seeker.tries) + " tries: nearest " +
        fmt_0f(near->left) + " left at (" + fmt_0f(p.x) + ", " + fmt_0f(p.y) + ", " +
        fmt_0f(p.z) + ") as " + near->state.ball);
    (void)sector;
}

std::pair<std::set<int>, std::map<int, OscillatorInfo>> Solver::idle_motion(
    int sector, const btk::runtime::State& there, const std::shared_ptr<PoolSim>& sim) {
    std::set<int> body_ids;
    if (const auto& tb = there.bodies(); tb.has_value()) {
        for (const auto& [b, _] : *tb) body_ids.insert(b);
    }
    const auto key = std::make_pair(sector, body_ids);
    if (auto it = idle_cache_.find(key); it != idle_cache_.end()) return it->second;
    std::map<int, btk::runtime::BodyState> began;
    if (const auto& tb = there.bodies(); tb.has_value()) began = *tb;
    else if (const auto& sb = sim->state().bodies(); sb.has_value()) began = *sb;
    std::map<int, btk::runtime::BodyAxes> began_t;
    if (const auto& tt = there.turns(); tt.has_value()) began_t = *tt;
    else if (const auto& st = sim->state().turns(); st.has_value()) began_t = *st;
    auto res = Seeker::probe_idle_motion(sim, began, began_t);
    idle_cache_[key] = res;
    return res;
}

std::unique_ptr<Seeker> Solver::make_seeker(
    int sector,
    const btk::runtime::State& there,
    const std::shared_ptr<PoolSim>& sim,
    int n,
    bool retry,
    std::shared_ptr<Guide> custom_guide,
    std::optional<Objective> objective, uint64_t target) {
    sim->rebase();
    auto parts_map = loose(there);
    auto [restless, oscs] = idle_motion(sector, there, sim);
    SeekerConfig cfg;
    cfg.guide = custom_guide ? std::move(custom_guide) : guide(sector, there, retry);
    cfg.root_sim = sim;
    cfg.log = log_;
    cfg.seed = n + 1;
    cfg.mode = mode_;
    if (mode_ == TasMode::hr && !objective) {
        cfg.rewards = rewards();
        cfg.target = target;
    }
    cfg.bodies = there.bodies();
    cfg.turns = there.turns();
    cfg.greed = kGreeds[static_cast<std::size_t>(n) % kGreeds.size()];
    cfg.parts = parts_map;
    const auto& sws = bridge_switches();
    const auto& pus = pushers();
    for (const auto& [body, part] : parts_map) {
        if (auto sit = sws.find(part.name); sit != sws.end()) cfg.switches[body] = sit->second;
        if (auto pit = pus.find(part.name); pit != pus.end()) cfg.pushers[body] = pit->second;
    }
    cfg.objective = std::move(objective);
    cfg.restless = std::move(restless);
    cfg.oscillators = std::move(oscs);
    cfg.turn = turn_;
    cfg.at_once = at_once_;
    cfg.pipeline = pipeline_;
    cfg.ways_cache = &fitted_ways_cache_;
    cfg.early_stop = early_stop();
    return std::make_unique<Seeker>(std::move(cfg));
}

bool Solver::direct_route_possible(
    int sector, const btk::runtime::State& there, const btk::runtime::State& start) {
    auto g = guide(sector, there, true);
    g->start_from(start.at, start.ball);
    const auto steps = g->steps(start.at, start.ball, std::numeric_limits<double>::infinity());
    if (steps.empty() || g->remaining(start.at, start.ball) >= kNowhere) return false;
    const auto& kinds = g->ways().kinds;
    for (const auto& st : steps) {
        const auto& sk = kinds[st.kind_id];
        const StepTag base = (sk.tag == StepTag::Grade) ? sk.inner_tag : sk.tag;
        if (base == StepTag::Push || base == StepTag::Ride ||
            base == StepTag::BlockedLaunch || base == StepTag::BlockedLift ||
            base == StepTag::Unknown) {
            return false;
        }
    }
    return true;
}

std::unique_ptr<Attempt> Solver::portfolio(
    int sector,
    const btk::runtime::State& there,
    const std::shared_ptr<PoolSim>& sim,
    int tries,
    int seeds,
    bool at_checkpoint) {
    const bool prev_aids_help = aids_help_;
    const bool prev_at_hand_help = pushers_at_hand_help_;
    aids_help_ = false;
    pushers_at_hand_help_ = false;

    auto pm = pending_mechanisms(sector, there, sim->state());
    const bool mode = terrain_search_;
    const bool aids_on = aids_;
    const bool at_hand_on = pushers_at_hand_;
    const bool already_tried_mech = tried_mechs_.count({mode, aids_on, at_hand_on}) > 0;
    // Only the goal search is capped during a terrain probe. Each mechanism
    // variant already receives the full budget, including inline retries.
    auto search_mechanisms = [&](const PendingMechanisms* prepared = nullptr) -> std::unique_ptr<Attempt> {
        if (!tried_mechs_.emplace(mode, aids_, pushers_at_hand_).second) return nullptr;
        return try_mechanisms(sector, there, sim, tries, at_checkpoint, prepared);
    };
    bool tried_rolling = false;

    bool has_special_convoy = false;
    for (const auto& m : pm.pending) {
        if (std::holds_alternative<RideRaft>(m) ||
            std::holds_alternative<EscortChute>(m) ||
            std::holds_alternative<EscortConvoy>(m)) {
            has_special_convoy = true;
            break;
        }
    }

    if (!already_tried_mech && !pm.pending.empty() && tries >= 2 && !has_special_convoy &&
        direct_route_possible(sector, there, sim->state())) {
        tried_rolling = true;
        if (auto fast = try_direct(sector, there, sim, std::min(tries, kRetryTries))) {
            aids_help_ = prev_aids_help || aids_help_;
            pushers_at_hand_help_ = prev_at_hand_help || pushers_at_hand_help_;
            return fast;
        }
    }

    std::unique_ptr<Attempt> run;
    if (!already_tried_mech) run = search_mechanisms(&pm);
    const bool local_aids_help = aids_help_;
    bool local_at_hand_help = pushers_at_hand_help_;
    aids_help_ = prev_aids_help || local_aids_help;
    pushers_at_hand_help_ = prev_at_hand_help || local_at_hand_help;
    if (run) return run;

    if (aids_on && !already_tried_mech) {
        if (local_aids_help) {
            aids_ = false;
            try {
                log_msg("  retry mechanisms without stack and arm aids");
                run = search_mechanisms();
            } catch (...) {
                aids_ = true;
                throw;
            }
            aids_ = true;
            aids_help_ = prev_aids_help || local_aids_help;
            local_at_hand_help = local_at_hand_help || pushers_at_hand_help_;
            pushers_at_hand_help_ = prev_at_hand_help || local_at_hand_help;
            if (run) return run;
        }
        inline_no_aids_modes_.insert(mode);
    }

    if (!at_hand_on && !already_tried_mech) {
        if (local_at_hand_help) {
            if (!tried_rolling && tries >= 2) {
                tried_rolling = true;
                if (auto fast = try_direct(sector, there, sim, std::min(tries, kRetryTries))) {
                    return fast;
                }
            }
            pushers_at_hand_ = true;
            try {
                log_msg("  retry mechanisms pushing frames with the ball at hand");
                run = search_mechanisms();
                if (!run && aids_on && local_aids_help) {
                    aids_ = false;
                    try {
                        log_msg("  retry mechanisms without aids pushing with the ball at hand");
                        run = search_mechanisms();
                    } catch (...) {
                        aids_ = true;
                        throw;
                    }
                    aids_ = true;
                }
            } catch (...) {
                pushers_at_hand_ = false;
                throw;
            }
            pushers_at_hand_ = false;
            aids_help_ = prev_aids_help || local_aids_help;
            pushers_at_hand_help_ = prev_at_hand_help || local_at_hand_help;
            if (run) return run;
        }
        inline_at_hand_modes_.insert(mode);
    }

    if (!already_tried_mech) {
        if (auto mom = try_momentum(sector, there, sim, std::min(tries, kMomentumTries))) {
            return mom;
        }
    }

    const auto budget = goal_budget(tries, seeds, goal_cap_, probe_clipped_);
    if (budget.probe) probe_clipped_ = true;

    std::vector<std::unique_ptr<Seeker>> seekers;
    for (int n = 0; n < budget.initial_seeds; ++n) {
        seekers.push_back(make_seeker(sector, there, sim, budget.first_seed + n));
    }

    std::vector<ClimbHelix> helices_list;
    for (const auto& m : pm.pending) {
        if (std::holds_alternative<ClimbHelix>(m)) helices_list.push_back(std::get<ClimbHelix>(m));
    }
    std::unordered_set<SeekNode*> tried_hx;

    Seeker* selected = nullptr;
    auto close_others = [&]() {
        for (auto& sk : seekers) {
            if (sk && sk.get() != selected) sk->close();
        }
    };

    try {
        log_msg("== sector " + std::to_string(sector) + " as " + sim->state().ball + ": " +
                fmt_0f(seekers[0]->root()->left) + " to go");
        const auto& base_ways = seekers[0]->base_guide()->ways();
        const auto stages = goal_stages(budget, {
            .at_checkpoint = at_checkpoint,
            .mechanisms_tried = already_tried_mech,
            .blocked_terrain = base_ways.terrain_search && !base_ways.blockers.empty(),
            .has_helix = !helices_list.empty(),
        });
        Seeker* winner = nullptr;
        SeekNode* goal = nullptr;
        std::unordered_set<StateKey, StateKeyHash> tried_keys;
        for (const auto& stage : stages) {
            std::unique_ptr<Attempt> retry;
            switch (stage.action) {
            case GoalAction::seek:
                std::tie(winner, goal) = seek_in_turn(seekers, stage.limit);
                break;
            case GoalAction::helix:
                retry = finish_via_helix(sector, there, sim, seekers, helices_list, tries, tried_hx);
                break;
            case GoalAction::checkpoint:
                for (auto& sk : seekers) sk->close();
                if (!tried_rolling) retry = retry_rolling(sector, there, sim, stage.limit);
                if (!retry) retry = retry_checkpoint(sector, sim, stage.limit);
                break;
            case GoalAction::expand_seeds:
                for (int n = budget.initial_seeds; n < budget.total_seeds; ++n) {
                    seekers.push_back(make_seeker(sector, there, sim, n));
                }
                break;
            case GoalAction::retry_world:
                retry = retry_world(sector, there, seekers, tried_keys);
                break;
            }
            if (winner) break;
            if (retry) {
                close_others();
                return retry;
            }
        }
        if (!winner) {
            double best_l = std::numeric_limits<double>::infinity();
            for (auto& sk : seekers) {
                double ml = std::numeric_limits<double>::infinity();
                for (const auto& [_, n] : sk->nodes()) ml = std::min(ml, n->left);
                if (!winner || ml < best_l) { best_l = ml; winner = sk.get(); }
            }
        }
        if (seekers.size() > 1 && winner) {
            log_msg("  of " + std::to_string(seekers.size()) + " searches, seed " +
                    std::to_string(winner->seed()) + ": " + std::to_string(winner->tries) + " tries");
        }
        selected = winner;
        std::unique_ptr<Seeker> owned_winner;
        for (auto& sk : seekers) {
            if (sk.get() == selected) { owned_winner = std::move(sk); break; }
        }
        close_others();
        auto att = std::make_unique<Attempt>();
        att->seeker = std::move(owned_winner);
        att->goal = goal;
        return att;
    } catch (...) {
        close_others();
        throw;
    }
}

std::unique_ptr<Attempt> Solver::try_direct(
    int sector, const btk::runtime::State& there, const std::shared_ptr<PoolSim>& sim, int tries) {
    if (tries <= 0) return nullptr;
    auto att = std::make_unique<Attempt>();
    att->seeker = make_seeker(sector, there, sim, 0);
    try {
        log_msg("== sector " + std::to_string(sector) + " as " + sim->state().ball + ": " +
                fmt_0f(att->seeker->root()->left) + " to go (direct)");
        att->goal = att->seeker->seek(tries);
        if (att->goal != nullptr) return att;
        att->close();
    } catch (...) {
        att->close();
        throw;
    }
    return retry_rolling(sector, there, sim, tries);
}

std::unique_ptr<Attempt> Solver::try_momentum(
    int sector, const btk::runtime::State& there, const std::shared_ptr<PoolSim>& sim, int tries) {
    if (sim->state().ball != "Stone" || tries <= 0) return nullptr;
    auto mom_ways = ways(there)->with_momentum();
    if (!mom_ways.has_value()) return nullptr;
    auto mw = std::make_shared<Ways>(std::move(*mom_ways));
    const auto goal_pt = ground().marks.at(goals()[static_cast<std::size_t>(sector - 1)]);
    auto g = std::make_shared<Guide>(mw, goal_pt);
    auto att = std::make_unique<Attempt>();
    att->seeker = make_seeker(sector, there, sim, 0, false, g);
    try {
        bool uses_mom = false;
        const auto& kinds = mw->kinds;
        for (const auto& st : g->steps(sim->state().at, sim->state().ball, std::numeric_limits<double>::infinity())) {
            if (kinds[st.kind_id].tag == StepTag::Momentum) { uses_mom = true; break; }
        }
        if (!uses_mom) { att->close(); return nullptr; }
        log_msg("== sector " + std::to_string(sector) + " as " + sim->state().ball + ": looking for a run-up");
        att->goal = att->seeker->seek(tries);
        if (att->goal != nullptr) return att;
        att->close();
        return nullptr;
    } catch (...) {
        att->close();
        throw;
    }
}

std::pair<Seeker*, SeekNode*> Solver::seek_in_turn(
    std::vector<std::unique_ptr<Seeker>>& seekers, int tries) {
    while (true) {
        bool any = false;
        for (auto& sk : seekers) {
            if (sk->tries < tries && sk->has_queue()) {
                any = true;
                if (SeekNode* came = sk->seek(std::min(tries, sk->tries + kPortfolioSlice))) {
                    return {sk.get(), came};
                }
            }
        }
        if (!any) return {nullptr, nullptr};
    }
}

std::unique_ptr<Attempt> Solver::retry_world(
    int sector,
    const btk::runtime::State& there,
    std::vector<std::unique_ptr<Seeker>>& seekers,
    std::unordered_set<StateKey, StateKeyHash>& tried) {
    struct Cand { int opened; SeekNode* node; Seeker* parent; };
    std::vector<Cand> cands;
    for (auto& sk : seekers) {
        std::set<int> blockers;
        const auto& bnames = sk->base_guide()->ways().blockers;
        for (const auto& [b, p] : sk->parts()) {
            if (bnames.count(p.name)) blockers.insert(b);
        }
        for (const auto& [_, node] : sk->nodes()) {
            if (tried.count(node->key) || std::abs(node->state.velocity.y) >= 0.05) continue;
            int opened = 0;
            for (const auto& me : node->key.moved.entries) {
                if (blockers.count(me.body) && me.tag != MovedEntry::Tag::Gone) ++opened;
            }
            if (opened > 0) cands.push_back({opened, node, sk.get()});
        }
    }
    if (cands.empty()) return nullptr;
    auto best_it = std::min_element(cands.begin(), cands.end(), [](const Cand& a, const Cand& b) {
        if (a.opened != b.opened) return a.opened > b.opened;
        if (a.node->left != b.node->left) return a.node->left < b.node->left;
        return a.node->state.frame < b.node->state.frame;
    });
    tried.insert(best_it->node->key);
    auto branch = best_it->parent->sim_of_node(best_it->node)->fork();
    auto gbook = std::make_shared<Book>();
    gbook->ground_bias = true;
    const auto& base = best_it->parent->base_guide();
    auto g = std::make_shared<Guide>(base->shared_ways(), base->goal(), gbook, base->flight_doubt());

    int total_prior = 0;
    for (const auto& sk : seekers) total_prior += sk->tries;
    auto att = std::make_unique<Attempt>();
    try {
        att->seeker = make_seeker(sector, there, branch, best_it->parent->seed() - 1, false, g);
        att->approach = node_commands(best_it->node);
        att->approach_labels = node_labels(best_it->node);
        att->entry = branch;
        att->prior_tries = total_prior;
        log_msg("  retry from a state with moved obstacles");
        att->goal = att->seeker->seek(kRetryTries);
        if (att->goal != nullptr) return att;
        att->close();
        return nullptr;
    } catch (...) {
        if (att->entry) att->close();
        else branch->close();
        throw;
    }
}

std::unique_ptr<Attempt> Solver::retry_rolling(
    int sector, const btk::runtime::State& there, const std::shared_ptr<PoolSim>& sim, int tries) {
    log_msg("  retry from the rolling checkpoint without the estimated flight penalty");
    auto att = std::make_unique<Attempt>();
    att->seeker = make_seeker(sector, there, sim, 0, true);
    try {
        att->goal = att->seeker->seek(tries);
        if (att->goal != nullptr) return att;
        att->close();
        return nullptr;
    } catch (...) {
        att->close();
        throw;
    }
}

std::unique_ptr<Attempt> Solver::retry_checkpoint(
    int sector, const std::shared_ptr<PoolSim>& sim, int tries) {
    const auto cp = ground().marks.at(goals()[static_cast<std::size_t>(sector - 2)]);
    std::vector<std::string> approach{"steer " + std::to_string(kStopFrames) + " 0 " + fmt_g(cp.x) + "," + fmt_g(cp.z)};
    const auto before = sim->state();
    auto settled = sim->fork();
    auto moved_on = [&]() {
        const auto& st = settled->state();
        return st.deaths != before.deaths || st.checkpoints != before.checkpoints || st.finished;
    };
    try {
        settled->run(approach[0]);
        const int wait = before.frame + kSwapFrames - settled->state().frame;
        if (wait > 0 && !moved_on()) {
            approach.push_back("step " + std::to_string(wait) + " 0");
            settled->run(approach.back());
        }
        if (moved_on() || settled->state().ball.empty()) {
            settled->close();
            return nullptr;
        }
        log_msg("  retry from the settled checkpoint without the estimated flight penalty");
        auto att = std::make_unique<Attempt>();
        att->seeker = make_seeker(sector, bodies_of(settled), settled, 0, true);
        att->approach = std::move(approach);
        att->approach_labels = {"settle at checkpoint"};
        att->entry = settled;
        att->goal = att->seeker->seek(tries);
        if (att->goal != nullptr) return att;
        att->close();
        return nullptr;
    } catch (...) {
        settled->close();
        throw;
    }
}

} // namespace btk::autoplay
