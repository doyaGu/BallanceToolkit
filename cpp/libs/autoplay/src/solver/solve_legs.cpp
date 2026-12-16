#include "solve_detail.hpp"
#include "btk/autoplay/goal_policy.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <optional>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

namespace btk::autoplay {

using solve_detail::Clock;
using solve_detail::elapsed_sec;
using solve_detail::select_sector_frontier;

namespace {

std::string fmt_1f(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.1f", v == 0.0 ? 0.0 : v);
    return std::string(buf);
}

} // namespace

// ---------------------------------------------------------------------------
// Terrain fallback & leg search
// ---------------------------------------------------------------------------

bool Solver::prefer_regular(int sector, const std::shared_ptr<PoolSim>& sim) {
    const auto& start = sim->state();
    auto g = guide(sector, bodies_of(sim));
    g->start_from(start.at, start.ball);
    const double cost = g->remaining(start.at, start.ball);
    if (cost < kRegularCostRatio * btk::core::v_dist(start.at, g->goal())) return false;
    auto reg_w = std::make_shared<Ways>(g->ways().regular());
    Guide reg(reg_w, g->goal(), book_);
    reg.start_from(start.at, start.ball);
    return kRegularCostRatio * reg.remaining(start.at, start.ball) < cost;
}

template <typename Fn>
auto Solver::with_terrain_fallback(
    int sector,
    const std::shared_ptr<PoolSim>& sim,
    bool at_checkpoint,
    Fn&& search,
    std::optional<int> probe_tries) {
    using Ret = decltype(search());
    auto is_nonempty = [](const Ret& r) -> bool {
        if constexpr (std::is_same_v<Ret, std::optional<std::pair<Leg, std::shared_ptr<PoolSim>>>>) {
            return r.has_value();
        } else {
            return !r.empty();
        }
    };

    sim->rebase();
    const bool saved_ts = terrain_search_;
    bool preferred = saved_ts;
    if (saved_ts && at_checkpoint && prefer_regular(sector, sim)) {
        preferred = false;
        log_msg("  prefer regular terrain guidance for this sector");
    }
    pushers_at_hand_help_ = aids_help_ = false;
    inline_no_aids_modes_.clear();
    inline_at_hand_modes_.clear();
    tried_mechs_.clear();
    goal_cap_.reset();
    probe_clipped_ = false;

    auto run_passes = [&](const std::vector<bool>& modes) -> Ret {
        for (std::size_t idx = 0; idx < modes.size(); ++idx) {
            const bool mode = modes[idx];
            terrain_search_ = mode;
            if (idx > 0 || mode != preferred) {
                log_msg(mode ? "  retry with slope and mechanism guidance"
                             : "  retry with regular terrain guidance");
            }
            auto found = search();
            if (is_nonempty(found)) return found;
        }
        return Ret{};
    };

    auto restore = [&]() {
        pushers_at_hand_ = aids_ = false;
        inline_no_aids_modes_.clear();
        inline_at_hand_modes_.clear();
        tried_mechs_.clear();
        goal_cap_.reset();
        probe_clipped_ = false;
        terrain_search_ = saved_ts || terrain_search_;
    };

    try {
        aids_ = true;
        if (probe_tries.has_value() && *probe_tries > 0) {
            goal_cap_ = *probe_tries;
            auto found = run_passes({preferred, !preferred});
            goal_cap_.reset();
            if (is_nonempty(found)) { restore(); return found; }
            if (probe_clipped_) {
                inline_no_aids_modes_.clear();
                inline_at_hand_modes_.clear();
                found = run_passes({preferred, !preferred});
                if (is_nonempty(found)) { restore(); return found; }
            }
        } else {
            auto found = run_passes({preferred, !preferred});
            if (is_nonempty(found)) { restore(); return found; }
        }
        aids_ = false;
        if (aids_help_) {
            std::vector<bool> missing;
            for (bool m : {preferred, !preferred}) {
                if (!inline_no_aids_modes_.count(m)) missing.push_back(m);
            }
            if (!missing.empty()) {
                log_msg("  retry without the stack and arm aids");
                auto found = run_passes(missing);
                if (is_nonempty(found)) { restore(); return found; }
            }
        }
        terrain_search_ = preferred;
        if (pushers_at_hand_help_ && !inline_at_hand_modes_.count(preferred)) {
            pushers_at_hand_ = true;
            log_msg("  retry pushing frames with the ball at hand");
            auto found = search();
            restore();
            return found;
        }
        restore();
        return Ret{};
    } catch (...) {
        restore();
        throw;
    }
}

std::unique_ptr<Attempt> Solver::run_sector_attempt(
    int sector,
    const btk::runtime::State& there,
    const std::shared_ptr<PoolSim>& sim,
    int tries,
    int seeds,
    int again,
    bool at_checkpoint) {
    if (again == 0) {
        if (mode_ == TasMode::hr && sim->state().pickups) {
            if (auto planned = collect_sector(sector, sim, tries, seeds)) return planned;
        }
        return portfolio(sector, there, sim, tries, std::max(1, seeds), at_checkpoint);
    }
    auto att = std::make_unique<Attempt>();
    att->seeker = make_seeker(sector, there, sim, seeds + again);
    try {
        att->goal = att->seeker->seek(tries);
        return att;
    } catch (...) {
        att->close();
        throw;
    }
}

SeekNode* Solver::race_goal(Attempt& attempt, bool do_race) {
    SeekNode* goal = attempt.goal;
    if (do_race && goal != attempt.seeker->root()) {
        const int budget = std::min(kMaxRaceTries, std::max(kRaceTries, (attempt.seeker->tries * 3) / 2));
        for (int r = 0; r < kRaces; ++r) {
            const int before = goal->state.frame;
            goal = attempt.seeker->race(goal, budget);
            attempt.goal = goal;
            if (before - goal->state.frame < kRaceGain) break;
        }
    }
    return goal;
}

std::vector<std::pair<Leg, std::shared_ptr<PoolSim>>> Solver::find_leg_candidates(
    int sector,
    const std::shared_ptr<PoolSim>& sim,
    bool at_checkpoint,
    int keep_k,
    const std::optional<std::pair<double, double>>& next_dir,
    const SolveOptions& opts) {
    if (at_checkpoint && !sim->state().ball.empty()) {
        auto tit = sector_templates_.find({sector, sim->state().ball});
        if (tit != sector_templates_.end()) {
            std::vector<std::pair<Leg, btk::runtime::State>> matched;
            for (const auto& item : tit->second) {
                if (std::abs(sim->state().speed() - item.second.speed()) < 0.20) matched.push_back(item);
            }
            if (!matched.empty()) {
                auto trans = transplant_leg_candidates(
                    sector, sim, matched, keep_k, next_dir, opts.sure && keep_k == 1);
                if (!trans.empty()) return trans;
            }
        }
    }
    if (keep_k <= 1) {
        auto found = find_leg(sector, sim, at_checkpoint, opts);
        if (!found.has_value()) return {};
        std::vector<std::pair<Leg, std::shared_ptr<PoolSim>>> out;
        out.push_back(std::move(*found));
        return out;
    }
    std::optional<int> pt = (opts.tries > kTerrainProbeTries) ? std::optional<int>(kTerrainProbeTries) : std::nullopt;
    return with_terrain_fallback(sector, sim, at_checkpoint, [&]() {
        return search_leg_many(sector, sim, at_checkpoint, keep_k, next_dir, opts);
    }, pt);
}

std::vector<std::pair<Leg, std::shared_ptr<PoolSim>>> Solver::search_leg_many(
    int sector,
    const std::shared_ptr<PoolSim>& sim,
    bool at_checkpoint,
    int keep_k,
    const std::optional<std::pair<double, double>>& next_dir,
    const SolveOptions& opts) {
    const auto began = Clock::now();
    const auto there = bodies_of(sim);
    std::vector<SectorCandidate> collected;
    std::unique_ptr<Attempt> failure_att;

    try {
        for (int again = 0; again < std::max(1, opts.again_times); ++again) {
            auto att = run_sector_attempt(sector, there, sim, opts.tries, opts.seeds, again, at_checkpoint);
            try {
                book_->save();
                if (att->goal == nullptr) {
                    if (!failure_att) failure_att = std::move(att);
                    else att->close();
                    continue;
                }
                att->seeker->set_goal_pool(keep_k);
                auto exits = make_legs(sector, sim->state(), *att, opts.race, opts.shorten, keep_k, next_dir);
                auto& [best_leg, best_node] = exits[0];
                if (opts.sure) best_leg.sure = att->seeker->sure(best_node, kSureOf);
                best_leg.seconds = elapsed_sec(began);
                log_msg(
                    "  try " + std::to_string(again + 1) + ": " + std::to_string(best_leg.frames) +
                    " frames (found: " + std::to_string(best_leg.found) + ", raced: " +
                    std::to_string(best_leg.raced) + ", " + std::to_string(exits.size()) +
                    " exits); " + std::to_string(best_leg.tries) + " tries");
                for (auto& [leg_i, node_i] : exits) {
                    leg_i.seconds = elapsed_sec(began);
                    auto game_i = att->take_goal_game(node_i);
                    const auto gst = game_i->state();
                    collected.push_back(SectorCandidate{{std::move(leg_i)}, std::move(game_i), gst.frame, gst.finished, gst});
                }
                att->close();
            } catch (...) {
                if (att) att->close();
                throw;
            }
        }
        if (collected.empty()) {
            if (failure_att && failure_att->seeker) {
                report_failure(*failure_att->seeker, sector);
                failure_att->close();
            }
            return {};
        }
        if (failure_att) failure_att->close();
        auto kept = select_sector_frontier(collected, keep_k, next_dir, nullptr, mode_);
        std::vector<std::pair<Leg, std::shared_ptr<PoolSim>>> out;
        for (auto& cand : kept) {
            out.emplace_back(std::move(cand.legs[0]), std::move(cand.sim));
        }
        return out;
    } catch (...) {
        if (failure_att) failure_att->close();
        for (auto& c : collected) c.close();
        throw;
    }
}

std::vector<std::pair<Leg, SeekNode*>> Solver::make_legs(
    int sector,
    const btk::runtime::State& start,
    Attempt& attempt,
    bool do_race,
    bool do_shorten,
    int keep_k,
    const std::optional<std::pair<double, double>>& next_dir) {
    Seeker& seeker = *attempt.seeker;
    SeekNode* goal = attempt.goal;
    const int found = goal->state.frame - start.frame;
    goal = race_goal(attempt, do_race);
    const int raced = goal->state.frame - start.frame;

    auto selected = seeker.select_exits(keep_k, next_dir);
    if (selected.empty()) {
        selected.push_back(goal);
    } else if (std::find(selected.begin(), selected.end(), goal) == selected.end()) {
        selected.insert(selected.begin(), goal);
        if (static_cast<int>(selected.size()) > keep_k) selected.resize(static_cast<std::size_t>(keep_k));
    }
    if (do_shorten) {
        std::unordered_set<SeekNode*> keep_nodes(selected.begin(), selected.end());
        seeker.close(goal, keep_nodes);
        std::vector<SeekNode*> shortened;
        for (SeekNode* node : selected) {
            SeekNode* shorter = seeker.shorten(node);
            if (shorter->state.frame < node->state.frame) {
                if (node->sim) { node->sim->close(); node->sim.reset(); }
                shortened.push_back(shorter);
            } else {
                if (shorter != node && shorter->sim) { shorter->sim->close(); shorter->sim.reset(); }
                shortened.push_back(node);
            }
        }
        selected = std::move(shortened);
    } else {
        std::unordered_set<SeekNode*> keep_nodes(selected.begin(), selected.end());
        seeker.close(selected[0], keep_nodes);
    }
    std::sort(selected.begin(), selected.end(), [this](const SeekNode* a, const SeekNode* b) {
        return better_run(mode_, a->state, b->state);
    });
    attempt.goal = selected[0];
    attempt.extra_goals.assign(selected.begin() + 1, selected.end());
    std::vector<std::pair<Leg, SeekNode*>> out;
    for (SeekNode* node : selected) {
        auto cmds = attempt.approach;
        auto nc = node_commands(node);
        cmds.insert(cmds.end(), nc.begin(), nc.end());
        auto lbls = attempt.approach_labels;
        auto nl = node_labels(node);
        lbls.insert(lbls.end(), nl.begin(), nl.end());
        out.emplace_back(
            Leg{sector, start.ball, std::move(cmds), std::move(lbls),
                node->state.frame - start.frame, attempt.prior_tries + seeker.tries,
                0.0, found, raced, std::nullopt},
            node);
    }
    return out;
}

std::optional<std::pair<Leg, std::shared_ptr<PoolSim>>> Solver::find_leg(
    int sector,
    const std::shared_ptr<PoolSim>& sim,
    bool at_checkpoint,
    const SolveOptions& opts) {
    std::optional<int> pt = (opts.tries > kTerrainProbeTries) ? std::optional<int>(kTerrainProbeTries) : std::nullopt;
    return with_terrain_fallback(sector, sim, at_checkpoint, [&]() {
        return search_leg(sector, sim, at_checkpoint, opts);
    }, pt);
}

std::optional<std::pair<Leg, std::shared_ptr<PoolSim>>> Solver::search_leg(
    int sector,
    const std::shared_ptr<PoolSim>& sim,
    bool at_checkpoint,
    const SolveOptions& opts) {
    const auto began = Clock::now();
    const auto there = bodies_of(sim);
    std::unique_ptr<Attempt> best_att;
    Leg best_leg;
    std::unique_ptr<Attempt> failure_att;

    try {
        for (int again = 0; again < std::max(1, opts.again_times); ++again) {
            auto att = run_sector_attempt(sector, there, sim, opts.tries, opts.seeds, again, at_checkpoint);
            try {
                book_->save();
                if (att->goal == nullptr) {
                    if (!failure_att) failure_att = std::move(att);
                    else att->close();
                    continue;
                }
                Leg leg = make_leg(sector, sim->state(), *att, opts.race, opts.shorten);
                log_msg(
                    "  try " + std::to_string(again + 1) + ": " + std::to_string(leg.frames) +
                    " frames (found: " + std::to_string(leg.found) + ", raced: " +
                    std::to_string(leg.raced) + "); " + std::to_string(leg.tries) + " tries");
                if (!best_att || better_run(mode_, att->goal->state, best_att->goal->state)) {
                    if (best_att) best_att->close();
                    best_att = std::move(att);
                    best_leg = std::move(leg);
                } else {
                    att->close();
                }
            } catch (...) {
                if (att) att->close();
                throw;
            }
        }
        if (!best_att) {
            if (failure_att && failure_att->seeker) {
                report_failure(*failure_att->seeker, sector);
                failure_att->close();
            }
            return std::nullopt;
        }
        if (failure_att) failure_att->close();
        if (opts.sure) {
            best_leg.sure = best_att->seeker->sure(best_att->goal, kSureOf);
        }
        best_leg.seconds = elapsed_sec(began);
        std::string msg = "  " + std::to_string(best_leg.frames) + " frames (found: " +
            std::to_string(best_leg.found) + ", raced: " + std::to_string(best_leg.raced) +
            ") in " + std::to_string(best_leg.labels.size()) + " steps; " +
            std::to_string(best_leg.tries) + " tries, " + fmt_1f(best_leg.seconds) + " s";
        if (best_leg.sure.has_value()) {
            msg += "; sure " + std::to_string(*best_leg.sure) + " of " + std::to_string(kSureOf);
        }
        log_msg(msg);
        auto game = best_att->take_game();
        best_att->close();
        return std::make_pair(std::move(best_leg), std::move(game));
    } catch (...) {
        if (failure_att) failure_att->close();
        if (best_att) best_att->close();
        throw;
    }
}

Leg Solver::make_leg(
    int sector,
    const btk::runtime::State& start,
    Attempt& attempt,
    bool do_race,
    bool do_shorten) {
    Seeker& seeker = *attempt.seeker;
    SeekNode* goal = attempt.goal;
    const int found = goal->state.frame - start.frame;
    goal = race_goal(attempt, do_race);
    const int raced = goal->state.frame - start.frame;
    if (do_shorten) {
        seeker.close();
        SeekNode* shorter = seeker.shorten(goal);
        if (shorter != goal && goal->sim) {
            goal->sim->close();
            goal->sim.reset();
        }
        attempt.goal = goal = shorter;
    }
    auto cmds = attempt.approach;
    auto nc = node_commands(goal);
    cmds.insert(cmds.end(), nc.begin(), nc.end());
    auto lbls = attempt.approach_labels;
    auto nl = node_labels(goal);
    lbls.insert(lbls.end(), nl.begin(), nl.end());
    return Leg{
        sector, start.ball, std::move(cmds), std::move(lbls),
        goal->state.frame - start.frame, attempt.prior_tries + seeker.tries,
        0.0, found, raced, std::nullopt,
    };
}

} // namespace btk::autoplay
