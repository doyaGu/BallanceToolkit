#include "solve_detail.hpp"

#include <algorithm>
#include <array>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace btk::autoplay {

using solve_detail::fmt_2f;
using solve_detail::select_sector_frontier;

// ---------------------------------------------------------------------------
// Main solve() & sector beam DP
// ---------------------------------------------------------------------------

Solution Solver::solve(const SolveOptions& opts) {
    Solution sol;
    sol.level_nmo = level_path();
    sol.official_level = official_level_;
    if (opts.tries == 0) {
        sol.missed.push_back(opts.first);
        return sol;
    }
    const int beam_width = std::max(1, opts.sector_beam.value_or(sector_beam_));
    const std::string ball = start_ball();
    auto sim = start_sim(opts.first, ball);
    if (mode_ != TasMode::frames) require_energy(sim->state());
    sol.opening = sim->opening();
    sol.frame = sim->state().frame;
    sol.final_state = sim->state();

    const int end = opts.last.value_or(static_cast<int>(goals().size()));
    multi_sector_ = end > opts.first;
    dp_min_sector_ = opts.first;

    try {
        if (beam_width > 1) {
            auto opening = std::move(sim);
            return solve_sector_beam(std::move(sol), std::move(opening), ball, opts.first, end, beam_width, opts);
        }
        terrain_search_ = true;
        terrain_search_ = (opts.first <= end) && needs_material_change(opts.first, sim);
        for (int index = opts.first; index <= end; ++index) {
            const bool at_cp = !sol.legs.empty() && sol.legs.back().sector == index - 1;
            auto found = find_leg(index, sim, at_cp, opts);
            if (!found.has_value()) {
                sol.missed.push_back(index);
                if (!opts.on || index == end) break;
                const std::string held = sim->state().ball.empty() ? ball : sim->state().ball;
                sim->close();
                sim = start_sim(index + 1, held);
                continue;
            }
            auto& [leg, next_game] = *found;
            if (next_game != sim) {
                sim->close();
                sim = std::move(next_game);
            }
            sol.legs.push_back(std::move(leg));
            sol.finished = sim->state().finished;
            sol.frame = sim->state().frame;
            sol.final_state = sim->state();
        }
    } catch (...) {
        if (sim) sim->close();
        throw;
    }
    if (sim) sim->close();
    return sol;
}

Solution Solver::solve_sector_beam(
    Solution solution,
    std::shared_ptr<PoolSim> sim,
    const std::string& ball,
    int first,
    int end,
    int beam_width,
    const SolveOptions& opts) {
    std::vector<SectorCandidate> frontier;
    frontier.push_back(SectorCandidate{{}, sim, sim->state().frame, sim->state().finished, sim->state()});
    std::vector<SectorCandidate> next_frontier;
    std::optional<SectorCandidate> prev_backup;
    int prev_backup_sector = 0;
    goal_ball_overrides_.clear();

    auto cleanup = [&]() {
        goal_ball_overrides_.clear();
        sector_templates_.clear();
        if (prev_backup.has_value()) prev_backup->close();
        for (auto& c : frontier) c.close();
        for (auto& c : next_frontier) c.close();
    };

    try {
        terrain_search_ = true;
        terrain_search_ = (first <= end) && needs_material_change(first, sim);
        for (int sector = first; sector <= end; ++sector) {
            const bool is_last = (sector == end);
            const int keep_k = is_last ? 1 : beam_width;
            const auto ndir = is_last ? std::nullopt : next_sector_dir(sector);
            next_frontier.clear();
            sector_templates_.clear();

            std::optional<SectorCandidate> cur_backup;
            if (!is_last && !frontier.empty()) {
                auto preferred = std::min_element(frontier.begin(), frontier.end(),
                    [this](const auto& a, const auto& b) { return better_run(mode_, a.final_state, b.final_state); });
                if (preferred->sim) {
                    cur_backup = SectorCandidate{
                        preferred->legs, preferred->sim->fork(),
                        preferred->frame, preferred->finished, preferred->final_state,
                    };
                }
            }
            std::set<std::string> tried_entry_balls;
            for (const auto& c : frontier) {
                if (!c.final_state.ball.empty()) tried_entry_balls.insert(c.final_state.ball);
            }

            for (std::size_t ei = 0; ei < frontier.size(); ++ei) {
                auto& entry = frontier[ei];
                if (mode_ == TasMode::frames && !opts.race && is_last && !next_frontier.empty()) {
                    entry.close();
                    continue;
                }
                const bool at_cp = !entry.legs.empty() && entry.legs.back().sector == sector - 1;
                if (mode_ == TasMode::frames && !opts.race && !next_frontier.empty() && !entry.final_state.ball.empty()) {
                    bool dup = false;
                    for (const auto& c : next_frontier) {
                        if (c.final_state.ball == entry.final_state.ball) { dup = true; break; }
                    }
                    if (dup) { entry.close(); continue; }
                }
                if (frontier.size() > 1) {
                    log_msg(
                        "  sector " + std::to_string(sector) + " beam entry " +
                        std::to_string(ei + 1) + "/" + std::to_string(frontier.size()) +
                        ": frame " + std::to_string(entry.frame) + ", speed " +
                        fmt_2f(entry.final_state.speed()) + ", ball " + entry.final_state.ball);
                }
                std::vector<std::pair<Leg, std::shared_ptr<PoolSim>>> exits;
                try {
                    exits = find_leg_candidates(sector, entry.sim, at_cp, keep_k, ndir, opts);
                } catch (...) {
                    entry.close();
                    throw;
                }
                entry.close();
                if (!exits.empty() && !entry.final_state.ball.empty()) {
                    auto& bucket = sector_templates_[{sector, entry.final_state.ball}];
                    for (const auto& [leg, _] : exits) {
                        if (!leg.commands.empty()) bucket.emplace_back(leg, entry.final_state);
                    }
                    std::sort(bucket.begin(), bucket.end(), [](const auto& a, const auto& b) {
                        return a.first.frames < b.first.frames;
                    });
                    if (bucket.size() > 3) bucket.resize(3);
                }
                for (auto& [leg, ng] : exits) {
                    auto legs = entry.legs;
                    legs.push_back(std::move(leg));
                    const auto st = ng->state();
                    next_frontier.push_back(SectorCandidate{
                        std::move(legs), std::move(ng), st.frame, st.finished, st});
                }
            }

            if (next_frontier.empty() && prev_backup.has_value() && prev_backup_sector == sector - 1) {
                next_frontier = backtrack_sector_ball(sector, *prev_backup, tried_entry_balls, keep_k, ndir, opts);
            }
            if (prev_backup.has_value()) {
                prev_backup->close();
                prev_backup.reset();
            }
            if (next_frontier.empty()) {
                if (cur_backup.has_value()) cur_backup->close();
                solution.missed.push_back(sector);
                if (!opts.on || is_last) break;
                auto best_prev = std::min_element(frontier.begin(), frontier.end(),
                    [this](const auto& a, const auto& b) { return better_run(mode_, a.final_state, b.final_state); });
                const std::string held = best_prev->final_state.ball.empty() ? ball : best_prev->final_state.ball;
                auto prev_legs = best_prev->legs;
                for (auto& c : frontier) c.close();
                auto fresh = start_sim(sector + 1, held);
                const auto fst = fresh->state();
                frontier.clear();
                frontier.push_back(SectorCandidate{std::move(prev_legs), std::move(fresh), fst.frame, fst.finished, fst});
                continue;
            }
            for (auto& c : frontier) c.close();
            const std::size_t total_exits = next_frontier.size();
            const std::array<TransitionCost, 3>* ball_rank = nullptr;
            if (!is_last) {
                if (const auto* plan = ball_plan(std::min(sector, dp_min_sector_))) {
                    if (auto rit = plan->tail_value.find(sector + 1); rit != plan->tail_value.end()) {
                        ball_rank = &rit->second;
                    }
                }
            }
            frontier = select_sector_frontier(next_frontier, keep_k, ndir, ball_rank, mode_);
            next_frontier.clear();

            if (cur_backup.has_value()) {
                std::set<int> allowed_cur = sector_goal_balls(sector).value_or(std::set<int>{0, 1, 2});
                std::set<int> got_balls;
                for (const auto& c : frontier) {
                    const int b = ball_to_lex(c.final_state.ball);
                    if (b >= 0) got_balls.insert(b);
                }
                bool missing_ball = false;
                for (int b : allowed_cur) if (!got_balls.count(b)) { missing_ball = true; break; }
                if (missing_ball) {
                    prev_backup = std::move(cur_backup);
                    prev_backup_sector = sector;
                } else {
                    cur_backup->close();
                }
            }
            if (keep_k > 1 && total_exits > 1 && !frontier.empty()) {
                double top_v = 0.0;
                for (const auto& c : frontier) top_v = std::max(top_v, c.final_state.speed());
                log_msg(
                    "  sector " + std::to_string(sector) + " beam: kept " +
                    std::to_string(frontier.size()) + "/" + std::to_string(total_exits) +
                    " exits (best frame " + std::to_string(frontier[0].frame) +
                    ", top speed " + fmt_2f(top_v) + ")");
            }
        }
        if (!frontier.empty()) {
            auto winner = std::min_element(frontier.begin(), frontier.end(),
                [this](const auto& a, const auto& b) { return better_run(mode_, a.final_state, b.final_state); });
            solution.legs = winner->legs;
            solution.finished = winner->finished;
            solution.frame = winner->frame;
            solution.final_state = winner->final_state;
        }
    } catch (...) {
        cleanup();
        throw;
    }
    cleanup();
    return solution;
}

std::vector<SectorCandidate> Solver::backtrack_sector_ball(
    int sector,
    const SectorCandidate& prev_entry,
    const std::set<std::string>& tried_balls,
    int keep_k,
    const std::optional<std::pair<double, double>>& next_dir,
    const SolveOptions& opts) {
    const int prev_sec = sector - 1;
    if (!prev_entry.sim || prev_sec < 1) return {};
    const auto allowed = sector_goal_balls(prev_sec).value_or(std::set<int>{0, 1, 2});
    const auto* plan = ball_plan(std::min(prev_sec, dp_min_sector_));
    const std::array<TransitionCost, 3>* tail = nullptr;
    if (plan) {
        if (auto tit = plan->tail_value.find(sector); tit != plan->tail_value.end()) tail = &tit->second;
    }
    std::vector<int> alts;
    for (int b : allowed) {
        if (!tried_balls.count(std::string(kBallsLex[static_cast<std::size_t>(b)]))) alts.push_back(b);
    }
    std::sort(alts.begin(), alts.end(), [&](int a, int b) {
        const TransitionCost ca = tail ? (*tail)[static_cast<std::size_t>(a)] : TransitionCost{999, 1e30};
        const TransitionCost cb = tail ? (*tail)[static_cast<std::size_t>(b)] : TransitionCost{999, 1e30};
        if (ca < cb) return true;
        if (cb < ca) return false;
        return a < b;
    });
    if (alts.empty()) return {};

    const auto prev_goal = ground().marks.at(goals()[static_cast<std::size_t>(prev_sec - 1)]);
    auto prev_ways = ways(bodies_of(prev_entry.sim));
    const bool prev_at_cp = !prev_entry.legs.empty() && prev_entry.legs.back().sector == prev_sec - 1;
    const auto prev_dir = next_sector_dir(prev_sec);

    for (int alt_bidx : alts) {
        Guide chk(prev_ways, prev_goal, nullptr, kFlightDoubt, alt_bidx);
        chk.start_from(prev_entry.sim->state().at, prev_entry.sim->state().ball);
        if (chk.remaining(prev_entry.sim->state().at, prev_entry.sim->state().ball) >= kNowhere) continue;
        const std::string alt_name(kBallsLex[static_cast<std::size_t>(alt_bidx)]);
        log_msg("  backtrack sector " + std::to_string(prev_sec) + " for exit ball " + alt_name +
                " to retry sector " + std::to_string(sector));
        auto branch = prev_entry.sim->fork();
        std::vector<std::pair<Leg, std::shared_ptr<PoolSim>>> alt_exits;
        try {
            goal_ball_overrides_[prev_sec] = {alt_bidx};
            alt_exits = find_leg_candidates(prev_sec, branch, prev_at_cp, 1, prev_dir, opts);
            goal_ball_overrides_.erase(prev_sec);
            branch->close();
        } catch (...) {
            goal_ball_overrides_.erase(prev_sec);
            branch->close();
            throw;
        }
        if (alt_exits.empty()) continue;
        std::vector<SectorCandidate> out;
        for (auto& [prev_leg, mid_sim] : alt_exits) {
            std::vector<std::pair<Leg, std::shared_ptr<PoolSim>>> exits;
            try {
                if (!tried_balls.count(mid_sim->state().ball)) {
                    exits = find_leg_candidates(sector, mid_sim, true, keep_k, next_dir, opts);
                }
                mid_sim->close();
            } catch (...) {
                mid_sim->close();
                throw;
            }
            for (auto& [leg, ng] : exits) {
                auto legs = prev_entry.legs;
                legs.push_back(prev_leg);
                legs.push_back(std::move(leg));
                const auto st = ng->state();
                out.push_back(SectorCandidate{std::move(legs), std::move(ng), st.frame, st.finished, st});
            }
        }
        if (!out.empty()) return out;
    }
    return {};
}

} // namespace btk::autoplay
