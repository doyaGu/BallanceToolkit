#include "refine_detail.hpp"
#include "btk/autoplay/beam_policy.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace btk::autoplay {

using refine_detail::close_many_sims;
using refine_detail::wait_all_sims;
using refine_detail::probe_many_reqs;
using refine_detail::dedup_strings;

std::pair<std::vector<std::string>, std::optional<std::string>> Refiner::drive_roads(
    double k, bool conservative) const {
    const auto orig = orig_seen(k);
    if (conservative) {
        std::vector<std::string> roads;
        if (orig.has_value()) roads.push_back(*orig);
        roads.push_back(seen(k, false, kRefineSafePace));
        roads.push_back(seen(k, false, kRefinePace, true));
        return {dedup_strings(roads), orig};
    }
    std::vector<std::string> roads;
    roads.push_back(seen(k, true));
    if (orig.has_value()) {
        roads.push_back(*orig);
        if (orig->find("precision") != std::string::npos) {
            roads.push_back(seen(k, false));
        }
    } else {
        roads.push_back(seen(k, false));
    }
    return {dedup_strings(roads), orig};
}

std::optional<Refiner::DriveLegResult> Refiner::drive_leg(
    std::shared_ptr<PoolSim> start_sim,
    int best,
    int beam,
    int hold,
    std::optional<int> target_cp,
    std::optional<double> start_k,
    std::optional<double> cp_k,
    std::optional<std::pair<double, double>> exit_dir,
    bool quiet) {
    const int width = std::max(2, beam);
    const int step_hold = hold;
    if (road_.empty()) {
        start_sim->close();
        return std::nullopt;
    }
    const int deaths = start_sim->state().deaths;
    const double k0 = start_k.value_or(along(start_sim->state().at, 0.0, true));
    std::vector<Branch> branches;
    branches.push_back(Branch{start_sim, {}, k0, k0, 0, kRefineHandoffEvery});

    struct Backup {
        std::shared_ptr<PoolSim> sim;
        std::vector<std::string> keys;
        double k = 0.0;
        int bad_key = 0;
    };
    std::vector<Backup> backups;
    std::map<std::size_t, std::set<int>> banned;
    std::map<int, int> hazard_hits;
    constexpr std::size_t kMaxBackups = 28;
    constexpr int kMaxRollbacks = 25;
    constexpr double kBackupGap = 5.0;
    const int stall_limit = std::max(kRefineStallSteps, 96 / std::max(1, step_hold));
    const int recover_steps = std::max(kRefineRecoverSteps, 80 / std::max(1, step_hold));
    double last_backup_k = k0 - kBackupGap;
    double furthest_k = k0;
    int best_cp = start_sim->state().checkpoints;
    int rollbacks = 0;
    int total_rollbacks = 0;
    int bridges_used = 0;
    int recover = 0;

    struct WinState {
        int frame = 0;
        double align = 0.0;
        std::vector<std::string> cmds;
        std::shared_ptr<PoolSim> sim;
    };
    std::optional<WinState> found;
    const double end_k = static_cast<double>(road_.size() - 1);
    const btk::core::Vec3d zero_vel{0.0, 0.0, 0.0};
    const btk::core::Vec3d end_at = road_.back();
    const int saved_beam = beam_;
    beam_ = width;

    auto leg_reached = [&](const btk::runtime::State& st) noexcept {
        if (!target_cp.has_value()) return st.finished;
        return st.checkpoints >= *target_cp || st.finished;
    };

    auto win_alignment = [&](const btk::runtime::State& st) noexcept {
        const bool has_vel = std::abs(st.velocity.x) > 1e-6 ||
                             std::abs(st.velocity.y) > 1e-6 ||
                             std::abs(st.velocity.z) > 1e-6;
        if (exit_dir.has_value() && has_vel) {
            return st.velocity.x * exit_dir->first + st.velocity.z * exit_dir->second;
        }
        return st.speed();
    };

    auto record_win = [&](std::shared_ptr<PoolSim> win_sim, const std::vector<std::string>& win_keys) {
        const double align = win_alignment(win_sim->state());
        const bool better = !found.has_value()
            ? (win_sim->state().frame < best)
            : (win_sim->state().frame < found->frame ||
               (win_sim->state().frame == found->frame && align > found->align));
        if (better) {
            if (found.has_value() && found->sim) found->sim->close();
            std::shared_ptr<PoolSim> keep;
            if (target_cp.has_value() && !win_sim->state().finished) {
                keep = win_sim;
            } else {
                win_sim->close();
            }
            found = WinState{win_sim->state().frame, align, win_keys, std::move(keep)};
        } else {
            win_sim->close();
        }
    };

    auto do_rollback = [&](double fail_k) -> bool {
        if (backups.empty() || rollbacks >= kMaxRollbacks) return false;
        const int bucket = static_cast<int>(std::floor(fail_k / 8.0));
        const int hits = ++hazard_hits[bucket];
        std::vector<std::shared_ptr<PoolSim>> bsims;
        for (const auto& b : branches) bsims.push_back(b.sim);
        close_many_sims(bsims);
        branches.clear();
        ++rollbacks;
        ++total_rollbacks;
        if (hits >= 2) {
            std::set<std::size_t> tried_idx;
            for (double rewind_dist : {10.0, 18.0, 2.0, 0.0}) {
                std::optional<std::size_t> cand_idx;
                for (std::size_t idx = backups.size(); idx-- > 0;) {
                    if (backups[idx].k <= fail_k - rewind_dist + 1e-6) {
                        cand_idx = idx;
                        break;
                    }
                }
                if (!cand_idx.has_value()) cand_idx = 0;
                if (!tried_idx.insert(*cand_idx).second) continue;
                auto& snap = backups[*cand_idx];
                auto bridged = bridge_hazard(snap.sim, snap.k, fail_k, deaths);
                if (bridged.has_value()) {
                    auto new_keys = snap.keys;
                    new_keys.insert(new_keys.end(), bridged->commands.begin(), bridged->commands.end());
                    std::vector<std::shared_ptr<PoolSim>> drop_sims;
                    for (std::size_t di = *cand_idx; di < backups.size(); ++di) {
                        drop_sims.push_back(backups[di].sim);
                    }
                    close_many_sims(drop_sims);
                    backups.erase(backups.begin() + static_cast<std::ptrdiff_t>(*cand_idx), backups.end());
                    ++bridges_used;
                    if (leg_reached(bridged->sim->state())) {
                        record_win(bridged->sim, new_keys);
                        return false;
                    }
                    furthest_k = std::max(furthest_k, bridged->prog);
                    backups.push_back(Backup{bridged->sim->fork(), new_keys, bridged->prog, 0});
                    while (backups.size() > kMaxBackups) {
                        backups.front().sim->close();
                        backups.erase(backups.begin());
                    }
                    branches.push_back(Branch{bridged->sim, std::move(new_keys), bridged->prog, bridged->prog, 0, kRefineHandoffEvery});
                    last_backup_k = bridged->prog;
                    recover = 0;
                    return true;
                }
            }
        }
        auto snap = std::move(backups.back());
        backups.pop_back();
        banned[snap.keys.size()].insert(snap.bad_key);
        branches.push_back(Branch{std::move(snap.sim), std::move(snap.keys), snap.k, snap.k, 0, kRefineHandoffEvery});
        last_backup_k = snap.k;
        recover = recover_steps;
        return true;
    };

    auto cleanup_all = [&]() {
        beam_ = saved_beam;
        std::vector<std::shared_ptr<PoolSim>> all;
        for (const auto& b : branches) all.push_back(b.sim);
        for (const auto& bk : backups) all.push_back(bk.sim);
        if (found.has_value() && found->sim) all.push_back(found->sim);
        close_many_sims(all);
    };

    try {
        while (!branches.empty()) {
            const auto lead_it = std::max_element(
                branches.begin(), branches.end(),
                [](const Branch& a, const Branch& b) { return a.k < b.k; });
            const int limit_frame = found.has_value() ? found->frame : best;
            if (lead_it->sim->state().frame >= limit_frame - step_hold) break;

            std::vector<BeamChoice> scored;
            struct ActiveMeta {
                int bi = 0;
                std::vector<int> cand_keys;
                std::vector<std::string> roads;
                std::optional<std::string> orig_road;
                bool conservative = false;
                std::size_t req_start = 0;
            };
            std::vector<ActiveMeta> active_meta;
            std::vector<SimPool::ProbeRequest> primary_reqs;
            const int drive_after = (width >= 6) ? 96 : 120;

            for (std::size_t bi = 0; bi < branches.size(); ++bi) {
                const auto& branch = branches[bi];
                if (branch.sim->state().ball.empty()) {
                    btk::runtime::Probe p_wait;
                    p_wait.keys = 0;
                    p_wait.frame = branch.sim->state().frame + step_hold;
                    p_wait.deaths = deaths;
                    p_wait.checkpoints = branch.sim->state().checkpoints;
                    p_wait.finished = false;
                    p_wait.at = branch.sim->state().at;
                    p_wait.speed = 0.0;
                    scored.push_back(BeamChoice{BeamProbeScore{false, branch.k, 0.0}, 0.0, static_cast<int>(bi), 0, p_wait});
                    continue;
                }
                const bool conservative = recover > 0;
                auto [roads, orig_road] = drive_roads(branch.k, conservative);
                std::vector<int> cand_keys;
                const auto ban_it = banned.find(branch.keys.size());
                if (ban_it != banned.end()) {
                    for (int m : keys_) {
                        if (!ban_it->second.contains(m)) cand_keys.push_back(m);
                    }
                }
                if (cand_keys.empty()) cand_keys = keys_;
                const std::size_t req_start = primary_reqs.size();
                for (const auto& road_str : roads) {
                    primary_reqs.push_back(SimPool::ProbeRequest{branch.sim, step_hold, drive_after, cand_keys, road_str});
                }
                active_meta.push_back(ActiveMeta{
                    static_cast<int>(bi), std::move(cand_keys), std::move(roads),
                    std::move(orig_road), conservative, req_start});
            }

            const auto primary_out = probe_many_reqs(primary_reqs);
            std::vector<std::vector<btk::runtime::Probe>> branch_tries(active_meta.size());
            struct FallbackMeta { std::size_t idx_m = 0; std::size_t fb_start = 0; std::size_t fb_len = 0; };
            std::vector<FallbackMeta> fallback_meta;
            std::vector<SimPool::ProbeRequest> fallback_reqs;

            for (std::size_t idx_m = 0; idx_m < active_meta.size(); ++idx_m) {
                const auto& meta = active_meta[idx_m];
                const auto& branch = branches[static_cast<std::size_t>(meta.bi)];
                auto& tries = branch_tries[idx_m];
                for (std::size_t r_off = 0; r_off < meta.roads.size(); ++r_off) {
                    for (const auto& p : primary_out[meta.req_start + r_off]) {
                        if (p.deaths == deaths) tries.push_back(p);
                    }
                }
                if (!meta.conservative) {
                    int on_track = 0;
                    for (const auto& p : tries) {
                        if (p.finished || road_y(along(p.at, branch.k)) - p.at.y <= 4.0) ++on_track;
                    }
                    if (on_track < 3) {
                        std::vector<std::string> fb_roads;
                        if (meta.orig_road.has_value()) fb_roads.push_back(seen(branch.k, false));
                        fb_roads.push_back(seen(branch.k, false, kRefineSafePace));
                        fb_roads.push_back(seen(branch.k, false, kRefinePace, true));
                        const std::size_t fb_start = fallback_reqs.size();
                        for (const auto& r_str : fb_roads) {
                            fallback_reqs.push_back(SimPool::ProbeRequest{
                                branch.sim, step_hold, drive_after, meta.cand_keys, r_str});
                        }
                        fallback_meta.push_back(FallbackMeta{idx_m, fb_start, fb_roads.size()});
                    }
                }
            }

            if (!fallback_reqs.empty()) {
                const auto fb_out = probe_many_reqs(fallback_reqs);
                for (const auto& fm : fallback_meta) {
                    auto& tries = branch_tries[fm.idx_m];
                    for (std::size_t r_off = 0; r_off < fm.fb_len; ++r_off) {
                        for (const auto& p : fb_out[fm.fb_start + r_off]) {
                            if (p.deaths == deaths) tries.push_back(p);
                        }
                    }
                }
            }

            for (std::size_t idx_m = 0; idx_m < active_meta.size(); ++idx_m) {
                const auto& meta = active_meta[idx_m];
                ++probes_;
                auto sc_list = score_branch_probes(
                    meta.bi, branches[static_cast<std::size_t>(meta.bi)], branch_tries[idx_m],
                    end_k, end_at, zero_vel, true, meta.conservative,
                    0.38, 4.5, target_cp, cp_k, exit_dir, step_hold);
                scored.insert(scored.end(), std::make_move_iterator(sc_list.begin()), std::make_move_iterator(sc_list.end()));
            }

            if (scored.empty()) {
                if (!do_rollback(lead_it->k)) break;
                continue;
            }

            const auto picks = pick_beam_candidates(scored, beam_);
            const int lead_bi = std::get<0>(picks[0]);
            const int lead_key = std::get<1>(picks[0]);
            const auto& lead_parent = branches[static_cast<std::size_t>(lead_bi)];
            const auto [lead_prog, lead_off] = !lead_parent.sim->state().ball.empty()
                ? along_offset(lead_parent.sim->state().at, lead_parent.k)
                : std::make_pair(lead_parent.k, 0.0);
            const double lead_drop = !lead_parent.sim->state().ball.empty()
                ? std::max(0.0, road_y(lead_prog) - lead_parent.sim->state().at.y)
                : 0.0;
            if (!lead_parent.sim->state().ball.empty() &&
                lead_parent.stalled == 0 &&
                lead_off <= 3.0 &&
                lead_drop <= 2.0 &&
                lead_parent.k >= last_backup_k + kBackupGap &&
                !banned.contains(lead_parent.keys.size())) {
                backups.push_back(Backup{lead_parent.sim->fork(), lead_parent.keys, lead_parent.k, lead_key});
                last_backup_k = lead_parent.k;
                while (backups.size() > kMaxBackups) {
                    backups.front().sim->close();
                    backups.erase(backups.begin());
                }
            }

            const double lead_parent_k = lead_parent.k;
            branches = advance_beam(branches, picks, step_hold, false);
            {
                std::vector<std::shared_ptr<PoolSim>> bsims;
                bsims.reserve(branches.size());
                for (const auto& b : branches) bsims.push_back(b.sim);
                wait_all_sims(bsims);
            }

            if (recover > 0) --recover;

            std::vector<Branch> surviving;
            std::vector<std::shared_ptr<PoolSim>> dead_sims;
            double fail_k = lead_parent_k;
            auto next_branches = std::move(branches);
            branches.clear();
            for (auto& branch : next_branches) {
                const auto state = branch.sim->receive();
                if (state.deaths != deaths) {
                    fail_k = std::max(fail_k, branch.k);
                    dead_sims.push_back(branch.sim);
                    continue;
                }
                if (leg_reached(state)) {
                    record_win(branch.sim, branch.keys);
                    continue;
                }
                if (!state.ball.empty()) {
                    const auto [new_k, new_off] = along_offset(state.at, branch.k);
                    if (road_y(new_k) - state.at.y > 4.5) {
                        fail_k = std::max(fail_k, new_k);
                        dead_sims.push_back(branch.sim);
                        continue;
                    }
                    branch.k = new_k;
                    if (state.checkpoints > best_cp) {
                        best_cp = state.checkpoints;
                        rollbacks = 0;
                    }
                    furthest_k = std::max(furthest_k, branch.k);
                    if (branch.k > branch.best_k + 0.35 && new_off <= 4.5) {
                        branch.best_k = branch.k;
                        branch.stalled = 0;
                    } else {
                        branch.stalled += 1;
                    }
                }
                if (branch.stalled >= stall_limit) {
                    fail_k = std::max(fail_k, branch.k);
                    dead_sims.push_back(branch.sim);
                    continue;
                }
                surviving.push_back(std::move(branch));
            }
            close_many_sims(dead_sims);
            branches = std::move(surviving);
            if (found.has_value()) break;
            if (branches.empty()) {
                if (!do_rollback(fail_k)) break;
            }
        }

        if (found.has_value()) {
            if (!quiet) {
                emit("  continuous beam drive (hold=" + std::to_string(step_hold) +
                     ", beam=" + std::to_string(width) + "): arrives at " +
                     std::to_string(found->frame) + " (saved " + std::to_string(best - found->frame) +
                     " frames, " + std::to_string(total_rollbacks) + " rollbacks, " +
                     std::to_string(bridges_used) + " bridges)");
            }
            DriveLegResult res{std::move(found->sim), std::move(found->cmds), found->frame};
            found.reset();
            cleanup_all();
            return res;
        }
        if (!quiet) {
            emit("  continuous beam drive (hold=" + std::to_string(step_hold) +
                 ", beam=" + std::to_string(width) + "): did not beat " + std::to_string(best) +
                 " (reached " + std::to_string(static_cast<int>(std::llround(furthest_k))) +
                 " of " + std::to_string(static_cast<int>(std::llround(end_k))) + " points, " +
                 std::to_string(total_rollbacks) + " rollbacks, " +
                 std::to_string(bridges_used) + " bridges)");
        }
        cleanup_all();
        return std::nullopt;
    } catch (...) {
        cleanup_all();
        throw;
    }
}

} // namespace btk::autoplay
