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
using refine_detail::strip_steer_body;

std::pair<std::vector<std::string>, int> Refiner::refine_stretches(
    const std::vector<bool>& absorbable, int best) {
    const auto stretches = find_stretches(cfg_.commands, &absorbable);
    std::shared_ptr<PoolSim> sim = cfg_.start(std::nullopt);
    std::shared_ptr<PoolSim> as_is;
    std::shared_ptr<PoolSim> start_fork;

    auto cleanup_owned = [&]() {
        if (sim && !sim->closed()) sim->close();
        if (as_is && !as_is->closed()) as_is->close();
        if (start_fork && !start_fork->closed()) start_fork->close();
    };

    try {
        std::vector<std::string> out;
        double k = 0.0;
        int n = 0;
        int gained = 0;
        std::deque<std::tuple<int, int, int>> pending;
        const int total_cmds = static_cast<int>(cfg_.commands.size());

        while (n < total_cmds || !pending.empty()) {
            if (pending.empty()) {
                auto it = stretches.find(n);
                if (it == stretches.end()) {
                    sim->run(cfg_.commands[static_cast<std::size_t>(n)]);
                    out.push_back(cfg_.commands[static_cast<std::size_t>(n)]);
                    ++n;
                    continue;
                }
                pending.emplace_back(n, it->second, 0);
                n = it->second;
            }
            const auto [seg_start, seg_end, depth] = pending.front();
            pending.pop_front();
            std::vector<std::string> was(cfg_.commands.begin() + seg_start, cfg_.commands.begin() + seg_end);
            std::vector<std::string> rest(cfg_.commands.begin() + seg_end, cfg_.commands.end());
            sim->rebase();
            as_is = sim->fork();
            std::vector<double> ends;
            std::vector<int> cmd_frames;
            const int seg_began = sim->state().frame;
            for (const auto& cmd : was) {
                const auto st = as_is->run(cmd);
                ends.push_back(along(st.at, ends.empty() ? k : ends.back(), true));
                cmd_frames.push_back(st.frame - seg_began);
            }
            const int took = as_is->state().frame - seg_began;
            const bool last = as_is->state().finished;
            const auto target_at = as_is->state().at;
            const auto target_vel = as_is->state().velocity;
            const double k0 = along(sim->state().at, k);
            k = k0;
            const int began = sim->state().frame;
            const int deaths = sim->state().deaths;
            start_fork = (took >= kRefineLeast) ? sim->fork() : nullptr;

            std::vector<int> hand_indices = {static_cast<int>(was.size()) - 1};
            if (was.size() > 2) hand_indices.insert(hand_indices.begin(), static_cast<int>(was.size()) - 2);
            const double hand_start = std::max(
                hand_indices[0] > 0 ? ends[static_cast<std::size_t>(hand_indices[0] - 1)] : k0,
                ends.back() - kRefineHand);

            struct FoundStretch {
                int arrives = 0;
                std::vector<std::string> keys;
                std::vector<std::string> prefix;
            };
            std::optional<FoundStretch> found;
            std::string why = "ran out of frames";
            std::vector<std::optional<int>> handed;

            struct StretchBackup {
                std::shared_ptr<PoolSim> sim;
                std::vector<std::string> keys;
                double k = 0.0;
                int bad_key = 0;
            };
            std::vector<StretchBackup> backups;
            std::map<std::size_t, std::set<int>> banned;
            int rollbacks = 0;
            int recover = 0;
            std::vector<Branch> branches;
            branches.push_back(Branch{std::move(sim), {}, k, k, 0, kRefineHandoffEvery});
            double last_k = k;
            int last_steps = 0;

            auto try_handoff = [&](const Branch& branch, bool at_end, const std::vector<int>& extra_backs) {
                std::vector<std::vector<std::string>> tails;
                std::vector<std::vector<std::string>> tail_parts;
                std::set<std::vector<std::string>> seen_tails;
                auto add_tail = [&](const std::vector<std::string>& prefix) {
                    if (!seen_tails.insert(prefix).second) return;
                    tail_parts.push_back(prefix);
                    auto full = prefix;
                    full.insert(full.end(), rest.begin(), rest.end());
                    tails.push_back(std::move(full));
                };
                for (int back : hand_indices) {
                    const double prev_end = (back > 0) ? ends[static_cast<std::size_t>(back - 1)] : k0;
                    if (at_end || branch.k >= prev_end - 2.0 || branch.k >= ends.back() - kRefineHand) {
                        add_tail(std::vector<std::string>(was.begin() + back, was.end()));
                    }
                }
                for (int back : extra_backs) {
                    if (back > 0 && back < static_cast<int>(was.size())) {
                        add_tail(std::vector<std::string>(was.begin() + back, was.end()));
                    }
                }
                if (btk::core::v_dist(branch.sim->state().at, target_at) < kRefineNear) {
                    add_tail({});
                }
                for (const auto& bridge : seam_bridges(branch.sim->state().at, ends.back(), target_at, rest)) {
                    add_tail(bridge);
                }
                if (tails.empty()) return;
                const auto results = arrives_many(branch.sim, tails, found.has_value() ? found->arrives : best);
                handed.insert(handed.end(), results.begin(), results.end());
                for (std::size_t i = 0; i < results.size(); ++i) {
                    if (results[i].has_value() && *results[i] < (found.has_value() ? found->arrives : best)) {
                        found = FoundStretch{*results[i], branch.keys, tail_parts[i]};
                    }
                }
            };

            auto rollback = [&](const std::string& reason) -> bool {
                if (backups.empty() || rollbacks >= kRefineMaxRollbacks) {
                    why = reason;
                    return false;
                }
                auto snap = std::move(backups.back());
                backups.pop_back();
                banned[snap.keys.size()].insert(snap.bad_key);
                std::vector<std::shared_ptr<PoolSim>> bsims;
                for (const auto& b : branches) bsims.push_back(b.sim);
                close_many_sims(bsims);
                branches.clear();
                branches.push_back(Branch{std::move(snap.sim), std::move(snap.keys), snap.k, snap.k, 0, kRefineHandoffEvery});
                ++rollbacks;
                recover = kRefineRecoverSteps;
                return true;
            };

            try {
                while (start_fork && !branches.empty()) {
                    const auto lead_it = std::max_element(
                        branches.begin(), branches.end(),
                        [](const Branch& a, const Branch& b) { return a.k < b.k; });
                    last_k = std::max(last_k, lead_it->k);
                    last_steps = static_cast<int>(lead_it->keys.size());
                    if (lead_it->sim->state().frame - began >= took - hold_) break;

                    const bool conservative = recover > 0;
                    std::vector<BeamChoice> scored;
                    struct StretchMeta {
                        int bi = 0;
                        std::vector<int> cand_keys;
                        int after = 0;
                        std::size_t req_start = 0;
                        std::size_t n_roads = 0;
                    };
                    std::vector<StretchMeta> stretch_meta;
                    std::vector<SimPool::ProbeRequest> primary_reqs;

                    for (std::size_t bi = 0; bi < branches.size(); ++bi) {
                        const auto& branch = branches[bi];
                        std::size_t at_idx = was.size() - 1;
                        for (std::size_t q = 0; q < ends.size(); ++q) {
                            if (ends[q] > branch.k + 1.0) { at_idx = q; break; }
                        }
                        const bool in_seam = !last && (ends.back() - branch.k <= kRefineSeamZone / kRefineApart);
                        const int after = !last
                            ? std::min(kRefineAfter, std::max(kRefineMinAfter,
                                static_cast<int>(std::max(0.0, ends.back() - branch.k) * kRefineApart / 0.25) + 24))
                            : kRefineAfter;
                        std::vector<std::string> roads;
                        if (conservative) {
                            roads.push_back(seen(branch.k, false, kRefineSafePace));
                        } else {
                            roads.push_back(seen(branch.k, true));
                            roads.push_back(seen(branch.k, false));
                        }
                        if (in_seam) roads.push_back(seam_road(ends.back(), target_at, true));
                        if (was[at_idx].starts_with("steer") &&
                            !(conservative && was[at_idx].find("rush") != std::string::npos)) {
                            const auto body = strip_steer_body(was[at_idx]);
                            if (!body.empty()) roads.push_back(body);
                        }
                        roads = dedup_strings(roads);
                        std::vector<int> cand_keys;
                        const auto ban_it = banned.find(branch.keys.size());
                        if (ban_it != banned.end()) {
                            for (int m : keys_) {
                                if (!ban_it->second.contains(m)) cand_keys.push_back(m);
                            }
                        }
                        if (cand_keys.empty()) cand_keys = keys_;
                        const std::size_t req_start = primary_reqs.size();
                        for (const auto& r_str : roads) {
                            primary_reqs.push_back(SimPool::ProbeRequest{branch.sim, hold_, after, cand_keys, r_str});
                        }
                        stretch_meta.push_back(StretchMeta{
                            static_cast<int>(bi), std::move(cand_keys), after, req_start, roads.size()});
                    }

                    const auto primary_out = probe_many_reqs(primary_reqs);
                    std::vector<std::vector<btk::runtime::Probe>> branch_tries(stretch_meta.size());
                    std::vector<std::pair<std::size_t, std::size_t>> fb_meta;
                    std::vector<SimPool::ProbeRequest> fb_reqs;
                    for (std::size_t idx_m = 0; idx_m < stretch_meta.size(); ++idx_m) {
                        const auto& meta = stretch_meta[idx_m];
                        auto& tries = branch_tries[idx_m];
                        for (std::size_t r_off = 0; r_off < meta.n_roads; ++r_off) {
                            for (const auto& p : primary_out[meta.req_start + r_off]) {
                                if (p.deaths == deaths) tries.push_back(p);
                            }
                        }
                        if (tries.size() < 3 && !conservative) {
                            fb_meta.emplace_back(idx_m, fb_reqs.size());
                            fb_reqs.push_back(SimPool::ProbeRequest{
                                branches[static_cast<std::size_t>(meta.bi)].sim,
                                hold_, meta.after, meta.cand_keys,
                                seen(branches[static_cast<std::size_t>(meta.bi)].k, false, kRefineSafePace)});
                        }
                    }
                    if (!fb_reqs.empty()) {
                        const auto fb_out = probe_many_reqs(fb_reqs);
                        for (const auto& [idx_m, fb_idx] : fb_meta) {
                            for (const auto& p : fb_out[fb_idx]) {
                                if (p.deaths == deaths) branch_tries[idx_m].push_back(p);
                            }
                        }
                    }
                    for (std::size_t idx_m = 0; idx_m < stretch_meta.size(); ++idx_m) {
                        const auto& meta = stretch_meta[idx_m];
                        ++probes_;
                        auto sc_list = score_branch_probes(
                            meta.bi, branches[static_cast<std::size_t>(meta.bi)], branch_tries[idx_m],
                            ends.back(), target_at, target_vel, last, conservative);
                        scored.insert(scored.end(), std::make_move_iterator(sc_list.begin()), std::make_move_iterator(sc_list.end()));
                    }

                    if (scored.empty()) {
                        std::size_t at_idx = was.size() - 1;
                        for (std::size_t q = 0; q < ends.size(); ++q) {
                            if (ends[q] > lead_it->k + 1.0) { at_idx = q; break; }
                        }
                        if (at_idx > 0 && lead_it->sim->state().frame - began < cmd_frames[at_idx - 1] - hold_) {
                            try_handoff(*lead_it, false, {static_cast<int>(at_idx)});
                        }
                        if (rollback("every choice lost the ball")) continue;
                        break;
                    }

                    const auto picks = pick_beam_candidates(scored, beam_);
                    const int lead_bi = std::get<0>(picks[0]);
                    const int lead_key = std::get<1>(picks[0]);
                    const auto& lead_parent = branches[static_cast<std::size_t>(lead_bi)];
                    if (lead_parent.keys.size() % kRefineBackupEvery == 0) {
                        backups.push_back(StretchBackup{lead_parent.sim->fork(), lead_parent.keys, lead_parent.k, lead_key});
                        while (backups.size() > kRefineBackups) {
                            backups.front().sim->close();
                            backups.erase(backups.begin());
                        }
                    }

                    branches = advance_beam(branches, picks, hold_, true);
                    {
                        std::vector<std::shared_ptr<PoolSim>> bsims;
                        for (const auto& b : branches) bsims.push_back(b.sim);
                        wait_all_sims(bsims);
                    }
                    if (recover > 0) --recover;

                    std::vector<Branch> surviving;
                    bool finished_early = false;
                    bool reached_end = false;
                    auto next_branches = std::move(branches);
                    branches.clear();
                    for (auto& branch : next_branches) {
                        const auto state = branch.sim->receive();
                        if (state.deaths != deaths) {
                            branch.sim->close();
                            continue;
                        }
                        branch.k = along(state.at, branch.k);
                        if (branch.k > branch.best_k + 0.5) {
                            branch.best_k = branch.k;
                            branch.stalled = 0;
                        } else {
                            branch.stalled += 1;
                        }
                        if (state.finished) {
                            if (state.frame < (found.has_value() ? found->arrives : best)) {
                                found = FoundStretch{state.frame, branch.keys, {}};
                            }
                            finished_early = true;
                            branch.sim->close();
                            continue;
                        }
                        const bool at_end = !last && (
                            branch.k >= ends.back() - 0.5 ||
                            btk::core::v_dist(state.at, target_at) < 4.0);
                        if (!last && (at_end || (branch.k >= hand_start && branch.steps_since_handoff >= kRefineHandoffEvery))) {
                            try_handoff(branch, at_end, {});
                            branch.steps_since_handoff = 0;
                        }
                        if (at_end) {
                            reached_end = true;
                            branch.sim->close();
                            continue;
                        }
                        if (branch.stalled >= kRefineStallSteps) {
                            branch.sim->close();
                            continue;
                        }
                        surviving.push_back(std::move(branch));
                    }
                    branches = std::move(surviving);
                    if (finished_early) break;
                    if (branches.empty()) {
                        if (reached_end) { why = "reached its end"; break; }
                        if (rollback("lost the ball")) continue;
                        break;
                    }
                }
            } catch (...) {
                std::vector<std::shared_ptr<PoolSim>> cleanup;
                for (const auto& b : branches) cleanup.push_back(b.sim);
                for (const auto& bk : backups) cleanup.push_back(bk.sim);
                close_many_sims(cleanup);
                throw;
            }
            {
                std::vector<std::shared_ptr<PoolSim>> cleanup;
                for (const auto& b : branches) cleanup.push_back(b.sim);
                for (const auto& bk : backups) cleanup.push_back(bk.sim);
                close_many_sims(cleanup);
                branches.clear();
                backups.clear();
            }

            if (!found.has_value() && depth < kRefineMaxSplitDepth && took >= kRefineSplitAt && was.size() >= 2) {
                const double half = static_cast<double>(took) / 2.0;
                int mid = 1;
                double best_diff = std::abs(static_cast<double>(cmd_frames[0]) - half);
                for (int i = 2; i < static_cast<int>(was.size()); ++i) {
                    const double d = std::abs(static_cast<double>(cmd_frames[static_cast<std::size_t>(i - 1)]) - half);
                    if (d < best_diff) {
                        best_diff = d;
                        mid = i;
                    }
                }
                as_is->close();
                as_is.reset();
                sim = std::move(start_fork);
                k = k0;
                pending.emplace_front(seg_start + mid, seg_end, depth + 1);
                pending.emplace_front(seg_start, seg_start + mid, depth + 1);
                continue;
            }

            std::vector<std::string> taken;
            if (!found.has_value()) {
                sim = std::move(as_is);
                taken = was;
                if (start_fork) { start_fork->close(); start_fork.reset(); }
            } else {
                as_is->close();
                as_is.reset();
                sim = std::move(start_fork);
                taken = found->keys;
                taken.insert(taken.end(), found->prefix.begin(), found->prefix.end());
                for (const auto& cmd : taken) sim->run(cmd);
                gained += best - found->arrives;
                best = found->arrives;
            }
            if (took >= kRefineLeast) {
                if (found.has_value()) {
                    emit("    stretch of " + std::to_string(took) + " frames from " +
                         std::to_string(began) + ": " + std::to_string(sim->state().frame - began) + " now");
                } else {
                    emit("    stretch of " + std::to_string(took) + " frames from " +
                         std::to_string(began) + ": kept (" + why + " at " +
                         std::to_string(static_cast<int>(std::llround(last_k - k0))) + " of " +
                         std::to_string(static_cast<int>(std::llround(ends.back() - k0))) + " points, " +
                         std::to_string(last_steps * hold_) + " frames)");
                }
            }
            out.insert(out.end(), taken.begin(), taken.end());
            k = along(sim->state().at, k, true);
        }
        cleanup_owned();
        emit("  refined: " + std::to_string(gained) + " frames gained with " +
             std::to_string(probes_) + " choices; arrives at " + std::to_string(best));
        return {std::move(out), best};
    } catch (...) {
        cleanup_owned();
        throw;
    }
}

} // namespace btk::autoplay
