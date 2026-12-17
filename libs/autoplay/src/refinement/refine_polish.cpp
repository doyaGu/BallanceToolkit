#include "refine_detail.hpp"

#include <algorithm>
#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace btk::autoplay {

using refine_detail::parse_step_cmd;
using refine_detail::clamp_tail_for_probe;

namespace {

bool key_in_all(int mask) noexcept {
    for (int k : kRefineAllKeys) {
        if (k == mask) return true;
    }
    return false;
}

std::vector<std::vector<std::string>> boundary_candidates(
    const std::vector<std::string>& runs,
    std::size_t idx,
    int delta,
    bool diagonal) {
    const auto p0 = parse_step_cmd(runs[idx]);
    const auto p1 = parse_step_cmd(runs[idx + 1]);
    if (!p0.has_value() || !p1.has_value() || p0->second == p1->second) return {};
    const auto [n0, m0] = *p0;
    const auto [n1, m1] = *p1;
    std::vector<std::string> rest(runs.begin() + static_cast<std::ptrdiff_t>(idx + 2), runs.end());

    using Seg = std::pair<int, int>;
    std::vector<std::vector<Seg>> raw_prefixes;
    if (n0 > delta) {
        raw_prefixes.push_back({{n0 - delta, m0}, {n1 + delta, m1}});
        raw_prefixes.push_back({{n0 - delta, m0}, {n1, m1}});
    } else {
        raw_prefixes.push_back({{n1 + n0, m1}});
        raw_prefixes.push_back({{n1, m1}});
    }
    if (n1 > delta) {
        raw_prefixes.push_back({{n0 + delta, m0}, {n1 - delta, m1}});
    } else if (idx + 2 == runs.size()) {
        raw_prefixes.push_back({{n0 + n1, m0}});
    }
    raw_prefixes.push_back({{n0 + delta, m0}, {n1, m1}});

    if (diagonal && m0 != 0 && m1 != 0 && (m0 & m1) == 0 && key_in_all(m0 | m1)) {
        const int diag = m0 | m1;
        if (n0 > delta) {
            raw_prefixes.push_back({{n0 - delta, m0}, {delta, diag}, {n1, m1}});
        }
        if (n0 <= 2 * delta) {
            raw_prefixes.push_back({{n0, diag}, {n1, m1}});
        }
        if (n1 > delta) {
            raw_prefixes.push_back({{n0, m0}, {delta, diag}, {n1 - delta, m1}});
        }
        if (n0 > delta && n1 > delta) {
            raw_prefixes.push_back({{n0 - delta, m0}, {delta, diag}, {n1 - delta, m1}});
        }
    }

    std::set<std::vector<std::string>> seen;
    seen.insert(coalesce_steps(std::vector<std::string>(runs.begin() + static_cast<std::ptrdiff_t>(idx), runs.end())));
    std::vector<std::vector<std::string>> tails;
    for (const auto& pref : raw_prefixes) {
        std::vector<std::string> seq;
        for (const auto& [n, m] : pref) {
            if (n > 0) seq.push_back("step " + std::to_string(n) + " " + std::to_string(m));
        }
        seq.insert(seq.end(), rest.begin(), rest.end());
        auto cand = coalesce_steps(seq);
        if (!cand.empty() && seen.insert(cand).second) {
            tails.push_back(std::move(cand));
        }
    }
    return tails;
}

} // namespace

std::optional<Refiner::DriveLegResult> Refiner::polish_leg(
    const std::shared_ptr<PoolSim>& start_sim,
    const std::vector<std::string>& leg_cmds,
    int best_frame,
    std::optional<int> target_cp,
    const std::vector<int>& scales) {
    auto best_runs = coalesce_steps(leg_cmds);
    if (best_runs.size() < 2) return std::nullopt;
    int best = best_frame;
    std::shared_ptr<PoolSim> best_sim;
    bool improved = false;
    const int deaths = start_sim->state().deaths;

    auto reached_fn = [&](const btk::runtime::State& st) noexcept {
        if (!target_cp.has_value()) return st.finished;
        return st.checkpoints >= *target_cp || st.finished;
    };

    try {
        for (int delta : scales) {
            auto cur_sim = start_sim->fork();
            try {
                std::size_t idx = 0;
                while (idx + 1 < best_runs.size()) {
                    if (cur_sim->pool()->workers() > 8) {
                        struct Group {
                            std::size_t off = 0;
                            std::vector<std::string> prefix;
                            std::vector<std::vector<std::string>> cands;
                        };
                        std::vector<Group> groups;
                        std::size_t total_tails = 0;
                        for (std::size_t off = 0; off < 4; ++off) {
                            if (idx + off + 1 >= best_runs.size()) break;
                            if (off > 0 && !parse_step_cmd(best_runs[idx + off - 1]).has_value()) break;
                            auto cands_off = boundary_candidates(best_runs, idx + off, delta, cfg_.diagonal);
                            if (off > 0 && total_tails + cands_off.size() > static_cast<std::size_t>(cur_sim->pool()->workers())) {
                                break;
                            }
                            std::vector<std::string> pref(
                                best_runs.begin() + static_cast<std::ptrdiff_t>(idx),
                                best_runs.begin() + static_cast<std::ptrdiff_t>(idx + off));
                            total_tails += cands_off.size();
                            groups.push_back(Group{off, std::move(pref), std::move(cands_off)});
                        }
                        if (groups.size() > 1 && total_tails > 0) {
                            struct Entry {
                                std::size_t off = 0;
                                std::vector<std::string> full_tail;
                                std::vector<std::string> probed;
                            };
                            std::vector<Entry> all_entries;
                            std::vector<std::tuple<std::size_t, std::size_t, std::size_t>> group_slices;
                            const int max_f = best - 1 - cur_sim->state().frame;
                            for (const auto& g : groups) {
                                const std::size_t start_pos = all_entries.size();
                                for (const auto& cand : g.cands) {
                                    auto full_tail = g.prefix;
                                    full_tail.insert(full_tail.end(), cand.begin(), cand.end());
                                    auto [probed, _] = clamp_tail_for_probe(full_tail, max_f);
                                    if (!probed.empty()) {
                                        all_entries.push_back(Entry{g.off, std::move(full_tail), std::move(probed)});
                                    }
                                }
                                group_slices.emplace_back(g.off, start_pos, all_entries.size());
                            }
                            std::vector<btk::runtime::State> states;
                            if (!all_entries.empty()) {
                                std::vector<SimPool::ProbeCommandsRequest> reqs;
                                reqs.reserve(all_entries.size());
                                for (const auto& e : all_entries) {
                                    reqs.push_back(SimPool::ProbeCommandsRequest{cur_sim, e.probed});
                                }
                                states = cur_sim->pool()->probe_commands_many(reqs);
                            }
                            auto advance_cur = [&](const std::vector<std::string>& step_slice, bool more_after) {
                                if (step_slice.size() > 1 && more_after) {
                                    const auto st = cur_sim->run_many(step_slice);
                                    return st.deaths != deaths || st.finished ||
                                           (target_cp.has_value() && st.checkpoints >= *target_cp);
                                }
                                for (const auto& cmd : step_slice) {
                                    const auto st = cur_sim->run(cmd);
                                    if (st.deaths != deaths || st.finished ||
                                        (target_cp.has_value() && st.checkpoints >= *target_cp)) {
                                        return true;
                                    }
                                }
                                return false;
                            };
                            bool advanced = false;
                            bool broke = false;
                            for (const auto& [off, g_start, g_end] : group_slices) {
                                std::vector<std::vector<std::string>> reaching_tails;
                                for (std::size_t k = g_start; k < g_end; ++k) {
                                    if (reached_fn(states[k])) reaching_tails.push_back(all_entries[k].full_tail);
                                }
                                if (reaching_tails.empty()) continue;
                                auto et = eval_tails(cur_sim, reaching_tails, target_cp, best, target_cp.has_value());
                                if (et.best_idx.has_value()) {
                                    const int win_frame = *et.results[static_cast<std::size_t>(*et.best_idx)];
                                    if (best_sim) best_sim->close();
                                    best = win_frame;
                                    best_sim = std::move(et.best_sim);
                                    std::vector<std::string> next_runs(
                                        best_runs.begin(), best_runs.begin() + static_cast<std::ptrdiff_t>(idx));
                                    const auto& wt = reaching_tails[static_cast<std::size_t>(*et.best_idx)];
                                    next_runs.insert(next_runs.end(), wt.begin(), wt.begin() + et.best_used_len);
                                    best_runs = std::move(next_runs);
                                    improved = true;
                                    const std::size_t end_s = std::min(best_runs.size(), idx + off + 1);
                                    std::vector<std::string> step_slice(
                                        best_runs.begin() + static_cast<std::ptrdiff_t>(idx),
                                        best_runs.begin() + static_cast<std::ptrdiff_t>(end_s));
                                    broke = advance_cur(step_slice, idx + off + 1 < best_runs.size());
                                    idx += off + 1;
                                    advanced = true;
                                    break;
                                }
                            }
                            if (broke) break;
                            if (!advanced) {
                                std::vector<std::string> step_slice(
                                    best_runs.begin() + static_cast<std::ptrdiff_t>(idx),
                                    best_runs.begin() + static_cast<std::ptrdiff_t>(idx + groups.size()));
                                broke = advance_cur(step_slice, idx + groups.size() < best_runs.size());
                                idx += groups.size();
                                if (broke) break;
                            }
                            continue;
                        }
                    }

                    const auto cands = boundary_candidates(best_runs, idx, delta, cfg_.diagonal);
                    if (!cands.empty()) {
                        auto et = eval_tails(cur_sim, cands, target_cp, best, target_cp.has_value());
                        if (et.best_idx.has_value()) {
                            const int win_frame = *et.results[static_cast<std::size_t>(*et.best_idx)];
                            if (best_sim) best_sim->close();
                            best = win_frame;
                            best_sim = std::move(et.best_sim);
                            std::vector<std::string> next_runs(
                                best_runs.begin(), best_runs.begin() + static_cast<std::ptrdiff_t>(idx));
                            const auto& wt = cands[static_cast<std::size_t>(*et.best_idx)];
                            next_runs.insert(next_runs.end(), wt.begin(), wt.begin() + et.best_used_len);
                            best_runs = std::move(next_runs);
                            improved = true;
                        }
                    }
                    if (idx >= best_runs.size()) break;
                    const auto st = cur_sim->run(best_runs[idx]);
                    if (st.deaths != deaths || st.finished) break;
                    if (target_cp.has_value() && st.checkpoints >= *target_cp) break;
                    ++idx;
                }
            } catch (...) {
                cur_sim->close();
                throw;
            }
            cur_sim->close();
            best_runs = coalesce_steps(best_runs);
        }
        if (!improved) return std::nullopt;
        return DriveLegResult{std::move(best_sim), std::move(best_runs), best};
    } catch (...) {
        if (best_sim) best_sim->close();
        throw;
    }
}

RefineResult Refiner::polish(
    const std::vector<std::string>* commands,
    std::optional<int> best,
    const std::vector<int>& scales) {
    const auto seq = commands ? *commands : cfg_.commands;
    auto start_sim = cfg_.start(std::nullopt);
    try {
        if (!best.has_value()) {
            auto probe_sim = start_sim->fork();
            try {
                const int deaths = probe_sim->state().deaths;
                for (const auto& cmd : seq) {
                    const auto st = probe_sim->run(cmd);
                    if (st.deaths != deaths) {
                        probe_sim->close();
                        start_sim->close();
                        return RefineResult{seq, std::nullopt};
                    }
                    if (st.finished) {
                        best = st.frame;
                        break;
                    }
                }
            } catch (...) {
                probe_sim->close();
                throw;
            }
            probe_sim->close();
            if (!best.has_value()) {
                start_sim->close();
                return RefineResult{seq, std::nullopt};
            }
        }
        start_sim->rebase();
        auto res = polish_leg(start_sim, seq, *best, std::nullopt, scales);
        start_sim->close();
        if (!res.has_value()) return RefineResult{seq, best};
        if (res->sim) res->sim->close();
        emit("  multiscale polish: arrives at " + std::to_string(res->frame) +
             " (saved " + std::to_string(*best - res->frame) + " frames)");
        return RefineResult{std::move(res->commands), res->frame};
    } catch (...) {
        if (start_sim && !start_sim->closed()) start_sim->close();
        throw;
    }
}

} // namespace btk::autoplay
