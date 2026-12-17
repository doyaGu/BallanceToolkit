#include "refine_detail.hpp"

#include <algorithm>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace btk::autoplay {

using refine_detail::parse_step_cmd;
using refine_detail::fmt2;

namespace {

std::vector<std::pair<int, int>> sector_configs(int step_hold, int width) {
    std::vector<std::pair<int, int>> raw;
    if (width >= 5) {
        raw = {{step_hold, width}};
    } else if (step_hold >= 8) {
        raw = {{step_hold, width}, {step_hold, width + 1}, {6, width}};
    } else if (step_hold >= 4) {
        raw = {{step_hold, width}, {step_hold, width + 1}, {6, width + 1}};
    } else {
        raw = {{step_hold, width}, {step_hold, width + 1}};
    }
    std::vector<std::pair<int, int>> dedup;
    for (const auto& c : raw) {
        if (std::find(dedup.begin(), dedup.end(), c) == dedup.end()) {
            dedup.push_back(c);
        }
    }
    return dedup;
}

struct IncumbentResult {
    std::shared_ptr<PoolSim> keep_sim;
    std::vector<std::string> used;
    int frame = 0;
};

std::optional<IncumbentResult> replay_incumbent_sector(
    const std::shared_ptr<PoolSim>& cur_sim,
    const std::vector<std::string>& inc_cmds,
    std::optional<int> target_cp) {
    auto inc_sim = cur_sim->fork();
    try {
        const int deaths = cur_sim->state().deaths;
        for (std::size_t i = 0; i < inc_cmds.size(); ++i) {
            const auto st = inc_sim->run(inc_cmds[i]);
            if (st.deaths != deaths) {
                inc_sim->close();
                return std::nullopt;
            }
            if (st.finished || (target_cp.has_value() && st.checkpoints >= *target_cp)) {
                std::shared_ptr<PoolSim> keep;
                if (target_cp.has_value() && !st.finished) {
                    keep = std::move(inc_sim);
                } else {
                    inc_sim->close();
                }
                return IncumbentResult{
                    std::move(keep),
                    std::vector<std::string>(inc_cmds.begin(), inc_cmds.begin() + static_cast<std::ptrdiff_t>(i + 1)),
                    st.frame,
                };
            }
        }
        inc_sim->close();
        return std::nullopt;
    } catch (...) {
        if (inc_sim && !inc_sim->closed()) inc_sim->close();
        throw;
    }
}

std::optional<IncumbentResult> replay_or_bridge_incumbent_sector(
    const std::shared_ptr<PoolSim>& cur_sim,
    const std::vector<std::string>& inc_cmds,
    std::optional<int> target_cp,
    const std::optional<btk::core::Vec3d>& start_at) {
    auto res = replay_incumbent_sector(cur_sim, inc_cmds, target_cp);
    if (res.has_value()) return res;
    if (start_at.has_value() && btk::core::v_dist(cur_sim->state().at, *start_at) < kRefineBridgeNear) {
        std::vector<std::string> bridged;
        bridged.reserve(inc_cmds.size() + 1);
        bridged.push_back("steer 160 0 " + fmt2(start_at->x) + "," + fmt2(start_at->z));
        bridged.insert(bridged.end(), inc_cmds.begin(), inc_cmds.end());
        return replay_incumbent_sector(cur_sim, bridged, target_cp);
    }
    return std::nullopt;
}

} // namespace

std::pair<std::vector<std::string>, int> Refiner::maybe_polish(
    const std::vector<std::string>& cmds, int frame) {
    if (!cfg_.multiscale) return {cmds, frame};
    auto res = polish(&cmds, frame);
    if (res.frame.has_value() && *res.frame < frame) {
        return {std::move(res.commands), *res.frame};
    }
    return {cmds, frame};
}

std::optional<std::pair<std::vector<std::string>, int>> Refiner::drive(
    int best,
    std::optional<int> beam,
    std::optional<int> hold) {
    const int width = std::max(2, beam.value_or(std::max(3, beam_)));
    const int step_hold = hold.value_or(hold_);
    if (road_.empty()) return std::nullopt;
    auto res = drive_leg(cfg_.start(std::nullopt), best, width, step_hold);
    if (!res.has_value()) return std::nullopt;
    if (res->sim) res->sim->close();
    return maybe_polish(res->commands, res->frame);
}

std::optional<std::pair<std::vector<std::string>, int>> Refiner::drive_sectors(
    int best,
    const std::vector<int>& cp_frames,
    std::optional<int> beam,
    std::optional<int> hold,
    const std::vector<int>* cp_splits,
    const std::vector<btk::core::Vec3d>* cp_positions) {
    if (road_.empty() || cp_frames.empty()) return drive(best, beam, hold);
    const int width = std::max(2, beam.value_or(std::max(3, beam_)));
    const int step_hold = hold.value_or(hold_);
    auto cur_sim = cfg_.start(std::nullopt);
    try {
        const int first_frame = cur_sim->state().frame;
        const auto first_at = cur_sim->state().at;
        double cur_k = along(first_at, 0.0, true);
        std::vector<std::string> acc_cmds;

        std::vector<std::optional<int>> leg_targets;
        for (std::size_t i = 0; i < cp_frames.size(); ++i) leg_targets.push_back(static_cast<int>(i + 1));
        leg_targets.push_back(std::nullopt);

        std::vector<int> leg_starts = {first_frame};
        leg_starts.insert(leg_starts.end(), cp_frames.begin(), cp_frames.end());
        std::vector<int> leg_ends = cp_frames;
        leg_ends.push_back(best);

        std::vector<btk::core::Vec3d> leg_start_at = {first_at};
        if (cp_positions) {
            leg_start_at.insert(leg_start_at.end(), cp_positions->begin(), cp_positions->end());
        }

        std::vector<std::vector<std::string>> leg_incumbent;
        if (cp_splits && cp_splits->size() == cp_frames.size()) {
            int prev_i = 0;
            for (int split_i : *cp_splits) {
                leg_incumbent.emplace_back(
                    cfg_.commands.begin() + prev_i, cfg_.commands.begin() + split_i);
                prev_i = split_i;
            }
            leg_incumbent.emplace_back(cfg_.commands.begin() + prev_i, cfg_.commands.end());
        }

        const auto seen_cfg = sector_configs(step_hold, width);
        std::vector<std::optional<double>> cp_ks;
        if (cp_positions) {
            double hint_cp = cur_k;
            for (const auto& pos : *cp_positions) {
                const double k_cp = along(pos, hint_cp, true);
                cp_ks.push_back(k_cp);
                hint_cp = std::max(hint_cp, k_cp);
            }
        }
        cp_ks.push_back(std::nullopt);

        bool improved_any = false;
        for (std::size_t idx = 0; idx < leg_targets.size(); ++idx) {
            const auto target_cp = leg_targets[idx];
            cur_sim->rebase();
            const int base_dur = std::max(120, leg_ends[idx] - leg_starts[idx]);
            int leg_limit = !target_cp.has_value() ? best : (cur_sim->state().frame + base_dur + 180);
            struct LegWin {
                std::shared_ptr<PoolSim> sim;
                std::vector<std::string> cmds;
                int frame = 0;
                std::string tag;
            };
            std::optional<LegWin> leg_win;
            const std::optional<double> cp_k = (idx < cp_ks.size()) ? cp_ks[idx] : std::nullopt;
            const auto exit_dir = cp_k.has_value() ? road_tangent(*cp_k) : std::nullopt;
            bool has_push = false;
            if (idx < leg_incumbent.size()) {
                for (const auto& cmd : leg_incumbent[idx]) {
                    if (cmd.find("push") != std::string::npos) { has_push = true; break; }
                }
            }
            std::optional<btk::core::Vec3d> start_at;
            if (idx < leg_start_at.size()) start_at = leg_start_at[idx];

            if (has_push) {
                auto inc_res = replay_or_bridge_incumbent_sector(cur_sim, leg_incumbent[idx], target_cp, start_at);
                if (inc_res.has_value()) {
                    leg_win = LegWin{std::move(inc_res->keep_sim), std::move(inc_res->used), inc_res->frame, "push kept"};
                }
            } else {
                bool inc_tried = false;
                if (idx < leg_incumbent.size() && start_at.has_value() &&
                    cur_sim->state().frame == leg_starts[idx] &&
                    btk::core::v_dist(cur_sim->state().at, *start_at) < 0.05) {
                    inc_tried = true;
                    auto inc_res = replay_incumbent_sector(cur_sim, leg_incumbent[idx], target_cp);
                    if (inc_res.has_value()) {
                        leg_limit = std::min(leg_limit, inc_res->frame);
                        leg_win = LegWin{std::move(inc_res->keep_sim), std::move(inc_res->used), inc_res->frame, "kept"};
                    }
                }
                try {
                    for (const auto& [cand_hold, cand_beam] : seen_cfg) {
                        auto res = drive_leg(
                            cur_sim->fork(), leg_limit, cand_beam, cand_hold,
                            target_cp, cur_k, cp_k, exit_dir, true);
                        if (res.has_value()) {
                            if (leg_win.has_value() && leg_win->sim) leg_win->sim->close();
                            leg_limit = res->frame;
                            leg_win = LegWin{
                                std::move(res->sim), std::move(res->commands), res->frame,
                                "hold=" + std::to_string(cand_hold) + ", beam=" + std::to_string(cand_beam)};
                            improved_any = true;
                        }
                    }
                    if (!leg_win.has_value() && step_hold < 8 &&
                        std::find(seen_cfg.begin(), seen_cfg.end(), std::make_pair(8, width)) == seen_cfg.end()) {
                        auto res = drive_leg(
                            cur_sim->fork(), leg_limit, width, 8,
                            target_cp, cur_k, cp_k, exit_dir, true);
                        if (res.has_value()) {
                            leg_limit = res->frame;
                            leg_win = LegWin{
                                std::move(res->sim), std::move(res->commands), res->frame,
                                "hold=8, beam=" + std::to_string(width)};
                            improved_any = true;
                        }
                    }
                    if (!leg_win.has_value() && idx < leg_incumbent.size() && !inc_tried) {
                        auto inc_res = replay_or_bridge_incumbent_sector(
                            cur_sim, leg_incumbent[idx], target_cp, start_at);
                        if (inc_res.has_value()) {
                            leg_win = LegWin{
                                std::move(inc_res->keep_sim), std::move(inc_res->used),
                                inc_res->frame, "incumbent fallback"};
                        }
                    }
                } catch (...) {
                    if (leg_win.has_value() && leg_win->sim) leg_win->sim->close();
                    throw;
                }
            }
            if (!leg_win.has_value()) {
                emit("  sector-chained beam drive: stalled on sector " + std::to_string(idx + 1));
                cur_sim->close();
                return std::nullopt;
            }
            int step_cnt = 0;
            for (const auto& c : leg_win->cmds) {
                if (parse_step_cmd(c).has_value()) ++step_cnt;
            }
            if (cfg_.multiscale && step_cnt >= 2) {
                auto polished = polish_leg(cur_sim, leg_win->cmds, leg_win->frame, target_cp, {4, 2, 1});
                if (polished.has_value()) {
                    if (leg_win->sim) leg_win->sim->close();
                    const int saved_p = leg_win->frame - polished->frame;
                    leg_win->sim = std::move(polished->sim);
                    leg_win->cmds = std::move(polished->commands);
                    leg_win->frame = polished->frame;
                    leg_win->tag += " + polish -" + std::to_string(saved_p) + "f";
                    improved_any = true;
                }
            }
            const int took = leg_win->frame - cur_sim->state().frame;
            emit("  sector " + std::to_string(idx + 1) + " beam drive (" + leg_win->tag + "): " +
                 std::to_string(took) + " frames (base " + std::to_string(base_dur) +
                 ", total " + std::to_string(leg_win->frame) + ")");
            cur_sim->close();
            cur_sim = std::move(leg_win->sim);
            acc_cmds.insert(acc_cmds.end(), leg_win->cmds.begin(), leg_win->cmds.end());
            if (!cur_sim) {
                if (leg_win->frame < best && improved_any) {
                    emit("  sector-chained beam drive: arrives at " + std::to_string(leg_win->frame) +
                         " (saved " + std::to_string(best - leg_win->frame) + " frames)");
                    return std::make_pair(std::move(acc_cmds), leg_win->frame);
                }
                return std::nullopt;
            }
            cur_k = along(cur_sim->state().at, cur_k, true);
        }
        if (cur_sim) cur_sim->close();
        return std::nullopt;
    } catch (...) {
        if (cur_sim && !cur_sim->closed()) cur_sim->close();
        throw;
    }
}

} // namespace btk::autoplay
