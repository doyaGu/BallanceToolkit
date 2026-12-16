#include "solve_detail.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <optional>
#include <random>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace btk::autoplay {

using solve_detail::Clock;
using solve_detail::elapsed_sec;
using solve_detail::fmt_g;
using solve_detail::fmt_2f;

std::vector<std::pair<Leg, std::shared_ptr<PoolSim>>> Solver::transplant_leg_candidates(
    int sector,
    const std::shared_ptr<PoolSim>& sim,
    const std::vector<std::pair<Leg, btk::runtime::State>>& templates,
    int keep_k,
    const std::optional<std::pair<double, double>>& next_dir,
    bool do_sure) {
    const auto began = Clock::now();
    const auto& start = sim->state();
    const auto goal_balls = (sector >= static_cast<int>(goals().size())) ? std::nullopt : sector_goal_balls(sector);

    auto arrived_ok = [&](const btk::runtime::State& st) {
        if (st.deaths != start.deaths) return false;
        if (st.finished) return true;
        if (st.checkpoints > start.checkpoints) {
            if (!goal_balls.has_value() || st.ball.empty()) return true;
            const int b = ball_to_lex(st.ball);
            return b >= 0 && goal_balls->count(b) > 0;
        }
        return false;
    };

    std::optional<std::string> brake_cmd;
    if (sector >= 2) {
        const auto cp = ground().marks.at(goals()[static_cast<std::size_t>(sector - 2)]);
        brake_cmd = "steer " + std::to_string(kStopFrames) + " 0 " + fmt_g(cp.x) + "," + fmt_g(cp.z);
    }

    struct Variant { std::vector<std::string> cmds; std::vector<std::string> lbls; };
    std::vector<Variant> variants;
    std::set<std::vector<std::string>> seen_cmds;
    auto add_variant = [&](std::vector<std::string> cmds, std::vector<std::string> lbls) {
        if (cmds.empty() || !seen_cmds.insert(cmds).second) return;
        variants.push_back(Variant{std::move(cmds), std::move(lbls)});
    };

    for (const auto& [tpl_leg, _] : templates) {
        add_variant(tpl_leg.commands, tpl_leg.labels);
        if (brake_cmd.has_value() && !tpl_leg.labels.empty()) {
            if (tpl_leg.labels[0] == "wait for sector") {
                std::size_t rest_idx = 0;
                while (rest_idx < tpl_leg.labels.size() && tpl_leg.labels[rest_idx] == "wait for sector") {
                    ++rest_idx;
                }
                auto c1 = tpl_leg.commands; c1.insert(c1.begin(), *brake_cmd);
                auto l1 = tpl_leg.labels; l1.insert(l1.begin(), "settle at checkpoint");
                add_variant(std::move(c1), std::move(l1));
                if (rest_idx < tpl_leg.commands.size()) {
                    std::vector<std::string> c2{*brake_cmd, "step " + std::to_string(kSwapFrames) + " 0"};
                    c2.insert(c2.end(), tpl_leg.commands.begin() + static_cast<std::ptrdiff_t>(rest_idx), tpl_leg.commands.end());
                    std::vector<std::string> l2{"settle at checkpoint", "wait for sector"};
                    if (rest_idx < tpl_leg.labels.size()) {
                        l2.insert(l2.end(), tpl_leg.labels.begin() + static_cast<std::ptrdiff_t>(rest_idx), tpl_leg.labels.end());
                    }
                    add_variant(std::move(c2), std::move(l2));
                }
            } else if (tpl_leg.labels[0] != "settle at checkpoint") {
                auto c1 = tpl_leg.commands; c1.insert(c1.begin(), *brake_cmd);
                auto l1 = tpl_leg.labels; l1.insert(l1.begin(), "settle at checkpoint");
                add_variant(std::move(c1), std::move(l1));
            }
        }
    }
    if (variants.empty()) return {};

    std::vector<SimPool::ProbeCommandsRequest> reqs;
    std::vector<std::pair<std::size_t, bool>> pmap;
    for (std::size_t idx = 0; idx < variants.size(); ++idx) {
        reqs.push_back({sim, variants[idx].cmds});
        pmap.emplace_back(idx, true);
        if (variants[idx].cmds.size() > 1) {
            std::vector<std::string> prefix(variants[idx].cmds.begin(), variants[idx].cmds.end() - 1);
            reqs.push_back({sim, std::move(prefix)});
            pmap.emplace_back(idx, false);
        }
    }
    std::vector<btk::runtime::State> states;
    try {
        states = sim->pool()->probe_commands_many(reqs);
    } catch (const std::exception&) {
        return {};
    }
    std::map<std::size_t, btk::runtime::State> full_st, prev_st;
    for (std::size_t k = 0; k < pmap.size(); ++k) {
        if (pmap[k].second) full_st[pmap[k].first] = states[k];
        else prev_st[pmap[k].first] = states[k];
    }

    struct Winner { int frame; std::vector<std::string> cmds; std::vector<std::string> lbls; btk::runtime::State st; };
    std::vector<Winner> winners;
    for (std::size_t idx = 0; idx < variants.size(); ++idx) {
        auto fit = full_st.find(idx);
        if (fit == full_st.end() || !arrived_ok(fit->second)) continue;
        auto pit = prev_st.find(idx);
        if (pit != prev_st.end() && arrived_ok(pit->second)) {
            std::size_t lo = 1, hi = variants[idx].cmds.size() - 1, best_k = hi;
            btk::runtime::State best_st = pit->second;
            bool err = false;
            while (lo < hi) {
                const std::size_t mid = (lo + hi) / 2;
                try {
                    std::vector<std::string> pref(
                        variants[idx].cmds.begin(), variants[idx].cmds.begin() + static_cast<std::ptrdiff_t>(mid));
                    auto ms = sim->pool()->probe_commands_many({{sim, std::move(pref)}})[0];
                    if (arrived_ok(ms)) { best_k = mid; best_st = ms; hi = mid; }
                    else lo = mid + 1;
                } catch (const std::exception&) {
                    err = true; break;
                }
            }
            if (err) continue;
            std::vector<std::string> wc(variants[idx].cmds.begin(), variants[idx].cmds.begin() + static_cast<std::ptrdiff_t>(best_k));
            std::vector<std::string> wl(variants[idx].lbls.begin(),
                variants[idx].lbls.begin() + static_cast<std::ptrdiff_t>(std::min(best_k, variants[idx].lbls.size())));
            winners.push_back(Winner{best_st.frame, std::move(wc), std::move(wl), best_st});
        } else {
            winners.push_back(Winner{fit->second.frame, variants[idx].cmds, variants[idx].lbls, fit->second});
        }
    }
    if (winners.empty()) return {};

    auto proj = [&](const btk::runtime::State& st) {
        if (!next_dir.has_value()) return st.speed();
        return st.velocity.x * next_dir->first + st.velocity.z * next_dir->second;
    };
    std::sort(winners.begin(), winners.end(), [&](const Winner& a, const Winner& b) {
        if (better_run(mode_, a.st, b.st)) return true;
        if (better_run(mode_, b.st, a.st)) return false;
        return proj(a.st) > proj(b.st);
    });
    std::vector<std::size_t> chosen{0};
    if (keep_k > 1 && winners.size() > 1) {
        std::vector<std::size_t> rest;
        for (std::size_t i = 1; i < winners.size(); ++i) rest.push_back(i);
        std::sort(rest.begin(), rest.end(), [&](std::size_t a, std::size_t b) {
            const double pa = proj(winners[a].st), pb = proj(winners[b].st);
            if (pa != pb) return pa > pb;
            return better_run(mode_, winners[a].st, winners[b].st);
        });
        for (std::size_t idx : rest) {
            if (static_cast<int>(chosen.size()) >= keep_k) break;
            bool ok = true;
            for (std::size_t oi : chosen) {
                if (winners[idx].cmds == winners[oi].cmds ||
                    (std::abs(proj(winners[idx].st) - proj(winners[oi].st)) < 0.06 &&
                     std::abs(winners[idx].frame - winners[oi].frame) < 8)) {
                    ok = false; break;
                }
            }
            if (ok) chosen.push_back(idx);
        }
    }

    std::vector<std::pair<Leg, std::shared_ptr<PoolSim>>> results;
    for (std::size_t ci : chosen) {
        auto child = sim->fork();
        try {
            child->run_many(winners[ci].cmds);
            if (!arrived_ok(child->state())) { child->close(); continue; }
        } catch (...) {
            child->close();
            for (auto& [_, c] : results) c->close();
            throw;
        }
        const int frames = child->state().frame - start.frame;
        std::optional<int> sure_score;
        if (do_sure && results.empty() && !winners[ci].cmds.empty()) {
            std::mt19937_64 chance(1);
            std::vector<SimPool::ProbeCommandsRequest> sreqs;
            for (int t = 0; t < kSureOf; ++t) {
                auto off = winners[ci].cmds;
                const std::size_t k = std::min<std::size_t>(3, off.size());
                std::vector<std::size_t> idxs(off.size());
                for (std::size_t i = 0; i < off.size(); ++i) idxs[i] = i;
                std::vector<std::size_t> pick;
                for (std::size_t c = 0; c < k; ++c) {
                    const std::size_t p = c + (chance() % (idxs.size() - c));
                    std::swap(idxs[c], idxs[p]);
                    pick.push_back(idxs[c]);
                }
                std::sort(pick.begin(), pick.end(), std::greater<std::size_t>());
                for (std::size_t at : pick) {
                    off.insert(off.begin() + static_cast<std::ptrdiff_t>(at),
                               "step " + std::to_string(1 + static_cast<int>(chance() % 3)) + " 0");
                }
                sreqs.push_back({sim, std::move(off)});
            }
            try {
                auto sst = sim->pool()->probe_commands_many(sreqs);
                int cnt = 0;
                for (const auto& s : sst) if (arrived_ok(s)) ++cnt;
                sure_score = cnt;
            } catch (const std::exception&) {}
        }
        Leg leg{sector, start.ball, winners[ci].cmds, winners[ci].lbls,
                frames, 0, elapsed_sec(began), frames, frames, sure_score};
        results.emplace_back(std::move(leg), std::move(child));
    }
    if (!results.empty()) {
        const auto& bl = results[0].first;
        std::string msg = "  transplanted route: " + std::to_string(bl.frames) + " frames in " +
            std::to_string(bl.labels.size()) + " steps; 0 tries, " + fmt_2f(bl.seconds) + " s";
        if (results.size() > 1) msg += " (" + std::to_string(results.size()) + " exits)";
        if (bl.sure.has_value()) msg += "; sure " + std::to_string(*bl.sure) + " of " + std::to_string(kSureOf);
        log_msg(msg);
    }
    return results;
}

} // namespace btk::autoplay
