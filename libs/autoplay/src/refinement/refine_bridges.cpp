#include "refine_detail.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace btk::autoplay {

using refine_detail::fmt2;
using refine_detail::close_many_sims;
using refine_detail::wait_all_sims;
using refine_detail::clamp_tail_for_probe;

namespace {

std::string fmt_g(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%g", v);
    return std::string(buf);
}

struct ExactReplayResult {
    std::shared_ptr<PoolSim> sim;
    btk::runtime::State state;
    int used_len = 0;
};

template <typename ReachedFn>
std::optional<ExactReplayResult> replay_tail_exact(
    const std::shared_ptr<PoolSim>& sim,
    const std::vector<std::string>& tail,
    int deaths,
    ReachedFn&& reached,
    std::optional<int> frame_limit = std::nullopt) {
    auto exact = sim->fork();
    try {
        for (std::size_t i = 0; i < tail.size(); ++i) {
            const auto st = exact->run(tail[i]);
            if (st.deaths != deaths) {
                exact->close();
                return std::nullopt;
            }
            if (reached(st)) {
                if (frame_limit.has_value() && st.frame >= *frame_limit) {
                    exact->close();
                    return std::nullopt;
                }
                return ExactReplayResult{std::move(exact), st, static_cast<int>(i + 1)};
            }
            if (frame_limit.has_value() && st.frame >= *frame_limit) {
                exact->close();
                return std::nullopt;
            }
        }
        exact->close();
        return std::nullopt;
    } catch (...) {
        exact->close();
        throw;
    }
}

SteerPoint make_sp(double x, double z) noexcept {
    SteerPoint sp;
    sp.x = x;
    sp.z = z;
    return sp;
}

} // namespace

std::optional<std::string> Refiner::orig_seen(double k) const {
    if (steer_guides_.empty() || road_.empty()) return std::nullopt;
    std::optional<std::size_t> start_idx;
    for (std::size_t i = 0; i < steer_guides_.size(); ++i) {
        if (steer_guides_[i].k_end > k + 0.5 && steer_guides_[i].k_start <= k + 18.0) {
            start_idx = i;
            break;
        }
    }
    if (!start_idx.has_value()) return std::nullopt;
    const int n_pts = static_cast<int>(road_.size());
    const int low = std::max(0, static_cast<int>(k) - 12);
    const int high = std::min(n_pts, static_cast<int>(k) + 80);
    auto pt_k = [&](const SteerPoint& pt) {
        int best_i = low;
        double best_d2 = std::numeric_limits<double>::infinity();
        for (int i = low; i < high; ++i) {
            const double dx = road_[static_cast<std::size_t>(i)].x - pt.x;
            const double dz = road_[static_cast<std::size_t>(i)].z - pt.z;
            const double d2 = dx * dx + dz * dz;
            if (d2 < best_d2) {
                best_d2 = d2;
                best_i = i;
            }
        }
        return static_cast<double>(best_i);
    };

    std::vector<SteerPoint> stitched;
    for (std::size_t g_idx = *start_idx; g_idx < std::min(steer_guides_.size(), *start_idx + 3); ++g_idx) {
        const auto& pts = steer_guides_[g_idx].pts;
        std::size_t start_j = 0;
        if (g_idx == *start_idx) {
            start_j = pts.empty() ? 0 : pts.size() - 1;
            for (std::size_t j = 0; j < pts.size(); ++j) {
                if (pt_k(pts[j]) >= k + 1.5) {
                    start_j = j;
                    break;
                }
            }
        }
        for (std::size_t j = start_j; j < pts.size(); ++j) {
            const auto& pt = pts[j];
            if (!stitched.empty() &&
                std::hypot(pt.x - stitched.back().x, pt.z - stitched.back().z) < 0.8) {
                continue;
            }
            stitched.push_back(pt);
            if (stitched.size() >= 24) break;
        }
        if (stitched.size() >= 24) break;
    }
    if (stitched.empty()) return std::nullopt;
    return format_steer_points(stitched);
}

std::vector<std::vector<std::string>> Refiner::bridge_candidates(
    double snap_k, double fail_k, double pass_target) const {
    if (road_.empty()) return {};
    const int n_pts = static_cast<int>(road_.size());
    const double end_k = static_cast<double>(n_pts - 1);
    const int lo = std::min(n_pts - 1, std::max(0, static_cast<int>(snap_k) + 2));
    const int hi = std::min(n_pts, static_cast<int>(fail_k) + 16);
    if (hi - lo < 2) return {};
    std::vector<btk::core::Vec3d> seg(
        road_.begin() + lo, road_.begin() + hi);
    const auto pts_base = simplify_steer(seg);
    if (pts_base.empty()) return {};
    const int reach = std::min(2, std::max(1, static_cast<int>(pts_base.size()) - 1));
    std::vector<std::vector<std::string>> candidates;

    if (const auto orig = orig_seen(snap_k); orig.has_value()) {
        const auto orig_pts = parse_steer_points(*orig);
        const int low = std::max(0, static_cast<int>(snap_k) - 6);
        const int high = std::min(n_pts, static_cast<int>(fail_k) + 28);
        std::vector<SteerPoint> sliced;
        for (const auto& pt : orig_pts) {
            int best_i = low;
            double best_d2 = std::numeric_limits<double>::infinity();
            for (int i = low; i < high; ++i) {
                const double dx = road_[static_cast<std::size_t>(i)].x - pt.x;
                const double dz = road_[static_cast<std::size_t>(i)].z - pt.z;
                const double d2 = dx * dx + dz * dz;
                if (d2 < best_d2) {
                    best_d2 = d2;
                    best_i = i;
                }
            }
            sliced.push_back(pt);
            if (static_cast<double>(best_i) >= std::min(end_k, fail_k + 12.0) && sliced.size() >= 2) {
                break;
            }
        }
        if (!sliced.empty()) {
            const int r_orig = std::min(1, std::max(0, static_cast<int>(sliced.size()) - 1));
            candidates.push_back({"steer 420 " + std::to_string(r_orig) + " " + format_steer_points(sliced)});
            auto prec_orig = sliced;
            for (auto& p : prec_orig) {
                p.precision = true;
                p.hold = 0;
            }
            candidates.push_back({"steer 520 " + std::to_string(r_orig) + " " + format_steer_points(prec_orig)});
        }
    }

    auto rush_pts = pts_base;
    auto pace_pts = pts_base;
    auto prec_pts = pts_base;
    for (auto& p : rush_pts) { p.hold = -1; p.precision = false; }
    for (auto& p : pace_pts) { p.hold = 0; p.precision = false; }
    for (auto& p : prec_pts) { p.hold = 0; p.precision = true; }
    candidates.push_back({"steer 340 " + std::to_string(reach) + " " + format_steer_points(rush_pts)});
    candidates.push_back({"steer 380 " + std::to_string(reach) + " pace=1.35 " + format_steer_points(pace_pts)});
    candidates.push_back({"steer 400 " + std::to_string(reach) + " pace=0.95 " + format_steer_points(pace_pts)});
    candidates.push_back({"steer 480 " + std::to_string(reach) + " " + format_steer_points(prec_pts)});

    const int climb_end = std::min(n_pts - 1, static_cast<int>(fail_k) + 24);
    const int snap_idx = std::clamp(static_cast<int>(snap_k), 0, n_pts - 1);
    if (road_[static_cast<std::size_t>(climb_end)].y - road_[static_cast<std::size_t>(snap_idx)].y > 4.0) {
        std::vector<btk::core::Vec3d> climb_seg(road_.begin() + lo, road_.begin() + climb_end + 1);
        auto long_pts = simplify_steer(climb_seg);
        if (long_pts.size() >= 2) {
            auto lp = long_pts;
            auto lpr = long_pts;
            for (auto& p : lp) { p.hold = 0; p.precision = false; }
            for (auto& p : lpr) { p.hold = 0; p.precision = true; }
            candidates.push_back({"steer 600 1 pace=1.0 " + format_steer_points(lp)});
            candidates.push_back({"steer 660 1 " + format_steer_points(lpr)});
        }
    }

    if (!cmd_spans_.empty()) {
        std::optional<std::size_t> start_ci;
        for (std::size_t ci = 0; ci < cmd_spans_.size(); ++ci) {
            if (cmd_spans_[ci].k_end > snap_k + 0.5 && cmd_spans_[ci].k_start <= snap_k + 10.0) {
                start_ci = ci;
                break;
            }
        }
        if (start_ci.has_value()) {
            auto slice_from = [&](std::size_t idx0) {
                std::vector<std::string> seq_out;
                int steer_cnt = 0;
                for (std::size_t ci = idx0; ci < std::min(cmd_spans_.size(), idx0 + 60); ++ci) {
                    seq_out.push_back(cmd_spans_[ci].cmd);
                    if (cmd_spans_[ci].cmd.starts_with("steer ")) ++steer_cnt;
                    if (cmd_spans_[ci].k_end >= pass_target + 2.0 || steer_cnt >= 4) break;
                }
                return seq_out;
            };
            auto seq = slice_from(*start_ci);
            if (!seq.empty()) candidates.push_back(seq);
            if (*start_ci + 1 < cmd_spans_.size()) {
                auto seq2 = slice_from(*start_ci + 1);
                if (!seq2.empty() && seq2 != seq) candidates.push_back(std::move(seq2));
            }
        }
    }
    return candidates;
}

std::optional<Refiner::BridgeResult> Refiner::eval_bridges(
    const std::shared_ptr<PoolSim>& sim,
    const std::vector<std::vector<std::string>>& candidates,
    double snap_k,
    double pass_target,
    int deaths) const {
    if (candidates.empty()) return std::nullopt;
    const double end_k = static_cast<double>(road_.size() - 1);
    struct ActiveBridge {
        std::shared_ptr<PoolSim> sim;
        const std::vector<std::string>* seq = nullptr;
        std::size_t pos = 0;
    };
    std::vector<ActiveBridge> active;
    using WinKey = std::tuple<int, double, int>;
    std::optional<std::pair<WinKey, BridgeResult>> winner;
    const bool parallel = sim->pool()->workers() > 1;

    try {
        bool already_sent = false;
        if (parallel) {
            std::vector<std::string> first_cmds;
            first_cmds.reserve(candidates.size());
            for (const auto& seq : candidates) first_cmds.push_back(seq[0]);
            auto copies = sim->fork_and_submit_many(first_cmds);
            for (std::size_t i = 0; i < copies.size(); ++i) {
                active.push_back(ActiveBridge{std::move(copies[i]), &candidates[i], 0});
            }
            already_sent = true;
        } else {
            for (const auto& seq : candidates) {
                active.push_back(ActiveBridge{sim->fork(), &seq, 0});
            }
        }
        while (!active.empty()) {
            if (!already_sent) {
                if (parallel) {
                    std::vector<std::pair<std::shared_ptr<PoolSim>, std::string>> pairs;
                    pairs.reserve(active.size());
                    for (const auto& a : active) pairs.emplace_back(a.sim, (*a.seq)[a.pos]);
                    sim->pool()->submit_sims(pairs);
                } else {
                    for (auto& a : active) a.sim->send((*a.seq)[a.pos]);
                }
            }
            already_sent = false;
            if (parallel) {
                std::vector<std::shared_ptr<PoolSim>> sims;
                sims.reserve(active.size());
                for (const auto& a : active) sims.push_back(a.sim);
                wait_all_sims(sims);
            }
            std::vector<ActiveBridge> next_active;
            std::vector<std::shared_ptr<PoolSim>> to_close;
            for (auto& a : active) {
                const auto st = a.sim->receive();
                if (st.deaths != deaths) {
                    to_close.push_back(a.sim);
                    continue;
                }
                if (st.finished) {
                    const WinKey key{0, -end_k, st.frame};
                    if (!winner.has_value() || key < winner->first) {
                        if (winner.has_value()) to_close.push_back(winner->second.sim);
                        std::vector<std::string> used(
                            a.seq->begin(), a.seq->begin() + static_cast<std::ptrdiff_t>(a.pos + 1));
                        winner = {key, BridgeResult{a.sim, std::move(used), end_k}};
                    } else {
                        to_close.push_back(a.sim);
                    }
                    continue;
                }
                if (a.pos + 1 < a.seq->size()) {
                    next_active.push_back(ActiveBridge{a.sim, a.seq, a.pos + 1});
                    continue;
                }
                if (st.ball.empty()) {
                    to_close.push_back(a.sim);
                    continue;
                }
                const auto [prog, off] = along_offset(st.at, snap_k);
                const double drop = road_y(prog) - st.at.y;
                if (prog >= pass_target && drop <= 2.2 && off <= 3.2) {
                    const int frames_used = std::max(1, st.frame - sim->state().frame);
                    const WinKey key{1, static_cast<double>(frames_used) / std::max(1.0, prog - snap_k), st.frame};
                    if (!winner.has_value() || key < winner->first) {
                        if (winner.has_value()) to_close.push_back(winner->second.sim);
                        winner = {key, BridgeResult{a.sim, *a.seq, prog}};
                    } else {
                        to_close.push_back(a.sim);
                    }
                } else {
                    to_close.push_back(a.sim);
                }
            }
            close_many_sims(to_close);
            active = std::move(next_active);
        }
        if (winner.has_value()) return std::move(winner->second);
        return std::nullopt;
    } catch (...) {
        std::vector<std::shared_ptr<PoolSim>> cleanup;
        for (const auto& a : active) cleanup.push_back(a.sim);
        if (winner.has_value()) cleanup.push_back(winner->second.sim);
        close_many_sims(cleanup);
        throw;
    }
}

std::optional<Refiner::BridgeResult> Refiner::bridge_hazard(
    const std::shared_ptr<PoolSim>& sim,
    double snap_k,
    double fail_k,
    int deaths) const {
    if (road_.empty()) return std::nullopt;
    const double end_k = static_cast<double>(road_.size() - 1);
    const double pass_target = std::min(end_k - 1.0, std::max(snap_k + 4.0, fail_k + 4.0));
    const auto candidates = bridge_candidates(snap_k, fail_k, pass_target);
    if (candidates.empty()) return std::nullopt;
    return eval_bridges(sim, candidates, snap_k, pass_target, deaths);
}

std::string Refiner::seen(double k, bool rush, double pace, bool precision) const {
    const int n_pts = static_cast<int>(road_.size());
    const int first = std::min(n_pts - 1, static_cast<int>(k) + 1 + static_cast<int>(kRefineAhead / kRefineApart));
    const int last = std::min(n_pts, first + static_cast<int>(kRefineSee / kRefineApart));
    std::vector<btk::core::Vec3d> ahead(road_.begin() + first, road_.begin() + last);
    std::vector<SteerPoint> points;
    if (ahead.size() > 1) {
        points = simplify_steer(ahead);
    } else if (!ahead.empty()) {
        points.push_back(make_sp(ahead[0].x, ahead[0].z));
    }
    if (precision) {
        for (auto& pt : points) pt.precision = true;
        return format_steer_points(points);
    }
    for (auto& pt : points) pt.hold = rush ? -1 : 0;
    return (rush ? std::string() : ("pace=" + fmt_g(pace) + " ")) + format_steer_points(points);
}

std::string Refiner::seam_road(double end_k, btk::core::Vec3d target_at, bool rush) const {
    const int n_pts = static_cast<int>(road_.size());
    const int beyond_start = std::min(n_pts - 1, static_cast<int>(end_k) + 1);
    const int beyond_end = std::min(n_pts, beyond_start + static_cast<int>(36.0 / kRefineApart));
    std::vector<SteerPoint> pts;
    pts.push_back(make_sp(target_at.x, target_at.z));
    if (beyond_end - beyond_start > 1) {
        std::vector<btk::core::Vec3d> combined;
        combined.push_back(target_at);
        combined.insert(combined.end(), road_.begin() + beyond_start, road_.begin() + beyond_end);
        auto simp = simplify_steer(combined);
        if (simp.size() > 1) pts.insert(pts.end(), simp.begin() + 1, simp.end());
    } else if (beyond_end > beyond_start) {
        pts.push_back(make_sp(road_[static_cast<std::size_t>(beyond_start)].x,
                              road_[static_cast<std::size_t>(beyond_start)].z));
    }
    for (auto& pt : pts) pt.hold = rush ? -1 : 0;
    return (rush ? std::string() : ("pace=" + fmt_g(kRefineSafePace) + " ")) + format_steer_points(pts);
}

std::optional<std::pair<double, double>> Refiner::road_tangent(double k) const {
    if (road_.empty()) return std::nullopt;
    const int n_pts = static_cast<int>(road_.size());
    const int lo = std::clamp(static_cast<int>(k), 0, n_pts - 1);
    const int hi = std::min(n_pts - 1, lo + 5);
    if (hi == lo) return std::nullopt;
    const double dx = road_[static_cast<std::size_t>(hi)].x - road_[static_cast<std::size_t>(lo)].x;
    const double dz = road_[static_cast<std::size_t>(hi)].z - road_[static_cast<std::size_t>(lo)].z;
    const double len = std::hypot(dx, dz);
    if (len <= 1e-6) return std::nullopt;
    return std::make_pair(dx / len, dz / len);
}

Refiner::EvalTailsResult Refiner::eval_tails(
    const std::shared_ptr<PoolSim>& sim,
    const std::vector<std::vector<std::string>>& tails,
    std::optional<int> target_cp,
    std::optional<int> frame_limit,
    bool keep_best_sim) const {
    EvalTailsResult out;
    out.results.assign(tails.size(), std::nullopt);
    if (tails.empty()) return out;

    std::optional<int> best_frame;
    auto reached = [&](const btk::runtime::State& st) noexcept {
        if (!target_cp.has_value()) return st.finished;
        return st.checkpoints >= *target_cp || st.finished;
    };

    auto record_reach = [&](int idx, const btk::runtime::State& st, std::shared_ptr<PoolSim> copy,
                            int used_len, std::vector<std::shared_ptr<PoolSim>>& to_close) {
        if (frame_limit.has_value() && st.frame >= *frame_limit) {
            to_close.push_back(std::move(copy));
            return;
        }
        out.results[static_cast<std::size_t>(idx)] = st.frame;
        if (best_frame.has_value() && st.frame >= *best_frame) {
            to_close.push_back(std::move(copy));
            return;
        }
        if (out.best_sim) to_close.push_back(std::move(out.best_sim));
        best_frame = st.frame;
        out.best_idx = idx;
        out.best_used_len = used_len;
        if (keep_best_sim && target_cp.has_value() && !st.finished) {
            out.best_sim = std::move(copy);
        } else {
            out.best_sim.reset();
            to_close.push_back(std::move(copy));
        }
    };

    std::vector<std::pair<int, const std::vector<std::string>*>> non_empty;
    for (std::size_t i = 0; i < tails.size(); ++i) {
        if (tails[i].empty()) {
            const auto& st = sim->state();
            if (reached(st) && (!frame_limit.has_value() || st.frame < *frame_limit)) {
                out.results[i] = st.frame;
                if (!best_frame.has_value() || st.frame < *best_frame) {
                    best_frame = st.frame;
                    out.best_idx = static_cast<int>(i);
                    out.best_used_len = 0;
                }
            }
            continue;
        }
        non_empty.emplace_back(static_cast<int>(i), &tails[i]);
    }

    try {
        struct ProbeItem {
            int idx = 0;
            const std::vector<std::string>* tail = nullptr;
            std::vector<std::string> probed;
            bool clamped = false;
        };
        std::vector<ProbeItem> probe_items;
        for (const auto& [idx, tail] : non_empty) {
            std::optional<int> max_f;
            if (frame_limit.has_value()) {
                max_f = *frame_limit - sim->state().frame - 1;
            }
            auto [probed, clamped] = clamp_tail_for_probe(*tail, max_f);
            if (!probed.empty()) {
                probe_items.push_back(ProbeItem{idx, tail, std::move(probed), clamped});
            }
        }
        if (!probe_items.empty()) {
            std::vector<SimPool::ProbeCommandsRequest> reqs;
            reqs.reserve(probe_items.size());
            for (const auto& pi : probe_items) {
                reqs.push_back(SimPool::ProbeCommandsRequest{sim, pi.probed});
            }
            const auto states = sim->pool()->probe_commands_many(reqs);
            const int deaths = sim->state().deaths;
            for (std::size_t k = 0; k < probe_items.size(); ++k) {
                const auto& pi = probe_items[k];
                const auto& st = states[k];
                if (!reached(st)) continue;
                if (pi.tail->size() == 1 && !pi.clamped && st.deaths == deaths) {
                    if (frame_limit.has_value() && st.frame >= *frame_limit) continue;
                    out.results[static_cast<std::size_t>(pi.idx)] = st.frame;
                    if (!best_frame.has_value() || st.frame < *best_frame) {
                        if (keep_best_sim && target_cp.has_value() && !st.finished) {
                            auto exact = sim->fork();
                            try {
                                const auto st_ex = exact->run((*pi.tail)[0]);
                                if (st_ex.deaths != deaths || !reached(st_ex)) {
                                    exact->close();
                                    continue;
                                }
                                if (out.best_sim) out.best_sim->close();
                                out.best_sim = std::move(exact);
                            } catch (...) {
                                exact->close();
                                throw;
                            }
                        } else if (out.best_sim) {
                            out.best_sim->close();
                            out.best_sim.reset();
                        }
                        best_frame = st.frame;
                        out.best_idx = pi.idx;
                        out.best_used_len = 1;
                    }
                } else {
                    const std::optional<int> cur_limit = best_frame.has_value() ? best_frame : frame_limit;
                    auto exact_res = replay_tail_exact(sim, *pi.tail, deaths, reached, cur_limit);
                    if (exact_res.has_value()) {
                        std::vector<std::shared_ptr<PoolSim>> to_close;
                        record_reach(pi.idx, exact_res->state, std::move(exact_res->sim), exact_res->used_len, to_close);
                        close_many_sims(to_close);
                    }
                }
            }
        }
        if (keep_best_sim && out.best_idx.has_value() && !out.best_sim &&
            tails[static_cast<std::size_t>(*out.best_idx)].empty()) {
            if (target_cp.has_value() && !sim->state().finished) {
                out.best_sim = sim->fork();
            }
        }
        return out;
    } catch (...) {
        if (out.best_sim) out.best_sim->close();
        throw;
    }
}

std::vector<std::optional<int>> Refiner::arrives_many(
    const std::shared_ptr<PoolSim>& sim,
    const std::vector<std::vector<std::string>>& tails,
    std::optional<int> frame_limit) const {
    return eval_tails(sim, tails, std::nullopt, frame_limit, false).results;
}

std::vector<std::vector<std::string>> Refiner::seam_bridges(
    btk::core::Vec3d at,
    double end_k,
    btk::core::Vec3d target_at,
    const std::vector<std::string>& rest) const {
    const double dist = btk::core::v_dist(at, target_at);
    if (dist > kRefineBridgeNear || rest.empty()) return {};
    const int frames = std::clamp(static_cast<int>(dist / 0.12) + 80, 60, 260);
    const int beyond_idx = std::min(
        static_cast<int>(road_.size()) - 1,
        static_cast<int>(end_k) + static_cast<int>(10.0 / kRefineApart));
    std::vector<std::vector<std::string>> bridges;
    const std::string t_str = fmt2(target_at.x) + "," + fmt2(target_at.z);
    if (beyond_idx > static_cast<int>(end_k) && beyond_idx >= 0) {
        const auto beyond = road_[static_cast<std::size_t>(beyond_idx)];
        if (std::hypot(beyond.x - target_at.x, beyond.z - target_at.z) > 2.0) {
            const std::string b_str = fmt2(beyond.x) + "," + fmt2(beyond.z);
            bridges.push_back({"steer " + std::to_string(frames) + " 1 " + t_str + ";" + b_str});
            bridges.push_back({"steer " + std::to_string(frames) + " 1 " + t_str + ",,rush;" + b_str + ",,rush"});
        }
    }
    bridges.push_back({"steer " + std::to_string(frames + 40) + " 0 " + t_str});
    return bridges;
}

} // namespace btk::autoplay
