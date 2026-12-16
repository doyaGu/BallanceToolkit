#include "btk/autoplay/regions.hpp"
#include "btk/game/catalog.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace btk::autoplay {
namespace {

std::map<SectorTransitionKey, TransitionCost> sector_transitions_for(
    const std::shared_ptr<Ways>& graph,
    btk::core::Vec3d start_at,
    btk::core::Vec3d goal_at,
    const std::vector<int>& active_exits,
    bool use_join) {
    std::map<SectorTransitionKey, TransitionCost> res;
    for (int eb = 0; eb < 3; ++eb) {
        for (int xb = 0; xb < 3; ++xb) {
            res[{eb, xb}] = TransitionCost{kInfBreaks, std::numeric_limits<double>::infinity()};
        }
    }
    for (int xb : active_exits) {
        Guide g(graph, goal_at, nullptr, kFlightDoubt, xb);
        g.settle();
        for (int eb = 0; eb < 3; ++eb) {
            const auto bc = g.break_count(start_at, kBallsLex[static_cast<std::size_t>(eb)], true);
            if (bc.breaks == 0 && std::isfinite(bc.cost)) {
                res[{eb, xb}] = bc;
            } else if (use_join) {
                // All origins for this exit start from the same unrestricted
                // shortest paths. Join on a private copy so any added edges
                // and updated distances stay local to this origin.
                Guide gj = g;
                gj.start_from(start_at, kBallsLex[static_cast<std::size_t>(eb)]);
                res[{eb, xb}] = gj.break_count(start_at, kBallsLex[static_cast<std::size_t>(eb)], true);
            }
        }
    }
    return res;
}

constexpr std::array<char, 3> kBallPrefixLex = {'P', 'S', 'W'};

TransitionCost add_val(TransitionCost a, TransitionCost b) noexcept {
    if (a.breaks >= kInfBreaks || b.breaks >= kInfBreaks) return {};
    return TransitionCost{a.breaks + b.breaks, a.cost + b.cost};
}

std::optional<std::set<int>> allowed_from_values(
    const std::array<TransitionCost, 3>& values,
    double carryover_gap,
    int join_break_slack,
    const std::array<double, 3>* immediate_zero_break) {
    int min_breaks = std::min({values[0].breaks, values[1].breaks, values[2].breaks});
    if (min_breaks >= kInfBreaks) return std::nullopt;

    std::set<int> good;
    if (min_breaks == 0) {
        double best_cost = std::numeric_limits<double>::infinity();
        for (int b = 0; b < 3; ++b) {
            if (values[b].breaks == 0 && values[b].cost < best_cost) best_cost = values[b].cost;
        }
        for (int b = 0; b < 3; ++b) {
            if (values[b].breaks == 0 && values[b].cost <= best_cost + carryover_gap) good.insert(b);
        }
    } else {
        const int max_breaks = min_breaks + std::max(0, join_break_slack);
        for (int b = 0; b < 3; ++b) {
            if (values[b].breaks < kInfBreaks && values[b].breaks <= max_breaks) good.insert(b);
        }
        if (immediate_zero_break) {
            double imm_best = std::numeric_limits<double>::infinity();
            for (int b : good) {
                if ((*immediate_zero_break)[b] < imm_best) imm_best = (*immediate_zero_break)[b];
            }
            if (std::isfinite(imm_best)) {
                std::set<int> tight;
                for (int b : good) {
                    if ((*immediate_zero_break)[b] <= imm_best + carryover_gap) tight.insert(b);
                }
                if (!tight.empty()) good = std::move(tight);
            }
        }
    }
    if (good.empty() || good.size() == 3) return std::nullopt;
    return good;
}

} // namespace

std::optional<std::set<int>> default_finish_balls(const std::vector<std::string>& goals) {
    if (goals.empty() || !goals.back().starts_with("PE_Balloon")) return std::nullopt;
    const auto& cat = btk::game::catalog();
    std::set<int> allowed;
    for (const auto& bname : cat.finish_allowed_balls) {
        const int bidx = ball_to_lex(bname);
        if (bidx >= 0) allowed.insert(bidx);
    }
    if (allowed.empty() || allowed.size() == 3) return std::nullopt;
    return allowed;
}

std::map<SectorTransitionKey, TransitionCost> Ways::sector_transitions(
    btk::core::Vec3d start_at,
    btk::core::Vec3d goal_at,
    const std::vector<int>& active_exits,
    bool use_join) const {
    return sector_transitions_for(std::make_shared<Ways>(*this), start_at, goal_at, active_exits, use_join);
}

SectorBallPlan plan_level_balls(
    const Ways& ways,
    const std::map<std::string, btk::core::Vec3d>& marks,
    const std::vector<std::string>& goals,
    double carryover_gap,
    const std::optional<std::set<int>>& finish_allowed,
    bool use_join,
    int join_break_slack,
    int min_sector) {
    SectorBallPlan plan;
    const int n_sectors = static_cast<int>(goals.size());
    if (n_sectors == 0) return plan;

    const auto terminal_allowed = finish_allowed.has_value()
        ? finish_allowed
        : default_finish_balls(goals);

    std::array<TransitionCost, 3> init_tail;
    if (terminal_allowed.has_value() && terminal_allowed->size() < 3) {
        for (int b = 0; b < 3; ++b) {
            init_tail[b] = terminal_allowed->count(b) ? TransitionCost{0, 0.0} : TransitionCost{};
        }
        plan.allowed_exit_balls[n_sectors] = terminal_allowed;
    } else {
        for (int b = 0; b < 3; ++b) init_tail[b] = TransitionCost{0, 0.0};
        plan.allowed_exit_balls[n_sectors] = std::nullopt;
    }
    plan.tail_value[n_sectors + 1] = init_tail;

    const int stop_sector = std::max(1, std::min(n_sectors, min_sector));
    if (stop_sector >= n_sectors) return plan;

    // Joining can intern new edge kinds. Isolate those changes from the
    // caller, but reuse the same topology and lazy adjacency indexes across
    // sectors. No graph is needed when every remaining mark is missing.
    std::shared_ptr<Ways> graph;
    for (int sector = n_sectors; sector > stop_sector; --sector) {
        const std::string& prev_mark = goals[static_cast<std::size_t>(sector - 2)];
        const std::string& goal_mark = goals[static_cast<std::size_t>(sector - 1)];
        const auto pit = marks.find(prev_mark);
        const auto git = marks.find(goal_mark);
        if (pit == marks.end() || git == marks.end()) {
            plan.tail_value[sector] = plan.tail_value[sector + 1];
            plan.allowed_exit_balls[sector - 1] = allowed_from_values(
                plan.tail_value[sector], carryover_gap, join_break_slack, nullptr);
            continue;
        }
        const btk::core::Vec3d start_at{pit->second.x, pit->second.y + kBallUp, pit->second.z};
        const btk::core::Vec3d goal_at = git->second;
        const auto& downstream = plan.tail_value[sector + 1];
        std::vector<int> active_exits;
        for (int b : kCameAll) {
            if (downstream[b].breaks < kInfBreaks) active_exits.push_back(b);
        }

        if (!graph) graph = std::make_shared<Ways>(ways);
        auto sec_trans = sector_transitions_for(graph, start_at, goal_at, active_exits, use_join);
        std::array<TransitionCost, 3> sec_tail;
        for (int xb : active_exits) {
            const auto d_val = downstream[xb];
            for (int eb : kCameAll) {
                const auto val = sec_trans[{eb, xb}];
                if (val.breaks < kInfBreaks) {
                    const auto cand = add_val(val, d_val);
                    if (cand < sec_tail[eb]) sec_tail[eb] = cand;
                }
            }
        }
        plan.transitions[sector] = sec_trans;

        std::array<double, 3> imm_zero = {
            std::numeric_limits<double>::infinity(),
            std::numeric_limits<double>::infinity(),
            std::numeric_limits<double>::infinity(),
        };
        bool has_imm_zero = false;
        for (int eb = 0; eb < 3; ++eb) {
            for (int xb = 0; xb < 3; ++xb) {
                const auto val = sec_trans[{eb, xb}];
                if (val.breaks == 0 && std::isfinite(val.cost) && val.cost < imm_zero[eb]) {
                    imm_zero[eb] = val.cost;
                    has_imm_zero = true;
                }
            }
        }
        if (std::min({sec_tail[0].breaks, sec_tail[1].breaks, sec_tail[2].breaks}) >= kInfBreaks) {
            sec_tail = downstream;
        }
        plan.tail_value[sector] = sec_tail;
        plan.allowed_exit_balls[sector - 1] = allowed_from_values(
            sec_tail, carryover_gap, join_break_slack, has_imm_zero ? &imm_zero : nullptr);
    }
    return plan;
}

std::optional<std::string> RollingRegions::region_at(
    btk::core::Vec3d at, std::string_view ball, const Ways& ways, int reach) const {
    const int bidx = ball_to_lex(ball);
    if (bidx < 0) return std::nullopt;
    auto nd = nearest_node(ways.ground, {at.x, at.y - kBallUp, at.z}, reach);
    if (!nd) return std::nullopt;
    auto nid = ways.find_nid(*nd);
    if (!nid || *nid >= nid_region[bidx].size()) return std::nullopt;
    const auto& rid = nid_region[bidx][*nid];
    if (rid.empty()) return std::nullopt;
    return rid;
}

RollingRegions compute_rolling_regions(const Ways& ways) {
    RollingRegions rr;
    auto rg = ways.rolling_graph_arrays();
    const std::size_t n_nodes = rg.nodes.size();

    // Map each trafo-touching nid to sorted trafo names
    std::unordered_map<uint32_t, std::vector<std::string>> node_trafos;
    if (!ways.trafos.empty()) {
        for (uint32_t nid = 0; nid < n_nodes; ++nid) {
            if (rg.switch_bidx[nid] < 0) continue;
            const auto& p = rg.places[nid];
            std::vector<std::string> hits;
            for (const auto& tr : ways.trafos) {
                const double d = std::sqrt(
                    (p.x - tr.x) * (p.x - tr.x) +
                    (p.y + kBallUp - tr.y) * (p.y + kBallUp - tr.y) +
                    (p.z - tr.z) * (p.z - tr.z));
                if (d < kTrafoReach) hits.push_back(tr.name);
            }
            if (!hits.empty()) {
                std::sort(hits.begin(), hits.end());
                node_trafos[nid] = std::move(hits);
            }
        }
    }

    for (int bidx = 0; bidx < 3; ++bidx) {
        const auto& csr = rg.fwd_csr_by_bidx[bidx];
        auto [ncomp, comp] = csr_tarjan_scc(csr);

        // Group live nodes belonging to valid ball states by SCC label
        std::vector<std::vector<uint32_t>> groups(ncomp);
        for (uint32_t nid = 0; nid < n_nodes; ++nid) {
            if (ways.dead[nid]) continue;
            if (rg.switch_bidx[nid] >= 0 && rg.switch_bidx[nid] != bidx) continue;
            groups[comp[nid]].push_back(nid);
        }

        // Sort non-empty components deterministically: descending size, then smallest first Node
        std::vector<uint32_t> order;
        order.reserve(ncomp);
        for (uint32_t c = 0; c < ncomp; ++c) {
            if (!groups[c].empty()) order.push_back(c);
        }
        std::sort(order.begin(), order.end(), [&](uint32_t a, uint32_t b) {
            if (groups[a].size() != groups[b].size()) return groups[a].size() > groups[b].size();
            return rg.nodes[groups[a][0]] < rg.nodes[groups[b][0]];
        });

        rr.nid_region[bidx].assign(n_nodes, "");
        const char prefix = kBallPrefixLex[static_cast<std::size_t>(bidx)];
        for (std::size_t idx = 0; idx < order.size(); ++idx) {
            const uint32_t c = order[idx];
            const auto& mems = groups[c];
            const std::string rid = std::string(1, prefix) + std::to_string(idx);

            double sx = 0.0, sy = 0.0, sz = 0.0;
            bool has_rim = false;
            std::set<std::string> trafo_set;
            for (uint32_t nid : mems) {
                rr.nid_region[bidx][nid] = rid;
                sx += rg.places[nid].x;
                sy += rg.places[nid].y;
                sz += rg.places[nid].z;
                if (ways.is_rim[nid]) has_rim = true;
                if (auto tit = node_trafos.find(nid); tit != node_trafos.end()) {
                    trafo_set.insert(tit->second.begin(), tit->second.end());
                }
            }
            const double inv = 1.0 / static_cast<double>(mems.size());
            const btk::core::Vec3d centroid{sx * inv, sy * inv, sz * inv};
            uint32_t rep = mems[0];
            double best_d = btk::core::v_dist(rg.places[rep], centroid);
            for (std::size_t k = 1; k < mems.size(); ++k) {
                const double d = btk::core::v_dist(rg.places[mems[k]], centroid);
                if (d < best_d) { best_d = d; rep = mems[k]; }
            }

            RegionInfo info;
            info.region_id = rid;
            info.bidx = bidx;
            info.size = mems.size();
            info.representative = rg.places[rep];
            info.trafos.assign(trafo_set.begin(), trafo_set.end());
            info.has_rim = has_rim;
            rr.regions[bidx].emplace(rid, std::move(info));
            rr.members[bidx].emplace(rid, mems);
        }

        // Cross-SCC directed rolling edges (incoming regions per region)
        for (uint32_t u = 0; u < n_nodes; ++u) {
            const auto& ru = rr.nid_region[bidx][u];
            if (ru.empty()) continue;
            for (uint32_t e = csr.indptr[u]; e < csr.indptr[u + 1]; ++e) {
                const uint32_t v = csr.indices[e];
                const auto& rv = rr.nid_region[bidx][v];
                if (!rv.empty() && rv != ru) {
                    rr.rolling_in[bidx][rv].insert(ru);
                }
            }
        }
    }
    return rr;
}

} // namespace btk::autoplay
