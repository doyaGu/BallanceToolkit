#include "solve_detail.hpp"
#include "btk/game/catalog.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

namespace btk::autoplay {

using solve_detail::split_module_prefix;
using solve_detail::ball_opt_to_lex;
using solve_detail::ft_cost_with_ball;

namespace {

std::vector<btk::core::Vec3d> packed_points(const btk::extract::SceneObject& part) {
    const auto& pos = part.packed.positions;
    std::vector<btk::core::Vec3d> out;
    out.reserve(pos.size() / 3);
    for (std::size_t i = 0; i + 2 < pos.size(); i += 3) {
        out.push_back({pos[i], pos[i + 1], pos[i + 2]});
    }
    return out;
}

std::pair<double, double> pusher_axis_point(
    const SlidePusher& slide, double travel, double grid = 0.5) noexcept {
    const double dx = slide.pusher.axis.first;
    const double dz = slide.pusher.axis.second;
    const double origin = slide.start.x * dx + slide.start.z * dz;
    const double snapped = std::nearbyint((origin + travel) / grid) * grid - origin;
    return {slide.start.x + snapped * dx, slide.start.z + snapped * dz};
}

} // namespace

// ---------------------------------------------------------------------------
// Pusher / Heavy ball / Detectors
// ---------------------------------------------------------------------------

SlidePusher Solver::fit_pusher(const SlidePusher& slide, const Ways& ways) {
    const double dx = slide.pusher.axis.first;
    const double dz = slide.pusher.axis.second;
    const double y = slide.start.y - 1.1;

    auto is_sup = [&](double along, double across) {
        const auto [px, pz] = pusher_axis_point(slide, -along, 0.5);
        const btk::core::Vec3d pt{px - across * dz, y, pz + across * dx};
        const auto nd = nearest_node(ways.ground, pt, 2);
        if (!nd.has_value()) return false;
        const auto pl = ways.place_of(*nd);
        return pl.has_value() && btk::core::v_dist(*pl, pt) <= 1.5;
    };

    const std::vector<std::vector<double>> offset_sets = {{0.0, -1.5, 1.5}, {0.0}};
    for (const auto& offsets : offset_sets) {
        for (double back : {14.0, 12.0, 10.5, 9.0, 7.5}) {
            bool ok = true;
            for (double along : {back, back + 1.5}) {
                for (double across : offsets) {
                    if (!is_sup(along, across)) { ok = false; break; }
                }
                if (!ok) break;
            }
            if (ok) {
                SlidePusher out = slide;
                out.run_back = back;
                return out;
            }
        }
    }
    return slide;
}

SlidePusher Solver::pusher_ball(
    const SlidePusher& slide,
    const std::shared_ptr<Ways>& ways,
    const btk::runtime::State& start,
    btk::core::Vec3d goal) {
    if (start.ball.empty() || (slide.ball.has_value() && start.ball == *slide.ball)) return slide;
    Guide g(ways, slide.approach(), nullptr, kFlightDoubt, ball_opt_to_lex(slide.ball));
    g.start_from(start.at, start.ball);
    if (g.remaining(start.at, start.ball) < kNowhere) {
        const auto steps = g.steps(start.at, start.ball, std::numeric_limits<double>::infinity());
        const auto& kinds = ways->kinds;
        std::string cur_ball = start.ball;
        bool blocked = false;
        for (const auto& st : steps) {
            const auto& sk = kinds[st.kind_id];
            const StepTag base = (sk.tag == StepTag::Grade) ? sk.inner_tag : sk.tag;
            const auto nid = ways->find_nid(st.to);
            const auto pid = ways->find_nid(st.from);
            const auto at = nid ? ways->places[*nid] : btk::core::Vec3d{};
            if (base == StepTag::Unknown ||
                (std::hypot(at.x - goal.x, at.z - goal.z) < kGoalReach &&
                 std::abs(at.y - goal.y) < kGoalReach)) {
                blocked = true;
                break;
            }
            const int cb = ball_to_lex(cur_ball);
            if (cb >= 0) {
                if ((base == StepTag::Ride || base == StepTag::Push) && !sk.detail.empty()) {
                    const std::string_view act = (base == StepTag::Ride) ? "ride" : "push";
                    if (btk::game::mechanism_step_penalty(act, sk.detail, cur_ball) >= 800.0) {
                        blocked = true; break;
                    }
                }
                if (nid && ways->on_top.count(*nid)) {
                    if (btk::game::mechanism_step_penalty("ride", part_kind(ways->on_top.at(*nid)), cur_ball) >= 800.0) {
                        blocked = true; break;
                    }
                } else if (pid && ways->on_top.count(*pid)) {
                    if (btk::game::mechanism_step_penalty("ride", part_kind(ways->on_top.at(*pid)), cur_ball) >= 800.0) {
                        blocked = true; break;
                    }
                }
                if (nid && ways->in_way.count(*nid)) {
                    if (btk::game::mechanism_step_penalty("push", part_kind(ways->in_way.at(*nid)), cur_ball) >= 800.0) {
                        blocked = true; break;
                    }
                }
            }
            cur_ball = std::string(kBallsLex[static_cast<std::size_t>(st.bidx)]);
        }
        if (!blocked) return slide;
    }
    SlidePusher out = slide;
    out.ball = std::nullopt;
    return out;
}

std::string Solver::mechanism_module(const Objective& obj) {
    return split_module_prefix(objective_part(obj));
}

std::optional<std::string> Solver::pick_heavy_ball(
    const std::shared_ptr<Ways>& ways,
    const btk::runtime::State& start,
    btk::core::Vec3d approach,
    double stone_bias) {
    const auto& kinds = ways->kinds;
    struct RankItem {
        bool has_unknown;
        bool has_hazard;
        bool has_doubted;
        double adj;
        int order_i;
        std::string mat;
        bool operator<(const RankItem& o) const {
            return std::tie(has_unknown, has_hazard, has_doubted, adj, order_i) <
                   std::tie(o.has_unknown, o.has_hazard, o.has_doubted, o.adj, o.order_i);
        }
    };

    auto score = [&](double doubt) {
        std::vector<RankItem> out;
        auto ft = ways->forward_tree(start.at, start.ball, doubt);
        const std::array<std::string, 2> mats = {"Stone", "Wood"};
        for (int oi = 0; oi < 2; ++oi) {
            const std::string& mat = mats[static_cast<std::size_t>(oi)];
            double rem = ft.has_value() ? ft->cost(approach, mat) : std::numeric_limits<double>::infinity();
            std::vector<StepRecord> steps;
            if (std::isfinite(rem)) {
                if (rem >= kNowhere) continue;
                steps = ft->steps_to(approach, mat);
            } else {
                Guide g(ways, approach, nullptr, doubt, ball_to_lex(mat));
                g.start_from(start.at, start.ball);
                rem = g.remaining(start.at, start.ball);
                if (rem >= kNowhere) continue;
                steps = g.steps(start.at, start.ball, std::numeric_limits<double>::infinity());
            }
            bool has_unknown = false, has_hazard = false, has_doubted = false;
            std::string cur_ball = start.ball;
            for (const auto& st : steps) {
                const auto& sk = kinds[st.kind_id];
                const StepTag base = (sk.tag == StepTag::Grade) ? sk.inner_tag : sk.tag;
                if (base == StepTag::Unknown) {
                    has_unknown = true;
                } else {
                    const int cb = ball_to_lex(cur_ball);
                    if (cb >= 0) {
                        if ((base == StepTag::Ride || base == StepTag::Push) && !sk.detail.empty()) {
                            const std::string_view act = (base == StepTag::Ride) ? "ride" : "push";
                            if (btk::game::mechanism_step_penalty(act, sk.detail, cur_ball) >= 800.0) {
                                has_hazard = true;
                            }
                        } else if (base == StepTag::Flight && sk.val1 > kTopSpeedLex[static_cast<std::size_t>(cb)] + 1e-9) {
                            has_doubted = true;
                        }
                        if (!has_hazard) {
                            const auto nid = ways->find_nid(st.to);
                            const auto pid = ways->find_nid(st.from);
                            if (nid && ways->on_top.count(*nid) &&
                                btk::game::mechanism_step_penalty("ride", part_kind(ways->on_top.at(*nid)), cur_ball) >= 800.0) {
                                has_hazard = true;
                            } else if (pid && ways->on_top.count(*pid) &&
                                btk::game::mechanism_step_penalty("ride", part_kind(ways->on_top.at(*pid)), cur_ball) >= 800.0) {
                                has_hazard = true;
                            }
                            if (nid && ways->in_way.count(*nid) &&
                                btk::game::mechanism_step_penalty("push", part_kind(ways->in_way.at(*nid)), cur_ball) >= 800.0) {
                                has_hazard = true;
                            }
                        }
                    }
                }
                cur_ball = std::string(kBallsLex[static_cast<std::size_t>(st.bidx)]);
            }
            const double adj = rem - (mat == "Stone" ? stone_bias : 0.0);
            out.push_back(RankItem{has_unknown, has_hazard, has_doubted, adj, oi, mat});
        }
        return out;
    };

    auto ranked = score(kFlightDoubt);
    if (ranked.empty()) return std::nullopt;
    if (ranked.size() > 1 && std::all_of(ranked.begin(), ranked.end(), [](const RankItem& r) { return r.has_doubted; })) {
        auto safe = score(50000.0);
        if (!safe.empty()) ranked = std::move(safe);
    }
    return std::min_element(ranked.begin(), ranked.end())->mat;
}

std::vector<ClearFan> Solver::fan_blockers(
    const btk::runtime::State& there,
    const btk::runtime::State& start,
    const std::map<int, btk::extract::SceneObject>& loose_map,
    const std::shared_ptr<Ways>& ways) {
    const auto& bodies = there.bodies();
    if (!bodies.has_value() || fans().empty() || loose_map.empty()) return {};
    std::vector<ClearFan> found;
    auto ft = ways->forward_tree(start.at, start.ball);
    for (const auto& fan : fans()) {
        const double fx = 0.5 * (fan.low.x + fan.high.x);
        const double fz = 0.5 * (fan.low.z + fan.high.z);
        const double fy = fan.low.y;
        const double x0 = fan.low.x - kBallUp, x1 = fan.high.x + kBallUp;
        const double z0 = fan.low.z - kBallUp, z1 = fan.high.z + kBallUp;
        std::optional<std::tuple<double, int, std::string>> lowest;
        for (const auto& [body, part] : loose_map) {
            auto bit = bodies->find(body);
            if (bit == bodies->end()) continue;
            if (!btk::game::is_fan_blocker_kind(part_kind(part.name))) continue;
            const auto& bp = bit->second.position;
            if (bp.x >= x0 && bp.x <= x1 && bp.z >= z0 && bp.z <= z1 &&
                bp.y >= fy - 2.0 * kBallUp && bp.y <= fan.high.y + 2.0) {
                if (!lowest.has_value() || bp.y < std::get<0>(*lowest)) {
                    lowest = {bp.y, body, part.name};
                }
            }
        }
        if (!lowest.has_value()) continue;
        struct BestApp { double rem; btk::core::Vec3d at; std::pair<double, double> dir; std::string mat; };
        std::optional<BestApp> best_app;
        constexpr double dirs[4][2] = {{1.0, 0.0}, {-1.0, 0.0}, {0.0, 1.0}, {0.0, -1.0}};
        for (const auto& d : dirs) {
            for (double back : {7.5, 10.5, 13.5}) {
                const btk::core::Vec3d probe{fx - back * d[0], fy, fz - back * d[1]};
                const auto nd = nearest_node(ways->ground, probe, 3);
                if (!nd.has_value()) continue;
                const auto at = ways->place_of(*nd);
                if (!at.has_value()) continue;
                if (std::hypot(at->x - probe.x, at->z - probe.z) > 3.5 || std::abs(at->y - fy) > 4.5) continue;
                auto mat = pick_heavy_ball(ways, start, *at, 0.0);
                if (!mat.has_value()) continue;
                double rem = ft.has_value() ? ft->cost(*at, *mat) : std::numeric_limits<double>::infinity();
                if (!std::isfinite(rem)) {
                    Guide g(ways, *at, nullptr, kFlightDoubt, ball_to_lex(*mat));
                    g.start_from(start.at, start.ball);
                    rem = g.remaining(start.at, start.ball);
                }
                if (!best_app.has_value() || rem < best_app->rem) {
                    best_app = BestApp{rem, *at, {d[0], d[1]}, *mat};
                }
                break;
            }
        }
        if (best_app.has_value()) {
            found.push_back(ClearFan{
                std::get<2>(*lowest), std::get<1>(*lowest), {fx, fy, fz},
                best_app->at, best_app->dir, best_app->mat});
        }
    }
    return found;
}

std::vector<FlipFlaps> Solver::flaps(
    const btk::runtime::State& there,
    const btk::runtime::State& start,
    const std::map<int, btk::extract::SceneObject>& loose_map,
    const std::shared_ptr<Ways>& ways) {
    const auto& bodies = there.bodies();
    const auto& turns = there.turns();
    if (!bodies.has_value() || !turns.has_value()) return {};

    std::map<std::string, std::pair<double, double>> axes_by_mod;
    for (const auto& [_, part] : loose_map) {
        if (part_kind(part.name) != "P_Modul_19_Axis") continue;
        auto pts = packed_points(part);
        if (pts.empty()) continue;
        double minx = pts[0].x, maxx = pts[0].x, minz = pts[0].z, maxz = pts[0].z;
        for (const auto& p : pts) {
            minx = std::min(minx, p.x); maxx = std::max(maxx, p.x);
            minz = std::min(minz, p.z); maxz = std::max(maxz, p.z);
        }
        axes_by_mod[split_module_prefix(part.name)] = (maxx - minx >= maxz - minz)
            ? std::make_pair(1.0, 0.0) : std::make_pair(0.0, 1.0);
    }

    std::vector<FlipFlaps> found;
    for (const auto& [body, part] : loose_map) {
        if (part_kind(part.name) != "P_Modul_19_Flaps") continue;
        auto tit = turns->find(body);
        auto bit = bodies->find(body);
        if (tit == turns->end() || bit == bodies->end()) continue;
        const auto c = bit->second.position;
        auto pts = packed_points(part);
        if (pts.empty()) continue;
        double ux = 0.0, uz = 0.0; int uc = 0;
        for (const auto& p : pts) {
            if (p.y > c.y + 2.5) { ux += p.x; uz += p.z; ++uc; }
        }
        if (uc == 0) continue;
        ux /= uc; uz /= uc;
        std::pair<double, double> ax_vec{0.0, 0.0};
        if (auto ait = axes_by_mod.find(split_module_prefix(part.name)); ait != axes_by_mod.end()) {
            ax_vec = ait->second;
        } else {
            const double dxu = ux - c.x, dzu = uz - c.z;
            const double ln = std::hypot(dxu, dzu);
            if (ln < 1.0) continue;
            ax_vec = {dxu / ln, dzu / ln};
        }
        const double ax = ax_vec.first, az = ax_vec.second;
        const double px = -az, pz = ax;
        const double u_along = (ux - c.x) * ax + (uz - c.z) * az;
        double fx = 0.0, fz = 0.0; int fc = 0;
        for (const auto& p : pts) {
            if (std::abs(p.y - c.y) < 2.0 && ((p.x - c.x) * ax + (p.z - c.z) * az) * u_along < -1.0) {
                fx += p.x; fz += p.z; ++fc;
            }
        }
        if (fc == 0) continue;
        fx /= fc; fz /= fc;
        const double lever = (fx - c.x) * px + (fz - c.z) * pz;
        if (std::abs(lever) < 0.5) continue;
        const double sign = (lever < 0.0) ? 1.0 : -1.0;
        FlipFlaps probe;
        probe.part = part.name;
        probe.body = body;
        probe.flap_at = {c.x + u_along * ax, c.y, c.z + u_along * az};
        probe.towards = {sign * px, sign * pz};
        probe.initial_axes = tit->second;
        const auto app = probe.approach();
        const auto nd = nearest_node(ways->ground, app, 3);
        if (!nd.has_value()) continue;
        const auto pl = ways->place_of(*nd);
        if (!pl.has_value() || std::hypot(pl->x - app.x, pl->z - app.z) > 4.0) continue;
        auto mat = pick_heavy_ball(ways, start, app);
        if (!mat.has_value()) continue;
        probe.material_kind = *mat;
        found.push_back(std::move(probe));
    }
    return found;
}

std::vector<TipSeesaw> Solver::seesaws(
    int sector,
    const btk::runtime::State& there,
    const btk::runtime::State& start,
    const std::map<int, btk::extract::SceneObject>& loose_map,
    const std::shared_ptr<Ways>& ways,
    const std::vector<std::pair<btk::core::Vec3d, std::optional<std::string>>>* targets) {
    const auto& bodies = there.bodies();
    const auto& turns = there.turns();
    if (!bodies.has_value() || !turns.has_value()) return {};
    bool has_wippe = false;
    for (const auto& [_, p] : loose_map) {
        if (part_kind(p.name) == "P_Modul_30_Wippe") { has_wippe = true; break; }
    }
    if (!has_wippe) return {};

    const auto goal_pt = ground().marks.at(goals()[static_cast<std::size_t>(sector - 1)]);
    std::vector<std::pair<btk::core::Vec3d, std::optional<std::string>>> def_targets{{goal_pt, std::nullopt}};
    const auto& check_targets = targets ? *targets : def_targets;

    std::vector<std::shared_ptr<Ways>> cand_ways_list{ways};
    if (ways->terrain_search) cand_ways_list.push_back(std::make_shared<Ways>(ways->regular()));
    std::vector<std::optional<ForwardTree>> fts;
    for (const auto& cw : cand_ways_list) fts.push_back(cw->forward_tree(start.at, start.ball));

    std::vector<btk::core::Vec3d> blocked_pts;
    for (const auto& [tgt, tgt_ball] : check_targets) {
        for (std::size_t ci = 0; ci < cand_ways_list.size(); ++ci) {
            const auto& cw = cand_ways_list[ci];
            if (fts[ci].has_value() && std::isfinite(ft_cost_with_ball(*fts[ci], tgt, tgt_ball))) continue;
            Guide g(cw, tgt, nullptr, kFlightDoubt, ball_opt_to_lex(tgt_ball));
            g.start_from(start.at, start.ball);
            if (g.remaining(start.at, start.ball) >= kNowhere) continue;
            for (const auto& st : g.steps(start.at, start.ball, std::numeric_limits<double>::infinity())) {
                const auto& sk = cw->kinds[st.kind_id];
                if (sk.tag == StepTag::Unknown && sk.detail == "P_Modul_30_Wippe") {
                    const auto pu = cw->place_of(st.from);
                    const auto pv = cw->place_of(st.to);
                    if (pu && pv && pv->y - pu->y > kMostRise) {
                        blocked_pts.push_back(*pu);
                        blocked_pts.push_back(*pv);
                    }
                }
            }
        }
    }
    std::set<std::string> need_balls;
    for (const auto& [_, tb] : check_targets) if (tb.has_value()) need_balls.insert(*tb);
    if (blocked_pts.empty() && need_balls.empty()) return {};

    std::map<std::tuple<std::string, int, int>, btk::core::Vec3d> trafo_clusters;
    if (!need_balls.empty()) {
        for (uint32_t nid = 0; nid < ways->targets_bidx.size(); ++nid) {
            const int tb = ways->targets_bidx[nid];
            if (tb < 0) continue;
            const std::string tball(kBallsLex[static_cast<std::size_t>(tb)]);
            if (!need_balls.count(tball)) continue;
            const auto tp = ways->places[nid];
            trafo_clusters.emplace(
                std::make_tuple(tball, static_cast<int>(std::nearbyint(tp.x / 8.0)),
                                static_cast<int>(std::nearbyint(tp.z / 8.0))),
                tp);
        }
    }

    std::vector<TipSeesaw> found;
    for (const auto& [body, part] : loose_map) {
        if (part_kind(part.name) != "P_Modul_30_Wippe") continue;
        auto tit = turns->find(body);
        auto bit = bodies->find(body);
        if (tit == turns->end() || bit == bodies->end()) continue;
        auto pts = packed_points(part);
        if (pts.empty()) continue;
        const auto c = bit->second.position;
        bool on_blocked = false;
        for (const auto& bp : blocked_pts) {
            if (btk::core::v_dist(bp, c) <= 16.0) { on_blocked = true; break; }
        }
        if (!on_blocked && trafo_clusters.empty()) continue;

        double y_lo = pts[0].y, y_hi = pts[0].y;
        for (const auto& p : pts) { y_lo = std::min(y_lo, p.y); y_hi = std::max(y_hi, p.y); }
        if (y_hi - y_lo < 1.5) continue;
        double lox = 0, loz = 0, hix = 0, hiz = 0; int loc = 0, hic = 0;
        for (const auto& p : pts) {
            if (p.y <= y_lo + 0.8) { lox += p.x; loz += p.z; ++loc; }
            if (p.y >= y_hi - 0.8) { hix += p.x; hiz += p.z; ++hic; }
        }
        if (loc == 0 || hic == 0) continue;
        const double sx = hix / hic - lox / loc, sz = hiz / hic - loz / loc;
        const double slen = std::hypot(sx, sz);
        if (slen < 4.0) continue;
        const double dx = sx / slen, dz = sz / slen;
        double u_min = 1e30, u_max = -1e30;
        for (const auto& p : pts) {
            const double u = (p.x - c.x) * dx + (p.z - c.z) * dz;
            u_min = std::min(u_min, u); u_max = std::max(u_max, u);
        }
        if (u_max - u_min < 8.0) continue;
        double lmx = 0, lmy = 0, lmz = 0, lymax = -1e30; int lc = 0;
        double hmx = 0, hmy = 0, hmz = 0, hymax = -1e30; int hc = 0;
        for (const auto& p : pts) {
            const double u = (p.x - c.x) * dx + (p.z - c.z) * dz;
            if (u <= u_min + 1.5) { lmx += p.x; lmy += p.y; lmz += p.z; lymax = std::max(lymax, p.y); ++lc; }
            if (u >= u_max - 1.5) { hmx += p.x; hmy += p.y; hmz += p.z; hymax = std::max(hymax, p.y); ++hc; }
        }
        if (lc == 0 || hc == 0) continue;
        lmx /= lc; lmy /= lc; lmz /= lc;
        hmx /= hc; hmy /= hc; hmz /= hc;
        double vx = hmx - lmx, vy = hmy - lmy, vz = hmz - lmz;
        const double vlen = std::sqrt(vx * vx + vy * vy + vz * vz);
        if (vlen < 6.0 || vy / vlen < 0.08) continue;
        vx /= vlen; vy /= vlen; vz /= vlen;
        const auto& w = tit->second;
        const btk::core::Vec3d local_axis{
            vx * w[0] + vy * w[1] + vz * w[2],
            vx * w[3] + vy * w[4] + vz * w[5],
            vx * w[6] + vy * w[7] + vz * w[8],
        };
        TipSeesaw probe{part.name, body, {lmx, lymax, lmz}, {hmx, hymax, hmz}, {dx, dz}, local_axis, "Wood", false};
        if (probe.reached(start)) continue;
        const auto app = probe.approach();
        const auto nd = nearest_node(ways->ground, app, 3);
        if (!nd.has_value()) continue;
        const auto pl = ways->place_of(*nd);
        if (!pl.has_value() || std::hypot(pl->x - app.x, pl->z - app.z) > 4.0) continue;
        auto mat = pick_heavy_ball(ways, start, app, -40.0);
        if (!mat.has_value()) continue;
        bool trafo_island = false;
        if (!on_blocked) {
            const btk::core::Vec3d land{probe.high_at.x + 4.0 * dx, probe.low_at.y, probe.high_at.z + 4.0 * dz};
            auto ft_land = ways->forward_tree(land, *mat);
            auto ft_app_mat = ways->forward_tree(app, *mat);
            for (const auto& [tkey, tp] : trafo_clusters) {
                const auto& tball = std::get<0>(tkey);
                if (tball == *mat) continue;
                if (std::abs(tp.y - probe.low_at.y) > 6.0 ||
                    std::hypot(tp.x - probe.high_at.x, tp.z - probe.high_at.z) > 36.0 ||
                    (tp.x - c.x) * dx + (tp.z - c.z) * dz <= 0.0) continue;
                double rem_to_t = ft_land.has_value() ? ft_cost_with_ball(*ft_land, tp, std::nullopt) : std::numeric_limits<double>::infinity();
                if (!std::isfinite(rem_to_t)) {
                    Guide gt(ways, tp); gt.start_from(land, *mat); rem_to_t = gt.remaining(land, *mat);
                }
                if (rem_to_t >= 80.0) continue;
                auto ft_tp = ways->forward_tree(tp, tball);
                double rem_ret = ft_tp.has_value() ? ft_tp->cost(app, tball) : std::numeric_limits<double>::infinity();
                if (!std::isfinite(rem_ret)) {
                    Guide gr(ways, app, nullptr, kFlightDoubt, ball_to_lex(tball));
                    gr.start_from(tp, tball); rem_ret = gr.remaining(tp, tball);
                }
                if (rem_ret <= 500.0) continue;
                auto ft_app_tb = ways->forward_tree(app, tball);
                for (const auto& [tgt, tgt_ball] : check_targets) {
                    if (!tgt_ball.has_value() || *tgt_ball != tball) continue;
                    double rem_tb = ft_app_tb.has_value() ? ft_app_tb->cost(tgt, tball) : std::numeric_limits<double>::infinity();
                    std::optional<Guide> g_tgt;
                    if (!std::isfinite(rem_tb)) {
                        g_tgt.emplace(ways, tgt, nullptr, kFlightDoubt, ball_to_lex(tball));
                        g_tgt->start_from(app, tball); rem_tb = g_tgt->remaining(app, tball);
                    }
                    if (rem_tb >= kNowhere) continue;
                    double rem_mat = ft_app_mat.has_value() ? ft_app_mat->cost(tgt, tball) : std::numeric_limits<double>::infinity();
                    if (!std::isfinite(rem_mat)) {
                        if (!g_tgt.has_value()) g_tgt.emplace(ways, tgt, nullptr, kFlightDoubt, ball_to_lex(tball));
                        g_tgt->start_from(app, *mat); rem_mat = g_tgt->remaining(app, *mat);
                    }
                    if (rem_mat > rem_tb + 200.0) { trafo_island = true; break; }
                }
                if (trafo_island) break;
            }
            if (!trafo_island) continue;
        }
        probe.material_kind = *mat;
        probe.through = trafo_island;
        found.push_back(std::move(probe));
    }
    return found;
}

std::vector<RaiseLift> Solver::lifts(
    const btk::runtime::State& there,
    const std::map<int, btk::extract::SceneObject>& loose_map,
    const Ways& ways) {
    const auto& bodies = there.bodies();
    if (!bodies.has_value()) return {};
    std::map<std::string, std::map<std::string, std::pair<int, btk::core::Vec3d>>> modules;
    for (const auto& [body, part] : loose_map) {
        auto bit = bodies->find(body);
        if (bit == bodies->end() || !part.name.starts_with("P_Modul_03")) continue;
        const std::size_t col = part.name.find(':');
        const std::string mod = (col == std::string::npos) ? part.name : part.name.substr(0, col);
        const std::string piece = (col == std::string::npos) ? "" : part.name.substr(col + 1);
        modules[mod][piece] = {body, bit->second.position};
    }
    std::vector<RaiseLift> out;
    for (const auto& [mod, pieces] : modules) {
        std::optional<std::pair<int, btk::core::Vec3d>> floor;
        std::optional<btk::core::Vec3d> gate;
        std::vector<btk::core::Vec3d> walls;
        for (const auto& [k, v] : pieces) {
            if (k.ends_with("_Floor")) floor = v;
            else if (k.ends_with("_Gate")) gate = v.second;
            else if (k.find("_Wall") != std::string::npos) walls.push_back(v.second);
        }
        if (!floor.has_value() || !gate.has_value() || walls.empty()) continue;
        const auto c = floor->second;
        auto push_out = [&](btk::core::Vec3d at, double far) -> std::pair<double, double> {
            const double dx = at.x - c.x, dz = at.z - c.z;
            double len = std::hypot(dx, dz);
            if (len == 0.0) len = 1.0;
            return {c.x + far * dx / len, c.z + far * dz / len};
        };
        const auto [gx, gz] = push_out(*gate, kLiftGateOut);
        const auto nd = nearest_node(ways.ground, {gx, c.y, gz}, 3);
        if (!nd.has_value()) continue;
        const auto entry = ways.place_of(*nd);
        if (!entry.has_value() || std::hypot(entry->x - gx, entry->z - gz) > 3.5) continue;
        RaiseLift rl;
        rl.part = mod + ":P_Modul_03_Floor";
        rl.floor_body = floor->first;
        rl.centre = c;
        for (const auto& w : walls) rl.walls.push_back(push_out(w, kLiftWallOut));
        rl.gate = *entry;
        out.push_back(std::move(rl));
    }
    return out;
}

std::optional<btk::core::Vec3d> Solver::arm_paddle(
    btk::core::Vec3d hinge,
    const Ways& ways,
    const std::map<int, btk::extract::SceneObject>& loose_map) {
    for (const auto& [_, part] : loose_map) {
        if (part_kind(part.name) != "Modul17_Dreharme") continue;
        auto pts = packed_points(part);
        if (pts.empty()) continue;
        auto across = [&](const btk::core::Vec3d& p) { return std::hypot(p.x - hinge.x, p.z - hinge.z); };
        double min_d = 1e30, max_d = -1.0, min_y = 1e30;
        btk::core::Vec3d far{};
        for (const auto& p : pts) {
            const double d = across(p);
            if (d < min_d) min_d = d;
            if (d > max_d) { max_d = d; far = p; }
            if (p.y < min_y) min_y = p.y;
        }
        if (min_d > kArmReach) continue;
        const auto nd = nearest_node(ways.ground, {far.x, min_y - 1.0, far.z}, 3);
        if (!nd.has_value()) continue;
        const auto at = ways.place_of(*nd);
        if (!at.has_value() || std::hypot(at->x - far.x, at->z - far.z) > 3.5) continue;
        return btk::core::Vec3d{far.x, at->y, far.z};
    }
    return std::nullopt;
}

std::vector<DropBridge> Solver::drop_bridges(
    const btk::runtime::State& there,
    const btk::runtime::State& start,
    const std::map<int, btk::extract::SceneObject>& loose_map,
    const std::shared_ptr<Ways>& ways) {
    const auto& turns = there.turns();
    if (!turns.has_value()) return {};
    std::vector<DropBridge> bridges;
    for (const auto& [body, part] : loose_map) {
        if (part_kind(part.name) != "P_Modul_25_Bridge") continue;
        auto tit = turns->find(body);
        if (tit == turns->end() || std::abs(tit->second[1]) < 0.8) continue;
        double dx = -tit->second[3], dz = -tit->second[5];
        const double len = std::hypot(dx, dz);
        if (len < 0.5) continue;
        dx /= len; dz /= len;
        auto pts = packed_points(part);
        if (pts.empty()) continue;
        double minx = pts[0].x, maxx = pts[0].x, miny = pts[0].y, minz = pts[0].z, maxz = pts[0].z;
        for (const auto& p : pts) {
            minx = std::min(minx, p.x); maxx = std::max(maxx, p.x);
            miny = std::min(miny, p.y);
            minz = std::min(minz, p.z); maxz = std::max(maxz, p.z);
        }
        const btk::core::Vec3d hinge{0.5 * (minx + maxx), miny, 0.5 * (minz + maxz)};
        DropBridge probe;
        probe.part = part.name;
        probe.body = body;
        probe.hinge = hinge;
        probe.towards = {dx, dz};
        if (auto pad = arm_paddle(hinge, *ways, loose_map)) {
            aids_help_ = true;
            if (aids_) probe.paddle = *pad;
        }
        const auto app = probe.approach();
        const auto nd = nearest_node(ways->ground, app, 3);
        if (!nd.has_value()) continue;
        const auto pl = ways->place_of(*nd);
        if (!pl.has_value() || btk::core::v_dist(*pl, app) > 3.5) continue;
        auto mat = pick_heavy_ball(ways, start, app);
        if (!mat.has_value()) continue;
        probe.material_kind = *mat;
        bridges.push_back(std::move(probe));
    }
    return bridges;
}

} // namespace btk::autoplay
