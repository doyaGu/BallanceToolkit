#include "solve_detail.hpp"
#include "btk/autoplay/goal_policy.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace btk::autoplay {

using solve_detail::ball_opt_to_lex;

MechanismSearch Solver::mechanism_search(
    const Objective& objective, const btk::runtime::State& there, const btk::runtime::State& start) {
    auto w = ways(there);
    if (std::holds_alternative<ReachFloor>(objective)) {
        const auto& rf = std::get<ReachFloor>(objective);
        if (rf.run_up) {
            auto mw = w->with_momentum(2);
            return MechanismSearch{
                rf.part, "stone approach to",
                mw.has_value() ? std::make_shared<Ways>(std::move(*mw)) : w,
                {objective}, kReturnTries, 0.0,
            };
        }
        return MechanismSearch{
            rf.part, "return",
            std::make_shared<Ways>(w->supported_routes(rf.avoid, !rf.avoid.has_value())),
            {objective}, kReturnTries, kFlightDoubt,
        };
    }

    auto full_w = w;
    if ((std::holds_alternative<LowerStack>(objective) || std::holds_alternative<PressSwitch>(objective)) &&
        !w->terrain_search) {
        std::set<std::string> lkey;
        for (const auto& [_, p] : loose(there)) lkey.insert(p.name);
        if (auto it = ways_cache_.find(lkey); it != ways_cache_.end()) full_w = it->second;
    }

    if (std::holds_alternative<LowerStack>(objective)) {
        const auto& ls = std::get<LowerStack>(objective);
        std::vector<Objective> acts;
        for (auto& a : stack_actions(ls, full_w, start)) acts.push_back(std::move(a));
        return MechanismSearch{ls.part, "stack", full_w, std::move(acts), kStackTries, kFlightDoubt};
    }
    if (std::holds_alternative<DropBridge>(objective)) {
        auto fitted = fit_drop_bridge(std::get<DropBridge>(objective), *w);
        std::vector<Objective> acts{fitted};
        const std::string alt = (fitted.material_kind == "Stone") ? "Wood" : "Stone";
        if (!target_unreachable(w, fitted.approach(), start, alt)) {
            DropBridge a2 = fitted; a2.material_kind = alt;
            acts.push_back(std::move(a2));
        }
        const int lim = acts.size() > 1 ? (kBridgeTries + kBridgeTries / 2) : kBridgeTries;
        return MechanismSearch{fitted.part, "drawbridge", w, std::move(acts), lim, kFlightDoubt};
    }
    if (std::holds_alternative<FlipFlaps>(objective)) {
        const auto& fl = std::get<FlipFlaps>(objective);
        const btk::core::Vec3d far_pt{fl.flap_at.x + 7.5 * fl.towards.first, fl.flap_at.y, fl.flap_at.z + 7.5 * fl.towards.second};
        const auto fn = nearest_node(w->ground, far_pt, 3);
        bool has_far = false;
        if (fn.has_value()) {
            if (auto pl = w->place_of(*fn)) {
                has_far = std::hypot(pl->x - far_pt.x, pl->z - far_pt.z) <= 3.5 &&
                          std::abs(pl->y - fl.flap_at.y) <= 3.0;
            }
        }
        FlipFlaps primary = fl;
        if (has_far) primary.through = true;
        std::vector<Objective> acts{primary};
        const std::string alt = (fl.material_kind == "Stone") ? "Wood" : "Stone";
        if (!target_unreachable(w, fl.approach(), start, alt)) {
            FlipFlaps a2 = fl; a2.material_kind = alt;
            acts.push_back(std::move(a2));
        } else if (has_far) {
            acts.push_back(fl);
        }
        const int lim = acts.size() > 1 ? (kBridgeTries + kBridgeTries / 2) : kBridgeTries;
        return MechanismSearch{fl.part, "flaps", w, std::move(acts), lim, kFlightDoubt};
    }
    if (std::holds_alternative<SurfBall>(objective)) {
        const auto& sb = std::get<SurfBall>(objective);
        btk::core::Vec3d stage = sb.fan_at;
        for (double ds : {5.0, 6.0, 4.0}) {
            bool picked = false;
            constexpr int offs[4][2] = {{-1, 0}, {1, 0}, {0, -1}, {0, 1}};
            for (const auto& o : offs) {
                const double px = sb.fan_at.x + ds * o[0], pz = sb.fan_at.z + ds * o[1];
                const int32_t ci = static_cast<int32_t>(std::floor(px / kCellSize));
                const int32_t cj = static_cast<int32_t>(std::floor(pz / kCellSize));
                for (double h : w->ground.layers_at(ci, cj)) {
                    const RailNode rn{ci, cj, h};
                    const bool is_rail = std::find(w->ground.rails.begin(), w->ground.rails.end(), rn) != w->ground.rails.end();
                    if (std::abs(h - sb.fan_at.y) <= 2.0 && !is_rail) {
                        stage = {px, h, pz}; picked = true; break;
                    }
                }
                if (picked) break;
            }
            if (picked) break;
        }
        return MechanismSearch{
            sb.part, "surf", w,
            {ReachFloor{sb.part, stage, sb.material(), std::nullopt, false, 5.0}},
            kSwitchTries, kFlightDoubt,
        };
    }
    if (std::holds_alternative<ClimbHelix>(objective)) {
        const auto& hx = std::get<ClimbHelix>(objective);
        return MechanismSearch{
            hx.part, "helix", w,
            {ReachFloor{hx.part, hx.entry_at, hx.material(), std::nullopt, false, 5.5}},
            kRetryTries, kFlightDoubt,
        };
    }
    if (std::holds_alternative<RideRaft>(objective)) {
        const auto& rf = std::get<RideRaft>(objective);
        return MechanismSearch{
            rf.part, "raft", w,
            {ReachFloor{rf.part, rf.entry_at, rf.material(), std::nullopt, false, 6.0}},
            kSwitchTries, kFlightDoubt,
        };
    }
    if (std::holds_alternative<EscortChute>(objective)) {
        const auto& ec = std::get<EscortChute>(objective);
        return MechanismSearch{
            ec.part, "escort", w,
            {ReachFloor{ec.part, ec.entry_at, ec.material(), std::nullopt, false, 6.0}},
            kSwitchTries, kFlightDoubt,
        };
    }
    if (std::holds_alternative<EscortConvoy>(objective)) {
        const auto& cv = std::get<EscortConvoy>(objective);
        return MechanismSearch{
            cv.part, "convoy", w,
            {ReachFloor{cv.part, cv.entry_at, cv.material(), std::nullopt, false, 6.0}},
            kSwitchTries, kFlightDoubt,
        };
    }
    if (std::holds_alternative<TipSeesaw>(objective)) {
        const auto& ts = std::get<TipSeesaw>(objective);
        const btk::core::Vec3d exit_pt{
            ts.high_at.x + 4.5 * ts.towards.first, ts.low_at.y, ts.high_at.z + 4.5 * ts.towards.second};
        bool has_exit = false;
        if (auto en = nearest_node(w->ground, exit_pt, 3)) {
            if (auto pl = w->place_of(*en)) {
                has_exit = std::hypot(pl->x - exit_pt.x, pl->z - exit_pt.z) <= 3.5 &&
                           std::abs(pl->y - ts.low_at.y) <= 4.0;
            }
        }
        TipSeesaw primary = ts;
        if (has_exit) primary.through = true;
        std::vector<Objective> acts{primary};
        const std::string alt = (ts.material_kind == "Wood") ? "Stone" : "Wood";
        if (!target_unreachable(w, ts.approach(), start, alt)) {
            TipSeesaw a2 = primary; a2.material_kind = alt;
            acts.push_back(std::move(a2));
        } else if (has_exit) {
            acts.push_back(ts);
        }
        const int lim = acts.size() > 1 ? (kBridgeTries + kBridgeTries / 2) : kBridgeTries;
        return MechanismSearch{ts.part, "seesaw", w, std::move(acts), lim, kFlightDoubt};
    }
    if (std::holds_alternative<ClearFan>(objective)) {
        const auto& cf = std::get<ClearFan>(objective);
        std::vector<Objective> acts{cf};
        const std::string alt = (cf.material_kind == "Wood") ? "Stone" : "Wood";
        if (!target_unreachable(w, cf.approach(), start, alt)) {
            ClearFan a2 = cf; a2.material_kind = alt;
            acts.push_back(std::move(a2));
        }
        return MechanismSearch{cf.part, "fan blocker", w, std::move(acts), kBridgeTries, kFlightDoubt};
    }
    if (std::holds_alternative<RaiseLift>(objective)) {
        const auto& rl = std::get<RaiseLift>(objective);
        RaiseLift wood = rl;
        wood.wall_radius = 8.8;
        wood.push_frames = 75;
        auto fw = w;
        if (!w->terrain_search) {
            std::set<std::string> lkey;
            for (const auto& [_, p] : loose(there)) lkey.insert(p.name);
            if (auto it = ways_cache_.find(lkey); it != ways_cache_.end()) fw = it->second;
        }
        auto ex = lift_exit(rl, *w);
        RaiseLift stone = rl;
        stone.material_kind = "Stone";
        stone.wall_radius = 7.4;
        stone.push_frames = 90;
        stone.exit_to = ex;
        const bool stone_ok = ex.has_value() && !target_unreachable(w, rl.approach(), start, std::string("Stone"));
        auto pref = pick_heavy_ball(fw, start, rl.approach(), -40.0);
        std::vector<Objective> acts;
        if (stone_ok && pref.has_value() && *pref == "Stone") {
            const bool wood_ok = !target_unreachable(fw, rl.approach(), start, std::string("Wood"));
            acts.push_back(stone);
            if (wood_ok) acts.push_back(wood);
        } else {
            acts.push_back(wood);
            if (stone_ok) acts.push_back(stone);
        }
        const int lim = acts.size() > 1 ? (kLiftTries + kLiftTries / 2) : kLiftTries;
        return MechanismSearch{rl.part, "lift", w, std::move(acts), lim, kFlightDoubt};
    }

    auto acts = mechanism_actions(objective, there, full_w.get());
    if (std::holds_alternative<PressSwitch>(objective)) {
        const auto& ps = std::get<PressSwitch>(objective);
        const std::string alt = (ps.ball == "Stone") ? "Wood" : "Stone";
        if (!target_unreachable(full_w, ps.approach(), start, alt)) {
            PressSwitch a2 = ps; a2.ball = alt;
            acts.push_back(std::move(a2));
        }
        const int lim = acts.size() > 1 ? ((kSwitchTries * 7) / 4) : kSwitchTries;
        return MechanismSearch{ps.sw.part, "switch", full_w, std::move(acts), lim, kFlightDoubt};
    }
    const auto& sp = std::get<SlidePusher>(objective);
    return MechanismSearch{sp.pusher.part, "pusher", w, std::move(acts), kPusherTries, kFlightDoubt};
}

void Solver::prune_bypassed_stacks(
    int sector,
    const btk::runtime::State& there,
    const std::shared_ptr<PoolSim>& entry,
    std::deque<Objective>& pending,
    const LowerStack* cleared_stack) {
    const auto& state = entry->state();
    auto probe_sk = make_seeker(sector, there, entry, 0);
    auto lw = probe_sk->live_guide()->shared_ways();
    probe_sk->close();

    const Objective* next_obj = nullptr;
    for (const auto& m : pending) {
        if (!std::holds_alternative<LowerStack>(m)) { next_obj = &m; break; }
    }
    const btk::core::Vec3d target = next_obj
        ? objective_approach(*next_obj)
        : ground().marks.at(goals()[static_cast<std::size_t>(sector - 1)]);
    const auto t_ball = next_obj ? objective_material(*next_obj) : std::nullopt;
    Guide lg(lw, target, nullptr, kFlightDoubt, ball_opt_to_lex(t_ball));
    lg.start_from(state.at, state.ball);
    if (lg.remaining(state.at, state.ball) >= kNowhere) return;
    const auto steps = lg.steps(state.at, state.ball, std::numeric_limits<double>::infinity());
    bool has_unknown_or_hard = false;
    std::vector<btk::core::Vec3d> pts;
    for (const auto& st : steps) {
        const auto& sk = lw->kinds[st.kind_id];
        const StepTag base = (sk.tag == StepTag::Grade) ? sk.inner_tag : sk.tag;
        if (base == StepTag::Unknown || (base == StepTag::Flight && sk.val1 > kEasySpeed)) {
            has_unknown_or_hard = true;
        }
        if (auto pl = lw->place_of(st.to)) pts.push_back(*pl);
    }
    std::vector<double> deployed_tiers;
    if (!has_unknown_or_hard) {
        for (const auto& o : pending) {
            if (std::holds_alternative<LowerStack>(o) && std::get<LowerStack>(o).deployed(state)) {
                deployed_tiers.push_back(std::get<LowerStack>(o).crate.y);
            }
        }
        if (cleared_stack) deployed_tiers.push_back(cleared_stack->crate.y);
    }
    std::deque<Objective> kept;
    for (auto& item : pending) {
        if (std::holds_alternative<LowerStack>(item)) {
            const auto& ls = std::get<LowerStack>(item);
            if (!ls.deployed(state)) {
                bool on_path = false;
                for (const auto& p : pts) {
                    if (btk::core::v_dist(p, ls.crate) < 8.0 || btk::core::v_dist(p, ls.start) < 8.0) {
                        on_path = true; break;
                    }
                }
                if (!on_path) {
                    if (ls.crate.y > state.at.y + 3.5) continue;
                    bool same_tier = false;
                    for (double ty : deployed_tiers) if (std::abs(ty - ls.crate.y) <= 2.5) { same_tier = true; break; }
                    if (same_tier) continue;
                }
            }
        }
        kept.push_back(std::move(item));
    }
    pending = std::move(kept);
}

std::optional<FlipFlaps> Solver::return_flap(
    const FlipFlaps& flap,
    const btk::runtime::State& there,
    const std::shared_ptr<PoolSim>& entry,
    int sector) {
    const auto& state = entry->state();
    const auto& turns = state.turns();
    const auto& bodies = state.bodies();
    if (!turns.has_value() || !bodies.has_value()) return std::nullopt;
    auto tit = turns->find(flap.body);
    auto bit = bodies->find(flap.body);
    if (tit == turns->end() || bit == bodies->end()) return std::nullopt;
    const auto c = bit->second.position;
    const double rx = 2.0 * c.x - flap.flap_at.x, rz = 2.0 * c.z - flap.flap_at.z;
    if (std::hypot(rx - flap.flap_at.x, rz - flap.flap_at.z) < 2.0) return std::nullopt;
    const double rdx = -flap.towards.first, rdz = -flap.towards.second;
    auto w = ways(there);
    const btk::core::Vec3d app_raw{rx - 7.5 * rdx, flap.flap_at.y, rz - 7.5 * rdz};
    const auto nd = nearest_node(w->ground, app_raw, 4);
    if (!nd.has_value()) return std::nullopt;
    const auto ap = w->place_of(*nd);
    if (!ap.has_value() || std::hypot(ap->x - app_raw.x, ap->z - app_raw.z) > 4.5) return std::nullopt;

    auto probe_sk = make_seeker(sector, there, entry, 0);
    auto lg = probe_sk->live_guide();
    probe_sk->close();
    lg->start_from(state.at, state.ball);
    const auto live_steps = lg->steps(state.at, state.ball, std::numeric_limits<double>::infinity());
    bool turns_back = false, twin_unknown = false;
    for (std::size_t i = 0; i < live_steps.size(); ++i) {
        const auto pu = lg->ways().place_of(live_steps[i].from);
        const auto pv = lg->ways().place_of(live_steps[i].to);
        if (i < 30 && pv && std::hypot(pv->x - flap.flap_at.x, pv->z - flap.flap_at.z) < 4.5) turns_back = true;
        if (pu && lg->ways().kinds[live_steps[i].kind_id].tag == StepTag::Unknown &&
            std::hypot(pu->x - rx, pu->z - rz) < 10.0) {
            twin_unknown = true;
        }
        if (pu && pv && std::hypot(pu->x - rx, pu->z - rz) < 5.0 && pv->y < flap.flap_at.y - 3.0) {
            return std::nullopt;
        }
    }
    if (!turns_back && !twin_unknown) return std::nullopt;

    FlipFlaps cand{flap.part, flap.body, {rx, c.y, rz}, {rdx, rdz}, tit->second, flap.material_kind, true};
    Guide g_app(w, cand.approach(), nullptr, kFlightDoubt, ball_to_lex(cand.material_kind));
    g_app.start_from(state.at, state.ball);
    if (g_app.remaining(state.at, state.ball) > 220.0) return std::nullopt;
    for (const auto& st : g_app.steps(state.at, state.ball, std::numeric_limits<double>::infinity())) {
        if (w->kinds[st.kind_id].tag == StepTag::Unknown) return std::nullopt;
    }
    const btk::core::Vec3d far_pt{rx + 7.5 * rdx, flap.flap_at.y, rz + 7.5 * rdz};
    const auto goal_pt = ground().marks.at(goals()[static_cast<std::size_t>(sector - 1)]);
    Guide g_goal(w, goal_pt);
    g_goal.start_from(state.at, state.ball);
    g_goal.start_from(far_pt, cand.material_kind);
    if (g_goal.remaining(far_pt, cand.material_kind) >= g_goal.remaining(state.at, state.ball) - 10.0) {
        return std::nullopt;
    }
    return cand;
}

} // namespace btk::autoplay
