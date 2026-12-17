#include "solve_detail.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <optional>
#include <queue>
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

btk::core::Vec3d mechanism_anchor(const Objective& obj) noexcept {
    return std::visit([](const auto& o) -> btk::core::Vec3d {
        using T = std::decay_t<decltype(o)>;
        if constexpr (std::is_same_v<T, PressSwitch>) return o.sw.pedal;
        else if constexpr (std::is_same_v<T, DropBridge>) return o.hinge;
        else if constexpr (std::is_same_v<T, FlipFlaps>) return o.flap_at;
        else if constexpr (std::is_same_v<T, TipSeesaw>) return o.low_at;
        else if constexpr (std::is_same_v<T, RaiseLift>) return o.centre;
        else if constexpr (std::is_same_v<T, ClearFan> || std::is_same_v<T, SurfBall>) return o.fan_at;
        else if constexpr (std::is_same_v<T, ClimbHelix> || std::is_same_v<T, RideRaft> ||
                           std::is_same_v<T, EscortChute> || std::is_same_v<T, EscortConvoy>) return o.entry_at;
        else if constexpr (std::is_same_v<T, SlidePusher>) return o.start;
        else if constexpr (std::is_same_v<T, LowerStack>) return o.crate;
        else return o.approach_pt;
    }, obj);
}

std::vector<StepRecord> ft_steps_with_ball(
    const ForwardTree& ft, btk::core::Vec3d goal, const std::optional<std::string>& goal_ball) {
    if (goal_ball.has_value() && !goal_ball->empty()) return ft.steps_to(goal, *goal_ball);
    std::string_view best_b = kBallsLex[0];
    double best = std::numeric_limits<double>::infinity();
    for (std::string_view b : kBallsLex) {
        const double c = ft.cost(goal, b);
        if (c < best) { best = c; best_b = b; }
    }
    return ft.steps_to(goal, best_b);
}

} // namespace

// ---------------------------------------------------------------------------
// Mechanism ordering, pending collection, route filtering
// ---------------------------------------------------------------------------

std::vector<Objective> Solver::order_mechanisms(
    const btk::runtime::State& there,
    const btk::runtime::State& start,
    const std::vector<Objective>& mechanisms) {
    if (mechanisms.size() <= 1) return mechanisms;
    auto w = ways(there);
    const std::size_t n = mechanisms.size();
    std::vector<std::string> modules(n);
    std::map<std::string, std::vector<std::size_t>> by_mod;
    for (std::size_t i = 0; i < n; ++i) {
        modules[i] = mechanism_module(mechanisms[i]);
        by_mod[modules[i]].push_back(i);
    }

    using KeyT = std::tuple<double, double, std::size_t>;
    std::vector<KeyT> keys(n);
    std::vector<std::set<std::size_t>> deps(n);
    std::vector<std::vector<std::size_t>> dependents(n);
    auto ft = w->forward_tree(start.at, start.ball);

    for (std::size_t i = 0; i < n; ++i) {
        const auto app = objective_approach(mechanisms[i]);
        const auto mat = objective_material(mechanisms[i]);
        double rem = ft.has_value() ? ft_cost_with_ball(*ft, app, mat) : std::numeric_limits<double>::infinity();
        std::vector<StepRecord> steps;
        if (std::isfinite(rem)) {
            steps = ft_steps_with_ball(*ft, app, mat);
        } else {
            Guide g(w, app, nullptr, kFlightDoubt, ball_opt_to_lex(mat));
            g.start_from(start.at, start.ball);
            rem = g.remaining(start.at, start.ball);
            steps = g.steps(start.at, start.ball, std::numeric_limits<double>::infinity());
        }
        keys[i] = {rem, btk::core::v_dist(app, start.at), i};
        std::set<std::string> touched;
        for (const auto& st : steps) {
            for (const auto& nd : {st.from, st.to}) {
                if (auto nid = w->find_nid(nd)) {
                    if (auto it = w->in_way.find(*nid); it != w->in_way.end()) {
                        touched.insert(split_module_prefix(it->second));
                    } else if (auto it2 = w->on_top.find(*nid); it2 != w->on_top.end()) {
                        touched.insert(split_module_prefix(it2->second));
                    }
                }
            }
        }
        for (const auto& mod : touched) {
            if (mod == modules[i]) continue;
            if (auto it = by_mod.find(mod); it != by_mod.end()) {
                for (std::size_t pre : it->second) {
                    if (pre != i && deps[i].insert(pre).second) dependents[pre].push_back(i);
                }
            }
        }
    }

    std::vector<int> indeg(n);
    std::priority_queue<KeyT, std::vector<KeyT>, std::greater<KeyT>> ready;
    for (std::size_t i = 0; i < n; ++i) {
        indeg[i] = static_cast<int>(deps[i].size());
        if (indeg[i] == 0) ready.push(keys[i]);
    }
    std::vector<Objective> ordered;
    ordered.reserve(n);
    std::vector<uint8_t> done(n, 0);
    while (ordered.size() < n) {
        if (ready.empty()) {
            std::size_t best_i = 0;
            bool has = false;
            for (std::size_t i = 0; i < n; ++i) {
                if (done[i]) continue;
                if (!has || indeg[i] < indeg[best_i] || (indeg[i] == indeg[best_i] && keys[i] < keys[best_i])) {
                    best_i = i; has = true;
                }
            }
            ready.push(keys[best_i]);
        }
        const std::size_t cur = std::get<2>(ready.top());
        ready.pop();
        if (done[cur]) continue;
        done[cur] = 1;
        ordered.push_back(mechanisms[cur]);
        for (std::size_t after : dependents[cur]) {
            if (done[after]) continue;
            if (--indeg[after] <= 0) ready.push(keys[after]);
        }
    }
    return ordered;
}

std::vector<LowerStack> Solver::stacks_before_mechanisms(
    const std::shared_ptr<Ways>& ways,
    const btk::runtime::State& start,
    const std::vector<Objective>& mechanisms,
    const std::vector<LowerStack>& stacks) {
    if (stacks.empty() || mechanisms.empty()) return {};
    auto ft = ways->forward_tree(start.at, start.ball);
    auto cost_of = [&](btk::core::Vec3d app, const std::optional<std::string>& mat) {
        if (ft.has_value()) {
            const double c = ft_cost_with_ball(*ft, app, mat);
            if (std::isfinite(c)) return c;
        }
        Guide g(ways, app, nullptr, kFlightDoubt, ball_opt_to_lex(mat));
        g.start_from(start.at, start.ball);
        return g.remaining(start.at, start.ball);
    };
    double furthest = -1.0;
    for (const auto& m : mechanisms) {
        const double c = cost_of(objective_approach(m), objective_material(m));
        if (c < kNowhere && c > furthest) furthest = c;
    }
    if (furthest < 0.0) return {};
    std::vector<LowerStack> out;
    for (const auto& s : stacks) {
        if (cost_of(s.approach(), s.material()) < furthest) out.push_back(s);
    }
    return out;
}

Solver::PendingMechanisms Solver::pending_mechanisms(
    int sector, const btk::runtime::State& there, const btk::runtime::State& start) {
    auto loose_map = loose(there);
    auto w = ways(there);
    const auto& sws = bridge_switches();
    const auto& pus = pushers();
    const auto& bodies = there.bodies();

    std::vector<Objective> mechs;
    for (const auto& [body, part] : loose_map) {
        if (auto sit = sws.find(part.name); sit != sws.end()) {
            PressSwitch ps;
            ps.sw = sit->second;
            ps.body = body;
            ps.ball = pick_heavy_ball(w, start, ps.approach()).value_or("Stone");
            mechs.push_back(std::move(ps));
        }
    }
    if (bodies.has_value()) {
        for (const auto& [body, part] : loose_map) {
            if (auto pit = pus.find(part.name); pit != pus.end()) {
                if (auto bit = bodies->find(body); bit != bodies->end()) {
                    SlidePusher sp;
                    sp.pusher = pit->second;
                    sp.body = body;
                    sp.start = bit->second.position;
                    mechs.push_back(fit_pusher(sp, *w));
                }
            }
        }
    }
    for (auto& db : drop_bridges(there, start, loose_map, w)) mechs.push_back(std::move(db));
    for (auto& fl : flaps(there, start, loose_map, w)) mechs.push_back(std::move(fl));

    const auto goal_pt = ground().marks.at(goals()[static_cast<std::size_t>(sector - 1)]);
    std::vector<std::pair<btk::core::Vec3d, std::optional<std::string>>> seesaw_targets{{goal_pt, std::nullopt}};
    for (const auto& m : mechs) seesaw_targets.emplace_back(objective_approach(m), objective_material(m));
    for (auto& ts : seesaws(sector, there, start, loose_map, w, &seesaw_targets)) mechs.push_back(std::move(ts));
    for (auto& cf : fan_blockers(there, start, loose_map, w)) mechs.push_back(std::move(cf));
    for (auto& rl : lifts(there, loose_map, *w)) mechs.push_back(std::move(rl));
    for (auto& sb : surf_balls(there, loose_map, *w)) mechs.push_back(std::move(sb));
    for (auto& hx : helices(sector, start, *w)) mechs.push_back(std::move(hx));
    for (auto& rf : rafts(sector, there, start, *w)) mechs.push_back(std::move(rf));
    for (auto& ec : escort_chutes(sector, there, start, *w)) mechs.push_back(std::move(ec));
    auto convoys = escort_convoys(sector, there, start, *w);
    std::set<int> convoy_stones;
    for (const auto& cv : convoys) {
        if (cv.stack_bay.has_value()) {
            for (const auto& [_, __, sid] : cv.stack_bay->stacks) convoy_stones.insert(sid);
        }
        mechs.push_back(cv);
    }

    std::vector<LowerStack> stacks;
    for (auto& s : stacks_of(there, loose_map)) {
        if (!convoy_stones.count(s.stone)) stacks.push_back(std::move(s));
    }
    filter_on_route(sector, there, start, mechs, stacks);

    for (auto& m : mechs) {
        if (std::holds_alternative<SlidePusher>(m)) {
            auto& sp = std::get<SlidePusher>(m);
            auto at_hand = pusher_ball(sp, w, start, goal_pt);
            if (at_hand.ball != sp.ball) {
                pushers_at_hand_help_ = true;
                if (pushers_at_hand_) sp = std::move(at_hand);
            }
        }
    }
    auto crates = crate_approaches(sector, there, start);

    auto by_y = stacks;
    std::sort(by_y.begin(), by_y.end(), [](const LowerStack& a, const LowerStack& b) {
        return a.crate.y < b.crate.y;
    });
    std::vector<LowerStack> ordered_stacks;
    std::vector<LowerStack> tier;
    auto flush_tier = [&]() {
        std::sort(tier.begin(), tier.end(), [&](const LowerStack& a, const LowerStack& b) {
            return btk::core::v_dist(a.crate, start.at) < btk::core::v_dist(b.crate, start.at);
        });
        ordered_stacks.insert(ordered_stacks.end(), tier.begin(), tier.end());
        tier.clear();
    };
    for (const auto& s : by_y) {
        if (!tier.empty() && s.crate.y - tier.back().crate.y > 2.5) flush_tier();
        tier.push_back(s);
    }
    if (!tier.empty()) flush_tier();

    auto early = stacks_before_mechanisms(w, start, mechs, ordered_stacks);
    std::vector<Objective> to_order = mechs;
    if (!early.empty()) {
        aids_help_ = true;
        if (aids_) {
            for (const auto& es : early) to_order.push_back(es);
            std::vector<LowerStack> rem;
            for (const auto& s : ordered_stacks) {
                bool is_early = false;
                for (const auto& es : early) if (es.stone == s.stone && es.part == s.part) { is_early = true; break; }
                if (!is_early) rem.push_back(s);
            }
            ordered_stacks = std::move(rem);
        }
    }

    auto ordered = order_mechanisms(there, start, to_order);
    PendingMechanisms pm;
    for (auto& o : ordered) pm.pending.push_back(std::move(o));
    for (const auto& s : ordered_stacks) pm.pending.push_back(s);
    for (const auto& c : crates) pm.pending.push_back(c);
    pm.stacks = std::move(stacks);
    pm.crates = std::move(crates);
    return pm;
}

void Solver::filter_on_route(
    int sector,
    const btk::runtime::State& there,
    const btk::runtime::State& start,
    std::vector<Objective>& mechanisms,
    std::vector<LowerStack>& stacks) {
    if (mechanisms.empty() && stacks.empty()) return;
    auto g = guide(sector, there);
    g->start_from(start.at, start.ball);
    const auto steps = g->steps(start.at, start.ball, std::numeric_limits<double>::infinity());
    if (steps.empty() || g->remaining(start.at, start.ball) >= kNowhere) return;

    auto prune_off_route_flaps = [&]() {
        bool any_flap = false;
        for (const auto& m : mechanisms) if (std::holds_alternative<FlipFlaps>(m)) { any_flap = true; break; }
        if (!any_flap) return;
        std::shared_ptr<Guide> ref_g = g;
        std::vector<StepRecord> ref_steps = steps;
        if (!terrain_search_) {
            terrain_search_ = true;
            try {
                ref_g = guide(sector, there);
                ref_g->start_from(start.at, start.ball);
                ref_steps = ref_g->steps(start.at, start.ball, std::numeric_limits<double>::infinity());
            } catch (...) {
                terrain_search_ = false;
                throw;
            }
            terrain_search_ = false;
        }
        if (ref_steps.empty() || ref_g->remaining(start.at, start.ball) >= kNowhere) return;
        const auto& rw = ref_g->ways();
        for (const auto& st : ref_steps) {
            const auto& rk = rw.kinds[st.kind_id];
            const StepTag base = (rk.tag == StepTag::Grade) ? rk.inner_tag : rk.tag;
            if (base == StepTag::Unknown || base == StepTag::Climb ||
                (rk.tag == StepTag::Flight && rk.val1 > kEasySpeed)) {
                return;
            }
        }
        std::vector<btk::core::Vec3d> ref_path;
        for (const auto& st : ref_steps) {
            if (auto p = rw.place_of(st.to)) ref_path.push_back(*p);
        }
        for (const auto& other : mechanisms) {
            if (std::holds_alternative<FlipFlaps>(other)) continue;
            Guide og(ref_g->shared_ways(), objective_approach(other), nullptr, kFlightDoubt,
                     ball_opt_to_lex(objective_material(other)));
            og.start_from(start.at, start.ball);
            if (og.remaining(start.at, start.ball) < kNowhere) {
                for (const auto& st : og.steps(start.at, start.ball, std::numeric_limits<double>::infinity())) {
                    if (auto p = rw.place_of(st.to)) ref_path.push_back(*p);
                }
            }
        }
        mechanisms.erase(std::remove_if(mechanisms.begin(), mechanisms.end(), [&](const Objective& m) {
            if (!std::holds_alternative<FlipFlaps>(m)) return false;
            const auto fa = std::get<FlipFlaps>(m).flap_at;
            for (const auto& p : ref_path) if (btk::core::v_dist(p, fa) < 8.0) return false;
            return true;
        }), mechanisms.end());
    };

    const auto& w = g->ways();
    for (const auto& st : steps) {
        const auto& sk = w.kinds[st.kind_id];
        const StepTag base = (sk.tag == StepTag::Grade) ? sk.inner_tag : sk.tag;
        if (base == StepTag::Push || base == StepTag::Ride ||
            base == StepTag::BlockedLaunch || base == StepTag::BlockedLift ||
            base == StepTag::Unknown) {
            prune_off_route_flaps();
            return;
        }
        if (base == StepTag::Flight && sk.val1 > kEasySpeed) {
            prune_off_route_flaps();
            return;
        }
        if (!w.terrain_search) {
            const auto pid = w.find_nid(st.from), nid = w.find_nid(st.to);
            if (base == StepTag::Climb ||
                (pid && (w.in_way.count(*pid) || w.on_top.count(*pid))) ||
                (nid && (w.in_way.count(*nid) || w.on_top.count(*nid)))) {
                prune_off_route_flaps();
                return;
            }
        }
    }

    std::vector<btk::core::Vec3d> path;
    path.reserve(steps.size());
    for (const auto& st : steps) {
        if (auto p = w.place_of(st.to)) path.push_back(*p);
    }
    mechanisms.erase(std::remove_if(mechanisms.begin(), mechanisms.end(), [&](const Objective& m) {
        const auto anc = mechanism_anchor(m);
        for (const auto& p : path) if (btk::core::v_dist(p, anc) < 15.0) return false;
        return true;
    }), mechanisms.end());
    stacks.erase(std::remove_if(stacks.begin(), stacks.end(), [&](const LowerStack& s) {
        for (const auto& p : path) if (btk::core::v_dist(p, s.crate) < 15.0) return false;
        return true;
    }), stacks.end());
}

bool Solver::checkpoint_entry_lost(const btk::runtime::State& before, const btk::runtime::State& after) {
    if (after.deaths != before.deaths || after.checkpoints != before.checkpoints || after.ball.empty()) {
        return true;
    }
    if (after.velocity.y < -0.15) return true;
    const auto& gm = ground();
    const auto nd = nearest_node(gm, after.at, 2);
    if (!nd.has_value()) return true;
    const auto hs = gm.layers_at(nd->i, nd->j);
    if (static_cast<std::size_t>(nd->k) >= hs.size()) return true;
    const double floor_y = hs[static_cast<std::size_t>(nd->k)];
    if (std::abs((after.at.y - kBallUp) - floor_y) > 3.5) return true;

    double ref_y = before.at.y;
    const int32_t bi = static_cast<int32_t>(std::floor(before.at.x / kCellSize));
    const int32_t bj = static_cast<int32_t>(std::floor(before.at.z / kCellSize));
    double max_below = -1e30;
    bool has_below = false;
    for (double h : gm.layers_at(bi, bj)) {
        if (h <= before.at.y - kBallUp + 1.0) {
            max_below = std::max(max_below, h);
            has_below = true;
        }
    }
    if (has_below && before.at.y - kBallUp > max_below + 1.5 && before.at.y - max_below <= 14.0) {
        ref_y = std::min(ref_y, max_below + kBallUp);
    }
    return after.at.y < ref_y - 4.0;
}

} // namespace btk::autoplay
