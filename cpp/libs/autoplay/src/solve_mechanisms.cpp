#include "btk/autoplay/solve.hpp"
#include "btk/game/catalog.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <queue>
#include <unordered_set>

namespace btk::autoplay {
namespace {

std::string fmt_g(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.12g", v == 0.0 ? 0.0 : v);
    return std::string(buf);
}

std::string split_module_prefix(std::string_view part_name) {
    const std::size_t col = part_name.find(':');
    return std::string(col == std::string_view::npos ? part_name : part_name.substr(0, col));
}

std::optional<int> ball_opt_to_lex(const std::optional<std::string>& b) {
    if (!b.has_value() || b->empty()) return std::nullopt;
    const int idx = ball_to_lex(*b);
    return (idx >= 0) ? std::optional<int>(idx) : std::nullopt;
}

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

std::string objective_identity_key(const Objective& obj) {
    return std::visit([](const auto& o) -> std::string {
        using T = std::decay_t<decltype(o)>;
        std::string k = std::to_string(typeid(T).hash_code()) + ":" + objective_part(o);
        if constexpr (std::is_same_v<T, PressSwitch> || std::is_same_v<T, SlidePusher> ||
                      std::is_same_v<T, DropBridge> || std::is_same_v<T, FlipFlaps> ||
                      std::is_same_v<T, TipSeesaw> || std::is_same_v<T, ClearFan> ||
                      std::is_same_v<T, SurfBall>) {
            k += "#" + std::to_string(o.body);
            if constexpr (std::is_same_v<T, FlipFlaps>) {
                k += "@" + fmt_g(o.flap_at.x) + "," + fmt_g(o.flap_at.z);
            }
        } else if constexpr (std::is_same_v<T, LowerStack>) {
            k += "#" + std::to_string(o.stone);
        } else if constexpr (std::is_same_v<T, RaiseLift>) {
            k += "#" + std::to_string(o.floor_body);
        } else if constexpr (std::is_same_v<T, ReachFloor>) {
            k += "@" + fmt_g(o.approach_pt.x) + "," + fmt_g(o.approach_pt.y) + "," + fmt_g(o.approach_pt.z);
        }
        return k;
    }, obj);
}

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

double ft_cost_with_ball(const ForwardTree& ft, btk::core::Vec3d goal, const std::optional<std::string>& goal_ball) {
    if (goal_ball.has_value() && !goal_ball->empty()) return ft.cost(goal, *goal_ball);
    double best = std::numeric_limits<double>::infinity();
    for (std::string_view b : kBallsLex) best = std::min(best, ft.cost(goal, b));
    return best;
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

// ---------------------------------------------------------------------------
// Stack / Bridge / Lift helpers & reachability
// ---------------------------------------------------------------------------

std::vector<LowerStack> Solver::stacks_of(
    const btk::runtime::State& state,
    const std::map<int, btk::extract::SceneObject>& loose_map) {
    const auto& bodies = state.bodies();
    if (!bodies.has_value()) return {};
    const auto& axes = stack_axes();
    std::map<std::string, btk::core::Vec3d> crates;
    std::map<std::string, int> stones;
    for (const auto& [body, part] : loose_map) {
        const std::size_t col = part.name.find(':');
        const std::string name = (col == std::string::npos) ? part.name : part.name.substr(0, col);
        const std::string piece = (col == std::string::npos) ? "" : part.name.substr(col + 1);
        if (!axes.count(name)) continue;
        auto bit = bodies->find(body);
        if (bit == bodies->end()) continue;
        if (piece.ends_with("_Kiste")) crates[name] = bit->second.position;
        else if (piece.ends_with("_Schiebestein")) stones[name] = body;
    }
    std::vector<LowerStack> out;
    for (const auto& [name, at] : crates) {
        auto sit = stones.find(name);
        if (sit == stones.end()) continue;
        LowerStack ls;
        ls.part = name;
        ls.crate = at;
        ls.stone = sit->second;
        ls.start = bodies->at(sit->second).position;
        ls.axis = axes.at(name);
        out.push_back(std::move(ls));
    }
    return out;
}

std::vector<ReachFloor> Solver::crate_approaches(
    int sector, const btk::runtime::State& state, const btk::runtime::State& start) {
    const auto& bodies = state.bodies();
    if (!bodies.has_value()) return {};
    std::vector<std::pair<std::string, btk::core::Vec3d>> bvec;
    bvec.reserve(bodies->size());
    for (const auto& [_, bs] : *bodies) bvec.emplace_back(bs.name, bs.position);
    auto barriers = crate_barriers(bvec);
    if (barriers.empty()) return {};

    auto g = guide(sector, state);
    g->start_from(start.at, start.ball);
    const auto path = g->ahead(start.at, start.ball, std::numeric_limits<double>::infinity());
    std::vector<ReachFloor> out;
    for (const auto& cb : barriers) {
        const btk::core::Vec3d st_pt{cb.stone.x, cb.stone.y - kBallUp, cb.stone.z};
        bool near_path = false;
        for (const auto& p : path) if (btk::core::v_dist(p, st_pt) < 7.0) { near_path = true; break; }
        if (!near_path) continue;
        const btk::core::Vec3d behind{cb.stone.x - 11.0 * cb.axis.first, cb.stone.y - kBallUp, cb.stone.z - 11.0 * cb.axis.second};
        const auto nd = nearest_node(g->ways().ground, behind, 2);
        if (!nd.has_value()) continue;
        const auto pl = g->ways().place_of(*nd);
        if (!pl.has_value() || btk::core::v_dist(behind, *pl) > 1.5) continue;
        ReachFloor rf{"stacked crates", *pl, std::string("Stone"), std::nullopt, true, 3.5};
        bool dup = false;
        for (const auto& ex : out) if (ex.approach_pt == rf.approach_pt) { dup = true; break; }
        if (!dup) out.push_back(std::move(rf));
    }
    return out;
}

bool Solver::stack_far_blocked(const LowerStack& stack, const Ways& ways) {
    if (ways.ground.spans.cell_count() == 0) return false;
    const double ay = stack.approach().y;
    const double dx = stack.axis.first, dz = stack.axis.second;
    const std::string mod = split_module_prefix(stack.part) + ":";
    for (double along : {5.0, 5.5, 6.0, 6.5, 7.0}) {
        const int32_t ci = static_cast<int32_t>(std::floor((stack.crate.x + along * dx) / kCellSize));
        const int32_t cj = static_cast<int32_t>(std::floor((stack.crate.z + along * dz) / kCellSize));
        const auto hs = ways.ground.layers_at(ci, cj);
        bool has_own = false;
        for (std::size_t k = 0; k < hs.size(); ++k) {
            if (std::abs(hs[k] - ay) > 6.0) continue;
            if (auto nid = ways.find_nid(Node{ci, cj, static_cast<int32_t>(k)})) {
                auto check_part = [&](const std::string& p) {
                    const auto pk = part_kind(p);
                    return p.starts_with(mod) || pk.starts_with("P_Ball_") || pk.starts_with("P_Box_");
                };
                if ((ways.on_top.count(*nid) && check_part(ways.on_top.at(*nid))) ||
                    (ways.in_way.count(*nid) && check_part(ways.in_way.at(*nid)))) {
                    has_own = true; break;
                }
            }
        }
        if (has_own) continue;
        for (const auto& sp : ways.ground.spans_at(ci, cj)) {
            if (sp.under < ay + 4.5 && sp.top > ay + 1.5) return true;
        }
    }
    return false;
}

std::optional<std::vector<std::array<double, 4>>> Solver::stack_retreats(
    const LowerStack& stack, const Ways& ways) {
    const double ay = stack.approach().y;
    const double dx = stack.axis.first, dz = stack.axis.second;
    auto safe = [&](double along, double across) {
        const double px = stack.crate.x + along * dx - across * dz;
        const double pz = stack.crate.z + along * dz + across * dx;
        const int32_t ci = static_cast<int32_t>(std::floor(px / kCellSize));
        const int32_t cj = static_cast<int32_t>(std::floor(pz / kCellSize));
        const auto hs = ways.ground.layers_at(ci, cj);
        for (std::size_t k = 0; k < hs.size(); ++k) {
            if (std::abs(hs[k] - ay) <= 2.0) {
                auto nid = ways.find_nid(Node{ci, cj, static_cast<int32_t>(k)});
                if (nid && !ways.dead[*nid]) {
                    const int sw = ways.switch_bidx[*nid];
                    if (sw < 0 || sw == kBallStone) return true;
                }
            }
        }
        return false;
    };
    auto line_safe = [&](double a0, double x0, double a1, double x1) {
        const int steps = std::max(1, static_cast<int>(std::ceil(std::hypot(a1 - a0, x1 - x0))));
        for (int i = 0; i <= steps; ++i) {
            const double t = static_cast<double>(i) / static_cast<double>(steps);
            if (!safe(a0 + (a1 - a0) * t, x0 + (x1 - x0) * t)) return false;
        }
        return true;
    };

    bool all_def = true;
    for (double side : {3.4, -3.4, 0.0}) {
        if (!(safe(-11.35, side) && line_safe(-11.35, side, -14.85, side))) { all_def = false; break; }
    }
    if (all_def) return std::nullopt;

    double max_back = 0.0;
    for (double d : {5.0, 5.5, 6.0, 6.5, 7.0, 7.5, 8.0, 9.0, 10.0, 11.0, 12.0, 13.0, 14.0, 15.0}) {
        if (safe(-d, 0.0)) max_back = d;
        else if (d >= 6.0 && max_back > 0.0) break;
    }

    std::vector<std::array<double, 4>> found;
    if (max_back >= 9.0) {
        const double stage = -std::min(11.35, max_back - 1.5);
        const double exit_a = -std::min(14.85, max_back - 0.5);
        for (double side : {3.4, -3.4, 0.0}) {
            if (safe(stage, side) && line_safe(stage, side, exit_a, side)) {
                found.push_back({stage, side, exit_a, side});
            }
        }
        if (found.empty()) found.push_back({stage, 0.0, exit_a, 0.0});
    }
    if (max_back >= 5.0 && max_back < 11.5) {
        std::vector<double> ledges;
        if (max_back < 6.0) {
            ledges.push_back(-std::max(5.2, max_back));
        } else {
            const double bl = -std::min(7.0, std::max(5.5, max_back - 1.0));
            ledges.push_back(bl);
            if (max_back >= 7.0 && bl != -6.5) ledges.push_back(-6.5);
        }
        for (double ledge : ledges) {
            for (double sign : {1.0, -1.0}) {
                std::optional<double> picked;
                for (double margin : {4.0, 3.0, 2.0, 0.0}) {
                    for (double lat : {7.5, 6.0, 5.5, 5.0, 4.5}) {
                        if (line_safe(ledge, 0.0, ledge, sign * (lat + margin))) {
                            picked = sign * lat;
                            break;
                        }
                    }
                    if (picked.has_value()) break;
                }
                if (picked.has_value()) found.push_back({ledge, 0.0, ledge, *picked});
            }
        }
    }
    if (found.empty()) return std::nullopt;
    return found;
}

bool Solver::stack_runout(const LowerStack& stack, const Ways& ways) {
    const double ay = stack.approach().y;
    const double dx = stack.axis.first, dz = stack.axis.second;
    auto far = nearest_node(ways.ground, stack.far_floor(), 2);
    if (far.has_value()) {
        auto pl = ways.place_of(*far);
        if (!pl.has_value() || btk::core::v_dist(*pl, stack.far_floor()) > 1.5) far.reset();
    }
    if (!far.has_value()) {
        for (double along : {7.0, 9.0}) {
            const btk::core::Vec3d probe{stack.crate.x + along * dx, ay, stack.crate.z + along * dz};
            auto cand = nearest_node(ways.ground, probe, 2);
            if (!cand.has_value()) continue;
            auto pl = ways.place_of(*cand);
            if (pl.has_value() && std::hypot(pl->x - probe.x, pl->z - probe.z) <= 2.0 &&
                pl->y - ay >= -3.5 && pl->y - ay <= 3.5) {
                far = cand; break;
            }
        }
        if (!far.has_value()) return false;
    }

    std::vector<Node> pending{*far};
    std::set<Node> seen{*far};
    while (!pending.empty()) {
        const Node node = pending.back();
        pending.pop_back();
        const auto pl_opt = ways.place_of(node);
        if (!pl_opt.has_value()) continue;
        const double height = pl_opt->y;
        for (int32_t di = -1; di <= 1; ++di) {
            for (int32_t dj = -1; dj <= 1; ++dj) {
                if (di == 0 && dj == 0) continue;
                const auto hs = ways.ground.layers_at(node.i + di, node.j + dj);
                for (std::size_t k = 0; k < hs.size(); ++k) {
                    const Node step{node.i + di, node.j + dj, static_cast<int32_t>(k)};
                    if (seen.count(step)) continue;
                    const double y = hs[k];
                    if (std::abs(y - height) > kMostRise || y < ay - 3.5) continue;
                    auto nid = ways.find_nid(step);
                    if (nid) {
                        bool blocked = false;
                        auto chk = [&](const std::unordered_map<uint32_t, std::string>& m) {
                            auto it = m.find(*nid);
                            if (it != m.end()) {
                                const auto pk = part_kind(it->second);
                                if (!pk.starts_with("P_Ball_") && !pk.starts_with("P_Box_")) blocked = true;
                            }
                        };
                        chk(ways.in_way);
                        chk(ways.on_top);
                        if (blocked) continue;
                    }
                    const double x = cell_centre(step.i), z = cell_centre(step.j);
                    if ((x - stack.crate.x) * dx + (z - stack.crate.z) * dz < 3.0) continue;
                    if (std::hypot(x - stack.crate.x, z - stack.crate.z) >= 15.0) return true;
                    seen.insert(step);
                    pending.push_back(step);
                }
            }
        }
    }
    return false;
}

std::vector<LowerStack> Solver::stack_actions(
    const LowerStack& stack, const std::shared_ptr<Ways>& ways, const btk::runtime::State& state) {
    LowerStack rev = stack;
    rev.axis = {-stack.axis.first, -stack.axis.second};
    struct Entry { bool blocked; double rem; LowerStack fitted; };
    std::vector<Entry> sides;
    for (const LowerStack& side : {stack, rev}) {
        LowerStack fitted = side;
        if (auto retreats = stack_retreats(side, *ways)) {
            const double tight = std::abs((*retreats)[0][0]);
            fitted.retreats = std::move(*retreats);
            if (tight < 6.5) fitted.back = tight;
        }
        const bool blk = stack_far_blocked(side, *ways);
        Guide g(ways, fitted.approach(), nullptr, kFlightDoubt, ball_opt_to_lex(fitted.material()));
        g.start_from(state.at, state.ball);
        sides.push_back(Entry{blk, g.remaining(state.at, state.ball), std::move(fitted)});
    }
    std::sort(sides.begin(), sides.end(), [](const Entry& a, const Entry& b) {
        if (a.blocked != b.blocked) return !a.blocked;
        return a.rem < b.rem;
    });
    std::vector<LowerStack> out;
    for (auto& e : sides) {
        if (stack_runout(e.fitted, *ways)) e.fitted.both = true;
        out.push_back(std::move(e.fitted));
    }
    return out;
}

DropBridge Solver::fit_drop_bridge(const DropBridge& bridge, const Ways& ways) {
    if (bridge.paddle.has_value()) return bridge;
    const double dx = bridge.towards.first, dz = bridge.towards.second;
    auto safe = [&](double px, double pz) {
        const int32_t ci = static_cast<int32_t>(std::floor(px / kCellSize));
        const int32_t cj = static_cast<int32_t>(std::floor(pz / kCellSize));
        const auto hs = ways.ground.layers_at(ci, cj);
        for (std::size_t k = 0; k < hs.size(); ++k) {
            if (std::abs(hs[k] - bridge.hinge.y) <= 2.5) {
                auto nid = ways.find_nid(Node{ci, cj, static_cast<int32_t>(k)});
                if (nid && !ways.dead[*nid]) return true;
            }
        }
        return false;
    };
    double max_back = 0.0;
    bool seen_floor = false;
    for (int s = 2; s < 18; ++s) {
        const double d = s * 0.5;
        if (safe(bridge.hinge.x - d * dx, bridge.hinge.z - d * dz)) { seen_floor = true; max_back = d; }
        else if (seen_floor) break;
    }
    if (!seen_floor || max_back >= 7.0) return bridge;
    const double stage = std::max(2.2, std::min(4.2, max_back - 2.0));
    const double bx = bridge.hinge.x - stage * dx, bz = bridge.hinge.z - stage * dz;
    std::optional<std::pair<double, double>> retreat;
    std::pair<double, double> best_score{-1e30, -1e30};
    for (double sign : {1.0, -1.0}) {
        for (double lat : {5.5, 4.0}) {
            const double rx = bx - sign * lat * dz, rz = bz + sign * lat * dx;
            bool ok = true;
            for (int t = 1; t <= 4; ++t) {
                if (!safe(bx + (rx - bx) * (t / 4.0), bz + (rz - bz) * (t / 4.0))) { ok = false; break; }
            }
            if (!ok) continue;
            const auto rhs = ways.ground.layers_at(
                static_cast<int32_t>(std::floor(rx / kCellSize)),
                static_cast<int32_t>(std::floor(rz / kCellSize)));
            double ry = bridge.hinge.y;
            if (!rhs.empty()) {
                ry = *std::min_element(rhs.begin(), rhs.end(), [&](double a, double b) {
                    return std::abs(a - bridge.hinge.y) < std::abs(b - bridge.hinge.y);
                });
            }
            const double has_more = safe(rx - sign * 2.5 * dz, rz + sign * 2.5 * dx) ? 1.0 : 0.0;
            const std::pair<double, double> sc{has_more, ry};
            if (sc > best_score) { best_score = sc; retreat = {rx, rz}; }
            break;
        }
    }
    DropBridge out = bridge;
    out.back = stage;
    out.retreat = retreat;
    return out;
}

std::optional<std::pair<double, double>> Solver::lift_exit(const RaiseLift& lift, const Ways& ways) {
    const auto c = lift.centre;
    double gl = std::hypot(lift.gate.x - c.x, lift.gate.z - c.z);
    if (gl == 0.0) gl = 1.0;
    const double gux = (lift.gate.x - c.x) / gl, guz = (lift.gate.z - c.z) / gl;
    const std::string mod = split_module_prefix(lift.part) + ":";

    auto walls = lift.walls;
    std::sort(walls.begin(), walls.end(), [&](const auto& a, const auto& b) {
        auto dot = [&](const auto& w) {
            double wl = std::hypot(w.first - c.x, w.second - c.z);
            if (wl == 0.0) wl = 1.0;
            return ((w.first - c.x) * gux + (w.second - c.z) * guz) / wl;
        };
        return dot(a) < dot(b);
    });

    for (const auto& [wx, wz] : walls) {
        const double wl = std::hypot(wx - c.x, wz - c.z);
        if (wl < 1e-6) continue;
        const double ux = (wx - c.x) / wl, uz = (wz - c.z) / wl;
        int hits = 0;
        double best_r = 0.0;
        for (double r : {11.0, 13.0, 15.0, 17.0, 19.0, 21.0, 23.0}) {
            const int32_t ci = static_cast<int32_t>(std::floor((c.x + r * ux) / kCellSize));
            const int32_t cj = static_cast<int32_t>(std::floor((c.z + r * uz) / kCellSize));
            bool found_here = false;
            for (int32_t di = -1; di <= 1 && !found_here; ++di) {
                for (int32_t dj = -1; dj <= 1 && !found_here; ++dj) {
                    const auto hs = ways.ground.layers_at(ci + di, cj + dj);
                    for (std::size_t k = 0; k < hs.size(); ++k) {
                        const auto nid = ways.find_nid(Node{ci + di, cj + dj, static_cast<int32_t>(k)});
                        if (!nid || ways.dead[*nid]) continue;
                        if (auto it = ways.on_top.find(*nid); it != ways.on_top.end() && it->second.starts_with(mod)) continue;
                        if (hs[k] >= c.y + 2.0 && hs[k] <= c.y + 25.0) { found_here = true; break; }
                    }
                }
            }
            if (found_here) { ++hits; best_r = r; }
        }
        if (hits >= 2) return std::make_pair(c.x + best_r * ux, c.z + best_r * uz);
    }
    return std::nullopt;
}

bool Solver::target_unreachable(
    const std::shared_ptr<Ways>& ways,
    btk::core::Vec3d goal,
    const btk::runtime::State& state,
    const std::optional<std::string>& goal_ball,
    double flight_doubt) {
    if (state.ball.empty()) return false;
    if (auto ft = ways->forward_tree(state.at, state.ball, flight_doubt)) {
        if (ft_cost_with_ball(*ft, goal, goal_ball) < kNowhere) return false;
    }
    Guide g(ways, goal, nullptr, flight_doubt, ball_opt_to_lex(goal_ball));
    return mechanism_unreachable(g, state);
}

bool Solver::mechanism_unreachable(Guide& guide, const btk::runtime::State& state) {
    if (state.ball.empty()) return false;
    guide.start_from(state.at, state.ball);
    if (guide.remaining(state.at, state.ball) >= kNowhere) return true;
    const auto& w = guide.ways();
    for (const auto& st : guide.steps(state.at, state.ball, std::numeric_limits<double>::infinity())) {
        const auto& sk = w.kinds[st.kind_id];
        if (sk.tag != StepTag::Unknown) continue;
        const auto a = w.place_of(st.from);
        const auto b = w.place_of(st.to);
        if (!a || !b) continue;
        if (sk.detail.empty() && (btk::core::v_dist(*a, *b) > 12.0 || b->y - a->y > 4.0)) return true;
        if (b->y - a->y > 6.0 && !sk.detail.starts_with("P_Modul_03") && !sk.detail.starts_with("P_Modul_08")) {
            return true;
        }
    }
    return false;
}

bool Solver::unreachable_return(const Seeker& seeker, Guide& guide, const btk::runtime::State& state) {
    if (seeker.root()->left >= kNowhere) return true;
    const std::string ball = seeker.becoming_ball(state);
    const int bidx = ball_to_lex(ball);
    if (bidx < 0) return true;
    const auto nd = guide.node_near(state.at);
    if (!nd.has_value()) return true;
    const auto nid = guide.ways().find_nid(*nd);
    if (!nid.has_value() || !std::isfinite(guide.state_cost(*nid, bidx))) return true;
    const auto& kinds = guide.ways().kinds;
    for (const auto& st : guide.steps(state.at, ball, std::numeric_limits<double>::infinity())) {
        if (kinds[st.kind_id].tag == StepTag::Unknown) return true;
    }
    return false;
}

ReachFloor Solver::pusher_exit(
    const SlidePusher& slide, btk::core::Vec3d onward, std::optional<std::string> ball) {
    const double dx = slide.pusher.axis.first, dz = slide.pusher.axis.second;
    const double side = std::copysign(1.0, (onward.z - slide.start.z) * dx - (onward.x - slide.start.x) * dz);
    const btk::core::Vec3d at{
        std::floor(slide.start.x - side * 12.5 * dz) + 0.5,
        std::nearbyint((slide.start.y + 1.1) * 10.0) / 10.0,
        std::floor(slide.start.z + side * 12.5 * dx) + 0.5,
    };
    return ReachFloor{slide.pusher.part, at, std::move(ball), std::nullopt, false, 3.5};
}

ReachFloor Solver::bridge_entry(
    const PressSwitch& press, btk::core::Vec3d onward, const std::string& ball) {
    const double dx = press.sw.towards.first, dz = press.sw.towards.second;
    const double side = std::copysign(1.0, (onward.z - press.sw.pedal.z) * dx - (onward.x - press.sw.pedal.x) * dz);
    const btk::core::Vec3d at{
        std::floor(press.sw.pedal.x + 13.0 * dx + side * 12.5 * dz) + 0.5,
        std::nearbyint((press.sw.pedal.y - 0.1) * 10.0) / 10.0,
        std::floor(press.sw.pedal.z + 13.0 * dz - side * 12.5 * dx) + 0.5,
    };
    return ReachFloor{press.sw.part, at, ball, press.sw.part, false, 3.5};
}

std::vector<Objective> Solver::mechanism_actions(
    const Objective& objective, const btk::runtime::State& there, const Ways* ways) {
    const bool is_sw = std::holds_alternative<PressSwitch>(objective);
    btk::core::Vec3d ref{};
    double dx = 0.0, dz = 0.0;
    if (is_sw) {
        const auto& ps = std::get<PressSwitch>(objective);
        ref = ps.sw.pedal; dx = ps.sw.towards.first; dz = ps.sw.towards.second;
    } else {
        const auto& sp = std::get<SlidePusher>(objective);
        ref = sp.start; dx = sp.pusher.axis.first; dz = sp.pusher.axis.second;
    }

    std::vector<std::pair<double, Objective>> weights;
    if (const auto& bodies = there.bodies(); bodies.has_value()) {
        for (const auto& [body, bs] : *bodies) {
            if (!bs.name.starts_with("P_Ball_Stone")) continue;
            const auto& at = bs.position;
            const double rx = ref.x - at.x, rz = ref.z - at.z;
            const double along = rx * dx + rz * dz;
            if (along > 5.0 && (along < 60.0 || (along < 90.0 && at.y > ref.y + 4.0)) &&
                std::abs(rx * dz - rz * dx) < 4.0 && at.y >= ref.y - 2.0 && at.y < ref.y + 20.0) {
                double push_past = 0.0, run_back = 8.0;
                if (is_sw && ways != nullptr && at.y > ref.y + 4.0) {
                    const double start_h = at.y - kBallUp;
                    double prev_h = start_h, max_h = start_h;
                    int crest_s = 0;
                    const int smax = std::min(static_cast<int>(along), 45);
                    for (int s = 1; s < smax; ++s) {
                        const auto hs = ways->ground.layers_at(
                            static_cast<int32_t>(std::floor((at.x + s * dx) / kCellSize)),
                            static_cast<int32_t>(std::floor((at.z + s * dz) / kCellSize)));
                        if (hs.empty()) continue;
                        double cand = *std::min_element(hs.begin(), hs.end(), [&](double a, double b) {
                            return std::abs(a - prev_h) < std::abs(b - prev_h);
                        });
                        if (std::abs(cand - prev_h) > kMostRise) continue;
                        prev_h = cand;
                        if (cand > max_h + 0.02) { max_h = cand; crest_s = s; }
                        else if (cand < max_h - 1.5) break;
                    }
                    if (max_h > start_h + 0.5 && crest_s > 4) {
                        push_past = static_cast<double>(crest_s) + 1.0;
                        double pb_h = start_h;
                        int clear_b = 8;
                        for (int b = 1; b < 29; ++b) {
                            const auto hs = ways->ground.layers_at(
                                static_cast<int32_t>(std::floor((at.x - b * dx) / kCellSize)),
                                static_cast<int32_t>(std::floor((at.z - b * dz) / kCellSize)));
                            if (hs.empty()) break;
                            double cand = *std::min_element(hs.begin(), hs.end(), [&](double a, double b) {
                                return std::abs(a - pb_h) < std::abs(b - pb_h);
                            });
                            if (std::abs(cand - pb_h) > 1.5 || std::abs(cand - start_h) > 3.0) break;
                            pb_h = cand;
                            clear_b = b;
                        }
                        run_back = static_cast<double>(std::max(8, std::min(28, clear_b - 2)));
                    }
                }
                if (is_sw) {
                    const auto& ps = std::get<PressSwitch>(objective);
                    PressSwitch w1 = ps;
                    w1.weight = std::make_pair(body, at);
                    if (push_past > 4.0) { w1.push_past = push_past; w1.run_back = run_back; }
                    if ((ps.ball == "Stone" && along >= 60.0) || push_past > 4.0) {
                        PressSwitch ws = w1;
                        ws.weight_ball = "Stone";
                        weights.emplace_back(along, ws);
                        weights.emplace_back(along + 0.01, w1);
                    } else {
                        weights.emplace_back(along, w1);
                    }
                } else {
                    SlidePusher w1 = std::get<SlidePusher>(objective);
                    w1.weight = std::make_pair(body, at);
                    weights.emplace_back(along, w1);
                }
            }
        }
    }
    std::stable_sort(weights.begin(), weights.end(), [](const auto& a, const auto& b) {
        return a.first < b.first;
    });
    std::vector<Objective> out;
    out.reserve(weights.size() + 1);
    for (auto& [_, act] : weights) out.push_back(std::move(act));
    out.push_back(objective);
    return out;
}

std::string Solver::mechanism_name(const Objective& obj) {
    const std::string p = objective_part(obj);
    return p.empty() ? mechanism_module(obj) : p;
}

bool Solver::got_nowhere(const Seeker& seeker) {
    double best = seeker.root()->left;
    for (const auto& [_, n] : seeker.nodes()) best = std::min(best, n->left);
    if (best >= seeker.root()->left - kNowhereGain) return true;
    int tried = 0, lost = 0;
    for (const auto& [_, n] : seeker.nodes()) {
        for (const auto& [k, v] : n->came) {
            tried += v;
            if (k == "lost" || k == "crashed") lost += v;
        }
    }
    if (tried > 0 && static_cast<double>(lost) >= kNowhereLost * static_cast<double>(tried)) return true;
    if (tried >= 500 && seeker.nodes().size() <= 80) {
        const auto origin = seeker.root()->state.at;
        bool all_15 = true, all_12 = true;
        for (const auto& [_, n] : seeker.nodes()) {
            const double d = btk::core::v_dist(n->state.at, origin);
            if (d >= 15.0) { all_15 = false; all_12 = false; break; }
            if (d >= 12.0) all_12 = false;
        }
        if (all_15) {
            if (static_cast<double>(lost) >= 0.65 * static_cast<double>(tried)) return true;
            const bool far_from_obj = !seeker.objective().has_value() ||
                btk::core::v_dist(origin, objective_approach(*seeker.objective())) >= 12.0;
            if (far_from_obj && tried >= 1200 && seeker.nodes().size() <= 50 && all_12) return true;
        }
    }
    return false;
}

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

// ---------------------------------------------------------------------------
// _try_mechanisms orchestration loop
// ---------------------------------------------------------------------------

std::unique_ptr<Attempt> Solver::try_mechanisms(
    int sector,
    const btk::runtime::State& there,
    const std::shared_ptr<PoolSim>& sim,
    int tries,
    bool at_checkpoint,
    const PendingMechanisms* prepared) {
    PendingMechanisms pm = prepared ? *prepared : pending_mechanisms(sector, there, sim->state());
    auto& pending = pm.pending;
    if (pending.empty() || tries < 2) return nullptr;

    std::shared_ptr<PoolSim> entry = sim;
    std::vector<std::string> approach;
    std::vector<std::string> before;
    int spent = 0;
    bool cleared_any = false;
    bool stopped_short = false;
    int progress = 0;

    std::map<std::string, int> deferred;
    struct ClearedRec {
        Objective obj;
        std::shared_ptr<PoolSim> before_sim;
        std::size_t app_len;
        std::size_t lbl_len;
    };
    std::vector<ClearedRec> cleared;
    std::map<std::string, int> seeds;
    std::map<std::string, std::set<std::tuple<int, int, int>>> stuck_clears;
    std::set<std::string> skipped_traps;

    auto cleanup = [&]() {
        for (auto& rec : cleared) {
            if (rec.before_sim && rec.before_sim != sim && rec.before_sim != entry) {
                rec.before_sim->close();
            }
        }
        if (entry && entry != sim) entry->close();
    };

    try {
        if (at_checkpoint) {
            bool has_convoy = false;
            for (const auto& m : pending) if (std::holds_alternative<EscortConvoy>(m)) { has_convoy = true; break; }
            std::vector<std::string_view> modes;
            if (has_convoy) modes = {"coast", "brake", "pull"};
            else if (!pm.stacks.empty() || !pm.crates.empty()) modes = {"brake", "coast", "pull"};
            else modes = {"coast", "brake", "pull"};

            bool ready = false;
            for (std::string_view mode_name : modes) {
                if (entry != sim) entry->close();
                entry = sim->fork();
                approach.clear();
                before.clear();
                bool failed = false;
                if (mode_name == "brake" && sector >= 2) {
                    const auto cp = ground().marks.at(goals()[static_cast<std::size_t>(sector - 2)]);
                    const std::string cmd = "steer " + std::to_string(kStopFrames) + " 0 " + fmt_g(cp.x) + "," + fmt_g(cp.z);
                    entry->run(cmd);
                    approach.push_back(cmd);
                    before.push_back("settle at checkpoint");
                } else if (mode_name == "pull" && sector >= 2) {
                    const auto cp = ground().marks.at(goals()[static_cast<std::size_t>(sector - 2)]);
                    const double dx = cp.x - sim->state().at.x, dz = cp.z - sim->state().at.z;
                    const double dist_cp = std::hypot(dx, dz);
                    if (dist_cp < 1.0) continue;
                    const double tx = cp.x + 2.5 * dx / dist_cp, tz = cp.z + 2.5 * dz / dist_cp;
                    const std::string pull_cmd = "steer 120 0 " + fmt_g(tx) + "," + fmt_g(tz) + ",-1";
                    const auto& st_p = entry->run(pull_cmd);
                    approach.push_back(pull_cmd);
                    before.push_back("pull onto checkpoint");
                    if (st_p.deaths != sim->state().deaths || st_p.checkpoints != sim->state().checkpoints) {
                        failed = true;
                    } else {
                        const std::string brk_cmd = "steer " + std::to_string(kStopFrames) + " 0 " + fmt_g(cp.x) + "," + fmt_g(cp.z);
                        entry->run(brk_cmd);
                        approach.push_back(brk_cmd);
                        before.push_back("settle at checkpoint");
                    }
                }
                while (!failed && entry->state().frame < there.frame) {
                    const std::string cmd = "step " + std::to_string(there.frame - entry->state().frame) + " 0";
                    const auto& st = entry->run(cmd);
                    if (st.deaths != sim->state().deaths || st.checkpoints != sim->state().checkpoints) {
                        failed = true; break;
                    }
                    approach.push_back(cmd);
                    before.push_back("wait for sector");
                }
                if (!failed && !checkpoint_entry_lost(sim->state(), entry->state())) {
                    ready = true; break;
                }
            }
            if (!ready) { cleanup(); return nullptr; }
        }

        std::set<int> reopened_switches;
        std::set<int> seen_seesaws, seen_flaps;
        for (const auto& m : pending) {
            if (std::holds_alternative<TipSeesaw>(m)) seen_seesaws.insert(std::get<TipSeesaw>(m).body);
            if (std::holds_alternative<FlipFlaps>(m)) seen_flaps.insert(std::get<FlipFlaps>(m).body);
        }

        while (!pending.empty()) {
            Objective objective = std::move(pending.front());
            pending.pop_front();
            const std::string oid = objective_identity_key(objective);
            if (auto dit = deferred.find(oid); dit != deferred.end() && dit->second == progress) continue;

            const bool already_done = std::holds_alternative<LowerStack>(objective)
                ? std::get<LowerStack>(objective).deployed(entry->state())
                : objective_reached(objective, entry->state());
            if (already_done) continue;

            int budget = (tries * 3) / 4 - spent;
            if (budget <= 0) {
                if (cleared_any) { stopped_short = true; break; }
                cleanup(); return nullptr;
            }

            auto search = mechanism_search(objective, there, entry->state());
            const bool bridge_return = std::holds_alternative<ReachFloor>(objective) &&
                std::get<ReachFloor>(objective).avoid.has_value();
            bool unreachable_return = false;
            const std::string part = split_module_prefix(search.part);

            bool any_non_deferred = false;
            for (const auto& other : pending) {
                if (!deferred.count(objective_identity_key(other))) { any_non_deferred = true; break; }
            }
            int limit = search.limit;
            if (deferred.count(oid)) {
                limit = std::min(search.limit, std::max(kRetryTries, search.limit / 2));
            } else if (std::holds_alternative<RaiseLift>(objective) && any_non_deferred) {
                limit = std::min(search.limit, 5000);
            }
            budget = std::min(budget, limit);

            // Direct special-controller dispatch when already at entry
            if (std::holds_alternative<RideRaft>(objective) ||
                std::holds_alternative<EscortChute>(objective) ||
                std::holds_alternative<EscortConvoy>(objective)) {
                const auto entry_at = objective_approach(objective);
                const auto mat = objective_material(objective);
                bool close = btk::core::v_dist(entry->state().at, entry_at) <= 8.0;
                if (!close && std::holds_alternative<EscortConvoy>(objective)) {
                    const auto& cv = std::get<EscortConvoy>(objective);
                    const double lat = entry->state().at.x * (-cv.axis.second) + entry->state().at.z * cv.axis.first;
                    close = std::abs(lat - cv.track_lat) <= 4.5 &&
                            std::hypot(entry->state().at.x - cv.entry_at.x, entry->state().at.z - cv.entry_at.z) <= 60.0;
                }
                if (close && (!mat.has_value() || entry->state().ball == *mat)) {
                    const std::size_t before_app = approach.size(), before_lbl = before.size();
                    std::optional<std::pair<std::vector<std::string>, std::shared_ptr<PoolSim>>> res;
                    std::string tag;
                    if (std::holds_alternative<RideRaft>(objective)) { res = run_raft(std::get<RideRaft>(objective), entry); tag = "raft"; }
                    else if (std::holds_alternative<EscortChute>(objective)) { res = run_escort(std::get<EscortChute>(objective), entry); tag = "escort"; }
                    else { res = run_convoy(std::get<EscortConvoy>(objective), entry); tag = "convoy"; }
                    if (res.has_value()) {
                        approach.insert(approach.end(), res->first.begin(), res->first.end());
                        before.push_back(tag + " " + part);
                        log_msg("  " + part + " cleared at frame " + std::to_string(res->second->state().frame) +
                                "; " + std::to_string(res->first.size()) + " steps");
                        cleared.push_back(ClearedRec{objective, entry, before_app, before_lbl});
                        entry = std::move(res->second);
                        cleared_any = true;
                        ++progress;
                        if (entry->state().checkpoints > sim->state().checkpoints || entry->state().finished) break;
                        continue;
                    }
                }
            }

            bool achieved = false;
            std::shared_ptr<PoolSim> continue_from;
            std::size_t before_app = approach.size(), before_lbl = before.size();
            bool weighted_used = false;
            std::optional<btk::core::Vec3d> best_fail_at;
            double best_fail_left = std::numeric_limits<double>::infinity();
            int skipped_unreachable = 0;
            std::set<std::optional<std::string>> stagnant_mats;
            bool stuck = true;

            for (std::size_t aidx = 0; aidx < search.actions.size(); ++aidx) {
                const auto& action = search.actions[aidx];
                const auto act_mat = objective_material(action);
                if (stagnant_mats.count(act_mat)) continue;
                const bool weighted =
                    (std::holds_alternative<PressSwitch>(action) && std::get<PressSwitch>(action).weight.has_value()) ||
                    (std::holds_alternative<SlidePusher>(action) && std::get<SlidePusher>(action).weight.has_value());
                weighted_used = weighted;
                int cap = weighted ? std::min(budget, kWeightTries) : budget;
                if (std::holds_alternative<LowerStack>(action)) {
                    cap /= static_cast<int>(search.actions.size() - aidx);
                } else if (!weighted && aidx + 1 < search.actions.size() &&
                           (std::holds_alternative<DropBridge>(action) || std::holds_alternative<FlipFlaps>(action) ||
                            std::holds_alternative<TipSeesaw>(action) || std::holds_alternative<PressSwitch>(action) ||
                            std::holds_alternative<ClearFan>(action) || std::holds_alternative<RaiseLift>(action))) {
                    const int base_lim = std::holds_alternative<PressSwitch>(action) ? kSwitchTries
                        : (std::holds_alternative<RaiseLift>(action) ? kLiftTries : kBridgeTries);
                    cap = (budget > base_lim + 600) ? std::min(budget, base_lim) : std::max(1, (budget * 3) / 4);
                }
                int probe_cap = cap;
                if (!deferred.count(oid) && any_non_deferred &&
                    (std::holds_alternative<DropBridge>(action) || std::holds_alternative<LowerStack>(action) ||
                     std::holds_alternative<ClearFan>(action))) {
                    probe_cap = std::min(cap, kRetryTries);
                }

                auto g = std::make_shared<Guide>(
                    search.ways, objective_approach(action), nullptr, search.flight_doubt, ball_opt_to_lex(act_mat));
                const bool bodies_changed = cleared_any && entry->state().non_ball_bodies_key() != there.non_ball_bodies_key();
                if (!bodies_changed && !std::holds_alternative<ReachFloor>(action) &&
                    mechanism_unreachable(*g, entry->state())) {
                    ++skipped_unreachable;
                    continue;
                }
                if (!bodies_changed && std::holds_alternative<RaiseLift>(action) && !search.ways->terrain_search) {
                    std::set<std::string> fk;
                    for (const auto& [_, p] : loose(there)) fk.insert(p.name);
                    if (auto fit = ways_cache_.find(fk); fit != ways_cache_.end()) {
                        Guide fg(fit->second, objective_approach(action), nullptr, search.flight_doubt, ball_opt_to_lex(act_mat));
                        fg.start_from(entry->state().at, entry->state().ball);
                        if (fg.remaining(entry->state().at, entry->state().ball) >= kNowhere) {
                            ++skipped_unreachable;
                            continue;
                        }
                    }
                }

                auto sk = make_seeker(sector, there, entry, seeds[oid], false, g, action);
                SeekNode* goal_n = nullptr;
                try {
                    auto live_g = bodies_changed ? sk->live_guide() : sk->root()->guide;
                    if (bodies_changed && !std::holds_alternative<ReachFloor>(action) &&
                        mechanism_unreachable(*live_g, entry->state())) {
                        ++skipped_unreachable;
                        sk->close();
                        continue;
                    }
                    if (bridge_return && Solver::unreachable_return(*sk, *g, entry->state())) {
                        unreachable_return = true;
                        sk->close();
                        break;
                    }
                    log_msg("  seek " + search.kind + " " + part);
                    goal_n = sk->seek(probe_cap);
                    if (!goal_n && probe_cap < cap && std::holds_alternative<DropBridge>(action) &&
                        !sk->stagnant && !sk->nodes().empty()) {
                        const SeekNode* near_n = nullptr;
                        for (const auto& [_, nd] : sk->nodes()) {
                            if (!near_n || nd->left < near_n->left) near_n = nd;
                        }
                        bool blocked_by_other = false;
                        for (const auto& other : pending) {
                            if (!deferred.count(objective_identity_key(other)) &&
                                std::holds_alternative<SlidePusher>(other) &&
                                btk::core::v_dist(near_n->state.at, std::get<SlidePusher>(other).start) < 16.0) {
                                blocked_by_other = true; break;
                            }
                        }
                        if (!blocked_by_other) {
                            for (const auto& st : g->steps(near_n->state.at, near_n->state.ball, 35.0)) {
                                const auto tag = g->ways().kinds[st.kind_id].tag;
                                if (tag == StepTag::Push || tag == StepTag::BlockedLaunch || tag == StepTag::BlockedLift) {
                                    blocked_by_other = true; break;
                                }
                            }
                        }
                        if (!blocked_by_other) goal_n = sk->seek(cap);
                    }
                    spent += sk->tries;
                    budget -= sk->tries;
                    if (!goal_n) {
                        stuck = stuck && aids_ && got_nowhere(*sk);
                        double cur_bl = std::numeric_limits<double>::infinity();
                        for (const auto& [_, sn] : sk->nodes()) {
                            if (sn->left < best_fail_left) { best_fail_left = sn->left; best_fail_at = sn->state.at; }
                            cur_bl = std::min(cur_bl, sn->left);
                        }
                        if (sk->stagnant && sk->nodes().size() <= 80 && cur_bl > 200.0) {
                            stagnant_mats.insert(act_mat);
                        }
                        report_failure(*sk);
                        const bool wedged = sk->stack_wedged();
                        sk->close();
                        if (budget <= 0 || wedged) break;
                        continue;
                    }
                    if (goal_n->state.checkpoints > sim->state().checkpoints || goal_n->state.finished) {
                        sk->set_objective(std::nullopt);
                        sk->close(goal_n);
                        auto att = std::make_unique<Attempt>();
                        att->seeker = std::move(sk);
                        att->goal = goal_n;
                        att->approach = std::move(approach);
                        att->approach_labels = std::move(before);
                        att->entry = (entry == sim) ? nullptr : entry;
                        att->prior_tries = spent - att->seeker->tries;
                        entry = sim;
                        cleanup();
                        return att;
                    }
                    const char* status = std::holds_alternative<ReachFloor>(action) ? "reached" : "cleared";
                    log_msg("  " + part + " " + status + " at frame " + std::to_string(goal_n->state.frame) +
                            "; " + std::to_string(sk->tries) + " tries");
                    before_app = approach.size();
                    before_lbl = before.size();
                    auto nc = node_commands(goal_n);
                    auto nl = node_labels(goal_n);
                    approach.insert(approach.end(), nc.begin(), nc.end());
                    before.insert(before.end(), nl.begin(), nl.end());
                    continue_from = goal_n->sim->fork();
                    sk->close();

                    if (std::holds_alternative<SurfBall>(objective) ||
                        std::holds_alternative<ClimbHelix>(objective) ||
                        std::holds_alternative<RideRaft>(objective) ||
                        std::holds_alternative<EscortChute>(objective) ||
                        std::holds_alternative<EscortConvoy>(objective)) {
                        std::optional<std::pair<std::vector<std::string>, std::shared_ptr<PoolSim>>> res;
                        if (std::holds_alternative<SurfBall>(objective)) res = run_surf(std::get<SurfBall>(objective), continue_from);
                        else if (std::holds_alternative<ClimbHelix>(objective)) res = run_helix(std::get<ClimbHelix>(objective), continue_from);
                        else if (std::holds_alternative<RideRaft>(objective)) res = run_raft(std::get<RideRaft>(objective), continue_from);
                        else if (std::holds_alternative<EscortChute>(objective)) res = run_escort(std::get<EscortChute>(objective), continue_from);
                        else res = run_convoy(std::get<EscortConvoy>(objective), continue_from);
                        if (!res.has_value()) {
                            continue_from->close();
                            continue_from.reset();
                            approach.resize(before_app);
                            before.resize(before_lbl);
                            log_msg("  " + part + " " + search.kind + " controller failed");
                            continue;
                        }
                        continue_from->close();
                        continue_from = std::move(res->second);
                        approach.insert(approach.end(), res->first.begin(), res->first.end());
                        before.push_back(search.kind + " " + part);
                        log_msg("  " + part + " " + search.kind + " cleared at frame " +
                                std::to_string(continue_from->state().frame) + "; " +
                                std::to_string(res->first.size()) + " cmds");
                    }
                    achieved = true;
                    break;
                } catch (...) {
                    if (sk) sk->close();
                    throw;
                }
            }

            if (!achieved && skipped_unreachable > 0 && skipped_unreachable == static_cast<int>(search.actions.size())) {
                log_msg("  skip unreachable " + search.kind + " " + part);
                if (std::holds_alternative<SlidePusher>(objective) && !pushers_at_hand_ &&
                    !entry->state().ball.empty() && entry->state().ball != "Stone") {
                    if (!target_unreachable(search.ways, objective_approach(objective), entry->state(),
                                            entry->state().ball, search.flight_doubt)) {
                        pushers_at_hand_help_ = true;
                    }
                }
                if (!deferred.count(oid) && any_non_deferred) {
                    deferred[oid] = progress;
                    pending.push_back(std::move(objective));
                    continue;
                }
                if (cleared_any) { stopped_short = true; break; }
                cleanup(); return nullptr;
            }
            if (unreachable_return) {
                log_msg("  continue from opened bridge " + part);
                continue;
            }
            if (!achieved) {
                if (std::holds_alternative<ReachFloor>(objective) && !std::get<ReachFloor>(objective).run_up) {
                    log_msg("  continue from cleared " + part);
                    continue;
                }
                if (best_fail_at.has_value() && !std::holds_alternative<FlipFlaps>(objective) &&
                    (tries * 3) / 4 - spent >= kRetryTries) {
                    auto dyn_flaps = flaps(there, entry->state(), loose(there), ways(there));
                    std::optional<FlipFlaps> pick;
                    double pick_d = 14.01;
                    for (const auto& fl : dyn_flaps) {
                        if (seen_flaps.count(fl.body) || fl.reached(entry->state())) continue;
                        const double d = btk::core::v_dist(*best_fail_at, fl.flap_at);
                        if (d < pick_d) { pick_d = d; pick = fl; }
                    }
                    if (pick.has_value()) {
                        seen_flaps.insert(pick->body);
                        pending.push_front(std::move(objective));
                        pending.push_front(*pick);
                        log_msg("  add blocking flap " + split_module_prefix(pick->part) + " before " + part);
                        continue;
                    }
                }
                if (stuck && !cleared.empty() && tries - spent >= kRetryTries) {
                    const std::string last_id = objective_identity_key(cleared.back().obj);
                    bool can_retry = ((tries * 3) / 4 - spent >= kRetryTries) && (seeds[last_id] < kClearAgain);
                    if (can_retry) {
                        auto last_rec = std::move(cleared.back());
                        cleared.pop_back();
                        const auto sig = std::make_tuple(
                            static_cast<int>(std::nearbyint(entry->state().at.x / 3.0)),
                            static_cast<int>(std::nearbyint(entry->state().at.y / 3.0)),
                            static_cast<int>(std::nearbyint(entry->state().at.z / 3.0)));
                        auto& seen_stuck = stuck_clears[last_id];
                        if (seen_stuck.count(sig)) {
                            seeds[last_id] = kClearAgain;
                            cleared.push_back(std::move(last_rec));
                            can_retry = false;
                        } else {
                            seen_stuck.insert(sig);
                            seeds[last_id] += 1;
                            log_msg("  nothing gets on from where " + mechanism_name(last_rec.obj) +
                                    " left the ball; clear it again");
                            if (entry != sim) entry->close();
                            entry = std::move(last_rec.before_sim);
                            approach.resize(last_rec.app_len);
                            before.resize(last_rec.lbl_len);
                            pending.push_front(std::move(objective));
                            pending.push_front(std::move(last_rec.obj));
                            ++progress;
                            continue;
                        }
                    }
                    if (!can_retry && !std::holds_alternative<ReachFloor>(objective) && !skipped_traps.count(last_id)) {
                        auto last_rec = std::move(cleared.back());
                        cleared.pop_back();
                        skipped_traps.insert(last_id);
                        log_msg("  skip trapping " + mechanism_name(last_rec.obj) + "; roll back and try " + part);
                        if (entry != sim) entry->close();
                        entry = std::move(last_rec.before_sim);
                        cleared_any = !cleared.empty();
                        approach.resize(last_rec.app_len);
                        before.resize(last_rec.lbl_len);
                        pending.push_front(std::move(objective));
                        ++progress;
                        continue;
                    }
                }
                if (!deferred.count(oid) &&
                    (tries * 3) / 4 - spent >= std::min(kRetryTries, tries / 4) &&
                    any_non_deferred) {
                    deferred[oid] = progress;
                    pending.push_back(std::move(objective));
                    log_msg("  defer " + part + "; try remaining mechanisms first");
                    continue;
                }
                if (cleared_any) {
                    log_msg("  stop mechanisms after " + part + "; continue with cleared state");
                    stopped_short = true;
                    break;
                }
                cleanup(); return nullptr;
            }

            cleared.push_back(ClearedRec{objective, entry, before_app, before_lbl});
            entry = std::move(continue_from);
            cleared_any = true;
            ++progress;

            if (std::holds_alternative<LowerStack>(objective)) {
                const auto& ls = std::get<LowerStack>(objective);
                bool any_undeployed = false, any_deployed = false;
                for (const auto& m : pending) {
                    if (std::holds_alternative<LowerStack>(m)) {
                        if (std::get<LowerStack>(m).deployed(entry->state())) any_deployed = true;
                        else any_undeployed = true;
                    }
                }
                if (any_undeployed && (entry->state().at.y < ls.crate.y - 3.5 || any_deployed)) {
                    prune_bypassed_stacks(sector, there, entry, pending, &ls);
                }
            }
            if (std::holds_alternative<FlipFlaps>(objective)) {
                std::vector<DropBridge> db_run;
                while (!pending.empty() && std::holds_alternative<DropBridge>(pending.front()) &&
                       !deferred.count(objective_identity_key(pending.front()))) {
                    db_run.push_back(std::get<DropBridge>(std::move(pending.front())));
                    pending.pop_front();
                }
                if (db_run.size() > 1) {
                    auto psk = make_seeker(sector, there, entry, 0);
                    auto lw = psk->live_guide()->shared_ways();
                    psk->close();
                    std::sort(db_run.begin(), db_run.end(), [&](const DropBridge& a, const DropBridge& b) {
                        Guide ga(lw, a.approach(), nullptr, kFlightDoubt, ball_opt_to_lex(a.material()));
                        ga.start_from(entry->state().at, entry->state().ball);
                        Guide gb(lw, b.approach(), nullptr, kFlightDoubt, ball_opt_to_lex(b.material()));
                        gb.start_from(entry->state().at, entry->state().ball);
                        return ga.remaining(entry->state().at, entry->state().ball) <
                               gb.remaining(entry->state().at, entry->state().ball);
                    });
                }
                for (auto it = db_run.rbegin(); it != db_run.rend(); ++it) pending.push_front(std::move(*it));
            }
            {
                std::vector<LowerStack> srun;
                std::optional<double> tier_y;
                if (!pending.empty() && std::holds_alternative<LowerStack>(pending.front()) &&
                    !deferred.count(objective_identity_key(pending.front()))) {
                    tier_y = std::get<LowerStack>(pending.front()).crate.y;
                }
                while (tier_y.has_value() && !pending.empty() &&
                       std::holds_alternative<LowerStack>(pending.front()) &&
                       !deferred.count(objective_identity_key(pending.front())) &&
                       std::abs(std::get<LowerStack>(pending.front()).crate.y - *tier_y) <= 2.5) {
                    srun.push_back(std::get<LowerStack>(std::move(pending.front())));
                    pending.pop_front();
                }
                if (srun.size() > 1) {
                    std::sort(srun.begin(), srun.end(), [&](const LowerStack& a, const LowerStack& b) {
                        return btk::core::v_dist(a.crate, entry->state().at) < btk::core::v_dist(b.crate, entry->state().at);
                    });
                }
                for (auto it = srun.rbegin(); it != srun.rend(); ++it) pending.push_front(std::move(*it));
            }
            if (!std::holds_alternative<ReachFloor>(objective) && !std::holds_alternative<TipSeesaw>(objective)) {
                auto ln = loose(there);
                bool any_w = false;
                for (const auto& [_, p] : ln) if (part_kind(p.name) == "P_Modul_30_Wippe") { any_w = true; break; }
                if (any_w) {
                    auto dyn_w = ways(there);
                    if (std::holds_alternative<FlipFlaps>(objective)) {
                        auto psk = make_seeker(sector, there, entry, 0);
                        dyn_w = psk->live_guide()->shared_ways();
                        psk->close();
                    }
                    std::vector<std::pair<btk::core::Vec3d, std::optional<std::string>>> dt{
                        {ground().marks.at(goals()[static_cast<std::size_t>(sector - 1)]), std::nullopt}};
                    if (!pending.empty()) dt.emplace_back(objective_approach(pending.front()), objective_material(pending.front()));
                    for (auto& ts : seesaws(sector, there, entry->state(), ln, dyn_w, &dt)) {
                        if (!seen_seesaws.count(ts.body) && !ts.reached(entry->state())) {
                            seen_seesaws.insert(ts.body);
                            pending.push_front(std::move(ts));
                        }
                    }
                }
            }

            const btk::core::Vec3d onward = !pending.empty()
                ? objective_approach(pending.front())
                : ground().marks.at(goals()[static_cast<std::size_t>(sector - 1)]);
            if (std::holds_alternative<SlidePusher>(objective)) {
                const auto& sp = std::get<SlidePusher>(objective);
                const bool paired_next = !pending.empty() && std::holds_alternative<SlidePusher>(pending.front()) &&
                    btk::core::v_dist(sp.start, std::get<SlidePusher>(pending.front()).start) < 25.0;
                if (!paired_next) pending.push_front(pusher_exit(sp, onward, std::nullopt));
            } else if (std::holds_alternative<PressSwitch>(objective) && !weighted_used) {
                pending.push_front(bridge_entry(std::get<PressSwitch>(objective), onward, entry->state().ball));
            } else if (std::holds_alternative<FlipFlaps>(objective)) {
                const auto& fl = std::get<FlipFlaps>(objective);
                bool seen_before = false;
                for (std::size_t ci = 0; ci + 1 < cleared.size(); ++ci) {
                    if (std::holds_alternative<FlipFlaps>(cleared[ci].obj) &&
                        std::get<FlipFlaps>(cleared[ci].obj).body == fl.body) {
                        seen_before = true; break;
                    }
                }
                if (!seen_before) {
                    if (auto rf = return_flap(fl, there, entry, sector)) pending.push_front(std::move(*rf));
                }
            }
            if (pending.empty()) {
                for (auto it = cleared.rbegin(); it != cleared.rend(); ++it) {
                    if (std::holds_alternative<PressSwitch>(it->obj)) {
                        const auto& ps = std::get<PressSwitch>(it->obj);
                        if (!ps.weight.has_value() && !reopened_switches.count(ps.body) && !ps.reached(entry->state())) {
                            reopened_switches.insert(ps.body);
                            pending.push_back(ps);
                            break;
                        }
                    }
                }
            }
            if (pending.empty()) {
                for (auto it = cleared.rbegin(); it != cleared.rend(); ++it) {
                    if (std::holds_alternative<FlipFlaps>(it->obj)) {
                        const auto& fl = std::get<FlipFlaps>(it->obj);
                        int cnt = 0;
                        for (const auto& r : cleared) {
                            if (std::holds_alternative<FlipFlaps>(r.obj) &&
                                std::get<FlipFlaps>(r.obj).body == fl.body) ++cnt;
                        }
                        if (cnt == 1) {
                            if (auto rf = return_flap(fl, there, entry, sector)) {
                                pending.push_back(std::move(*rf));
                                break;
                            }
                        }
                    }
                }
            }
        }

        if (cleared_any && entry != sim && stopped_short) {
            for (auto it = cleared.rbegin(); it != cleared.rend(); ++it) {
                if (!std::holds_alternative<PressSwitch>(it->obj)) continue;
                const auto& ps = std::get<PressSwitch>(it->obj);
                if (ps.weight.has_value() || reopened_switches.count(ps.body) || ps.reached(entry->state())) continue;
                reopened_switches.insert(ps.body);
                auto sw_search = mechanism_search(ps, there, entry->state());
                for (const auto& sw_act : sw_search.actions) {
                    auto sw_g = std::make_shared<Guide>(
                        sw_search.ways, objective_approach(sw_act), nullptr, kFlightDoubt,
                        ball_opt_to_lex(objective_material(sw_act)));
                    if (mechanism_unreachable(*sw_g, entry->state())) continue;
                    auto sw_sk = make_seeker(sector, there, entry, 0, false, sw_g, sw_act);
                    SeekNode* sw_goal = sw_sk->seek(std::min(kRetryTries, kSwitchTries));
                    spent += sw_sk->tries;
                    if (sw_goal && sw_goal->sim) {
                        auto nc = node_commands(sw_goal);
                        auto nl = node_labels(sw_goal);
                        approach.insert(approach.end(), nc.begin(), nc.end());
                        before.insert(before.end(), nl.begin(), nl.end());
                        auto nxt = sw_goal->sim->fork();
                        if (entry != sim) entry->close();
                        entry = std::move(nxt);
                        log_msg("  reopened " + sw_search.part + " at frame " + std::to_string(entry->state().frame) +
                                "; " + std::to_string(sw_sk->tries) + " tries");
                        sw_sk->close();
                        break;
                    }
                    sw_sk->close();
                }
                break;
            }
        }

        if (!cleared_any || entry == sim) { cleanup(); return nullptr; }

        auto sk = make_seeker(sector, there, entry, 0);
        sk->set_plateau_tries(5000);
        auto att = std::make_unique<Attempt>();
        att->seeker = std::move(sk);
        att->approach = std::move(approach);
        att->approach_labels = std::move(before);
        att->entry = entry;
        att->prior_tries = spent;
        entry = sim; // ownership transferred to att

        const int final_budget = std::max(tries - spent, (tries * 3) / 4);
        int probe_cap = final_budget;
        if (stopped_short && ((aids_ && aids_help_) || (!pushers_at_hand_ && pushers_at_hand_help_))) {
            probe_cap = std::min(final_budget, kRetryTries);
        }
        auto* rn = att->seeker->root();
        if (rn->state.checkpoints > sim->state().checkpoints || rn->state.finished) {
            att->goal = rn;
        } else {
            att->goal = att->seeker->seek(std::max(1, probe_cap));
        }
        if (!att->goal && probe_cap < final_budget && rn->left < kNowhere) {
            double best_l = rn->left;
            for (const auto& [_, nd] : att->seeker->nodes()) best_l = std::min(best_l, nd->left);
            if (best_l < rn->left * 0.55) {
                att->goal = att->seeker->seek(std::max(1, final_budget));
            }
        }
        if (att->goal != nullptr) {
            cleanup();
            return att;
        }
        report_failure(*att->seeker);
        att->close();
        cleanup();
        return nullptr;
    } catch (...) {
        cleanup();
        throw;
    }
}

} // namespace btk::autoplay
