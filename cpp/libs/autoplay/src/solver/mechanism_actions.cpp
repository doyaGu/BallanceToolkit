#include "solve_detail.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace btk::autoplay {

using solve_detail::split_module_prefix;
using solve_detail::ball_opt_to_lex;
using solve_detail::ft_cost_with_ball;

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

} // namespace btk::autoplay
