#include "solve_detail.hpp"
#include "btk/autoplay/goal_policy.hpp"

#include <algorithm>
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

using solve_detail::fmt_g;
using solve_detail::split_module_prefix;
using solve_detail::ball_opt_to_lex;

namespace {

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

} // namespace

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
