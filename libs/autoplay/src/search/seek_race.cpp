#include "seek_detail.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace btk::autoplay {
namespace {

using seek_detail::close_sims_vec;
using seek_detail::fmt_0f;
using seek_detail::fmt_g;
using seek_detail::make_sp;

constexpr std::array<int, 5> kSkips = {2, 3, 5, 8, 12};

} // namespace

// ---------------------------------------------------------------------------
// race, shorten, sure, close
// ---------------------------------------------------------------------------

SeekNode* Seeker::race(SeekNode* goal, int budget) {
    std::vector<SeekNode*> way;
    for (SeekNode* n = goal; n != nullptr; n = n->parent) way.push_back(n);
    std::reverse(way.begin(), way.end());
    seeded_.clear();
    for (std::size_t i = 0; i + 1 < way.size(); ++i) seeded_.emplace_back(way[i], way[i + 1]);

    const auto before_pruned = pruned_;
    racing_ = true;
    best_ = goal;
    if (goal_pool_ > 1) {
        if (goal->sim && std::find(arrivals_.begin(), arrivals_.end(), goal) == arrivals_.end()) {
            arrivals_.push_back(goal);
        }
        std::unordered_set<SeekNode*> keep_set(arrivals_.begin(), arrivals_.end());
        keep_set.insert(goal);
        close(goal, keep_set);
    } else {
        arrivals_.clear();
        close(goal);
    }

    std::vector<std::pair<std::shared_ptr<Guide>, double>> saved_doubt;
    for (auto& [_, g] : guides_) {
        saved_doubt.emplace_back(g, g->flight_doubt());
        if (g->flight_doubt() > 0.0) g->set_flight_doubt(0.0);
    }
    nodes_.clear();
    while (!queue_.empty()) queue_.pop();
    root_->key = make_key(root_->state);
    root_->rounds = 0;
    root_->held = true;
    root_->spent = false;
    ask(root_);
    nodes_[root_->key] = root_;
    push_node(root_);

    try {
        seek(tries + budget);
    } catch (...) {
        racing_ = false;
        for (auto& [g, d] : saved_doubt) g->set_flight_doubt(d);
        throw;
    }
    racing_ = false;
    for (auto& [g, d] : saved_doubt) g->set_flight_doubt(d);

    const int base_f = root_->state.frame;
    double nearest_l = std::numeric_limits<double>::infinity();
    for (const auto& [_, n] : nodes_) nearest_l = std::min(nearest_l, n->left);
    log_msg(
        "    race: " + std::to_string(nodes_.size()) + " states, nearest " + fmt_0f(nearest_l) +
        " left; best " + std::to_string(best_->state.frame - base_f) +
        " (the way found: " + std::to_string(goal->state.frame - base_f) + ")");
    if (mode_ == TasMode::hr)
        log_msg("    HR race pruned " + std::to_string(pruned_ - before_pruned));
    return best_;
}

std::vector<std::pair<std::string, std::string>> Seeker::shorten_guided_modes(
    const btk::runtime::State& state,
    double cells,
    const std::vector<btk::core::Vec3d>& full_way,
    const std::vector<Guide::EdgeCondition>& full_conds,
    const std::vector<double>& full_cum) {
    const auto lb = std::lower_bound(full_cum.begin(), full_cum.end(), cells + kTailCells);
    const std::size_t k_end = std::min<std::size_t>(
        full_conds.size(), static_cast<std::size_t>(lb - full_cum.begin()));
    if (k_end == 0) return {};
    const btk::core::Vec3d on{state.at.x, state.at.y - kBallUp, state.at.z};
    double gone = 0.0, air_frames = 0.0;
    std::size_t cut = 0, way_end = 1;
    std::optional<std::pair<std::size_t, FlightCond>> flight;

    for (std::size_t n = 1; n <= k_end; ++n) {
        const auto& cond = full_conds[n - 1];
        if (cond.lift.has_value()) {
            if (gone < cells) {
                std::vector<btk::core::Vec3d> app_in;
                app_in.reserve(n + 1);
                app_in.push_back(on);
                app_in.insert(app_in.end(), full_way.begin(), full_way.begin() + static_cast<std::ptrdiff_t>(n));
                auto pts_full = simplify_steer(app_in);
                std::vector<SteerPoint> pts_base(pts_full.begin() + 1, pts_full.end());
                const auto& landing = full_way[n];
                const double dist = full_cum[n];
                const int frames_cap = static_cast<int>(dist / kSlowest) + kSpareFrames + kLiftWait;
                std::vector<std::pair<std::string, std::string>> out;
                constexpr std::array<std::pair<bool, const char*>, 4> modes{{
                    {false, "go"}, {true, "rush"}, {true, "cut"}, {false, "pace"},
                }};
                for (const auto& [rush, tag] : modes) {
                    const double clearance = kLiftClearance[rush ? 2 : 1];
                    const double height = std::min(cond.lift->ceiling, cond.lift->height + clearance);
                    auto pts = pts_base;
                    SteerPoint sp_l = make_sp(cond.lift->x, cond.lift->z); sp_l.y = height;
                    pts.push_back(sp_l);
                    SteerPoint sp_d = make_sp(landing.x, landing.z); sp_d.hold = rush ? -1 : 0;
                    pts.push_back(sp_d);
                    out.emplace_back(tag, "steer " + std::to_string(frames_cap) + " 0 " + format_steer_points(pts));
                }
                return out;
            }
            break;
        }
        if (gone < cells) {
            if (cond.flight.has_value()) {
                air_frames = std::max(air_frames, cond.flight->air_frames);
                if (!flight.has_value() &&
                    (cond.flight->speed >= kEasySpeed || cond.flight->air_frames >= kLongAirFrames)) {
                    flight = std::make_pair(n, *cond.flight);
                }
            }
            gone = full_cum[n];
            cut = n;
        }
        way_end = n + 1;
    }
    if (cut == 0) return {};
    std::vector<btk::core::Vec3d> seg_way(full_way.begin(), full_way.begin() + static_cast<std::ptrdiff_t>(way_end));
    const auto goal_pt = guide_->goal();
    const bool add_goal = (way_end == k_end + 1) &&
        (gone < cells || way_end - 1 == cut || btk::core::v_dist(seg_way.back(), goal_pt) < 3.0);
    const bool at_end = (cut == way_end - 1);
    const int capped_frames = std::min(
        10000,
        std::max(static_cast<int>(gone / kSlowest), static_cast<int>(std::ceil(air_frames))) + kSpareFrames);

    auto build_straight = [&](bool tight) {
        std::vector<btk::core::Vec3d> s1(seg_way.begin() + 1, seg_way.begin() + static_cast<std::ptrdiff_t>(cut + 1));
        auto st1 = straight(on, s1, tight);
        std::vector<btk::core::Vec3d> in1; in1.push_back(on); in1.insert(in1.end(), st1.begin(), st1.end());
        auto f1 = simplify_steer(in1);
        std::vector<SteerPoint> pts;
        if (f1.size() > 1) pts.assign(f1.begin() + 1, f1.end());

        std::vector<btk::core::Vec3d> s2(seg_way.begin() + static_cast<std::ptrdiff_t>(cut + 1), seg_way.end());
        auto st2 = straight(seg_way[cut], s2, tight);
        std::vector<btk::core::Vec3d> in2; in2.push_back(seg_way[cut]); in2.insert(in2.end(), st2.begin(), st2.end());
        auto f2 = simplify_steer(in2);
        std::vector<SteerPoint> ah;
        if (f2.size() > 1) ah.assign(f2.begin() + 1, f2.end());
        return std::make_pair(std::move(pts), std::move(ah));
    };

    auto [pts_plain, ahead_plain] = build_straight(false);
    auto pts_go = flight.has_value()
        ? flight_points(on, seg_way, flight->first, cut, state.velocity, flight->second)
        : pts_plain;

    auto finish_cmd = [&](std::vector<SteerPoint> pts, std::vector<SteerPoint> ah, bool rush, double pace) {
        if (add_goal) {
            SteerPoint gsp = make_sp(goal_pt.x, goal_pt.z);
            if (at_end) { pts.push_back(gsp); ah.clear(); }
            else ah.push_back(gsp);
        }
        if (ah.size() > 255) ah.resize(255);
        const std::size_t ah_len = ah.size();
        pts.insert(pts.end(), ah.begin(), ah.end());
        if (rush) for (auto& p : pts) p.hold = -1;
        std::string paced = (pace != 1.0) ? ("pace=" + fmt_g(pace) + " ") : "";
        std::string guard = early_stop_prefix(state.at.y, seg_way, capped_frames, pts);
        return "steer " + std::to_string(capped_frames) + " " + std::to_string(ah_len) + " " +
               paced + guard + format_steer_points(pts);
    };

    auto go_cmd = finish_cmd(pts_go, ahead_plain, false, 1.0);
    auto pace_cmd = finish_cmd(pts_go, ahead_plain, false, 1.55);
    auto rush_cmd = finish_cmd(pts_plain, ahead_plain, true, 1.0);
    auto [pts_tight, ahead_tight] = build_straight(true);
    auto cut_cmd = finish_cmd(std::move(pts_tight), std::move(ahead_tight), true, 1.0);
    return {{"go", std::move(go_cmd)}, {"rush", std::move(rush_cmd)}, {"cut", std::move(cut_cmd)}, {"pace", std::move(pace_cmd)}};
}

std::vector<std::optional<std::pair<int, int>>> Seeker::read_many(
    std::vector<std::pair<std::shared_ptr<PoolSim>, std::vector<SeekStep>>>& plays,
    bool bodies) {
    std::vector<std::vector<int>> queues(plays.size());
    for (std::size_t p = 0; p < plays.size(); ++p) {
        for (std::size_t n = 0; n < plays[p].second.size(); ++n) {
            for (std::size_t c = 0; c < plays[p].second[n].commands.size(); ++c) {
                queues[p].push_back(static_cast<int>(n + 1));
            }
        }
    }
    enum class Status { None, Dead, Found };
    std::vector<Status> status(plays.size(), Status::None);
    std::vector<std::pair<int, int>> found_val(plays.size());
    std::vector<std::size_t> cursor(plays.size(), 0);
    std::vector<std::size_t> pending;
    for (std::size_t i = 0; i < plays.size(); ++i) if (!queues[i].empty()) pending.push_back(i);

    auto cleanup = [&]() {
        std::vector<std::shared_ptr<PoolSim>> all;
        all.reserve(plays.size());
        for (auto& [s, _] : plays) if (s) all.push_back(s);
        close_sims_vec(all, false);
    };

    try {
        auto ppool = plays.empty() ? nullptr : plays[0].first->pool();
        if (ppool && ppool->workers() > 1 && !pending.empty()) {
            std::unordered_map<PoolSim*, std::size_t> active;
            for (std::size_t idx : pending) active[plays[idx].first.get()] = idx;
            while (!active.empty()) {
                std::vector<std::shared_ptr<PoolSim>> wl;
                wl.reserve(active.size());
                for (const auto& [_, idx] : active) wl.push_back(plays[idx].first);
                auto done = ppool->wait_sims(wl);
                if (done.empty()) throw std::runtime_error("parallel pool play has no in-flight job");
                std::vector<std::pair<std::shared_ptr<PoolSim>, std::string>> next_subs;
                for (auto& res : done) {
                    auto it = active.find(res.sim.get());
                    if (it == active.end()) continue;
                    const std::size_t idx = it->second;
                    active.erase(it);
                    if (res.error.has_value()) throw std::runtime_error(*res.error);
                    const int step_num = queues[idx][cursor[idx]++];
                    const auto& st = res.sim->pop_reply_no_submit();
                    if (status[idx] == Status::None && st.deaths > root_->state.deaths) {
                        status[idx] = Status::Dead;
                    }
                    if (status[idx] == Status::None && arrived(st)) {
                        status[idx] = Status::Found;
                        found_val[idx] = {st.frame, step_num};
                    }
                    if (cursor[idx] < queues[idx].size()) {
                        if (res.sim->has_job()) {
                            active[res.sim.get()] = idx;
                        } else if (res.sim->has_queued()) {
                            next_subs.emplace_back(res.sim, res.sim->pop_queued());
                            active[res.sim.get()] = idx;
                        }
                    }
                }
                if (!next_subs.empty()) ppool->submit_sims(next_subs, bodies);
            }
        } else {
            while (!pending.empty()) {
                std::vector<std::size_t> next_pending;
                for (std::size_t idx : pending) {
                    const int step_num = queues[idx][cursor[idx]++];
                    const auto& st = plays[idx].first->receive();
                    if (status[idx] == Status::None && st.deaths > root_->state.deaths) {
                        status[idx] = Status::Dead;
                    }
                    if (status[idx] == Status::None && arrived(st)) {
                        status[idx] = Status::Found;
                        found_val[idx] = {st.frame, step_num};
                    }
                    if (cursor[idx] < queues[idx].size()) next_pending.push_back(idx);
                }
                pending = std::move(next_pending);
            }
        }
    } catch (...) {
        cleanup();
        throw;
    }
    cleanup();
    std::vector<std::optional<std::pair<int, int>>> out(plays.size());
    for (std::size_t i = 0; i < plays.size(); ++i) {
        if (status[i] == Status::Found) out[i] = found_val[i];
    }
    return out;
}

SeekNode* Seeker::shorten(SeekNode* goal, int passes) {
    std::vector<SeekStep> steps;
    for (SeekNode* n = goal; n->parent != nullptr; n = n->parent) {
        steps.push_back(SeekStep{n->label, n->commands});
    }
    std::reverse(steps.begin(), steps.end());
    int best_frame = goal->state.frame;
    auto ppool = root_sim_->pool();

    for (int pass = 0; pass < passes; ++pass) {
        if (steps.empty()) break;
        std::vector<std::shared_ptr<PoolSim>> sims;
        sims.push_back(root_sim_->fork());
        struct FoundShort { int frame; std::size_t i; std::vector<SeekStep> rest; };
        std::vector<FoundShort> found;
        try {
            for (std::size_t si = 0; si + 1 < steps.size(); ++si) {
                auto sim = sims.back()->fork();
                if (steps[si].commands.size() > 1) sim->run_many(steps[si].commands);
                else if (steps[si].commands.size() == 1) sim->run(steps[si].commands[0]);
                sims.push_back(std::move(sim));
            }
            struct Trial { std::size_t i; std::size_t j; std::vector<SeekStep> rest; };
            std::vector<Trial> tried;
            std::set<std::tuple<std::size_t, std::size_t, std::string>> seen_tried;

            for (std::size_t i = 0; i < sims.size(); ++i) {
                const auto& st = sims[i]->state();
                const auto ml = lies(moved(st));
                auto git = guides_.find(ml);
                guide_ = (git != guides_.end()) ? git->second : base_;

                auto tr400 = guide_->trace_from(st.at, st.ball, 400.0);
                if (tr400.steps.empty() || tr400.places.size() < 2) continue;

                std::vector<std::pair<std::size_t, double>> targets;
                for (int skip : kSkips) {
                    const std::size_t j = i + static_cast<std::size_t>(skip);
                    if (j > steps.size()) break;
                    double cells = 0.0;
                    if (j == steps.size()) {
                        cells = tr400.cum.back() + 1.0;
                    } else {
                        const auto& to = sims[j]->state().at;
                        std::size_t near = 0;
                        double best_d = std::hypot(tr400.places[0].x - to.x, tr400.places[0].z - to.z);
                        for (std::size_t n = 1; n < tr400.places.size(); ++n) {
                            const double d = std::hypot(tr400.places[n].x - to.x, tr400.places[n].z - to.z);
                            if (d < best_d) { best_d = d; near = n; }
                        }
                        if (best_d > kOffWay) continue;
                        cells = tr400.cum[near];
                    }
                    if (cells >= 2.0) targets.emplace_back(j, cells);
                }
                if (targets.empty()) continue;

                double max_need = 0.0;
                for (const auto& [_, c] : targets) max_need = std::max(max_need, c);
                max_need += kTailCells;
                auto tr_ext = (max_need <= tr400.cum.back())
                    ? std::move(tr400)
                    : guide_->trace_from(st.at, st.ball, max_need);
                if (tr_ext.steps.empty()) continue;

                std::vector<Guide::EdgeCondition> conds;
                conds.reserve(tr_ext.steps.size());
                for (const auto& s : tr_ext.steps) conds.push_back(guide_->condition(s));

                for (const auto& [j, cells] : targets) {
                    for (auto& [tag, cmd] : shorten_guided_modes(st, cells, tr_ext.places, conds, tr_ext.cum)) {
                        if (!seen_tried.emplace(i, j, cmd).second) continue;
                        std::vector<SeekStep> rest;
                        rest.push_back(SeekStep{tag + " " + fmt_0f(cells), {std::move(cmd)}});
                        rest.insert(rest.end(), steps.begin() + static_cast<std::ptrdiff_t>(j), steps.end());
                        tried.push_back(Trial{i, j, std::move(rest)});
                    }
                }
            }

            const std::size_t chunk_size = static_cast<std::size_t>(std::max(at_once_, 256));
            const int root_deaths = root_->state.deaths;
            const bool need_bodies = objective_.has_value();

            for (std::size_t first = 0; first < tried.size(); first += chunk_size) {
                const std::size_t end = std::min(tried.size(), first + chunk_size);
                std::vector<SimPool::ProbeCommandsRequest> reqs;
                reqs.reserve(end - first);
                for (std::size_t k = first; k < end; ++k) {
                    reqs.push_back({sims[tried[k].i], {tried[k].rest[0].commands[0]}});
                }
                auto states = ppool->probe_commands_many(reqs, need_bodies);
                std::vector<std::size_t> going_idx;
                for (std::size_t k = first; k < end; ++k) {
                    const auto& st = states[k - first];
                    const bool alive = (st.deaths == root_deaths);
                    if (alive && arrived(st)) {
                        if (st.frame < best_frame - kBetterFrames) {
                            found.push_back(FoundShort{st.frame, tried[k].i, {tried[k].rest[0]}});
                        }
                    } else if (alive && tried[k].j < steps.size()) {
                        const auto& was = sims[tried[k].j]->state();
                        if (st.ball == was.ball && st.frame < was.frame - kBetterFrames &&
                            btk::core::v_dist(st.at, was.at) < kSamePlace) {
                            going_idx.push_back(k);
                        }
                    }
                }
                if (!going_idx.empty()) {
                    std::vector<SimPool::ProbeCommandsRequest> tail_reqs;
                    tail_reqs.reserve(going_idx.size());
                    for (std::size_t k : going_idx) {
                        std::vector<std::string> all_cmds;
                        for (const auto& s : tried[k].rest) {
                            all_cmds.insert(all_cmds.end(), s.commands.begin(), s.commands.end());
                        }
                        tail_reqs.push_back({sims[tried[k].i], std::move(all_cmds)});
                    }
                    auto tail_states = ppool->probe_commands_many(tail_reqs, need_bodies);
                    std::map<std::size_t, std::vector<std::size_t>> by_parent;
                    for (std::size_t m = 0; m < going_idx.size(); ++m) {
                        if (arrived(tail_states[m])) by_parent[tried[going_idx[m]].i].push_back(going_idx[m]);
                    }
                    if (!by_parent.empty()) {
                        std::vector<std::pair<std::shared_ptr<PoolSim>, std::vector<SeekStep>>> plays;
                        std::vector<std::size_t> play_trial_idx;
                        for (const auto& [pi, idxs] : by_parent) {
                            if (ppool->workers() > 1) {
                                std::vector<std::string> first_cmds;
                                std::vector<std::vector<std::string>> all_lists;
                                for (std::size_t k : idxs) {
                                    std::vector<std::string> cmds;
                                    for (const auto& s : tried[k].rest) {
                                        cmds.insert(cmds.end(), s.commands.begin(), s.commands.end());
                                    }
                                    if (!cmds.empty()) {
                                        first_cmds.push_back(cmds[0]);
                                        all_lists.push_back(std::move(cmds));
                                        play_trial_idx.push_back(k);
                                    }
                                }
                                auto copies = sims[pi]->fork_and_submit_many(first_cmds, need_bodies);
                                for (std::size_t m = 0; m < copies.size(); ++m) {
                                    copies[m]->enqueue_commands(all_lists[m], 1);
                                    plays.emplace_back(std::move(copies[m]), tried[play_trial_idx[play_trial_idx.size() - copies.size() + m]].rest);
                                }
                            } else {
                                for (std::size_t k : idxs) {
                                    auto copy = sims[pi]->fork();
                                    for (const auto& s : tried[k].rest) {
                                        for (const auto& c : s.commands) copy->send(c);
                                    }
                                    plays.emplace_back(std::move(copy), tried[k].rest);
                                    play_trial_idx.push_back(k);
                                }
                            }
                        }
                        auto results = read_many(plays, need_bodies);
                        for (std::size_t m = 0; m < results.size(); ++m) {
                            if (results[m].has_value() && results[m]->first < best_frame - kBetterFrames) {
                                const auto& tr = tried[play_trial_idx[m]];
                                std::vector<SeekStep> prefix(
                                    tr.rest.begin(),
                                    tr.rest.begin() + static_cast<std::ptrdiff_t>(results[m]->second));
                                found.push_back(FoundShort{results[m]->first, tr.i, std::move(prefix)});
                            }
                        }
                    }
                }
            }
            tries += static_cast<int>(tried.size());
        } catch (...) {
            close_sims_vec(sims);
            throw;
        }
        close_sims_vec(sims);
        if (found.empty()) break;
        auto best_it = std::min_element(found.begin(), found.end(), [](const FoundShort& a, const FoundShort& b) {
            return a.frame < b.frame;
        });
        best_frame = best_it->frame;
        std::vector<SeekStep> next_steps(steps.begin(), steps.begin() + static_cast<std::ptrdiff_t>(best_it->i));
        next_steps.insert(next_steps.end(), best_it->rest.begin(), best_it->rest.end());
        steps = std::move(next_steps);
    }

    SeekNode* node = root_;
    auto sim = root_sim_->fork();
    try {
        for (const auto& step : steps) {
            for (const auto& cmd : step.commands) sim->run(cmd);
            node = make_node(node, step.label, step.commands, sim->state(), nullptr);
            if (arrived(sim->state())) break;
        }
    } catch (...) {
        sim->close();
        throw;
    }
    if (node->sim && node->sim != sim && node->sim != root_sim_) node->sim->close();
    node->sim = std::move(sim);
    node->done = true;
    return node;
}

int Seeker::sure(SeekNode* goal, int times) {
    std::vector<SeekStep> steps;
    for (SeekNode* n = goal; n->parent != nullptr; n = n->parent) {
        steps.push_back(SeekStep{n->label, n->commands});
    }
    std::reverse(steps.begin(), steps.end());
    std::mt19937_64 chance(static_cast<uint64_t>(seed_));

    std::vector<std::vector<SeekStep>> offs;
    offs.reserve(static_cast<std::size_t>(times));
    for (int t = 0; t < times; ++t) {
        auto off = steps;
        const std::size_t k = std::min<std::size_t>(3, steps.size());
        std::vector<std::size_t> idxs(steps.size());
        for (std::size_t i = 0; i < steps.size(); ++i) idxs[i] = i;
        std::vector<std::size_t> chosen;
        for (std::size_t c = 0; c < k; ++c) {
            const std::size_t pick = c + (chance() % (idxs.size() - c));
            std::swap(idxs[c], idxs[pick]);
            chosen.push_back(idxs[c]);
        }
        std::sort(chosen.begin(), chosen.end(), std::greater<std::size_t>());
        for (std::size_t at : chosen) {
            const int wait_f = 1 + static_cast<int>(chance() % 3);
            off.insert(off.begin() + static_cast<std::ptrdiff_t>(at),
                       SeekStep{"wait", {"step " + std::to_string(wait_f) + " 0"}});
        }
        offs.push_back(std::move(off));
    }

    auto ppool = root_sim_->pool();
    if (ppool && !offs.empty()) {
        std::vector<SimPool::ProbeCommandsRequest> reqs;
        bool all_nonempty = true;
        for (const auto& off : offs) {
            std::vector<std::string> cmds;
            for (const auto& s : off) cmds.insert(cmds.end(), s.commands.begin(), s.commands.end());
            if (cmds.empty()) { all_nonempty = false; break; }
            reqs.push_back({root_sim_, std::move(cmds)});
        }
        if (all_nonempty) {
            const bool need_bodies = objective_.has_value();
            auto states = ppool->probe_commands_many(reqs, need_bodies);
            const int root_deaths = root_->state.deaths;
            int passed = 0;
            std::vector<std::vector<SeekStep>> verify;
            for (std::size_t i = 0; i < states.size(); ++i) {
                if (states[i].deaths == root_deaths && arrived(states[i])) {
                    ++passed;
                } else if (states[i].deaths != root_deaths && arrived(states[i])) {
                    verify.push_back(offs[i]);
                }
            }
            if (!verify.empty()) {
                std::vector<std::pair<std::shared_ptr<PoolSim>, std::vector<SeekStep>>> plays;
                for (const auto& off : verify) {
                    std::vector<std::string> cmds;
                    for (const auto& s : off) cmds.insert(cmds.end(), s.commands.begin(), s.commands.end());
                    std::shared_ptr<PoolSim> copy;
                    if (ppool->workers() > 1) {
                        copy = root_sim_->fork_and_submit_many({cmds[0]}, need_bodies)[0];
                        copy->enqueue_commands(cmds, 1);
                    } else {
                        copy = root_sim_->fork();
                        for (const auto& c : cmds) copy->send(c);
                    }
                    plays.emplace_back(std::move(copy), off);
                }
                auto res = read_many(plays, need_bodies);
                for (const auto& r : res) if (r.has_value()) ++passed;
            }
            return passed;
        }
    }
    return 0;
}

void Seeker::close(SeekNode* keep, const std::unordered_set<SeekNode*>& keep_set) {
    std::unordered_set<SeekNode*> prot = keep_set;
    prot.insert(root_);
    if (keep) prot.insert(keep);

    std::vector<std::shared_ptr<PoolSim>> closing;
    std::unordered_set<PoolSim*> seen;
    auto collect = [&](SeekNode* n) {
        if (!n || !n->sim || prot.count(n)) return;
        if (seen.insert(n->sim.get()).second) closing.push_back(std::move(n->sim));
        else n->sim.reset();
    };
    for (auto& [_, n] : nodes_) collect(n);
    for (SeekNode* n : arrivals_) collect(n);
    if (keep_set.empty()) {
        std::vector<SeekNode*> kept_arr;
        for (SeekNode* n : arrivals_) if (prot.count(n)) kept_arr.push_back(n);
        arrivals_ = std::move(kept_arr);
    }
    close_sims_vec(closing, false);
}

std::vector<std::string> node_commands(const SeekNode* node) {
    std::vector<std::vector<std::string>> chunks;
    for (const SeekNode* n = node; n && n->parent != nullptr; n = n->parent) {
        chunks.push_back(n->commands);
    }
    std::vector<std::string> out;
    for (auto it = chunks.rbegin(); it != chunks.rend(); ++it) {
        out.insert(out.end(), it->begin(), it->end());
    }
    return out;
}

std::vector<std::string> node_labels(const SeekNode* node) {
    std::vector<std::string> out;
    for (const SeekNode* n = node; n && n->parent != nullptr; n = n->parent) {
        out.push_back(n->label);
    }
    std::reverse(out.begin(), out.end());
    return out;
}

} // namespace btk::autoplay
