#include "seek_detail.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace btk::autoplay {
namespace {

using seek_detail::close_sims_vec;

struct DriveFirstSpec {
    double dist;
    bool careful = false;
    bool rush = false;
    double pace = 1.0;
    double aside = 0.0;
    bool use_lift = false;
};

constexpr std::array<DriveFirstSpec, 16> kDriveFirstSpecs = {{
    {220.0, false, false, 1.0, 0.0, false},
    {220.0, true, false, 1.0, 0.0, false},
    {220.0, false, true, 1.0, 0.0, false},
    {220.0, false, false, 0.72, 0.0, false},
    {130.0, false, false, 1.0, 0.0, false},
    {130.0, true, false, 1.0, 0.0, false},
    {130.0, false, true, 1.0, 0.0, false},
    {130.0, false, false, 0.72, 0.0, false},
    {72.0, false, false, 1.0, 0.0, false},
    {72.0, true, false, 1.0, 0.0, false},
    {72.0, false, true, 1.0, 0.0, false},
    {40.0, true, false, 1.0, 0.0, false},
    {40.0, false, true, 1.0, 0.0, false},
    {64.0, false, false, 1.0, 0.0, true},
    {28.0, true, false, 1.0, 1.2, false},
    {28.0, true, false, 1.0, -1.2, false},
}};

bool is_command_failed_err(const std::string& err) noexcept {
    return err.find("command_failed") != std::string::npos;
}

} // namespace

// ---------------------------------------------------------------------------
// drive_first, _seek_pipelined, seek
// ---------------------------------------------------------------------------

SeekNode* Seeker::drive_first(int budget, int max_rounds, SeekNode* start) {
    drove_first_ = true;
    auto ppool = root_sim_->pool();
    if (!ppool || objective_.has_value() || racing_) return nullptr;
    SeekNode* cur = start ? start : root_;
    if (start != nullptr) ++drive_triggers_;
    if (cur->left < drive_best_left_) drive_best_left_ = cur->left;
    const int base_deaths = root_->state.deaths;

    for (int round = 0; round < max_rounds; ++round) {
        if (budget - tries < 4 || !cur->sim) break;
        const auto& st = cur->state;
        if (arrived(st, &cur->key.collected)) return cur;
        if (st.ball.empty()) break;
        guide_ = cur->guide;
        const double cur_rem = cur->left;
        if (!std::isfinite(cur_rem)) break;

        std::vector<std::string> cands;
        std::unordered_set<std::string> seen;
        const int cap = std::min(16, budget - tries);
        for (const auto& sp : kDriveFirstSpecs) {
            GuidedOpts go;
            go.careful = sp.careful;
            go.rush = sp.rush;
            go.pace = sp.pace;
            go.aside = sp.aside;
            if (sp.use_lift) go.lift_clearance = kLiftClearance[1];
            auto made = guided(st, sp.dist, go);
            if (!made.has_value()) continue;
            if (seen.insert(made->first).second) {
                cands.push_back(std::move(made->first));
                if (static_cast<int>(cands.size()) >= cap) break;
            }
        }
        if (cands.empty()) break;

        std::vector<SimPool::ProbeCommandsRequest> reqs;
        reqs.reserve(cands.size());
        for (const auto& c : cands) reqs.push_back({cur->sim, {c}});
        std::vector<btk::runtime::State> results;
        try {
            results = ppool->probe_commands_many(reqs, false);
        } catch (const std::exception&) {
            break;
        }
        tries += static_cast<int>(cands.size());

        std::optional<std::string> winner_cmd;
        bool winner_arrived = false;
        double best_rem = std::numeric_limits<double>::infinity();
        int best_frame = INT32_MAX;
        for (std::size_t idx = 0; idx < cands.size(); ++idx) {
            const auto& rst = results[idx];
            if (rst.deaths > base_deaths) continue;
            if (arrived(rst)) {
                winner_cmd = cands[idx];
                winner_arrived = true;
                break;
            }
            std::string ball_kind;
            if (!rst.ball.empty()) {
                if (rst.velocity.y < -0.35 || !supported(rst.at, guide_.get())) continue;
                ball_kind = becoming(rst);
            } else {
                ball_kind = becoming(rst);
                if (ball_kind.empty()) continue;
            }
            const double rem = guide_->remaining(rst.at, ball_kind);
            if (rem < cur_rem - 6.0 && (rem < best_rem || (rem == best_rem && rst.frame < best_frame))) {
                best_rem = rem;
                best_frame = rst.frame;
                winner_cmd = cands[idx];
            }
        }
        if (!winner_cmd.has_value()) break;

        auto child = cur->sim->fork();
        bool keep_child = false;
        std::vector<std::string> cmds{*winner_cmd};
        btk::runtime::State nst = child->run(*winner_cmd);
        if (nst.deaths > base_deaths) { child->close(); break; }
        if (nst.ball.empty() && !arrived(nst)) {
            for (int w = 0; w < 8; ++w) {
                if (!nst.ball.empty() || nst.deaths > base_deaths || arrived(nst)) break;
                cmds.push_back("step 30 0");
                nst = child->run("step 30 0");
            }
        }
        if (nst.deaths > base_deaths || (nst.ball.empty() && !arrived(nst))) {
            child->close();
            break;
        }
        SeekNode* new_node = make_node(cur, "drive", std::move(cmds), nst, child);
        if (winner_arrived || arrived(nst, &new_node->key.collected)) {
            new_node->done = true;
            nodes_[new_node->key] = new_node;
            return new_node;
        }
        if (new_node->left >= cur_rem - 6.0) {
            new_node->sim.reset();
            child->close();
            break;
        }
        auto oit = nodes_.find(new_node->key);
        if (oit != nodes_.end() && !better_run(mode_, new_node->state, oit->second->state)) {
            new_node->sim.reset();
            child->close();
            break;
        }
        if (oit != nodes_.end() && oit->second->sim && oit->second->sim != root_sim_) {
            oit->second->sim->close();
            oit->second->sim.reset();
        }
        nodes_[new_node->key] = new_node;
        push_node(new_node);
        if (new_node->left < drive_best_left_) drive_best_left_ = new_node->left;
        keep_child = true;
        cur = new_node;
        if (!keep_child) child->close();
    }
    guide_ = base_;
    let_go();
    return nullptr;
}

SeekNode* Seeker::commit_slot(ParentSlot& slot) {
    SeekNode* reached = nullptr;
    std::vector<std::shared_ptr<PoolSim>> discarded;
    auto ordered = std::move(slot.finished);
    slot.finished.clear();
    std::sort(ordered.begin(), ordered.end(), [](const TryRec& a, const TryRec& b) {
        return a.order < b.order;
    });
    for (auto& attempt : ordered) {
        SeekNode* child = end_attempt(attempt, &discarded);
        if (child != nullptr) {
            push_node(child);
            if (child->done && (!reached || better_run(mode_, child->state, reached->state))) {
                reached = child;
            } else if (!reached && seed_ == 1 && !objective_.has_value() && !racing_ &&
                       drive_triggers_ < kDriveFirstMaxTriggers && child->sim &&
                       !child->state.ball.empty() &&
                       child->left <= drive_best_left_ - kDriveFirstAdvance &&
                       supported(child->state.at, child->guide.get())) {
                if (SeekNode* drove = drive_first(tries + 320, 24, child)) {
                    reached = drove;
                }
            }
        }
    }
    if (!discarded.empty()) close_sims_vec(discarded, true);
    if (slot.node->held && !slot.node->spent) push_node(slot.node);
    return reached;
}

SeekNode* Seeker::seek_pipelined(int budget) {
    auto ppool = root_sim_->pool();
    const std::size_t window = static_cast<std::size_t>(std::max(1, turn_));
    std::deque<ParentSlot> in_flight;
    std::unordered_map<PoolSim*, std::pair<ParentSlot*, TryRec>> pool_active;
    std::vector<std::shared_ptr<PoolSim>> active_owners;
    int next_log = tries + 1000;

    auto launch_next = [&]() {
        for (int pass = 0; pass < 4; ++pass) {
            std::vector<SeekNode*> skipped;
            while (in_flight.size() < window && !queue_.empty() && tries < budget) {
                auto taken = take(1);
                if (taken.empty()) break;
                SeekNode* node = taken[0];
                auto opts = options(node);
                node->rounds += 1;
                if (opts.empty()) {
                    node->spent = racing_;
                    if (node->held && !node->spent) skipped.push_back(node);
                    continue;
                }
                std::shared_ptr<PoolSim> sim;
                try {
                    sim = sim_of(node);
                } catch (const std::exception&) {
                    if (node == root_) throw;
                    if (node->sim) { node->sim->close(); node->sim.reset(); }
                    record_crashed(node);
                    if (node->held && !node->spent) skipped.push_back(node);
                    continue;
                }
                std::vector<OptionRec> valid;
                for (auto& o : opts) if (!o.commands.empty()) valid.push_back(std::move(o));
                if (valid.empty()) {
                    if (node->held && !node->spent) skipped.push_back(node);
                    continue;
                }
                std::vector<std::string> first_cmds;
                first_cmds.reserve(valid.size());
                for (const auto& o : valid) first_cmds.push_back(o.commands[0]);
                std::vector<std::shared_ptr<PoolSim>> children;
                try {
                    children = sim->fork_and_submit_many(first_cmds);
                } catch (const std::exception&) {
                    record_crashed(node, static_cast<int>(valid.size()));
                    if (node->held && !node->spent) skipped.push_back(node);
                    continue;
                }
                in_flight.push_back(ParentSlot{node, static_cast<int>(valid.size()), {}, restless_});
                ParentSlot* slot_ptr = &in_flight.back();
                for (std::size_t i = 0; i < valid.size(); ++i) {
                    ++tries;
                    TryRec tr;
                    tr.parent = node;
                    tr.label = std::move(valid[i].label);
                    tr.commands.push_back(valid[i].commands[0]);
                    for (std::size_t k = 1; k < valid[i].commands.size(); ++k) {
                        tr.pending.push_back(std::move(valid[i].commands[k]));
                    }
                    tr.sim = children[i];
                    tr.way = valid[i].way;
                    tr.family = std::move(valid[i].family);
                    tr.ahead_key = std::move(valid[i].ahead_key);
                    tr.order = static_cast<int>(i + 1);
                    pool_active.emplace(children[i].get(), std::make_pair(slot_ptr, std::move(tr)));
                }
                for (auto& [_, g] : guides_) g->tries = tries;
            }
            for (SeekNode* s : skipped) push_node(s);
            if (!in_flight.empty() || skipped.empty()) break;
        }
    };

    auto cleanup = [&]() {
        std::vector<std::shared_ptr<PoolSim>> leftover;
        for (auto& [_, pair] : pool_active) {
            if (pair.second.sim) leftover.push_back(std::move(pair.second.sim));
        }
        pool_active.clear();
        for (auto& slot : in_flight) {
            for (auto& a : slot.finished) {
                if (a.sim) leftover.push_back(std::move(a.sim));
            }
        }
        in_flight.clear();
        if (!leftover.empty()) {
            try { close_sims_vec(leftover, true); } catch (...) {}
        }
        try { ppool->flush_releases(); } catch (...) {}
    };

    try {
        launch_next();
        while (!in_flight.empty()) {
            while (!in_flight.empty() && in_flight.front().pending_count == 0) {
                auto head = std::move(in_flight.front());
                in_flight.pop_front();
                SeekNode* reached = commit_slot(head);
                if (reached != nullptr) { cleanup(); return reached; }
                if (root_doomed()) { cleanup(); return nullptr; }
                let_go();
                next_log = log_progress(next_log);
                if (stagnant) { cleanup(); return nullptr; }
                launch_next();
            }
            if (in_flight.empty()) break;

            std::vector<std::shared_ptr<PoolSim>> wait_list;
            wait_list.reserve(pool_active.size());
            for (const auto& [_, pair] : pool_active) wait_list.push_back(pair.second.sim);
            auto done = ppool->wait_sims(wait_list);

            std::vector<std::tuple<ParentSlot*, TryRec, std::string>> followups;
            std::vector<std::shared_ptr<PoolSim>> to_close;
            std::optional<std::string> fatal_err;

            for (auto& res : done) {
                auto it = pool_active.find(res.sim.get());
                if (it == pool_active.end()) continue;
                ParentSlot* slot_ptr = it->second.first;
                TryRec attempt = std::move(it->second.second);
                pool_active.erase(it);

                if (res.error.has_value()) {
                    to_close.push_back(std::move(attempt.sim));
                    slot_ptr->pending_count -= 1;
                    if (ppool->broken() || !is_command_failed_err(*res.error)) {
                        if (!fatal_err.has_value()) fatal_err = *res.error;
                    } else {
                        record_crashed(attempt.parent);
                    }
                    continue;
                }
                if (fatal_err.has_value()) {
                    to_close.push_back(std::move(attempt.sim));
                    slot_ptr->pending_count -= 1;
                    continue;
                }
                const auto& st = attempt.sim->receive();
                auto cmd = next_attempt_command(attempt, st, attempt.parent->guide.get(), &slot_ptr->restless);
                if (cmd.has_value()) {
                    followups.emplace_back(slot_ptr, std::move(attempt), std::move(*cmd));
                    continue;
                }
                slot_ptr->finished.push_back(std::move(attempt));
                slot_ptr->pending_count -= 1;
            }
            if (!to_close.empty()) ppool->close_many(to_close, true);
            if (fatal_err.has_value()) {
                for (auto& [sp, a, _] : followups) {
                    PoolSim* raw = a.sim.get();
                    pool_active.emplace(raw, std::make_pair(sp, std::move(a)));
                }
                throw std::runtime_error("SimPool failed: " + *fatal_err);
            }
            if (!followups.empty()) {
                std::vector<std::pair<std::shared_ptr<PoolSim>, std::string>> sub;
                sub.reserve(followups.size());
                for (const auto& [_, a, cmd] : followups) sub.emplace_back(a.sim, cmd);
                try {
                    ppool->submit_sims(sub);
                    for (auto& [sp, a, _] : followups) {
                        PoolSim* raw = a.sim.get();
                        pool_active.emplace(raw, std::make_pair(sp, std::move(a)));
                    }
                } catch (const std::exception&) {
                    std::vector<std::shared_ptr<PoolSim>> cls;
                    for (auto& [sp, a, _] : followups) {
                        cls.push_back(std::move(a.sim));
                        sp->pending_count -= 1;
                        record_crashed(a.parent);
                    }
                    ppool->close_many(cls);
                }
            }
        }
    } catch (...) {
        cleanup();
        throw;
    }
    cleanup();
    return nullptr;
}

SeekNode* Seeker::seek(int budget, Observer* observer, bool strict_budget) {
    auto ppool = root_sim_->pool();
    // Regular guidance already explores direct steering in the frontier.
    // Reserve the extra greedy probes for terrain guidance or explicit pipelining.
    if (!observer && (pipeline_ || base_->ways().terrain_search) && !drove_first_ && seed_ == 1 &&
        !objective_.has_value() && !racing_ && budget - tries >= 32 && ppool) {
        if (SeekNode* drove = drive_first(budget)) return drove;
    }
    if (!strict_budget && !observer && pipeline_ && ppool && ppool->workers() > 1) {
        return seek_pipelined(budget);
    }
    int next_log = tries + 1000;
    while (!queue_.empty() && tries < budget) {
        auto taken = take();
        if (taken.empty()) break;

        std::unordered_map<PoolSim*, TryRec> pool_active;
        std::vector<TryRec> sync_active;
        std::vector<TryRec> finished;
        int next_order = 0;

        auto cleanup_round = [&]() {
            std::vector<std::shared_ptr<PoolSim>> leftover;
            for (auto& [_, a] : pool_active) if (a.sim) leftover.push_back(std::move(a.sim));
            for (auto& a : sync_active) if (a.sim) leftover.push_back(std::move(a.sim));
            if (!leftover.empty()) {
                try { close_sims_vec(leftover, false); } catch (...) {}
            }
        };

        try {
            for (SeekNode* node : taken) {
                auto opts = options(node);
                node->rounds += 1;
                if (opts.empty()) {
                    node->spent = racing_;
                    continue;
                }
                std::shared_ptr<PoolSim> sim;
                try {
                    sim = sim_of(node);
                } catch (const std::exception&) {
                    if (node == root_) throw;
                    if (node->sim) { node->sim->close(); node->sim.reset(); }
                    record_crashed(node);
                    continue;
                }
                std::vector<OptionRec> valid;
                for (auto& o : opts) if (!o.commands.empty()) valid.push_back(std::move(o));
                if (strict_budget && static_cast<int>(valid.size()) > budget - tries)
                    valid.resize(static_cast<size_t>(budget - tries));
                if (valid.empty()) continue;

                if (!observer && ppool && ppool->workers() > 1) {
                    std::vector<std::string> first_cmds;
                    first_cmds.reserve(valid.size());
                    for (const auto& o : valid) first_cmds.push_back(o.commands[0]);
                    std::vector<std::shared_ptr<PoolSim>> children;
                    try {
                        children = sim->fork_and_submit_many(first_cmds);
                    } catch (const std::exception&) {
                        record_crashed(node, static_cast<int>(valid.size()));
                        continue;
                    }
                    for (std::size_t i = 0; i < valid.size(); ++i) {
                        ++next_order;
                        ++tries;
                        TryRec tr;
                        tr.parent = node;
                        tr.label = std::move(valid[i].label);
                        tr.commands.push_back(valid[i].commands[0]);
                        for (std::size_t k = 1; k < valid[i].commands.size(); ++k) {
                            tr.pending.push_back(std::move(valid[i].commands[k]));
                        }
                        tr.sim = children[i];
                        tr.way = valid[i].way;
                        tr.family = std::move(valid[i].family);
                        tr.ahead_key = std::move(valid[i].ahead_key);
                        tr.order = next_order;
                        pool_active.emplace(children[i].get(), std::move(tr));
                    }
                } else {
                    std::vector<std::string> first;
                    for (const auto& o : valid) first.push_back(o.commands.front());
                    std::vector<std::shared_ptr<PoolSim>> children;
                    if (observer) {
                        // Complete the first wave before starting the next one. Rotate
                        // physical submission order, never candidate merge order.
                        children.resize(valid.size());
                        const auto width = static_cast<std::size_t>(ppool->workers());
                        const auto step = std::min(width, std::max<std::size_t>(1, valid.size() / 2));
                        for (std::size_t lo = 0; lo < valid.size(); lo += step) {
                            std::vector<std::string> cmds;
                            std::vector<int> wave;
                            for (auto j = lo; j < std::min(lo + step, valid.size()); ++j) {
                                const auto ix = (j + observer->rotation) % valid.size();
                                cmds.push_back(first[ix]);
                                wave.push_back(tries + static_cast<int>(ix) + 1);
                            }
                            std::vector<std::shared_ptr<PoolSim>> group;
                            if (width == 1) {
                                group = sim->fork_and_submit_many(cmds);
                            } else {
                                for (std::size_t j = 0; j < cmds.size(); ++j) {
                                    const int worker = (wave[j] - 1) % ppool->workers();
                                    observer->migrations += worker != sim->last_worker();
                                    group.push_back(sim->fork_on_worker(cmds[j], worker));
                                }
                            }
                            for (std::size_t j = 0; j < group.size(); ++j) {
                                group[j]->await_reply();
                                children[wave[j] - tries - 1] = std::move(group[j]);
                            }
                            observer->wave(std::move(wave));
                        }
                    } else if (ppool) {
                        children = sim->try_fork_tree(first);
                    }
                    for (std::size_t index = 0; index < valid.size(); ++index) {
                        auto& o = valid[index];
                        std::shared_ptr<PoolSim> copy;
                        if (!children.empty()) copy = std::move(children[index]);
                        else try {
                            copy = sim->fork();
                            copy->send(o.commands[0]);
                        } catch (const std::exception&) {
                            if (copy) copy->close();
                            record_crashed(node);
                            continue;
                        }
                        ++next_order;
                        ++tries;
                        TryRec tr;
                        tr.parent = node;
                        tr.label = std::move(o.label);
                        tr.commands.push_back(o.commands[0]);
                        for (std::size_t k = 1; k < o.commands.size(); ++k) {
                            tr.pending.push_back(std::move(o.commands[k]));
                        }
                        tr.sim = std::move(copy);
                        tr.way = o.way;
                        tr.family = std::move(o.family);
                        tr.ahead_key = std::move(o.ahead_key);
                        tr.order = next_order;
                        sync_active.push_back(std::move(tr));
                    }
                }
            }
            for (auto& [_, g] : guides_) g->tries = tries;

            while (!pool_active.empty() || !sync_active.empty()) {
                if (!pool_active.empty()) {
                    std::vector<std::shared_ptr<PoolSim>> wait_list;
                    wait_list.reserve(pool_active.size());
                    for (const auto& [_, a] : pool_active) wait_list.push_back(a.sim);
                    auto done = ppool->wait_sims(wait_list);
                    std::vector<std::pair<TryRec, std::string>> followups;
                    std::vector<std::shared_ptr<PoolSim>> to_close;
                    std::optional<std::string> fatal_err;

                    for (auto& res : done) {
                        auto it = pool_active.find(res.sim.get());
                        if (it == pool_active.end()) continue;
                        TryRec attempt = std::move(it->second);
                        pool_active.erase(it);
                        if (res.error.has_value()) {
                            to_close.push_back(std::move(attempt.sim));
                            if (ppool->broken() || !is_command_failed_err(*res.error)) {
                                if (!fatal_err.has_value()) fatal_err = *res.error;
                            } else {
                                record_crashed(attempt.parent);
                            }
                            continue;
                        }
                        if (fatal_err.has_value()) {
                            to_close.push_back(std::move(attempt.sim));
                            continue;
                        }
                        const auto& st = attempt.sim->receive();
                        guide_ = attempt.parent->guide;
                        auto cmd = next_attempt_command(attempt, st);
                        if (cmd.has_value()) {
                            followups.emplace_back(std::move(attempt), std::move(*cmd));
                        } else {
                            finished.push_back(std::move(attempt));
                        }
                    }
                    if (!to_close.empty()) ppool->close_many(to_close);
                    if (fatal_err.has_value()) {
                        for (auto& [a, _] : followups) {
                            PoolSim* raw = a.sim.get();
                            pool_active.emplace(raw, std::move(a));
                        }
                        throw std::runtime_error("SimPool failed: " + *fatal_err);
                    }
                    if (!followups.empty()) {
                        std::vector<std::pair<std::shared_ptr<PoolSim>, std::string>> sub;
                        sub.reserve(followups.size());
                        for (const auto& [a, cmd] : followups) sub.emplace_back(a.sim, cmd);
                        try {
                            ppool->submit_sims(sub);
                            for (auto& [a, _] : followups) {
                                PoolSim* raw = a.sim.get();
                                pool_active.emplace(raw, std::move(a));
                            }
                        } catch (const std::exception&) {
                            std::vector<std::shared_ptr<PoolSim>> cls;
                            for (auto& [a, _] : followups) {
                                cls.push_back(std::move(a.sim));
                                record_crashed(a.parent);
                            }
                            ppool->close_many(cls);
                        }
                    }
                    continue;
                }
                std::vector<TryRec> next_sync;
                for (auto& attempt : sync_active) {
                    try {
                        const auto& st = attempt.sim->receive();
                        guide_ = attempt.parent->guide;
                        auto cmd = next_attempt_command(attempt, st);
                        if (cmd.has_value()) {
                            attempt.sim->send(*cmd);
                            next_sync.push_back(std::move(attempt));
                        } else {
                            finished.push_back(std::move(attempt));
                        }
                    } catch (const std::exception&) {
                        if (observer) throw;
                        if (attempt.sim) attempt.sim->close();
                        record_crashed(attempt.parent);
                    }
                }
                sync_active = std::move(next_sync);
            }
        } catch (...) {
            cleanup_round();
            std::vector<std::shared_ptr<PoolSim>> fin_sims;
            for (auto& a : finished) if (a.sim) fin_sims.push_back(std::move(a.sim));
            if (!fin_sims.empty()) { try { close_sims_vec(fin_sims); } catch (...) {} }
            throw;
        }

        std::sort(finished.begin(), finished.end(), [](const TryRec& a, const TryRec& b) {
            return a.order < b.order;
        });
        SeekNode* reached = nullptr;
        std::vector<std::shared_ptr<PoolSim>> discarded;
        if (observer) observer->begin_round();
        for (auto& attempt : finished) {
            if (observer) observer->candidate(attempt.parent, attempt.label, attempt.commands, attempt.sim->state());
            SeekNode* node = end_attempt(attempt, &discarded);
            if (observer) observer->merged(node);
            if (node != nullptr) {
                push_node(node);
                if (node->done && (!reached || better_run(mode_, node->state, reached->state))) {
                    reached = node;
                }
            }
        }
        if (!discarded.empty()) close_sims_vec(discarded, false);
        for (SeekNode* node : taken) {
            if (node->held && !node->spent) push_node(node);
        }
        if (observer) observer->end_round();
        if (reached != nullptr) return reached;
        if (root_doomed()) return nullptr;
        let_go();
        next_log = log_progress(next_log);
        if (stagnant) return nullptr;
    }
    return nullptr;
}

} // namespace btk::autoplay
