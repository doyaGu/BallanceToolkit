#include "btk/autoplay/objectives.hpp"

#include "btk/autoplay/actions.hpp"
#include "btk/autoplay/space.hpp"
#include "btk/autoplay/steer.hpp"
#include "btk/runtime/bodies.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <queue>
#include <set>
#include <stdexcept>
#include <unordered_set>

namespace btk::autoplay {

namespace {

double dist_xz(btk::core::Vec3d a, btk::core::Vec3d b) noexcept {
    return std::hypot(a.x - b.x, a.z - b.z);
}

std::string fmt3(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.3f", v);
    return std::string(buf);
}

double round4(double v) noexcept {
    return std::round(v * 10000.0) / 10000.0;
}

void close_branches(const std::vector<std::shared_ptr<PoolSim>>& sims) {
    if (sims.empty()) return;
    std::vector<std::shared_ptr<PoolSim>> batch;
    batch.reserve(sims.size());
    for (const auto& s : sims) {
        if (s && !s->closed()) batch.push_back(s);
    }
    if (!batch.empty()) {
        batch[0]->pool()->close_many(batch);
    }
}

} // namespace

void SemanticSubgoal::validate() const {
    if (kind != "reach" && kind != "checkpoint" && kind != "finish" && kind != "push_box") {
        throw std::invalid_argument("unknown semantic goal kind: " + kind);
    }
    if (!std::isfinite(radius) || radius <= 0 ||
        (height_tolerance && (!std::isfinite(*height_tolerance) || *height_tolerance < 0)))
        throw std::invalid_argument("invalid goal tolerance");
    if (!std::isfinite(target.x) || !std::isfinite(target.y) || !std::isfinite(target.z)) {
        throw std::invalid_argument("goal target must be three finite coordinates");
    }
}

void GoalPlan::validate() const {
    if (goals.empty()) {
        throw std::invalid_argument("a goal plan must contain at least one goal");
    }
    if (node_budget < 0 ||
        (max_frames.has_value() && *max_frames < 0) ||
        step_frames < 1 || step_frames > btk::runtime::kMostFrames ||
        beam_width < 1) {
        throw std::invalid_argument(
            "budgets must be non-negative, step_frames in 1..10000, and beam_width >= 1");
    }
    for (const auto& g : goals) g.validate();
}

void bind_checkpoints(
    std::vector<SemanticSubgoal>& goals,
    const btk::runtime::State& opening,
    int sector) {
    for (auto& goal : goals) {
        if (goal.checkpoint_sector.has_value()) {
            if (*goal.checkpoint_sector < sector) {
                throw std::invalid_argument(
                    "checkpoint goal '" + goal.subgoal_id + "' precedes starting sector " +
                    std::to_string(sector));
            }
            goal.event_count = opening.checkpoints + *goal.checkpoint_sector - sector + 1;
        }
    }
}

bool bind_goals(
    std::vector<SemanticSubgoal>& goals,
    const btk::runtime::State& state,
    int sector) {
    for (auto& goal : goals) {
        if (goal.box_name.has_value() && !goal.body_id.has_value() && goal.sector <= sector) {
            auto body = btk::runtime::bind_box(state, *goal.box_name, goal.box_spawn);
            if (body.has_value()) {
                goal.body_id = body;
            }
        }
    }
    for (const auto& g : goals) {
        if (g.box_name.has_value() && !g.body_id.has_value() && g.sector == sector) {
            return true;
        }
    }
    return false;
}

bool subgoal_satisfied(
    const SemanticSubgoal& subgoal,
    const btk::runtime::State& state,
    int base_checkpoints) {
    if (state.deaths > 0) return false;
    if (subgoal.required_ball.has_value() && !subgoal.required_ball->empty() &&
        state.ball != *subgoal.required_ball) {
        return false;
    }
    if (subgoal.kind == "finish") {
        return state.finished;
    }
    if (subgoal.kind == "checkpoint") {
        if (subgoal.event_count.has_value()) {
            return state.checkpoints == *subgoal.event_count;
        }
        return state.checkpoints >= base_checkpoints + 1;
    }
    if (subgoal.kind == "push_box") {
        if (!subgoal.box_name.has_value() || subgoal.box_name->empty()) return false;
        const auto bpos = btk::runtime::box_position(state, *subgoal.box_name, subgoal.body_id);
        if (!bpos.has_value()) return false;
        return dist_xz(*bpos, subgoal.target) <= subgoal.radius &&
               std::abs(bpos->y - subgoal.target.y) <= subgoal.height_tolerance.value_or(3.0);
    }
    return dist_xz(state.at, subgoal.target) <= subgoal.radius &&
           std::abs(state.at.y - subgoal.target.y) <= subgoal.height_tolerance.value_or(3.5);
}

SubgoalBucket subgoal_state_bucket(
    const SemanticSubgoal& subgoal,
    const btk::runtime::State& state) {
    int bx = 0;
    int bz = 0;
    if (subgoal.kind == "push_box" && subgoal.box_name.has_value() && !subgoal.box_name->empty()) {
        const auto bp = btk::runtime::box_position(state, *subgoal.box_name, subgoal.body_id);
        if (bp.has_value()) {
            bx = static_cast<int>(std::llround(bp->x / 1.5));
            bz = static_cast<int>(std::llround(bp->z / 1.5));
        }
    }
    // A constrained approach to a narrow port can require a running start.
    // Preserve opposite velocities in the same cell for these player goals.
    if (subgoal.height_tolerance && subgoal.kind == "reach") {
        const double grid = std::clamp(subgoal.radius, .5, 1.5);
        return {int(std::llround(state.at.x / grid)), int(std::llround(state.at.y)),
                int(std::llround(state.at.z / grid)), int(std::llround(state.velocity.x * 8.)),
                int(std::llround(state.velocity.z * 8.))};
    }
    return SubgoalBucket{
        static_cast<int>(std::llround(state.at.x / 1.5)),
        static_cast<int>(std::llround(state.at.y / 2.0)),
        static_cast<int>(std::llround(state.at.z / 1.5)),
        bx,
        bz,
    };
}

double subgoal_heuristic(
    const SemanticSubgoal& subgoal,
    const btk::runtime::State& state) {
    if (subgoal.kind == "push_box" && subgoal.box_name.has_value() && !subgoal.box_name->empty()) {
        const auto bpos = btk::runtime::box_position(state, *subgoal.box_name, subgoal.body_id);
        if (!bpos.has_value()) return 1e6;
        const double box_dist = btk::core::v_dist(*bpos, subgoal.target);
        const btk::core::Vec3d ref = subgoal.stand_target.value_or(*bpos);
        const double ball_dist = btk::core::v_dist(state.at, ref);
        return box_dist * 3.0 + ball_dist * 0.5;
    }
    return btk::core::v_dist(state.at, subgoal.target);
}

TerrainPlanner::TerrainPlanner(
    std::function<std::vector<btk::extract::SceneObject>()> load_scene,
    std::function<Terrain()> load_terrain)
    : load_scene_(std::move(load_scene)), load_terrain_(std::move(load_terrain)) {}

std::optional<std::string> TerrainPlanner::plan_steer_command(
    btk::core::Vec3d start_pos,
    btk::core::Vec3d target_pos,
    int max_step_frames) {
    if (max_step_frames < 30) return std::nullopt;
    if (!loaded_) {
        loaded_ = true;
        try {
            if (load_terrain_) {
                terrain_ = load_terrain_();
            } else if (load_scene_) {
                auto objs = load_scene_();
                terrain_ = build_ground(objs);
            }
            if (terrain_.has_value() && !terrain_->layers.empty()) {
                clearance_ = terrain_clearance(*terrain_);
            }
        } catch (...) {
            terrain_.reset();
            clearance_.reset();
        }
    }
    if (!terrain_.has_value() || !clearance_.has_value() || terrain_->layers.empty()) {
        return std::nullopt;
    }
    const auto s_node = terrain_nearest(*terrain_, start_pos, 6);
    const auto g_node = terrain_nearest(*terrain_, target_pos, 6);
    if (!s_node.has_value() || !g_node.has_value() || *s_node == *g_node) {
        return std::nullopt;
    }
    const auto raw_path = terrain_find_path(*terrain_, *clearance_, *s_node, *g_node);
    if (!raw_path.has_value() || raw_path->size() < 2) return std::nullopt;
    auto pts = simplify_steer(*raw_path);
    if (pts.empty()) return std::nullopt;
    SteerPoint end_sp;
    end_sp.x = target_pos.x;
    end_sp.z = target_pos.z;
    pts.back() = end_sp;
    const double plen = steer_path_length(pts);
    const int frames = std::min(
        btk::runtime::kMostFrames,
        std::min(max_step_frames, std::max(240, static_cast<int>(plen * 20.0))));
    if (frames < 30) return std::nullopt;
    return "steer " + std::to_string(frames) + " 0 " + format_steer_points(pts);
}

std::optional<std::vector<std::string>> push_box_macro_commands(
    const SemanticSubgoal& subgoal,
    const btk::runtime::State& start_state,
    int max_step_frames) {
    if (subgoal.kind != "push_box" || !subgoal.box_name.has_value() ||
        subgoal.box_name->empty() || max_step_frames < 90) {
        return std::nullopt;
    }
    const auto bpos = btk::runtime::box_position(start_state, *subgoal.box_name, subgoal.body_id);
    if (!bpos.has_value()) return std::nullopt;
    const double dx = subgoal.target.x - bpos->x;
    const double dz = subgoal.target.z - bpos->z;
    const double dist = std::hypot(dx, dz);
    if (dist < 0.25) return std::nullopt;
    const double ux = dx / dist;
    const double uz = dz / dist;
    btk::core::Vec3d stand{bpos->x - ux * 3.8, bpos->y, bpos->z - uz * 3.8};
    if (subgoal.stand_target.has_value()) {
        const double sdx = bpos->x - subgoal.stand_target->x;
        const double sdz = bpos->z - subgoal.stand_target->z;
        if (sdx * ux + sdz * uz > 1.5) {
            stand = *subgoal.stand_target;
        }
    }
    const int align_frames = std::min(
        btk::runtime::kMostFrames,
        std::min(max_step_frames / 2, std::max(120, static_cast<int>(dist_xz(start_state.at, stand) * 20.0))));
    const int push_frames = std::min(
        btk::runtime::kMostFrames,
        std::min(max_step_frames - align_frames, std::max(90, static_cast<int>((dist + 4.5) * 24.0))));
    if (align_frames < 30 || push_frames < 40) return std::nullopt;
    SteerPoint push_pt;
    push_pt.x = subgoal.target.x + ux * 1.0;
    push_pt.z = subgoal.target.z + uz * 1.0;
    push_pt.push = std::min(90, push_frames);
    return std::vector<std::string>{
        "steer " + std::to_string(align_frames) + " 0 " + fmt3(stand.x) + "," + fmt3(stand.z),
        "steer " + std::to_string(push_frames) + " 0 " + push_pt.format(),
    };
}

std::vector<GoalExpandResult> expand_goal_batch(
    const std::vector<GoalExpandItem>& work_items,
    int workers) {
    if (work_items.empty()) return {};
    auto pool = work_items[0].parent->pool();
    if (workers > 1 && pool->workers() > 1) {
        std::vector<std::shared_ptr<PoolSim>> children;
        std::vector<std::vector<std::string>> cmd_lists;
        std::vector<std::pair<std::shared_ptr<PoolSim>, std::string>> pairs;
        children.reserve(work_items.size());
        cmd_lists.reserve(work_items.size());
        pairs.reserve(work_items.size());
        try {
            for (const auto& item : work_items) {
                auto child = item.parent->fork();
                children.push_back(child);
                auto cmds = item.parent_cmds;
                cmds.push_back(item.cmd);
                cmd_lists.push_back(std::move(cmds));
                pairs.emplace_back(child, item.cmd);
            }
            pool->submit_sims(pairs);
            std::vector<std::shared_ptr<PoolSim>> pending;
            for (const auto& c : children) {
                if (c->has_job()) pending.push_back(c);
            }
            std::optional<std::string> first_error;
            while (!pending.empty()) {
                auto done = pool->wait_sims(pending);
                std::unordered_set<const PoolSim*> done_ptrs;
                for (const auto& r : done) {
                    done_ptrs.insert(r.sim.get());
                    if (r.error.has_value() && !first_error.has_value()) {
                        first_error = r.error;
                    }
                }
                std::vector<std::shared_ptr<PoolSim>> next_pending;
                for (const auto& c : pending) {
                    if (!done_ptrs.contains(c.get())) next_pending.push_back(c);
                }
                pending = std::move(next_pending);
            }
            if (first_error.has_value()) {
                throw std::runtime_error("checkpoint pool worker failed: " + *first_error);
            }
            std::vector<GoalExpandResult> out;
            out.reserve(children.size());
            for (std::size_t i = 0; i < children.size(); ++i) {
                auto st = children[i]->receive();
                out.push_back(GoalExpandResult{
                    std::move(children[i]),
                    std::move(st),
                    std::move(cmd_lists[i]),
                });
            }
            return out;
        } catch (...) {
            pool->close_many(children);
            throw;
        }
    }

    std::vector<GoalExpandResult> out;
    std::vector<std::shared_ptr<PoolSim>> allocated;
    out.reserve(work_items.size());
    try {
        for (const auto& item : work_items) {
            auto child = item.parent->fork();
            allocated.push_back(child);
            auto st = child->run(item.cmd);
            auto cmds = item.parent_cmds;
            cmds.push_back(item.cmd);
            out.push_back(GoalExpandResult{std::move(child), std::move(st), std::move(cmds)});
        }
        return out;
    } catch (...) {
        close_branches(allocated);
        throw;
    }
}

SearchGoalResult search_goal(
    std::shared_ptr<PoolSim> start_sim,
    const SemanticSubgoal& subgoal,
    int workers,
    int node_budget,
    int max_frames,
    int step_frames,
    TerrainPlanner* terrain_planner,
    int beam_width) {
    const btk::runtime::State start_state = start_sim->state();
    const int base_cp = start_state.checkpoints;
    if (start_state.frame > max_frames) {
        return SearchGoalResult{
            nullptr, start_state, {}, 0, subgoal_heuristic(subgoal, start_state)};
    }
    if (subgoal_satisfied(subgoal, start_state, base_cp)) {
        return SearchGoalResult{start_sim, start_state, {}, 0, 0.0};
    }

    start_sim->rebase();
    double best_dist = subgoal_heuristic(subgoal, start_state);
    btk::runtime::State best_state = start_state;
    int nodes_used = 0;
    std::vector<std::shared_ptr<PoolSim>> owned;

    auto cleanup = [&](const std::shared_ptr<PoolSim>& keep) {
        std::vector<std::shared_ptr<PoolSim>> to_close;
        for (const auto& s : owned) {
            if (s != keep && s != start_sim) to_close.push_back(s);
        }
        owned.clear();
        close_branches(to_close);
    };

    auto remove_owned = [&](const std::shared_ptr<PoolSim>& target) {
        auto it = std::find(owned.begin(), owned.end(), target);
        if (it != owned.end()) owned.erase(it);
    };

    auto try_macro_seq = [&](const std::vector<std::string>& cmds)
        -> std::tuple<std::shared_ptr<PoolSim>, std::optional<btk::runtime::State>, double> {
        if (cmds.empty() || nodes_used >= node_budget) {
            return {nullptr, std::nullopt, best_dist};
        }
        auto child = start_sim->fork();
        btk::runtime::State st = start_state;
        try {
            for (const auto& c : cmds) {
                st = child->run(c);
                if (st.deaths > 0) break;
            }
        } catch (...) {
            child->close();
            throw;
        }
        ++nodes_used;
        const double d = subgoal_heuristic(subgoal, st);
        if (st.deaths > 0) {
            child->close();
            return {nullptr, st, d};
        }
        if (d < best_dist) {
            best_dist = d;
            best_state = st;
        }
        owned.push_back(child);
        return {child, st, d};
    };

    struct HeapEntry {
        double score = 0.0;
        int seq = 0;
        std::shared_ptr<PoolSim> sim;
        btk::runtime::State state;
        std::vector<std::string> cmds;
        bool operator>(const HeapEntry& o) const noexcept {
            if (score != o.score) return score > o.score;
            return seq > o.seq;
        }
    };

    try {
        std::priority_queue<HeapEntry, std::vector<HeapEntry>, std::greater<HeapEntry>> heap;
        int seq = 1;
        heap.push(HeapEntry{round4(best_dist), 0, start_sim, start_state, {}});
        const int rem_frames = std::max(0, max_frames - start_state.frame);

        // 1. Macro-actions
        if ((subgoal.kind == "reach" || subgoal.kind == "checkpoint" || subgoal.kind == "finish") &&
            rem_frames >= 30) {
            const int steer_frames = std::min(
                btk::runtime::kMostFrames,
                std::min(rem_frames, std::max(240, static_cast<int>(btk::core::v_dist(start_state.at, subgoal.target) * 18.0))));
            if (steer_frames >= 30 && nodes_used < node_budget) {
                const std::string steer_cmd =
                    "steer " + std::to_string(steer_frames) + " 0 " +
                    fmt3(subgoal.target.x) + "," + fmt3(subgoal.target.z);
                auto [child, st, d] = try_macro_seq({steer_cmd});
                if (child && st.has_value()) {
                    if (subgoal_satisfied(subgoal, *st, base_cp)) {
                        cleanup(child);
                        return SearchGoalResult{child, *st, {steer_cmd}, nodes_used, 0.0};
                    }
                    if (d < subgoal_heuristic(subgoal, start_state) - 1.0) {
                        heap.push(HeapEntry{round4(d), seq++, child, *st, {steer_cmd}});
                    }
                }
            }
            if (subgoal.height_tolerance && subgoal.kind == "reach" && rem_frames > 180) {
                // Let a contact settle or preload a lateral push before approaching
                // the next port. Spatial deduplication otherwise drops waiting states.
                for (int mask : {0, 1, 2, 4, 8}) {
                    if (nodes_used >= node_budget) break;
                    std::vector<std::string> commands{
                        "step 90 " + std::to_string(mask),
                        "steer " + std::to_string(std::min(steer_frames, rem_frames - 90)) +
                            " 0 " + fmt3(subgoal.target.x) + "," + fmt3(subgoal.target.z)};
                    auto [child, st, d] = try_macro_seq(commands);
                    if (!child || !st) continue;
                    if (subgoal_satisfied(subgoal, *st, base_cp)) {
                        cleanup(child);
                        return SearchGoalResult{child, *st, commands, nodes_used, 0.0};
                    }
                    if (d < subgoal_heuristic(subgoal, start_state) - 1.0)
                        heap.push(HeapEntry{round4(d), seq++, child, *st, commands});
                }
            }
            if (terrain_planner && nodes_used < node_budget) {
                const auto t_cmd = terrain_planner->plan_steer_command(
                    start_state.at, subgoal.target, rem_frames);
                if (t_cmd.has_value()) {
                    auto [child, st, d] = try_macro_seq({*t_cmd});
                    if (child && st.has_value()) {
                        if (subgoal_satisfied(subgoal, *st, base_cp)) {
                            cleanup(child);
                            return SearchGoalResult{child, *st, {*t_cmd}, nodes_used, 0.0};
                        }
                        if (d < subgoal_heuristic(subgoal, start_state) - 1.0) {
                            heap.push(HeapEntry{round4(d), seq++, child, *st, {*t_cmd}});
                        }
                    }
                }
            }
        } else if (subgoal.kind == "push_box" && rem_frames >= 90 && nodes_used < node_budget) {
            const auto push_cmds = push_box_macro_commands(subgoal, start_state, rem_frames);
            if (push_cmds.has_value()) {
                auto [child, st, d] = try_macro_seq(*push_cmds);
                if (child && st.has_value()) {
                    if (subgoal_satisfied(subgoal, *st, base_cp)) {
                        cleanup(child);
                        return SearchGoalResult{child, *st, *push_cmds, nodes_used, 0.0};
                    }
                    if (d < subgoal_heuristic(subgoal, start_state) - 0.5) {
                        heap.push(HeapEntry{round4(d), seq++, child, *st, *push_cmds});
                    }
                }
            }
        }

        // 2. Best-first beam search over discrete player key bursts
        std::set<SubgoalBucket> visited;
        while (!heap.empty() && nodes_used < node_budget) {
            struct ParentEntry {
                std::shared_ptr<PoolSim> sim;
                btk::runtime::State state;
                std::vector<std::string> cmds;
            };
            std::vector<ParentEntry> parents;
            const int pop_limit = std::max(1, beam_width);
            while (!heap.empty() && static_cast<int>(parents.size()) < pop_limit) {
                auto top = heap.top();
                heap.pop();
                if (top.state.frame + step_frames > max_frames) {
                    if (top.sim != start_sim) {
                        remove_owned(top.sim);
                        top.sim->close();
                    }
                    continue;
                }
                const auto bkt = subgoal_state_bucket(subgoal, top.state);
                if (visited.contains(bkt)) {
                    if (top.sim != start_sim) {
                        remove_owned(top.sim);
                        top.sim->close();
                    }
                    continue;
                }
                visited.insert(bkt);
                parents.push_back(ParentEntry{std::move(top.sim), std::move(top.state), std::move(top.cmds)});
            }
            if (parents.empty()) break;

            std::vector<GoalExpandItem> work_items;
            const int clamped_step = std::min(step_frames, btk::runtime::kMostFrames);
            for (const auto& p : parents) {
                for (int k : kActionKeys) {
                    if (nodes_used + static_cast<int>(work_items.size()) >= node_budget) break;
                    work_items.push_back(GoalExpandItem{
                        p.sim,
                        "step " + std::to_string(clamped_step) + " " + std::to_string(k),
                        p.cmds,
                    });
                }
                if (nodes_used + static_cast<int>(work_items.size()) >= node_budget) break;
            }
            if (work_items.empty()) break;

            auto results = expand_goal_batch(work_items, workers);
            nodes_used += static_cast<int>(results.size());
            for (const auto& r : results) owned.push_back(r.sim);

            std::vector<std::shared_ptr<PoolSim>> expanded_parents;
            for (const auto& p : parents) {
                if (p.sim != start_sim) {
                    remove_owned(p.sim);
                    expanded_parents.push_back(p.sim);
                }
            }
            close_branches(expanded_parents);

            std::vector<std::shared_ptr<PoolSim>> dead_children;
            for (auto& r : results) {
                if (r.state.deaths > 0) {
                    dead_children.push_back(r.sim);
                    continue;
                }
                const double d = subgoal_heuristic(subgoal, r.state);
                if (d < best_dist) {
                    best_dist = d;
                    best_state = r.state;
                }
                if (subgoal_satisfied(subgoal, r.state, base_cp)) {
                    cleanup(r.sim);
                    return SearchGoalResult{r.sim, std::move(r.state), std::move(r.cmds), nodes_used, 0.0};
                }
                if (r.state.frame + step_frames > max_frames ||
                    visited.contains(subgoal_state_bucket(subgoal, r.state))) {
                    dead_children.push_back(r.sim);
                    continue;
                }
                const double score = d + 0.002 * static_cast<double>(r.state.frame);
                heap.push(HeapEntry{round4(score), seq++, std::move(r.sim), std::move(r.state), std::move(r.cmds)});
            }
            if (!dead_children.empty()) {
                for (const auto& c : dead_children) remove_owned(c);
                close_branches(dead_children);
            }
        }

        cleanup(nullptr);
        return SearchGoalResult{nullptr, best_state, {}, nodes_used, best_dist};
    } catch (...) {
        cleanup(nullptr);
        throw;
    }
}

} // namespace btk::autoplay
