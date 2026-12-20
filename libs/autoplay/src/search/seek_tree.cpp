#include "seek_detail.hpp"

#include <algorithm>
#include <cmath>

namespace btk::autoplay {
namespace {

using seek_detail::close_sims_vec;
using seek_detail::fmt_0f;

inline double dist_sq(btk::core::Vec3d a, btk::core::Vec3d b) noexcept {
    const double dx = a.x - b.x, dy = a.y - b.y, dz = a.z - b.z;
    return dx * dx + dy * dy + dz * dz;
}

} // namespace

// ---------------------------------------------------------------------------
// Tree & PoolSim lifecycle
// ---------------------------------------------------------------------------

std::shared_ptr<PoolSim> Seeker::sim_of(SeekNode* node) {
    if (!node->sim) {
        auto sim = sim_of(node->parent)->fork();
        if (node->commands.size() > 1) {
            sim->run_many(node->commands);
        } else if (node->commands.size() == 1) {
            sim->run(node->commands[0]);
        }
        // Replaying a descendant can pass through a displaced ancestor.
        // Only the current owner of a state key participates in cache eviction.
        const auto owner = nodes_.find(node->key);
        if (owner == nodes_.end() || owner->second != node) return sim;
        node->sim = std::move(sim);
    }
    return node->sim;
}

void Seeker::let_go() {
    std::unordered_set<SeekNode*> protected_set(arrivals_.begin(), arrivals_.end());
    std::vector<SeekNode*> live;
    for (const auto& [_, n] : nodes_) {
        if (n->sim && n != root_ && n != best_ && !protected_set.count(n)) {
            live.push_back(n);
        }
    }
    if (static_cast<int>(live.size()) <= kMaxLiveSims) return;
    std::sort(live.begin(), live.end(), [&](const SeekNode* a, const SeekNode* b) {
        return worth(a) < worth(b);
    });
    std::unordered_set<SeekNode*> anchors;
    const std::size_t half = std::min<std::size_t>(live.size(), kMaxLiveSims / 2);
    for (std::size_t i = 0; i < half; ++i) {
        SeekNode* cur = live[i]->parent;
        while (cur && cur != root_) {
            if (cur->depth % kAnchorEvery == 0 && cur->sim) anchors.insert(cur);
            cur = cur->parent;
        }
    }
    const std::size_t excess = live.size() - static_cast<std::size_t>((kMaxLiveSims * 3) / 4);
    std::vector<SeekNode*> evict;
    evict.reserve(live.size());
    for (auto it = live.rbegin(); it != live.rend(); ++it) {
        if (!anchors.count(*it)) evict.push_back(*it);
    }
    if (evict.size() < excess) {
        for (auto it = live.rbegin(); it != live.rend(); ++it) {
            if (anchors.count(*it)) evict.push_back(*it);
        }
    }
    std::vector<std::shared_ptr<PoolSim>> closing;
    closing.reserve(excess);
    for (std::size_t i = 0; i < excess && i < evict.size(); ++i) {
        closing.push_back(std::move(evict[i]->sim));
    }
    close_sims_vec(closing, false);
}

std::vector<SeekNode*> Seeker::take(int limit) {
    if (limit < 0) limit = turn_;
    std::vector<SeekNode*> taken;
    std::unordered_set<SeekNode*> taken_set;
    while (!queue_.empty() && static_cast<int>(taken.size()) < limit) {
        const auto item = queue_.top();
        queue_.pop();
        SeekNode* node = item.node;
        if (!node->held || node->spent || taken_set.count(node)) continue;
        if ((racing_ || score_floor_) && hopeless(node)) continue;
        fit_guide(node);
        if (node->version != node->guide->version()) ask(node);
        if (worth(node) > item.worth + 1e-6) {
            push_node(node);
            continue;
        }
        taken.push_back(node);
        taken_set.insert(node);
    }
    return taken;
}

bool Seeker::stirring(
    const btk::runtime::State& before,
    const btk::runtime::State& after,
    const std::set<int>* restless_override) {
    if (parts_.empty()) return false;
    const auto nb_b = before.non_ball_bodies_key();
    const auto nb_a = after.non_ball_bodies_key();
    if (nb_b.has_value() && nb_a.has_value() && *nb_b == *nb_a) return false;
    const auto& skip = restless_override ? *restless_override : restless_;
    if (!stir_parts_ready_) {
        stir_parts_.clear();
        for (const auto& [body, part] : parts_) {
            const auto pk = part_kind(part.name);
            if (pk != "P_Modul_29_Platte") {
                stir_parts_.emplace_back(body, pk == "P_Modul_30_Wippe");
            }
        }
        stir_parts_ready_ = true;
    }
    const auto& bb = before.bodies();
    const auto& ab = after.bodies();
    if (!bb.has_value() || !ab.has_value()) return false;
    const std::map<int, btk::runtime::BodyAxes>* bt_ptr = nullptr;
    const std::map<int, btk::runtime::BodyAxes>* at_ptr = nullptr;
    bool turns_loaded = false;

    const double far_sq = 120.0 * 120.0;
    const double wippe_sq = 12.0 * 12.0;
    const double stir_pos_sq = kStirPos * kStirPos;
    for (const auto& [body, is_wippe] : stir_parts_) {
        if (skip.count(body)) continue;
        auto ia = bb->find(body);
        auto ib = ab->find(body);
        if (ia == bb->end() || ib == ab->end()) continue;
        const auto& pa = ia->second.position;
        const auto& pb = ib->second.position;
        const double da_sq = dist_sq(after.at, pb);
        if (da_sq > far_sq && dist_sq(before.at, pa) > far_sq) continue;
        if (is_wippe && da_sq < wippe_sq) continue;
        if (dist_sq(pa, pb) > stir_pos_sq) return true;
        if (!turns_loaded) {
            turns_loaded = true;
            if (const auto& t = before.turns(); t.has_value()) bt_ptr = &(*t);
            if (const auto& t = after.turns(); t.has_value()) at_ptr = &(*t);
        }
        if (bt_ptr && at_ptr) {
            auto ta = bt_ptr->find(body);
            auto tb = at_ptr->find(body);
            if (ta != bt_ptr->end() && tb != at_ptr->end()) {
                for (int k = 0; k < 9; ++k) {
                    if (std::abs(ta->second[k] - tb->second[k]) > kStirTurn) return true;
                }
            }
        }
    }
    return false;
}

void Seeker::by_itself(SeekNode* parent, SeekNode* node) {
    // Elements in node->key.moved not in parent->key.moved
    const auto& pm = parent->key.moved.entries;
    for (const auto& me : node->key.moved.entries) {
        if (std::binary_search(pm.begin(), pm.end(), me)) continue;
        auto bit = began_.find(me.body);
        if (bit == began_.end()) continue;
        const double far = std::min(
            btk::core::v_dist(bit->second.position, parent->state.at),
            btk::core::v_dist(bit->second.position, node->state.at));
        if (me.tag != MovedEntry::Tag::Gone && far > 120.0 &&
            !switches_.count(me.body) && !pushers_.count(me.body)) {
            restless_.insert(me.body);
        } else if (far > kPushNear) {
            auto& seen = wandered_[me.body];
            seen.insert(me);
            if (static_cast<int>(seen.size()) > kWanders) {
                restless_.insert(me.body);
            }
        }
    }
}

bool Seeker::arrived(const btk::runtime::State& state, const RewardMask* collected) const {
    if (target_) {
        const auto hit = collected ? collected->hit : rewards_.mask(state).hit;
        return (hit & target_) != 0;
    }
    if (objective_ && objective_reached(*objective_, state)) return true;
    return (state.finished || state.checkpoints > root_->state.checkpoints) &&
           (objective_ || base_->ball_allowed_at_goal(state.ball));
}

SeekNode* Seeker::end_attempt(
    TryRec& attempt, std::vector<std::shared_ptr<PoolSim>>* discard) {
    const auto& state = attempt.sim->state();
    SeekNode* parent = attempt.parent;
    frames += state.frame - parent->state.frame;
    const auto& was = parent->state;
    guide_ = parent->guide;

    if (racing_) return end_race(attempt, discard);

    auto drop_sim = [&](std::shared_ptr<PoolSim>& sim) {
        if (!sim) return;
        if (discard) discard->push_back(std::move(sim));
        else { sim->close(); sim.reset(); }
    };
    auto learn = [&](double failed, bool got_on, const char* outcome,
                     const std::optional<btk::core::Vec3d>& ended = std::nullopt) {
        parent->came[outcome] += 1;
        if (attempt.way > 0.0) {
            guide_->learn(was.at, was.ball, attempt.way + kTailCells, ended.value_or(state.at), failed);
        }
        if (!attempt.family.empty()) {
            guide_->book_mut().record_option(was.ball, attempt.ahead_key, attempt.family, got_on);
        }
    };

    // A missed target cannot be reached after the active sector is unloaded.
    if (target_ && (state.finished || state.checkpoints != root_->state.checkpoints)) {
        drop_sim(attempt.sim);
        return nullptr;
    }
    if (state.deaths > root_->state.deaths) {
        learn(kDeathBlame, false, "lost", state.grounded.value_or(state.at));
        drop_sim(attempt.sim);
        return nullptr;
    }

    SeekNode* node = make_node(parent, attempt.label, attempt.commands, state, attempt.sim);
    by_itself(parent, node);
    node->done = arrived(state, &node->key.collected);

    if (objective_.has_value() && std::holds_alternative<LowerStack>(*objective_) &&
        !node->done && state.bodies().has_value()) {
        const auto& ls = std::get<LowerStack>(*objective_);
        if (stack_crate_id_ == -2) {
            stack_crate_id_ = -1;
            if (const auto& rb = root_->state.bodies(); rb.has_value()) {
                for (const auto& [b, bs] : *rb) {
                    if (bs.name.starts_with("P_Modul_34_Kiste") &&
                        std::hypot(bs.position.x - ls.crate.x, bs.position.z - ls.crate.z) < 2.5 &&
                        std::abs(bs.position.y - ls.crate.y) < 3.0) {
                        stack_crate_id_ = b;
                        break;
                    }
                }
            }
        }
        if (stack_crate_id_ >= 0) {
            const auto& bodies = *state.bodies();
            auto cit = bodies.find(stack_crate_id_);
            auto sit = bodies.find(ls.stone);
            const bool crate_cleared = (cit == bodies.end()) ||
                std::hypot(cit->second.position.x - ls.crate.x, cit->second.position.z - ls.crate.z) >= 6.0;
            if (crate_cleared && sit != bodies.end() && ls.start.y - sit->second.position.y < 2.0) {
                ++wedged_count_;
                wedged_parents_.insert(parent->key);
            }
        }
    }

    if (!objective_.has_value() && !node->done && state.checkpoints > root_->state.checkpoints) {
        learn(kStallBlame, false, "wrong ball");
        node->sim.reset();
        drop_sim(attempt.sim);
        return nullptr;
    }

    auto hit = nodes_.find(node->key);
    SeekNode* holder = (hit != nodes_.end()) ? hit->second : nullptr;
    bool keeps = false;
    if (holder == nullptr) {
        keeps = false;
    } else if (holder->done != node->done) {
        keeps = holder->done;
    } else if (mode_ == TasMode::hr && require_energy(state).score() != require_energy(holder->state).score()) {
        keeps = better_run(mode_, holder->state, state);
    } else if (node->key.is_fast_slot() && holder != root_ &&
               node->aligned > holder->aligned + kSpeedBetter &&
               state.frame <= holder->state.frame + kFastFrameMargin) {
        keeps = false;
    } else {
        keeps = holder->state.frame <= state.frame + (node->done ? 0 : kBetterFrames);
    }

    if (keeps || holder == root_) {
        const bool stalled = (node->key == parent->key);
        learn(stalled ? kStallBlame : 0.0, !stalled, stalled ? "stayed" : "no sooner");
        node->sim.reset();
        drop_sim(attempt.sim);
        return nullptr;
    }

    learn(0.0, true, "new");
    if (holder != nullptr) {
        holder->held = false;
        if (holder->sim && holder != root_) {
            drop_sim(holder->sim);
        }
    }
    nodes_[node->key] = node;
    return node;
}

bool Seeker::hopeless(SeekNode* node) {
    // The fastest arrival cannot bound future pickup rewards or paused time.
    if (mode_ == TasMode::hr) {
        if (goal_pool_ != 1 || objective_) return false;
        auto floor = score_floor_;
        if (racing_ && best_ && !target_) floor = require_energy(best_->state).score();
        if (!floor) return false;
        const auto bound = rewards_.upper(node->state, root_->state.checkpoints + 1, node->key.collected);
        if (!bound || *bound >= *floor) return false;
        ++pruned_;
        return true;
    }
    if (mode_ == TasMode::sr)
        return goal_pool_ == 1 && require_energy(node->state).elapsed_ms >= require_energy(best_->state).elapsed_ms;
    Guide& g = node->guide ? *node->guide : *guide_;
    const double dist = g.min_distance(node->state.at);
    const double least = dist / kRaceFastest;
    const double slack = (goal_pool_ > 1 && dist < kExitBbDist) ? static_cast<double>(kExitBbMargin) : 0.0;
    return static_cast<double>(node->state.frame) + least >= static_cast<double>(best_->state.frame) + slack;
}

bool Seeker::race_beats(const SeekNode* node, const SeekNode* holder) const {
    if (mode_ == TasMode::hr && require_energy(node->state).score() != require_energy(holder->state).score())
        return better_run(mode_, node->state, holder->state);
    const int f_new = node->state.frame, f_old = holder->state.frame;
    if (f_new < f_old - kRaceFrameDominate) return true;
    if (f_new < f_old - kRaceBetter && node->aligned >= holder->aligned - kRaceSpeedBetter) return true;
    if (f_new <= f_old && node->aligned >= holder->aligned + kRaceSpeedBetter) return true;
    return false;
}

void Seeker::record_arrival(SeekNode* node, std::vector<std::shared_ptr<PoolSim>>* discard) {
    auto drop_sim = [&](std::shared_ptr<PoolSim>& sim) {
        if (!sim) return;
        if (discard) discard->push_back(std::move(sim));
        else { sim->close(); sim.reset(); }
    };
    if (mode_ != TasMode::frames) {
        if (std::find(arrivals_.begin(), arrivals_.end(), node) == arrivals_.end()) arrivals_.push_back(node);
        std::stable_sort(arrivals_.begin(), arrivals_.end(), [this](auto* a, auto* b) {
            return better_run(mode_, a->state, b->state);
        });
        if (arrivals_.size() > static_cast<std::size_t>(goal_pool_)) {
            auto* last = arrivals_.back();
            arrivals_.pop_back();
            if (last != best_) drop_sim(last->sim);
        }
        return;
    }
    const int limit = best_->state.frame + kExitFrameMargin;
    const std::size_t cap = static_cast<std::size_t>(std::max(goal_pool_ * 2, 6));
    std::vector<SeekNode*> kept;
    for (SeekNode* prev : arrivals_) {
        if (prev == best_ || prev->state.frame <= limit) {
            kept.push_back(prev);
        } else if (prev->sim) {
            auto it = nodes_.find(prev->key);
            if (it == nodes_.end() || it->second != prev) drop_sim(prev->sim);
        }
    }
    if (node != best_ && node->state.frame > limit) {
        drop_sim(node->sim);
        arrivals_ = std::move(kept);
        return;
    }
    if (std::find(kept.begin(), kept.end(), node) == kept.end()) kept.push_back(node);
    if (kept.size() <= cap) {
        arrivals_ = std::move(kept);
        return;
    }

    std::vector<SeekNode*> selected;
    std::unordered_set<SeekNode*> seen;
    if (std::find(kept.begin(), kept.end(), best_) != kept.end()) {
        selected.push_back(best_);
        seen.insert(best_);
    }
    auto by_frame = kept;
    std::sort(by_frame.begin(), by_frame.end(), [](const SeekNode* a, const SeekNode* b) {
        if (a->state.frame != b->state.frame) return a->state.frame < b->state.frame;
        return a->state.speed() > b->state.speed();
    });
    std::set<std::string> seen_balls;
    for (const SeekNode* n : selected) seen_balls.insert(n->state.ball);
    for (SeekNode* cand : by_frame) {
        if (selected.size() >= cap) break;
        if (!seen.count(cand) && !seen_balls.count(cand->state.ball)) {
            selected.push_back(cand);
            seen.insert(cand);
            seen_balls.insert(cand->state.ball);
        }
    }
    auto by_speed = kept;
    std::sort(by_speed.begin(), by_speed.end(), [](const SeekNode* a, const SeekNode* b) {
        if (a->state.speed() != b->state.speed()) return a->state.speed() > b->state.speed();
        return a->state.frame < b->state.frame;
    });
    for (SeekNode* cand : by_speed) {
        if (selected.size() >= cap) break;
        if (seen.count(cand)) continue;
        bool too_close = false;
        for (const SeekNode* other : selected) {
            if (other->state.ball == cand->state.ball &&
                std::abs(other->state.frame - cand->state.frame) <= 4 &&
                btk::core::v_dist(other->state.at, cand->state.at) < 1.2 &&
                btk::core::v_dist(other->state.velocity, cand->state.velocity) < 0.08) {
                too_close = true;
                break;
            }
        }
        if (!too_close) {
            selected.push_back(cand);
            seen.insert(cand);
        }
    }
    for (SeekNode* cand : by_frame) {
        if (selected.size() >= cap) break;
        if (!seen.count(cand)) { selected.push_back(cand); seen.insert(cand); }
    }
    for (SeekNode* cand : kept) {
        if (!seen.count(cand) && cand->sim) {
            auto it = nodes_.find(cand->key);
            if (it == nodes_.end() || it->second != cand) drop_sim(cand->sim);
        }
    }
    arrivals_ = std::move(selected);
}

std::vector<SeekNode*> Seeker::select_exits(
    int count, const std::optional<std::pair<double, double>>& next_dir) const {
    std::vector<SeekNode*> pool;
    for (SeekNode* n : arrivals_) if (n->sim) pool.push_back(n);
    if (best_ && best_->sim && std::find(pool.begin(), pool.end(), best_) == pool.end()) {
        pool.insert(pool.begin(), best_);
    }
    if (pool.empty() || count <= 0) return {};
    if (mode_ != TasMode::frames) {
        std::stable_sort(pool.begin(), pool.end(), [this](auto* a, auto* b) {
            return better_run(mode_, a->state, b->state);
        });
        if (pool.size() > static_cast<std::size_t>(count)) pool.resize(count);
        return pool;
    }
    if (count == 1) {
        return {*std::min_element(pool.begin(), pool.end(), [](const SeekNode* a, const SeekNode* b) {
            return a->state.frame < b->state.frame;
        })};
    }
    auto exit_proj = [&](const SeekNode* n) {
        if (!next_dir.has_value()) return n->state.speed();
        return n->state.velocity.x * next_dir->first + n->state.velocity.z * next_dir->second;
    };
    auto ord_frame = pool;
    std::sort(ord_frame.begin(), ord_frame.end(), [&](const SeekNode* a, const SeekNode* b) {
        if (a->state.frame != b->state.frame) return a->state.frame < b->state.frame;
        return exit_proj(a) > exit_proj(b);
    });
    std::vector<SeekNode*> chosen{ord_frame[0]};
    std::unordered_set<SeekNode*> seen{ord_frame[0]};
    std::set<std::string> seen_balls{ord_frame[0]->state.ball};
    for (std::size_t i = 1; i < ord_frame.size() && static_cast<int>(chosen.size()) < count; ++i) {
        if (!seen_balls.count(ord_frame[i]->state.ball)) {
            chosen.push_back(ord_frame[i]);
            seen.insert(ord_frame[i]);
            seen_balls.insert(ord_frame[i]->state.ball);
        }
    }
    auto ord_vel = pool;
    std::sort(ord_vel.begin(), ord_vel.end(), [&](const SeekNode* a, const SeekNode* b) {
        const double pa = exit_proj(a), pb = exit_proj(b);
        if (pa != pb) return pa > pb;
        return a->state.frame < b->state.frame;
    });
    for (SeekNode* cand : ord_vel) {
        if (static_cast<int>(chosen.size()) >= count) break;
        if (seen.count(cand)) continue;
        const double cproj = exit_proj(cand);
        bool dominated = false, distinct = true;
        for (const SeekNode* other : chosen) {
            if (other->state.ball == cand->state.ball && other->state.frame <= cand->state.frame &&
                exit_proj(other) >= cproj - 0.08) {
                dominated = true;
                break;
            }
            if (other->state.ball == cand->state.ball && std::abs(cproj - exit_proj(other)) < 0.08) {
                distinct = false;
            }
        }
        if (!dominated && distinct) {
            chosen.push_back(cand);
            seen.insert(cand);
        }
    }
    return chosen;
}

SeekNode* Seeker::end_race(
    TryRec& attempt, std::vector<std::shared_ptr<PoolSim>>* discard) {
    const auto& state = attempt.sim->state();
    const auto& was = attempt.parent->state;
    auto drop_sim = [&](std::shared_ptr<PoolSim>& sim) {
        if (!sim) return;
        if (discard) discard->push_back(std::move(sim));
        else { sim->close(); sim.reset(); }
    };
    auto learn = [&](double failed, const std::optional<btk::core::Vec3d>& ended = std::nullopt) {
        if (attempt.way > 0.0) {
            guide_->learn(was.at, was.ball, attempt.way + kTailCells, ended.value_or(state.at), failed);
        }
    };

    if (state.deaths > root_->state.deaths) {
        learn(kDeathBlame, state.grounded.value_or(state.at));
        drop_sim(attempt.sim);
        return nullptr;
    }
    SeekNode* node = make_node(attempt.parent, attempt.label, attempt.commands, state, attempt.sim);
    learn(node->key == attempt.parent->key ? kStallBlame : 0.0);
    if (arrived(state, &node->key.collected)) {
        node->done = true;
        if (goal_pool_ > 1) {
            if (better_run(mode_, state, best_->state)) best_ = node;
            record_arrival(node, discard);
        } else if (better_run(mode_, state, best_->state)) {
            if (best_->sim) {
                auto it = nodes_.find(best_->key);
                if (it == nodes_.end() || it->second != best_) drop_sim(best_->sim);
            }
            best_ = node;
        } else {
            node->sim.reset();
            drop_sim(attempt.sim);
        }
        return nullptr;
    }
    auto hit = nodes_.find(node->key);
    SeekNode* holder = (hit != nodes_.end()) ? hit->second : nullptr;
    if (hopeless(node) || (holder && (holder == root_ || !race_beats(node, holder)))) {
        node->sim.reset();
        drop_sim(attempt.sim);
        return nullptr;
    }
    if (holder != nullptr) {
        holder->held = false;
        drop_sim(holder->sim);
    }
    nodes_[node->key] = node;
    return node;
}

// ---------------------------------------------------------------------------
// Progress, stagnation, doomed detection
// ---------------------------------------------------------------------------

void Seeker::record_crashed(SeekNode* node, int count) {
    if (!racing_) node->came["crashed"] += count;
}

bool Seeker::stack_wedged() const noexcept {
    return wedged_count_ >= 12 && wedged_parents_.size() >= 4;
}

bool Seeker::check_stagnant() {
    if (racing_ || nodes_.empty()) return false;
    const std::size_t cur_nodes = nodes_.size();
    double best_left = std::numeric_limits<double>::infinity();
    for (const auto& [_, n] : nodes_) best_left = std::min(best_left, n->left);

    if (objective_.has_value()) {
        if (tries >= 1800 && tries - stag_tries_ >= 900) {
            if (cur_nodes <= stag_nodes_ + 6 && best_left >= stag_best_left_ - 5.0) {
                stagnant = true;
                return true;
            }
            stag_tries_ = tries;
            stag_nodes_ = cur_nodes;
            stag_best_left_ = std::min(stag_best_left_, best_left);
        } else if (stag_tries_ == 0 && tries >= 900) {
            stag_tries_ = tries;
            stag_nodes_ = cur_nodes;
            stag_best_left_ = best_left;
        }
    }
    if (plateau_tries_ > 0 && !objective_.has_value()) {
        const auto g = base_->goal();
        double best_d = std::numeric_limits<double>::infinity();
        for (const auto& [_, n] : nodes_) best_d = std::min(best_d, btk::core::v_dist(n->state.at, g));
        const int growth = static_cast<int>(cur_nodes) - static_cast<int>(stag_prev_nodes_);
        if (best_d < stag_best_dist_ - 8.0 || best_left < stag_best_left_ - 25.0) {
            if (best_d < stag_best_dist_ - 8.0) stag_best_dist_ = best_d;
            if (best_left < stag_best_left_ - 25.0) stag_best_left_ = best_left;
            stag_dist_tries_ = tries;
            stag_flat_ticks_ = 0;
        } else {
            stag_flat_ticks_ = (growth <= 15) ? (stag_flat_ticks_ + 1) : 0;
            if (tries - stag_dist_tries_ >= plateau_tries_ && best_d > 35.0 && stag_flat_ticks_ >= 2) {
                stagnant = true;
                return true;
            }
        }
        stag_prev_nodes_ = cur_nodes;
    }
    return false;
}

int Seeker::log_progress(int next_log) {
    if (tries >= next_log && !nodes_.empty()) {
        SeekNode* best_n = nullptr;
        for (const auto& [_, n] : nodes_) {
            if (!best_n || n->left < best_n->left) best_n = n;
        }
        if (best_n) {
            log_msg(
                "    " + std::to_string(tries) + " tries, " + std::to_string(nodes_.size()) +
                " states, nearest " + fmt_0f(best_n->left) + " left at (" +
                fmt_0f(best_n->state.at.x) + ", " + fmt_0f(best_n->state.at.y) + ", " +
                fmt_0f(best_n->state.at.z) + ") as " + best_n->state.ball);
        }
        check_stagnant();
        return tries + 1000;
    }
    return next_log;
}

std::optional<std::string> Seeker::next_attempt_command(
    TryRec& attempt,
    const btk::runtime::State& state,
    const Guide* guide_override,
    const std::set<int>* restless_override) {
    const bool alive = (state.deaths == root_->state.deaths);
    const bool reached_cp = (state.checkpoints > root_->state.checkpoints || state.finished);
    if (alive && !reached_cp && !attempt.pending.empty()) {
        std::string cmd = std::move(attempt.pending.front());
        attempt.pending.pop_front();
        attempt.commands.push_back(cmd);
        return cmd;
    }
    bool unsettled = state.ball.empty() || becoming(state) != state.ball;
    if (!unsettled && !racing_) {
        const bool is_sup = supported(state.at, guide_override);
        if (!is_sup && state.velocity.y < -0.02) {
            unsettled = true;
        } else if (is_sup && std::abs(state.velocity.y) <= 0.15 &&
                   objective_.has_value() && std::holds_alternative<LowerStack>(*objective_) &&
                   objective_reached(*objective_, state)) {
            unsettled = false;
        } else {
            const auto& prev = attempt.last.has_value() ? *attempt.last : attempt.parent->state;
            unsettled = stirring(prev, state, restless_override);
        }
    }
    attempt.last = state;
    if (alive && !reached_cp && unsettled && attempt.settles < kMaxSettles) {
        ++attempt.settles;
        std::string cmd = "step " + std::to_string(kSettleStep) + " 0";
        attempt.commands.push_back(cmd);
        return cmd;
    }
    return std::nullopt;
}

bool Seeker::root_doomed() const {
    if (racing_) return false;
    if (stack_wedged()) return true;
    if (nodes_.size() == 1 && root_->rounds >= 8 && tries >= 64) {
        int total = 0, lost = 0;
        for (const auto& [k, v] : root_->came) {
            total += v;
            if (k == "lost" || k == "crashed") lost += v;
        }
        if (total >= 64 && lost == total) return true;
    }
    if (tries >= 450 && nodes_.size() <= 6 && root_->left > 20.0) {
        const auto origin = root_->state.at;
        int total = 0, lost = 0;
        for (const auto& [_, n] : nodes_) {
            if (btk::core::v_dist(n->state.at, origin) >= 8.0) return false;
            for (const auto& [k, v] : n->came) {
                total += v;
                if (k == "lost" || k == "crashed") lost += v;
            }
        }
        return total >= 450 && static_cast<double>(lost) >= 0.85 * static_cast<double>(total);
    }
    if (objective_.has_value() && tries >= 1600 && nodes_.size() <= 45 && root_->left > 20.0) {
        const auto origin = root_->state.at;
        const auto app = objective_approach(*objective_);
        if (btk::core::v_dist(origin, app) >= 12.0) {
            bool near_lift = false;
            const auto& ways = guide_->ways();
            for (uint32_t nid = 0; nid < ways.lifts.size(); ++nid) {
                if (!ways.lifts[nid].empty() && btk::core::v_dist(origin, ways.places[nid]) < 14.0) {
                    near_lift = true;
                    break;
                }
            }
            if (!near_lift) {
                double best_l = std::numeric_limits<double>::infinity();
                bool all_near = true;
                for (const auto& [_, n] : nodes_) {
                    best_l = std::min(best_l, n->left);
                    if (btk::core::v_dist(n->state.at, origin) >= 12.0) {
                        all_near = false;
                        break;
                    }
                }
                if (all_near && best_l >= std::max(root_->left, 1000.0)) return true;
            }
        }
    }
    return false;
}

} // namespace btk::autoplay
