#include "btk/extract/release.hpp"
#include "btk/autoplay/solve.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <random>
#include <stdexcept>
#include <unordered_set>

namespace btk::autoplay {
namespace {

using Clock = std::chrono::steady_clock;

double elapsed_sec(Clock::time_point start) {
    return std::chrono::duration<double>(Clock::now() - start).count();
}

std::string fmt_g(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%g", v == 0.0 ? 0.0 : v);
    return std::string(buf);
}

std::string fmt_0f(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.0f", v == 0.0 ? 0.0 : v);
    return std::string(buf);
}

std::string fmt_1f(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.1f", v == 0.0 ? 0.0 : v);
    return std::string(buf);
}

std::string fmt_2f(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.2f", v == 0.0 ? 0.0 : v);
    return std::string(buf);
}

std::vector<SectorCandidate> select_sector_frontier(
    std::vector<SectorCandidate>& candidates,
    int width,
    const std::optional<std::pair<double, double>>& next_dir = std::nullopt,
    const std::array<TransitionCost, 3>* ball_rank = nullptr) {
    if (candidates.empty() || width <= 0) {
        for (auto& c : candidates) c.close();
        return {};
    }
    auto exit_proj = [&](const SectorCandidate& c) {
        if (!next_dir.has_value()) return c.final_state.speed();
        return c.final_state.velocity.x * next_dir->first +
               c.final_state.velocity.z * next_dir->second;
    };
    auto b_key = [&](const SectorCandidate& c) -> TransitionCost {
        if (!ball_rank || c.final_state.ball.empty()) return {0, 0.0};
        const int bidx = ball_to_lex(c.final_state.ball);
        if (bidx < 0) return {kInfBreaks, std::numeric_limits<double>::infinity()};
        return (*ball_rank)[static_cast<std::size_t>(bidx)];
    };

    std::vector<std::size_t> order(candidates.size());
    for (std::size_t i = 0; i < candidates.size(); ++i) order[i] = i;
    std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
        const auto ba = b_key(candidates[a]).breaks;
        const auto bb = b_key(candidates[b]).breaks;
        if (ba != bb) return ba < bb;
        if (candidates[a].frame != candidates[b].frame) return candidates[a].frame < candidates[b].frame;
        return exit_proj(candidates[a]) > exit_proj(candidates[b]);
    });

    if (width == 1 || order.size() <= 1) {
        std::vector<SectorCandidate> out;
        out.push_back(std::move(candidates[order[0]]));
        for (std::size_t i = 1; i < order.size(); ++i) candidates[order[i]].close();
        return out;
    }

    const int best_breaks = b_key(candidates[order[0]]).breaks;
    const int best_frame = candidates[order[0]].frame;
    const int limit = best_frame + kExitFrameMargin;
    std::vector<std::size_t> eligible;
    for (std::size_t idx : order) {
        const auto& c = candidates[idx];
        if (c.frame <= limit ||
            (b_key(c).breaks == best_breaks &&
             c.final_state.ball != candidates[order[0]].final_state.ball &&
             c.frame <= limit + kExitFrameMargin)) {
            eligible.push_back(idx);
        }
    }

    std::vector<std::size_t> kept_idx{eligible[0]};
    std::unordered_set<std::size_t> kept_set{eligible[0]};
    std::set<std::string> seen_balls{candidates[eligible[0]].final_state.ball};

    std::vector<std::size_t> by_ball(eligible.begin() + 1, eligible.end());
    std::sort(by_ball.begin(), by_ball.end(), [&](std::size_t a, std::size_t b) {
        const auto ka = b_key(candidates[a]), kb = b_key(candidates[b]);
        if (ka < kb) return true;
        if (kb < ka) return false;
        if (candidates[a].frame != candidates[b].frame) return candidates[a].frame < candidates[b].frame;
        return exit_proj(candidates[a]) > exit_proj(candidates[b]);
    });
    for (std::size_t idx : by_ball) {
        if (static_cast<int>(kept_idx.size()) >= width) break;
        if (!seen_balls.count(candidates[idx].final_state.ball)) {
            kept_idx.push_back(idx);
            kept_set.insert(idx);
            seen_balls.insert(candidates[idx].final_state.ball);
        }
    }

    std::vector<std::size_t> by_vel = eligible;
    std::sort(by_vel.begin(), by_vel.end(), [&](std::size_t a, std::size_t b) {
        const double pa = exit_proj(candidates[a]), pb = exit_proj(candidates[b]);
        if (pa != pb) return pa > pb;
        return candidates[a].frame < candidates[b].frame;
    });
    for (std::size_t idx : by_vel) {
        if (static_cast<int>(kept_idx.size()) >= width) break;
        if (kept_set.count(idx)) continue;
        const auto& cand = candidates[idx];
        const double cproj = exit_proj(cand);
        bool dominated = false, distinct = true;
        for (std::size_t oi : kept_idx) {
            const auto& other = candidates[oi];
            if (other.final_state.ball == cand.final_state.ball &&
                other.frame <= cand.frame &&
                exit_proj(other) >= cproj - 0.08) {
                dominated = true;
                break;
            }
            if (other.final_state.ball == cand.final_state.ball &&
                std::abs(cproj - exit_proj(other)) < 0.08) {
                distinct = false;
            }
        }
        if (!dominated && distinct) {
            kept_idx.push_back(idx);
            kept_set.insert(idx);
        }
    }

    std::vector<SectorCandidate> out;
    out.reserve(kept_idx.size());
    for (std::size_t idx : kept_idx) out.push_back(std::move(candidates[idx]));
    for (std::size_t i = 0; i < candidates.size(); ++i) {
        if (!kept_set.count(i)) candidates[i].close();
    }
    return out;
}

} // namespace

// ---------------------------------------------------------------------------
// Solution / Attempt / SectorCandidate
// ---------------------------------------------------------------------------

std::vector<std::string> Solution::commands() const {
    std::vector<std::string> out = opening;
    for (const auto& leg : legs) {
        out.insert(out.end(), leg.commands.begin(), leg.commands.end());
    }
    return out;
}

bool Solution::matches_replay(const btk::runtime::State& state) const noexcept {
    if (state.frame != frame || state.finished != finished || state.deaths != 0) return false;
    if (!final_state.has_value()) return true;
    const auto& fs = *final_state;
    return state.frame == fs.frame &&
           state.deaths == fs.deaths &&
           state.checkpoints == fs.checkpoints &&
           state.finished == fs.finished &&
           state.ball == fs.ball &&
           state.at == fs.at &&
           state.velocity == fs.velocity;
}

void Attempt::close() {
    if (seeker) seeker->close();
    std::unordered_set<PoolSim*> closed;
    auto close_one = [&](std::shared_ptr<PoolSim>& s) {
        if (!s) return;
        if (closed.insert(s.get()).second) s->close();
        s.reset();
    };
    if (goal) close_one(goal->sim);
    for (SeekNode* n : extra_goals) if (n) close_one(n->sim);
    close_one(entry);
}

std::shared_ptr<PoolSim> Attempt::take_game() {
    return take_goal_game(goal);
}

std::shared_ptr<PoolSim> Attempt::take_goal_game(SeekNode* node) {
    if (!node || !node->sim) throw std::runtime_error("Attempt::take_goal_game: missing sim");
    auto game = std::move(node->sim);
    bool shared = false;
    if (goal && goal->sim == game) shared = true;
    for (SeekNode* other : extra_goals) {
        if (other && other->sim == game) shared = true;
    }
    if (shared) return game->fork();
    if (game == entry) {
        entry.reset();
    } else if (seeker && game == seeker->root_sim()) {
        return game->fork();
    }
    if (seeker) {
        for (const auto& [_, sn] : seeker->nodes()) {
            if (sn->sim == game) sn->sim.reset();
        }
        for (SeekNode* sn : seeker->arrivals()) {
            if (sn->sim == game) sn->sim.reset();
        }
    }
    return game;
}

void SectorCandidate::close() {
    if (sim) {
        sim->close();
        sim.reset();
    }
}

// ---------------------------------------------------------------------------
// Solver construction & lazy level analysis
// ---------------------------------------------------------------------------

Solver::Solver(SolverConfig cfg)
    : nmo_(std::move(cfg.nmo)),
      game_(std::move(cfg.game)),
      level_path_(std::move(cfg.level_nmo)),
      official_level_(cfg.official_level),
      start_ball_override_(std::move(cfg.start_ball)),
      work_(std::move(cfg.work)),
      log_(std::move(cfg.log)),
      workers_(std::max(1, cfg.workers)),
      turn_(cfg.turn.value_or(cfg.workers > 8 ? std::max(kDefaultTurn, cfg.workers / 2) : kDefaultTurn)),
      at_once_(cfg.at_once.value_or(cfg.workers > 8 ? std::max(kDefaultAtOnce, cfg.workers * 4) : kDefaultAtOnce)),
      pipeline_(cfg.pipeline.value_or(cfg.workers > 8)),
      sector_beam_(std::max(1, cfg.sector_beam)),
      book_(std::make_shared<Book>(cfg.book_path)) {
    if (level_path_.empty() && official_level_.has_value()) {
        char fname[32];
        std::snprintf(fname, sizeof(fname), "Level_%02d.NMO", *official_level_);
        level_path_ = game_ / "3D Entities" / "Level" / fname;
    }
    if (std::filesystem::is_directory(level_path_)) {
        std::filesystem::create_directories(work_);
        const auto packed = std::filesystem::absolute(work_ / "solver-input.nmo");
        btk::extract::pack_release(level_path_, packed, nmo_);
        level_path_ = packed;
    }
}

void Solver::log_msg(const std::string& msg) const {
    if (log_) log_(msg);
}

std::string Solver::start_ball() const {
    if (start_ball_override_.has_value() && !start_ball_override_->empty()) {
        return *start_ball_override_;
    }
    if (official_level_.has_value()) {
        return btk::runtime::retail_start_ball(*official_level_);
    }
    return "Wood";
}

const std::vector<btk::extract::SceneObject>& Solver::scene() {
    if (!scene_cache_.has_value()) {
        scene_cache_ = btk::extract::load_scene(level_path_, nmo_, true);
    }
    return *scene_cache_;
}

const std::vector<btk::extract::SceneObject>& Solver::parts() {
    if (!parts_cache_.has_value()) {
        parts_cache_ = ground_parts(level_path_, game_, nmo_, {}, true);
    }
    return *parts_cache_;
}

const std::vector<FanField>& Solver::fans() {
    if (!fans_cache_.has_value()) {
        fans_cache_ = fan_fields(level_path_, game_, nmo_);
    }
    return *fans_cache_;
}

const std::map<std::string, BridgeSwitch>& Solver::bridge_switches() {
    if (!switches_cache_.has_value()) {
        switches_cache_ = btk::autoplay::bridge_switches(level_path_, nmo_);
    }
    return *switches_cache_;
}

const std::map<std::string, Pusher>& Solver::pushers() {
    if (!pushers_cache_.has_value()) {
        pushers_cache_ = module_pushers(level_path_, nmo_);
    }
    return *pushers_cache_;
}

const std::map<std::string, std::pair<double, double>>& Solver::stack_axes() {
    if (!stack_axes_cache_.has_value()) {
        stack_axes_cache_ = btk::autoplay::stack_axes(level_path_, nmo_);
    }
    return *stack_axes_cache_;
}

bool Solver::early_stop() {
    if (!early_stop_cache_.has_value()) {
        early_stop_cache_ = btk::runtime::supports_steer_early_stop(nmo_);
    }
    return *early_stop_cache_;
}

const Terrain& Solver::ground() {
    if (!ground_cache_.has_value()) {
        ground_cache_ = build_ground(scene(), parts());
    }
    return *ground_cache_;
}

const std::shared_ptr<Ways>& Solver::static_ways() {
    if (!static_ways_cache_) {
        static_ways_cache_ = std::make_shared<Ways>(Ways::build(ground(), fans(), trafos()));
    }
    return static_ways_cache_;
}

const std::map<std::string, btk::core::Vec3d>& Solver::trafos() {
    if (!trafos_cache_.has_value()) {
        std::map<std::string, btk::core::Vec3d> out;
        for (const auto& [name, at] : ground().marks) {
            if (name.starts_with("P_Trafo_")) out[name] = at;
        }
        trafos_cache_ = std::move(out);
    }
    return *trafos_cache_;
}

const std::vector<MarkerInfo>& Solver::markers() {
    if (!markers_cache_.has_value()) {
        const auto& objs = scene();
        std::vector<const btk::extract::SceneObject*> cps;
        std::vector<const btk::extract::SceneObject*> ends;
        for (const auto& obj : objs) {
            if (obj.has_group("PC_Checkpoints") || obj.name.starts_with("PC_TwoFlames_")) {
                cps.push_back(&obj);
            }
            if (obj.has_group("PE_Levelende") || obj.name.starts_with("PE_Balloon_")) {
                ends.push_back(&obj);
            }
        }
        std::sort(cps.begin(), cps.end(), [](const auto* a, const auto* b) { return a->name < b->name; });
        if (ends.size() != 1) {
            throw std::runtime_error("level requires a unique PE_Levelende finish marker");
        }
        std::vector<MarkerInfo> ms;
        for (std::size_t i = 0; i < cps.size(); ++i) {
            ms.push_back(MarkerInfo{cps[i]->name, "checkpoint", cps[i]->at, static_cast<int>(i + 1)});
        }
        ms.push_back(MarkerInfo{ends[0]->name, "finish", ends[0]->at, static_cast<int>(cps.size() + 1)});
        markers_cache_ = std::move(ms);
    }
    return *markers_cache_;
}

const std::vector<std::string>& Solver::goals() {
    if (!goals_cache_.has_value()) {
        // Ensure ground is built and register markers in ground.marks
        (void)ground();
        std::vector<std::string> gs;
        for (const auto& m : markers()) {
            ground_cache_->marks[m.id] = m.target;
            gs.push_back(m.id);
        }
        goals_cache_ = std::move(gs);
    }
    return *goals_cache_;
}

std::map<int, btk::extract::SceneObject> Solver::loose(const btk::runtime::State& state) {
    std::map<int, btk::extract::SceneObject> found;
    const auto& bodies = state.bodies();
    if (!bodies.has_value()) return found;
    const auto& all_parts = parts();
    for (const auto& [body, bs] : *bodies) {
        const btk::extract::SceneObject* best = nullptr;
        double best_d = kSamePart;
        for (const auto& p : all_parts) {
            const std::size_t col = p.name.rfind(':');
            const std::string_view suffix = (col == std::string::npos) ? std::string_view(p.name)
                                                                       : std::string_view(p.name).substr(col + 1);
            if (!bs.name.starts_with(suffix)) continue;
            const double d = btk::core::v_dist(p.at, bs.position);
            if (d < best_d) {
                best_d = d;
                best = &p;
            }
        }
        if (best != nullptr) found.emplace(body, *best);
    }
    return found;
}

std::shared_ptr<Ways> Solver::ways(const btk::runtime::State& state) {
    auto loose_map = loose(state);
    std::set<std::string> key;
    std::vector<btk::extract::SceneObject> loose_vec;
    for (const auto& [_, p] : loose_map) {
        key.insert(p.name);
        loose_vec.push_back(p);
    }
    auto it = ways_cache_.find(key);
    if (it == ways_cache_.end()) {
        std::vector<btk::extract::SceneObject> fixed;
        for (const auto& p : parts()) {
            if (!key.count(p.name)) fixed.push_back(p);
        }
        auto gw = ground_with(scene(), fixed, loose_vec, kSpaceRadius, &ground());
        std::vector<std::pair<std::string, btk::core::Vec3d>> loose_pts;
        loose_pts.reserve(loose_vec.size());
        for (const auto& p : loose_vec) loose_pts.emplace_back(part_kind(p.name), p.at);
        auto w = std::make_shared<Ways>(Ways::build(
            gw.terrain, fans(), trafos(), gw.in_way, gw.on_top, loose_pts));
        it = ways_cache_.emplace(key, std::move(w)).first;
    }
    if (terrain_search_) return it->second;
    auto rit = regular_ways_cache_.find(key);
    if (rit == regular_ways_cache_.end()) {
        rit = regular_ways_cache_.emplace(key, std::make_shared<Ways>(it->second->regular())).first;
    }
    return rit->second;
}

std::shared_ptr<Guide> Solver::static_guide(int sector_idx) {
    auto it = static_guides_.find(sector_idx);
    if (it != static_guides_.end()) return it->second;
    const auto& gs = goals();
    auto g = std::make_shared<Guide>(static_ways(), ground().marks.at(gs[static_cast<std::size_t>(sector_idx)]));
    static_guides_[sector_idx] = g;
    return g;
}

const SectorBallPlan* Solver::ball_plan(std::optional<int> min_sector) {
    const auto& gs = goals();
    if (gs.empty()) return nullptr;
    const int raw_min = min_sector.value_or(dp_min_sector_);
    const int want = std::max(1, std::min(static_cast<int>(gs.size()), raw_min));
    if (ball_plan_cache_.has_value() && ball_plan_min_sector_ <= want) {
        return &(*ball_plan_cache_);
    }
    const auto& sw = static_ways();
    ball_plan_cache_ = plan_level_balls(
        *sw, ground().marks, gs, kCarryoverGap, std::nullopt, true, 1, want);
    ball_plan_min_sector_ = want;
    return &(*ball_plan_cache_);
}

std::optional<std::set<int>> Solver::sector_goal_balls(int sector) {
    const auto& gs = goals();
    if (gs.empty() || sector < 1 || sector > static_cast<int>(gs.size())) return std::nullopt;
    if (auto oit = goal_ball_overrides_.find(sector); oit != goal_ball_overrides_.end()) {
        return oit->second;
    }
    if (auto cit = goal_balls_cache_.find(sector); cit != goal_balls_cache_.end()) {
        return cit->second;
    }
    std::optional<std::set<int>> allowed;
    if (sector == static_cast<int>(gs.size())) {
        allowed = default_finish_balls(gs);
    } else {
        const int want = std::min(sector, dp_min_sector_);
        if (const auto* plan = ball_plan(want)) {
            if (auto ait = plan->allowed_exit_balls.find(sector); ait != plan->allowed_exit_balls.end()) {
                allowed = ait->second;
            }
        }
    }
    goal_balls_cache_[sector] = allowed;
    return allowed;
}

std::shared_ptr<Guide> Solver::guide(int sector, const btk::runtime::State& state, bool retry) {
    const auto allowed = sector_goal_balls(sector);
    auto w = ways(state);
    const auto& gs = goals();
    const auto goal_pt = ground().marks.at(gs[static_cast<std::size_t>(sector - 1)]);
    if (allowed.has_value()) {
        auto cand = retry
            ? std::make_shared<Guide>(w, goal_pt, nullptr, 0.0, std::nullopt, allowed)
            : std::make_shared<Guide>(w, goal_pt, book_, kFlightDoubt, std::nullopt, allowed);
        if (state.ball.empty() || cand->remaining(state.at, state.ball) < kNowhere) {
            return cand;
        }
    }
    if (retry) return std::make_shared<Guide>(w, goal_pt, nullptr, 0.0);
    return std::make_shared<Guide>(w, goal_pt, book_);
}

bool Solver::needs_material_change(int sector, const std::shared_ptr<PoolSim>& sim) {
    const auto& start = sim->state();
    const int sb = ball_to_lex(start.ball);
    if (sb < 0) return false;
    auto g = guide(sector, bodies_of(sim));
    g->start_from(start.at, start.ball);
    const double limit = kGradeLimitsLex[static_cast<std::size_t>(sb)];
    const auto& kinds = g->ways().kinds;
    for (const auto& st : g->steps(start.at, start.ball, std::numeric_limits<double>::infinity())) {
        const auto& sk = kinds[st.kind_id];
        if (sk.tag == StepTag::Grade && sk.val1 > limit &&
            sk.val1 <= kGradeLimitsLex[static_cast<std::size_t>(st.bidx)]) {
            return true;
        }
    }
    return false;
}

std::shared_ptr<PoolSim> Solver::start_sim(int sector, std::string_view ball) {
    return PoolSim::start(nmo_, game_, level_path_, work_, sector, ball, workers_);
}

std::optional<std::pair<double, double>> Solver::next_sector_dir(
    int sector, const btk::runtime::State* state) {
    const auto& gs = goals();
    if (sector >= static_cast<int>(gs.size())) return std::nullopt;
    btk::core::Vec3d cp{};
    if (state != nullptr) {
        cp = state->at;
    } else {
        const auto p = ground().marks.at(gs[static_cast<std::size_t>(sector - 1)]);
        cp = {p.x, p.y + kBallUp, p.z};
    }
    const auto next_goal = ground().marks.at(gs[static_cast<std::size_t>(sector)]);
    auto ng = static_guide(sector);
    const std::string ball = (state && !state->ball.empty()) ? state->ball : start_ball();
    const auto way = ng->ahead(cp, ball, 14.0);
    double dx = 0.0, dz = 0.0;
    if (way.size() < 2) {
        dx = next_goal.x - cp.x;
        dz = next_goal.z - cp.z;
    } else {
        dx = way.back().x - way.front().x;
        dz = way.back().z - way.front().z;
    }
    const double len = std::hypot(dx, dz);
    if (len <= 1e-6) return std::nullopt;
    return std::make_pair(dx / len, dz / len);
}

// ---------------------------------------------------------------------------
// Main solve() & sector beam DP
// ---------------------------------------------------------------------------

Solution Solver::solve(const SolveOptions& opts) {
    Solution sol;
    sol.level_nmo = level_path_;
    sol.official_level = official_level_;
    if (opts.tries == 0) {
        sol.missed.push_back(opts.first);
        return sol;
    }
    const int beam_width = std::max(1, opts.sector_beam.value_or(sector_beam_));
    const std::string ball = start_ball();
    auto sim = start_sim(opts.first, ball);
    sol.opening = sim->opening();
    sol.frame = sim->state().frame;
    sol.final_state = sim->state();

    const int end = opts.last.value_or(static_cast<int>(goals().size()));
    multi_sector_ = end > opts.first;
    dp_min_sector_ = opts.first;

    try {
        if (beam_width > 1) {
            auto opening = std::move(sim);
            return solve_sector_beam(std::move(sol), std::move(opening), ball, opts.first, end, beam_width, opts);
        }
        terrain_search_ = true;
        terrain_search_ = (opts.first <= end) && needs_material_change(opts.first, sim);
        for (int index = opts.first; index <= end; ++index) {
            const bool at_cp = !sol.legs.empty() && sol.legs.back().sector == index - 1;
            auto found = find_leg(index, sim, at_cp, opts);
            if (!found.has_value()) {
                sol.missed.push_back(index);
                if (!opts.on || index == end) break;
                const std::string held = sim->state().ball.empty() ? ball : sim->state().ball;
                sim->close();
                sim = start_sim(index + 1, held);
                continue;
            }
            auto& [leg, next_game] = *found;
            if (next_game != sim) {
                sim->close();
                sim = std::move(next_game);
            }
            sol.legs.push_back(std::move(leg));
            sol.finished = sim->state().finished;
            sol.frame = sim->state().frame;
            sol.final_state = sim->state();
        }
    } catch (...) {
        if (sim) sim->close();
        throw;
    }
    if (sim) sim->close();
    return sol;
}

Solution Solver::solve_sector_beam(
    Solution solution,
    std::shared_ptr<PoolSim> sim,
    const std::string& ball,
    int first,
    int end,
    int beam_width,
    const SolveOptions& opts) {
    std::vector<SectorCandidate> frontier;
    frontier.push_back(SectorCandidate{{}, sim, sim->state().frame, sim->state().finished, sim->state()});
    std::vector<SectorCandidate> next_frontier;
    std::optional<SectorCandidate> prev_backup;
    int prev_backup_sector = 0;
    goal_ball_overrides_.clear();

    auto cleanup = [&]() {
        goal_ball_overrides_.clear();
        sector_templates_.clear();
        if (prev_backup.has_value()) prev_backup->close();
        for (auto& c : frontier) c.close();
        for (auto& c : next_frontier) c.close();
    };

    try {
        terrain_search_ = true;
        terrain_search_ = (first <= end) && needs_material_change(first, sim);
        for (int sector = first; sector <= end; ++sector) {
            const bool is_last = (sector == end);
            const int keep_k = is_last ? 1 : beam_width;
            const auto ndir = is_last ? std::nullopt : next_sector_dir(sector);
            next_frontier.clear();
            sector_templates_.clear();

            std::optional<SectorCandidate> cur_backup;
            if (!is_last && !frontier.empty()) {
                auto fastest = std::min_element(frontier.begin(), frontier.end(),
                    [](const SectorCandidate& a, const SectorCandidate& b) { return a.frame < b.frame; });
                if (fastest->sim) {
                    cur_backup = SectorCandidate{
                        fastest->legs, fastest->sim->fork(),
                        fastest->frame, fastest->finished, fastest->final_state,
                    };
                }
            }
            std::set<std::string> tried_entry_balls;
            for (const auto& c : frontier) {
                if (!c.final_state.ball.empty()) tried_entry_balls.insert(c.final_state.ball);
            }

            for (std::size_t ei = 0; ei < frontier.size(); ++ei) {
                auto& entry = frontier[ei];
                if (!opts.race && is_last && !next_frontier.empty()) {
                    entry.close();
                    continue;
                }
                const bool at_cp = !entry.legs.empty() && entry.legs.back().sector == sector - 1;
                if (!opts.race && !next_frontier.empty() && !entry.final_state.ball.empty()) {
                    bool dup = false;
                    for (const auto& c : next_frontier) {
                        if (c.final_state.ball == entry.final_state.ball) { dup = true; break; }
                    }
                    if (dup) { entry.close(); continue; }
                }
                if (frontier.size() > 1) {
                    log_msg(
                        "  sector " + std::to_string(sector) + " beam entry " +
                        std::to_string(ei + 1) + "/" + std::to_string(frontier.size()) +
                        ": frame " + std::to_string(entry.frame) + ", speed " +
                        fmt_2f(entry.final_state.speed()) + ", ball " + entry.final_state.ball);
                }
                std::vector<std::pair<Leg, std::shared_ptr<PoolSim>>> exits;
                try {
                    exits = find_leg_candidates(sector, entry.sim, at_cp, keep_k, ndir, opts);
                } catch (...) {
                    entry.close();
                    throw;
                }
                entry.close();
                if (!exits.empty() && !entry.final_state.ball.empty()) {
                    auto& bucket = sector_templates_[{sector, entry.final_state.ball}];
                    for (const auto& [leg, _] : exits) {
                        if (!leg.commands.empty()) bucket.emplace_back(leg, entry.final_state);
                    }
                    std::sort(bucket.begin(), bucket.end(), [](const auto& a, const auto& b) {
                        return a.first.frames < b.first.frames;
                    });
                    if (bucket.size() > 3) bucket.resize(3);
                }
                for (auto& [leg, ng] : exits) {
                    auto legs = entry.legs;
                    legs.push_back(std::move(leg));
                    const auto st = ng->state();
                    next_frontier.push_back(SectorCandidate{
                        std::move(legs), std::move(ng), st.frame, st.finished, st});
                }
            }

            if (next_frontier.empty() && prev_backup.has_value() && prev_backup_sector == sector - 1) {
                next_frontier = backtrack_sector_ball(sector, *prev_backup, tried_entry_balls, keep_k, ndir, opts);
            }
            if (prev_backup.has_value()) {
                prev_backup->close();
                prev_backup.reset();
            }
            if (next_frontier.empty()) {
                if (cur_backup.has_value()) cur_backup->close();
                solution.missed.push_back(sector);
                if (!opts.on || is_last) break;
                auto best_prev = std::min_element(frontier.begin(), frontier.end(),
                    [](const SectorCandidate& a, const SectorCandidate& b) { return a.frame < b.frame; });
                const std::string held = best_prev->final_state.ball.empty() ? ball : best_prev->final_state.ball;
                auto prev_legs = best_prev->legs;
                for (auto& c : frontier) c.close();
                auto fresh = start_sim(sector + 1, held);
                const auto fst = fresh->state();
                frontier.clear();
                frontier.push_back(SectorCandidate{std::move(prev_legs), std::move(fresh), fst.frame, fst.finished, fst});
                continue;
            }
            for (auto& c : frontier) c.close();
            const std::size_t total_exits = next_frontier.size();
            const std::array<TransitionCost, 3>* ball_rank = nullptr;
            if (!is_last) {
                if (const auto* plan = ball_plan(std::min(sector, dp_min_sector_))) {
                    if (auto rit = plan->tail_value.find(sector + 1); rit != plan->tail_value.end()) {
                        ball_rank = &rit->second;
                    }
                }
            }
            frontier = select_sector_frontier(next_frontier, keep_k, ndir, ball_rank);
            next_frontier.clear();

            if (cur_backup.has_value()) {
                std::set<int> allowed_cur = sector_goal_balls(sector).value_or(std::set<int>{0, 1, 2});
                std::set<int> got_balls;
                for (const auto& c : frontier) {
                    const int b = ball_to_lex(c.final_state.ball);
                    if (b >= 0) got_balls.insert(b);
                }
                bool missing_ball = false;
                for (int b : allowed_cur) if (!got_balls.count(b)) { missing_ball = true; break; }
                if (missing_ball) {
                    prev_backup = std::move(cur_backup);
                    prev_backup_sector = sector;
                } else {
                    cur_backup->close();
                }
            }
            if (keep_k > 1 && total_exits > 1 && !frontier.empty()) {
                double top_v = 0.0;
                for (const auto& c : frontier) top_v = std::max(top_v, c.final_state.speed());
                log_msg(
                    "  sector " + std::to_string(sector) + " beam: kept " +
                    std::to_string(frontier.size()) + "/" + std::to_string(total_exits) +
                    " exits (best frame " + std::to_string(frontier[0].frame) +
                    ", top speed " + fmt_2f(top_v) + ")");
            }
        }
        if (!frontier.empty()) {
            auto winner = std::min_element(frontier.begin(), frontier.end(),
                [](const SectorCandidate& a, const SectorCandidate& b) { return a.frame < b.frame; });
            solution.legs = winner->legs;
            solution.finished = winner->finished;
            solution.frame = winner->frame;
            solution.final_state = winner->final_state;
        }
    } catch (...) {
        cleanup();
        throw;
    }
    cleanup();
    return solution;
}

std::vector<SectorCandidate> Solver::backtrack_sector_ball(
    int sector,
    const SectorCandidate& prev_entry,
    const std::set<std::string>& tried_balls,
    int keep_k,
    const std::optional<std::pair<double, double>>& next_dir,
    const SolveOptions& opts) {
    const int prev_sec = sector - 1;
    if (!prev_entry.sim || prev_sec < 1) return {};
    const auto allowed = sector_goal_balls(prev_sec).value_or(std::set<int>{0, 1, 2});
    const auto* plan = ball_plan(std::min(prev_sec, dp_min_sector_));
    const std::array<TransitionCost, 3>* tail = nullptr;
    if (plan) {
        if (auto tit = plan->tail_value.find(sector); tit != plan->tail_value.end()) tail = &tit->second;
    }
    std::vector<int> alts;
    for (int b : allowed) {
        if (!tried_balls.count(std::string(kBallsLex[static_cast<std::size_t>(b)]))) alts.push_back(b);
    }
    std::sort(alts.begin(), alts.end(), [&](int a, int b) {
        const TransitionCost ca = tail ? (*tail)[static_cast<std::size_t>(a)] : TransitionCost{999, 1e30};
        const TransitionCost cb = tail ? (*tail)[static_cast<std::size_t>(b)] : TransitionCost{999, 1e30};
        if (ca < cb) return true;
        if (cb < ca) return false;
        return a < b;
    });
    if (alts.empty()) return {};

    const auto prev_goal = ground().marks.at(goals()[static_cast<std::size_t>(prev_sec - 1)]);
    auto prev_ways = ways(bodies_of(prev_entry.sim));
    const bool prev_at_cp = !prev_entry.legs.empty() && prev_entry.legs.back().sector == prev_sec - 1;
    const auto prev_dir = next_sector_dir(prev_sec);

    for (int alt_bidx : alts) {
        Guide chk(prev_ways, prev_goal, nullptr, kFlightDoubt, alt_bidx);
        chk.start_from(prev_entry.sim->state().at, prev_entry.sim->state().ball);
        if (chk.remaining(prev_entry.sim->state().at, prev_entry.sim->state().ball) >= kNowhere) continue;
        const std::string alt_name(kBallsLex[static_cast<std::size_t>(alt_bidx)]);
        log_msg("  backtrack sector " + std::to_string(prev_sec) + " for exit ball " + alt_name +
                " to retry sector " + std::to_string(sector));
        auto branch = prev_entry.sim->fork();
        std::vector<std::pair<Leg, std::shared_ptr<PoolSim>>> alt_exits;
        try {
            goal_ball_overrides_[prev_sec] = {alt_bidx};
            alt_exits = find_leg_candidates(prev_sec, branch, prev_at_cp, 1, prev_dir, opts);
            goal_ball_overrides_.erase(prev_sec);
            branch->close();
        } catch (...) {
            goal_ball_overrides_.erase(prev_sec);
            branch->close();
            throw;
        }
        if (alt_exits.empty()) continue;
        std::vector<SectorCandidate> out;
        for (auto& [prev_leg, mid_sim] : alt_exits) {
            std::vector<std::pair<Leg, std::shared_ptr<PoolSim>>> exits;
            try {
                if (!tried_balls.count(mid_sim->state().ball)) {
                    exits = find_leg_candidates(sector, mid_sim, true, keep_k, next_dir, opts);
                }
                mid_sim->close();
            } catch (...) {
                mid_sim->close();
                throw;
            }
            for (auto& [leg, ng] : exits) {
                auto legs = prev_entry.legs;
                legs.push_back(prev_leg);
                legs.push_back(std::move(leg));
                const auto st = ng->state();
                out.push_back(SectorCandidate{std::move(legs), std::move(ng), st.frame, st.finished, st});
            }
        }
        if (!out.empty()) return out;
    }
    return {};
}

// ---------------------------------------------------------------------------
// Terrain fallback & leg search
// ---------------------------------------------------------------------------

bool Solver::prefer_regular(int sector, const std::shared_ptr<PoolSim>& sim) {
    const auto& start = sim->state();
    auto g = guide(sector, bodies_of(sim));
    g->start_from(start.at, start.ball);
    const double cost = g->remaining(start.at, start.ball);
    if (cost < kRegularCostRatio * btk::core::v_dist(start.at, g->goal())) return false;
    auto reg_w = std::make_shared<Ways>(g->ways().regular());
    Guide reg(reg_w, g->goal(), book_);
    reg.start_from(start.at, start.ball);
    return kRegularCostRatio * reg.remaining(start.at, start.ball) < cost;
}

template <typename Fn>
auto Solver::with_terrain_fallback(
    int sector,
    const std::shared_ptr<PoolSim>& sim,
    bool at_checkpoint,
    Fn&& search,
    std::optional<int> probe_tries) {
    using Ret = decltype(search());
    auto is_nonempty = [](const Ret& r) -> bool {
        if constexpr (std::is_same_v<Ret, std::optional<std::pair<Leg, std::shared_ptr<PoolSim>>>>) {
            return r.has_value();
        } else {
            return !r.empty();
        }
    };

    sim->rebase();
    const bool saved_ts = terrain_search_;
    bool preferred = saved_ts;
    if (saved_ts && at_checkpoint && prefer_regular(sector, sim)) {
        preferred = false;
        log_msg("  prefer regular terrain guidance for this sector");
    }
    pushers_at_hand_help_ = aids_help_ = false;
    inline_no_aids_modes_.clear();
    inline_at_hand_modes_.clear();
    tried_mechs_.clear();
    goal_cap_.reset();
    probe_clipped_ = false;

    auto run_passes = [&](const std::vector<bool>& modes) -> Ret {
        for (std::size_t idx = 0; idx < modes.size(); ++idx) {
            const bool mode = modes[idx];
            terrain_search_ = mode;
            if (idx > 0 || mode != preferred) {
                log_msg(mode ? "  retry with slope and mechanism guidance"
                             : "  retry with regular terrain guidance");
            }
            auto found = search();
            if (is_nonempty(found)) return found;
        }
        return Ret{};
    };

    auto restore = [&]() {
        pushers_at_hand_ = aids_ = false;
        inline_no_aids_modes_.clear();
        inline_at_hand_modes_.clear();
        tried_mechs_.clear();
        goal_cap_.reset();
        probe_clipped_ = false;
        terrain_search_ = saved_ts || terrain_search_;
    };

    try {
        aids_ = true;
        if (probe_tries.has_value() && *probe_tries > 0) {
            goal_cap_ = *probe_tries;
            auto found = run_passes({preferred, !preferred});
            goal_cap_.reset();
            if (is_nonempty(found)) { restore(); return found; }
            if (probe_clipped_) {
                inline_no_aids_modes_.clear();
                inline_at_hand_modes_.clear();
                found = run_passes({preferred, !preferred});
                if (is_nonempty(found)) { restore(); return found; }
            }
        } else {
            auto found = run_passes({preferred, !preferred});
            if (is_nonempty(found)) { restore(); return found; }
        }
        aids_ = false;
        if (aids_help_) {
            std::vector<bool> missing;
            for (bool m : {preferred, !preferred}) {
                if (!inline_no_aids_modes_.count(m)) missing.push_back(m);
            }
            if (!missing.empty()) {
                log_msg("  retry without the stack and arm aids");
                auto found = run_passes(missing);
                if (is_nonempty(found)) { restore(); return found; }
            }
        }
        terrain_search_ = preferred;
        if (pushers_at_hand_help_ && !inline_at_hand_modes_.count(preferred)) {
            pushers_at_hand_ = true;
            log_msg("  retry pushing frames with the ball at hand");
            auto found = search();
            restore();
            return found;
        }
        restore();
        return Ret{};
    } catch (...) {
        restore();
        throw;
    }
}

std::unique_ptr<Attempt> Solver::run_sector_attempt(
    int sector,
    const btk::runtime::State& there,
    const std::shared_ptr<PoolSim>& sim,
    int tries,
    int seeds,
    int again,
    bool at_checkpoint) {
    if (again == 0) {
        return portfolio(sector, there, sim, tries, std::max(1, seeds), at_checkpoint);
    }
    auto att = std::make_unique<Attempt>();
    att->seeker = make_seeker(sector, there, sim, seeds + again);
    try {
        att->goal = att->seeker->seek(tries);
        return att;
    } catch (...) {
        att->close();
        throw;
    }
}

SeekNode* Solver::race_goal(Attempt& attempt, bool do_race) {
    SeekNode* goal = attempt.goal;
    if (do_race && goal != attempt.seeker->root()) {
        const int budget = std::min(kMaxRaceTries, std::max(kRaceTries, (attempt.seeker->tries * 3) / 2));
        for (int r = 0; r < kRaces; ++r) {
            const int before = goal->state.frame;
            goal = attempt.seeker->race(goal, budget);
            attempt.goal = goal;
            if (before - goal->state.frame < kRaceGain) break;
        }
    }
    return goal;
}

std::vector<std::pair<Leg, std::shared_ptr<PoolSim>>> Solver::transplant_leg_candidates(
    int sector,
    const std::shared_ptr<PoolSim>& sim,
    const std::vector<std::pair<Leg, btk::runtime::State>>& templates,
    int keep_k,
    const std::optional<std::pair<double, double>>& next_dir,
    bool do_sure) {
    const auto began = Clock::now();
    const auto& start = sim->state();
    const auto goal_balls = (sector >= static_cast<int>(goals().size())) ? std::nullopt : sector_goal_balls(sector);

    auto arrived_ok = [&](const btk::runtime::State& st) {
        if (st.deaths != start.deaths) return false;
        if (st.finished) return true;
        if (st.checkpoints > start.checkpoints) {
            if (!goal_balls.has_value() || st.ball.empty()) return true;
            const int b = ball_to_lex(st.ball);
            return b >= 0 && goal_balls->count(b) > 0;
        }
        return false;
    };

    std::optional<std::string> brake_cmd;
    if (sector >= 2) {
        const auto cp = ground().marks.at(goals()[static_cast<std::size_t>(sector - 2)]);
        brake_cmd = "steer " + std::to_string(kStopFrames) + " 0 " + fmt_g(cp.x) + "," + fmt_g(cp.z);
    }

    struct Variant { std::vector<std::string> cmds; std::vector<std::string> lbls; };
    std::vector<Variant> variants;
    std::set<std::vector<std::string>> seen_cmds;
    auto add_variant = [&](std::vector<std::string> cmds, std::vector<std::string> lbls) {
        if (cmds.empty() || !seen_cmds.insert(cmds).second) return;
        variants.push_back(Variant{std::move(cmds), std::move(lbls)});
    };

    for (const auto& [tpl_leg, _] : templates) {
        add_variant(tpl_leg.commands, tpl_leg.labels);
        if (brake_cmd.has_value() && !tpl_leg.labels.empty()) {
            if (tpl_leg.labels[0] == "wait for sector") {
                std::size_t rest_idx = 0;
                while (rest_idx < tpl_leg.labels.size() && tpl_leg.labels[rest_idx] == "wait for sector") {
                    ++rest_idx;
                }
                auto c1 = tpl_leg.commands; c1.insert(c1.begin(), *brake_cmd);
                auto l1 = tpl_leg.labels; l1.insert(l1.begin(), "settle at checkpoint");
                add_variant(std::move(c1), std::move(l1));
                if (rest_idx < tpl_leg.commands.size()) {
                    std::vector<std::string> c2{*brake_cmd, "step " + std::to_string(kSwapFrames) + " 0"};
                    c2.insert(c2.end(), tpl_leg.commands.begin() + static_cast<std::ptrdiff_t>(rest_idx), tpl_leg.commands.end());
                    std::vector<std::string> l2{"settle at checkpoint", "wait for sector"};
                    if (rest_idx < tpl_leg.labels.size()) {
                        l2.insert(l2.end(), tpl_leg.labels.begin() + static_cast<std::ptrdiff_t>(rest_idx), tpl_leg.labels.end());
                    }
                    add_variant(std::move(c2), std::move(l2));
                }
            } else if (tpl_leg.labels[0] != "settle at checkpoint") {
                auto c1 = tpl_leg.commands; c1.insert(c1.begin(), *brake_cmd);
                auto l1 = tpl_leg.labels; l1.insert(l1.begin(), "settle at checkpoint");
                add_variant(std::move(c1), std::move(l1));
            }
        }
    }
    if (variants.empty()) return {};

    std::vector<SimPool::ProbeCommandsRequest> reqs;
    std::vector<std::pair<std::size_t, bool>> pmap;
    for (std::size_t idx = 0; idx < variants.size(); ++idx) {
        reqs.push_back({sim, variants[idx].cmds});
        pmap.emplace_back(idx, true);
        if (variants[idx].cmds.size() > 1) {
            std::vector<std::string> prefix(variants[idx].cmds.begin(), variants[idx].cmds.end() - 1);
            reqs.push_back({sim, std::move(prefix)});
            pmap.emplace_back(idx, false);
        }
    }
    std::vector<btk::runtime::State> states;
    try {
        states = sim->pool()->probe_commands_many(reqs);
    } catch (const std::exception&) {
        return {};
    }
    std::map<std::size_t, btk::runtime::State> full_st, prev_st;
    for (std::size_t k = 0; k < pmap.size(); ++k) {
        if (pmap[k].second) full_st[pmap[k].first] = states[k];
        else prev_st[pmap[k].first] = states[k];
    }

    struct Winner { int frame; std::vector<std::string> cmds; std::vector<std::string> lbls; btk::runtime::State st; };
    std::vector<Winner> winners;
    for (std::size_t idx = 0; idx < variants.size(); ++idx) {
        auto fit = full_st.find(idx);
        if (fit == full_st.end() || !arrived_ok(fit->second)) continue;
        auto pit = prev_st.find(idx);
        if (pit != prev_st.end() && arrived_ok(pit->second)) {
            std::size_t lo = 1, hi = variants[idx].cmds.size() - 1, best_k = hi;
            btk::runtime::State best_st = pit->second;
            bool err = false;
            while (lo < hi) {
                const std::size_t mid = (lo + hi) / 2;
                try {
                    std::vector<std::string> pref(
                        variants[idx].cmds.begin(), variants[idx].cmds.begin() + static_cast<std::ptrdiff_t>(mid));
                    auto ms = sim->pool()->probe_commands_many({{sim, std::move(pref)}})[0];
                    if (arrived_ok(ms)) { best_k = mid; best_st = ms; hi = mid; }
                    else lo = mid + 1;
                } catch (const std::exception&) {
                    err = true; break;
                }
            }
            if (err) continue;
            std::vector<std::string> wc(variants[idx].cmds.begin(), variants[idx].cmds.begin() + static_cast<std::ptrdiff_t>(best_k));
            std::vector<std::string> wl(variants[idx].lbls.begin(),
                variants[idx].lbls.begin() + static_cast<std::ptrdiff_t>(std::min(best_k, variants[idx].lbls.size())));
            winners.push_back(Winner{best_st.frame, std::move(wc), std::move(wl), best_st});
        } else {
            winners.push_back(Winner{fit->second.frame, variants[idx].cmds, variants[idx].lbls, fit->second});
        }
    }
    if (winners.empty()) return {};

    auto proj = [&](const btk::runtime::State& st) {
        if (!next_dir.has_value()) return st.speed();
        return st.velocity.x * next_dir->first + st.velocity.z * next_dir->second;
    };
    std::sort(winners.begin(), winners.end(), [&](const Winner& a, const Winner& b) {
        if (a.frame != b.frame) return a.frame < b.frame;
        return proj(a.st) > proj(b.st);
    });
    std::vector<std::size_t> chosen{0};
    if (keep_k > 1 && winners.size() > 1) {
        std::vector<std::size_t> rest;
        for (std::size_t i = 1; i < winners.size(); ++i) rest.push_back(i);
        std::sort(rest.begin(), rest.end(), [&](std::size_t a, std::size_t b) {
            const double pa = proj(winners[a].st), pb = proj(winners[b].st);
            if (pa != pb) return pa > pb;
            return winners[a].frame < winners[b].frame;
        });
        for (std::size_t idx : rest) {
            if (static_cast<int>(chosen.size()) >= keep_k) break;
            bool ok = true;
            for (std::size_t oi : chosen) {
                if (winners[idx].cmds == winners[oi].cmds ||
                    (std::abs(proj(winners[idx].st) - proj(winners[oi].st)) < 0.06 &&
                     std::abs(winners[idx].frame - winners[oi].frame) < 8)) {
                    ok = false; break;
                }
            }
            if (ok) chosen.push_back(idx);
        }
    }

    std::vector<std::pair<Leg, std::shared_ptr<PoolSim>>> results;
    for (std::size_t ci : chosen) {
        auto child = sim->fork();
        try {
            child->run_many(winners[ci].cmds);
            if (!arrived_ok(child->state())) { child->close(); continue; }
        } catch (...) {
            child->close();
            for (auto& [_, c] : results) c->close();
            throw;
        }
        const int frames = child->state().frame - start.frame;
        std::optional<int> sure_score;
        if (do_sure && results.empty() && !winners[ci].cmds.empty()) {
            std::mt19937_64 chance(1);
            std::vector<SimPool::ProbeCommandsRequest> sreqs;
            for (int t = 0; t < kSureOf; ++t) {
                auto off = winners[ci].cmds;
                const std::size_t k = std::min<std::size_t>(3, off.size());
                std::vector<std::size_t> idxs(off.size());
                for (std::size_t i = 0; i < off.size(); ++i) idxs[i] = i;
                std::vector<std::size_t> pick;
                for (std::size_t c = 0; c < k; ++c) {
                    const std::size_t p = c + (chance() % (idxs.size() - c));
                    std::swap(idxs[c], idxs[p]);
                    pick.push_back(idxs[c]);
                }
                std::sort(pick.begin(), pick.end(), std::greater<std::size_t>());
                for (std::size_t at : pick) {
                    off.insert(off.begin() + static_cast<std::ptrdiff_t>(at),
                               "step " + std::to_string(1 + static_cast<int>(chance() % 3)) + " 0");
                }
                sreqs.push_back({sim, std::move(off)});
            }
            try {
                auto sst = sim->pool()->probe_commands_many(sreqs);
                int cnt = 0;
                for (const auto& s : sst) if (arrived_ok(s)) ++cnt;
                sure_score = cnt;
            } catch (const std::exception&) {}
        }
        Leg leg{sector, start.ball, winners[ci].cmds, winners[ci].lbls,
                frames, 0, elapsed_sec(began), frames, frames, sure_score};
        results.emplace_back(std::move(leg), std::move(child));
    }
    if (!results.empty()) {
        const auto& bl = results[0].first;
        std::string msg = "  transplanted route: " + std::to_string(bl.frames) + " frames in " +
            std::to_string(bl.labels.size()) + " steps; 0 tries, " + fmt_2f(bl.seconds) + " s";
        if (results.size() > 1) msg += " (" + std::to_string(results.size()) + " exits)";
        if (bl.sure.has_value()) msg += "; sure " + std::to_string(*bl.sure) + " of " + std::to_string(kSureOf);
        log_msg(msg);
    }
    return results;
}

std::vector<std::pair<Leg, std::shared_ptr<PoolSim>>> Solver::find_leg_candidates(
    int sector,
    const std::shared_ptr<PoolSim>& sim,
    bool at_checkpoint,
    int keep_k,
    const std::optional<std::pair<double, double>>& next_dir,
    const SolveOptions& opts) {
    if (at_checkpoint && !sim->state().ball.empty()) {
        auto tit = sector_templates_.find({sector, sim->state().ball});
        if (tit != sector_templates_.end()) {
            std::vector<std::pair<Leg, btk::runtime::State>> matched;
            for (const auto& item : tit->second) {
                if (std::abs(sim->state().speed() - item.second.speed()) < 0.20) matched.push_back(item);
            }
            if (!matched.empty()) {
                auto trans = transplant_leg_candidates(
                    sector, sim, matched, keep_k, next_dir, opts.sure && keep_k == 1);
                if (!trans.empty()) return trans;
            }
        }
    }
    if (keep_k <= 1) {
        auto found = find_leg(sector, sim, at_checkpoint, opts);
        if (!found.has_value()) return {};
        std::vector<std::pair<Leg, std::shared_ptr<PoolSim>>> out;
        out.push_back(std::move(*found));
        return out;
    }
    std::optional<int> pt = (opts.tries > kTerrainProbeTries) ? std::optional<int>(kTerrainProbeTries) : std::nullopt;
    return with_terrain_fallback(sector, sim, at_checkpoint, [&]() {
        return search_leg_many(sector, sim, at_checkpoint, keep_k, next_dir, opts);
    }, pt);
}

std::vector<std::pair<Leg, std::shared_ptr<PoolSim>>> Solver::search_leg_many(
    int sector,
    const std::shared_ptr<PoolSim>& sim,
    bool at_checkpoint,
    int keep_k,
    const std::optional<std::pair<double, double>>& next_dir,
    const SolveOptions& opts) {
    const auto began = Clock::now();
    const auto there = bodies_of(sim);
    std::vector<SectorCandidate> collected;
    std::unique_ptr<Attempt> failure_att;

    try {
        for (int again = 0; again < std::max(1, opts.again_times); ++again) {
            auto att = run_sector_attempt(sector, there, sim, opts.tries, opts.seeds, again, at_checkpoint);
            try {
                book_->save();
                if (att->goal == nullptr) {
                    if (!failure_att) failure_att = std::move(att);
                    else att->close();
                    continue;
                }
                att->seeker->set_goal_pool(keep_k);
                auto exits = make_legs(sector, sim->state(), *att, opts.race, opts.shorten, keep_k, next_dir);
                auto& [best_leg, best_node] = exits[0];
                if (opts.sure) best_leg.sure = att->seeker->sure(best_node, kSureOf);
                best_leg.seconds = elapsed_sec(began);
                log_msg(
                    "  try " + std::to_string(again + 1) + ": " + std::to_string(best_leg.frames) +
                    " frames (found: " + std::to_string(best_leg.found) + ", raced: " +
                    std::to_string(best_leg.raced) + ", " + std::to_string(exits.size()) +
                    " exits); " + std::to_string(best_leg.tries) + " tries");
                for (auto& [leg_i, node_i] : exits) {
                    leg_i.seconds = elapsed_sec(began);
                    auto game_i = att->take_goal_game(node_i);
                    const auto gst = game_i->state();
                    collected.push_back(SectorCandidate{{std::move(leg_i)}, std::move(game_i), gst.frame, gst.finished, gst});
                }
                att->close();
            } catch (...) {
                if (att) att->close();
                throw;
            }
        }
        if (collected.empty()) {
            if (failure_att && failure_att->seeker) {
                report_failure(*failure_att->seeker, sector);
                failure_att->close();
            }
            return {};
        }
        if (failure_att) failure_att->close();
        auto kept = select_sector_frontier(collected, keep_k, next_dir);
        std::vector<std::pair<Leg, std::shared_ptr<PoolSim>>> out;
        for (auto& cand : kept) {
            out.emplace_back(std::move(cand.legs[0]), std::move(cand.sim));
        }
        return out;
    } catch (...) {
        if (failure_att) failure_att->close();
        for (auto& c : collected) c.close();
        throw;
    }
}

std::vector<std::pair<Leg, SeekNode*>> Solver::make_legs(
    int sector,
    const btk::runtime::State& start,
    Attempt& attempt,
    bool do_race,
    bool do_shorten,
    int keep_k,
    const std::optional<std::pair<double, double>>& next_dir) {
    Seeker& seeker = *attempt.seeker;
    SeekNode* goal = attempt.goal;
    const int found = goal->state.frame - start.frame;
    goal = race_goal(attempt, do_race);
    const int raced = goal->state.frame - start.frame;

    auto selected = seeker.select_exits(keep_k, next_dir);
    if (selected.empty()) {
        selected.push_back(goal);
    } else if (std::find(selected.begin(), selected.end(), goal) == selected.end()) {
        selected.insert(selected.begin(), goal);
        if (static_cast<int>(selected.size()) > keep_k) selected.resize(static_cast<std::size_t>(keep_k));
    }
    if (do_shorten) {
        std::unordered_set<SeekNode*> keep_nodes(selected.begin(), selected.end());
        seeker.close(goal, keep_nodes);
        std::vector<SeekNode*> shortened;
        for (SeekNode* node : selected) {
            SeekNode* shorter = seeker.shorten(node);
            if (shorter->state.frame < node->state.frame) {
                if (node->sim) { node->sim->close(); node->sim.reset(); }
                shortened.push_back(shorter);
            } else {
                if (shorter != node && shorter->sim) { shorter->sim->close(); shorter->sim.reset(); }
                shortened.push_back(node);
            }
        }
        selected = std::move(shortened);
    } else {
        std::unordered_set<SeekNode*> keep_nodes(selected.begin(), selected.end());
        seeker.close(selected[0], keep_nodes);
    }
    std::sort(selected.begin(), selected.end(), [](const SeekNode* a, const SeekNode* b) {
        return a->state.frame < b->state.frame;
    });
    attempt.goal = selected[0];
    attempt.extra_goals.assign(selected.begin() + 1, selected.end());
    std::vector<std::pair<Leg, SeekNode*>> out;
    for (SeekNode* node : selected) {
        auto cmds = attempt.approach;
        auto nc = node_commands(node);
        cmds.insert(cmds.end(), nc.begin(), nc.end());
        auto lbls = attempt.approach_labels;
        auto nl = node_labels(node);
        lbls.insert(lbls.end(), nl.begin(), nl.end());
        out.emplace_back(
            Leg{sector, start.ball, std::move(cmds), std::move(lbls),
                node->state.frame - start.frame, attempt.prior_tries + seeker.tries,
                0.0, found, raced, std::nullopt},
            node);
    }
    return out;
}

std::optional<std::pair<Leg, std::shared_ptr<PoolSim>>> Solver::find_leg(
    int sector,
    const std::shared_ptr<PoolSim>& sim,
    bool at_checkpoint,
    const SolveOptions& opts) {
    std::optional<int> pt = (opts.tries > kTerrainProbeTries) ? std::optional<int>(kTerrainProbeTries) : std::nullopt;
    return with_terrain_fallback(sector, sim, at_checkpoint, [&]() {
        return search_leg(sector, sim, at_checkpoint, opts);
    }, pt);
}

std::optional<std::pair<Leg, std::shared_ptr<PoolSim>>> Solver::search_leg(
    int sector,
    const std::shared_ptr<PoolSim>& sim,
    bool at_checkpoint,
    const SolveOptions& opts) {
    const auto began = Clock::now();
    const auto there = bodies_of(sim);
    std::unique_ptr<Attempt> best_att;
    Leg best_leg;
    std::unique_ptr<Attempt> failure_att;

    try {
        for (int again = 0; again < std::max(1, opts.again_times); ++again) {
            auto att = run_sector_attempt(sector, there, sim, opts.tries, opts.seeds, again, at_checkpoint);
            try {
                book_->save();
                if (att->goal == nullptr) {
                    if (!failure_att) failure_att = std::move(att);
                    else att->close();
                    continue;
                }
                Leg leg = make_leg(sector, sim->state(), *att, opts.race, opts.shorten);
                log_msg(
                    "  try " + std::to_string(again + 1) + ": " + std::to_string(leg.frames) +
                    " frames (found: " + std::to_string(leg.found) + ", raced: " +
                    std::to_string(leg.raced) + "); " + std::to_string(leg.tries) + " tries");
                if (!best_att || leg.frames < best_leg.frames) {
                    if (best_att) best_att->close();
                    best_att = std::move(att);
                    best_leg = std::move(leg);
                } else {
                    att->close();
                }
            } catch (...) {
                if (att) att->close();
                throw;
            }
        }
        if (!best_att) {
            if (failure_att && failure_att->seeker) {
                report_failure(*failure_att->seeker, sector);
                failure_att->close();
            }
            return std::nullopt;
        }
        if (failure_att) failure_att->close();
        if (opts.sure) {
            best_leg.sure = best_att->seeker->sure(best_att->goal, kSureOf);
        }
        best_leg.seconds = elapsed_sec(began);
        std::string msg = "  " + std::to_string(best_leg.frames) + " frames (found: " +
            std::to_string(best_leg.found) + ", raced: " + std::to_string(best_leg.raced) +
            ") in " + std::to_string(best_leg.labels.size()) + " steps; " +
            std::to_string(best_leg.tries) + " tries, " + fmt_1f(best_leg.seconds) + " s";
        if (best_leg.sure.has_value()) {
            msg += "; sure " + std::to_string(*best_leg.sure) + " of " + std::to_string(kSureOf);
        }
        log_msg(msg);
        auto game = best_att->take_game();
        best_att->close();
        return std::make_pair(std::move(best_leg), std::move(game));
    } catch (...) {
        if (failure_att) failure_att->close();
        if (best_att) best_att->close();
        throw;
    }
}

Leg Solver::make_leg(
    int sector,
    const btk::runtime::State& start,
    Attempt& attempt,
    bool do_race,
    bool do_shorten) {
    Seeker& seeker = *attempt.seeker;
    SeekNode* goal = attempt.goal;
    const int found = goal->state.frame - start.frame;
    goal = race_goal(attempt, do_race);
    const int raced = goal->state.frame - start.frame;
    if (do_shorten) {
        seeker.close();
        SeekNode* shorter = seeker.shorten(goal);
        if (shorter != goal && goal->sim) {
            goal->sim->close();
            goal->sim.reset();
        }
        attempt.goal = goal = shorter;
    }
    auto cmds = attempt.approach;
    auto nc = node_commands(goal);
    cmds.insert(cmds.end(), nc.begin(), nc.end());
    auto lbls = attempt.approach_labels;
    auto nl = node_labels(goal);
    lbls.insert(lbls.end(), nl.begin(), nl.end());
    return Leg{
        sector, start.ball, std::move(cmds), std::move(lbls),
        goal->state.frame - start.frame, attempt.prior_tries + seeker.tries,
        0.0, found, raced, std::nullopt,
    };
}

// ---------------------------------------------------------------------------
// Reporting, seeker factory, portfolio, retries, replay
// ---------------------------------------------------------------------------

void Solver::report_failure(const Seeker& seeker, std::optional<int> sector) {
    if (seeker.nodes().empty()) return;
    std::vector<SeekNode*> nearest;
    nearest.reserve(seeker.nodes().size());
    for (const auto& [_, n] : seeker.nodes()) nearest.push_back(n);
    std::sort(nearest.begin(), nearest.end(), [](const SeekNode* a, const SeekNode* b) {
        return a->left < b->left;
    });
    const SeekNode* near = nearest[0];
    const auto& p = near->state.at;
    log_msg(
        "  no way in " + std::to_string(seeker.tries) + " tries: nearest " +
        fmt_0f(near->left) + " left at (" + fmt_0f(p.x) + ", " + fmt_0f(p.y) + ", " +
        fmt_0f(p.z) + ") as " + near->state.ball);
    (void)sector;
}

std::pair<std::set<int>, std::map<int, OscillatorInfo>> Solver::idle_motion(
    int sector, const btk::runtime::State& there, const std::shared_ptr<PoolSim>& sim) {
    std::set<int> body_ids;
    if (const auto& tb = there.bodies(); tb.has_value()) {
        for (const auto& [b, _] : *tb) body_ids.insert(b);
    }
    const auto key = std::make_pair(sector, body_ids);
    if (auto it = idle_cache_.find(key); it != idle_cache_.end()) return it->second;
    std::map<int, btk::runtime::BodyState> began;
    if (const auto& tb = there.bodies(); tb.has_value()) began = *tb;
    else if (const auto& sb = sim->state().bodies(); sb.has_value()) began = *sb;
    std::map<int, btk::runtime::BodyAxes> began_t;
    if (const auto& tt = there.turns(); tt.has_value()) began_t = *tt;
    else if (const auto& st = sim->state().turns(); st.has_value()) began_t = *st;
    auto res = Seeker::probe_idle_motion(sim, began, began_t);
    idle_cache_[key] = res;
    return res;
}

std::unique_ptr<Seeker> Solver::make_seeker(
    int sector,
    const btk::runtime::State& there,
    const std::shared_ptr<PoolSim>& sim,
    int n,
    bool retry,
    std::shared_ptr<Guide> custom_guide,
    std::optional<Objective> objective) {
    sim->rebase();
    auto parts_map = loose(there);
    auto [restless, oscs] = idle_motion(sector, there, sim);
    SeekerConfig cfg;
    cfg.guide = custom_guide ? std::move(custom_guide) : guide(sector, there, retry);
    cfg.root_sim = sim;
    cfg.log = log_;
    cfg.seed = n + 1;
    cfg.bodies = there.bodies();
    cfg.turns = there.turns();
    cfg.greed = kGreeds[static_cast<std::size_t>(n) % kGreeds.size()];
    cfg.parts = parts_map;
    const auto& sws = bridge_switches();
    const auto& pus = pushers();
    for (const auto& [body, part] : parts_map) {
        if (auto sit = sws.find(part.name); sit != sws.end()) cfg.switches[body] = sit->second;
        if (auto pit = pus.find(part.name); pit != pus.end()) cfg.pushers[body] = pit->second;
    }
    cfg.objective = std::move(objective);
    cfg.restless = std::move(restless);
    cfg.oscillators = std::move(oscs);
    cfg.turn = turn_;
    cfg.at_once = at_once_;
    cfg.pipeline = pipeline_;
    cfg.ways_cache = &fitted_ways_cache_;
    cfg.early_stop = early_stop();
    return std::make_unique<Seeker>(std::move(cfg));
}

bool Solver::direct_route_possible(
    int sector, const btk::runtime::State& there, const btk::runtime::State& start) {
    auto g = guide(sector, there, true);
    g->start_from(start.at, start.ball);
    const auto steps = g->steps(start.at, start.ball, std::numeric_limits<double>::infinity());
    if (steps.empty() || g->remaining(start.at, start.ball) >= kNowhere) return false;
    const auto& kinds = g->ways().kinds;
    for (const auto& st : steps) {
        const auto& sk = kinds[st.kind_id];
        const StepTag base = (sk.tag == StepTag::Grade) ? sk.inner_tag : sk.tag;
        if (base == StepTag::Push || base == StepTag::Ride ||
            base == StepTag::BlockedLaunch || base == StepTag::BlockedLift ||
            base == StepTag::Unknown) {
            return false;
        }
    }
    return true;
}

std::unique_ptr<Attempt> Solver::portfolio(
    int sector,
    const btk::runtime::State& there,
    const std::shared_ptr<PoolSim>& sim,
    int tries,
    int seeds,
    bool at_checkpoint) {
    const bool prev_aids_help = aids_help_;
    const bool prev_at_hand_help = pushers_at_hand_help_;
    aids_help_ = false;
    pushers_at_hand_help_ = false;

    auto pm = pending_mechanisms(sector, there, sim->state());
    const bool mode = terrain_search_;
    const bool aids_on = aids_;
    const bool at_hand_on = pushers_at_hand_;
    const auto mech_key = std::make_tuple(mode, aids_on, at_hand_on);
    const bool already_tried_mech = tried_mechs_.count(mech_key) > 0;
    bool tried_rolling = false;

    bool has_special_convoy = false;
    for (const auto& m : pm.pending) {
        if (std::holds_alternative<RideRaft>(m) ||
            std::holds_alternative<EscortChute>(m) ||
            std::holds_alternative<EscortConvoy>(m)) {
            has_special_convoy = true;
            break;
        }
    }

    if (!already_tried_mech && !pm.pending.empty() && tries >= 2 && !has_special_convoy &&
        direct_route_possible(sector, there, sim->state())) {
        tried_rolling = true;
        if (auto fast = try_direct(sector, there, sim, std::min(tries, kRetryTries))) {
            aids_help_ = prev_aids_help || aids_help_;
            pushers_at_hand_help_ = prev_at_hand_help || pushers_at_hand_help_;
            return fast;
        }
    }

    std::unique_ptr<Attempt> run;
    if (!already_tried_mech) {
        run = try_mechanisms(sector, there, sim, tries, at_checkpoint, &pm);
        tried_mechs_.insert(mech_key);
    }
    const bool local_aids_help = aids_help_;
    bool local_at_hand_help = pushers_at_hand_help_;
    aids_help_ = prev_aids_help || local_aids_help;
    pushers_at_hand_help_ = prev_at_hand_help || local_at_hand_help;
    if (run) return run;

    if (aids_on && !already_tried_mech) {
        if (local_aids_help) {
            aids_ = false;
            try {
                log_msg("  retry mechanisms without stack and arm aids");
                run = try_mechanisms(sector, there, sim, tries, at_checkpoint);
            } catch (...) {
                aids_ = true;
                throw;
            }
            aids_ = true;
            aids_help_ = prev_aids_help || local_aids_help;
            local_at_hand_help = local_at_hand_help || pushers_at_hand_help_;
            pushers_at_hand_help_ = prev_at_hand_help || local_at_hand_help;
            if (run) return run;
        }
        inline_no_aids_modes_.insert(mode);
    }

    if (!at_hand_on && !already_tried_mech) {
        if (local_at_hand_help) {
            if (!tried_rolling && tries >= 2) {
                tried_rolling = true;
                if (auto fast = try_direct(sector, there, sim, std::min(tries, kRetryTries))) {
                    return fast;
                }
            }
            pushers_at_hand_ = true;
            try {
                log_msg("  retry mechanisms pushing frames with the ball at hand");
                run = try_mechanisms(sector, there, sim, tries, at_checkpoint);
                if (!run && aids_on && local_aids_help) {
                    aids_ = false;
                    try {
                        log_msg("  retry mechanisms without aids pushing with the ball at hand");
                        run = try_mechanisms(sector, there, sim, tries, at_checkpoint);
                    } catch (...) {
                        aids_ = true;
                        throw;
                    }
                    aids_ = true;
                }
            } catch (...) {
                pushers_at_hand_ = false;
                throw;
            }
            pushers_at_hand_ = false;
            aids_help_ = prev_aids_help || local_aids_help;
            pushers_at_hand_help_ = prev_at_hand_help || local_at_hand_help;
            if (run) return run;
        }
        inline_at_hand_modes_.insert(mode);
    }

    if (!already_tried_mech) {
        if (auto mom = try_momentum(sector, there, sim, std::min(tries, kMomentumTries))) {
            return mom;
        }
    }

    const int goal_tries = goal_cap_.has_value() ? std::min(tries, *goal_cap_) : tries;
    const bool is_probe = goal_cap_.has_value() && goal_tries < tries;
    if (is_probe) probe_clipped_ = true;
    const bool use_lazy_seeds = seeds > 1 && (is_probe || goal_tries > kLazySeedAt);

    std::vector<std::unique_ptr<Seeker>> seekers;
    if (use_lazy_seeds) {
        seekers.push_back(make_seeker(sector, there, sim, 0));
    } else {
        // When both terrain probes ran out of trials, avoid spending the
        // full retry repeating the same prefix. Keep one seeker and the
        // requested node budget, but use the more goal-biased search.
        const int offset = seeds == 1 && probe_clipped_ && !is_probe ? 2 : 0;
        for (int n = 0; n < seeds; ++n)
            seekers.push_back(make_seeker(sector, there, sim, n + offset));
    }

    std::vector<ClimbHelix> helices_list;
    for (const auto& m : pm.pending) {
        if (std::holds_alternative<ClimbHelix>(m)) helices_list.push_back(std::get<ClimbHelix>(m));
    }
    std::unordered_set<SeekNode*> tried_hx;

    Seeker* selected = nullptr;
    auto close_others = [&]() {
        for (auto& sk : seekers) {
            if (sk && sk.get() != selected) sk->close();
        }
    };

    try {
        log_msg("== sector " + std::to_string(sector) + " as " + sim->state().ball + ": " +
                fmt_0f(seekers[0]->root()->left) + " to go");
        const auto& base_ways = seekers[0]->base_guide()->ways();
        const bool world_retry = base_ways.terrain_search && goal_tries > kWorldRetryAt && !base_ways.blockers.empty();
        const int first_budget = at_checkpoint
            ? std::min(goal_tries, kRetryTries)
            : (use_lazy_seeds && !is_probe
                ? std::min(goal_tries, kLazySeedAt)
                : (world_retry ? kWorldRetryAt : goal_tries));

        auto [winner, goal] = seek_in_turn(seekers, first_budget);
        if (!winner && !helices_list.empty()) {
            if (auto hx_run = finish_via_helix(sector, there, sim, seekers, helices_list, tries, tried_hx)) {
                close_others();
                return hx_run;
            }
        }
        if (!winner && at_checkpoint && !already_tried_mech) {
            for (auto& sk : seekers) sk->close();
            if (!tried_rolling) {
                if (auto rolling = retry_rolling(sector, there, sim, first_budget)) {
                    close_others();
                    return rolling;
                }
            }
            if (auto retry = retry_checkpoint(sector, sim, first_budget)) {
                close_others();
                return retry;
            }
        }
        if (!winner && use_lazy_seeds && !is_probe) {
            if (first_budget < std::min(goal_tries, kLazySeedAt)) {
                std::tie(winner, goal) = seek_in_turn(seekers, std::min(goal_tries, kLazySeedAt));
            }
            if (!winner && goal_tries > kLazySeedAt) {
                for (int n = 1; n < seeds; ++n) seekers.push_back(make_seeker(sector, there, sim, n));
            }
        }
        if (!winner && world_retry) {
            std::unordered_set<StateKey, StateKeyHash> tried_keys;
            for (int bcap : {kWorldRetryAt, 2 * kWorldRetryAt}) {
                if (bcap >= goal_tries) break;
                std::tie(winner, goal) = seek_in_turn(seekers, bcap);
                if (winner) break;
                if (auto rw = retry_world(sector, there, seekers, tried_keys)) {
                    close_others();
                    return rw;
                }
            }
        }
        if (!winner && !helices_list.empty()) {
            for (int hx_cap : {4000, 8000, 12000, 16000}) {
                if (hx_cap >= goal_tries) break;
                std::tie(winner, goal) = seek_in_turn(seekers, hx_cap);
                if (winner) break;
                if (auto hx_run = finish_via_helix(sector, there, sim, seekers, helices_list, tries, tried_hx)) {
                    close_others();
                    return hx_run;
                }
            }
        }
        if (!winner) {
            std::tie(winner, goal) = seek_in_turn(seekers, goal_tries);
        }
        if (!winner) {
            if (!helices_list.empty()) {
                if (auto hx_run = finish_via_helix(sector, there, sim, seekers, helices_list, tries, tried_hx)) {
                    close_others();
                    return hx_run;
                }
            }
            double best_l = std::numeric_limits<double>::infinity();
            for (auto& sk : seekers) {
                double ml = std::numeric_limits<double>::infinity();
                for (const auto& [_, n] : sk->nodes()) ml = std::min(ml, n->left);
                if (!winner || ml < best_l) { best_l = ml; winner = sk.get(); }
            }
        }
        if (seekers.size() > 1 && winner) {
            log_msg("  of " + std::to_string(seekers.size()) + " searches, seed " +
                    std::to_string(winner->seed()) + ": " + std::to_string(winner->tries) + " tries");
        }
        selected = winner;
        std::unique_ptr<Seeker> owned_winner;
        for (auto& sk : seekers) {
            if (sk.get() == selected) { owned_winner = std::move(sk); break; }
        }
        close_others();
        auto att = std::make_unique<Attempt>();
        att->seeker = std::move(owned_winner);
        att->goal = goal;
        return att;
    } catch (...) {
        close_others();
        throw;
    }
}

std::unique_ptr<Attempt> Solver::try_direct(
    int sector, const btk::runtime::State& there, const std::shared_ptr<PoolSim>& sim, int tries) {
    if (tries <= 0) return nullptr;
    auto att = std::make_unique<Attempt>();
    att->seeker = make_seeker(sector, there, sim, 0);
    try {
        log_msg("== sector " + std::to_string(sector) + " as " + sim->state().ball + ": " +
                fmt_0f(att->seeker->root()->left) + " to go (direct)");
        att->goal = att->seeker->seek(tries);
        if (att->goal != nullptr) return att;
        att->close();
    } catch (...) {
        att->close();
        throw;
    }
    return retry_rolling(sector, there, sim, tries);
}

std::unique_ptr<Attempt> Solver::try_momentum(
    int sector, const btk::runtime::State& there, const std::shared_ptr<PoolSim>& sim, int tries) {
    if (sim->state().ball != "Stone" || tries <= 0) return nullptr;
    auto mom_ways = ways(there)->with_momentum();
    if (!mom_ways.has_value()) return nullptr;
    auto mw = std::make_shared<Ways>(std::move(*mom_ways));
    const auto goal_pt = ground().marks.at(goals()[static_cast<std::size_t>(sector - 1)]);
    auto g = std::make_shared<Guide>(mw, goal_pt);
    auto att = std::make_unique<Attempt>();
    att->seeker = make_seeker(sector, there, sim, 0, false, g);
    try {
        bool uses_mom = false;
        const auto& kinds = mw->kinds;
        for (const auto& st : g->steps(sim->state().at, sim->state().ball, std::numeric_limits<double>::infinity())) {
            if (kinds[st.kind_id].tag == StepTag::Momentum) { uses_mom = true; break; }
        }
        if (!uses_mom) { att->close(); return nullptr; }
        log_msg("== sector " + std::to_string(sector) + " as " + sim->state().ball + ": looking for a run-up");
        att->goal = att->seeker->seek(tries);
        if (att->goal != nullptr) return att;
        att->close();
        return nullptr;
    } catch (...) {
        att->close();
        throw;
    }
}

std::pair<Seeker*, SeekNode*> Solver::seek_in_turn(
    std::vector<std::unique_ptr<Seeker>>& seekers, int tries) {
    while (true) {
        bool any = false;
        for (auto& sk : seekers) {
            if (sk->tries < tries && sk->has_queue()) {
                any = true;
                if (SeekNode* came = sk->seek(std::min(tries, sk->tries + kPortfolioSlice))) {
                    return {sk.get(), came};
                }
            }
        }
        if (!any) return {nullptr, nullptr};
    }
}

std::unique_ptr<Attempt> Solver::retry_world(
    int sector,
    const btk::runtime::State& there,
    std::vector<std::unique_ptr<Seeker>>& seekers,
    std::unordered_set<StateKey, StateKeyHash>& tried) {
    struct Cand { int opened; SeekNode* node; Seeker* parent; };
    std::vector<Cand> cands;
    for (auto& sk : seekers) {
        std::set<int> blockers;
        const auto& bnames = sk->base_guide()->ways().blockers;
        for (const auto& [b, p] : sk->parts()) {
            if (bnames.count(p.name)) blockers.insert(b);
        }
        for (const auto& [_, node] : sk->nodes()) {
            if (tried.count(node->key) || std::abs(node->state.velocity.y) >= 0.05) continue;
            int opened = 0;
            for (const auto& me : node->key.moved.entries) {
                if (blockers.count(me.body) && me.tag != MovedEntry::Tag::Gone) ++opened;
            }
            if (opened > 0) cands.push_back({opened, node, sk.get()});
        }
    }
    if (cands.empty()) return nullptr;
    auto best_it = std::min_element(cands.begin(), cands.end(), [](const Cand& a, const Cand& b) {
        if (a.opened != b.opened) return a.opened > b.opened;
        if (a.node->left != b.node->left) return a.node->left < b.node->left;
        return a.node->state.frame < b.node->state.frame;
    });
    tried.insert(best_it->node->key);
    auto branch = best_it->parent->sim_of_node(best_it->node)->fork();
    auto gbook = std::make_shared<Book>();
    gbook->ground_bias = true;
    const auto& base = best_it->parent->base_guide();
    auto g = std::make_shared<Guide>(base->shared_ways(), base->goal(), gbook, base->flight_doubt());

    int total_prior = 0;
    for (const auto& sk : seekers) total_prior += sk->tries;
    auto att = std::make_unique<Attempt>();
    try {
        att->seeker = make_seeker(sector, there, branch, best_it->parent->seed() - 1, false, g);
        att->approach = node_commands(best_it->node);
        att->approach_labels = node_labels(best_it->node);
        att->entry = branch;
        att->prior_tries = total_prior;
        log_msg("  retry from a state with moved obstacles");
        att->goal = att->seeker->seek(kRetryTries);
        if (att->goal != nullptr) return att;
        att->close();
        return nullptr;
    } catch (...) {
        if (att->entry) att->close();
        else branch->close();
        throw;
    }
}

std::unique_ptr<Attempt> Solver::retry_rolling(
    int sector, const btk::runtime::State& there, const std::shared_ptr<PoolSim>& sim, int tries) {
    log_msg("  retry from the rolling checkpoint without the estimated flight penalty");
    auto att = std::make_unique<Attempt>();
    att->seeker = make_seeker(sector, there, sim, 0, true);
    try {
        att->goal = att->seeker->seek(tries);
        if (att->goal != nullptr) return att;
        att->close();
        return nullptr;
    } catch (...) {
        att->close();
        throw;
    }
}

std::unique_ptr<Attempt> Solver::retry_checkpoint(
    int sector, const std::shared_ptr<PoolSim>& sim, int tries) {
    const auto cp = ground().marks.at(goals()[static_cast<std::size_t>(sector - 2)]);
    std::vector<std::string> approach{"steer " + std::to_string(kStopFrames) + " 0 " + fmt_g(cp.x) + "," + fmt_g(cp.z)};
    const auto before = sim->state();
    auto settled = sim->fork();
    auto moved_on = [&]() {
        const auto& st = settled->state();
        return st.deaths != before.deaths || st.checkpoints != before.checkpoints || st.finished;
    };
    try {
        settled->run(approach[0]);
        const int wait = before.frame + kSwapFrames - settled->state().frame;
        if (wait > 0 && !moved_on()) {
            approach.push_back("step " + std::to_string(wait) + " 0");
            settled->run(approach.back());
        }
        if (moved_on() || settled->state().ball.empty()) {
            settled->close();
            return nullptr;
        }
        log_msg("  retry from the settled checkpoint without the estimated flight penalty");
        auto att = std::make_unique<Attempt>();
        att->seeker = make_seeker(sector, bodies_of(settled), settled, 0, true);
        att->approach = std::move(approach);
        att->approach_labels = {"settle at checkpoint"};
        att->entry = settled;
        att->goal = att->seeker->seek(tries);
        if (att->goal != nullptr) return att;
        att->close();
        return nullptr;
    } catch (...) {
        settled->close();
        throw;
    }
}

btk::runtime::State Solver::bodies_of(const std::shared_ptr<PoolSim>& sim) {
    auto ahead = sim->fork();
    const int until = sim->state().frame + kSwapFrames;
    try {
        while (ahead->state().frame < until && !ahead->state().finished) {
            ahead->step(until - ahead->state().frame, 0);
        }
        auto st = ahead->state();
        ahead->close();
        return st;
    } catch (...) {
        ahead->close();
        throw;
    }
}

btk::runtime::State Solver::replay(
    const Solution& sol, int first, std::vector<btk::runtime::State>* states_out,
    const std::optional<std::filesystem::path>& physics_log) {
    const auto all = sol.commands();
    std::vector<std::string> cmds;
    if (all.size() > sol.opening.size()) {
        cmds.assign(all.begin() + static_cast<std::ptrdiff_t>(sol.opening.size()), all.end());
    }
    return replay_route(nmo_, game_, level_path_, work_ / "replay", first, start_ball(), cmds, states_out, physics_log);
}

btk::runtime::State replay_route(
    const btk::core::Nmo& nmo,
    const std::filesystem::path& game,
    const std::filesystem::path& level_nmo,
    const std::filesystem::path& work,
    int first,
    std::string_view start_ball,
    const std::vector<std::string>& commands,
    std::vector<btk::runtime::State>* states_out,
    const std::optional<std::filesystem::path>& physics_log) {
    // Use a fresh non-checkpoint world. Pool mode cannot record a physics
    // log and would repeat the same backend assumptions as the search.
    (void)work;
    auto result = btk::runtime::replay_control_commands(
        nmo, game, level_nmo, commands, first, start_ball, true, physics_log, states_out);
    if (result.exit_code != 0) throw std::runtime_error("independent control replay failed");
    return result.final_state;
}

} // namespace btk::autoplay
