#include "btk/autoplay/solve.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_set>
#include <utility>
#include <vector>

namespace btk::autoplay {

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
           state.energy == fs.energy &&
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
// Solver construction
// ---------------------------------------------------------------------------

static std::filesystem::path resolve_level_path(const SolverConfig& cfg) {
    if (!cfg.level_nmo.empty() || !cfg.official_level) return cfg.level_nmo;
    char fname[32];
    std::snprintf(fname, sizeof(fname), "Level_%02d.NMO", *cfg.official_level);
    return cfg.game / "3D Entities" / "Level" / fname;
}

Solver::Solver(SolverConfig cfg)
    : level_(std::move(cfg.nmo), cfg.game, resolve_level_path(cfg), cfg.work),
      official_level_(cfg.official_level),
      start_ball_override_(std::move(cfg.start_ball)),
      work_(std::move(cfg.work)),
      log_(std::move(cfg.log)),
      workers_(std::max(1, cfg.workers)),
      turn_(cfg.turn.value_or(cfg.workers > 8 ? std::max(kDefaultTurn, cfg.workers / 2) : kDefaultTurn)),
      at_once_(cfg.at_once.value_or(cfg.workers > 8 ? std::max(kDefaultAtOnce, cfg.workers * 4) : kDefaultAtOnce)),
      pipeline_(cfg.pipeline.value_or(cfg.workers > 8)),
      mode_(cfg.mode),
      sector_beam_(std::max(1, cfg.sector_beam)),
      book_(std::make_shared<Book>(cfg.book_path)) {}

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

bool Solver::early_stop() {
    if (!early_stop_cache_.has_value()) {
        early_stop_cache_ = btk::runtime::supports_steer_early_stop(level_.nmo());
    }
    return *early_stop_cache_;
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
    return PoolSim::start(level_.nmo(), level_.game(), level_path(), work_, sector, ball, workers_);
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
    return replay_route(level_.nmo(), level_.game(), level_path(), work_ / "replay", first, start_ball(), cmds, states_out, physics_log);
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
