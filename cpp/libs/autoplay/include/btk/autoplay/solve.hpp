#pragma once

#include "btk/autoplay/book.hpp"
#include "btk/autoplay/guide.hpp"
#include "btk/autoplay/modules.hpp"
#include "btk/autoplay/pool.hpp"
#include "btk/autoplay/regions.hpp"
#include "btk/autoplay/seek.hpp"
#include "btk/autoplay/seek_objectives.hpp"
#include "btk/autoplay/space.hpp"
#include "btk/autoplay/terrain.hpp"
#include "btk/core/nmo.hpp"
#include "btk/core/types.hpp"
#include "btk/extract/scene.hpp"
#include "btk/runtime/control.hpp"

#include <array>
#include <deque>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace btk::autoplay {

// Solver constants (matching ballance/autoplay/solve.py)
inline constexpr int kSwapFrames = 100;
inline constexpr int kStopFrames = 150;
inline constexpr int kRaceTries = 1500;
inline constexpr int kMaxRaceTries = 4500;
inline constexpr std::array<double, 5> kGreeds = {2.5, 1.8, 3.5, 1.4, 5.0};
inline constexpr int kRaces = 2;
inline constexpr int kRaceGain = 15;
inline constexpr int kPortfolioSlice = 400;
inline constexpr int kRetryTries = 3 * kPortfolioSlice;
inline constexpr int kLazySeedAt = 2 * kRetryTries;
inline constexpr int kTerrainProbeTries = 2 * kRetryTries;
inline constexpr int kWorldRetryAt = 3 * kRetryTries;
inline constexpr double kRegularCostRatio = 3.0;
inline constexpr int kSwitchTries = 8000;
inline constexpr int kWeightTries = 2100;
inline constexpr int kPusherTries = 4600;
inline constexpr double kGoalReach = 6.0;
inline constexpr double kArmReach = 4.0;
inline constexpr int kBridgeTries = 4800;
inline constexpr int kClearAgain = 2;
inline constexpr double kNowhereGain = 5.0;
inline constexpr double kNowhereLost = 0.9;
inline constexpr int kLiftTries = 12000;
inline constexpr double kLiftWallOut = 11.0;
inline constexpr double kLiftGateOut = 13.0;
inline constexpr int kMomentumTries = 3600;
inline constexpr int kReturnTries = 2600;
inline constexpr int kStackTries = 5600;
inline constexpr int kSureOf = 12;
inline constexpr double kSamePart = 3.0;
inline constexpr double kCarryoverGap = 300.0;

struct Leg {
    int sector = 1;
    std::string ball;
    std::vector<std::string> commands;
    std::vector<std::string> labels;
    int frames = 0;
    int tries = 0;
    double seconds = 0.0;
    int found = 0;
    int raced = 0;
    std::optional<int> sure;
};

struct Solution {
    std::filesystem::path level_nmo;
    std::optional<int> official_level;
    std::vector<std::string> opening;
    std::vector<Leg> legs;
    bool finished = false;
    std::vector<int> missed;
    int frame = 0;
    std::optional<btk::runtime::State> final_state;

    std::vector<std::string> commands() const;
    bool matches_replay(const btk::runtime::State& state) const noexcept;
};

struct SolverConfig {
    btk::core::Nmo nmo;
    std::filesystem::path game;
    std::filesystem::path level_nmo;
    std::optional<int> official_level; // 1..13 if solving a retail level
    std::optional<std::string> start_ball;
    std::filesystem::path work;
    std::optional<std::filesystem::path> book_path;
    std::function<void(const std::string&)> log;
    int workers = 4;
    std::optional<int> turn;
    std::optional<int> at_once;
    std::optional<bool> pipeline;
    int sector_beam = 1;
};

struct SolveOptions {
    int tries = 20000;
    int first = 1;
    std::optional<int> last;
    bool on = false;
    bool shorten = true;
    bool sure = true;
    bool race = true;
    int again_times = 1;
    int seeds = 1;
    std::optional<int> sector_beam;
};

struct MarkerInfo {
    std::string id;
    std::string kind; // "checkpoint" or "finish"
    btk::core::Vec3d target{};
    int sector = 1;
};

struct Attempt {
    std::unique_ptr<Seeker> seeker;
    SeekNode* goal = nullptr;
    std::vector<SeekNode*> extra_goals;
    std::vector<std::string> approach;
    std::vector<std::string> approach_labels;
    std::shared_ptr<PoolSim> entry;
    int prior_tries = 0;

    void close();
    std::shared_ptr<PoolSim> take_game();
    std::shared_ptr<PoolSim> take_goal_game(SeekNode* node);
};

struct SectorCandidate {
    std::vector<Leg> legs;
    std::shared_ptr<PoolSim> sim;
    int frame = 0;
    bool finished = false;
    btk::runtime::State final_state;

    void close();
};

struct MechanismSearch {
    std::string part;
    std::string kind;
    std::shared_ptr<Ways> ways;
    std::vector<Objective> actions;
    int limit = 0;
    double flight_doubt = kFlightDoubt;
};

class Solver {
public:
    explicit Solver(SolverConfig cfg);

    const std::filesystem::path& level_path() const noexcept { return level_path_; }
    std::string start_ball() const;

    const std::vector<btk::extract::SceneObject>& scene();
    const std::vector<btk::extract::SceneObject>& parts();
    const std::vector<FanField>& fans();
    const std::map<std::string, BridgeSwitch>& bridge_switches();
    const std::map<std::string, Pusher>& pushers();
    const std::map<std::string, std::pair<double, double>>& stack_axes();
    const Terrain& ground();
    const std::shared_ptr<Ways>& static_ways();
    const std::map<std::string, btk::core::Vec3d>& trafos();
    const std::vector<MarkerInfo>& markers();
    const std::vector<std::string>& goals();

    std::map<int, btk::extract::SceneObject> loose(const btk::runtime::State& state);
    std::shared_ptr<Ways> ways(const btk::runtime::State& state);
    std::shared_ptr<Guide> guide(int sector, const btk::runtime::State& state, bool retry = false);

    std::unique_ptr<Seeker> prepare_sector_seeker(int sector, const std::shared_ptr<PoolSim>& sim, int seed) {
        terrain_search_ = needs_material_change(sector, sim);
        return make_seeker(sector, bodies_of(sim), sim, seed - 1);
    }
    Solution solve(const SolveOptions& opts = {});
    btk::runtime::State replay(
        const Solution& sol,
        int first = 1,
        std::vector<btk::runtime::State>* states_out = nullptr,
        const std::optional<std::filesystem::path>& physics_log = std::nullopt);

private:
    void log_msg(const std::string& msg) const;
    bool early_stop();
    std::shared_ptr<Guide> static_guide(int sector);
    const SectorBallPlan* ball_plan(std::optional<int> min_sector = std::nullopt);
    std::optional<std::set<int>> sector_goal_balls(int sector);
    bool needs_material_change(int sector, const std::shared_ptr<PoolSim>& sim);
    std::shared_ptr<PoolSim> start_sim(int sector, std::string_view ball);
    std::optional<std::pair<double, double>> next_sector_dir(
        int sector, const btk::runtime::State* state = nullptr);

    Solution solve_sector_beam(
        Solution solution,
        std::shared_ptr<PoolSim> sim,
        const std::string& ball,
        int first,
        int end,
        int beam_width,
        const SolveOptions& opts);
    std::vector<SectorCandidate> backtrack_sector_ball(
        int sector,
        const SectorCandidate& prev_entry,
        const std::set<std::string>& tried_balls,
        int keep_k,
        const std::optional<std::pair<double, double>>& next_dir,
        const SolveOptions& opts);

    bool prefer_regular(int sector, const std::shared_ptr<PoolSim>& sim);

    template <typename Fn>
    auto with_terrain_fallback(
        int sector,
        const std::shared_ptr<PoolSim>& sim,
        bool at_checkpoint,
        Fn&& search,
        std::optional<int> probe_tries = std::nullopt);

    std::unique_ptr<Attempt> run_sector_attempt(
        int sector,
        const btk::runtime::State& there,
        const std::shared_ptr<PoolSim>& sim,
        int tries,
        int seeds,
        int again,
        bool at_checkpoint);

    static SeekNode* race_goal(Attempt& attempt, bool do_race);

    std::vector<std::pair<Leg, std::shared_ptr<PoolSim>>> transplant_leg_candidates(
        int sector,
        const std::shared_ptr<PoolSim>& sim,
        const std::vector<std::pair<Leg, btk::runtime::State>>& templates,
        int keep_k,
        const std::optional<std::pair<double, double>>& next_dir,
        bool do_sure);

    std::vector<std::pair<Leg, std::shared_ptr<PoolSim>>> find_leg_candidates(
        int sector,
        const std::shared_ptr<PoolSim>& sim,
        bool at_checkpoint,
        int keep_k,
        const std::optional<std::pair<double, double>>& next_dir,
        const SolveOptions& opts);

    std::vector<std::pair<Leg, std::shared_ptr<PoolSim>>> search_leg_many(
        int sector,
        const std::shared_ptr<PoolSim>& sim,
        bool at_checkpoint,
        int keep_k,
        const std::optional<std::pair<double, double>>& next_dir,
        const SolveOptions& opts);

    std::vector<std::pair<Leg, SeekNode*>> make_legs(
        int sector,
        const btk::runtime::State& start,
        Attempt& attempt,
        bool do_race,
        bool do_shorten,
        int keep_k,
        const std::optional<std::pair<double, double>>& next_dir);

    std::optional<std::pair<Leg, std::shared_ptr<PoolSim>>> find_leg(
        int sector,
        const std::shared_ptr<PoolSim>& sim,
        bool at_checkpoint,
        const SolveOptions& opts);

    std::optional<std::pair<Leg, std::shared_ptr<PoolSim>>> search_leg(
        int sector,
        const std::shared_ptr<PoolSim>& sim,
        bool at_checkpoint,
        const SolveOptions& opts);

    Leg make_leg(
        int sector,
        const btk::runtime::State& start,
        Attempt& attempt,
        bool do_race,
        bool do_shorten);

    void report_failure(const Seeker& seeker, std::optional<int> sector = std::nullopt);

    std::pair<std::set<int>, std::map<int, OscillatorInfo>> idle_motion(
        int sector, const btk::runtime::State& there, const std::shared_ptr<PoolSim>& sim);

    std::unique_ptr<Seeker> make_seeker(
        int sector,
        const btk::runtime::State& there,
        const std::shared_ptr<PoolSim>& sim,
        int n,
        bool retry = false,
        std::shared_ptr<Guide> custom_guide = nullptr,
        std::optional<Objective> objective = std::nullopt);

    bool direct_route_possible(
        int sector, const btk::runtime::State& there, const btk::runtime::State& start);

    std::unique_ptr<Attempt> portfolio(
        int sector,
        const btk::runtime::State& there,
        const std::shared_ptr<PoolSim>& sim,
        int tries,
        int seeds,
        bool at_checkpoint);

    std::unique_ptr<Attempt> try_direct(
        int sector, const btk::runtime::State& there, const std::shared_ptr<PoolSim>& sim, int tries);
    std::unique_ptr<Attempt> try_momentum(
        int sector, const btk::runtime::State& there, const std::shared_ptr<PoolSim>& sim, int tries);
    static std::pair<Seeker*, SeekNode*> seek_in_turn(
        std::vector<std::unique_ptr<Seeker>>& seekers, int tries);
    std::unique_ptr<Attempt> retry_world(
        int sector,
        const btk::runtime::State& there,
        std::vector<std::unique_ptr<Seeker>>& seekers,
        std::unordered_set<StateKey, StateKeyHash>& tried);
    std::unique_ptr<Attempt> retry_rolling(
        int sector, const btk::runtime::State& there, const std::shared_ptr<PoolSim>& sim, int tries);
    std::unique_ptr<Attempt> retry_checkpoint(
        int sector, const std::shared_ptr<PoolSim>& sim, int tries);
    btk::runtime::State bodies_of(const std::shared_ptr<PoolSim>& sim);

    // Mechanisms (implemented in solve_mechanisms.cpp)
    static SlidePusher fit_pusher(const SlidePusher& slide, const Ways& ways);
    static SlidePusher pusher_ball(
        const SlidePusher& slide, const std::shared_ptr<Ways>& ways,
        const btk::runtime::State& start, btk::core::Vec3d goal);
    static std::string mechanism_module(const Objective& obj);
    static std::optional<std::string> pick_heavy_ball(
        const std::shared_ptr<Ways>& ways,
        const btk::runtime::State& start,
        btk::core::Vec3d approach,
        double stone_bias = 40.0);

    std::vector<ClearFan> fan_blockers(
        const btk::runtime::State& there,
        const btk::runtime::State& start,
        const std::map<int, btk::extract::SceneObject>& loose_map,
        const std::shared_ptr<Ways>& ways);
    std::vector<FlipFlaps> flaps(
        const btk::runtime::State& there,
        const btk::runtime::State& start,
        const std::map<int, btk::extract::SceneObject>& loose_map,
        const std::shared_ptr<Ways>& ways);
    std::vector<TipSeesaw> seesaws(
        int sector,
        const btk::runtime::State& there,
        const btk::runtime::State& start,
        const std::map<int, btk::extract::SceneObject>& loose_map,
        const std::shared_ptr<Ways>& ways,
        const std::vector<std::pair<btk::core::Vec3d, std::optional<std::string>>>* targets = nullptr);
    static std::vector<RaiseLift> lifts(
        const btk::runtime::State& there,
        const std::map<int, btk::extract::SceneObject>& loose_map,
        const Ways& ways);
    static std::optional<btk::core::Vec3d> arm_paddle(
        btk::core::Vec3d hinge,
        const Ways& ways,
        const std::map<int, btk::extract::SceneObject>& loose_map);
    std::vector<DropBridge> drop_bridges(
        const btk::runtime::State& there,
        const btk::runtime::State& start,
        const std::map<int, btk::extract::SceneObject>& loose_map,
        const std::shared_ptr<Ways>& ways);
    std::vector<Objective> order_mechanisms(
        const btk::runtime::State& there,
        const btk::runtime::State& start,
        const std::vector<Objective>& mechanisms);

    struct PendingMechanisms {
        std::deque<Objective> pending;
        std::vector<LowerStack> stacks;
        std::vector<ReachFloor> crates;
    };
    PendingMechanisms pending_mechanisms(
        int sector, const btk::runtime::State& there, const btk::runtime::State& start);
    static std::vector<LowerStack> stacks_before_mechanisms(
        const std::shared_ptr<Ways>& ways,
        const btk::runtime::State& start,
        const std::vector<Objective>& mechanisms,
        const std::vector<LowerStack>& stacks);
    void filter_on_route(
        int sector,
        const btk::runtime::State& there,
        const btk::runtime::State& start,
        std::vector<Objective>& mechanisms,
        std::vector<LowerStack>& stacks);
    bool checkpoint_entry_lost(const btk::runtime::State& before, const btk::runtime::State& after);
    std::unique_ptr<Attempt> try_mechanisms(
        int sector,
        const btk::runtime::State& there,
        const std::shared_ptr<PoolSim>& sim,
        int tries,
        bool at_checkpoint,
        const PendingMechanisms* prepared = nullptr);
    void prune_bypassed_stacks(
        int sector,
        const btk::runtime::State& there,
        const std::shared_ptr<PoolSim>& entry,
        std::deque<Objective>& pending,
        const LowerStack* cleared_stack = nullptr);
    std::optional<FlipFlaps> return_flap(
        const FlipFlaps& flap,
        const btk::runtime::State& there,
        const std::shared_ptr<PoolSim>& entry,
        int sector);
    static std::string mechanism_name(const Objective& obj);
    static bool got_nowhere(const Seeker& seeker);
    MechanismSearch mechanism_search(
        const Objective& objective,
        const btk::runtime::State& there,
        const btk::runtime::State& start);
    std::vector<LowerStack> stacks_of(
        const btk::runtime::State& state,
        const std::map<int, btk::extract::SceneObject>& loose_map);
    std::vector<ReachFloor> crate_approaches(
        int sector, const btk::runtime::State& state, const btk::runtime::State& start);
    static bool stack_far_blocked(const LowerStack& stack, const Ways& ways);
    static std::vector<LowerStack> stack_actions(
        const LowerStack& stack, const std::shared_ptr<Ways>& ways, const btk::runtime::State& state);
    static std::optional<std::vector<std::array<double, 4>>> stack_retreats(
        const LowerStack& stack, const Ways& ways);
    static DropBridge fit_drop_bridge(const DropBridge& bridge, const Ways& ways);
    static std::optional<std::pair<double, double>> lift_exit(const RaiseLift& lift, const Ways& ways);
    static bool stack_runout(const LowerStack& stack, const Ways& ways);
    static bool target_unreachable(
        const std::shared_ptr<Ways>& ways,
        btk::core::Vec3d goal,
        const btk::runtime::State& state,
        const std::optional<std::string>& goal_ball = std::nullopt,
        double flight_doubt = kFlightDoubt);
    static bool mechanism_unreachable(Guide& guide, const btk::runtime::State& state);
    static bool unreachable_return(const Seeker& seeker, Guide& guide, const btk::runtime::State& state);
    static ReachFloor pusher_exit(
        const SlidePusher& slide, btk::core::Vec3d onward, std::optional<std::string> ball = std::nullopt);
    static ReachFloor bridge_entry(
        const PressSwitch& press, btk::core::Vec3d onward, const std::string& ball);
    static std::vector<Objective> mechanism_actions(
        const Objective& objective,
        const btk::runtime::State& there,
        const Ways* ways = nullptr);

    // Special closed-loop mechanisms (implemented in solve_specials.cpp)
    std::vector<SurfBall> surf_balls(
        const btk::runtime::State& there,
        const std::map<int, btk::extract::SceneObject>& loose_map,
        const Ways& ways);
    std::vector<ClimbHelix> helices(
        int sector, const btk::runtime::State& start, const Ways& ways);
    std::vector<RideRaft> rafts(
        int sector, const btk::runtime::State& there, const btk::runtime::State& start, const Ways& ways);
    std::vector<EscortChute> escort_chutes(
        int sector, const btk::runtime::State& there, const btk::runtime::State& start, const Ways& ways);
    std::vector<EscortConvoy> escort_convoys(
        int sector, const btk::runtime::State& there, const btk::runtime::State& start, const Ways& ways);
    std::optional<std::pair<std::vector<std::string>, std::shared_ptr<PoolSim>>> run_surf(
        const SurfBall& obj, const std::shared_ptr<PoolSim>& sim);
    std::optional<std::pair<std::vector<std::string>, std::shared_ptr<PoolSim>>> run_helix(
        const ClimbHelix& obj, const std::shared_ptr<PoolSim>& sim);
    std::optional<std::pair<std::vector<std::string>, std::shared_ptr<PoolSim>>> run_raft(
        const RideRaft& obj, const std::shared_ptr<PoolSim>& sim);
    std::optional<std::pair<std::vector<std::string>, std::shared_ptr<PoolSim>>> run_escort(
        const EscortChute& obj, const std::shared_ptr<PoolSim>& sim);
    std::optional<std::pair<std::vector<std::string>, std::shared_ptr<PoolSim>>> run_convoy(
        const EscortConvoy& obj, const std::shared_ptr<PoolSim>& sim);
    std::unique_ptr<Attempt> finish_via_helix(
        int sector,
        const btk::runtime::State& there,
        const std::shared_ptr<PoolSim>& sim,
        std::vector<std::unique_ptr<Seeker>>& seekers,
        const std::vector<ClimbHelix>& helices_list,
        int tries,
        std::unordered_set<SeekNode*>& tried);

    btk::core::Nmo nmo_;
    std::filesystem::path game_;
    std::filesystem::path level_path_;
    std::optional<int> official_level_;
    std::optional<std::string> start_ball_override_;
    std::filesystem::path work_;
    std::function<void(const std::string&)> log_;
    int workers_ = 4;
    int turn_ = kDefaultTurn;
    int at_once_ = kDefaultAtOnce;
    bool pipeline_ = false;
    int sector_beam_ = 1;
    std::shared_ptr<Book> book_;

    // Lazy cached static level analysis
    std::optional<std::vector<btk::extract::SceneObject>> scene_cache_;
    std::optional<std::vector<btk::extract::SceneObject>> parts_cache_;
    std::optional<std::vector<FanField>> fans_cache_;
    std::optional<std::map<std::string, BridgeSwitch>> switches_cache_;
    std::optional<std::map<std::string, Pusher>> pushers_cache_;
    std::optional<std::map<std::string, std::pair<double, double>>> stack_axes_cache_;
    std::optional<bool> early_stop_cache_;
    std::optional<Terrain> ground_cache_;
    std::shared_ptr<Ways> static_ways_cache_;
    std::optional<std::map<std::string, btk::core::Vec3d>> trafos_cache_;
    std::optional<std::vector<MarkerInfo>> markers_cache_;
    std::optional<std::vector<std::string>> goals_cache_;

    std::map<std::set<std::string>, std::shared_ptr<Ways>> ways_cache_;
    std::map<std::set<std::string>, std::shared_ptr<Ways>> regular_ways_cache_;
    WaysCacheMap fitted_ways_cache_;
    std::map<std::pair<int, std::set<int>>, std::pair<std::set<int>, std::map<int, OscillatorInfo>>> idle_cache_;
    std::map<int, std::optional<std::set<int>>> goal_balls_cache_;
    std::map<int, std::set<int>> goal_ball_overrides_;
    std::optional<SectorBallPlan> ball_plan_cache_;
    int ball_plan_min_sector_ = 9999;
    int dp_min_sector_ = 1;
    bool multi_sector_ = false;
    std::map<int, std::shared_ptr<Guide>> static_guides_;
    std::map<std::pair<int, std::string>, std::vector<std::pair<Leg, btk::runtime::State>>> sector_templates_;

    bool terrain_search_ = true;
    bool pushers_at_hand_ = false;
    bool pushers_at_hand_help_ = false;
    bool aids_ = false;
    bool aids_help_ = false;
    std::set<bool> inline_no_aids_modes_;
    std::set<bool> inline_at_hand_modes_;
    std::set<std::tuple<bool, bool, bool>> tried_mechs_;
    std::optional<int> goal_cap_;
    bool probe_clipped_ = false;
};

btk::runtime::State replay_route(
    const btk::core::Nmo& nmo,
    const std::filesystem::path& game,
    const std::filesystem::path& level_nmo,
    const std::filesystem::path& work,
    int first,
    std::string_view start_ball,
    const std::vector<std::string>& commands,
    std::vector<btk::runtime::State>* states_out = nullptr,
    const std::optional<std::filesystem::path>& physics_log = std::nullopt);

} // namespace btk::autoplay
