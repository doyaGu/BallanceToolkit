#pragma once

#include "btk/autoplay/guide.hpp"
#include "btk/autoplay/rewards.hpp"
#include "btk/autoplay/modules.hpp"
#include "btk/autoplay/pool.hpp"
#include "btk/autoplay/seek_objectives.hpp"
#include "btk/autoplay/steer.hpp"
#include "btk/autoplay/tas.hpp"
#include "btk/autoplay/terrain.hpp"
#include "btk/core/flat_map.hpp"
#include "btk/core/types.hpp"
#include "btk/extract/scene.hpp"
#include "btk/runtime/control.hpp"

#include <array>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <queue>
#include <random>
#include <set>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace btk::autoplay {

// Search constants (matching ballance/autoplay/seek.py)
inline constexpr double kSeekCellXZ = 2.0;
inline constexpr double kSeekCellY = 2.5;
inline constexpr double kFramesACell = 4.0;
inline constexpr double kDefaultGreed = 2.5;
inline constexpr double kAgainCost = 120.0;
inline constexpr double kLostCost = 40.0;
inline constexpr int kBetterFrames = 10;
inline constexpr int kMaxLiveSims = 320;
inline constexpr int kAnchorEvery = 5;
inline constexpr int kDefaultTurn = 4;
inline constexpr double kWaitPathNear = 10.0;
inline constexpr int kWaitFrames = 500;
inline constexpr double kSlowest = 0.1;
inline constexpr int kSpareFrames = 120;
inline constexpr int kLiftWait = 100;
inline constexpr std::array<double, 3> kLiftClearance{1.7, 2.5, 3.4};
inline constexpr double kTailCells = 45.0;
inline constexpr double kMovedDist = 1.0;
inline constexpr double kTurnedThresh = 0.35;
inline constexpr double kStirPos = 0.1;
inline constexpr double kStirTurn = 0.02;
inline constexpr int kWanders = 6;
inline constexpr std::size_t kMaxGuides = 128;
inline constexpr double kGoneDrop = 15.0;
inline constexpr double kEarlyStopDrop = 28.0;
inline constexpr int kEarlyStopStall = 65;
inline constexpr int kDriveFirstMaxTriggers = 10;
inline constexpr double kDriveFirstAdvance = 50.0;
inline constexpr double kRestlessDist = 0.3;
inline constexpr int kIdleFrames = 600;
inline constexpr int kIdleStep = 30;
inline constexpr double kOscSpan = 1.5;
inline constexpr double kOscTravel = 1.3;
inline constexpr double kPhaseNear = 22.0;
inline constexpr int kPhaseBodies = 2;
inline constexpr double kFastAligned = 0.30;
inline constexpr double kSpeedBetter = 0.08;
inline constexpr int kFastFrameMargin = 180;
inline constexpr double kDynamicAhead = 24.0;
inline constexpr double kSupportLo = -1.0;
inline constexpr double kSupportHi = 5.0;
inline constexpr int kSettleStep = 30;
inline constexpr int kMaxSettles = 12;
inline constexpr double kInTrafoHoriz = 2.2;
inline constexpr double kInTrafoLo = -1.0;
inline constexpr double kInTrafoHi = 7.0;
inline constexpr double kSpotXZ = 8.0;
inline constexpr double kSpotY = 5.0;
inline constexpr int kSpotTurns = 3;
inline constexpr double kRunOn = 16.0;
inline constexpr double kPushNear = 22.0;
inline constexpr double kPushFrom = 6.0;
inline constexpr int kPushFrames = 90;
inline constexpr double kPushArmSpan = 16.0;
inline constexpr double kPushArmReach = 34.0;
inline constexpr int kPushArmThrough = 360;
inline constexpr int kPushArmSettle = 140;
inline constexpr double kDeathBlame = 8.0;
inline constexpr double kStallBlame = 4.0;
inline constexpr double kOnLine = 1.0;
inline constexpr double kBesideLine = 1.5;
inline constexpr int kFarLine = 40;
inline constexpr double kSpeedsBand = 0.2;
inline constexpr double kRacePace = 5.0;
inline constexpr double kRaceFastest = 0.6;
inline constexpr double kRaceAgain = 20.0;
inline constexpr double kSeedNear = 3.0;
inline constexpr int kRaceBetter = 3;
inline constexpr double kRaceSpeedBetter = 0.06;
inline constexpr int kRaceFrameDominate = 12;
inline constexpr int kExitFrameMargin = 45;
inline constexpr double kExitBbDist = 30.0;
inline constexpr int kExitBbMargin = 25;
inline constexpr double kOffWay = 6.0;
inline constexpr int kDefaultAtOnce = 48;
inline constexpr double kSamePlace = 3.0;
inline constexpr double kNarrowLookahead = 24.0;
inline constexpr double kCarefulTolerance = 0.12;

/// Compact canonical representation of one moved body pose.
struct MovedEntry {
    enum class Tag : uint8_t { Gone = 0, Open, Clear, Pos, Axes, Box };
    int body = 0;
    Tag tag = Tag::Gone;
    std::array<int32_t, 9> vals{};

    bool operator==(const MovedEntry&) const noexcept = default;
    bool operator<(const MovedEntry& o) const noexcept {
        if (body != o.body) return body < o.body;
        if (tag != o.tag) return tag < o.tag;
        return vals < o.vals;
    }
};

struct MovedSet {
    std::vector<MovedEntry> entries;
    uint64_t hash = 0;

    void finalize();
    bool empty() const noexcept { return entries.empty(); }
    bool operator==(const MovedSet& o) const noexcept {
        return hash == o.hash && entries == o.entries;
    }
};

struct MovedSetHash {
    std::size_t operator()(const MovedSet& m) const noexcept {
        return static_cast<std::size_t>(m.hash);
    }
};

struct OscillatorInfo {
    btk::core::Vec3d center{};
    btk::core::Vec3d axis{};
    double half_span = 0.0;
};

struct StateKey {
    int32_t cx = 0;
    int32_t cy = 0;
    int32_t cz = 0;
    int8_t ball_idx = -1; // -1 = empty/none, 0..2 = Paper/Stone/Wood
    MovedSet moved;
    uint8_t slot_tag = 0; // 0=plain, 1=base, 2=fast, 3..6=race band 0..3
    std::vector<std::pair<int, int8_t>> phase;

    RewardMask collected{};
    bool is_fast_slot() const noexcept { return slot_tag == 2; }
    bool operator==(const StateKey&) const noexcept = default;
};

struct StateKeyHash {
    std::size_t operator()(const StateKey& k) const noexcept;
};

struct SpotStateKey {
    int32_t sx = 0;
    int32_t sy = 0;
    int32_t sz = 0;
    int8_t ball_idx = -1;
    MovedSet moved;

    RewardMask collected{};
    bool operator==(const SpotStateKey&) const noexcept = default;
};

struct SpotStateKeyHash {
    std::size_t operator()(const SpotStateKey& k) const noexcept;
};

struct WaysCacheKey {
    const Ways* base_ptr = nullptr;
    MovedSet lies;
    bool operator==(const WaysCacheKey&) const noexcept = default;
};

struct WaysCacheKeyHash {
    std::size_t operator()(const WaysCacheKey& k) const noexcept {
        uint64_t h = reinterpret_cast<uintptr_t>(k.base_ptr) * 0x9E3779B97F4A7C15ull;
        h ^= k.lies.hash + 0x9E3779B97F4A7C15ull + (h << 6) + (h >> 2);
        return static_cast<std::size_t>(h);
    }
};

using WaysCacheMap = std::unordered_map<WaysCacheKey, std::shared_ptr<Ways>, WaysCacheKeyHash>;

struct SeekStep {
    std::string label;
    std::vector<std::string> commands;
};

struct SeekNode {
    SeekNode* parent = nullptr;
    std::string label;
    std::vector<std::string> commands;
    btk::runtime::State state;
    StateKey key;
    double left = std::numeric_limits<double>::infinity();
    std::shared_ptr<PoolSim> sim;
    int version = -1;
    int rounds = 0;
    bool spent = false;
    std::map<std::string, int> came;
    std::shared_ptr<Guide> guide;
    MovedSet guide_lies;
    bool held = true;
    bool done = false;
    double aligned = 0.0;
    int depth = 0;
};

struct SeekerConfig {
    std::shared_ptr<Guide> guide;
    std::shared_ptr<PoolSim> root_sim;
    std::function<void(const std::string&)> log;
    int seed = 1;
    std::optional<std::map<int, btk::runtime::BodyState>> bodies;
    std::optional<std::map<int, btk::runtime::BodyAxes>> turns;
    double greed = kDefaultGreed;
    std::map<int, btk::extract::SceneObject> parts;
    std::map<int, BridgeSwitch> switches;
    std::map<int, Pusher> pushers;
    std::optional<Objective> objective;
    std::optional<std::set<int>> restless;
    std::optional<std::map<int, OscillatorInfo>> oscillators;
    int turn = kDefaultTurn;
    int at_once = kDefaultAtOnce;
    bool pipeline = false;
    int goal_pool = 1;
    WaysCacheMap* ways_cache = nullptr;
    bool early_stop = false;
    int plateau_tries = 0;
    TasMode mode = TasMode::frames;
    RewardPlan rewards;
    uint64_t target = 0;
};

/// Steering and coast commands for an uninterrupted, straight guarded rail.
std::vector<std::string> braced_rail_commands(const Terrain& ground,
                                              const std::vector<btk::core::Vec3d>& path);

class Seeker {
public:
    explicit Seeker(SeekerConfig cfg);
    ~Seeker();

    Seeker(const Seeker&) = delete;
    Seeker& operator=(const Seeker&) = delete;

    // Core search operations
    // Verification uses the normal round merge with distinct submission barriers.
    struct Observer {
        int rotation = 0;
        int migrations = 0;
        std::function<void(std::vector<int>)> wave;
        std::function<void()> begin_round;
        std::function<void(SeekNode*, const std::string&, const std::vector<std::string>&,
                           const btk::runtime::State&)> candidate;
        std::function<void(SeekNode*)> merged;
        std::function<void()> end_round;
    };
    SeekNode* seek(int tries = 20000, Observer* observer = nullptr, bool strict_budget = false);
    SeekNode* drive_first(int budget, int max_rounds = 36, SeekNode* start = nullptr);
    SeekNode* race(SeekNode* goal, int tries);
    SeekNode* shorten(SeekNode* goal, int passes = 3);
    int sure(SeekNode* goal, int times = 12);
    void close(SeekNode* keep = nullptr, const std::unordered_set<SeekNode*>& keep_set = {});

    std::vector<SeekNode*> select_exits(
        int count,
        const std::optional<std::pair<double, double>>& next_dir = std::nullopt) const;

    std::shared_ptr<Guide> live_guide();
    bool stack_wedged() const noexcept;

    static std::pair<std::set<int>, std::map<int, OscillatorInfo>> probe_idle_motion(
        const std::shared_ptr<PoolSim>& root_sim,
        const std::map<int, btk::runtime::BodyState>& began,
        const std::map<int, btk::runtime::BodyAxes>& began_turns);

    // Accessors for Solver
    SeekNode* root() const noexcept { return root_; }
    SeekNode* best() const noexcept { return best_; }
    const std::shared_ptr<Guide>& base_guide() const noexcept { return base_; }
    const std::shared_ptr<Guide>& active_guide() const noexcept { return guide_; }
    const std::shared_ptr<PoolSim>& root_sim() const noexcept { return root_sim_; }
    const std::set<int>& restless() const noexcept { return restless_; }
    const std::map<int, OscillatorInfo>& oscillators() const noexcept { return oscillators_; }
    const std::unordered_map<StateKey, SeekNode*, StateKeyHash>& nodes() const noexcept { return nodes_; }
    const std::vector<SeekNode*>& arrivals() const noexcept { return arrivals_; }
    const std::map<int, btk::extract::SceneObject>& parts() const noexcept { return parts_; }
    const std::optional<Objective>& objective() const noexcept { return objective_; }
    void set_objective(std::optional<Objective> obj) { objective_ = std::move(obj); }
    void set_plateau_tries(int p) noexcept { plateau_tries_ = p; }
    void set_score_floor(int64_t score) noexcept { score_floor_ = score; }
    int pruned() const noexcept { return pruned_; }
    void set_goal_pool(int gp) noexcept { goal_pool_ = gp; }
    bool has_queue() const noexcept { return !queue_.empty(); }
    int seed() const noexcept { return seed_; }
    std::shared_ptr<PoolSim> sim_of_node(SeekNode* n) { return sim_of(n); }
    std::string becoming_ball(const btk::runtime::State& st) const { return becoming(st); }

    int tries = 0;
    int frames = 0;
    int built = 0;
    bool stagnant = false;

private:
    struct TryRec {
        SeekNode* parent = nullptr;
        std::string label;
        std::vector<std::string> commands;
        std::shared_ptr<PoolSim> sim;
        int settles = 0;
        double way = 0.0;
        std::string family;
        std::string ahead_key;
        std::optional<btk::runtime::State> last;
        std::deque<std::string> pending;
        int order = 0;
    };

    struct OptionRec {
        std::string label;
        std::vector<std::string> commands;
        double way = 0.0;
        std::string family;
        std::string ahead_key;
    };

    struct ParentSlot {
        SeekNode* node = nullptr;
        int pending_count = 0;
        std::vector<TryRec> finished;
        std::set<int> restless;
    };

    struct WatchEntry {
        int body = 0;
        btk::core::Vec3d at{};
        bool in_parts = false;
        bool is_restless = false;
        bool is_late = false;
        bool is_rope = false;
        const BridgeSwitch* sw = nullptr;
        const Pusher* pusher = nullptr;
        const btk::runtime::BodyAxes* was_axes = nullptr;
    };

    struct BoxParams {
        double cx, cy, cz;
        double hx, hy, hz;
    };

    struct ClearCache {
        const Terrain* terrain = nullptr;
        btk::core::FlatU64Map<double> safe_single;
    };

    struct GuidedOpts {
        bool rush = false;
        double aside = 0.0;
        bool stop = false;
        double pace = 1.0;
        bool careful = false;
        bool tight = false;
        std::optional<double> lift_clearance;
    };

    void log_msg(const std::string& msg) const;
    std::set<int> detect_restless();
    const std::vector<WatchEntry>& watch_list();
    MovedSet moved(const btk::runtime::State& state);
    MovedSet lies(const MovedSet& moved_set) const;
    const std::optional<std::array<btk::core::Vec3d, 8>>& corners_of(int body);
    const std::optional<BoxParams>& box_extents(int body);
    std::array<int32_t, 6> began_box(int body);
    std::vector<RawTri3d> lying_triangles(int body, const btk::runtime::State& state);
    bool fit_guide(SeekNode* node);

    StateKey make_cell(const btk::runtime::State& state);
    static SpotStateKey make_spot(const SeekNode& node);
    std::vector<std::pair<int, int8_t>> compute_phase(const btk::runtime::State& state) const;
    double aligned_speed(const btk::runtime::State& state, Guide& g) const;
    bool dynamic_zone(const btk::runtime::State& state, Guide& g) const;
    StateKey make_key(
        const btk::runtime::State& state,
        Guide* g = nullptr,
        const StateKey* pre_cell = nullptr,
        std::optional<double> pre_aligned = std::nullopt);
    SeekNode* make_node(
        SeekNode* parent,
        std::string label,
        std::vector<std::string> cmds,
        const btk::runtime::State& state,
        std::shared_ptr<PoolSim> sim);
    std::string becoming(const btk::runtime::State& state) const;
    void ask(SeekNode* node);
    double worth(const SeekNode* node) const noexcept;
    void push_node(SeekNode* node);
    bool supported(btk::core::Vec3d at, const Guide* g = nullptr) const;
    bool push_supported(double x, double y, double z) const;

    std::string early_stop_prefix(
        double state_y,
        const std::vector<btk::core::Vec3d>& seg,
        int frames,
        const std::vector<SteerPoint>& points) const;

    std::optional<std::pair<std::string, double>> guided(
        const btk::runtime::State& state, double cells, const GuidedOpts& opts);
    std::vector<SteerPoint> flight_points(
        btk::core::Vec3d on,
        const std::vector<btk::core::Vec3d>& way,
        std::size_t step,
        std::size_t cut,
        btk::core::Vec3d velocity,
        const FlightCond& flight);
    const ClearCache& clear_cache_for(const Terrain& terrain);
    bool clear_line(btk::core::Vec3d a, btk::core::Vec3d b, bool tight = false);
    std::vector<btk::core::Vec3d> straight(
        btk::core::Vec3d at, const std::vector<btk::core::Vec3d>& way, bool tight = false);

    struct RunUpResult {
        std::string back_cmd;
        std::string ahead_cmd;
        double cells = 0.0;
    };
    std::optional<RunUpResult> run_up(const btk::runtime::State& state, double back, double cells);
    std::optional<std::pair<std::string, std::string>> run_back(SeekNode* node, double back);
    std::vector<std::pair<std::string, std::string>> pushes(const btk::runtime::State& state);
    std::vector<ObjectiveAction> side_pushes(const btk::runtime::State& state);
    std::vector<std::string> braced_rail(const btk::runtime::State& state);
    std::vector<ObjectiveAction> wait_crossings(const btk::runtime::State& state);

    struct LookaheadInfo {
        bool narrow = false;
        bool seesaw = false;
        bool blocker = false;
        double first_dist = std::numeric_limits<double>::infinity();
        StepKind first_kind = StepKind::simple(StepTag::RollOpen);
    };
    LookaheadInfo lookahead_scan(const Guide::TraceResult& tr, bool need_first_hard, bool need_mech);
    using Options = std::vector<OptionRec>;
    void rail_detour(const btk::runtime::State& state, const Guide::TraceResult& trace, Options& found) const;
    void trough_crossings(const btk::runtime::State& state, Options& found) const;
    void downhill_detours(const btk::runtime::State& state, Options& found) const;
    void bank_runs(const btk::runtime::State& state, const Guide::TraceResult& trace, Options& found) const;
    Options options(SeekNode* node);

    std::shared_ptr<PoolSim> sim_of(SeekNode* node);
    void let_go();
    std::vector<SeekNode*> take(int limit = -1);
    SeekNode* end_attempt(TryRec& attempt, std::vector<std::shared_ptr<PoolSim>>* discard = nullptr);
    SeekNode* end_race(TryRec& attempt, std::vector<std::shared_ptr<PoolSim>>* discard = nullptr);
    bool stirring(
        const btk::runtime::State& before,
        const btk::runtime::State& after,
        const std::set<int>* restless_override = nullptr);
    void by_itself(SeekNode* parent, SeekNode* node);
    bool hopeless(SeekNode* node);
    void record_arrival(SeekNode* node, std::vector<std::shared_ptr<PoolSim>>* discard);
    bool race_beats(const SeekNode* node, const SeekNode* holder) const;
    void record_crashed(SeekNode* node, int count = 1);
    bool check_stagnant();
    int log_progress(int next_log);
    std::optional<std::string> next_attempt_command(
        TryRec& attempt,
        const btk::runtime::State& state,
        const Guide* guide_override = nullptr,
        const std::set<int>* restless_override = nullptr);
    bool root_doomed() const;
    SeekNode* commit_slot(ParentSlot& slot);
    SeekNode* seek_pipelined(int budget);
    bool arrived(const btk::runtime::State& state, const RewardMask* collected = nullptr) const;
    std::vector<std::pair<std::string, std::string>> shorten_guided_modes(
        const btk::runtime::State& state,
        double cells,
        const std::vector<btk::core::Vec3d>& full_way,
        const std::vector<Guide::EdgeCondition>& full_conds,
        const std::vector<double>& full_cum);
    std::vector<std::optional<std::pair<int, int>>> read_many(
        std::vector<std::pair<std::shared_ptr<PoolSim>, std::vector<SeekStep>>>& plays,
        bool bodies = true);

    std::shared_ptr<Guide> base_;
    std::shared_ptr<Guide> guide_;
    std::shared_ptr<PoolSim> root_sim_;
    std::function<void(const std::string&)> log_;
    int seed_ = 1;
    std::mt19937 rng_;
    TasMode mode_;
    RewardPlan rewards_;
    uint64_t target_;
    int pruned_ = 0;
    std::optional<int64_t> score_floor_;
    double greed_ = kDefaultGreed;
    int turn_ = kDefaultTurn;
    int at_once_ = kDefaultAtOnce;
    bool pipeline_ = false;
    int goal_pool_ = 1;
    WaysCacheMap* ways_cache_ = nullptr;
    bool early_stop_ = false;
    int plateau_tries_ = 0;

    std::map<int, btk::runtime::BodyState> began_;
    std::map<int, btk::runtime::BodyAxes> began_turns_;
    std::map<int, btk::extract::SceneObject> parts_;
    std::map<int, BridgeSwitch> switches_;
    std::map<int, Pusher> pushers_;
    std::optional<Objective> objective_;
    std::set<int> late_;
    std::set<int> restless_;
    std::map<int, OscillatorInfo> oscillators_;

    // Guide LRU map (keys in LRU list, map to guide + list iter)
    std::deque<MovedSet> guide_lru_;
    std::unordered_map<MovedSet, std::shared_ptr<Guide>, MovedSetHash> guides_;

    std::vector<std::pair<std::string, btk::core::Vec3d>> trafos_;
    std::unordered_map<int, std::optional<std::array<btk::core::Vec3d, 8>>> corners_cache_;
    std::unordered_map<int, std::optional<BoxParams>> box_params_cache_;
    std::unordered_map<int, std::array<int32_t, 6>> began_box_cache_;
    std::unordered_map<int, std::vector<RawTri3d>> part_tris_cache_;

    int moved_watch_ver_ = -1;
    std::vector<WatchEntry> moved_watch_;
    struct TransparentStrHash {
        using is_transparent = void;
        std::size_t operator()(std::string_view sv) const noexcept {
            return std::hash<std::string_view>{}(sv);
        }
        std::size_t operator()(const std::string& s) const noexcept {
            return std::hash<std::string_view>{}(s);
        }
    };
    int moved_raw_ver_ = -1;
    std::unordered_map<std::string, MovedSet, TransparentStrHash, std::equal_to<>> moved_by_raw_;
    bool stir_parts_ready_ = false;
    std::vector<std::pair<int, bool>> stir_parts_;
    ClearCache clear_cache_;

    std::map<int, std::set<MovedEntry>> wandered_;
    std::unordered_map<SpotStateKey, int, SpotStateKeyHash> spots_;

    std::deque<SeekNode> node_arena_;
    std::unordered_map<StateKey, SeekNode*, StateKeyHash> nodes_;
    SeekNode* root_ = nullptr;
    SeekNode* best_ = nullptr;
    bool racing_ = false;
    std::vector<std::pair<SeekNode*, SeekNode*>> seeded_;
    std::vector<SeekNode*> arrivals_;

    struct HeapItem {
        double worth = 0.0;
        uint64_t seq = 0;
        SeekNode* node = nullptr;
        bool operator>(const HeapItem& o) const noexcept {
            if (worth != o.worth) return worth > o.worth;
            return seq > o.seq;
        }
    };
    std::priority_queue<HeapItem, std::vector<HeapItem>, std::greater<HeapItem>> queue_;
    uint64_t pushed_ = 0;

    bool drove_first_ = false;
    double drive_best_left_ = std::numeric_limits<double>::infinity();
    int drive_triggers_ = 0;
    int stag_tries_ = 0;
    std::size_t stag_nodes_ = 1;
    double stag_best_left_ = std::numeric_limits<double>::infinity();
    double stag_best_dist_ = std::numeric_limits<double>::infinity();
    int stag_dist_tries_ = 0;
    std::size_t stag_prev_nodes_ = 1;
    int stag_flat_ticks_ = 0;

    int stack_crate_id_ = -2; // -2 = unresolved, -1 = none
    int wedged_count_ = 0;
    std::unordered_set<StateKey, StateKeyHash> wedged_parents_;
};

bool rail_turn(const Terrain& ground, btk::core::Vec3d at, btk::core::Vec3d exit,
               int dx, int dz, SteerPoint (&points)[6]) noexcept;
bool has_trough_crossing(const Terrain& ground, btk::core::Vec3d at, int dx, int dz) noexcept;

std::vector<std::string> node_commands(const SeekNode* node);
std::vector<std::string> node_labels(const SeekNode* node);

} // namespace btk::autoplay
