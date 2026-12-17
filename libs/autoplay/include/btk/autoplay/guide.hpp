#pragma once

#include "btk/autoplay/ballistics.hpp"
#include "btk/autoplay/book.hpp"
#include "btk/autoplay/graph_algo.hpp"
#include "btk/autoplay/modules.hpp"
#include "btk/autoplay/space.hpp"
#include "btk/autoplay/terrain.hpp"
#include "btk/core/flat_map.hpp"
#include "btk/core/types.hpp"

#include <array>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

namespace btk::autoplay {

// Ball lexicographic indices matching Python `_BALL_LEX = ('Paper', 'Stone', 'Wood')`.
inline constexpr int kBallPaper = 0;
inline constexpr int kBallStone = 1;
inline constexpr int kBallWood = 2;

inline constexpr std::array<std::string_view, 3> kBallsLex = {"Paper", "Stone", "Wood"};
inline constexpr std::array<std::string_view, 3> kBallsOrder = {"Wood", "Stone", "Paper"};
inline constexpr std::array<int, 3> kCameAll = {kBallWood, kBallStone, kBallPaper};

inline int ball_to_lex(std::string_view ball) noexcept {
    if (ball == "Paper") return kBallPaper;
    if (ball == "Stone") return kBallStone;
    if (ball == "Wood") return kBallWood;
    return -1;
}

inline constexpr double kClimb = 0.65;
inline constexpr double kSteep = 3.0;
inline constexpr double kDrop = 16.0;
inline constexpr int kCarry = 5;
inline constexpr double kFallCost = 4.0;
inline constexpr double kLongFall = 3.0;
inline constexpr double kLongFallCost = 20.0;
inline constexpr double kSteepCost = 150.0;

inline constexpr double kGeoDiscount = 0.88;
inline constexpr double kGoalTriggerRadius = 5.0;
inline constexpr double kGravity = 0.018;
inline constexpr double kEasySpeed = 0.3;
inline constexpr double kFastestSpeed = 0.75;
inline constexpr std::array<double, 3> kTopSpeedLex = {0.5, 0.6, 0.6}; // Paper, Stone, Wood
inline constexpr std::array<double, 3> kBallFlightMarginLex = {0.15, 0.05, 0.30};
inline constexpr double kFlightDoubt = 200.0;
inline constexpr double kDoubtKnee = 0.20;
inline constexpr int kSpeedStep = 20;
inline constexpr double kRunDown = 0.35;
inline constexpr double kFlightSpeedMargin = 0.35;
inline constexpr int kRunUp = 25;
inline constexpr int kLaunchSlopeCells = 4;
inline constexpr double kMaxLaunchSlope = 0.6;
inline constexpr double kRolling = 5.0 / 7.0;
inline constexpr double kSag = 1.0;
inline constexpr int kFlightRange = 36;
inline constexpr double kDropBandStep = 8.0;
inline constexpr double kDeepBandCost = 18.0;
inline constexpr double kDampedMinFall = 12.0;
inline constexpr double kDampedGlideCost = 24.0;
inline constexpr double kAirThrustScale = 0.85;
inline constexpr double kLongDropMinFall = 15.0;
inline constexpr double kLongFlightCap = 220.0;
inline constexpr int kLongDropRimCell = 6;
inline constexpr int kLongDropLandCell = 6;
inline constexpr int kLongDropZoneCell = 24;
inline constexpr double kLongDropCost = 24.0;
inline constexpr double kFlightTimeCells = 0.45;
inline constexpr double kLongAirFrames = 60.0;
inline constexpr int kFlightRays = 16;
inline constexpr double kFlightCost = 6.0;
inline constexpr double kShortRunCost = 700.0;
inline constexpr double kFastDeepFlightCost = 220.0;
inline constexpr double kOverhead = 6.0;
inline constexpr double kClear = 0.5;
inline constexpr double kSpeedCost = 80.0;
inline constexpr double kLevelTol = 1.0;
inline constexpr double kBeamCost = 4.0;
inline constexpr double kRailMountCost = 300.0;
inline constexpr double kWallClimbCost = 900.0;
inline constexpr double kMostRise = 1.4;
inline constexpr int kLiftReach = 14;
inline constexpr int kLiftMaxReach = 36;
inline constexpr double kLiftRise = 3.0;
inline constexpr double kLiftCost = 20.0;
inline constexpr double kLiftGlideCost = 10.0;
inline constexpr double kLiftMinFlatDist = 8.0;
inline constexpr int kLiftBucketCell = 4;
inline constexpr double kLiftExitSpeed = 0.25;
inline constexpr double kLiftExitVy = 0.20;
inline constexpr double kLiftThrustScale = 0.90;
inline constexpr double kLiftCoast = 4.25;
inline constexpr double kSwitchCost = 15.0;
inline constexpr double kTrapTrafoCost = 900.0;
inline constexpr double kTrafoReach = 4.3;
inline constexpr double kTrafoTarget = 1.6;
inline constexpr double kTrafoBreakPenalty = 25.0;
inline constexpr std::array<double, 3> kUnknownCost = {40.0, 3.0, 6.0};
inline constexpr int kMaxBreaks = 24;
inline constexpr double kByPart = 12.0;
inline constexpr double kPushCost = 10.0;
inline constexpr double kTallBlocker = 6.0;
inline constexpr double kBlockedLaunchCost = 4000.0;
inline constexpr int kRunUpReach = 26;
inline constexpr double kRunUpDrop = 3.0;
inline constexpr double kRunUpRise = 1.3;
inline constexpr double kRunUpLevel = 0.7;
inline constexpr double kStoneGrade = 0.36;
inline constexpr double kStoneClimbCost = 400.0;
inline constexpr int kGradeCells = 4;
inline constexpr double kGradeDip = 0.15;
inline constexpr double kMinGrade = 0.24;
inline constexpr double kMinUphill = 0.12;
inline constexpr double kGradeAlign = 0.5;
inline constexpr std::array<double, 3> kGradeLimitsLex = {
    std::numeric_limits<double>::infinity(), 0.35, 0.55}; // Paper, Stone, Wood
inline constexpr double kGradeCost = 140.0;
inline constexpr double kBallUp = 2.0;
inline constexpr int kOffGroundReach = 12;
inline constexpr double kOffGroundScale = 3.0;
inline constexpr int kBlameSteps = 4;
inline constexpr double kPlaceXZ = 6.0;
inline constexpr double kPlaceY = 4.0;
inline constexpr double kPlaceCost = 15.0;
inline constexpr double kPlaceTrust = 1.0;
inline constexpr double kPlaceDearest = 450.0;
inline constexpr double kSettleAt = 60.0;
inline constexpr int kSettleTries = 160;
inline constexpr int kSettlePart = 25;
inline constexpr double kWideMult = 1.3;
inline constexpr double kWideAdd = 150.0;
inline constexpr double kNowhere = 1e6;
inline constexpr int kInfBreaks = 1 << 20;

std::string part_kind(std::string_view name);
bool is_fan_blocker_part(std::string_view part_name);

enum class StepTag : uint8_t {
    RollOpen = 0,
    RollEdge,
    RollNarrow,
    RollBeam,
    Climb,
    Fall,
    Flight,
    Lift,
    BlockedLift,
    BlockedLaunch,
    Push,
    Ride,
    Grade,
    Unknown,
    Momentum,
    SteepRoll,
};

struct StepKind {
    StepTag tag = StepTag::RollOpen;
    StepTag inner_tag = StepTag::RollOpen; // used for Grade
    double val1 = 0.0;                     // speed / climb / fall / grade
    double val2 = 0.0;                     // fall band for Flight
    int8_t only_ball = -1;                 // -1 = any, or kBallPaper/Stone/Wood
    std::string detail;                    // part kind for Push/Ride/Blocked*/Unknown

    static StepKind simple(StepTag t) {
        StepKind sk;
        sk.tag = t;
        return sk;
    }

    bool operator==(const StepKind&) const = default;
    bool operator<(const StepKind& o) const;

    std::string head_name() const;
    std::string book_key() const;
    bool flight_allowed(int bidx) const noexcept;
    double flight_doubt(int bidx, double scale) const noexcept;
};

struct FlightCond {
    double speed = 0.0;
    double air_frames = 0.0;
};

struct LiftCond {
    double x = 0.0;
    double z = 0.0;
    double height = 0.0;
    double ceiling = 0.0;
};

struct SpotKey {
    int32_t x = 0;
    int32_t y = 0;
    int32_t z = 0;
    constexpr bool operator==(const SpotKey&) const noexcept = default;
    constexpr bool operator<(const SpotKey& o) const noexcept {
        if (x != o.x) return x < o.x;
        if (y != o.y) return y < o.y;
        return z < o.z;
    }
    constexpr uint64_t pack() const noexcept {
        constexpr uint64_t kMask = (1ull << 21) - 1ull;
        constexpr uint64_t kBias = 1ull << 20;
        return ((static_cast<uint64_t>(static_cast<int64_t>(x)) + kBias) & kMask) |
               (((static_cast<uint64_t>(static_cast<int64_t>(y)) + kBias) & kMask) << 21) |
               (((static_cast<uint64_t>(static_cast<int64_t>(z)) + kBias) & kMask) << 42);
    }
};

struct TrafoEntry {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    int8_t bidx = kBallWood;
    std::string name;
};

struct BackEdge {
    uint32_t prior_nid = 0;
    float length = 0.0f;
    uint32_t kind_id = 0;
};

struct FwdEdge {
    uint32_t target_nid = 0;
    uint32_t kind_id = 0;
    uint8_t is_lift = 0;
};

struct GradeEntry {
    float ux = 0.0f;
    float uz = 0.0f;
    float grade = 0.0f;
};

struct FlightEdgeRec {
    uint32_t from_nid = 0;
    uint32_t to_nid = 0;
};

struct RollingGraphData {
    std::vector<Node> nodes;
    std::vector<btk::core::Vec3d> places;
    std::vector<int8_t> switch_bidx;
    std::array<CsrStructure, 3> fwd_csr_by_bidx;
};

struct SectorTransitionKey {
    int entry_bidx = 0;
    int exit_bidx = 0;
    bool operator<(const SectorTransitionKey& o) const noexcept {
        return entry_bidx != o.entry_bidx ? entry_bidx < o.entry_bidx : exit_bidx < o.exit_bidx;
    }
};

struct TransitionCost {
    int breaks = kInfBreaks;
    double cost = std::numeric_limits<double>::infinity();
    bool operator<(const TransitionCost& o) const noexcept {
        return breaks != o.breaks ? breaks < o.breaks : cost < o.cost;
    }
};

struct StepRecord {
    Node from{};
    Node to{};
    int8_t bidx = kBallWood;
    uint32_t kind_id = 0;
};

struct Ways;

/// Single-source forward shortest-path tree on the static 0-break graph.
class ForwardTree {
public:
    ForwardTree() = default;
    ForwardTree(
        const Ways* ways,
        uint32_t origin_sidx,
        std::vector<double> dist,
        std::vector<int32_t> pred,
        std::array<std::vector<double>, 3> price_by_bidx);

    double cost(btk::core::Vec3d at, std::string_view ball) const;
    std::vector<StepRecord> steps_to(btk::core::Vec3d at, std::string_view ball) const;

private:
    int64_t goal_sidx(btk::core::Vec3d at, std::string_view ball) const;

    const Ways* ways_ = nullptr;
    uint32_t origin_sidx_ = 0;
    std::vector<double> dist_;
    std::vector<int32_t> pred_;
    std::array<std::vector<double>, 3> price_by_bidx_;
};

/// Packed 3N-state backward CSR graph cached on Ways for O(E) Dijkstra settles.
struct StateCsr {
    CsrStructure graph;                // num_nodes = 3 * N
    std::vector<double> base_len;      // length + switch_cost
    std::vector<uint32_t> edge_kind;   // kind_id
    std::vector<uint8_t> edge_before;  // 0..2 ball index
    std::vector<uint32_t> edge_spot_b; // 0 if same spot, else spot_id * 3 + before
    btk::core::FlatU64Map<uint32_t> spot_to_id;
};

struct Ways {
    Terrain ground;
    bool momentum = false;
    bool terrain_search = true;
    std::set<std::string> omitted;

    std::vector<std::pair<std::string, btk::core::Vec3d>> loose;
    std::vector<TrafoEntry> trafos;

    // Dense node table: nid in [0, num_nodes)
    std::vector<Node> id_to_node;
    std::vector<btk::core::Vec3d> places;
    std::vector<SpotKey> spots;
    std::vector<int8_t> switch_bidx;   // -1 or 0..2
    std::vector<int8_t> targets_bidx;  // -1 or 0..2 (tighter trafo targets)
    std::vector<uint8_t> trap_switch;
    std::vector<uint8_t> dead;
    std::vector<uint8_t> is_rim;
    std::vector<uint32_t> width_kind;
    // Fast cell_key -> starting nid in id_to_node (only for initial terrain nodes)
    // General lookup: pack_node -> nid
    btk::core::FlatU64Map<uint32_t> node_to_id;

    // Per-node part annotations (sparse, indexed by nid)
    std::unordered_map<uint32_t, std::string> in_way;
    std::unordered_map<uint32_t, std::string> on_top;
    std::set<std::string> blockers;

    // Interned step kinds
    std::vector<StepKind> kinds;
    std::map<StepKind, uint32_t> kind_to_id;

    // Grades per nid (sparse)
    std::unordered_map<uint32_t, std::vector<GradeEntry>> grades;

    // Backward adjacency lists indexed by nid
    std::vector<std::vector<BackEdge>> back;
    std::vector<std::vector<BackEdge>> lifts;

    // Physical conditions keyed by (u_nid, v_nid) packed as uint64_t
    std::unordered_map<uint64_t, LiftCond> lift_conditions;
    std::unordered_map<uint64_t, double> lift_costs;
    std::vector<FlightEdgeRec> flights;
    std::unordered_map<uint64_t, FlightCond> flight_conditions;
    std::unordered_map<uint64_t, FlightCond> flight_conditions_ball; // key mixes bidx

    std::vector<uint32_t> fresh_nids;

    // Lazily cached CSR views
    mutable std::shared_ptr<StateCsr> state_csr_cache;
    mutable std::shared_ptr<CsrStructure> geo_csr_cache;
    mutable std::vector<double> geo_csr_weights;
    mutable std::shared_ptr<std::vector<std::vector<FwdEdge>>> fwd_adj_cache;

    static Ways build(
        const Terrain& ground,
        const std::vector<FanField>& fans = {},
        const std::map<std::string, btk::core::Vec3d>& trafos = {},
        const std::map<Node, std::string>& in_way_nodes = {},
        const std::map<Node, std::string>& on_top_nodes = {},
        const std::vector<std::pair<std::string, btk::core::Vec3d>>& loose = {});

    std::size_t num_nodes() const noexcept { return id_to_node.size(); }

    std::optional<uint32_t> find_nid(Node n) const noexcept;
    uint32_t intern_kind(const StepKind& k);
    uint32_t unknown_kind(btk::core::Vec3d a, btk::core::Vec3d b);

    btk::core::Vec3d place_of(uint32_t nid) const noexcept { return places[nid]; }
    std::optional<btk::core::Vec3d> place_of(Node n) const noexcept {
        auto id = find_nid(n);
        return id ? std::optional<btk::core::Vec3d>(places[*id]) : std::nullopt;
    }

    const StateCsr& ensure_state_csr() const;
    const std::vector<std::vector<FwdEdge>>& ensure_fwd_adj() const;
    void ensure_geo_csr(CsrStructure& out_csr, std::vector<double>& out_w) const;
    void invalidate_caches() const noexcept;

    /// Returns single-layer cells whose 4 cardinal neighbors all lie within `margin`.
    btk::core::FlatU64Map<double> safe_single_cells(double margin) const;

    /// Tighter trafo targets and local slope costs.
    Ways regular() const;

    /// Updated Ways with `gone` parts removed and `come` parts added at new positions.
    Ways with_parts(
        const std::set<std::string>& gone,
        const std::vector<std::pair<std::string, std::vector<RawTri3d>>>& come,
        const std::set<std::string>& cleared = {}) const;

    /// Counterfactual Ways with parts/trafos removed or locked.
    Ways without_mechanisms(
        const std::set<std::string>& without_specs,
        const std::set<std::string>& lock_specs = {}) const;

    /// Alternative Ways with valley run-up momentum edges.
    std::optional<Ways> with_momentum(int clearance = 0) const;

    /// Keeps floor connections for a mechanism's return.
    Ways supported_routes(
        const std::optional<std::string>& avoid = std::nullopt,
        bool allow_steps = false) const;

    /// Ball-partitioned static rolling adjacency for SCC region decomposition.
    RollingGraphData rolling_graph_arrays() const;

    /// Single-source forward shortest-path tree on static 0-break graph.
    std::optional<ForwardTree> forward_tree(
        btk::core::Vec3d at, std::string_view ball, double flight_doubt = kFlightDoubt) const;

    /// Exact (entry_ball, exit_ball) transition matrix for a sector.
    std::map<SectorTransitionKey, TransitionCost> sector_transitions(
        btk::core::Vec3d start_at,
        btk::core::Vec3d goal_at,
        const std::vector<int>& active_exits,
        bool use_join = true) const;

private:
    void init_nodes_from_terrain();
    void init_trafos(const std::map<std::string, btk::core::Vec3d>& trafo_map);
    void compute_grades();
    void compute_widths();
    void build_roll_edges(uint32_t beam_k);
    void add_seesaw_bridges(const std::set<std::string>* filter_names = nullptr);
    void add_lift_floor_bridges(const std::set<std::string>& names);
    void build_near_flights(uint32_t beam_k);
    void build_long_drop_flights();
    bool long_arc_clear(
        double x0, double y0, double z0,
        double x1, double y1, double z1,
        double v0, double t_air,
        int bidx, int8_t land_switch) const;
    void build_fan_lift(const FanField& fan, const std::vector<FanField>& all_fans);
    uint32_t flight_edge_kind(uint32_t from_nid, double speed, double fall, int8_t only_ball);
    void record_flight_cond(
        uint32_t from_nid, uint32_t to_nid, double raw_speed, int8_t only_ball, double air_frames);
};

class Guide {
public:
    Guide(
        std::shared_ptr<Ways> ways,
        btk::core::Vec3d goal,
        std::shared_ptr<Book> book = nullptr,
        double flight_doubt = kFlightDoubt,
        std::optional<int> goal_ball = std::nullopt,
        std::optional<std::set<int>> goal_balls = std::nullopt);

    const Ways& ways() const noexcept { return *ways_; }
    Ways& ways_mut() noexcept { return *ways_; }
    const std::shared_ptr<Ways>& shared_ways() const noexcept { return ways_; }
    const Book& book() const noexcept { return *book_; }
    Book& book_mut() noexcept { return *book_; }
    const std::shared_ptr<Book>& shared_book() const noexcept { return book_; }
    btk::core::Vec3d goal() const noexcept { return goal_; }
    std::optional<Node> goal_node() const noexcept { return goal_node_; }
    double flight_doubt() const noexcept { return flight_doubt_; }
    void set_flight_doubt(double d) noexcept {
        if (flight_doubt_ != d) {
            flight_doubt_ = d;
            stale_ = true;
        }
    }
    const std::optional<int>& goal_ball() const noexcept { return goal_ball_; }
    const std::optional<std::set<int>>& goal_balls() const noexcept { return goal_balls_; }
    bool ball_allowed_at_goal(std::string_view ball) const noexcept {
        if (!goal_balls_.has_value() || ball.empty()) return true;
        const int bidx = ball_to_lex(ball);
        return bidx >= 0 && goal_balls_->count(bidx) > 0;
    }

    using PlaceStatsMap = std::map<std::pair<SpotKey, int>, std::pair<int, int>>;
    void share_places_with(const Guide& other) noexcept { places_ = other.places_; }

    struct TraceResult {
        std::vector<StepRecord> steps;
        std::vector<btk::core::Vec3d> places;
        std::vector<double> cum;
        std::vector<SpotKey> spots;
    };
    TraceResult trace_from(btk::core::Vec3d at, std::string_view ball, double cells) {
        const int bidx = ball_to_lex(ball);
        if (bidx < 0) return {};
        return trace(at, bidx, cells);
    }

    int version() const noexcept { return version_; }
    int tries = 0;
    int settled = 0;

    void start_from(btk::core::Vec3d at, std::string_view ball);
    void settle();

    std::optional<Node> node_near(btk::core::Vec3d at, int reach = 3) const noexcept;
    double min_distance(btk::core::Vec3d at);
    double remaining(btk::core::Vec3d at, std::string_view ball);
    std::vector<btk::core::Vec3d> ahead(btk::core::Vec3d at, std::string_view ball, double cells);
    std::vector<StepRecord> steps(btk::core::Vec3d at, std::string_view ball, double cells);
    TransitionCost break_count(btk::core::Vec3d at, std::string_view ball, bool exact = false);

    std::pair<double, StepKind> first_hard(btk::core::Vec3d at, std::string_view ball, double cells);
    StepKind ahead_kind(btk::core::Vec3d at, std::string_view ball, double cells);

    struct EdgeCondition {
        std::optional<FlightCond> flight;
        std::optional<LiftCond> lift;
    };
    EdgeCondition condition(const StepRecord& step) const;

    void learn(
        btk::core::Vec3d at,
        std::string_view ball,
        double cells,
        btk::core::Vec3d ended,
        double failed = 0.0);

    double state_cost(uint32_t nid, int bidx);

private:
    struct FromResult {
        std::optional<uint32_t> nid;
        double off = 0.0;
    };

    void join(bool already_settled = false);
    FromResult resolve_from(btk::core::Vec3d at, int bidx) const;
    uint32_t resolve_edge_kind(uint32_t sidx) const;
    void ensure_geo_dist();

    TraceResult trace(btk::core::Vec3d at, int bidx, double cells);

    std::shared_ptr<Ways> ways_;
    std::shared_ptr<Book> book_;
    btk::core::Vec3d goal_{};
    double flight_doubt_ = kFlightDoubt;
    std::optional<int> goal_ball_;
    std::optional<std::set<int>> goal_balls_;
    std::optional<Node> goal_node_;
    std::optional<uint32_t> goal_nid_;

    std::optional<std::pair<uint32_t, int>> origin_;

    // Unknown break edges keyed by target v_nid -> list of BackEdge(u_nid, cost, kind)
    std::unordered_map<uint32_t, std::vector<BackEdge>> unknown_;
    std::size_t unknown_edge_count_ = 0;

    // Extra edge penalties keyed by (prior_nid, target_nid, before_bidx)
    std::map<std::tuple<uint32_t, uint32_t, int>, double> extra_;

    // Place win/loss counts keyed by (spot, bidx), shareable across dynamic arrangement guides
    std::shared_ptr<PlaceStatsMap> places_ = std::make_shared<PlaceStatsMap>();

    // Settled Dijkstra state
    DijkstraWorkspace ws_;
    std::vector<double> dist_;
    std::vector<int32_t> prev_;
    std::array<std::vector<double>, 3> settled_price_;
    double last_origin_cost_ = std::numeric_limits<double>::infinity();
    double settled_limit_ = 0.0;
    uint64_t settled_book_ver_ = UINT64_MAX;
    bool stale_ = true;
    double blamed_ = 0.0;
    int version_ = 0;

    // Pure-geometry distance cache for min_distance()
    std::vector<double> geo_dist_;
    double geo_goal_gap_ = 0.0;
    std::size_t geo_unknown_count_ = std::numeric_limits<std::size_t>::max();
};

} // namespace btk::autoplay
