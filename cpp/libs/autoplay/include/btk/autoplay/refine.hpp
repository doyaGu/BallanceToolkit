#pragma once

#include "btk/autoplay/pool.hpp"
#include "btk/autoplay/steer.hpp"
#include "btk/core/types.hpp"
#include "btk/runtime/control.hpp"

#include <array>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace btk::autoplay {

inline constexpr int kRefineHold = 8;
inline constexpr int kRefineMaxStepHold = 10000;
inline constexpr int kRefineMaxIdleAbsorb = 60;
inline constexpr int kRefineAfter = 90;
inline constexpr int kRefineMinAfter = 48;
inline constexpr double kRefineApart = 2.0;
inline constexpr double kRefineSee = 90.0;
inline constexpr double kRefineAhead = 4.0;
inline constexpr double kRefinePace = 1.7;
inline constexpr double kRefineSafePace = 1.0;
inline constexpr int kRefineBeam = 2;
inline constexpr double kRefineHand = 18.0;
inline constexpr int kRefineHandoffEvery = 3;
inline constexpr double kRefineSeamZone = 24.0;
inline constexpr double kRefineSeamPosWeight = 0.6;
inline constexpr double kRefineSeamVelWeight = 6.0;
inline constexpr double kRefineBridgeNear = 18.0;
inline constexpr int kRefineBackups = 6;
inline constexpr int kRefineBackupEvery = 4;
inline constexpr int kRefineMaxRollbacks = 4;
inline constexpr int kRefineRecoverSteps = 10;
inline constexpr int kRefineStallSteps = 12;
inline constexpr int kRefineLeast = 60;
inline constexpr int kRefineSplitAt = 320;
inline constexpr int kRefineMaxSplitDepth = 2;
inline constexpr double kRefineNear = 12.0;

inline constexpr std::array<int, 5> kRefineCardinalKeys = {
    0,
    btk::runtime::kKeyUp,
    btk::runtime::kKeyDown,
    btk::runtime::kKeyLeft,
    btk::runtime::kKeyRight,
};
inline constexpr std::array<int, 4> kRefineDiagonalKeys = {
    btk::runtime::kKeyUp | btk::runtime::kKeyLeft,
    btk::runtime::kKeyUp | btk::runtime::kKeyRight,
    btk::runtime::kKeyDown | btk::runtime::kKeyLeft,
    btk::runtime::kKeyDown | btk::runtime::kKeyRight,
};
inline constexpr std::array<int, 9> kRefineAllKeys = {
    0,
    btk::runtime::kKeyUp,
    btk::runtime::kKeyDown,
    btk::runtime::kKeyLeft,
    btk::runtime::kKeyRight,
    btk::runtime::kKeyUp | btk::runtime::kKeyLeft,
    btk::runtime::kKeyUp | btk::runtime::kKeyRight,
    btk::runtime::kKeyDown | btk::runtime::kKeyLeft,
    btk::runtime::kKeyDown | btk::runtime::kKeyRight,
};

/// Merges consecutive identical-mask `step` commands without crossing non-step anchors.
std::vector<std::string> coalesce_steps(const std::vector<std::string>& commands);

/// Parses `frame -> Vec3d` ball positions from a trace CSV file.
std::map<int, btk::core::Vec3d> parse_trace_places(const std::filesystem::path& trace_csv);

/// Samples the ball's path from `first` to `last` every `kRefineApart` units, pruning short loops.
std::vector<btk::core::Vec3d> build_road(
    const std::map<int, btk::core::Vec3d>& where,
    int first,
    int last);

/// Returns `(progress, weighted_offset)` along `road` near `hint`.
std::pair<double, double> along_with_offset(
    const std::vector<btk::core::Vec3d>& road,
    btk::core::Vec3d at,
    double hint,
    bool far = false);

/// Returns progress along `road` near `hint`.
double along_road(
    const std::vector<btk::core::Vec3d>& road,
    btk::core::Vec3d at,
    double hint,
    bool far = false);

/// Returns whether a command only rolls the ball along (plain step or non-push passing steer).
bool is_plain_command(std::string_view command);

/// Returns whether a command is a short no-key settle step (`step 1..60 0`).
bool is_idle_settle(std::string_view command);

/// Groups consecutive plain commands, absorbing grounded idle settles between them.
/// Returns sorted `start_idx -> end_idx` intervals.
std::map<int, int> find_stretches(
    const std::vector<std::string>& commands,
    const std::vector<bool>* absorbable = nullptr);

struct GuideSpan {
    btk::core::Vec3d start_at{};
    btk::core::Vec3d end_at{};
    std::string command;
};

struct RefinerConfig {
    using StartFn = std::function<std::shared_ptr<PoolSim>(const std::optional<std::filesystem::path>& trace)>;
    StartFn start;
    std::function<std::vector<btk::runtime::State>(const std::vector<std::string>&,
                                                    const std::filesystem::path&)> record;
    std::vector<std::string> commands;
    std::filesystem::path work;
    std::function<void(const std::string&)> log;
    int hold = kRefineHold;
    int beam = kRefineBeam;
    std::optional<std::vector<std::string>> guide_commands;
    bool multiscale = false;
    bool diagonal = true;
    std::optional<std::vector<GuideSpan>> guide_spans;
};

struct RefineResult {
    std::vector<std::string> commands;
    std::optional<int> frame;
};

/// Frame-by-frame route refiner replacing steer segments with pure arrow-key masks.
class Refiner {
public:
    explicit Refiner(RefinerConfig cfg);

    RefineResult run();

    std::optional<std::pair<std::vector<std::string>, int>> drive(
        int best,
        std::optional<int> beam = std::nullopt,
        std::optional<int> hold = std::nullopt);

    std::optional<std::pair<std::vector<std::string>, int>> drive_sectors(
        int best,
        const std::vector<int>& cp_frames,
        std::optional<int> beam = std::nullopt,
        std::optional<int> hold = std::nullopt,
        const std::vector<int>* cp_splits = nullptr,
        const std::vector<btk::core::Vec3d>* cp_positions = nullptr);

    RefineResult polish(
        const std::vector<std::string>* commands = nullptr,
        std::optional<int> best = std::nullopt,
        const std::vector<int>& scales = {4, 2, 1});

    int probes() const noexcept { return probes_; }
    const std::vector<btk::core::Vec3d>& road() const noexcept { return road_; }
    const std::vector<GuideSpan>& guide_spans() const noexcept { return guide_spans_; }

private:
    struct Branch {
        std::shared_ptr<PoolSim> sim;
        std::vector<std::string> keys;
        double k = 0.0;
        double best_k = 0.0;
        int stalled = 0;
        int steps_since_handoff = kRefineHandoffEvery;
    };

    struct SteerGuide {
        double k_start = 0.0;
        double k_end = 0.0;
        std::vector<SteerPoint> pts;
    };

    struct CmdSpan {
        double k_start = 0.0;
        double k_end = 0.0;
        std::string cmd;
    };

    struct ProbeScore {
        bool reached = false;
        double primary = 0.0;
        double secondary = 0.0;
        bool operator<(const ProbeScore& o) const noexcept {
            if (reached != o.reached) return !reached && o.reached;
            if (primary != o.primary) return primary < o.primary;
            return secondary < o.secondary;
        }
        bool operator>(const ProbeScore& o) const noexcept { return o < *this; }
    };

    struct ScoredChoice {
        ProbeScore score;
        double offset = 0.0;
        int branch_idx = 0;
        int key_mask = 0;
        btk::runtime::Probe probe;
    };

    struct DriveLegResult {
        std::shared_ptr<PoolSim> sim;
        std::vector<std::string> commands;
        int frame = 0;
    };

    struct BridgeResult {
        std::shared_ptr<PoolSim> sim;
        std::vector<std::string> commands;
        double prog = 0.0;
    };

    struct EvalTailsResult {
        std::vector<std::optional<int>> results;
        std::optional<int> best_idx;
        std::shared_ptr<PoolSim> best_sim;
        int best_used_len = 0;
    };

    struct TraceRouteResult {
        std::optional<int> best;
        std::vector<bool> absorbable;
        std::vector<int> cp_frames;
        std::vector<int> cp_splits;
        std::vector<btk::core::Vec3d> cp_positions;
    };

    void emit(const std::string& msg) const;
    double along(btk::core::Vec3d at, double hint, bool far = false) const;
    std::pair<double, double> along_offset(btk::core::Vec3d at, double hint, bool far = false) const;
    double road_y(double prog) const noexcept;
    void build_steer_guides(const std::vector<GuideSpan>& spans);
    std::optional<std::string> orig_seen(double k) const;
    std::vector<std::vector<std::string>> bridge_candidates(double snap_k, double fail_k, double pass_target) const;
    std::optional<BridgeResult> eval_bridges(
        const std::shared_ptr<PoolSim>& sim,
        const std::vector<std::vector<std::string>>& candidates,
        double snap_k,
        double pass_target,
        int deaths) const;
    std::optional<BridgeResult> bridge_hazard(
        const std::shared_ptr<PoolSim>& sim,
        double snap_k,
        double fail_k,
        int deaths) const;
    std::string seen(double k, bool rush, double pace = kRefinePace, bool precision = false) const;
    std::string seam_road(double end_k, btk::core::Vec3d target_at, bool rush) const;
    std::optional<std::pair<double, double>> road_tangent(double k) const;
    ProbeScore score_probe(
        const btk::runtime::Probe& probe,
        double k,
        double end_k,
        btk::core::Vec3d target_at,
        btk::core::Vec3d target_vel,
        bool last,
        bool conservative,
        double speed_cap = 0.42,
        std::optional<int> target_cp = std::nullopt,
        std::optional<double> cp_k = std::nullopt,
        std::optional<std::pair<double, double>> exit_dir = std::nullopt,
        int branch_frame = 0,
        int step_hold = kRefineHold) const;
    EvalTailsResult eval_tails(
        const std::shared_ptr<PoolSim>& sim,
        const std::vector<std::vector<std::string>>& tails,
        std::optional<int> target_cp = std::nullopt,
        std::optional<int> frame_limit = std::nullopt,
        bool keep_best_sim = false) const;
    std::vector<std::optional<int>> arrives_many(
        const std::shared_ptr<PoolSim>& sim,
        const std::vector<std::vector<std::string>>& tails,
        std::optional<int> frame_limit = std::nullopt) const;
    std::vector<std::vector<std::string>> seam_bridges(
        btk::core::Vec3d at,
        double end_k,
        btk::core::Vec3d target_at,
        const std::vector<std::string>& rest) const;
    std::vector<std::tuple<int, int, btk::runtime::Probe>> pick_beam_candidates(
        const std::vector<ScoredChoice>& scored) const;
    static std::vector<Branch> advance_beam(
        std::vector<Branch>& branches,
        const std::vector<std::tuple<int, int, btk::runtime::Probe>>& picks,
        int step_hold,
        bool bump_handoff = false);
    std::vector<ScoredChoice> score_branch_probes(
        int bi,
        const Branch& branch,
        const std::vector<btk::runtime::Probe>& tries,
        double end_k,
        btk::core::Vec3d target_at,
        btk::core::Vec3d target_vel,
        bool last,
        bool conservative,
        double speed_cap = 0.42,
        std::optional<double> max_drop = std::nullopt,
        std::optional<int> target_cp = std::nullopt,
        std::optional<double> cp_k = std::nullopt,
        std::optional<std::pair<double, double>> exit_dir = std::nullopt,
        int step_hold = kRefineHold) const;
    std::pair<std::vector<std::string>, std::optional<std::string>> drive_roads(
        double k, bool conservative) const;
    std::optional<DriveLegResult> drive_leg(
        std::shared_ptr<PoolSim> start_sim,
        int best,
        int beam,
        int hold,
        std::optional<int> target_cp = std::nullopt,
        std::optional<double> start_k = std::nullopt,
        std::optional<double> cp_k = std::nullopt,
        std::optional<std::pair<double, double>> exit_dir = std::nullopt,
        bool quiet = false);
    std::pair<std::vector<std::string>, int> maybe_polish(
        const std::vector<std::string>& cmds, int frame);
    std::optional<DriveLegResult> polish_leg(
        const std::shared_ptr<PoolSim>& start_sim,
        const std::vector<std::string>& leg_cmds,
        int best_frame,
        std::optional<int> target_cp = std::nullopt,
        const std::vector<int>& scales = {4, 2, 1});
    TraceRouteResult trace_route();
    std::pair<std::vector<std::string>, int> refine_stretches(
        const std::vector<bool>& absorbable, int best);

    RefinerConfig cfg_;
    int hold_ = kRefineHold;
    int beam_ = kRefineBeam;
    std::vector<int> keys_;
    int probes_ = 0;
    std::vector<btk::core::Vec3d> road_;
    std::vector<SteerGuide> steer_guides_;
    std::vector<GuideSpan> guide_spans_;
    std::vector<CmdSpan> cmd_spans_;
};

} // namespace btk::autoplay
