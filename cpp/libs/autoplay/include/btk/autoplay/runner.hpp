#pragma once

#include "btk/autoplay/steer.hpp"
#include "btk/core/nmo.hpp"
#include "btk/core/types.hpp"

#include <atomic>
#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace btk::autoplay {

inline constexpr int kOutcomeStuckFrames = 240;
inline constexpr double kOutcomeStuckReach = 1.0;

struct OutcomeFall {
    int frame = 0;
    btk::core::Vec3d where{};
    int point = 0;
};

struct OutcomeTraceRow {
    int frame = 0;
    btk::core::Vec3d where{};
    int next_point = 0;
    std::string object_name;
};

struct Outcome {
    int sector = 1;
    int frames = 0;
    int start = 0;
    std::vector<int> checkpoints;
    std::optional<int> finished;
    std::vector<OutcomeFall> falls;
    std::map<int, int> reached;
    std::vector<OutcomeTraceRow> trace;
    std::optional<OutcomeFall> stuck;

    bool done() const noexcept { return !checkpoints.empty() || finished.has_value(); }
    int furthest() const noexcept;
    std::string ball() const;
    std::string kind() const;
    std::pair<btk::core::Vec3d, int> failure() const;
    std::string summary() const;
};

struct EntityMove {
    std::string name;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

/// Parses a completed headless `nmo behavior run` directory into an `Outcome`.
Outcome read_outcome(const std::filesystem::path& folder, int sector, int frames, int start);

/// Headless autopilot runner executing `nmo behavior run --physics ivp --steer ...`.
class Runner {
public:
    Runner(
        btk::core::Nmo nmo,
        std::filesystem::path game,
        std::filesystem::path level_nmo,
        std::filesystem::path work,
        std::vector<std::pair<std::string, std::filesystem::path>> runtime_files = {});

    std::filesystem::path make_folder(
        const std::optional<std::string>& name = std::nullopt,
        const std::vector<EntityMove>& moves = {});

    Outcome run(
        const std::vector<SteerPoint>& points,
        int sector = 1,
        std::string_view ball = "Wood",
        int frames = 6000,
        const std::optional<std::string>& name = std::nullopt,
        const std::vector<EntityMove>& moves = {});

private:
    btk::core::Nmo nmo_;
    std::filesystem::path game_;
    std::filesystem::path source_;
    std::filesystem::path work_;
    std::vector<std::pair<std::string, std::filesystem::path>> runtime_files_;
    std::atomic<int> count_{0};
};

} // namespace btk::autoplay
