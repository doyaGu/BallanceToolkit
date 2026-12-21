#pragma once
#include "btk/core/nmo.hpp"
#include "btk/core/types.hpp"
#include "btk/verify/traces.hpp"
#include <filesystem>
#include <optional>
#include <istream>
#include <string>
#include <vector>

namespace btk::verify {
struct Signal {
    int frame;
    std::string name, recipient;
};
struct Playback {
    int frames = 0;
    std::vector<Signal> signals;
};
struct PuzzleTrace {
    std::string status, reason;
    int armed = -1, solved = -1;
    std::vector<Signal> events;
};
PuzzleTrace check_puzzle_trace(const Playback& trace, int frames, const std::string& id,
                               const std::vector<std::string>& presses, bool solved,
                               const std::vector<std::string>& drives);
struct GuardHit {
    int prerequisite = -1, target = -1;
};
GuardHit observe_guard(const Playback& trace, const std::string& before, const std::string& target,
                       int occurrence);
struct PhysicsReport {
    std::string status, json;
    std::filesystem::path path;
};

struct Passage {
    std::string outcome = "inconclusive";
    int entry = -1, exit = -1, pushing = 0;
};
Passage measure_passage(const std::vector<TraceRow>& rows, const std::string& ball, core::Vec3d entry,
                        core::Vec3d exit, double radius, int stall_frames);
struct MotionRange {
    double minimum, maximum, drift, tilt;
    int min_frame, max_frame, drift_frame, tilt_frame, cycles;
};
std::optional<MotionRange> measure_motion(std::istream& csv, const std::string& body, int first, int last,
                                        core::Vec3d origin, core::Vec3d axis, std::optional<core::Vec3d> pivot,
                                        double low, double high);

struct Approach {
    double frame, gap, error = 0;
};
std::optional<Approach> closest_approach(std::istream& csv, const std::string& a, const std::string& b,
                                         int first, int last, double radii,
                                         std::optional<core::Vec3d> half_box = std::nullopt);
Playback read_playback(std::istream& log);
PhysicsReport run_physics(const std::filesystem::path& level, const std::filesystem::path& suite,
                          const std::filesystem::path& out, const core::Nmo& nmo,
                          const std::filesystem::path& game);
} // namespace btk::verify
