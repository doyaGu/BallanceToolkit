#pragma once
#include "btk/extract/scene.hpp"
#include "btk/verify/traces.hpp"
#include <string>
#include <vector>

namespace btk::verify {
struct DeclaredGap {
    std::string id;
    std::string object;
    core::Vec3d start{};
    core::Vec3d end{};
    double width = 5.0;
};

struct GapCrossing {
    int departure, first_void, last_void, landing;
    double span, drop;
    std::string gap_id;
};

struct GapCoverage {
    std::string id;
    std::string status; // "checked" | "unchecked"
    int crossings = 0;
};

struct GapReport {
    std::string status;
    std::vector<GapCrossing> crossings;
    std::vector<GapCoverage> declared_gaps;
    std::vector<std::string> missed_gaps;
    int undeclared_crossings = 0;
    std::string to_json() const;
};

// Geometric evidence for one ball over static Phys_Floors, not a substitute for contact events.
GapReport inspect_floor_gaps(const std::vector<extract::SceneObject>& scene,
                             const std::vector<TraceRow>& rows, int minimum = 0,
                             const std::vector<DeclaredGap>& declared = {});
} // namespace btk::verify
