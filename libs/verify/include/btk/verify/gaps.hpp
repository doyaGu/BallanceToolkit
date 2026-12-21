#pragma once
#include "btk/extract/scene.hpp"
#include "btk/verify/traces.hpp"

namespace btk::verify {
struct GapCrossing {
    int departure, first_void, last_void, landing;
    double span, drop;
};
struct GapReport {
    std::string status;
    std::vector<GapCrossing> crossings;
    std::string to_json() const;
};

// Geometric evidence for one ball over static Phys_Floors, not a substitute for contact events.
GapReport inspect_floor_gaps(const std::vector<extract::SceneObject>& scene,
                             const std::vector<TraceRow>& rows, int minimum = 0);
} // namespace btk::verify
