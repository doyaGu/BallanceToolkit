#pragma once

#include "btk/runtime/control.hpp"

#include <tuple>
#include <vector>

namespace btk::autoplay {

struct BeamProbeScore {
    bool reached = false;
    double primary = 0.0;
    double secondary = 0.0;
    bool operator<(const BeamProbeScore& o) const noexcept {
        if (reached != o.reached) return !reached && o.reached;
        if (primary != o.primary) return primary < o.primary;
        return secondary < o.secondary;
    }
    bool operator>(const BeamProbeScore& o) const noexcept { return o < *this; }
};

struct BeamChoice {
    BeamProbeScore score;
    double offset = 0.0;
    int branch_idx = 0;
    int key_mask = 0;
    btk::runtime::Probe probe;
};

/// Keep the top score, then favor distinct trajectories and parents.
/// Returned tuples contain the parent index, key mask and probe to advance.
std::vector<std::tuple<int, int, btk::runtime::Probe>> pick_beam_candidates(
    const std::vector<BeamChoice>& scored, int width);

} // namespace btk::autoplay
