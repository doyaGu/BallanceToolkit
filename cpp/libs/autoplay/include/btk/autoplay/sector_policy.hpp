#pragma once

#include "btk/autoplay/guide.hpp"

#include <cstddef>
#include <string_view>
#include <vector>

namespace btk::autoplay {

/// Read-only summary of a candidate at the sector boundary.
struct SectorExit {
    int frame;
    std::string_view ball;
    double exit_speed; // Projected toward the next sector when known.
    TransitionCost remaining{0, 0.0};
};

struct SectorSelection {
    std::vector<std::size_t> keep;
    std::vector<std::size_t> discard;
};

/// Return indices in selection and release order, without touching simulations.
SectorSelection rank_sector_exits(const std::vector<SectorExit>& exits, int width);

} // namespace btk::autoplay
