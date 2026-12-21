#pragma once

#include "btk/core/obj.hpp"
#include "btk/core/types.hpp"
#include "btk/kit/rails.hpp"

#include <vector>

namespace btk::route::detail {
struct DeckPort {
    kit::Ring outward;
    double grade, width, depth;
};

struct Deck {
    core::Vec3d center;
    double core_ratio, depth, tolerance, max_grade;
    std::vector<DeckPort> ports;
};

core::MeshBuilder build_deck(const Deck& deck);
} // namespace btk::route::detail
