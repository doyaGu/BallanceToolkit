#pragma once

#include "btk/core/obj.hpp"
#include "btk/core/types.hpp"
#include "btk/kit/rails.hpp"
#include "btk/kit/shapes.hpp"

#include <string>
#include <vector>

namespace btk::route::detail {
struct DeckPort {
    kit::Ring outward;
    double grade, width, depth;
};

struct SurfaceFeature {
    enum class Kind { Bowl, Trough, Ramp };
    Kind kind = Kind::Bowl;
    core::Vec2d a{};       // center for Bowl; from for Trough/Ramp
    core::Vec2d b{};       // radius [rx, rz] for Bowl; to for Trough/Ramp
    double width = 0.0;    // half-width for Trough
    double value = 0.0;    // depth for Bowl/Trough; rise for Ramp
    bool parabolic = false; // Bowl profile: false = smooth (1-u^2)^2, true = parabolic (1-u^2)
};

struct DeckSurface {
    bool enabled = false;
    double step = 0.0;
    core::Vec2d origin{};
    core::Vec2d grade{};
    std::vector<SurfaceFeature> features;
};

struct Deck {
    core::Vec3d center;
    double core_ratio, depth, tolerance, max_grade;
    double port_blend = 6.0;
    std::string material = "Floor_Top_Boderless";
    std::vector<DeckPort> ports;
    kit::Polygon2D outline;
    std::vector<kit::Polygon2D> openings;
    DeckSurface surface;
};

core::MeshBuilder build_deck(const Deck& deck);
} // namespace btk::route::detail
