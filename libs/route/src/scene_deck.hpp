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
    std::string source_mesh;
    core::Vec2d road_forward{1.0, 0.0};
    core::Vec2d road_right{0.0, -1.0};
    double uv_v = 0.0;
};

struct DeckUv {
    enum class Mode { World, Port, Custom };
    Mode mode = Mode::World;
    std::string align_port; // empty = first port when Mode::Port
    double angle_deg = 0.0;
    core::Vec2d offset{0.0, 0.0};
    core::Vec2d scale{1.0, 1.0};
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

struct SurfaceGrid {
    bool enabled = false;
    core::Vec2d min{};
    core::Vec2d max{};
    std::size_t rows = 0; // along Z
    std::size_t cols = 0; // along X
    std::vector<double> heights; // row-major [r * cols + c]
};

struct DeckSurface {
    bool enabled = false;
    double step = 0.0;
    core::Vec2d origin{};
    core::Vec2d grade{};
    double smoothness = 0.0;
    std::vector<core::Vec3d> points; // (x, y_height, z)
    SurfaceGrid grid;
    std::vector<SurfaceFeature> features;
};

struct DeckCut {
    core::Vec2d from{};
    core::Vec2d to{};
    double width = 0.0;
    double drop = 0.0;
};

struct Deck {
    core::Vec3d center;
    double core_ratio, depth, tolerance, max_grade;
    double port_blend = 6.0;
    double flare = 0.35;
    double border = 0.0;
    bool is_platform = false;
    bool auto_height = false;
    bool smooth = false;
    std::string material = "Floor_Top_Boderless";
    std::vector<DeckPort> ports;
    kit::Polygon2D outline;
    std::vector<kit::Polygon2D> openings;
    std::vector<DeckCut> cuts;
    DeckSurface surface;
    DeckUv uv;
};

core::MeshBuilder build_deck(const Deck& deck);
std::pair<core::Vec3d, core::Vec3d> deck_cut_gap(const Deck& deck, std::size_t cut_index);
} // namespace btk::route::detail
