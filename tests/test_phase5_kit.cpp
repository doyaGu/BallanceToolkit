#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "btk/core/json_util.hpp"
#include "btk/core/shadow.hpp"
#include "btk/kit/architecture.hpp"
#include "btk/kit/floors.hpp"
#include "btk/kit/joints.hpp"
#include "btk/kit/pieces.hpp"
#include "btk/kit/polygons.hpp"
#include "btk/kit/railings.hpp"
#include "btk/kit/rails.hpp"
#include "btk/kit/sculpt.hpp"
#include "btk/kit/shapes.hpp"

using Catch::Matchers::WithinAbs;

TEST_CASE("core::shadow XZ intersection, tri_y_at, intra vertical overlap, and SHA-256 digest", "[phase5][core]") {
    using namespace btk::core;
    const ShadowTri3 lower = {{{0, 0, 0}, {0, 0, 10}, {10, 0, 0}}};
    const ShadowTri3 upper = {{{0, 10, 0}, {0, 10, 10}, {10, 10, 0}}};
    const auto poly = xz_tri_intersection(lower, upper);
    REQUIRE(poly.size() == 3);
    CHECK_THAT(xz_poly_area(poly), WithinAbs(50.0, 1e-6));
    CHECK_THAT(tri_y_at(upper, 2.0, 2.0), WithinAbs(10.0, 1e-6));
    CHECK(tris_vertical_overlap(lower, upper, 2.5));
    CHECK(tris_bleed_upward(poly, upper, lower, 10.0, 2.5, 12.0));
    CHECK_FALSE(tris_bleed_upward(poly, upper, lower, 10.0, 2.5, 4.0));

    const auto idx = index_upward_triangles({lower, upper});
    CHECK(idx.up_tris.size() == 2);
    CHECK(has_intra_vertical_overlap(idx));

    const auto d1 = geometry_digest({{0, 0, 0}, {1, 0, 0}, {0, 0, 1}}, {0, 1, 2});
    CHECK(d1.size() == 64);
    const auto d2 = geometry_digest({{-0.0, 0.0, 0.0}, {1, 0, 0}, {0, 0, 1}}, {0, 1, 2});
    CHECK(d1 == d2);
}

TEST_CASE("kit::Floors, pieces, rails, railings, and architecture emit valid OBJ meshes", "[phase5][kit]") {
    using namespace btk::kit;
    Floors floors;
    floors.area(0.0, 0.0, 10.0, 10.0, 0.0);
    floors.road(10.0, 2.5, 25.0, 7.5, 0.0, -5.0);
    floors.dock(25.0, 2.5, 25.0, 7.5);
    floors.hole(2.5, 2.5, 5.0, 5.0);

    btk::core::MeshBuilder mesh;
    floors.build(mesh);
    add_funnel(mesh, 0.0, 5.0, {-1, 0}, 0.7, 1.5, true);
    add_strip(mesh, -5.0, 5.0, {-1, 0}, 12.0, 0.7);
    add_channel(mesh, -17.0, 5.0, {-1, 0}, 10.0, 0.7);
    add_pad(mesh, -30.0, 5.0, 0.7, "Floor_Trafo_Stone");
    add_block(mesh, 5.0, 5.0, 0.0, 5.0);
    CHECK(mesh.face_count() > 50);

    Rails rails;
    auto bend_rings = rail_bend(25.0, -5.0, 5.0, {1, 0}, {0, 1}, 2.0);
    CHECK(bend_rings.size() == 10);
    CHECK_THAT(rail_height_back(bend_rings, 0.0), WithinAbs(-7.0, 1e-6));
    rails.runs.push_back(RailRun{bend_rings, false});
    rails.runs.push_back(RailRun{bend_rings, true});
    auto rmesh = rails.build_mesh();
    add_rail_ribs(rmesh, bend_rings, 5.0, 2.5, true);
    add_railing(rmesh, {{0.0, 0.7, 0.0}, {10.0, 0.7, 0.0}, {10.0, 0.7, 10.0}});
    CHECK(rmesh.face_count() > 200);
}

TEST_CASE("kit::shapes, polygons, joints, and SculptMesh build_from_spec", "[phase5][kit]") {
    using namespace btk::kit;
    const Polygon2D outer = {{0, 0}, {20, 0}, {20, 20}, {0, 20}};
    const Polygon2D hole = {{6, 6}, {14, 6}, {14, 14}, {6, 14}};
    CHECK(domain_contains({2, 2}, outer, {hole}));
    CHECK_FALSE(domain_contains({10, 10}, outer, {hole}));

    const auto tris = tessellate_domain(outer, {hole});
    CHECK(tris.size() >= 8);

    const auto [inner_poly, patches] = bordered_outline(outer, 1.0, {{0, {0.3, 0.7}}});
    CHECK(inner_poly.size() >= 4);
    CHECK(!patches.empty());

    btk::core::MeshBuilder sw;
    add_sweep(sw, Ring{0, 0, 0, 1, 0}, Ring{10, 0, 0, 1, 0}, 5.0, 10.0, v_section(), flat_section(), 0.0, 2.0, 5.0, true, true);
    CHECK(sw.face_count() > 10);

    // Differing custom profile sizes must resample safely without OOB reads
    btk::core::MeshBuilder sw_diff;
    SectionProfile p5 = {{-0.5, 0.2}, {-0.25, 0.0}, {0.0, 0.1}, {0.25, 0.0}, {0.5, 0.2}};
    SectionProfile p2 = {{-0.5, 0.0}, {0.5, 0.0}};
    add_sweep(sw_diff, Ring{0, 0, 0, 1, 0}, Ring{10, 0, 0, 1, 0}, 5.0, 5.0, p5, p2, 0.0, 2.0, 5.0, true, true);
    CHECK(sw_diff.face_count() > 10);

    auto trans = build_transition({{{0, 0, -2.5}, {0, 0, 2.5}}}, {{{5, 0, -4.0}, {5, 0, 4.0}}});
    CHECK(trans.face_count() == 12);

    auto spec = btk::core::JsonDoc::parse(R"([
        {"box": {"material": "Floor_Side", "center": [0, 5, 0], "half": [2, 2, 2], "yaw": 45}},
        {"cylinder": {"material": "Rail", "from": [0, 0, 0], "to": [0, 10, 0], "radius": [1, 0.5]}},
        {"ring": {"material": "Floor_Side", "y_bottom": 0, "y_top": 2, "r_in": 3, "r_out": 5, "segments": 12}},
        {"bipyramid": {"material": "Rail", "center": [5, 5, 5], "radius": 2, "half_height": 3}},
        {"arch": {"material": "Floor_Side", "center": [0, 0, 10], "span_radius": 6, "height": 5, "segments": 8}},
        {"tunnel": {"material": "Floor_Side", "from": [0, 0, 20], "to": [10, 0, 20], "half_width": 4, "wall_height": 3, "arch_height": 3, "segments": 6}}
    ])");
    auto sculpt = build_sculpt_from_spec(spec.root());
    CHECK(sculpt.face_count() > 100);
    CHECK(sculpt.materials().contains("Floor_Side"));
    CHECK(sculpt.materials().contains("Rail"));
}
