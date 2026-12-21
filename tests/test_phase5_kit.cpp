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

    const Polygon2D concave = {{0, 0}, {16, 0}, {16, 6}, {8, 6}, {8, 16}, {0, 16}};
    const Polygon2D inner_hole = {{2, 2}, {6, 2}, {6, 6}, {2, 6}};
    const auto mesh = tessellate_domain_mesh(concave, {inner_hole}, 2.0, 16000);
    REQUIRE(mesh.triangles.size() > 40);
    double total_area = 0.0;
    using PtKey = std::pair<int64_t, int64_t>;
    auto qpt = [](btk::core::Vec2d p) -> PtKey {
        return {static_cast<int64_t>(std::llround(p.x * 1e6)), static_cast<int64_t>(std::llround(p.y * 1e6))};
    };
    std::map<std::pair<PtKey, PtKey>, int> edge_counts;
    for (const auto& tri : mesh.triangles) {
        const double area2 = cross2d(tri[0], tri[1], tri[2]);
        REQUIRE(area2 > 1e-9);
        total_area += 0.5 * area2;
        const btk::core::Vec2d mid{(tri[0].x + tri[1].x + tri[2].x) / 3.0, (tri[0].y + tri[1].y + tri[2].y) / 3.0};
        CHECK(domain_contains(mid, concave, {inner_hole}));
        for (int i = 0; i < 3; ++i) {
            auto a = qpt(tri[i]), b = qpt(tri[(i + 1) % 3]);
            edge_counts[std::minmax(a, b)]++;
        }
    }
    // Area of concave L (16*6 + 8*10 = 176) minus hole (4*4 = 16) = 160
    CHECK_THAT(total_area, WithinAbs(160.0, 1e-6));
    auto count_boundary = [&](const std::vector<std::vector<btk::core::Vec2d>>& edges) {
        for (const auto& poly : edges) {
            REQUIRE(poly.size() >= 2);
            for (std::size_t i = 1; i < poly.size(); ++i) {
                edge_counts[std::minmax(qpt(poly[i - 1]), qpt(poly[i]))]++;
            }
        }
    };
    count_boundary(mesh.outline_edges);
    REQUIRE(mesh.hole_edges.size() == 1);
    count_boundary(mesh.hole_edges[0]);
    for (const auto& [_, cnt] : edge_counts) REQUIRE(cnt == 2);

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
