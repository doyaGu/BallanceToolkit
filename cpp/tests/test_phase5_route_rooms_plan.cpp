#include <catch2/catch_test_macros.hpp>

#include "btk/core/json_util.hpp"
#include "btk/plan/archetypes.hpp"
#include "btk/plan/compiler.hpp"
#include "btk/plan/router.hpp"
#include "btk/rooms/board.hpp"
#include "btk/rooms/catalog.hpp"
#include "btk/route/falls.hpp"
#include "btk/route/layout.hpp"
#include "btk/route/progression.hpp"
#include "btk/route/schema.hpp"
#include "btk/route/shadow_split.hpp"
#include "btk/route/specs.hpp"

#include <filesystem>

TEST_CASE("route::PieceCatalog, route_schema, progression, falls, and end-to-end build_route_doc", "[phase5][route]") {
    const auto& cat = btk::route::PieceCatalog::instance();
    CHECK(cat.all_kinds().size() > 10);
    CHECK(cat.get("road") != nullptr);
    CHECK(cat.is_witness_gate("P_Modul_01"));

    const auto schema_str = btk::route::build_route_schema_json(false);
    auto sdoc = btk::core::JsonDoc::parse(schema_str);
    CHECK(yyjson_obj_get(sdoc.root(), "$defs") != nullptr);

    // Progression graph: valid pass and trap detection
    auto pdoc = btk::core::JsonDoc::parse(R"({
        "regions": {"start": 1, "mid": 1, "goal": 2},
        "start": "start",
        "finish": ["goal"],
        "flags": ["key"],
        "initial": [],
        "edges": [
            {"id": "e1", "from": "start", "to": "mid", "set": ["key"]},
            {"id": "e2", "from": "mid", "to": "goal", "needs": ["key"]}
        ]
    })");
    const auto rep = btk::route::analyze_progression(pdoc.root(), 2);
    CHECK(rep.status == "passed");
    CHECK(rep.finishes == 1);
    REQUIRE(rep.shortest.has_value());
    CHECK(rep.shortest->size() == 2);

    // Fall zones box subtraction
    const auto rem = btk::route::subtract_box({0, 10, 0, 10, 0, 10}, {4, 6, 0, 10, 0, 10});
    CHECK(rem.size() == 2);

    // Full route.json -> manifest.json + OBJs build
    auto rdoc = btk::core::JsonDoc::parse(R"({
        "schema_version": 1,
        "name": "Phase5TestLevel",
        "start": {"x": 0, "y": 0, "z": 0, "heading": "+x"},
        "sectors": [
            [
                {"road": 20},
                {"area": [10, 10], "turn": "right"},
                {"road": 15, "drop": 2.5},
                {"trafo": "Stone"},
                {"road": 10},
                {"trafo": "Wood"},
                {"road": 10}
            ],
            [
                {"road": 15},
                {"rail": 20},
                {"road": 15}
            ]
        ]
    })");
    const auto out_dir = std::filesystem::temp_directory_path() / "btk_test_phase5_route";
    std::error_code ec;
    std::filesystem::remove_all(out_dir, ec);
    btk::route::BuildRouteOptions opts;
    opts.name = "Phase5TestLevel";
    const auto res = btk::route::build_route_doc(rdoc.root(), out_dir, opts);
    CHECK(res.exit_code == 0);
    CHECK(res.sector_count == 2);
    CHECK(res.object_count >= 4);
    CHECK(std::filesystem::is_regular_file(res.manifest_path));
    CHECK(std::filesystem::is_regular_file(out_dir / "route_points.json"));
    CHECK(std::filesystem::is_regular_file(out_dir / "route_sectors.json"));
    std::filesystem::remove_all(out_dir, ec);
}

TEST_CASE("rooms::RoomCatalog and RoomBoard semantics reachability", "[phase5][rooms]") {
    const auto& cat = btk::rooms::RoomCatalog::instance();
    CHECK(!cat.link_kinds().empty());
    CHECK(!cat.chute_kinds().empty());
    const auto first_link = cat.link_kinds().front();

    btk::rooms::RoomBoard board("TestRoom");
    board.add_tile({{0, 0, 0}, 1, "start", "", "S"});
    board.add_tile({{1, 0, 0}, 1, "floor", "", "M"});
    board.add_tile({{2, 0, 0}, 1, "finish", "", "F"});
    board.add_link({{0, 0, 0}, {1, 0, 0}, first_link, "l1", "latch_a"});
    board.add_link({{1, 0, 0}, {2, 0, 0}, first_link, "l2", "latch_b"});

    const auto sem = board.analyze_semantics();
    CHECK(sem.start_reaches_finish);
    CHECK(sem.reachable_tiles.size() == 3);

    const auto gsem_json = board.compile_gameplay_semantics_json(false);
    auto gdoc = btk::core::JsonDoc::parse(gsem_json);
    CHECK(yyjson_obj_get(gdoc.root(), "subgoals") != nullptr);
}

TEST_CASE("plan::PlanCatalog, 3D A* corridor router, and plan_level_graph compiler", "[phase5][plan]") {
    const auto& cat = btk::plan::PlanCatalog::instance();
    CHECK(!cat.node_kinds().empty());
    CHECK(!cat.edge_kinds().empty());
    CHECK(!btk::plan::load_calibration_json().empty());

    const auto corridor = btk::plan::route_corridor_3d(
        {0.0, 0.0, 0.0}, 0,
        {25.0, 0.0, 15.0}, 3,
        {{10.0, 15.0, -5.0, 5.0, -5.0, 5.0}});
    REQUIRE(corridor.has_value());
    CHECK(corridor->steps.size() >= 6);

    const auto first_node = cat.node_kinds().front();
    const auto first_edge = cat.edge_kinds().front();
    const std::string graph_json =
        std::string(R"({"name":"PlanTest","heading":"+x","nodes":[)") +
        R"({"id":"n0","kind":")" + first_node + R"(","sector":1,"position":[0,0,0]},)" +
        R"({"id":"n1","kind":")" + first_node + R"(","sector":1,"position":[20,0,0]}],)" +
        R"("edges":[{"id":"e0","kind":")" + first_edge + R"(","from":"n0","to":"n1"}]})";
    const auto plan = btk::plan::plan_level_graph_text(graph_json);
    CHECK(plan.graph_sha256.size() == 64);
    CHECK(plan.sectors == 1);
    CHECK(plan.corridors.contains("e0"));

    // Planned route.json must be directly buildable by btk_route!
    auto rdoc = btk::core::JsonDoc::parse(plan.route_json);
    const auto lay = btk::route::layout_route(rdoc.root());
    CHECK(lay.sectors.size() == 1);
}
