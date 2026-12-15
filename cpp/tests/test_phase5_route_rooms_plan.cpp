#include <catch2/catch_test_macros.hpp>

#include "btk/core/json_util.hpp"
#include "btk/plan/archetypes.hpp"
#include "btk/plan/compiler.hpp"
#include "btk/plan/router.hpp"
#include "btk/rooms/board.hpp"
#include "btk/rooms/catalog.hpp"
#include "btk/route/analysis.hpp"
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

TEST_CASE("route::layout_route supports all 31 piece kinds", "[phase5][route][all31]") {
    // Sector 1: Grid, Rail, Beam, Native Modules, Fall/Log/Trough/Node
    auto doc1 = btk::core::JsonDoc::parse(R"({
        "name": "All31_Part1",
        "start": {"x": 0, "z": 0, "heading": "+x"},
        "sectors": [
            [
                {"road": 15, "railings": "both"},
                {"turn": "right", "railing": true},
                {"road": 10},
                {"area": [15, 15], "railings": true, "blocks": [[7.5, 0, 5.0]], "exit": "straight",
                 "elements": [{"kind": "P_Extra_Point", "at": [7.5, 0]}]},
                {"road": 10},
                {"trafo": "paper"},
                {"road": 10},
                {"node": "octagon", "exit": "straight",
                 "branches": [{"side": "left", "pieces": [{"road": 10}]}]},
                {"road": 10},
                {"rail": 20, "hump": 2.0},
                {"rail_turn": "right"},
                {"rail_turn": "left", "hairpin": true},
                {"beam": 25, "hump": 1.5, "sack": true, "point": true},
                {"beam_turn": "right", "gap": 12.0},
                {"beam": 15},
                {"rail": 15},
                {"fall": 5.0, "split": true},
                {"node": "diamond"},
                {"road": 10},
                {"rail": 15},
                {"fan": 8.0},
                {"road": 10},
                {"rail": 15},
                {"tower": true},
                {"road": 10},
                {"rail": 15},
                {"cradle": true},
                {"road": 10},
                {"rail": 15},
                {"fall": 5.0},
                {"trough": 100.0},
                {"trough": 50.0, "hop": "right"},
                {"log": 50.0},
                {"log": 50.0, "turn": "left", "drop": 2.0, "climb": true},
                {"fall": 4.0},
                {"area": [15, 15]},
                {"road": 10}
            ],
            [
                {"road": 10},
                {"module": "P_Modul_01"},
                {"road": 10},
                {"module": "P_Modul_03"},
                {"road": 10},
                {"module": "P_Modul_08"},
                {"road": 10},
                {"module": "P_Modul_17"},
                {"road": 10},
                {"module": "P_Modul_19"},
                {"road": 10},
                {"module": "P_Modul_25"},
                {"road": 10},
                {"module": "P_Modul_26", "count": 2},
                {"road": 10},
                {"module": "P_Modul_29"},
                {"road": 10},
                {"module": "P_Modul_30"},
                {"road": 10},
                {"module": "P_Modul_37", "side": "right", "name": "sw1"},
                {"road": 10},
                {"module": "P_Modul_41", "count": 3},
                {"road": 10},
                {"walkway": true},
                {"road": 10},
                {"plank": true},
                {"road": 10},
                {"twist": true},
                {"road": 10},
                {"jump": true},
                {"road": 10, "width": "wide"},
                {"spiral": true},
                {"road": 10, "width": "wide"},
                {"rail": 15},
                {"road": 10}
            ]
        ]
    })");
    const auto lay1 = btk::route::layout_route(doc1.root());
    CHECK(lay1.sectors.size() == 2);
    CHECK(lay1.switches.contains("sw1"));
    CHECK(lay1.module_floors.size() >= 20);
    CHECK(lay1.elements.size() >= 10);
    CHECK(lay1.balloon.has_value());

    // Sector 3: Freeform (floor_path, rail_path, beam_path, connector, floor_polygon),
    // Vertical (fan_shaft, helix, switchback, drop_shaft), and Room
    auto doc2 = btk::core::JsonDoc::parse(R"({
        "name": "All31_Part2",
        "start": {"x": 0, "z": 0, "heading": "+x"},
        "sectors": [
            [
                {"road": 10},
                {"floor_path": {"segments": [{"line": [15, 0, -2]}], "width": 5.0}},
                {"connector": {"endpoint": {"offset": [25, 10, -2], "heading": [1, 0]}, "min_radius": 6.0}},
                {"rail_path": {"segments": [{"line": [15, 0, 0]}], "ribs": {"spacing": 10, "depth": 2}}},
                {"beam_path": {"segments": [{"line": [15, 0, 0]}]}},
                {"rail": 10},
                {"road": 10},
                {"floor_polygon": {
                    "outline": [[0, -10], [20, -10], [20, 10], [0, 10]],
                    "entry": {"edge": 3, "at": 0.5, "width": 5},
                    "exit": {"edge": 1, "at": 0.5, "width": 5},
                    "supports": [[10, 0]]
                }},
                {"road": 10},
                {"fan_shaft": {"area": [15, 15], "rise": 8.0}},
                {"road": 10},
                {"helix": {"radius": 12.0, "turns": 1.0, "pitch": 12.0, "surface": "floor"}},
                {"road": 10},
                {"switchback": {"legs": 3, "leg_length": 20.0, "leg_rise": 6.0, "railings": true}},
                {"road": 10},
                {"drop_shaft": {"drop": 8.0, "lip": 5.0, "gap": 2.5, "landing": [15, 15]}},
                {"road": 10},
                {"room": {
                    "tile_size": 7.5,
                    "entry_tile": "t0",
                    "exit_tile": "t1",
                    "exit_dir": "+x",
                    "tiles": [
                        {"id": "t0", "gx": 0, "gz": 0},
                        {"id": "t1", "gx": 1, "gz": 0, "stopper_sides": ["+z"]}
                    ],
                    "links": [{"u": "t0", "v": "t1", "dir": "+x"}],
                    "boxes": [{"id": "b1", "tile": "t1"}]
                }},
                {"road": 10}
            ]
        ]
    })");
    const auto lay2 = btk::route::layout_route(doc2.root());
    CHECK(lay2.sectors.size() == 1);
    CHECK(lay2.sectors[0].extras_mesh.face_count() > 50);
    CHECK(lay2.sectors[0].blocks_mesh.face_count() > 0);
    CHECK(lay2.sectors[0].stopper_mesh.face_count() > 0);
    CHECK(!lay2.sectors[0].rails.runs.empty());
    CHECK(!lay2.housings.empty());
}

TEST_CASE("route::analysis templates, mirror, layered falls, scripts, witness, and side files", "[phase5][route][analysis]") {
    auto doc = btk::core::JsonDoc::parse(R"({
        "name": "AnalysisParityTest",
        "start": {"x": 0, "z": 0, "heading": "+x"},
        "definitions": {
            "jog": {
                "parameters": {"len": 15},
                "pieces": [
                    {"road": "${len}"},
                    {"turn": "right"},
                    {"road": 10},
                    {"turn": "left"}
                ]
            }
        },
        "sectors": [
            [
                {"use": "jog", "with": {"len": 20}},
                {"use": "jog", "mirror": true},
                {"road": 10}
            ],
            [
                {"road": 25}
            ]
        ],
        "routes_witness": true,
        "death_zones": {"mode": "layered", "strict_budget": false},
        "elevators": [
            {"id": "el1", "platform_name": "Lift_01", "position": [10, 0, 10], "rise": 12.0, "sector": 1}
        ],
        "scripts": [
            {"kind": "bob", "target": "Lift_01", "amplitude": 1.0}
        ],
        "gameplay": {
            "contracts": [
                {"id": "reach_cp1", "event": "Checkpoint reached", "sector": 1}
            ]
        }
    })");
    const auto out_dir = std::filesystem::temp_directory_path() / "btk_test_route_analysis";
    std::error_code ec;
    std::filesystem::remove_all(out_dir, ec);
    const auto res = btk::route::build_route_doc(doc.root(), out_dir);
    CHECK(res.exit_code == 0);
    CHECK(std::filesystem::is_regular_file(out_dir / "death_zones.json"));
    CHECK(std::filesystem::is_regular_file(out_dir / "routes_witness.json"));
    CHECK(std::filesystem::is_regular_file(out_dir / "scripts.json"));
    CHECK(std::filesystem::is_regular_file(out_dir / "script_keyframes.json"));
    CHECK(std::filesystem::is_regular_file(out_dir / "gameplay_contracts.json"));
    CHECK(std::filesystem::is_regular_file(out_dir / "scenery_placement.json"));
    CHECK(std::filesystem::is_regular_file(out_dir / "spatial_constraints.json"));
    CHECK(std::filesystem::is_regular_file(out_dir / "source_map.json"));
    CHECK(std::filesystem::is_regular_file(out_dir / "connections.json"));
    CHECK(std::filesystem::is_regular_file(out_dir / "resources.json"));
    CHECK(std::filesystem::is_regular_file(out_dir / "sector_cache.json"));
    CHECK(std::filesystem::is_regular_file(out_dir / "rebuild.json"));
    CHECK(std::filesystem::is_regular_file(out_dir / "build_info.json"));
    CHECK(std::filesystem::is_regular_file(out_dir / "Elevator_Lift_01.obj"));

    // Verify layered death slab intercepts stacked decks when gap is sufficient
    btk::route::SupportLayerInput top_layer{"upper", 1, false, {
        btk::core::Triangle{std::nullopt, {{{0, 30, 0}, {0, 30, 20}, {20, 30, 0}}}, std::nullopt, std::nullopt},
    }};
    btk::route::SupportLayerInput bot_layer{"lower", 1, false, {
        btk::core::Triangle{std::nullopt, {{{0, 0, 0}, {0, 0, 20}, {20, 0, 0}}}, std::nullopt, std::nullopt},
    }};
    btk::route::LayeredFallPolicy lp;
    lp.enabled = true;
    lp.strict_budget = true;
    const auto lf = btk::route::compute_layered_fall_boxes({top_layer, bot_layer}, {}, lp);
    CHECK(lf.inter_layer_box_count >= 1);
    CHECK(lf.rejected_count == 0);

    std::filesystem::remove_all(out_dir, ec);
}
