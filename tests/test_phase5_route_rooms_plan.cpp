#include <catch2/catch_test_macros.hpp>

#include "btk/core/json_util.hpp"
#include "btk/core/path.hpp"
#include "btk/plan/archetypes.hpp"
#include "btk/plan/compiler.hpp"
#include "btk/plan/returns.hpp"
#include "btk/plan/router.hpp"
#include "btk/rooms/board.hpp"
#include "btk/rooms/catalog.hpp"
#include "btk/rooms/compile.hpp"
#include "btk/rooms/primitives.hpp"
#include "btk/route/analysis.hpp"
#include "btk/route/falls.hpp"
#include "btk/route/layout.hpp"
#include "btk/route/progression.hpp"
#include "btk/route/schema.hpp"
#include "btk/route/shadow_split.hpp"
#include "btk/route/specs.hpp"

#include <filesystem>
#include <set>
#include <string>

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

TEST_CASE("rooms::compile_board, primitives, runways, and semantics v1 parity", "[phase5][rooms][compile]") {
    using namespace btk::rooms;
    BoardSpec b;
    b.name = "RoomCompileParity";
    b.start_tile = "t0";
    b.start_dir = "+x";
    b.goal_tile = "t3";
    b.goal_dir = "+x";

    auto mk_tile = [](std::string id, double x, int sec, std::optional<std::string> tr = std::nullopt) {
        TileNode t;
        t.id = std::move(id); t.cx = x; t.sector = sec; t.trafo = std::move(tr);
        return t;
    };
    auto mk_link = [](std::string u, std::string v, std::string dir, std::string kind) {
        LinkSpec lk;
        lk.u = std::move(u); lk.v = std::move(v); lk.direction = std::move(dir); lk.kind = std::move(kind);
        return lk;
    };
    b.add_tile(mk_tile("t0", 0.0, 1));
    b.add_tile(mk_tile("t1", 7.5, 1));
    b.add_checkpoint("cp1", 19.0, 0.0, 0.0, "+x", 1, 2);
    b.add_tile(mk_tile("t2", 30.5, 2, "Paper"));
    b.add_tile(mk_tile("t3", 52.0, 2));
    b.tiles["t1"].stopper_sides.insert("+z");
    b.box_starts.push_back("t1");
    b.extra_points.push_back("t2");

    b.connect(mk_link("t0", "t1", "+x", "open"));
    b.connect(mk_link("t1", "cp1", "+x", "open"));
    b.connect(mk_link("cp1", "t2", "+x", "open"));
    b.connect(mk_link("t2", "t3", "+x", "plates"));

    const auto out_dir = std::filesystem::temp_directory_path() / "btk_test_rooms_compile";
    std::error_code ec;
    std::filesystem::remove_all(out_dir, ec);
    const auto res = compile_board(b, out_dir);
    CHECK(std::filesystem::is_regular_file(res.manifest_path));
    CHECK(std::filesystem::is_regular_file(res.semantics_path));
    CHECK(res.floor_chunks >= 1);
    CHECK(res.wall_chunks >= 1);
    CHECK(res.stopper_chunks == 1);
    CHECK(res.object_count >= 6);

    const auto sem_text = derive_board_semantics_json(b, false);
    auto sdoc = btk::core::JsonDoc::parse(sem_text);
    CHECK(btk::core::json_int(sdoc.root(), "schema_version").value_or(0) == 1);
    CHECK(yyjson_arr_size(yyjson_obj_get(sdoc.root(), "tiles")) == 5);
    CHECK(yyjson_arr_size(yyjson_obj_get(sdoc.root(), "stoppers")) == 1);
    std::filesystem::remove_all(out_dir, ec);
}

TEST_CASE("plan::route_free_segment, full graph branches/decoys/overrides, and plan_return", "[phase5][plan][full]") {
    using namespace btk::plan;
    CorridorRequest req;
    req.edge_id = "free_e1";
    req.start = {0.0, 0.0, 0.0, {1.0, 0.0}, 0.0, "floor", 5.0};
    req.goal = {30.0, 0.0, 10.0, {1.0, 0.0}, 0.0, "floor", 5.0};
    const auto fc = route_free_segment(req, {}, 1500);
    CHECK(!fc.world_points.empty());
    CHECK(!fc.volumes.empty());

    // Graph with chamber, hub, trafo, decoy_deadend, decoy_gate, overrides, and Tier-2 verification
    const std::string g = R"({
        "schema_version": 1,
        "name": "FullPlanTest",
        "start": {"x": 0, "z": 0, "heading": "+x", "ball": "Wood"},
        "decks": [{"id": 0, "y": 0.0}],
        "nodes": [
            {"id": "h1", "sector": 1, "deck": 0, "kind": "hub", "order": 1, "area": [20, 20], "exit": "straight"},
            {"id": "c1", "sector": 2, "deck": 0, "kind": "chamber", "order": 1, "area": [20, 20], "exit": "straight"}
        ],
        "edges": [
            {"id": "m1", "from": "h1", "to": "c1", "sector": 1, "role": "main", "kind": "road", "params": {"length": 20}},
            {"id": "d1", "from": "h1", "sector": 1, "role": "decoy_deadend", "kind": "deadend"},
            {"id": "g1", "from": "c1", "sector": 2, "role": "decoy_gate", "kind": "gate_plates"}
        ],
        "overrides": {
            "m1": {"set": {"road": 25}}
        }
    })";
    const auto plan = plan_level_graph_text(g, 2000, true);
    CHECK(plan.sectors == 2);
    CHECK(plan.route_json.find("\"planner_meta\"") != std::string::npos);
    CHECK(plan.route_json.find("\"decoy_deadend\"") != std::string::npos);
    CHECK(plan.route_json.find("\"decoy_gate\"") != std::string::npos);

    // Return corridor planning from sector 2 area back to sector 1 area
    auto rdoc = btk::core::JsonDoc::parse(R"({
        "schema_version": 1,
        "name": "ReturnTest",
        "start": {"x": 0, "z": 0, "heading": "+x"},
        "sectors": [
            [
                {"road": 10},
                {"area": [15, 15], "name": "a1", "exit": "straight"},
                {"road": 10}
            ],
            [
                {"road": 15},
                {"turn": "right"},
                {"road": 30},
                {"turn": "right"},
                {"area": [15, 15], "name": "a2", "exit": "straight"},
                {"road": 10}
            ]
        ]
    })");
    const auto ret = plan_return(rdoc.root(), "a2", "a1", "ret_1", "right", "right", 1200);
    CHECK(!ret.preview.points.empty());
    CHECK(ret.updated_route_json.find("\"ret_1\"") != std::string::npos);
}

TEST_CASE("route authoring regressions: formula paths, resource expansion, octagon branches, materials, legacy death_zones", "[phase5][route]") {
    using namespace btk::route;

    // 1. Analytic path formulas: wave, weave, eased_turn
    for (const char* seg_json : {
             R"({"segments":[{"wave":{"length":60,"amplitude":8,"cycles":2,"rise":2,"crest":1}}]})",
             R"({"segments":[{"weave":{"length":80,"width":30,"lift":10,"rise":0,"hand":1}}]})",
             R"({"segments":[{"eased_turn":{"length":50,"angle":90,"rise":-2}}]})",
         }) {
        auto pdoc = btk::core::JsonDoc::parse(seg_json);
        const auto samples = btk::core::sample_path(yyjson_obj_get(pdoc.root(), "segments"));
        REQUIRE(samples.size() > 10);
        CHECK(samples.back().distance > 30.0);
    }

    // 2. Resource expansion (piece + element + octagon branch "route"), legacy death_zones, and manifest materials
    const auto rdoc = btk::core::JsonDoc::parse(R"({
        "schema_version": 1,
        "name": "AuthoringRegression",
        "start": {"x": 0, "y": 0, "z": 0, "heading": "+x"},
        "death_zones": {"tile": 25, "clearance": 18, "quantum": 5, "depth": 35, "margin": 80},
        "materials": [{"name": "Custom_Gold", "diffuse": [1.0, 0.85, 0.2, 1.0]}],
        "sectors": [
            [
                {"road": 10, "elements": [{"resource": "ExtraPoint", "at": [5, 0]}]},
                {"resource": "StoneChanger"},
                {"road": 5},
                {
                    "node": "octagon",
                    "exit": "straight",
                    "branches": [
                        {"side": "left", "route": [{"road": 10}, {"resource": "WoodChanger"}, {"road": 5}]}
                    ]
                },
                {"road": 10}
            ],
            [
                {"road": 10},
                {"rail_path": {"segments": [{"wave": {"length": 40, "amplitude": 4, "cycles": 1}}]}},
                {"road": 10}
            ]
        ]
    })");

    const auto out_dir = std::filesystem::temp_directory_path() / "btk_authoring_regression_test";
    std::error_code ec;
    std::filesystem::remove_all(out_dir, ec);
    BuildRouteOptions opts;
    opts.name = "AuthoringRegression";
    const auto res = build_route_doc(rdoc.root(), out_dir, opts);
    CHECK(res.sector_count == 2);
    CHECK(std::filesystem::exists(out_dir / "manifest.json"));

    // Verify manifest.json includes used preset materials (pruning unused FLOOR_MATERIALS) AND custom materials
    const auto mdoc = btk::core::JsonDoc::parse_file(out_dir / "manifest.json");
    yyjson_val* mats = yyjson_obj_get(mdoc.root(), "materials");
    REQUIRE(mats != nullptr);
    REQUIRE(yyjson_is_arr(mats));
    CHECK(yyjson_arr_size(mats) >= 5);
    CHECK(yyjson_arr_size(mats) < 20);
    std::set<std::string> mat_names;
    bool has_wood_trafo = false;
    bool has_stone_trafo = false;
    bool has_extra_point = false;
    {
        std::size_t i = 0, m = 0;
        yyjson_val* mv = nullptr;
        yyjson_arr_foreach(mats, i, m, mv) {
            if (auto nm = btk::core::json_str(mv, "name")) {
                mat_names.emplace(*nm);
            }
        }
    }
    yyjson_val* objs = yyjson_obj_get(yyjson_arr_get(yyjson_obj_get(mdoc.root(), "scenes"), 0), "objects");
    REQUIRE(objs != nullptr);
    {
        std::size_t i = 0, m = 0;
        yyjson_val* ov = nullptr;
        yyjson_arr_foreach(objs, i, m, ov) {
            const auto nm = btk::core::json_str(ov, "name").value_or("");
            if (nm.starts_with("P_Trafo_Wood")) has_wood_trafo = true;
            if (nm.starts_with("P_Trafo_Stone")) has_stone_trafo = true;
            if (nm.starts_with("P_Extra_Point")) has_extra_point = true;
        }
    }
    CHECK(mat_names.contains("Custom_Gold"));
    CHECK(mat_names.contains("Floor_Top_Profile"));
    CHECK(mat_names.contains("Floor_Top_ProfileFlat"));
    CHECK(mat_names.contains("Floor_Side"));
    CHECK(mat_names.contains("Rail"));
    CHECK_FALSE(mat_names.contains("Floor_Top_Boderless"));
    CHECK_FALSE(mat_names.contains("Floor_Top_Border"));
    CHECK_FALSE(mat_names.contains("Floor_Top_Flat"));
    CHECK(has_wood_trafo);
    CHECK(has_stone_trafo);
    CHECK(has_extra_point);

    // Explicit legacy death_zones dict without mode=="layered" must stay in legacy mode
    const auto dz_doc = btk::core::JsonDoc::parse_file(out_dir / "death_zones.json");
    CHECK(btk::core::json_str(dz_doc.root(), "mode") == "legacy");

    std::filesystem::remove_all(out_dir, ec);
}
