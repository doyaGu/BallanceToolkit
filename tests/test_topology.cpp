#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "btk/verify/specialized.hpp"
#include "btk/verify/topology.hpp"

namespace {
btk::extract::SceneObject make_floor_slab(
    std::string name, double x0, double x1, double z0, double z1, double y) {
    btk::extract::SceneObject o;
    o.name = std::move(name);
    o.groups = {"Phys_Floors"};
    o.visible = true;
    o.at = {0.5 * (x0 + x1), y, 0.5 * (z0 + z1)};
    o.packed.positions = {
        float(x0), float(y), float(z0), float(x1), float(y), float(z0), float(x1), float(y), float(z1),
        float(x0), float(y), float(z0), float(x1), float(y), float(z1), float(x0), float(y), float(z1),
    };
    return o;
}

btk::extract::SceneObject make_ramp_slab(
    std::string name, double x0, double y0, double x1, double y1, double z0, double z1) {
    btk::extract::SceneObject o;
    o.name = std::move(name);
    o.groups = {"Phys_Floors"};
    o.visible = true;
    o.at = {0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1)};
    o.packed.positions = {
        float(x0), float(y0), float(z0), float(x1), float(y1), float(z0), float(x1), float(y1), float(z1),
        float(x0), float(y0), float(z0), float(x1), float(y1), float(z1), float(x0), float(y0), float(z1),
    };
    return o;
}

btk::extract::SceneObject make_marker(std::string name, std::string group, btk::core::Vec3d at) {
    btk::extract::SceneObject o;
    o.name = std::move(name);
    o.groups = {std::move(group)};
    o.at = at;
    return o;
}
} // namespace

TEST_CASE("analyze_topology verifies 3-layer multi-visit space, branches, and clean completion",
          "[topology]") {
    using namespace btk::verify;

    // A 3-story stacked tower in X=[0, 20], Z=[0, 12] visited at y=16, y=8, y=0,
    // with two parallel branches at y=16 (north & south) converging onto a ramp down to y=8,
    // then another ramp down to y=0.
    std::vector<btk::extract::SceneObject> scene = {
        // Level 3 (top, y=16): start at (3, 16, 6), branches north (z=0..4) and south (z=8..12)
        make_floor_slab("TopEntry", 0, 6, 0, 12, 16),
        make_floor_slab("BranchNorth", 6, 16, 0, 4, 16),
        make_floor_slab("BranchSouth", 6, 16, 8, 12, 16),
        make_floor_slab("TopMerge", 16, 22, 0, 12, 16),
        // Ramp from top (x=22, y=16) down to mid (x=46, y=8) then back into tower at y=8
        make_ramp_slab("Ramp3to2", 22, 16, 46, 8, 3, 9),
        make_floor_slab("MidTurn", 46, 52, 0, 12, 8),
        make_floor_slab("MidBack", 0, 46, 0, 6, 8),
        // Ramp from mid (x=0, y=8) down to ground (x=-24, y=0) then back into tower at y=0
        make_ramp_slab("Ramp2to1", -24, 0, 0, 8, 0, 6),
        make_floor_slab("GroundHall", -24, 20, 0, 12, 0),
        make_marker("PS_FourFlames_01", "PS_Levelstart", {3, 16, 6}),
        make_marker("PC_TwoFlames_01", "PC_Checkpoints", {20, 8, 3}),
        make_marker("PE_Balloon_01", "PE_Levelende", {16, 0, 6}),
    };

    TopologyOptions opts;
    opts.cell_size = 10.0;
    opts.branches = {
        {"NorthBranch", {{11, 16, 2}}, std::nullopt},
        {"SouthBranch", {{11, 16, 10}}, std::nullopt},
    };

    const auto rep = analyze_topology(scene, opts);
    INFO(rep.to_json());
    CHECK(rep.status == "passed");
    CHECK(rep.finish_reachable);
    CHECK(rep.traps.empty());
    CHECK(rep.max_layers >= 3);
    CHECK(rep.multi_layer_columns > 0);
    REQUIRE(rep.branches.size() == 2);
    CHECK(rep.branches[0].status == "passed");
    CHECK(rep.branches[1].status == "passed");
    // Dropping from TopEntry/TopMerge onto GroundHall creates a detectable vertical drop shortcut.
    CHECK_FALSE(rep.drop_shortcuts.empty());
}

TEST_CASE("analyze_topology detects one-way dead ends, ball-lock softlocks, and checkpoint softlocks",
          "[topology][softlock]") {
    using namespace btk::verify;

    SECTION("One-way drop into inescapable lower basin is detected") {
        std::vector<btk::extract::SceneObject> scene = {
            make_floor_slab("Main", 0, 30, 0, 8, 10),
            // Dead-end pit 6u below Main (ball can fall in, cannot climb out!)
            make_floor_slab("DeadPit", 10, 20, 10, 18, 4),
            make_marker("PS_FourFlames_01", "PS_Levelstart", {3, 10, 4}),
            make_marker("PE_Balloon_01", "PE_Levelende", {27, 10, 4}),
        };
        const auto rep = analyze_topology(scene);
        INFO(rep.to_json());
        CHECK(rep.status == "failed");
        CHECK(rep.finish_reachable);
        REQUIRE_FALSE(rep.traps.empty());
        bool saw_dead_end = false;
        for (const auto& t : rep.traps) {
            if (t.kind == "one_way_dead_end") saw_dead_end = true;
        }
        CHECK(saw_dead_end);
    }

    SECTION("Stone transformer with no way back before PE_Balloon triggers ball_lock softlock") {
        std::vector<btk::extract::SceneObject> scene = {
            make_floor_slab("Bridge", 0, 32, 0, 6, 0),
            make_marker("PS_FourFlames_01", "PS_Levelstart", {3, 0, 3}),
            // Mandatory Stone transformer across the bridge with no Wood/Paper trafo afterward!
            make_marker("P_Trafo_Stone_01", "P_Trafo_Stone", {16, 2, 3}),
            make_marker("PE_Balloon_01", "PE_Levelende", {29, 0, 3}),
        };
        const auto rep = analyze_topology(scene);
        INFO(rep.to_json());
        CHECK(rep.status == "failed");
        bool saw_ball_lock = false;
        for (const auto& t : rep.traps) {
            if (t.kind == "ball_lock" && t.ball == "Stone") saw_ball_lock = true;
        }
        CHECK(saw_ball_lock);
    }

    SECTION("Checkpoint placed inside an inescapable dead-end triggers checkpoint_softlock") {
        std::vector<btk::extract::SceneObject> scene = {
            make_floor_slab("Upper", 0, 30, 0, 6, 10),
            make_floor_slab("Pit", 10, 20, 8, 16, 4),
            make_marker("PS_FourFlames_01", "PS_Levelstart", {3, 10, 3}),
            make_marker("PC_TwoFlames_01", "PC_Checkpoints", {15, 4, 12}),
            make_marker("PE_Balloon_01", "PE_Levelende", {27, 10, 3}),
        };
        const auto rep = analyze_topology(scene);
        INFO(rep.to_json());
        CHECK(rep.status == "failed");
        bool saw_cp_lock = false;
        for (const auto& t : rep.traps) {
            if (t.kind == "checkpoint_softlock") saw_cp_lock = true;
        }
        CHECK(saw_cp_lock);
    }
}

TEST_CASE("analyze_space tracks triple-layer revisits and analyze_revisit_occlusion isolates occluded passes",
          "[topology][occlusion]") {
    using namespace btk::verify;

    // A 3-story tower where a wide solid canopy roof covers the ground pass (y=0) completely
    // from all 4 overhead camera angles, while the top pass (y=18) above the roof is completely clear.
    std::vector<btk::extract::SceneObject> scene = {
        make_floor_slab("Ground", -10, 30, -10, 10, 0),
        make_floor_slab("MidDeck", -10, 30, -10, 10, 9),
        // Huge solid roof covering Ground & MidDeck at y=16
        make_floor_slab("SolidRoof", -60, 80, -60, 60, 16),
        make_floor_slab("TopDeck", -10, 30, -10, 10, 24),
    };

    // Build a continuous-per-segment trace visiting the central tower volume 3 times at y=2, 11, 26
    // (ball center = floor + 2). Separate visits with a frame break to represent distinct passes.
    std::vector<TraceRow> trace;
    int f = 1;
    // Pass 1: Ground floor (y=2, under SolidRoof -> occluded!)
    for (int i = 0; i <= 10; ++i) {
        trace.push_back({f++, {double(i * 2), 2.0, 0.0}, 1, "Ball_Wood", "", 1});
    }
    f += 100; // travel outside tower
    // Pass 2: MidDeck (y=11, under SolidRoof -> occluded!)
    for (int i = 0; i <= 10; ++i) {
        trace.push_back({f++, {double(20 - i * 2), 11.0, 0.0}, 1, "Ball_Paper", "", 1});
    }
    f += 100;
    // Pass 3: TopDeck (y=26, above SolidRoof -> completely clear!)
    for (int i = 0; i <= 10; ++i) {
        trace.push_back({f++, {double(i * 2), 26.0, 0.0}, 1, "Ball_Wood", "", 1});
    }

    std::vector<TraceArea> areas = {
        {"Tower", {-5, -2, -8}, {25, 30, 8}, "hub"},
    };
    PacingOptions pace;
    pace.cell_size = 10.0;
    pace.areas = areas;

    const auto sp_doc = btk::core::JsonDoc::parse(analyze_space(trace, pace));
    CHECK(btk::core::json_int(sp_doc.root(), "max_column_layers").value_or(0) == 3);
    CHECK(btk::core::json_int(sp_doc.root(), "triple_visit_columns").value_or(0) >= 1);
    auto* a0 = yyjson_arr_get_first(yyjson_obj_get(sp_doc.root(), "areas"));
    REQUIRE(a0 != nullptr);
    CHECK(btk::core::json_int(a0, "visit_count").value_or(0) == 3);
    CHECK(btk::core::json_int(a0, "distinct_layers").value_or(0) == 3);

    const auto occ = analyze_revisit_occlusion(scene, trace, areas);
    INFO(occ.to_json());
    CHECK(occ.areas_checked == 1);
    CHECK(occ.multi_visit_areas == 1);
    REQUIRE(occ.visits.size() == 3);
    CHECK(occ.visits[0].blind_spots > 0); // Pass 1 under SolidRoof is blind!
    CHECK(occ.visits[1].blind_spots > 0); // Pass 2 under SolidRoof is blind!
    CHECK(occ.visits[2].blind_spots == 0); // Pass 3 above SolidRoof is clear!
    CHECK(occ.visits[2].status == "passed");
}

TEST_CASE("compile_scene_shortcuts validates freeform movie, steer, landing, and blocked specs", "[topology][specialized]") {
    using namespace btk::verify;
    const std::string valid_json = R"({
        "version": 1,
        "require_checkpoints": 1,
        "baseline": {
            "ball": "Wood",
            "sector": 1,
            "frames": 4800,
            "movie": "main.tas.json"
        },
        "shortcuts": [
            {
                "id": "upper_drop",
                "expect": "faster",
                "min_saved_frames": 30,
                "tradeoff": "Timed drop from visit 2 onto finish deck",
                "steer": [[10.0, 0.0], {"point": [18.0, 0.0], "drive": 15}],
                "departure": [10.0, 10.0, 0.0],
                "landing": [18.0, 0.0, 0.0],
                "landing_radius": 3.5
            },
            {
                "id": "blocked_skip",
                "expect": "blocked",
                "require_checkpoints": 2,
                "movie": "skip.tas.json"
            }
        ]
    })";
    auto doc = btk::core::JsonDoc::parse(valid_json);
    const auto spec = compile_scene_shortcuts(doc.root(), "/tmp/example_spec");
    CHECK(spec.baseline.id == "normal");
    CHECK(spec.baseline.require_checkpoints == 1);
    REQUIRE(spec.baseline.movie.has_value());
    CHECK(*spec.baseline.movie == std::filesystem::path("/tmp/example_spec/main.tas.json"));
    REQUIRE(spec.shortcuts.size() == 2);
    CHECK(spec.shortcuts[0].id == "upper_drop");
    CHECK(spec.shortcuts[0].min_saved_frames == 30);
    REQUIRE(spec.shortcuts[0].steer.size() == 2);
    CHECK(spec.shortcuts[0].steer[1].is_drive);
    CHECK(spec.shortcuts[0].steer[1].frames == 15);
    REQUIRE(spec.shortcuts[0].landing.has_value());
    CHECK(spec.shortcuts[0].landing->radius == Catch::Approx(3.5));
    CHECK(spec.shortcuts[1].expect == "blocked");
    CHECK(spec.shortcuts[1].require_checkpoints == 2);

    const std::string bad_landing = R"({
        "version": 1,
        "baseline": {"steer": [[0, 0]]},
        "shortcuts": [{
            "id": "bad",
            "steer": [[1, 0]],
            "departure": [0, 5, 0],
            "landing": [5, 5, 0]
        }]
    })";
    auto bad_doc = btk::core::JsonDoc::parse(bad_landing);
    CHECK_THROWS_AS(compile_scene_shortcuts(bad_doc.root(), ""), std::invalid_argument);

    const std::string both_modes = R"({
        "version": 1,
        "baseline": {"movie": "a.json", "steer": [[0, 0]]},
        "shortcuts": [{"id": "s1", "steer": [[1, 0]]}]
    })";
    auto both_doc = btk::core::JsonDoc::parse(both_modes);
    CHECK_THROWS_AS(compile_scene_shortcuts(both_doc.root(), ""), std::invalid_argument);
}
