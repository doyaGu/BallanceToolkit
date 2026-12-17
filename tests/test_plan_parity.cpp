#include <catch2/catch_test_macros.hpp>

#include "btk/core/json_util.hpp"
#include "btk/core/path.hpp"
#include "btk/plan/archetypes.hpp"
#include "btk/plan/compiler.hpp"
#include "btk/plan/returns.hpp"
#include "btk/plan/router.hpp"
#include "btk/route/layout.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <string>
#include <vector>

TEST_CASE("plan::route_free_segment handles nonzero starting pitch and obstructed launches", "[plan][router]") {
    using namespace btk::plan;

    // 1. Long nonzero-pitch corridor where direct cubic shortcut is out of range (> 45u),
    // forcing A* init_entries smooth launch onto the level lattice.
    {
        CorridorRequest req;
        req.edge_id = "pitch_long";
        req.start = {0.0, 0.0, 0.0, {1.0, 0.0}, 0.20, "floor", 5.0};
        req.goal = {70.0, 5.0, 10.0, {1.0, 0.0}, 0.0, "floor", 5.0};
        const auto fc = route_free_segment(req, {}, 2500);
        REQUIRE(fc.world_points.size() >= 10);
        // Verify initial tangent matches start.slope = 0.20
        const auto seg_doc = btk::core::JsonDoc::parse(fc.segments_json);
        const auto samples = btk::core::sample_path(seg_doc.root(), 2.0, 0.025);
        REQUIRE(!samples.empty());
        CHECK(std::abs(samples.front().slope - 0.20) < 0.02);
        CHECK(std::abs(fc.world_points.back().x - 70.0) < 1e-3);
        CHECK(std::abs(fc.world_points.back().y - 5.0) < 1e-3);
        CHECK(std::abs(fc.world_points.back().z - 10.0) < 1e-3);
    }

    // 2. Nonzero starting pitch with an obstacle blocking straight launches (+S and +2S),
    // forcing the router to take a curved launch transition (R, R) or (R, -R).
    {
        CorridorRequest req;
        req.edge_id = "pitch_curved_launch";
        req.start = {0.0, 0.0, 0.0, {1.0, 0.0}, 0.15, "floor", 5.0};
        req.goal = {50.0, 2.5, 25.0, {1.0, 0.0}, 0.0, "floor", 5.0};
        req.grid_step = 10.0;
        std::vector<SpaceVolume> obs{
            {"obs:front_wall", "obstacle", {12.5, 22.0, -5.0, 10.0, -1.5, 1.5}},
        };
        const auto fc = route_free_segment(req, obs, 2500);
        REQUIRE(fc.world_points.size() >= 8);
        CHECK(std::abs(fc.world_points.back().x - 50.0) < 1e-3);
        CHECK(std::abs(fc.world_points.back().z - 25.0) < 1e-3);
    }

    // 3. Nonzero starting pitch completely boxed in at start -> invalid_constraint
    {
        CorridorRequest req;
        req.edge_id = "pitch_boxed";
        req.start = {0.0, 0.0, 0.0, {1.0, 0.0}, 0.20, "floor", 5.0};
        req.goal = {50.0, 0.0, 0.0, {1.0, 0.0}, 0.0, "floor", 5.0};
        std::vector<SpaceVolume> obs{
            {"obs:cage", "obstacle", {2.0, 25.0, -6.0, 12.0, -25.0, 25.0}},
        };
        bool threw_invalid = false;
        try {
            (void)route_free_segment(req, obs, 1500);
        } catch (const PlanFailure& ex) {
            threw_invalid = (ex.error_class() == "invalid_constraint");
        }
        CHECK(threw_invalid);
    }
}

TEST_CASE("plan::route_free_segment supports flat-level 3D vertical detours over obstacles", "[plan][router]") {
    using namespace btk::plan;

    // Start and goal are both at y = 0, separated along +X by 55u.
    // A wide wall spanning Z in [-100, 100] and Y in [-5, 3] forces the corridor
    // to climb above y = 3 and descend back to y = 0!
    CorridorRequest req;
    req.edge_id = "flat_3d_hop";
    req.start = {0.0, 0.0, 0.0, {1.0, 0.0}, 0.0, "floor", 5.0};
    req.goal = {55.0, 0.0, 0.0, {1.0, 0.0}, 0.0, "floor", 5.0};
    std::vector<SpaceVolume> obs{
        {"obs:wide_barrier", "obstacle", {22.0, 32.0, -6.0, 2.5, -90.0, 90.0}},
    };

    const auto fc = route_free_segment(req, obs, 4000);
    REQUIRE(fc.world_points.size() >= 6);
    double max_y = -1e9;
    for (const auto& pt : fc.world_points) {
        max_y = std::max(max_y, pt.y);
    }
    CHECK(max_y > 2.5);
    CHECK(std::abs(fc.world_points.back().x - 55.0) < 1e-3);
    CHECK(std::abs(fc.world_points.back().y) < 1e-3);
}

TEST_CASE("plan::plan_corridor_set performs multi-step permutation backtracking and detects priority_conflict", "[plan][router]") {
    using namespace btk::plan;

    // Three corridors inside a narrow vertical slot y in [-4, 15], z in [-5, 5] between two walls:
    // Upper/lower walls leave a single narrow horizontal channel in Z for only one straight passage,
    // while e0 and e2 can take detours if ordered properly, or test 3-edge ordering:
    // e0 (priority 1): (0,0,0) -> (50,0,0), takes the direct corridor through x=20..30, z=0 if routed first.
    // e1 (priority 2): (0,0,15) -> (50,0,15), independent lane.
    // e2 (priority 3): (25,0,-12) -> (25,0,12) heading +Z through a tight gate at x in [20,30] that
    // is blocked in +/-X if e0 already took x=25,z=0, whereas if e2 routes BEFORE e0, e0 can hop over e2!
    // Wait: make walls box in e2 everywhere EXCEPT x=25, z in [-12,12], y=0 so e2 can ONLY go straight,
    // while e0 has room to climb over y>10 ONLY if routed AFTER e2? Wait: e0 could go over e2 whenever,
    // UNLESS e0 starts close to gate where it needs space, OR e2 has tight bounds.
    // Better: put walls leaving two routes for e0 (straight at z=0, or loop at z=-20) and only z=0 for e2,
    // with e1 occupying z=-20? No: if e0 is priority 1, e1 is priority 2, e2 is priority 3,
    // and e0 blocks e2, swapping (e1, e2) alone does NOT help e2 because e0 is at index 0!
    // Multi-step backtracking promotes e2 ahead of e0 (2 steps back)!
    std::vector<SpaceVolume> obstacles{
        // Chute walls framing a narrow slot around x in [18, 32], z in [-16, 16] at y=0,
        // blocking Z detour for e2 while allowing e0 to detour around z = +25.
        {"obs:left_block", "obstacle", {18.0, 21.0, -8.0, 30.0, -60.0, 60.0}},
        // Wait: leave a slit at z in [-4, 4] in left_block and right_block?
        // Easier: e2 goes along +X from (10,0,0) to (40,0,0) inside a tunnel at z in [-4,4], y in [-4,4],
        // while e0 goes from (0,0,-20) to (50,0,20) and chooses to cut through (25,0,0) unless e2 went first!
    };
    obstacles.clear();

    // Tunnel walls around x in [15, 35] leaving ONLY a narrow corridor at z in [-3.5, 3.5], y in [-5, 5]
    // plus a wider outer bypass at z in [12, 22] for e0.
    // Wait: if tunnel is z in [-3.5, 3.5] and outer bypass is z in [15, 25]:
    // e0 (priority 1): (0,0,0) -> (50,0,0). Straight line goes right through z=0 tunnel!
    // e1 (priority 2): (0,0,-25) -> (50,0,-25). Unrelated lane, sits between e0 and e2 in `ordered`.
    // e2 (priority 3): (10,0,0) -> (40,0,0) with tight bounds? No, if e2 starts at (12,0,0) -> (38,0,0),
    // wait: e0's tunnel blocks e2 ONLY if e2 cannot bypass! Give e2 a cage around z in [-8, 8], y in [-8, 8]
    // except e0 starts outside it:
    // Actually: e0 starts at (0,0,0) -> (50,0,0) (width 5). Wait if both start and end at z=0, e0's start/goal
    // would collide with e2's corridor if they overlap at (12,0,0).
    // Make e2 cross perpendicularly at z: (25, 0, -18) -> (25, 0, 18) heading +Z!
    // Tunnel walls force e2 to pass through x in [21, 29], y in [-5, 5]:
    obstacles.push_back({"obs:e2_west", "obstacle", {16.0, 20.5, -10.0, 30.0, -30.0, -10.0}});
    obstacles.push_back({"obs:e2_east", "obstacle", {29.5, 34.0, -10.0, 30.0, -30.0, -10.0}});
    obstacles.push_back({"obs:e2_west2", "obstacle", {16.0, 20.5, -10.0, 30.0, 10.0, 30.0}});
    obstacles.push_back({"obs:e2_east2", "obstacle", {29.5, 34.0, -10.0, 30.0, 10.0, 30.0}});
    // Ceiling over x in [20, 30] at y in [6, 30] so e2 cannot hop over e0 at x=25,z=0,
    // while e0 CAN detour around z = -35 or z = +35!
    obstacles.push_back({"obs:ceiling_mid", "obstacle", {16.0, 34.0, 6.0, 30.0, -30.0, 30.0}});
    obstacles.push_back({"obs:floor_mid", "obstacle", {16.0, 34.0, -35.0, -6.0, -30.0, 30.0}});

    CorridorRequest e0;
    e0.edge_id = "e0";
    e0.priority = 1;
    e0.start = {0.0, 0.0, 0.0, {1.0, 0.0}, 0.0, "floor", 5.0};
    e0.goal = {50.0, 0.0, 0.0, {1.0, 0.0}, 0.0, "floor", 5.0};

    CorridorRequest e1;
    e1.edge_id = "e1";
    e1.priority = 2;
    e1.start = {0.0, 0.0, -45.0, {1.0, 0.0}, 0.0, "floor", 5.0};
    e1.goal = {50.0, 0.0, -45.0, {1.0, 0.0}, 0.0, "floor", 5.0};

    CorridorRequest e2;
    e2.edge_id = "e2";
    e2.priority = 3;
    e2.start = {25.0, 0.0, -22.0, {0.0, 1.0}, 0.0, "floor", 5.0};
    e2.goal = {25.0, 0.0, 22.0, {0.0, 1.0}, 0.0, "floor", 5.0};

    // With e0 at index 0, e1 at index 1, e2 at index 2:
    // Single adjacent swap (e1 <-> e2) still leaves e0 before e2, so e2 remains blocked!
    // Multi-step backtracking promotes e2 ahead of e0, letting e0 detour around z = +35!
    const auto [routed, log] = plan_corridor_set({e0, e1, e2}, obstacles, 3000);
    CHECK(routed.size() == 3);
    REQUIRE(!log.empty());
    CHECK(log.front().promoted_edge == "e2");

    // 2. True mutual priority_conflict: two corridors whose endpoints lie inside the same single-width slot
    std::vector<SpaceVolume> tight_slot{
        {"obs:north_wall", "obstacle", {-20.0, 60.0, -15.0, 35.0, 5.5, 80.0}},
        {"obs:south_wall", "obstacle", {-20.0, 60.0, -15.0, 35.0, -80.0, -5.5}},
        {"obs:ceil", "obstacle", {-20.0, 60.0, 6.0, 35.0, -6.0, 6.0}},
        {"obs:floor", "obstacle", {-20.0, 60.0, -35.0, -6.0, -6.0, 6.0}},
    };
    CorridorRequest c_a;
    c_a.edge_id = "ca";
    c_a.priority = 1;
    c_a.start = {0.0, 0.0, 0.0, {1.0, 0.0}, 0.0, "floor", 5.0};
    c_a.goal = {40.0, 0.0, 0.0, {1.0, 0.0}, 0.0, "floor", 5.0};

    CorridorRequest c_b;
    c_b.edge_id = "cb";
    c_b.priority = 2;
    c_b.start = {5.0, 0.0, 0.0, {1.0, 0.0}, 0.0, "floor", 5.0};
    c_b.goal = {35.0, 0.0, 0.0, {1.0, 0.0}, 0.0, "floor", 5.0};

    bool threw_conflict = false;
    try {
        (void)plan_corridor_set({c_a, c_b}, tight_slot, 1500);
    } catch (const PlanFailure& ex) {
        threw_conflict = (ex.error_class() == "priority_conflict");
        CHECK(!ex.conflicting_edges().empty());
    }
    CHECK(threw_conflict);
}

TEST_CASE("plan::compiler matches Python parameter names, _resolve_loopback_landings, and order-independent graph_sha256", "[plan][compiler]") {
    using namespace btk::plan;

    // 1. Order-independent graph_sha256
    const std::string g_order1 = R"({
        "schema_version": 1,
        "name": "HashOrderTest",
        "start": {"x": 0, "z": 0, "heading": "+x", "ball": "Wood"},
        "decks": [{"id": 0, "y": 0.0}, {"id": 1, "y": 15.0}],
        "obstacles": [
            {"id": "ob_a", "box": [10, 15, -5, 5, 10, 15]},
            {"id": "ob_b", "box": [20, 25, -5, 5, 20, 25]}
        ],
        "nodes": [
            {"id": "n0", "sector": 1, "deck": 0, "kind": "hub", "order": 0},
            {"id": "n1", "sector": 1, "deck": 0, "kind": "chamber", "order": 1}
        ],
        "edges": [
            {"id": "e0", "from": "n0", "to": "n1", "sector": 1, "role": "main", "kind": "road", "priority": 1, "params": {"length": 20}},
            {"id": "e1", "from": "n0", "sector": 1, "role": "decoy_deadend", "kind": "deadend", "priority": 2}
        ],
        "overrides": {
            "e0": {"set": {"road": 25}},
            "e1__road": {"set": {"road": 15}}
        }
    })";
    const std::string g_order2 = R"({
        "schema_version": 1,
        "name": "HashOrderTest",
        "start": {"x": 0, "z": 0, "heading": "+x", "ball": "Wood"},
        "decks": [{"id": 1, "y": 15.0}, {"id": 0, "y": 0.0}],
        "obstacles": [
            {"id": "ob_b", "box": [20, 25, -5, 5, 20, 25]},
            {"id": "ob_a", "box": [10, 15, -5, 5, 10, 15]}
        ],
        "nodes": [
            {"id": "n1", "sector": 1, "deck": 0, "kind": "chamber", "order": 1},
            {"id": "n0", "sector": 1, "deck": 0, "kind": "hub", "order": 0}
        ],
        "edges": [
            {"id": "e1", "from": "n0", "sector": 1, "role": "decoy_deadend", "kind": "deadend", "priority": 2},
            {"id": "e0", "from": "n0", "to": "n1", "sector": 1, "role": "main", "kind": "road", "priority": 1, "params": {"length": 20}}
        ],
        "overrides": {
            "e1__road": {"set": {"road": 15}},
            "e0": {"set": {"road": 25}}
        }
    })";
    const auto p1 = plan_level_graph_text(g_order1, 2000, false);
    const auto p2 = plan_level_graph_text(g_order2, 2000, false);
    CHECK(p1.graph_sha256 == p2.graph_sha256);

    // 2. All ~10 branch & main edge parameter names + _resolve_loopback_landings
    const std::string g_params = R"({
        "schema_version": 1,
        "name": "ParamParityTest",
        "start": {"x": 0, "z": 0, "heading": "+x", "ball": "Wood"},
        "decks": [{"id": 0, "y": 0.0}, {"id": 1, "y": 12.0}],
        "nodes": [
            {"id": "n_start", "sector": 1, "deck": 1, "kind": "hub", "order": 0, "area": [20, 20], "exit": "straight"},
            {"id": "n_mid", "sector": 1, "deck": 0, "kind": "hub", "order": 1, "area": [20, 20], "exit": "straight"},
            {"id": "n_fan", "sector": 2, "deck": 0, "kind": "hub", "order": 0, "area": [20, 20], "exit": "straight"},
            {"id": "n_gate", "sector": 2, "deck": 0, "kind": "hub", "order": 1, "area": [20, 20], "exit": "straight"},
            {"id": "n_alc", "sector": 2, "deck": 0, "kind": "hub", "order": 2, "area": [20, 20], "exit": "straight"},
            {"id": "n_end", "sector": 2, "deck": 0, "kind": "chamber", "order": 3, "area": [20, 20], "exit": "straight"}
        ],
        "edges": [
            {
                "id": "m_drop", "from": "n_start", "to": "n_mid", "sector": 1, "role": "main", "kind": "drop_shaft",
                "params": {"landing": [20, 20], "landing_radius": 6.0, "after_steps": [{"road": 10}]}
            },
            {
                "id": "b_loop_drop", "from": "n_start", "sector": 1, "role": "decoy_loopback", "kind": "loopback_drop",
                "side": "left",
                "params": {
                    "approach": 15.0, "lip": 7.5, "post_length": 20.0,
                    "landing_size": [15, 15], "landing_radius": 5.0, "min_stable_frames": 20
                }
            },
            {
                "id": "b_loop_onto", "from": "n_start", "to": "n_mid", "sector": 1, "role": "decoy_loopback", "kind": "loopback_drop",
                "side": "right",
                "params": {
                    "drop_onto_target": true, "lip": 10.0,
                    "landing": {"sector": 1, "radius": 6.5}
                }
            },
            {
                "id": "m_road_steps", "from": "n_mid", "to": "n_fan", "sector": 1, "role": "main", "kind": "road",
                "params": {"length": 15, "steps": [{"road": 10}]}
            },
            {
                "id": "b_dead", "from": "n_mid", "sector": 1, "role": "decoy_deadend", "kind": "deadend",
                "side": "left",
                "params": {"approach": 15.0, "chamber": [30, 20], "blocks": [[20.0, 0.0, 6.0]], "end_wall_offset": -4.0}
            },
            {
                "id": "b_trap", "from": "n_mid", "sector": 1, "role": "decoy_trap", "kind": "trap_rail",
                "side": "right",
                "params": {"approach": 12.5, "rail_length": 20.0, "trap_mode": "softlock", "recovery_strategy": "restart_sector"}
            },
            {
                "id": "m_fan", "from": "n_fan", "to": "n_gate", "sector": 2, "role": "main", "kind": "fan_shaft",
                "ball": "Paper",
                "params": {"area": [20, 20], "rise": 10.0, "fan_at": [10.0, 2.5]}
            },
            {
                "id": "b_alt", "from": "n_fan", "to": "n_gate", "sector": 2, "role": "alt_main", "kind": "road",
                "side": "left",
                "params": {"out_length": 20.0, "mid_length": 35.0, "in_length": 25.0}
            },
            {
                "id": "b_gate", "from": "n_fan", "sector": 2, "role": "decoy_gate", "kind": "gate_plates",
                "side": "right",
                "params": {"approach": 15.0, "far_length": 25.0, "gate_kind": "ball_kind", "blocked_ball": "paper", "allowed_ball": "wood", "module": "P_Modul_30"}
            },
            {
                "id": "m_gate", "from": "n_gate", "to": "n_alc", "sector": 2, "role": "main", "kind": "gate_plates",
                "params": {"approach": 12.5, "module": "P_Modul_30", "far_length": 20.0}
            },
            {
                "id": "b_alc", "from": "n_alc", "sector": 2, "role": "optional", "kind": "trafo_alcove",
                "side": "left",
                "params": {"approach": 12.5, "trafo": "stone", "turnaround": [20, 20]}
            },
            {
                "id": "m_end", "from": "n_alc", "to": "n_end", "sector": 2, "role": "main", "kind": "road",
                "params": {"length": 15}
            }
        ]
    })";
    const auto p_res = plan_level_graph_text(g_params, 2500, false);
    auto rdoc = btk::core::JsonDoc::parse(p_res.route_json);
    yyjson_val* sectors = yyjson_obj_get(rdoc.root(), "sectors");
    REQUIRE(yyjson_arr_size(sectors) == 2);

    // Index all pieces & branches by id
    std::map<std::string, yyjson_val*> pieces;
    std::map<std::string, yyjson_val*> branches;
    {
        std::size_t si = 0, sm = 0, pi = 0, pm = 0, bi = 0, bm = 0;
        yyjson_val *sec = nullptr, *pc = nullptr, *br = nullptr;
        yyjson_arr_foreach(sectors, si, sm, sec) {
            yyjson_arr_foreach(sec, pi, pm, pc) {
                if (auto id = btk::core::json_str(pc, "id")) pieces[std::string(*id)] = pc;
                yyjson_arr_foreach(yyjson_obj_get(pc, "branches"), bi, bm, br) {
                    if (auto bid = btk::core::json_str(br, "id")) branches[std::string(*bid)] = br;
                    std::size_t rpi = 0, rpm = 0;
                    yyjson_val* rpc = nullptr;
                    yyjson_arr_foreach(yyjson_obj_get(br, "route"), rpi, rpm, rpc) {
                        if (auto rid = btk::core::json_str(rpc, "id")) pieces[std::string(*rid)] = rpc;
                    }
                }
            }
        }
    }

    // drop_shaft: deck_ys[1] - deck_ys[0] = 12, landing [20, 20], landing_radius 6.0, after_steps
    REQUIRE(pieces.contains("m_drop"));
    yyjson_val* mdrop_ds = yyjson_obj_get(pieces["m_drop"], "drop_shaft");
    CHECK(btk::core::json_num(mdrop_ds, "drop") == 12.0);
    CHECK(btk::core::json_num(mdrop_ds, "landing_radius") == 6.0);
    CHECK(yyjson_get_num(yyjson_arr_get(yyjson_obj_get(mdrop_ds, "landing"), 0)) == 20.0);
    REQUIRE(pieces.contains("m_drop__after0"));
    CHECK(btk::core::json_num(pieces["m_drop__after0"], "road") == 10.0);

    // road steps
    REQUIRE(pieces.contains("m_road_steps__s0"));
    CHECK(btk::core::json_num(pieces["m_road_steps__s0"], "road") == 10.0);

    // fan_shaft fan_at
    REQUIRE(pieces.contains("m_fan"));
    yyjson_val* mfan_fa = yyjson_obj_get(yyjson_obj_get(pieces["m_fan"], "fan_shaft"), "fan_at");
    REQUIRE(yyjson_arr_size(mfan_fa) == 2);
    CHECK(yyjson_get_num(yyjson_arr_get(mfan_fa, 0)) == 10.0);
    CHECK(yyjson_get_num(yyjson_arr_get(mfan_fa, 1)) == 2.5);

    // gate_plates main
    REQUIRE(pieces.contains("m_gate__near"));
    CHECK(btk::core::json_num(pieces["m_gate__near"], "road") == 12.5);
    CHECK(btk::core::json_str(pieces["m_gate"], "module") == "P_Modul_30");
    CHECK(btk::core::json_num(pieces["m_gate__far"], "road") == 20.0);

    // trafo_alcove
    REQUIRE(pieces.contains("b_alc__r1"));
    CHECK(btk::core::json_num(pieces["b_alc__r1"], "road") == 12.5);
    CHECK(btk::core::json_str(pieces["b_alc__trafo"], "trafo") == "Stone");
    CHECK(yyjson_get_num(yyjson_arr_get(yyjson_obj_get(pieces["b_alc__pad"], "area"), 0)) == 20.0);

    // decoy_deadend
    REQUIRE(branches.contains("b_dead"));
    CHECK(btk::core::json_num(branches["b_dead"], "end_wall_offset") == -4.0);
    CHECK(btk::core::json_num(pieces["b_dead__road"], "road") == 15.0);
    CHECK(yyjson_get_num(yyjson_arr_get(yyjson_obj_get(pieces["b_dead__chamber"], "area"), 0)) == 30.0);
    CHECK(yyjson_arr_size(yyjson_obj_get(pieces["b_dead__chamber"], "blocks")) == 1);

    // decoy_trap
    REQUIRE(branches.contains("b_trap"));
    CHECK(btk::core::json_str(branches["b_trap"], "trap_mode") == "softlock");
    CHECK(btk::core::json_str(branches["b_trap"], "recovery_strategy") == "restart_sector");
    CHECK(btk::core::json_num(pieces["b_trap__road"], "road") == 12.5);
    CHECK(btk::core::json_num(pieces["b_trap__rail"], "rail") == 20.0);

    // decoy_gate
    REQUIRE(branches.contains("b_gate"));
    CHECK(btk::core::json_num(pieces["b_gate__near"], "road") == 15.0);
    CHECK(btk::core::json_str(pieces["b_gate__gate"], "module") == "P_Modul_30");
    CHECK(btk::core::json_num(pieces["b_gate__far"], "road") == 25.0);
    CHECK(btk::core::json_str(yyjson_obj_get(branches["b_gate"], "gate"), "blocked_ball") == "Paper");

    // alt_main in_length
    REQUIRE(pieces.contains("b_alt__out"));
    CHECK(btk::core::json_num(pieces["b_alt__out"], "road") == 20.0);
    CHECK(btk::core::json_num(pieces["b_alt__mid"], "road") == 35.0);
    CHECK(btk::core::json_num(pieces["b_alt__in"], "road") == 25.0);

    // decoy_loopback + _resolve_loopback_landings
    REQUIRE(branches.contains("b_loop_drop"));
    CHECK(btk::core::json_num(pieces["b_loop_drop__entry"], "road") == 15.0);
    CHECK(btk::core::json_num(pieces["b_loop_drop__post"], "road") == 20.0);
    yyjson_val* l1 = yyjson_obj_get(branches["b_loop_drop"], "landing");
    REQUIRE(l1 != nullptr);
    CHECK(yyjson_arr_size(yyjson_obj_get(l1, "center")) == 3);
    CHECK(yyjson_arr_size(yyjson_obj_get(l1, "post_landing_point")) == 3);

    REQUIRE(branches.contains("b_loop_onto"));
    CHECK(btk::core::json_num(pieces["b_loop_onto__lip"], "road") == 10.0);
    yyjson_val* l2 = yyjson_obj_get(branches["b_loop_onto"], "landing");
    REQUIRE(l2 != nullptr);
    CHECK(btk::core::json_num(l2, "radius") == 6.5);
    CHECK(yyjson_arr_size(yyjson_obj_get(l2, "center")) == 3);
    CHECK(yyjson_arr_size(yyjson_obj_get(l2, "post_landing_point")) == 3);
}

TEST_CASE("plan::plan_return handles non-straight exits, props/latch sweeps, and checkpoint/balloon invariants", "[plan][returns]") {
    using namespace btk::plan;

    // 1. Area with non-straight main exit ("exit": "left") must allow "straight" return exit
    //    and reject "left" (which is occupied by the main exit!).
    auto rdoc_exit = btk::core::JsonDoc::parse(R"({
        "schema_version": 1,
        "name": "ReturnNonStraight",
        "start": {"x": 0, "z": 0, "heading": "+x"},
        "sectors": [
            [
                {"road": 10},
                {"area": [15, 15], "name": "a1", "exit": "left"},
                {"road": 15}
            ],
            [
                {"road": 15},
                {"turn": "left"},
                {"road": 45},
                {"turn": "left"},
                {"area": [15, 15], "name": "a2", "exit": "left"},
                {"road": 15}
            ]
        ]
    })");

    // Requesting "left" on a2 must fail because "left" is used by a2's main exit
    CHECK_THROWS_AS(
        plan_return(rdoc_exit.root(), "a2", "a1", "ret_bad", "left", "straight", 1200),
        std::invalid_argument);

    // Requesting "straight" on a2 and "straight" on a1 must succeed!
    const auto ret = plan_return(rdoc_exit.root(), "a2", "a1", "ret_straight", "straight", "straight", 5000);
    CHECK(ret.preview.side == "straight");
    CHECK(ret.preview.target_side == "straight");
    CHECK(!ret.preview.points.empty());

    // Verify checkpoints and balloon are unchanged after inserting return branch
    const auto before_lay = btk::route::layout_route(rdoc_exit.root());
    auto updated_doc = btk::core::JsonDoc::parse(ret.updated_route_json);
    const auto after_lay = btk::route::layout_route(updated_doc.root());
    REQUIRE(after_lay.checkpoints.size() == before_lay.checkpoints.size());
    for (std::size_t i = 0; i < before_lay.checkpoints.size(); ++i) {
        CHECK(std::abs(after_lay.checkpoints[i].position.x - before_lay.checkpoints[i].position.x) < 1e-5);
        CHECK(std::abs(after_lay.checkpoints[i].position.z - before_lay.checkpoints[i].position.z) < 1e-5);
    }
    REQUIRE(after_lay.balloon.has_value() == before_lay.balloon.has_value());
    if (before_lay.balloon.has_value()) {
        CHECK(std::abs(after_lay.balloon->position.x - before_lay.balloon->position.x) < 1e-5);
        CHECK(std::abs(after_lay.balloon->position.z - before_lay.balloon->position.z) < 1e-5);
    }

    // 2. Props + swept latch move obstacle avoidance:
    //    Place a prop outside the right port (x=82, z=-33) whose swept latch move sweeps
    //    across a2's right-side exit (74.73, -37.5), forcing plan_return to choose "left".
    auto rdoc_prop = btk::core::JsonDoc::parse(R"({
        "schema_version": 1,
        "name": "ReturnPropSweep",
        "start": {"x": 0, "z": 0, "heading": "+x"},
        "prop_defs": {
            "gate_bar": {
                "parts": [{"box": {"center": [0, 0, 0], "half": [4, 4, 4]}}]
            }
        },
        "props": [
            {"name": "mover_1", "def": "gate_bar", "position": [82, 0, -33]}
        ],
        "scripts": [
            {
                "kind": "latch",
                "moves": [
                    {"target": "mover_1", "from": [82, 0, -33], "to": [72, 0, -33]}
                ]
            }
        ],
        "sectors": [
            [
                {"road": 10},
                {"area": [15, 15], "name": "a1", "exit": "straight"},
                {"road": 10}
            ],
            [
                {"road": 15},
                {"turn": "right"},
                {"road": 40},
                {"turn": "right"},
                {"area": [15, 15], "name": "a2", "exit": "straight"},
                {"road": 10}
            ]
        ]
    })");
    // Swept latch box covers x in [65.07, 98.93], z in [-39.93, -26.07], blocking a2's right port
    // (74.73, -37.5) solely via the swept latch move and forcing plan_return onto "left".
    const auto ret_prop = plan_return(rdoc_prop.root(), "a2", "a1", "ret_avoid_prop", std::nullopt, std::nullopt, 8000);
    CHECK(!ret_prop.preview.points.empty());
    // Must not exit via "right" directly into the swept latch barrier at z=-33
    CHECK(ret_prop.preview.side == "left");
}
