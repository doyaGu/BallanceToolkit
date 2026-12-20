#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "btk/autoplay/objectives.hpp"
#include "btk/autoplay/refine.hpp"
#include "btk/autoplay/search.hpp"
#include "btk/autoplay/seek.hpp"
#include "btk/autoplay/seek_objectives.hpp"
#include "btk/autoplay/terrain.hpp"
#include "btk/runtime/bodies.hpp"
#include "btk/runtime/control.hpp"

using Catch::Matchers::WithinAbs;

namespace {

btk::autoplay::Terrain make_flat_grid(int x0, int x1, int z0, int z1, double y = 0.0) {
    btk::autoplay::Terrain t;
    for (int i = x0; i <= x1; ++i) {
        for (int j = z0; j <= z1; ++j) {
            t.layers.push_cell_one(btk::autoplay::pack_cell(i, j), y);
        }
    }
    return t;
}

} // namespace

TEST_CASE("Rail turns require parallel runs and a connecting bend at the same height", "[phase4][autoplay]") {
    using namespace btk::autoplay;
    Terrain ground;
    for (int z = 0; z <= 32; ++z) {
        for (int x : {0, 1, 15, 16}) ground.layers.push_cell_one(pack_cell(x, z), 0.0);
    }
    SteerPoint turn[6];
    const btk::core::Vec3d start{0.5, 0, 0.5}, exit{16.5, 0, -8.5};
    ground.layers.push_cell_one(pack_cell(8, 16), -12.0);
    CHECK_FALSE(rail_turn(ground, start, exit, 0, -1, turn));
    for (int z = 28; z <= 32; ++z) ground.layers.push_cell_one(pack_cell(8, z), 0.0);
    REQUIRE(rail_turn(ground, start, exit, 0, -1, turn));
    CHECK(turn[0].x == start.x);
    CHECK(turn[2].x == 8.5);
    CHECK(turn[2].z == 32.5);
    CHECK(turn[5].x == exit.x);
    CHECK(turn[5].z == start.z);
    CHECK_FALSE(rail_turn(ground, start, exit, 0, 1, turn));
}

TEST_CASE("Trough crossings require a continuous rise and descent", "[phase4][autoplay]") {
    using namespace btk::autoplay;
    Terrain ground;
    for (int i = 0; i <= 28; ++i) {
        const double height = i <= 6 ? i : i < 12 ? 12 - i : 0;
        ground.layers.push_cell_one(pack_cell(i, 0), height);
        ground.layers.push_cell_one(pack_cell(i, 1), -i);
        if (i != 7) ground.layers.push_cell_one(pack_cell(i, 2), height);
        ground.layers.push_cell_one(pack_cell(i, 3), i < 7 ? height : -12.0);
    }
    CHECK(has_trough_crossing(ground, {0.5, kBallUp, 0.5}, 1, 0));
    CHECK(has_trough_crossing(ground, {12.5, kBallUp, 0.5}, -1, 0));
    CHECK_FALSE(has_trough_crossing(ground, {0.5, kBallUp, 1.5}, 1, 0));
    CHECK_FALSE(has_trough_crossing(ground, {0.5, kBallUp, 2.5}, 1, 0));
    CHECK_FALSE(has_trough_crossing(ground, {0.5, kBallUp, 3.5}, 1, 0));
}

TEST_CASE("runtime::bind_box and box_position bind exact and generic P_Box_MF bodies", "[phase4][runtime]") {
    auto st = btk::runtime::read_state(
        R"({"frame":400,"gameplay":{"deaths":0,"checkpoints":0,"finished":false},)"
        R"("ball":{"name":"Ball_Wood","position":[0,1,0],"velocity":[0,0,0]},)"
        R"("bodies":[[10,"Ball_Wood",0,1,0],[21,"P_Box_01",10,2,5],[22,"P_Box_MF001",30,2,8]]})");

    auto b1 = btk::runtime::bind_box(st, "P_Box_01");
    REQUIRE(b1.has_value());
    CHECK(*b1 == 21);

    auto pos1 = btk::runtime::box_position(st, "P_Box_01", b1);
    REQUIRE(pos1.has_value());
    CHECK_THAT(pos1->x, WithinAbs(10.0, 1e-6));
    CHECK_THAT(pos1->z, WithinAbs(5.0, 1e-6));

    // Fallback to generic P_Box_MF001 near spawn
    auto b2 = btk::runtime::bind_box(st, "P_Box_Custom", btk::core::Vec3d{30.5, 2.0, 8.2});
    REQUIRE(b2.has_value());
    CHECK(*b2 == 22);

    // Out of range spawn does not match
    auto b3 = btk::runtime::bind_box(st, "P_Box_Custom", btk::core::Vec3d{50.0, 2.0, 8.0});
    CHECK_FALSE(b3.has_value());
}

TEST_CASE("autoplay::search clearance, nearest, and A* pathfinding", "[phase4][autoplay]") {
    auto t = make_flat_grid(0, 10, 0, 4, 2.0);
    const auto cl = btk::autoplay::terrain_clearance(t);
    REQUIRE(!cl.empty());

    const auto s = btk::autoplay::terrain_nearest(t, btk::core::Vec3d{0.5, 2.0, 2.5});
    const auto g = btk::autoplay::terrain_nearest(t, btk::core::Vec3d{10.5, 2.0, 2.5});
    REQUIRE(s.has_value());
    REQUIRE(g.has_value());
    CHECK(*s == btk::autoplay::Node{0, 2, 0});
    CHECK(*g == btk::autoplay::Node{10, 2, 0});

    const auto path = btk::autoplay::terrain_find_path(t, cl, *s, *g);
    REQUIRE(path.has_value());
    CHECK(path->size() >= 10);
    CHECK_THAT(path->front().x, WithinAbs(0.5, 1e-6));
    CHECK_THAT(path->back().x, WithinAbs(10.5, 1e-6));
}

TEST_CASE("autoplay::objectives subgoal satisfaction, binding, and push_box macro", "[phase4][autoplay]") {
    auto st = btk::runtime::read_state(
        R"({"frame":400,"gameplay":{"deaths":0,"checkpoints":1,"finished":false},)"
        R"("ball":{"name":"Ball_Wood","position":[0,1,0],"velocity":[0,0,0]},)"
        R"("bodies":[[10,"Ball_Wood",0,1,0],[30,"P_Box_01",10,1,0]]})");

    btk::autoplay::SemanticSubgoal reach_sg;
    reach_sg.subgoal_id = "g1";
    reach_sg.kind = "reach";
    reach_sg.target = {1.0, 1.0, 0.5};
    reach_sg.radius = 2.0;
    CHECK(btk::autoplay::subgoal_satisfied(reach_sg, st, 1));

    btk::autoplay::SemanticSubgoal cp_sg;
    cp_sg.subgoal_id = "cp2";
    cp_sg.kind = "checkpoint";
    cp_sg.target = {20.0, 1.0, 0.0};
    cp_sg.checkpoint_sector = 2;
    std::vector<btk::autoplay::SemanticSubgoal> goals = {cp_sg};
    btk::autoplay::bind_checkpoints(goals, st, 1);
    REQUIRE(goals[0].event_count.has_value());
    CHECK(*goals[0].event_count == 3);
    CHECK_FALSE(btk::autoplay::subgoal_satisfied(goals[0], st, 1));

    btk::autoplay::SemanticSubgoal push_sg;
    push_sg.subgoal_id = "push1";
    push_sg.kind = "push_box";
    push_sg.box_name = "P_Box_01";
    push_sg.target = {20.0, 1.0, 0.0};
    push_sg.radius = 2.0;
    auto macro = btk::autoplay::push_box_macro_commands(push_sg, st, 600);
    REQUIRE(macro.has_value());
    CHECK(macro->size() == 2);
    CHECK((*macro)[0].starts_with("steer "));
    CHECK((*macro)[1].find("push") != std::string::npos);
}

TEST_CASE("autoplay::refine coalesce_steps, road, along_with_offset, find_stretches", "[phase4][autoplay]") {
    const std::vector<std::string> cmds = {
        "step 8 1",
        "step 8 1",
        "step 4 2",
        "steer 120 1 10,0",
        "step 20 0",
        "steer 120 1 20,0",
        "steer 120 0 30,0,,push=20",
    };
    const auto merged = btk::autoplay::coalesce_steps(cmds);
    REQUIRE(merged.size() == 6);
    CHECK(merged[0] == "step 16 1");
    CHECK(merged[1] == "step 4 2");

    CHECK(btk::autoplay::is_plain_command("step 8 1"));
    CHECK_FALSE(btk::autoplay::is_plain_command("step 8 0"));
    CHECK(btk::autoplay::is_idle_settle("step 20 0"));
    CHECK(btk::autoplay::is_plain_command("steer 120 1 10,0"));
    CHECK_FALSE(btk::autoplay::is_plain_command("steer 120 0 30,0,,push=20"));

    const std::vector<bool> absorbable = {false, false, false, false, true, false, false};
    const auto stretches = btk::autoplay::find_stretches(cmds, &absorbable);
    REQUIRE(stretches.size() == 1);
    CHECK(stretches.at(0) == 6);

    std::map<int, btk::core::Vec3d> places;
    for (int f = 0; f <= 40; ++f) {
        places[f] = btk::core::Vec3d{static_cast<double>(f), 0.0, 0.0};
    }
    const auto rd = btk::autoplay::build_road(places, 0, 40);
    REQUIRE(rd.size() >= 20);
    const auto [prog, off] = btk::autoplay::along_with_offset(rd, btk::core::Vec3d{11.0, 0.0, 2.0}, 4.0);
    CHECK_THAT(prog, WithinAbs(5.5, 0.2));
    CHECK_THAT(off, WithinAbs(2.0, 1e-6));
}

TEST_CASE("autoplay::seek MovedSet and StateKey hashing", "[phase4][autoplay]") {
    btk::autoplay::MovedSet m1;
    m1.entries.push_back(btk::autoplay::MovedEntry{2, btk::autoplay::MovedEntry::Tag::Pos, {10, 2, 3}});
    m1.entries.push_back(btk::autoplay::MovedEntry{1, btk::autoplay::MovedEntry::Tag::Gone, {}});
    m1.finalize();

    btk::autoplay::MovedSet m2;
    m2.entries.push_back(btk::autoplay::MovedEntry{1, btk::autoplay::MovedEntry::Tag::Gone, {}});
    m2.entries.push_back(btk::autoplay::MovedEntry{2, btk::autoplay::MovedEntry::Tag::Pos, {10, 2, 3}});
    m2.finalize();

    CHECK(m1 == m2);
    CHECK(m1.hash == m2.hash);

    btk::autoplay::StateKey k1{5, 1, 2, 2, m1, 0, {}};
    btk::autoplay::StateKey k2{5, 1, 2, 2, m2, 0, {}};
    CHECK(k1 == k2);
    CHECK(btk::autoplay::StateKeyHash{}(k1) == btk::autoplay::StateKeyHash{}(k2));
}
