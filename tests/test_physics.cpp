#include <catch2/catch_test_macros.hpp>
#include "btk/verify/physics.hpp"
#include <cmath>
#include <sstream>

TEST_CASE("Read native signal order and distinguish recipients", "[physics]") {
    std::istringstream log("unrelated\n[9] Send#1 sends \"Door open\" to Room#77\n"
                           "[9] Sound#2 sends \"Door open\" to All_Sound#17\n"
                           "[ 24] Send#1 sends \"Door closed\" to Room#77\nFrames: 31\n");
    auto trace = btk::verify::read_playback(log);
    REQUIRE(trace.frames == 31);
    REQUIRE(trace.signals.size() == 3);
    CHECK(trace.signals[0].name == "Door open");
    CHECK(trace.signals[1].recipient == "All_Sound");
    CHECK(trace.signals[2].frame == 24);
}

TEST_CASE("Relative sweep catches tunneling and rejects incomplete poses", "[physics]") {
    auto pose = [](int frame, int id, std::string name, int x) {
        return std::to_string(frame) + "," + std::to_string(id) + ",\"" + name +
               "\",1,0,0,0,0,1,0,0,0,0,1,0," + std::to_string(x) + ",0,0,1\n";
    };
    auto sweep = [](std::string rows) {
        std::istringstream csv("frame,id,name,m0,...\n" + rows);
        return btk::verify::closest_approach(csv, "A", "B", 10, 11, 2.);
    };
    auto rows = pose(10, 1, "A", -3) + pose(10, 2, "B", 3) + pose(11, 1, "A", 3);
    auto hit = sweep(rows + pose(11, 2, "B", -3));
    REQUIRE(hit);
    CHECK(hit->frame == 10.5);
    CHECK(hit->gap == -2.);
    CHECK_FALSE(sweep(rows));
    CHECK_FALSE(sweep(rows + pose(11, 3, "B", -3)));
    CHECK_FALSE(sweep(rows + pose(11, 2, "B", -3) + pose(11, 2, "B", -3)));
}

TEST_CASE("Passages require continuous named ball and positive evidence of obstruction", "[physics]") {
    using namespace btk::verify;
    std::vector<TraceRow> rows = {{1, {-3, 0, 0}, 1, "Ball_Wood", "U", 1},
                                  {2, {0, 0, 0}, 1, "Ball_Wood", "U", 1},
                                  {3, {0, 0, 0}, 1, "Ball_Wood", "U", 1}};
    auto check = [&]() { return measure_passage(rows, "Wood", {0, 0, 0}, {8, 0, 0}, 1, 2).outcome; };
    CHECK(check() == "blocked");
    rows.back().keymask = 2;
    CHECK(check() == "inconclusive");
    rows.back().pos.x = 10;
    CHECK(check() == "pass");
    rows.back().object_name = "Ball_Stone";
    CHECK(check() == "inconclusive");
    rows.back().object_name = "Ball_Wood";
    rows.back().frame = 5;
    CHECK(check() == "inconclusive");
}

TEST_CASE("Shortcut witnesses stop at the requested gameplay event", "[physics]") {
    using namespace btk::verify;
    Playback trace{600,
                   {{300, "CP", "All_Sound"},
                    {300, "CP", "All_Gameplay"},
                    {320, "gate", "Map"},
                    {340, "CP", "All_Gameplay"},
                    {380, "Ball Off", "All_Gameplay"},
                    {400, "CP", "All_Gameplay"},
                    {500, "gate", "Map"}}};
    CHECK(observe_guard(trace, "gate", "CP", 1).prerequisite == -1);
    auto second = observe_guard(trace, "gate", "CP", 2);
    CHECK(second.prerequisite == 320);
    CHECK(second.target == 340);
    CHECK(observe_guard(trace, "gate", "CP", 3).prerequisite == -1);
    CHECK(observe_guard(trace, "gate", "CP", 4).target == -1);
}

TEST_CASE("Moving box catches a rotating blade between two clear poses", "[physics]") {
    using btk::core::Vec3d;
    auto sweep = [](std::string axes) {
        std::istringstream csv("frame,id,name,m0,...\n"
                               "10,1,\"ball\",1,0,0,0,0,1,0,0,0,0,1,0,2,0,2,1\n"
                               "10,2,\"blade\",1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1\n"
                               "11,2,\"blade\"," +
                               axes +
                               ",0,0,0,1\n"
                               "11,1,\"ball\",1,0,0,0,0,1,0,0,0,0,1,0,2,0,2,1\n");
        return btk::verify::closest_approach(csv, "ball", "blade", 10, 11, 0.5, Vec3d{4, 0.1, 0.1});
    };
    auto hit = sweep("0,0,1,0,0,1,0,0,-1,0,0,0");
    REQUIRE(hit);
    CHECK(std::abs(hit->frame - 10.5) < 0.002);
    CHECK(hit->gap < -0.59);
    CHECK(hit->error <= 0.005);
    auto clear = sweep("0,0,-1,0,0,1,0,0,1,0,0,0");
    REQUIRE(clear);
    CHECK(clear->gap > 1.39);
    CHECK_FALSE(sweep("2,0,0,0,0,1,0,0,0,0,1,0"));
    CHECK_FALSE(sweep("-1,0,0,0,0,1,0,0,0,0,-1,0"));
}
