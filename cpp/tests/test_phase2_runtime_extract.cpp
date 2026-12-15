#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "btk/extract/scene.hpp"
#include "btk/runtime/control.hpp"

using Catch::Approx;

TEST_CASE("runtime::read_state parses control JSON and strips Ball_ entries from non_ball_bodies_key", "[phase2][runtime]") {
    using namespace btk::runtime;

    const std::string line = R"({
        "frame": 420,
        "keys": 5,
        "gameplay": {"deaths": 0, "checkpoints": 1, "finished": false, "grounded": [1.5, 2.0, 3.5]},
        "ball": {"name": "Ball_Stone", "position": [10.0, 12.0, -4.0], "velocity": [0.3, 0.0, 0.4]},
        "steer": {"next": 2},
        "camera": [1.0, 0.0, 0.0, 1.0],
        "bodies": [[1,"Ball_Stone",10,12,-4,1,0,0,0,1,0,0,0,1],[2,"P_Box_01",20,5,6,1,0,0,0,1,0,0,0,1]]
    })";

    State st = read_state(line);
    CHECK(st.frame == 420);
    CHECK(st.keys == 5);
    CHECK(st.deaths == 0);
    CHECK(st.checkpoints == 1);
    CHECK(st.finished == false);
    CHECK(st.ball == "Stone");
    CHECK(st.at.x == Approx(10.0));
    CHECK(st.speed() == Approx(0.5));
    REQUIRE(st.next.has_value());
    CHECK(*st.next == 2);
    REQUIRE(st.grounded.has_value());
    CHECK(st.grounded->z == Approx(3.5));
    REQUIRE(st.camera.has_value());
    CHECK((*st.camera)[3] == Approx(1.0));

    auto nbk = st.non_ball_bodies_key();
    REQUIRE(nbk.has_value());
    CHECK(nbk->find("Ball_Stone") == std::string_view::npos);
    CHECK(nbk->find("P_Box_01") != std::string_view::npos);

    const auto& bodies = st.bodies();
    REQUIRE(bodies.has_value());
    REQUIRE(bodies->size() == 2);
    CHECK(bodies->at(2).name == "P_Box_01");
    CHECK(bodies->at(2).position.x == Approx(20.0));

    const auto& turns = st.turns();
    REQUIRE(turns.has_value());
    CHECK(turns->at(2)[0] == Approx(1.0));
    CHECK(turns->at(2)[4] == Approx(1.0));
    CHECK(turns->at(2)[8] == Approx(1.0));
}

TEST_CASE("runtime::retail_start_ball matches Levelinit AllLevel table", "[phase2][runtime]") {
    CHECK(btk::runtime::retail_start_ball(1) == "Wood");
    CHECK(btk::runtime::retail_start_ball(12) == "Wood");
    CHECK(btk::runtime::retail_start_ball(13) == "Stone");
}

TEST_CASE("extract::parse_matrix_text parses Virtools 16-float strings", "[phase2][extract]") {
    const auto m = btk::extract::parse_matrix_text(
        "[1, 0, 0, 0; 0, 1, 0, 0; 0, 0, 1, 0; 12.5, -3.25, 44.0, 1]");
    CHECK(m[0] == Approx(1.0));
    CHECK(m[12] == Approx(12.5));
    CHECK(m[13] == Approx(-3.25));
    CHECK(m[14] == Approx(44.0));
    CHECK(m[15] == Approx(1.0));
}
