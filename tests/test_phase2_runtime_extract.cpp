#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "btk/core/jsonlines.hpp"
#include "btk/core/project.hpp"
#include "btk/extract/check.hpp"
#include "btk/extract/materials.hpp"
#include "btk/extract/scene.hpp"
#include "btk/extract/surfaces.hpp"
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

TEST_CASE("core::jsonlines, core::project, extract::check rules, materials, and surfaces", "[phase2][extract]") {
    const std::string jtext = "{\n  \"sectors\": [\n    [\n      {\"road\": 20}\n    ]\n  ]\n}\n";
    auto lines = btk::core::json_pointer_lines(jtext);
    CHECK(lines[""] == 1);
    CHECK(lines["/sectors"] == 2);
    CHECK(lines["/sectors/0/0"] == 4);
    CHECK(lines["/sectors/0/0/road"] == 4);

    auto doc = btk::core::JsonDoc::parse(jtext);
    yyjson_val* road_val = btk::core::json_pointer_value(doc.root(), "/sectors/0/0/road");
    REQUIRE(road_val != nullptr);
    CHECK(yyjson_get_int(road_val) == 20);

    // Canonical SHA-256 must be key-order independent
    auto d1 = btk::core::JsonDoc::parse(R"({"b": 2, "a": 1})");
    auto d2 = btk::core::JsonDoc::parse(R"({"a":1,"b":2})");
    CHECK(btk::core::canonical_json_sha256(d1.root()) == btk::core::canonical_json_sha256(d2.root()));

    // All 13 LEVEL_CHECK_RULES registered
    CHECK(btk::extract::level_check_rule_names().size() == 13);
    CHECK(btk::extract::texture_file_stem("Textures\\Floor_Top.bmp") == "Floor_Top");

    // Surface inspection detects missing Shadow receiver on walking Phys_Floors
    btk::extract::SceneObject floor;
    floor.name = "A01_Floor_01";
    floor.visible = true;
    floor.groups = {"Phys_Floors"};
    floor.packed = btk::core::pack_triangles({
        btk::core::Triangle{std::nullopt, {{{0, 0, 0}, {0, 0, 10}, {10, 0, 0}}}, std::nullopt, std::nullopt},
    });
    auto srep = btk::extract::inspect_surfaces({floor});
    CHECK(srep.receivers == 1);
    CHECK(srep.status == "review");
    REQUIRE(srep.findings.size() == 1);
    CHECK(srep.findings[0].kind == "missing_receiver");

    auto deck = floor;
    deck.name = "Deck";
    deck.groups.push_back("Shadow");
    auto hidden = floor;
    hidden.name = "Collision";
    hidden.visible = false;
    auto spec = btk::core::JsonDoc::parse(R"({"receivers":["Deck","Deck"]})");
    auto partial = btk::extract::inspect_surfaces({deck, hidden, floor}, spec.root());
    CHECK(partial.receivers == 2);
    REQUIRE(partial.findings.size() == 1);
    CHECK(partial.findings.front().object == floor.name);
    CHECK(partial.findings.front().severity == "warning");
    floor.groups.push_back("Shadow");
    CHECK(btk::extract::inspect_surfaces({deck, hidden, floor}, spec.root()).findings.empty());
}
