#include "btk/route/journey.hpp"
#include "btk/route/progression.hpp"
#include <catch2/catch_test_macros.hpp>
namespace {
using namespace btk;
auto model(std::string extra, std::string tail = "", std::string props = "",
           std::string rooms = R"([{"id":"A","type":"unit"}])") {
    auto doc = core::JsonDoc::parse(
        R"({"format":"btk.scene.v1","manifest":{"scenes":[{"objects":[]}]},"meshes":{},"room_types":{"unit":{"ports":{"a":{},"b":{"at":[10,0,0],"balls":["Stone"]},"c":{"at":[20,0,0]}},
 "runs":[{"id":"in","from":"a","to":"b","walk":true,"become":"Stone"},{"id":"out","from":"b","to":"c","walk":true,"needs":["pass"]}])" +
        props + R"(}},"rooms":)" + rooms +
        R"(,"journey":{"start":"A_a","finish":["A_c"],"flags":["pass"])" + extra + "}" + tail + "}");
    return route::compile_journey(doc.root());
}
auto analyze(const core::JsonDoc& d, int limit = 1000) {
    return route::analyze_progression(yyjson_obj_get(d.root(), "progression"), {}, limit);
}
} // namespace
TEST_CASE("Scene progression checks transformations, flags and script coverage", "[journey]") {
    auto doc = model(R"(,"initial":["pass"])");
    CHECK(analyze(doc).status == "passed");
    CHECK(analyze(doc).shortest.value() == std::vector<std::string>{"A_in", "A_out"});
    CHECK(analyze(doc, 1).status == "unavailable");
    CHECK(analyze(model("")).trapped_states == 2);
    CHECK_THROWS(model("", R"(,"graphs":["manual.json"])"));
    auto with = model(
        R"(,"extensions":[{"graph":0,"passages":[{"id":"lever","from":"A_b","to":"A_b","set":["pass"]}]}])",
        R"(,"graphs":["manual.json"])");
    CHECK(analyze(with).shortest.value().size() == 3);
    CHECK_THROWS(model("", "", R"(,"needs":["pass"])"));
    CHECK_THROWS(model(R"(,"passages":[{"id":"cheat","from":"A_a","to":"A_c","set":["ball.Stone"]}])"));
}

namespace {
auto bridge_model(std::string ball) {
    auto src =
        core::JsonDoc::parse(R"({"manifest":{"scenes":[{"objects":[]}]},"meshes":{},"room_types":{"bay":{
 "ports":{"a":{},"b":{"at":[18,0,0]},"c":{"at":[27,0,0]},"s":{"at":[-8,0,0]}},
 "runs":[{"id":"Span","from":"a","to":"b","role":"moving_deck"}],
 "bridge":{"run":"Span","travel":[0,0,12],"reset":"s","recall":"c"},
 "counterweight":{"start":"s","socket":"b","balls":["Stone"]},
 "lock":{"at":"c","key":"a"},
 "passages":[{"id":"fork","from":"a","to":"b","both":true},{"id":"out","from":"b","to":"c","needs":[".away"]}]}},
 "rooms":[{"id":"A","type":"bay"}],"journey":{"start":"A_a","finish":["A_c"],"ball":")" +
                             ball + R"("}})");
    return route::compile_journey(src.root());
}
} // namespace
TEST_CASE("Room logic takes the clear rule after arming and honors the native seat filter", "[journey]") {
    auto report = analyze(bridge_model("Stone"));
    REQUIRE(report.status == "passed");
    CHECK(report.shortest.value() ==
          std::vector<std::string>{"A.Key.home", "A_fork", "A.Weight.keyed", "A_out"});
    CHECK(analyze(bridge_model("Wood")).finishes == 0);
}

TEST_CASE("Only checkpoints change the loaded sector and death respects retained state", "[journey]") {
    auto make = [](std::string cp, std::string death) {
        auto src = core::JsonDoc::parse(
            R"({"manifest":{"scenes":[{"objects":[]}]},"meshes":{},"room_types":{"u":{"ports":{"a":{},"b":{},"c":{}},"runs":[]}},
 "rooms":[{"id":"L","type":"u"},{"id":"R","type":"u","sector":2}],
 "journey":{"start":"L_a","finish":["R_c"],"flags":["coin"],"passages":[
 {"id":"take","from":"R_a","to":"R_b","set":["coin"]},{"id":"use","from":"R_a","to":"R_c","needs":["coin","checkpoint.2"]}],)" +
            cp + death + "}}");
        return route::compile_journey(src.root());
    };
    std::string cp = R"("checkpoints":[{"id":"cp","from":"L_a","to":"R_a"}])";
    auto good = analyze(make(cp, R"(,"respawn":{"retain":["coin"]})"));
    CHECK(good.status == "passed");
    CHECK(good.shortest.value() == std::vector<std::string>{"cp", "take", "respawn.R_b", "use"});
    CHECK(analyze(make(cp, R"(,"respawn":{})")).finishes == 0);
    CHECK_THROWS(make(cp, R"(,"respawn":{"retain":["checkpoint.2"]})"));
    CHECK_THROWS(make(R"("checkpoints":[{"id":"cp","from":"R_a","to":"L_a"}])", ""));
}
TEST_CASE("Shortest trap is the first irreversible action, including a multi-entry loop", "[journey]") {
    auto doc = model(
        R"(,"initial":["pass"],"passages":[{"id":"mistake","from":"A_a","to":"A_b","become":"Stone","clear":["pass"]}])");
    auto bad = analyze(doc);
    REQUIRE(bad.shortest_trap);
    CHECK(*bad.shortest_trap == std::vector<std::string>{"mistake"});
    CHECK(bad.finishes == 1);
}

TEST_CASE("Ordered witnesses preserve alternatives reaching the same physical state", "[journey]") {
    auto doc = bridge_model("Stone");
    auto graph = yyjson_obj_get(doc.root(), "progression");
    route::ProgressionQuery q{{"A.Weight.home", "A.Key.loaded"}, {"A.Key.home", "A.Weight.home"}, {}};
    auto proof = route::analyze_progression(graph, {}, 100, q);
    REQUIRE(proof.shortest);
    CHECK(*proof.shortest == std::vector<std::string>{"A_fork", "A.Weight.home", "A_fork.back",
                                                      "A.Key.loaded", "A_fork", "A_out"});
    q.disabled.insert("A.Weight.home");
    CHECK_FALSE(route::analyze_progression(graph, {}, 100, q).shortest);
    q.disabled.insert("typo");
    CHECK_THROWS(route::analyze_progression(graph, {}, 100, q));
}
TEST_CASE("Disabling recall exposes a reachable trap even with an alternate finish", "[journey]") {
    auto g = core::JsonDoc::parse(R"({"regions":{"a":1,"b":1,"c":1},"start":"a","finish":["c"],
 "edges":[{"from":"a","to":"c","id":"exit"},{"from":"a","to":"b","id":"borrow"},{"from":"b","to":"a","id":"recall"}]})");
    CHECK(route::analyze_progression(g.root()).status == "passed");
    route::ProgressionQuery q;
    q.disabled = {"recall"};
    auto bad = route::analyze_progression(g.root(), {}, 100, q);
    CHECK(bad.trapped_states == 1);
    CHECK(bad.shortest_trap.value() == std::vector<std::string>{"borrow"});
}

#include "btk/verify/readability.hpp"
#include "btk/kit/sculpt.hpp"
TEST_CASE("First-play evidence stays separate from stock sightlines and advisory straights", "[journey]") {
    kit::SculptMesh slab;
    slab.add_box("Floor_Wood", {0, -.5, 0}, {30, .5, 15});
    extract::SceneObject floor;
    floor.name = "deck";
    floor.packed = core::pack_triangles(core::read_obj_text(slab.mesh().to_obj_text()));
    auto check = [&](std::string observations, std::string target = "[3,1,0]") {
        auto input = core::JsonDoc::parse(
            R"({"waypoints":[{"frame":0,"at":[-9,0,0]},{"frame":280,"at":[0,0,0]},{"frame":460,"at":[-9,0,0]}],
 "beats":[{"id":"switch","first":0,"touch":280,"feedback":300,"return":380,"last":460,"trigger":[0,0,0],"goal":)" +
            target + R"(,"response":[0,1,0],"landmark":[2,1,0]}],
 "intent":[{"first":0,"last":300,"reason":"run-up"}],"observations":)" +
            observations + "}");
        return core::JsonDoc::parse(verify::analyze_readability({floor}, nullptr, input.root()));
    };
    auto empty = check("[]");
    CHECK(core::json_str(empty.root(), "status") == "review");
    auto good =
        R"([{"player":"sample","beat":"switch","first_play":true,"noticed":30,"touch":222,"saw_response":true,"recognized_return":true,"unaided":true}])";
    auto ok = check(good);
    CHECK(core::json_str(ok.root(), "status") == "passed");
    CHECK(yyjson_arr_size(yyjson_obj_get(ok.root(), "straight_review")) >= 1);
    CHECK(
        core::json_int(yyjson_arr_get(yyjson_obj_get(ok.root(), "landmarks"), 0), "first_contact").value() <
        280);
    auto hidden = check(good, "[500,0,0]");
    CHECK(core::json_str(hidden.root(), "status") == "review");
    auto late = std::string(good);
    late.replace(late.find("30"), 2, "400");
    CHECK(core::json_str(check(late).root(), "status") == "review");
    CHECK_THROWS(check(R"([{"player":"sample","beat":"switch","first_play":false}])"));
}
