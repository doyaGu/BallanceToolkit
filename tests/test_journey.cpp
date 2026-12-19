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
