#include "btk/core/puzzle.hpp"
#include <catch2/catch_test_macros.hpp>
#include "btk/core/project.hpp"
#include "btk/route/layout.hpp"
#include "btk/route/journey.hpp"
#include "btk/route/progression.hpp"
#include "btk/verify/physics.hpp"
#include "native_scene.hpp"
#include <cstdlib>
#include <chrono>
#include <filesystem>

namespace {
using namespace btk;
core::Puzzle puzzle(std::string rules) {
    return core::Puzzle::parse(core::JsonDoc::parse(R"({"id":"Vault","pads":[
        {"id":"A","at":[0,0,0]},{"id":"B","at":[10,0,0]},{"id":"C","at":[20,0,0]}],)" +
                                                    rules + "}")
                                   .root());
}
} // namespace
TEST_CASE("Sequences retain matching suffixes and require repeated entries", "[p6]") {
    auto p = puzzle(R"("mode":"sequence","order":["A","A","B"])");
    CHECK(p.states.at("step2").at(0).to == "step2");
    CHECK(p.states.at("step2").at(2).to == "start");
    auto proof = p.analyze();
    CHECK(proof.valid());
    CHECK(proof.solution == std::vector<std::string>{"A", "A", "B"});
    CHECK(proof.mandatory == std::vector<std::string>{"A", "B"});
}
TEST_CASE("Thresholds count distinct switches and report indispensable inputs", "[p6]") {
    auto p = puzzle(R"("mode":"count","count":2)");
    CHECK(p.states.at("set1").size() == 2);
    CHECK(p.analyze().solution.size() == 2);
    CHECK(p.analyze().mandatory.empty());
    CHECK(puzzle(R"("mode":"all")").analyze().mandatory.size() == 3);
    CHECK(puzzle(R"("mode":"any")").analyze().solution.size() == 1);
    CHECK_THROWS(puzzle(R"("mode":"count","count":2.5)"));
    CHECK_THROWS(puzzle(R"("mode":"sequence","order":["Z"])"));
    CHECK_THROWS(puzzle(R"("mode":"all","count":2)"));
}
TEST_CASE("Custom puzzles expose shortest softlock paths and unreachable states", "[p6]") {
    auto proof = puzzle(
                     R"("mode":"custom","transitions":[{"from":"start","pad":"A","to":"dead"},
        {"from":"start","pad":"B","to":"solved"},{"from":"island","pad":"C","to":"start"}])")
                     .analyze();
    CHECK_FALSE(proof.valid());
    CHECK(proof.counterexample == std::vector<std::string>{"A"});
    CHECK(proof.unreachable == std::vector<std::string>{"island"});
    CHECK(proof.trapped == std::vector<std::string>{"dead"});
    CHECK_THROWS(puzzle(
        R"("mode":"custom","transitions":[{"from":"start","pad":"A","to":"dead"},
        {"from":"start","pad":"A","to":"solved"}])"));
}

namespace {
namespace fs = std::filesystem;
struct PuzzleScene {
    fs::path root =
        fs::temp_directory_path() /
        ("btk-lock-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    PuzzleScene() { fs::create_directory(root); }
    ~PuzzleScene() {
        std::error_code ec;
        fs::remove_all(root, ec);
    }
    auto build(std::string spec) {
        core::write_text_atomic(root / "scene.json",
                                R"({"format":"btk.scene.v1","manifest":{"scenes":[{"objects":[]}]},)" + spec +
                                    "}");
        return route::build_route_file(root / "scene.json", root / "out");
    }
};
} // namespace
TEST_CASE("Each room's puzzle addresses its own transformed pads and latched gate", "[p6]") {
    PuzzleScene b;
    auto result = b.build(R"("room_types":{"Vault":{"ports":{},"runs":[],
        "puzzles":[{"id":"Key","mode":"any","pads":[{"id":"X","at":[3,2,0],"marker_offset":-2,"balls":["Stone"]}]}],
        "machines":[{"id":"Gate","preset":"sliding_gate","unlock":"Key"}]}},
        "rooms":[{"id":"A","type":"Vault","at":[0,0,10],"yaw":90},{"id":"B","type":"Vault"}])");
    CHECK(result.object_count == 12);
    auto doc = core::JsonDoc::parse_file(b.root / "out/scripts.json");
    auto list = yyjson_obj_get(doc.root(), "scripts");
    REQUIRE(yyjson_arr_size(list) == 4);
    auto p = core::Puzzle::parse(yyjson_arr_get(list, 0));
    CHECK(p.id == "A_Key");
    CHECK(std::abs(p.pads[0].sensor.at.z - 7) < 1e-6);
    auto lock = core::Machine::parse(yyjson_arr_get(list, 2));
    CHECK(lock.unlock == p.id);
    CHECK_FALSE(lock.trigger);
    CHECK_FALSE(lock.reset);
    CHECK(core::Machine::parse(yyjson_arr_get(list, 3)).unlock == "B_Key");
}
TEST_CASE("Broken puzzle references and double-owned gate drives cannot publish", "[p6]") {
    PuzzleScene b;
    CHECK_THROWS(b.build(R"("machines":[{"id":"Door","preset":"sliding_gate","unlock":"missing"}])"));
    CHECK_THROWS(
        b.build(R"("puzzles":[{"id":"Key","mode":"any","pads":[{"id":"A","at":[0,0,0],"body":"Ghost"}]}])"));
    CHECK_THROWS(b.build(R"("puzzles":[{"id":"Key","mode":"any","pads":[{"id":"A","at":[0,0,0]}]}],
        "machines":[{"id":"Door","preset":"sliding_gate","unlock":"Key","trigger":{"at":[0,0,0]}}])"));
    CHECK_FALSE(fs::exists(b.root / "out"));
}

TEST_CASE("Puzzle reports link unreachable states to scoped gate outputs before building", "[p6]") {
    auto input = core::JsonDoc::parse(R"({"manifest":{"scenes":[{"objects":[]}]},
        "machines":[{"id":"Door","preset":"sliding_gate","unlock":"Key"}],
        "puzzles":[{"id":"Key","mode":"custom","pads":[{"id":"A","at":[0,2,0]}],
        "transitions":[{"from":"start","pad":"A","to":"lost"}]}]})");
    auto report = route::analyze_puzzles(input.root());
    CHECK(core::json_str(report.root(), "status") == "failed");
    auto p = yyjson_arr_get_first(yyjson_obj_get(report.root(), "puzzles"));
    CHECK(yyjson_arr_size(yyjson_obj_get(p, "trapped")) == 2);
    CHECK(yyjson_arr_size(yyjson_obj_get(p, "unlocks")) == 1);
}

namespace {
auto path_with_pads(std::string order, std::string ball = "Wood", std::string via = "Door",
                    bool back = false) {
    auto scene = core::JsonDoc::parse(R"({"manifest":{"scenes":[{"objects":[]}]},
        "room_types":{"Hall":{"ports":{"a":{},"b":{"at":[10,0,0]},"c":{"at":[20,0,0]}},"runs":[],
        "passages":[{"id":"walk","from":"a","to":"b","both":)" +
                                      std::string(back ? "true" : "false") + R"(},
                    {"id":"out","from":"b","to":"c","through":")" +
                                      via + R"("}],
        "puzzles":[{"id":"Key","mode":"sequence","order":)" +
                                      order + R"(,"pads":[
            {"id":"A","at":[0,2,0],"port":"a","balls":["Wood"]},{"id":"B","at":[10,2,0],"port":"b"}]}],
        "machines":[{"id":"Door","preset":"sliding_gate","unlock":"Key"}]}},
        "rooms":[{"id":"R","type":"Hall"}],"journey":{"start":"R_a","finish":["R_c"],"ball":")" +
                                      ball + R"("}})");
    auto doc = route::compile_journey(scene.root());
    return route::analyze_progression(yyjson_obj_get(doc.root(), "progression"));
}
} // namespace
TEST_CASE("Journey search forces pad contact and requires a real departure before reentry", "[p6]") {
    auto good = path_with_pads(R"(["A","B"])");
    REQUIRE(good.status == "passed");
    CHECK(good.shortest.value() ==
          std::vector<std::string>{"R_Key.press.start.A", "R_walk", "R_Key.press.step1.B", "R_out"});
    CHECK(path_with_pads(R"(["A","B"])", "Paper").finishes == 0);
    CHECK(path_with_pads(R"(["A","A"])").finishes == 0);
    CHECK(path_with_pads(R"(["B","A"])").trapped_states > 0);
    CHECK(path_with_pads(R"(["B","A"])", "Wood", "Door", true).status == "passed");
    CHECK_THROWS(path_with_pads(R"(["A","B"])", "Wood", "Ghost"));
}

TEST_CASE("Replay contracts reject premature, duplicate and missing native signals", "[p6]") {
    using namespace verify;
    const std::string dst = "Script_Dispatcher";
    Playback p{600,
               {{5, "Key.locked.Gate", dst},
                {260, "Key.armed", dst},
                {320, "Key.press.start.X", dst},
                {320, "Key.solved", dst},
                {321, "Gate_Fired", dst}}};
    auto verdict = [&](bool solved = true) {
        return check_puzzle_trace(p, 600, "Key", {"start.X"}, solved, {"Gate"}).status;
    };
    CHECK(verdict() == "passed");
    CHECK(verdict(false) == "failed");
    std::swap(p.signals[3].name, p.signals[4].name);
    CHECK(verdict() == "failed");
    p.signals.resize(3);
    CHECK(verdict(false) == "passed");
    CHECK(verdict() == "failed");
    p.signals.push_back(p.signals.back());
    CHECK(verdict(false) == "failed");
    p.signals.pop_back();
    p.frames = 599;
    CHECK(verdict(false) == "inconclusive");
    p.frames = 600;
    p.signals.front().recipient = "Elsewhere";
    CHECK(verdict(false) == "inconclusive");
}

TEST_CASE("Pressure interlocks bind distinct mobile weights in the same room frame", "[p6]") {
    PuzzleScene b;
    b.build(R"("room_types":{"Cell":{"ports":{},"runs":[],
        "machines":[{"id":"Lift","preset":"spring_lift"}],
        "puzzles":[{"id":"Pair","mode":"any","pads":[{"id":"Player","at":[0,2,0],
          "holds":[{"body":"Lift_Deck","at":[1,2,3],"radius":0.25}]}]}]}},
        "rooms":[{"id":"R","type":"Cell","at":[4,0,0],"yaw":90}])");
    auto doc = core::JsonDoc::parse_file(b.root / "out/scripts.json");
    auto p = core::Puzzle::parse(yyjson_arr_get_first(yyjson_obj_get(doc.root(), "scripts")));
    CHECK(p.required_bodies() == std::set<std::string>{"R_Lift_Deck"});
    auto& hold = p.pads[0].holds.at(0);
    CHECK(std::abs(hold.at.x - 7) < 1e-6);
    CHECK(hold.name == "R_Pair_Pad_Player_Hold0");
    CHECK_THROWS(b.build(R"("puzzles":[{"id":"Pair","mode":"any","pads":[{"id":"A","at":[0,0,0],
          "holds":[{"body":"Missing","at":[0,0,0]}]}]}])"));
    CHECK_THROWS(core::Puzzle::parse(core::JsonDoc::parse(R"({"id":"Pair","mode":"any","pads":[{"id":"A",
        "body":"X","at":[0,0,0],"holds":[{"body":"X","at":[0,2,4]}]}]})")
                                         .root()));
}

TEST_CASE("Packed interlocks require current pressure and release before a repeated press", "[p6][ivp]") {
    const auto* cli = std::getenv("NMO_TEST_CLI");
    const auto* game = std::getenv("BALLANCE");
    if (!cli || !game || !std::getenv("NMO_TEST_PHYSICS"))
        SKIP("Requires NMO_TEST_CLI, BALLANCE and NMO_TEST_PHYSICS");
    PuzzleScene b;
    core::Nmo nmo{std::string(cli)};
    // A guided weight reaches its lower stop well before the player activates.
    // The upper position was occupied earlier, and the player never leaves the pad.
    auto src = core::JsonDoc::parse(R"({"format":"btk.scene.v1","machines":[
        {"id":"Lift","bodies":[{"id":"Anchor","at":[0,10,18],"size":[1,1,1],"fixed":true},
            {"id":"Block","at":[0,6,18],"size":[2,1,1],"mass":2}],
         "joints":[{"id":"Guide","kind":"slider","body":"Block","other":"Anchor",
                    "pivot":[0,6,18],"axis":[0,1,0],"limits":[-2,0]}]},
        {"id":"Open","at":[15,0,38],"preset":"sliding_gate","unlock":"Lower"},
        {"id":"Shut","at":[30,0,38],"preset":"sliding_gate","unlock":"Upper"},
        {"id":"Repeat","at":[45,0,38],"preset":"sliding_gate","unlock":"Twice"}],
      "puzzles":[
        {"id":"Lower","mode":"any","pads":[{"id":"A","at":[0,1,0],"balls":["Wood"],
          "holds":[{"body":"Lift_Block","at":[0,4,18],"radius":0.15}]}]},
        {"id":"Upper","mode":"any","pads":[{"id":"A","at":[0,1,0],
          "holds":[{"body":"Lift_Block","at":[0,6,18],"radius":0.15}]}]},
        {"id":"Twice","mode":"sequence","order":["A","A"],"pads":[{"id":"A","at":[0,1,0]}]}]})");
    auto level = test::pack_native_scene(b.root, nmo, game, src.root());
    auto suite = b.root / "suite.json";
    core::write_text_atomic(suite, R"({"version":1,"cases":[{"id":"lock","frames":380,"keys":"Up@370-371",
        "puzzles":[{"id":"Lower","presses":["start.A"],"solved":true,"drives":["Open"]},
                   {"id":"Upper","presses":[],"solved":false,"drives":["Shut"]},
                   {"id":"Twice","presses":["start.A"],"solved":false,"drives":["Repeat"]}],
        "motion":[{"body":"Open_Door","first":220,"last":370,"axis":[0,1,0],"origin":[15,2.6,38],
                   "min":-0.1,"max":6.1,"min_span":5.9,"max_drift":0.1,"max_tilt":0.1},
                  {"body":"Shut_Door","first":220,"last":370,"axis":[0,1,0],"origin":[30,2.6,38],
                   "min":-0.1,"max":0.1,"min_span":0,"max_drift":0.1,"max_tilt":0.1}]}]})");
    auto report = verify::run_physics(level, suite, b.root / "results", nmo, game);
    INFO(report.json);
    REQUIRE(report.status == "passed");
}
