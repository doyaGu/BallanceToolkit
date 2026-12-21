#include "btk/core/puzzle.hpp"
#include <catch2/catch_test_macros.hpp>
#include "btk/core/project.hpp"
#include "btk/route/layout.hpp"
#include "btk/route/journey.hpp"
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
    CHECK(core::json_str(report.root(),"status")=="failed");
    auto p = yyjson_arr_get_first(yyjson_obj_get(report.root(),"puzzles"));
    CHECK(yyjson_arr_size(yyjson_obj_get(p,"trapped"))==2);
    CHECK(yyjson_arr_size(yyjson_obj_get(p,"unlocks"))==1);
}
