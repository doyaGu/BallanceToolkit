#include "btk/core/puzzle.hpp"
#include <catch2/catch_test_macros.hpp>

namespace {
using namespace btk;
core::Puzzle puzzle(std::string rules) {
  return core::Puzzle::parse(core::JsonDoc::parse(R"({"id":"Vault","pads":[
        {"id":"A","at":[0,0,0]},{"id":"B","at":[10,0,0]},{"id":"C","at":[20,0,0]}],)" +
                                                  rules + "}")
                                 .root());
}
} // namespace
TEST_CASE("Sequences retain matching suffixes and require repeated entries",
          "[p6]") {
  auto p = puzzle(R"("mode":"sequence","order":["A","A","B"])");
  CHECK(p.states.at("step2").at(0).to == "step2");
  CHECK(p.states.at("step2").at(2).to == "start");
  auto proof = p.analyze();
  CHECK(proof.valid());
  CHECK(proof.solution == std::vector<std::string>{"A", "A", "B"});
  CHECK(proof.mandatory == std::vector<std::string>{"A", "B"});
}
TEST_CASE("Thresholds count distinct switches and report indispensable inputs",
          "[p6]") {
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
TEST_CASE(
    "Custom puzzles expose shortest softlock paths and unreachable states",
    "[p6]") {
  auto proof =
      puzzle(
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
