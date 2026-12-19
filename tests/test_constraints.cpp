#include <catch2/catch_test_macros.hpp>
#include "btk/verify/constraints.hpp"
#include "btk/core/project.hpp"
#include <chrono>

namespace {
namespace fs = std::filesystem;
struct Fixture {
    fs::path root =
        fs::temp_directory_path() /
        ("btk-goal-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    Fixture() { fs::create_directories(root); }
    ~Fixture() {
        std::error_code ec;
        fs::remove_all(root, ec);
    }
    btk::verify::Objectives parse(std::string s) {
        btk::core::write_text_atomic(root / "plan.json", s);
        return btk::verify::read_constraints(root / "plan.json", "abc", {});
    }
};
} // namespace
TEST_CASE("Ordered branch, waypoint and body goals must survive fresh replay", "[constraints]") {
    Fixture f;
    using namespace btk;
    core::write_text_atomic(
        f.root / "checks",
        R"({"surface_checks":{"ports":{"A":{"at":[0,0,0]},"B":{"at":[8,0,0]},"C":{"at":[16,0,0]}}},"journey":{"progression":{"edges":[{"id":"AB","from":"A","to":"B"},{"id":"BC","from":"B","to":"C"}]}}})");
    core::write_text_atomic(f.root / "branches", R"({"east":["AB","BC"],"bad":["BC","AB"]})");
    auto goals = f.parse(
        R"({"checks":"checks","branches":"branches","map_sha256":"abc","goals":[{"sector":1,"branch":"east","ball":"Wood"},{"sector":1,"at":[16,2,0]},{"sector":1,"body":"Weight","at":[1,4,2],"radius":1}]})");
    REQUIRE(goals.size() == 5);
    CHECK(goals[1].target.y == 2);
    CHECK(goals[1].label == "east");
    std::vector<runtime::State> states(3);
    for (int i = 0; i < 3; i++) {
        states[i].frame = i + 1;
        states[i].ball = "Wood";
        states[i].at = {8. * i, 2, 0};
    }
    auto& s = states.back();
    s.bodies_decoded = true;
    s.bodies_cache.emplace();
    (*s.bodies_cache)[8] = {"Weight", {1, 4, 2}};
    std::vector<int> ticks;
    std::vector<size_t> ends{0, 1, 2, 2, 2};
    CHECK(verify::check_legs(goals, ends, states, ticks));
    CHECK(ticks.size() == 5);
    states[1].ball = "Stone";
    CHECK_FALSE(verify::check_legs(goals, ends, states, ticks));
    states[1].ball = "Wood";
    states[1].at.y = 3;
    CHECK_FALSE(verify::check_legs(goals, ends, states, ticks));
    states[1].at.y = 2;
    (*s.bodies_cache)[8].position.y = 5;
    CHECK_FALSE(verify::check_legs(goals, ends, states, ticks));
    s.bodies_cache.reset();
    CHECK_FALSE(verify::check_legs(goals, ends, states, ticks));
    CHECK_THROWS(
        f.parse(R"({"checks":"checks","branches":"branches","goals":[{"sector":1,"branch":"bad"}]})"));
    CHECK_THROWS(f.parse(R"({"map_sha256":"zzz","goals":[{"sector":1,"at":[1,2,3]}]})"));
    CHECK_THROWS(f.parse(R"({"goals":[{"sector":1,"at":[1,2,3],"radius":-1}]})"));
    CHECK_THROWS(f.parse(R"({"goals":[{"sector":1,"at":[1,2,3],"bal":"Wood"}]})"));
    CHECK_THROWS(f.parse(R"({"goals":[{"sector":1,"port":"bad"}]})"));
}
