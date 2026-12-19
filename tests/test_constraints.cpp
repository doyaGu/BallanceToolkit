#include <catch2/catch_test_macros.hpp>
#include "btk/verify/constraints.hpp"
#include "btk/verify/movie.hpp"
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

TEST_CASE("Autoplay movies preserve shortened steering and held arrow spans", "[constraints]") {
    using namespace btk;
    std::vector<runtime::State> st(4);
    st[0].frame = 276;
    st[1].frame = 278;
    st[2].frame = 280;
    st[3].frame = 282;
    std::vector<std::string> commands{"steer 500 5 10,20", "step 2 8", "steer 20 2 1,2"};
    std::vector<verify::TraceRow> log(3);
    log[0].frame = 276;
    log[0].keymask = 1;
    log[1].frame = 277;
    log[1].keymask = 5;
    log[2].frame = 281;
    log[2].keymask = 9;
    auto recording = verify::record_commands(commands, st, log);
    CHECK(recording.masks == std::string("\0\1\5\10\10\0\11", 7));
    CHECK(recording.steps.at(2) == "step 2 8");
    CHECK(recording.boundaries == std::vector<size_t>{2, 3, 5});
    log[2].frame = 279;
    CHECK_THROWS(verify::record_commands(commands, st, log));
    log[2].frame = 277;
    CHECK_THROWS(verify::record_commands(commands, st, log));
    commands[0] = "warp 2 0";
    CHECK_THROWS(verify::record_commands(commands, st, {}));
}

TEST_CASE("Native acceptance needs sector-local visits and observed body matrices", "[constraints]") {
    Fixture f;
    auto goals = f.parse(
        R"({"goals":[{"sector":1,"at":[0,2,0]},{"sector":2,"body":"Crate","at":[3,4,5],"radius":1},{"sector":2,"at":[8,2,0],"ball":"Stone"}]})");
    auto sample = [](int frame, int id, std::string name, std::string pos) {
        return std::to_string(frame) + "," + std::to_string(id) + ",\"" + name +
               "\",1,0,0,0,0,1,0,0,0,0,1,0," + pos + ",1\n";
    };
    auto path = f.root / "motion.csv";
    auto row = std::string("frame,id,name,m0,...\n") + sample(1, 1, "Ball_Wood", "0,2,0") +
               sample(1, 3, "Crate", "3,4,5") + sample(2, 2, "Ball_Stone", "8,2,0");
    btk::core::write_text_atomic(path, row);
    auto early = btk::verify::scan_visits(goals, path, 1, 3, {1});
    CHECK_FALSE(early.complete());
    CHECK_FALSE(early.observed.at(1));
    row += sample(3, 3, "Crate", "3,4,5") + sample(3, 2, "Ball_Stone", "8,2,0");
    btk::core::write_text_atomic(path, row);
    CHECK(btk::verify::scan_visits(goals, path, 1, 3, {1}).frames == std::vector<int>{1, 3, 3});
    btk::core::write_text_atomic(path, row + sample(3, 4, "Crate", "3,4,5"));
    CHECK_THROWS(btk::verify::scan_visits(goals, path, 1, 3, {1}));
    CHECK_THROWS(btk::verify::native_checkpoints(path, 1));
}

TEST_CASE(
    "Route audits distinguish bypasses, missing telemetry, order, wrong material and forbidden visits",
    "[constraints]") {
    Fixture f;
    using namespace btk;
    verify::RouteAudit plan;
    plan.required = f.parse(
        R"({"goals":[{"sector":1,"at":[0,2,0]},{"sector":1,"body":"Gate","at":[0,8,0]},{"sector":1,"at":[8,2,0],"ball":"Stone"},{"sector":1,"at":[16,2,0]},{"sector":1,"at":[0,2,0]}]})");
    plan.forbidden = f.parse(R"({"goals":[{"sector":1,"at":[8,2,0]}]})");
    auto path = f.root / "log.csv";
    std::string rows = "frame,id,name,m0,...\n";
    for (int i = 1; i <= 3; ++i) {
        auto prefix = std::to_string(i);
        rows +=
            prefix + ",1,\"Ball_Wood\",1,0,0,0,0,1,0,0,0,0,1,0," + std::to_string((i - 1) * 8) + ",2,0,1\n";
        rows += prefix + ",2,\"Gate\",1,0,0,0,0,1,0,0,0,0,1,0,0,2,0,1\n";
    }
    core::write_text_atomic(path, rows);
    auto audit = [&](const std::string& expected) {
        core::JsonMutDoc d;
        auto root = yyjson_mut_obj(d.get());
        yyjson_mut_doc_set_root(d.get(), root);
        CHECK(verify::audit_visits(plan, path, 1, 3, {}, d.get(), root) == expected);
        return d.dump();
    };
    auto json = core::JsonDoc::parse(audit("counterexample"));
    auto checks = yyjson_obj_get(json.root(), "checks");
    size_t n = 0;
    for (auto label : {"ok", "mechanism_bypass", "wrong_ball", "ok", "out_of_order", "forbidden_visit"}) {
        CHECK(core::json_str(yyjson_arr_get(checks, n++), "result") == label);
    }
    plan.required.resize(2);
    plan.required[1].box_name = "Unknown";
    plan.forbidden.clear();
    CHECK(audit("inconclusive").find("unobserved") != std::string::npos);
    plan.required.resize(1);
    audit("matched");
}
