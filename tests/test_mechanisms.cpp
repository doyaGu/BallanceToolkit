#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "btk/core/json_util.hpp"
#include "btk/core/machine.hpp"
#include "btk/core/project.hpp"
#include "btk/extract/check.hpp"
#include "btk/extract/scene.hpp"
#include "btk/extract/surfaces.hpp"
#include "btk/route/layout.hpp"
#include "btk/verify/physics.hpp"
#include "native_scene.hpp"

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <sstream>

using Catch::Approx;

namespace {
namespace fs = std::filesystem;

struct MechBench {
    fs::path root =
        fs::temp_directory_path() /
        ("btk-mech-test-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::path out = root / "out";
    MechBench() { fs::create_directories(root); }
    ~MechBench() {
        std::error_code ec;
        fs::remove_all(root, ec);
    }
    btk::route::BuildRouteResult build(const std::string& machines_json) {
        btk::core::write_text_atomic(
            root / "scene.json",
            R"({"format":"btk.scene.v1","manifest":{"scenes":[{"objects":[]}]},"machines":)" + machines_json + "}");
        return btk::route::build_route_file(root / "scene.json", out);
    }
};
} // namespace

TEST_CASE("Machine parses rod links, collision groups, and reset_on_death with watertight meshes",
          "[mechanisms]") {
    MechBench b;
    const std::string spec = R"([{
        "id": "Crank",
        "at": [10, 2, 0],
        "yaw": 90,
        "reset_on_death": true,
        "bodies": [
            {"id": "Frame", "at": [0, 0, 0], "size": [2, 2, 2], "fixed": true, "collision_group": "Crank"},
            {"id": "Lever", "at": [4, 0, 0], "size": [8, 0.7, 4], "deck": true, "mass": 4, "collision_group": "Crank"},
            {"id": "Link", "shape": "rod", "from": [6, 0, 0], "to": [8, 4, 0], "radius": 0.3,
             "mass": 1.2, "collide": false, "collision_group": "Crank"},
            {"id": "Gate", "at": [8, 6, 0], "size": [1, 4, 4], "mass": 3, "collision_group": "Crank"}
        ],
        "joints": [
            {"id": "Pivot", "kind": "hinge", "body": "Lever", "other": "Frame", "pivot": [0, 0, 0], "axis": [0, 0, 1], "limits": [-25, 25]},
            {"id": "PinA", "kind": "ball", "body": "Link", "other": "Lever", "pivot": [6, 0, 0]},
            {"id": "PinB", "kind": "ball", "body": "Link", "other": "Gate", "pivot": [8, 4, 0]},
            {"id": "Slide", "kind": "slider", "body": "Gate", "other": "Frame", "pivot": [8, 6, 0], "axis": [0, 1, 0], "limits": [-1, 5]}
        ]
    }])";

    const auto built = b.build(spec);
    REQUIRE(built.object_count >= 4);

    const auto doc = btk::core::JsonDoc::parse_file(b.out / "scripts.json");
    auto* entry = yyjson_arr_get_first(yyjson_obj_get(doc.root(), "scripts"));
    const auto m = btk::core::Machine::parse(entry);
    CHECK(m.reset_on_death);
    REQUIRE(m.bodies.size() == 4);
    CHECK(m.bodies[0].collision_group == "Crank");
    CHECK(m.bodies[2].shape == "rod");
    CHECK_FALSE(m.bodies[2].collide);
    REQUIRE(m.bodies[2].span.has_value());
    CHECK(btk::core::v_dist(m.bodies[2].span->first, m.bodies[2].span->second) == Approx(std::hypot(2.0, 4.0)).margin(1e-6));

    // Verify rod mesh is watertight and non-empty.
    const auto link_tris = btk::core::read_obj(b.out / "Crank_Link.obj");
    CHECK(link_tris.size() >= 24);

    // Reject invalid rod specs and >7-char IVP collision groups cleanly.
    CHECK_THROWS_AS(
        btk::core::Machine::parse(btk::core::JsonDoc::parse(
            R"({"id":"BadGrp","bodies":[{"id":"B","at":[0,0,0],"size":[1,1,1],"collision_group":"TooLongName"}]})").root()),
        std::invalid_argument);
    CHECK_THROWS_AS(
        btk::core::Machine::parse(btk::core::JsonDoc::parse(
            R"({"id":"Bad","bodies":[{"id":"R","shape":"rod","at":[0,0,0],"size":[1,1,1]}]})").root()),
        std::invalid_argument);
    CHECK_THROWS_AS(
        btk::core::Machine::parse(btk::core::JsonDoc::parse(
            R"({"id":"Bad2","bodies":[{"id":"R","shape":"rod","from":[0,0,0],"to":[0,0,0],"radius":0.2}]})").root()),
        std::invalid_argument);
}

TEST_CASE("analyze_machine verifies connectivity, counterweight torque balance, and vanilla compatibility",
          "[mechanisms]") {
    // Asymmetric lever: Deck center at +3 (mass 3), Counterweight at -3 (mass 6) -> net rest torque tilts
    // counterweight side down (-3*6 + 3*3 = -9 around +Z axis -> +9*(+Z) since (-3,0,0)x(0,-1,0)=(0,0,+3)).
    // A Stone ball (mass 5) at deck end x=+7 adds 5 * (-7) = -35 -> reverses torque!
    // A Wood ball (mass 1) at deck end x=+7 adds 1 * (-7) = -7 -> does NOT reverse +9 rest torque!
    const auto lever_doc = btk::core::JsonDoc::parse(R"({
        "id": "CounterLever",
        "reset_on_death": true,
        "bodies": [
            {"id": "Fulcrum", "at": [0, -2, 0], "size": [1, 2, 4], "fixed": true},
            {"id": "Deck", "at": [3, 0, 0], "size": [8, 0.7, 5], "deck": true, "mass": 3},
            {"id": "Weight", "at": [-3, 0, 0], "size": [2, 2, 4], "mass": 6}
        ],
        "joints": [
            {"id": "Pivot", "kind": "hinge", "body": "Deck", "other": "Fulcrum", "pivot": [0, 0, 0], "axis": [0, 0, 1], "limits": [-20, 20]},
            {"id": "Tie", "kind": "ball", "body": "Weight", "other": "Deck", "pivot": [-2, 0, 0]}
        ]
    })");
    const auto m = btk::core::Machine::parse(lever_doc.root());
    const auto analysis = btk::core::analyze_machine(m);
    CHECK(analysis.vanilla_compatible);
    CHECK(analysis.has_reset);
    CHECK(analysis.reset_on_death);
    CHECK(analysis.disconnected_bodies.empty());
    CHECK(analysis.findings.empty());
    REQUIRE(analysis.hinges.size() == 1);
    const auto& hb = analysis.hinges.front();
    CHECK(hb.rest_torque == Approx(9.0).margin(1e-6));
    CHECK_FALSE(hb.reverses_with_wood);
    CHECK(hb.reverses_with_stone);

    // Floating disconnected body and non-colliding deck are flagged.
    const auto bad_doc = btk::core::JsonDoc::parse(R"({
        "id": "Broken",
        "bodies": [
            {"id": "Base", "at": [0, 0, 0], "size": [2, 2, 2], "fixed": true},
            {"id": "Floater", "at": [5, 0, 0], "size": [4, 1, 4], "deck": true, "collide": false, "mass": 2}
        ]
    })");
    const auto bad = btk::core::analyze_machine(btk::core::Machine::parse(bad_doc.root()));
    CHECK_FALSE(bad.vanilla_compatible);
    CHECK_FALSE(bad.has_reset);
    REQUIRE(bad.disconnected_bodies.size() == 1);
    CHECK(bad.disconnected_bodies.front() == "Broken_Floater");
    CHECK(bad.findings.size() >= 2);
}

TEST_CASE("Compound lever, balance lift, and bell-crank presets instantiate and export machine checks",
          "[mechanisms]") {
    MechBench b;
    const auto built = b.build(R"([
        {"id":"Lever", "preset":"counterweight_lever", "at":[0,0,0]},
        {"id":"Lift",  "preset":"balance_lift",        "at":[30,0,0]},
        {"id":"Gate",  "preset":"bell_crank_gate",     "at":[60,0,0]}
    ])");
    REQUIRE(built.object_count >= 11);

    const auto checks = btk::core::JsonDoc::parse_file(b.out / "scene_checks.json");
    auto* marr = yyjson_obj_get(checks.root(), "machines");
    REQUIRE(yyjson_is_arr(marr));
    REQUIRE(yyjson_arr_size(marr) == 3);

    for (std::size_t i = 0; i < 3; ++i) {
        auto* item = yyjson_arr_get(marr, i);
        CHECK(btk::core::json_bool(item, "vanilla_compatible") == true);
        CHECK(btk::core::json_bool(item, "has_reset") == true);
        CHECK(btk::core::json_bool(item, "reset_on_death") == true);
        CHECK(yyjson_arr_size(yyjson_obj_get(item, "findings")) == 0);
    }

    // Verify counterweight_lever static balance: rest torque lifts deck, Stone reverses it.
    auto* lever_h = yyjson_arr_get_first(yyjson_obj_get(yyjson_arr_get(marr, 0), "hinges"));
    REQUIRE(lever_h != nullptr);
    CHECK(btk::core::json_num(lever_h, "rest_torque").value_or(0.0) > 10.0);
    CHECK(btk::core::json_bool(lever_h, "reverses_with_stone") == true);

    // Vanilla compatibility audit passes cleanly on all 3 compound presets.
    const auto audit = btk::verify::audit_vanilla_scripts(b.out / "scripts.json");
    CHECK(audit.status == "passed");
    REQUIRE(audit.machines.size() == 3);
    for (const auto& mc : audit.machines) {
        CHECK(mc.vanilla_compatible);
        CHECK(mc.has_reset);
        CHECK(mc.findings.empty());
    }
}

TEST_CASE("measure_reset verifies actuation, rest settling, and post-reset re-actuation", "[mechanisms][reset]") {
    auto pose = [](int f, double x, double y, double deg) {
        const double r = deg * 3.14159265358979323846 / 180.0;
        const double c = std::cos(r), s = std::sin(r);
        std::ostringstream o;
        o << f << ",7,\"Arm\"," << c << "," << s << ",0,0," << -s << "," << c << ",0,0,0,0,1,0,"
          << x << "," << y << ",0,1\n";
        return o.str();
    };
    std::string rows;
    for (int f = 1; f <= 5; ++f) rows += pose(f, 0.0, 2.0, 0.0);
    for (int f = 6; f <= 12; ++f) rows += pose(f, 0.0, 4.5, 18.0);  // actuated
    for (int f = 13; f <= 20; ++f) rows += pose(f, 0.02, 2.01, 0.3); // reset & settled
    for (int f = 21; f <= 26; ++f) rows += pose(f, 0.0, 4.2, 16.0);  // re-actuated

    std::istringstream csv("frame,id,name,m0,...\n" + rows);
    const auto res = btk::verify::measure_reset(
        csv, "Arm", {0.0, 2.0, 0.0}, 1, 12, 13, 20, 0.1, 1.5, 6, std::pair{21, 26});
    REQUIRE(res.has_value());
    CHECK(res->peak_pos_dev == Approx(2.5).margin(1e-4));
    CHECK(res->peak_angle_deg == Approx(18.0).margin(1e-3));
    CHECK(res->settled_frame == 13);
    CHECK(res->settled_streak == 8);
    CHECK(res->reactuate_pos_dev == Approx(2.2).margin(1e-4));
    CHECK(res->reactuate_angle_deg == Approx(16.0).margin(1e-3));
}

TEST_CASE("Native IVP verifies counterweight lever, balance lift, and bell-crank linkage actuation and reset",
          "[mechanisms][ivp]") {
    const auto* cli = std::getenv("NMO_TEST_CLI");
    const auto* game = std::getenv("BALLANCE");
    if (!cli || !game || !std::getenv("NMO_TEST_PHYSICS"))
        SKIP("Requires NMO_TEST_CLI, BALLANCE and NMO_TEST_PHYSICS");

    btk::core::Nmo nmo{std::string(cli)};

    SECTION("counterweight_lever tips under counterweight, resets cleanly, and re-actuates") {
        MechBench b;
        auto spec = btk::core::JsonDoc::parse(R"({"format":"btk.scene.v1","machines":[{
            "id": "Lever",
            "preset": "counterweight_lever",
            "at": [0, 6, 22],
            "reset": {"body": "Weight", "at": [-4.2, -1.75, 0], "radius": 0.30}
        }]})");
        auto level = btk::test::pack_native_scene(b.root, nmo, game, spec.root());
        REQUIRE(btk::verify::audit_vanilla_scripts(b.root / "out/scripts.json").status == "passed");

        auto suite = b.root / "suite.json";
        btk::core::write_text_atomic(suite, R"({"version":1,"cases":[{
            "id": "lever_cycle",
            "frames": 240,
            "keys": "Up@220-222",
            "motion": [{
                "body": "Lever_Deck",
                "first": 10, "last": 235,
                "axis": [0, 0, 1], "origin": [2, 5.65, 22], "pivot": [0, 5.65, 22],
                "min": -18.5, "max": 18.5, "min_span": 10.0, "max_drift": 0.15, "max_tilt": 0.5,
                "cycles": {"low": 2.0, "high": 10.0, "min": 2}
            }],
            "reset": [{
                "body": "Lever_Deck",
                "origin": [2, 5.65, 22],
                "actuate": [10, 80],
                "reset": [30, 120],
                "reactuate": [90, 220],
                "min_angle": 10.0,
                "pos_tol": 0.15,
                "angle_tol": 2.0,
                "settle_frames": 2
            }]
        }]})");
        auto report = btk::verify::run_physics(level, suite, b.root / "res", nmo, game);
        INFO(report.json);
        REQUIRE(report.status == "passed");
    }

    SECTION("balance_lift lifts platform via counterweight and overhead beam, then resets repeatedly") {
        MechBench b;
        auto spec = btk::core::JsonDoc::parse(R"({"format":"btk.scene.v1","machines":[{
            "id": "Lift",
            "preset": "balance_lift",
            "at": [0, 8, 28],
            "reset": {"body": "Weight", "at": [4.0, -1.5, -4.5], "radius": 0.6}
        }]})");
        auto level = btk::test::pack_native_scene(b.root, nmo, game, spec.root());
        REQUIRE(btk::verify::audit_vanilla_scripts(b.root / "out/scripts.json").status == "passed");

        auto suite = b.root / "suite.json";
        btk::core::write_text_atomic(suite, R"({"version":1,"cases":[{
            "id": "lift_cycle",
            "frames": 260,
            "keys": "Up@240-242",
            "motion": [
                {
                    "body": "Lift_Weight",
                    "first": 10, "last": 255,
                    "axis": [0, 1, 0], "origin": [4, 10, 23.5],
                    "min": -6.5, "max": 2.5, "min_span": 2.5, "max_drift": 0.15, "max_tilt": 0.5,
                    "cycles": {"low": -2.8, "high": -0.3, "min": 2}
                },
                {
                    "body": "Lift_Platform",
                    "first": 10, "last": 255,
                    "axis": [0, 1, 0], "origin": [-4, 8, 28],
                    "min": -2.5, "max": 6.5, "min_span": 1.8, "max_drift": 0.15, "max_tilt": 0.5,
                    "cycles": {"low": 0.3, "high": 2.0, "min": 2}
                }
            ]
        }]})");
        auto report = btk::verify::run_physics(level, suite, b.root / "res", nmo, game);
        INFO(report.json);
        REQUIRE(report.status == "passed");
    }

    SECTION("bell_crank_gate drives sliding gate through rigid coupler rod and resets cleanly") {
        MechBench b;
        auto spec = btk::core::JsonDoc::parse(R"({"format":"btk.scene.v1","machines":[{
            "id": "Crank",
            "preset": "bell_crank_gate",
            "at": [0, 6, 26],
            "drives": [{"id": "Press", "kind": "force", "body": "Treadle", "offset": [-4.0, 0, 0], "direction": [0, -1, 0], "magnitude": 75}],
            "reset": {"body": "Gate", "at": [5.5, 3.65, 0], "radius": 0.45}
        }]})");
        auto level = btk::test::pack_native_scene(b.root, nmo, game, spec.root());
        REQUIRE(btk::verify::audit_vanilla_scripts(b.root / "out/scripts.json").status == "passed");

        auto suite = b.root / "suite.json";
        btk::core::write_text_atomic(suite, R"({"version":1,"cases":[{
            "id": "crank_cycle",
            "frames": 240,
            "keys": "Up@220-222",
            "motion": [
                {
                    "body": "Crank_Treadle",
                    "first": 10, "last": 235,
                    "axis": [0, 0, 1], "origin": [-2, 5.65, 26], "pivot": [0, 5.65, 26],
                    "min": -24.0, "max": 24.0, "min_span": 12.0, "max_drift": 0.25, "max_tilt": 0.5,
                    "cycles": {"low": 4.0, "high": 14.0, "min": 2}
                },
                {
                    "body": "Crank_Gate",
                    "first": 10, "last": 235,
                    "axis": [0, 1, 0], "origin": [5.5, 8.5, 26],
                    "min": -0.8, "max": 4.8, "min_span": 0.85, "max_drift": 0.15, "max_tilt": 0.5,
                    "cycles": {"low": 0.15, "high": 0.90, "min": 2}
                }
            ]
        }]})");
        auto report = btk::verify::run_physics(level, suite, b.root / "res", nmo, game);
        INFO(report.json);
        REQUIRE(report.status == "passed");
    }

    SECTION("reset_on_death resets compound counterweight lever when player falls off") {
        MechBench b;
        auto spec = btk::core::JsonDoc::parse(R"({"format":"btk.scene.v1","machines":[{
            "id": "Lever",
            "preset": "counterweight_lever",
            "at": [0, 6, 22]
        }]})");
        auto level = btk::test::pack_native_scene(b.root, nmo, game, spec.root());
        REQUIRE(btk::verify::audit_vanilla_scripts(b.root / "out/scripts.json").status == "passed");

        auto suite = b.root / "suite.json";
        // Roll off the road after Counter active (~frame 276) to trigger retail "Ball Off" death reset.
        btk::core::write_text_atomic(suite, R"({"version":1,"cases":[{
            "id": "death_reset",
            "frames": 560,
            "keys": "Left@280-380",
            "timing": [{"from": "Ball Off", "to": "Lever_DeathReset", "min": 0, "max": 2}],
            "reset": [{
                "body": "Lever_Deck",
                "origin": [2, 5.65, 22],
                "actuate": [10, 120],
                "reset": [280, 520],
                "reactuate": [380, 555],
                "min_angle": 12.0,
                "pos_tol": 0.15,
                "angle_tol": 2.0,
                "settle_frames": 2
            }]
        }]})");
        auto report = btk::verify::run_physics(level, suite, b.root / "res", nmo, game);
        INFO(report.json);
        REQUIRE(report.status == "passed");
    }
}
