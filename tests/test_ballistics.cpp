#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "btk/core/json_util.hpp"
#include "btk/extract/scene.hpp"
#include "btk/extract/surfaces.hpp"
#include "btk/game/ballistics.hpp"
#include "btk/route/layout.hpp"
#include "btk/verify/specialized.hpp"

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>

using Catch::Approx;

TEST_CASE("simulate_flight agrees with closed-form damped equations", "[ballistics]") {
    using namespace btk::game;

    for (const char* ball : {"Wood", "Stone", "Paper"}) {
        const auto& p = ball_flight_params(ball);
        const double v0 = 0.42;
        const double vy0 = 0.14;
        const double fall = 6.0;
        const double t_exact = fall_time_frames(fall, vy0, p);
        REQUIRE(std::isfinite(t_exact));

        FlightSimOptions opts;
        opts.air_thrust_dir = {1.0, 0.0, 0.0};
        opts.thrust_scale = 0.85;
        opts.dt_frames = 0.25;
        opts.max_frames = 250.0;
        opts.stop_y = 10.0 - fall;
        const auto sim = simulate_flight(ball, {0.0, 10.0, 0.0}, {v0, vy0, 0.0}, opts);

        REQUIRE(sim.crossed_stop_y);
        CHECK(sim.end.t_frames == Approx(t_exact).margin(0.05));
        const double A = decay_integral(t_exact, p.drag);
        const double x_exact = v0 * A + p.air_accel * 0.85 * (t_exact - A) / p.drag;
        CHECK(sim.end.pos.x == Approx(x_exact).margin(0.05));
        CHECK(sim.end.pos.y == Approx(10.0 - fall).margin(1e-4));
    }
}

TEST_CASE("solve_jump_ramp inverse-solves flat and uphill momentum gaps", "[ballistics]") {
    using namespace btk::game;

    SECTION("Wood medium gap with gentle drop") {
        JumpRampQuery q;
        q.ball = "Wood";
        q.origin = {0.0, 0.0, 0.0};
        q.forward = {1.0, 0.0, 0.0};
        q.target = {21.5, -3.5, 0.0};
        q.ramp_length = 10.0;
        q.entry_speed = 0.44;
        q.target_radius = 2.5;

        const auto sol = solve_jump_ramp(q);
        REQUIRE(sol.feasible);
        CHECK(sol.miss_distance < 0.25);
        CHECK(sol.lip_grade >= q.min_lip_grade);
        CHECK(sol.lip_grade <= q.max_lip_grade);
        CHECK(sol.speed_min < sol.entry_speed);
        CHECK(sol.speed_max > sol.entry_speed);
        CHECK(sol.profile.size() >= 9);
        CHECK(sol.profile.front().y == Approx(0.0).margin(1e-6));
        CHECK(sol.profile.back().y == Approx(sol.lip_pos.y).margin(1e-6));
        CHECK(sol.ball_checks.size() == 3);
    }

    SECTION("Uphill kicker needed to reach an elevated landing") {
        JumpRampQuery q;
        q.ball = "Wood";
        q.origin = {0.0, 0.0, 0.0};
        q.forward = {1.0, 0.0, 0.0};
        q.target = {17.5, 1.8, 0.0};
        q.ramp_length = 10.0;
        q.entry_speed = 0.50;
        q.target_radius = 2.0;

        const auto sol = solve_jump_ramp(q);
        REQUIRE(sol.feasible);
        CHECK(sol.lip_grade > 0.15);
        CHECK(sol.apex_y > q.target.y);
        CHECK(sol.miss_distance < 0.25);
    }

    SECTION("Unreachable target reports infeasible cleanly") {
        JumpRampQuery q;
        q.ball = "Stone";
        q.origin = {0.0, 0.0, 0.0};
        q.forward = {1.0, 0.0, 0.0};
        q.target = {90.0, 12.0, 0.0};
        q.ramp_length = 10.0;
        q.entry_speed = 0.35;

        const auto sol = solve_jump_ramp(q);
        CHECK_FALSE(sol.feasible);
        CHECK_FALSE(sol.reason.empty());
    }
}

TEST_CASE("wind fan column lifts Paper over gaps that Wood and Stone cannot clear", "[ballistics][wind]") {
    using namespace btk::game;

    JumpRampQuery q;
    q.ball = "Paper";
    q.origin = {0.0, 0.0, 0.0};
    q.forward = {1.0, 0.0, 0.0};
    q.target = {28.0, 4.5, 0.0};
    q.ramp_length = 8.0;
    q.entry_speed = 0.36;
    q.target_radius = 3.0;
    q.require_wind = true;
    q.winds.push_back(make_fan_column({16.0, -4.0, 0.0}, 5.5, 20.0, 0.040, 0.28));

    const auto paper_sol = solve_jump_ramp(q);
    REQUIRE(paper_sol.feasible);
    CHECK(paper_sol.wind_steps > 0);
    CHECK(paper_sol.apex_y > q.target.y);

    // Without the fan, Paper cannot make this climb from 0 to +4.5 over 20u gap.
    JumpRampQuery no_wind = q;
    no_wind.winds.clear();
    no_wind.require_wind = false;
    CHECK_FALSE(solve_jump_ramp(no_wind).feasible);

    // On the solved ramp, Stone and Wood ignore the stock Paper-only fan column.
    for (const auto& chk : paper_sol.ball_checks) {
        if (chk.ball == "Wood" || chk.ball == "Stone") {
            CHECK(chk.wind_steps == 0);
            CHECK_FALSE(chk.feasible);
        } else {
            CHECK(chk.feasible);
        }
    }
}

TEST_CASE("bounce reflection and solve_bounce_normal deflect flight onto target", "[ballistics][bounce]") {
    using namespace btk::game;

    // Simulate incoming flight for 8 frames to get exact pre-bounce state.
    FlightSimOptions pre_opts;
    pre_opts.thrust_scale = 0.0;
    pre_opts.dt_frames = 0.2;
    pre_opts.max_frames = 8.0;
    pre_opts.stop_y = -100.0;
    const auto pre = simulate_flight("Wood", {11.0, 6.4, 0.0}, {0.52, 0.08, 0.0}, pre_opts);
    const btk::core::Vec3d bounce_pos = pre.end.pos;
    const btk::core::Vec3d v_in = pre.end.vel;
    const btk::core::Vec3d target_pos{bounce_pos.x + 1.5, 0.0, 5.0};

    const auto normal = solve_bounce_normal(v_in, bounce_pos, target_pos, "Wood", 0.65, 0.92, 0.0);
    REQUIRE(normal.has_value());
    CHECK(std::hypot(normal->x, normal->y, normal->z) == Approx(1.0).margin(1e-6));
    CHECK(normal->x < 0.0); // faces oncoming +X velocity
    CHECK(normal->z > 0.0); // deflects toward +Z target

    // Verify full forward simulation through the bounce surface hits target_pos cleanly.
    FlightSimOptions opts;
    opts.thrust_scale = 0.0;
    opts.dt_frames = 0.2;
    opts.max_frames = 200.0;
    opts.stop_y = target_pos.y;
    opts.bounces.push_back(BounceSurface{
        {bounce_pos.x - normal->x * kBallRadius, bounce_pos.y - normal->y * kBallRadius, bounce_pos.z - normal->z * kBallRadius},
        *normal,
        8.0,
        0.65,
        0.92,
    });
    const auto sim = simulate_flight("Wood", {11.0, 6.4, 0.0}, {0.52, 0.08, 0.0}, opts);
    REQUIRE(sim.bounces == 1);
    REQUIRE(sim.crossed_stop_y);
    CHECK(std::hypot(sim.end.pos.x - target_pos.x, sim.end.pos.z - target_pos.z) < 0.25);
}

TEST_CASE("scene jump generator builds stitched watertight ramps, registers gaps, and enforces ball gating",
          "[ballistics][scene][jump]") {
    namespace fs = std::filesystem;
    const auto base = fs::temp_directory_path() / "btk-test-jump-scene";
    fs::remove_all(base);
    fs::create_directories(base);
    const auto out = base / "out";

    auto build_scene = [&](const std::string& body) {
        const auto src = base / "scene.json";
        std::ofstream f(src);
        f << R"({"format":"btk.scene.v1",)" << body << "}";
        f.close();
        btk::route::BuildRouteOptions opts;
        return btk::route::build_route_file(src, out, opts);
    };

    // 1. Approach sweep + inverse-solved Wood jump ramp + landing pad.
    const std::string valid_scene = R"(
        "manifest":{"scenes":[{"objects":[
            {"name":"Approach","mesh":{"obj":"approach.obj"}},
            {"name":"Ramp","mesh":{"obj":"ramp.obj"}},
            {"name":"Landing","mesh":{"obj":"landing.obj"}}
        ]}]},
        "meshes":{
            "approach.obj":{"sweep":{"kind":"floor","paving":"wood","width":6,"depth":3,"segments":[{"line":[15,0,0]}]}},
            "ramp.obj":{"jump":{
                "ball":"Wood",
                "from":"approach.obj",
                "target":[36.5,-3.5,0],
                "length":10,
                "entry_speed":0.44,
                "target_radius":2.5,
                "allow_balls":["Wood"]
            }},
            "landing.obj":{"sweep":{"kind":"floor","paving":"wood","width":7,"depth":3,"origin":[33,-3.5,0],"segments":[{"line":[12,0,0]}]}}
        })";

    const auto built = build_scene(valid_scene);
    REQUIRE(built.object_count == 3);
    const auto checks = btk::core::JsonDoc::parse_file(out / "scene_checks.json");
    auto* jumps = yyjson_obj_get(checks.root(), "jumps");
    REQUIRE(yyjson_is_arr(jumps));
    REQUIRE(yyjson_arr_size(jumps) == 1);
    auto* j0 = yyjson_arr_get(jumps, 0);
    CHECK(btk::core::json_str(j0, "id") == "Ramp/jump_0");
    CHECK(btk::core::json_str(j0, "ball") == "Wood");
    CHECK(btk::core::json_num(j0, "miss_distance").value_or(99.0) < 0.25);
    CHECK(btk::core::json_num(j0, "speed_min").value_or(1.0) < 0.44);
    CHECK(btk::core::json_num(j0, "speed_max").value_or(0.0) > 0.44);

    auto* sc = yyjson_obj_get(checks.root(), "surface_checks");
    auto* gaps = yyjson_obj_get(sc, "gaps");
    REQUIRE(yyjson_is_arr(gaps));
    REQUIRE(yyjson_arr_size(gaps) == 1);
    CHECK(btk::core::json_str(yyjson_arr_get(gaps, 0), "id") == "Ramp/jump_0");

    auto scene_objs = btk::extract::load_scene(out, btk::core::Nmo("unused", false), true);
    auto audit = btk::extract::inspect_surfaces(scene_objs, sc);
    INFO(audit.to_json());
    CHECK(audit.status == "passed");
    CHECK(audit.joints > 0);
    CHECK(audit.open_shells.empty());
    CHECK(audit.gaps == 1);

    // 2. Wind-assisted Paper ramp enforcing Paper pass & Wood/Stone rejection.
    const std::string wind_scene = R"(
        "manifest":{"scenes":[{"objects":[
            {"name":"PaperRamp","mesh":{"obj":"pramp.obj"}},
            {"name":"HighDeck","mesh":{"obj":"high.obj"}}
        ]}]},
        "meshes":{
            "pramp.obj":{"jump":{
                "ball":"Paper",
                "origin":[0,0,0],
                "yaw":0,
                "target":[28,4.5,0],
                "length":8,
                "width":5,
                "paving":"stone",
                "section":"u",
                "entry_speed":0.36,
                "target_radius":3.0,
                "wind":[{"center":[16,-4,0],"half_width":5.5,"height":20,"accel":[0,0.040,0],"max_up_speed":0.28,"ball":"Paper"}],
                "require_wind":true,
                "allow_balls":["Paper"],
                "reject_balls":["Wood","Stone"]
            }},
            "high.obj":{"sweep":{"kind":"floor","paving":"stone","width":7,"depth":3,"origin":[25,4.5,0],"segments":[{"line":[10,0,0]}]}}
        })";
    REQUIRE(build_scene(wind_scene).object_count == 2);
    const auto wind_checks = btk::core::JsonDoc::parse_file(out / "scene_checks.json");
    const std::string saved_manifest = [&] {
        std::ifstream f(out / "manifest.json");
        std::ostringstream ss;
        ss << f.rdbuf();
        return ss.str();
    }();
    auto* wj = yyjson_arr_get(yyjson_obj_get(wind_checks.root(), "jumps"), 0);
    CHECK(btk::core::json_int(wj, "wind_steps").value_or(0) > 0);

    // 3. Infeasible jump fails cleanly without clobbering the previous valid output.
    const std::string bad_scene = R"(
        "manifest":{"scenes":[{"objects":[{"name":"BadRamp","mesh":{"obj":"bad.obj"}}]}]},
        "meshes":{
            "bad.obj":{"jump":{
                "ball":"Stone",
                "target":[95,14,0],
                "length":10,
                "entry_speed":0.35
            }}
        })";
    CHECK_THROWS_AS(build_scene(bad_scene), std::invalid_argument);
    const std::string after_fail = [&] {
        std::ifstream f(out / "manifest.json");
        std::ostringstream ss;
        ss << f.rdbuf();
        return ss.str();
    }();
    CHECK(after_fail == saved_manifest);

    fs::remove_all(base);
}

TEST_CASE("verify_tolerance validates freeform scene tolerance specs cleanly", "[ballistics][tolerance]") {
    namespace fs = std::filesystem;
    const auto base = fs::temp_directory_path() / "btk-test-scene-tol";
    fs::remove_all(base);
    fs::create_directories(base);

    // Dummy .nmo file to test spec validation paths without invoking nmo.
    const auto fake_nmo = base / "fake.nmo";
    { std::ofstream f(fake_nmo); f << "dummy"; }
    const auto out = base / "out";
    btk::core::Nmo unused_nmo("unused", false);

    auto write_spec = [&](const std::string& json) {
        const auto p = base / "tol.json";
        std::ofstream f(p);
        f << json;
        return p;
    };

    // Missing goal and gap requirements must throw.
    const auto s1 = write_spec(R"({
        "version": 1,
        "experiments": [{
            "id": "Jump1",
            "ball": "Wood",
            "spawn": [0, 2, 0],
            "heading": [1, 0],
            "axes": {"entry_speed":[0], "lateral_offset":[0], "timing_frames":[0], "phase_frames":[0]}
        }]
    })");
    CHECK_THROWS_AS(btk::verify::verify_tolerance(fake_nmo, s1, out, unused_nmo, base, std::nullopt), std::invalid_argument);

    // Negative speed delta exceeding base_speed must throw.
    const auto s2 = write_spec(R"({
        "version": 1,
        "experiments": [{
            "id": "Jump2",
            "ball": "Wood",
            "spawn": [0, 2, 0],
            "heading": [1, 0],
            "base_speed": 2.0,
            "goal": {"point": [20, 0, 0], "radius": 3.0},
            "axes": {"entry_speed":[-5.0, 0], "lateral_offset":[0], "timing_frames":[0], "phase_frames":[0]}
        }]
    })");
    CHECK_THROWS_AS(btk::verify::verify_tolerance(fake_nmo, s2, out, unused_nmo, base, std::nullopt), std::invalid_argument);

    // Unknown declared gap in require_gaps must throw.
    const auto s3 = write_spec(R"({
        "version": 1,
        "experiments": [{
            "id": "Jump3",
            "ball": "Wood",
            "spawn": [0, 2, 0],
            "heading": [1, 0],
            "require_gaps": ["Missing/jump_0"],
            "axes": {"entry_speed":[0], "lateral_offset":[0], "timing_frames":[0], "phase_frames":[0]}
        }]
    })");
    CHECK_THROWS_AS(btk::verify::verify_tolerance(fake_nmo, s3, out, unused_nmo, base, std::nullopt), std::invalid_argument);

    fs::remove_all(base);
}
