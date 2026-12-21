#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "btk/game/ballistics.hpp"

#include <cmath>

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
