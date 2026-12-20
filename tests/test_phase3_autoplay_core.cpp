#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "btk/autoplay/ballistics.hpp"
#include "btk/autoplay/book.hpp"
#include "btk/autoplay/graph_algo.hpp"
#include "btk/autoplay/guide.hpp"
#include "btk/autoplay/modules.hpp"
#include "btk/autoplay/regions.hpp"
#include "btk/autoplay/rewards.hpp"
#include "btk/autoplay/seek.hpp"
#include "btk/autoplay/session.hpp"
#include "btk/autoplay/space.hpp"
#include "btk/autoplay/steer.hpp"
#include "btk/autoplay/terrain.hpp"
#include "btk/autoplay/tas.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <limits>
#include <unordered_set>

using Catch::Approx;

TEST_CASE("autoplay::steer round-trips precision/rush/push/wait and simplifies paths", "[phase3][autoplay][steer]") {
    using namespace btk::autoplay;

    const std::string raw = "0,0;10,2,,precision;20,0,,rush;30,0,,60;40,5,12,push:45;50,0,,,Sack,51,1,2.5";
    auto pts = parse_steer_points(raw);
    REQUIRE(pts.size() == 6);
    CHECK(pts[1].precision == true);
    CHECK(pts[2].hold == -1);
    CHECK(pts[3].hold == 60);
    CHECK(pts[4].y == Approx(12.0));
    CHECK(pts[4].push == 45);
    REQUIRE(pts[5].wait.has_value());
    CHECK(pts[5].wait->object_name == "Sack");
    CHECK(format_steer_points(pts) == raw);

    // Collinear path simplifies to endpoints
    std::vector<btk::core::Vec3d> line;
    for (int i = 0; i <= 20; ++i) line.push_back({static_cast<double>(i), 0.0, 0.0});
    auto simp = simplify_steer(line);
    REQUIRE(simp.size() == 2);
    CHECK(simp[0].x == Approx(0.0));
    CHECK(simp[1].x == Approx(20.0));
}

TEST_CASE("autoplay::Book tracks version, odds, price, and option chance", "[phase3][autoplay][book]") {
    using namespace btk::autoplay;

    Book b;
    CHECK(b.version() == 0);
    CHECK(b.price("Wood", "roll|open") == Approx(0.0));
    b.record_step("Wood", "flight|1|2", false);
    CHECK(b.version() == 1);
    CHECK(b.price("Wood", "flight|1|2") > 0.0);
    CHECK(b.price("Stone", "flight|1|2") == Approx(0.0));

    const double p0 = b.chance("Wood", "roll|open", "go");
    CHECK(p0 == Approx(0.6));
    b.record_option("Wood", "roll|open", "go", true);
    CHECK(b.chance("Wood", "roll|open", "go") > p0);
}

TEST_CASE("autoplay::graph_algo preserves parallel edges on transpose, Dijkstra, BFS, and SCC", "[phase3][autoplay][graph]") {
    using namespace btk::autoplay;

    // 4-node graph with parallel edges 0->1 (weights 10.0 and 2.0) and cycle 1->2->1, plus dead 3
    CsrStructure csr;
    csr.num_nodes = 4;
    csr.indptr = {0, 2, 3, 4, 4};
    csr.indices = {1, 1, 2, 1};
    std::vector<double> w = {10.0, 2.0, 3.0, 4.0};

    DijkstraWorkspace ws;
    const uint32_t src = 0;
    ws.run(csr, w, {&src, 1});
    CHECK(ws.dist(0) == Approx(0.0));
    CHECK(ws.dist(1) == Approx(2.0));
    CHECK(ws.dist(2) == Approx(5.0));
    CHECK(!std::isfinite(ws.dist(3)));
    CHECK(ws.pred(1) == 0);
    CHECK(ws.pred(2) == 1);

    // Transpose preserves BOTH parallel edges (1->0 with weights 10.0 and 2.0)
    auto tr = transpose_csr_preserving_parallel(csr);
    REQUIRE(tr.graph.indices.size() == 4);
    std::vector<double> tw(tr.edge_order.size());
    for (std::size_t i = 0; i < tr.edge_order.size(); ++i) tw[i] = w[tr.edge_order[i]];

    const uint32_t tsrc = 2;
    ws.run(tr.graph, tw, {&tsrc, 1});
    CHECK(ws.dist(0) == Approx(5.0));
    CHECK(ws.dist(1) == Approx(3.0));

    auto reach = csr_bfs_reachable(csr, {&src, 1}, w);
    CHECK(reach.size() == 3);

    auto [ncomp, comp] = csr_tarjan_scc(csr, w);
    CHECK(ncomp == 3); // {0}, {1,2}, {3}
    CHECK(comp[1] == comp[2]);
    CHECK(comp[0] != comp[1]);
}

TEST_CASE("autoplay::space room_and_tops and build_ground on flat floor", "[phase3][autoplay][space]") {
    using namespace btk::autoplay;

    std::vector<RawTri3d> floor = {
        {{0.0, 0.0, 0.0}, {10.0, 0.0, 0.0}, {10.0, 0.0, 6.0}},
        {{0.0, 0.0, 0.0}, {10.0, 0.0, 6.0}, {0.0, 0.0, 6.0}},
    };
    auto rt = room_and_tops(floor);
    CHECK(rt.room.size() >= 60);
    CHECK(rt.tops.size() == 60);
    for (const auto& [cell, h] : rt.tops) {
        CHECK(cell.i >= 0);
        CHECK(cell.i < 10);
        CHECK(cell.j >= 0);
        CHECK(cell.j < 6);
        CHECK(h == Approx(0.0).margin(1e-6));
    }

    btk::extract::SceneObject obj;
    obj.name = "Phys_Floor_01";
    obj.groups = {"Phys_Floors"};
    obj.packed.positions = {
        0.f, 0.f, 0.f, 10.f, 0.f, 0.f, 10.f, 0.f, 6.f,
        0.f, 0.f, 0.f, 10.f, 0.f, 6.f, 0.f, 0.f, 6.f,
    };
    auto g = build_ground({obj});
    CHECK(g.cell_count() >= 60);
    auto nn = nearest_node(g, {5.5, 0.0, 3.5}, 3);
    REQUIRE(nn.has_value());
    CHECK(nn->i == 5);
    CHECK(nn->j == 3);

    // Loose box sitting on top of the floor at x=[4..6], y=[0..3], z=[2..4]
    btk::extract::SceneObject box;
    box.name = "P_Box_01";
    box.groups = {"Phys_Floors"};
    box.packed.positions = {
        4.f, 3.f, 2.f, 6.f, 3.f, 2.f, 6.f, 3.f, 4.f,
        4.f, 3.f, 2.f, 6.f, 3.f, 4.f, 4.f, 3.f, 4.f,
    };
    auto full = build_ground({obj}, {box});
    auto gw_inc = ground_with({obj}, {}, {box}, kSpaceRadius, &full);
    auto gw_raw = ground_with({obj}, {}, {box}, kSpaceRadius, nullptr);
    CHECK(gw_inc.terrain.cell_count() == gw_raw.terrain.cell_count());
    CHECK(gw_inc.terrain.total_nodes() == gw_raw.terrain.total_nodes());
    CHECK(gw_inc.in_way == gw_raw.in_way);
    CHECK(gw_inc.on_top == gw_raw.on_top);
    CHECK(!gw_inc.on_top.empty());
    CHECK(!gw_inc.in_way.empty());
}

TEST_CASE("autoplay::ballistics matches damped physics equations", "[phase3][autoplay][ballistics]") {
    using namespace btk::autoplay;

    const auto& wood = ball_flight_params("Wood");
    const auto& paper = ball_flight_params("Paper");
    CHECK(wood.gravity > 0.0);
    CHECK(paper.drag > wood.drag);

    // Check fall_time_frames satisfies y0 - y(T) == fall
    for (double fall : {2.0, 15.0, 80.0}) {
        const double t = fall_time_frames(fall, 0.15, wood);
        REQUIRE(std::isfinite(t));
        const double vt = wood.terminal_speed();
        const double A = decay_integral(t, wood.drag);
        const double dy = (0.15 + vt) * A - vt * t;
        CHECK(-dy == Approx(fall).margin(1e-5));
    }

    auto [v_req, t_f] = required_launch_speed(20.0, 10.0, 0.2, 1.0, 1.0, wood);
    CHECK(std::isfinite(v_req));
    CHECK(v_req >= 0.0);
    CHECK(t_f > 0.0);

    std::vector<ArcSample> arc;
    damped_arc_points(0.0, 10.0, 0.0, 20.0, 0.0, v_req, v_req * 0.2, t_f, wood, 8, 1.0, arc);
    REQUIRE(arc.size() == 8);
    CHECK(arc.front().x > 0.0);
    CHECK(arc.back().x < 20.0);
}

TEST_CASE("autoplay::Ways, Guide, ForwardTree, and Regions navigate flat + gap + trafo terrain", "[phase3][autoplay][guide]") {
    using namespace btk::autoplay;

    // Two flat platforms separated by a 4-unit gap with a drop (jumpable by flight)
    btk::extract::SceneObject p1, p2;
    p1.name = "Phys_Floor_A";
    p1.groups = {"Phys_Floors"};
    p1.packed.positions = {
        0.f, 4.f, 0.f, 12.f, 4.f, 0.f, 12.f, 4.f, 6.f,
        0.f, 4.f, 0.f, 12.f, 4.f, 6.f, 0.f, 4.f, 6.f,
    };
    p2.name = "Phys_Floor_B";
    p2.groups = {"Phys_Floors"};
    p2.packed.positions = {
        16.f, 0.f, 0.f, 30.f, 0.f, 0.f, 30.f, 0.f, 6.f,
        16.f, 0.f, 0.f, 30.f, 0.f, 6.f, 16.f, 0.f, 6.f,
    };

    auto g = build_ground({p1, p2});
    std::map<std::string, btk::core::Vec3d> trafos = {
        {"P_Trafo_Stone_01", {20.5, 2.0, 3.5}},
    };
    auto ways = std::make_shared<Ways>(Ways::build(g, {}, trafos));
    CHECK(ways->num_nodes() >= 100);
    CHECK(!ways->flights.empty());

    // A ball passing outside the aiming circle still changes material.
    const auto edge = ways->find_nid(Node{23, 3, 0});
    REQUIRE(edge.has_value());
    CHECK(ways->targets_bidx[*edge] == -1);
    CHECK(ways->switch_bidx[*edge] == kBallStone);
    const auto regular = ways->regular();
    CHECK(regular.switch_bidx == ways->switch_bidx);

    // Guide targeting end of second platform as Stone
    Guide guide(ways, {28.5, 0.0, 3.5}, nullptr, kFlightDoubt, kBallStone);
    guide.start_from({2.5, 6.0, 3.5}, "Wood");
    const double rem = guide.remaining({2.5, 6.0, 3.5}, "Wood");
    CHECK(std::isfinite(rem));
    CHECK(rem < kNowhere);
    auto path = guide.ahead({2.5, 6.0, 3.5}, "Wood", 100.0);
    CHECK(path.size() >= 10);
    auto bc = guide.break_count({2.5, 6.0, 3.5}, "Wood", true);
    CHECK(bc.breaks == 0);

    // ForwardTree reaches the same destination
    auto ftree = ways->forward_tree({2.5, 6.0, 3.5}, "Wood");
    REQUIRE(ftree.has_value());
    CHECK(std::isfinite(ftree->cost({28.5, 2.0, 3.5}, "Stone")));
    CHECK(!ftree->steps_to({28.5, 2.0, 3.5}, "Stone").empty());

    // RollingRegions finds connected components
    auto rr = compute_rolling_regions(*ways);
    CHECK(!rr.regions[kBallWood].empty());
    CHECK(rr.region_at({2.5, 6.0, 3.5}, "Wood", *ways).has_value());
}

TEST_CASE("Flight columns preserve sparse ray order, wall clearance and heights", "[phase3][autoplay][guide]") {
    using namespace btk::autoplay;
    Terrain terrain;
    for (int i = -12; i <= 12; ++i) {
        if (std::abs(i) < 2) continue;
        for (int j = -3; j <= 3; ++j) {
            const double heights[] = {i < 0 ? 4.0 : 0.0, 32.0};
            terrain.layers.push_cell(pack_cell(i, j), heights);
        }
    }
    terrain.spans.push_cell_one(pack_cell(0, 0), SpanRange{-3.0, 20.0});
    const Ways dense = Ways::build(terrain, {}, {});
    REQUIRE_FALSE(dense.flights.empty());
    // A distant island forces hash lookup without changing the original rays.
    terrain.layers.push_cell_one(pack_cell(24000, 0), 0.0);
    const Ways sparse = Ways::build(terrain, {}, {});
    REQUIRE(dense.flights.size() == sparse.flights.size());
    for (std::size_t i = 0; i < dense.flights.size(); ++i) {
        CHECK(dense.flights[i].from_nid == sparse.flights[i].from_nid);
        CHECK(dense.flights[i].to_nid == sparse.flights[i].to_nid);
    }
    for (std::size_t i = 0; i < dense.num_nodes(); ++i) {
        CHECK(dense.is_rim[i] == sparse.is_rim[i]);
        REQUIRE(dense.back[i].size() == sparse.back[i].size());
        for (std::size_t j = 0; j < dense.back[i].size(); ++j) {
            const auto& a = dense.back[i][j];
            const auto& b = sparse.back[i][j];
            CHECK(a.prior_nid == b.prior_nid);
            CHECK(a.length == b.length);
            CHECK(a.kind_id == b.kind_id);
        }
    }
}

TEST_CASE("Sector planning keeps joins private and matches fresh guides", "[phase3][autoplay][guide]") {
    using namespace btk::autoplay;
    Terrain terrain;
    for (int base : {0, 48, 96})
        for (int i = base; i < base + 6; ++i)
            for (int j = 0; j < 5; ++j)
                terrain.layers.push_cell_one(pack_cell(i, j), 0.0);
    const Ways ways = Ways::build(terrain, {}, {});
    const auto kind_count = ways.kinds.size();
    const std::map<std::string, btk::core::Vec3d> marks{
        {"a", {2.5, 0, 2.5}}, {"b", {50.5, 0, 2.5}}, {"c", {98.5, 0, 2.5}}};
    const std::vector<std::string> goals{"a", "b", "c"};
    const auto plan = plan_level_balls(ways, marks, goals);
    CHECK(ways.kinds.size() == kind_count);
    unsigned compared = 0;
    for (int sector : {3, 2}) {
        auto graph = std::make_shared<Ways>(ways);
        auto origin = marks.at(goals[sector - 2]);
        origin.y += kBallUp;
        const auto goal = marks.at(goals[sector - 1]);
        for (int exit : kCameAll) {
            if (plan.tail_value.at(sector + 1)[exit].breaks >= kInfBreaks) continue;
            for (int entry = 0; entry < 3; ++entry) {
                Guide fresh(graph, goal, nullptr, kFlightDoubt, exit);
                fresh.start_from(origin, kBallsLex[entry]);
                const auto expected = fresh.break_count(origin, kBallsLex[entry], true);
                const auto actual = plan.transitions.at(sector).at({entry, exit});
                CHECK(actual.breaks == expected.breaks);
                CHECK(actual.cost == expected.cost);
                ++compared;
            }
        }
    }
    CHECK(compared == 18);
}

TEST_CASE("Guarded rail steering follows either high side only while continuous", "[phase3][autoplay][rail]") {
    using namespace btk::autoplay;
    for (int side : {-1, 1}) {
        Terrain ground;
        std::vector<btk::core::Vec3d> path{{5.5, 0, 0.5}};
        const double heights[] = {4.0};
        for (int i = 6; i < 24; ++i) {
            path.push_back({i + 0.5, 0, 0.5});
            ground.rails.push_back({i, 0, 0});
            ground.rails.push_back({i, side * 2, 4});
            ground.layers.push_cell(pack_cell(i, side * 2), heights);
        }
        std::sort(ground.rails.begin(), ground.rails.end());
        path.push_back({25.5, 0, 0.5 + 3 * side});
        auto commands = braced_rail_commands(ground, path);
        REQUIRE(commands.size() == 2);
        const auto prefix = "steer " + std::to_string(kWaitFrames) + " 0 ";
        REQUIRE(commands[0].starts_with(prefix));
        const auto targets = parse_steer_points(commands[0].substr(prefix.size()));
        REQUIRE(targets.size() == 2);
        CHECK(targets[0].x == 5.5);
        CHECK(targets[1].x == 25.5);
        CHECK(targets[1].z == 0.5 + 5 * side);
        CHECK(targets[0].hold == -1);
        CHECK(targets[1].hold == -1);
        CHECK(commands[1] == "step " + std::to_string(2 * kSettleStep) + " 0");
        std::erase(ground.rails, RailNode{15, side * 2, 4});
        CHECK(braced_rail_commands(ground, path).empty());
    }
}

TEST_CASE("SR ranks the active clock and HR includes remaining lives", "[phase3][autoplay][tas]") {
    using namespace btk::autoplay;
    using btk::runtime::read_state;
    const auto slow = read_state(std::string_view{R"({"frame":500,"gameplay":{"energy":{
        "points":1200,"lives":4,"life_bonus":200,"elapsed_ms":3000.25}}})"});
    auto fast = slow;
    fast.frame = 510;
    fast.energy->elapsed_ms = 2900;
    fast.energy->lives = 3;
    fast.energy->points = 1399;
    CHECK(slow.energy->score() == 2000);
    CHECK(better_run(TasMode::frames, slow, fast));
    CHECK(better_run(TasMode::sr, fast, slow));
    CHECK(better_run(TasMode::hr, slow, fast));
    ++fast.energy->points;
    CHECK(better_run(TasMode::hr, fast, slow));
    CHECK_FALSE(better_run(TasMode::hr, fast, fast));
    const auto legacy = read_state(std::string_view{R"({"frame":400,"gameplay":{}})"});
    CHECK(better_run(TasMode::frames, legacy, fast));
    CHECK_THROWS(better_run(TasMode::hr, legacy, fast));
    CHECK_THROWS(better_run(TasMode::sr, fast, legacy));
    CHECK_THROWS(read_state(std::string_view{R"({"gameplay":{"energy":{"points":99}}})"}));
}

TEST_CASE("Saved openings preserve the first input frame", "[phase3][autoplay][tas]") {
    using namespace btk::runtime;
    CHECK(steer_from(1) == 276);
    for (int start : {276, 315}) {
        const std::vector<std::string> opening{"bodies 2", "step " + std::to_string(start) + " 0"};
        auto current = opening;
        current.push_back("step 2 1");
        REQUIRE(strip_route_opening(current, opening));
        CHECK(current == std::vector<std::string>{"step 2 1"});
        std::vector<std::string> old{"bodies 2", "step 360 0", "step 2 1"};
        REQUIRE(strip_route_opening(old, opening));
        CHECK(old == std::vector<std::string>{"step " + std::to_string(360 - start) + " 0", "step 2 1"});
        std::vector<std::string> wrong{"bodies 2", "step 360 1", "step 2 1"};
        const auto copy = wrong;
        CHECK_FALSE(strip_route_opening(wrong, opening));
        CHECK(wrong == copy);
    }
}

TEST_CASE("Checkpoint siblings retain independent replies through pruning", "[phase3][autoplay][tree]") {
    using namespace btk::autoplay;
    namespace fs = std::filesystem;
    const char* cli = std::getenv("NMO_TEST_CLI");
    const char* game = std::getenv("BALLANCE");
    if (!cli || !game || !std::getenv("NMO_TEST_PHYSICS"))
        SKIP("Requires NMO_TEST_CLI, BALLANCE and NMO_TEST_PHYSICS");
    const auto level = fs::path(game) / "3D Entities" / "Level" / "Level_01.NMO";
    const auto tag = std::chrono::steady_clock::now().time_since_epoch().count();
    const auto work = fs::temp_directory_path() / ("btk_tree_" + std::to_string(tag));
    REQUIRE(fs::create_directory(work));
    struct Cleanup {
        fs::path dir;
        ~Cleanup() { std::error_code ec; fs::remove_all(dir, ec); }
    } cleanup{work};
    SECTION("TAS saves pin a live checkpoint without replaying the input prefix") {
        auto root = PoolSim::start(btk::core::Nmo(std::string(cli)), game, level, work, 1, "Wood", 1);
        TasSession session(root);
        session.step(40, 1);
        session.save("edge");
        CHECK(root->pool()->live_branches() == 3);
        CHECK_THROWS(session.save("edge"));
        CHECK_THROWS(session.step(1, 16));
        session.step(15, 8);
        CHECK(session.keys() == std::string(1, 0) + std::string(40, 1) + std::string(15, 8));
        CHECK(session.state().frame == session.first() + 55);
        CHECK(root->state().frame == session.first());
        session.drop("edge");
        CHECK(root->pool()->live_branches() == 2);
        CHECK_THROWS(session.drop("edge"));
    }
    SECTION("Loading a TAS slot restores its later trajectory, bodies and movie after divergent inputs") {
        auto root = PoolSim::start(btk::core::Nmo(std::string(cli)), game, level, work, 1, "Wood", 1);
        TasSession session(root);
        session.step(60, 1);
        session.save("origin");
        session.step(40, 5);
        auto first = session.state();
        auto movie = session.keys();
        session.save("left");
        session.load("origin");
        session.step(40, 9);
        REQUIRE(v_dist(first.at, session.state().at) > 0.1);
        auto right = session.keys();
        CHECK_THROWS(session.load("missing"));
        CHECK(session.keys() == right);
        session.load("origin");
        session.drop("origin");
        session.step(40, 5);
        CHECK(session.keys() == movie);
        CHECK(v_dist(first.at, session.state().at) == 0);
        CHECK(v_dist(first.velocity, session.state().velocity) == 0);
        CHECK(first.raw_bodies == session.state().raw_bodies);
        session.step(12, 2);
        auto next = session.state().at;
        session.load("left");
        session.step(12, 2);
        CHECK(v_dist(next, session.state().at) == 0);
    }
    SECTION("TAS search selects the same input branch with one and two workers") {
        std::string retained;
        for (int workers : {1, 2}) {
            auto root = PoolSim::start(btk::core::Nmo(std::string(cli)), game, level, work, 1, "Wood", workers);
            TasSession session(root);
            session.step(75, 0);
            session.save("start");
            auto origin = session.state().at;
            auto goal = origin;
            goal.x += 10;
            CHECK_THROWS(session.search(goal, 10, 3, 0));
            CHECK(session.search(goal, 10, 3, 3) == 63);
            CHECK(v_dist(goal, session.state().at) < 10);
            if (workers == 1) retained = session.keys();
            CHECK(session.keys() == retained);
            session.load("start");
            CHECK(v_dist(origin, session.state().at) == 0);
            session.search(goal, 10, 3, 3);
            CHECK(session.keys() == retained);
        }
    }
    SECTION("Probe refills preserve request order and leave the parent unchanged") {
        auto root = PoolSim::start(btk::core::Nmo(std::string(cli)), game, level, work, 1, "Wood", 2);
        auto pool = root->pool();
        const auto frame = root->state().frame;
        std::vector<SimPool::ProbeCommandsRequest> requests;
        for (int i = 1; i <= 37; ++i)
            requests.push_back({root, {"step " + std::to_string(i % 2 ? 50 - i : i) + " 0"}});
        const auto states = pool->probe_commands_many(requests, false);
        REQUIRE(states.size() == requests.size());
        for (int i = 1; i <= 37; ++i)
            CHECK(states[i - 1].frame == frame + (i % 2 ? 50 - i : i));
        const auto probes = pool->probe_many({
            {root, 7, 0, {1, 2, 4, 8, 0}, "0,0"},
            {root, 3, 0, {}, "0,0"},
            {root, 1, 0, {8, 4, 2, 1, 0}, "0,0"},
        });
        REQUIRE(probes.size() == 3);
        REQUIRE(probes[0].size() == 5);
        CHECK(probes[1].empty());
        REQUIRE(probes[2].size() == 5);
        CHECK(probes[0][0].keys == 1);
        CHECK(probes[0][0].frame == frame + 7);
        CHECK(probes[2][0].keys == 8);
        CHECK(probes[2][0].frame == frame + 1);
        CHECK(pool->live_branches() == 1);
        CHECK(root->step(1).frame == frame + 1);
        root->close();
    }
    SECTION("Energy and TT clock follow the restored branch") {
        if (!std::getenv("NMO_TEST_ENERGY")) return;
        btk::core::Nmo nmo{std::string(cli)};
        nmo.observe_energy = true;
        auto root = PoolSim::start(nmo, game, level, work, 1, "Wood", 2);
        // The harness exposes the ball at 278. Steering first moves it on step 280.
        REQUIRE(root->state().frame == 279);
        REQUIRE(root->opening().size() == 2);
        CHECK(root->opening()[1] == "step 279 0");
        auto steer = root->fork();
        auto idle = root->fork();
        CHECK(steer->step(1, btk::runtime::kKeyDown).at.x < idle->step(1, 0).at.x);
        steer->close();
        idle->close();
        REQUIRE(root->state().pickups);
        CHECK(root->state().pickups->empty());
        const auto start = root->state().energy;
        REQUIRE(start);
        auto a = root->fork();
        a->step(90, 0);
        const auto later = a->state().energy;
        REQUIRE(later);
        CHECK(later->elapsed_ms > start->elapsed_ms);
        CHECK(later->points < start->points);
        auto b = root->fork();
        b->step(90, 0);
        CHECK(b->state().energy == later);
        CHECK(root->state().energy == start);
        a->close();
        b->close();
        root->close();
    }
    SECTION("A later spawn drives the first effective step on Level 12") {
        const auto late = level.parent_path() / "Level_12.NMO";
        if (!fs::exists(late)) SKIP("Requires Level 12");
        auto root = PoolSim::start(btk::core::Nmo(std::string(cli)), game, late, work, 1, "Wood", 1);
        // Level 12 exposes the ball at 317 and accepts movement on step 319.
        REQUIRE(root->state().frame == 318);
        REQUIRE(root->opening().size() == 2);
        CHECK(root->opening()[0] == "bodies 2");
        CHECK(root->opening()[1] == "step 318 0");
        auto idle = root->fork();
        CHECK(root->step(1, 1).at != idle->step(1, 0).at);
    }
    SECTION("A fall is counted once before its delayed life debit") {
        if (!std::getenv("NMO_TEST_ENERGY")) return;
        btk::core::Nmo nmo{std::string(cli)};
        nmo.observe_energy = true;
        auto root = PoolSim::start(nmo, game, level, work, 1, "Wood", 1);
        root->step(84, 0);
        root->step(107, 1);
        CHECK(root->state().deaths == 0);
        auto fall = root->fork();
        CHECK(fall->step(1, 1).deaths == 1);
        REQUIRE(fall->state().energy);
        CHECK(fall->state().energy->lives == 3);
        for (int i = 0; i < 61; ++i) fall->step(1, 0);
        CHECK(fall->state().deaths == 1);
        REQUIRE(fall->state().energy);
        CHECK(fall->state().energy->lives == 2);
        CHECK(root->state().deaths == 0);
    }
    SECTION("An abandoned worker job does not keep its parent alive") {
        auto root = PoolSim::start(btk::core::Nmo(std::string(cli)), game, level, work, 1, "Wood", 4);
        auto pool = root->pool();
        const int start = root->state().frame;
        {
            auto child = root->fork();
            child->send_step(5, 1);
            child->send_step(2, 0);
            REQUIRE(child->has_job());
            REQUIRE(child->has_queued());
        }
        CHECK(pool->live_branches() == 1);
        CHECK(root->step(1).frame == start + 1);
        CHECK_FALSE(pool->broken());
        root.reset();
        CHECK(pool->live_branches() == 0);
        CHECK(pool->closed());
        return;
    }
    SECTION("Tree siblings can be consumed and closed in any order") {
        auto root = PoolSim::start(btk::core::Nmo(std::string(cli)), game, level, work, 1, "Wood", 1);
        const auto start = root->state().frame;
        CHECK(root->try_fork_tree({"step 2 0"}).empty());
        auto children = root->try_fork_tree({"step 5 1", "step 2 0", "step 5 1"});
        REQUIRE(children.size() == 3);
        for (auto& child : children) CHECK(child->waiting() == 1);
        CHECK(children[0]->receive().frame == start + 5);
        children[0]->close();
        CHECK(children[1]->receive().frame == start + 2);
        CHECK(children[2]->receive().frame == start + 5);
        CHECK(children[2]->step(3).frame == start + 8);
        CHECK(root->state().frame == start);
        CHECK(children[1]->state().frame == start + 2);
        root->pool()->close_many(children);
        CHECK(root->pool()->live_branches() == 1);
        CHECK(root->step(1).frame == start + 1);
        CHECK_FALSE(root->pool()->broken());
    }
}

TEST_CASE("Discarding a branch releases its checkpoint exactly once", "[phase3][autoplay][pool]") {
    using namespace btk::autoplay;
    auto pool = std::make_shared<SimPool>(btk::core::PipeProcess{}, 1);
    // One external owner keeps the handle live without requiring a backend.
    auto handle = std::make_shared<PoolHandle>(PoolHandle{42, 2});
    auto root = std::make_shared<PoolSim>(pool, btk::runtime::State{}, handle);
    {
        auto child = root->fork();
        REQUIRE(pool->live_branches() == 2);
        REQUIRE(handle->references == 3);
    }
    CHECK(pool->live_branches() == 1);
    CHECK(handle->references == 2);
    root->close();
    root.reset();
    CHECK(pool->live_branches() == 0);
    CHECK(handle->references == 1);
    CHECK(pool->closed());
}

TEST_CASE("HR plans through sector rewards and bounds only proven income", "[phase3][autoplay][tas]") {
    using namespace btk::autoplay;
    std::vector<btk::extract::SceneObject> scene(3);
    scene[0].name = "P_Extra_Point_01";
    scene[0].at = {9, 0, 0};
    scene[1].name = "P_Extra_Life_01";
    scene[1].at = {2, 0, 0};
    scene[2].name = "P_Extra_Point_02";
    scene[2].at = {1, 0, 0};
    for (auto& obj : scene) obj.groups = {"Sector_01"};
    scene[2].groups = {"Sector_02"};
    const auto plan = RewardPlan::from_scene(scene);
    auto state = btk::runtime::read_state(std::string_view{R"({"gameplay":{"pickups":[],
        "energy":{"points":1000,"lives":3,"life_bonus":200,"elapsed_ms":0}}})"});
    const auto route = plan.order(1, state, {10, 0, 0});
    REQUIRE(route.size() == 2);
    CHECK(route.front().life);
    CHECK(plan.upper(state, 1) == 2020);
    state.pickups->push_back({scene[0].at, false, 2});
    state.energy->points += 140;
    const auto partial = plan.mask(state);
    CHECK(partial.hit == 1);
    CHECK(plan.upper(state, 1) == 2020);
    state.pickups->front().pieces = 6;
    state.energy->points += 80;
    StateKey a, b;
    a.collected = partial;
    b.collected = plan.mask(state);
    CHECK(a != b);
    std::unordered_set<StateKey, StateKeyHash> visited{a, b};
    CHECK(visited.size() == 2);
    CHECK(plan.upper(state, 1) == 2020);
    state.pickups->push_back({scene[1].at, true, 0});
    state.life_pending = true;
    CHECK_FALSE(plan.upper(state, 1));
    state.life_pending = false;
    ++state.energy->lives;
    CHECK(plan.order(1, state, {10, 0, 0}).empty());
    CHECK(plan.upper(state, 1) == 2020);
    CHECK_FALSE(plan.upper(state, 2));
    ++state.checkpoints;
    CHECK(plan.upper(state, 2) == 2240);
    CHECK_FALSE(plan.collected_all(state));
    state.pickups->push_back({scene[2].at, false, 5});
    CHECK_FALSE(plan.collected_all(state));
    state.pickups->back().pieces = 6;
    CHECK(plan.collected_all(state));
    state.life_pending = true;
    CHECK_FALSE(plan.collected_all(state));
    state.life_pending = false;
    state.deaths = 1;
    CHECK_FALSE(plan.collected_all(state));
    state.deaths = 0;
    state.pickups->back().at = scene[0].at;
    CHECK_FALSE(plan.collected_all(state));
    state.pickups->pop_back();
    state.pickups->front().at.x = 100;
    CHECK_FALSE(plan.upper(state, 2));
    state.pickups.reset();
    CHECK_FALSE(plan.upper(state, 2));
    scene[0].groups.push_back("Sector_02");
    CHECK_FALSE(RewardPlan::from_scene(scene).complete);
    const auto life = scene[1];
    scene.assign(65, life);
    CHECK_FALSE(RewardPlan::from_scene(scene).complete);
    CHECK_THROWS(btk::runtime::read_state(std::string_view{R"({"gameplay":{"pickups":[[2,0,0,false,7]]}})"}));
}
