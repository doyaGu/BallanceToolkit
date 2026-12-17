#include <catch2/catch_test_macros.hpp>

#include "btk/autoplay/learn.hpp"
#include "btk/autoplay/plan.hpp"
#include "btk/core/json_util.hpp"
#include "btk/core/obj.hpp"
#include "btk/core/process.hpp"
#include "btk/route/layout.hpp"
#include "btk/verify/specialized.hpp"
#include "btk/view/sheet.hpp"

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>

namespace {

std::filesystem::path make_temp_dir(std::string_view tag) {
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                  std::chrono::steady_clock::now().time_since_epoch())
                  .count();
    std::filesystem::path p =
        std::filesystem::temp_directory_path() / ("btk_spec_test_" + std::string(tag) + "_" + std::to_string(ms));
    std::filesystem::create_directories(p);
    return p;
}

btk::core::ProcessResult run_cli(const std::vector<std::string>& args) {
    std::vector<std::string> argv;
    argv.emplace_back(BTK_BALLANCE_BIN);
    for (const auto& a : args) argv.push_back(a);
    btk::core::ProcessOptions opts;
    return btk::core::run_process(argv, opts);
}

std::vector<btk::extract::SceneObject> make_flat_level_scene() {
    btk::extract::SceneObject floor;
    floor.name = "A01_Floor_01";
    floor.visible = true;
    floor.groups = {"Phys_Floors", "Shadow"};
    floor.at = {15.0, 0.0, 0.0};
    btk::core::Triangle t1;
    t1.points = {btk::core::Vec3d{-5, 0, -5}, btk::core::Vec3d{35, 0, -5}, btk::core::Vec3d{35, 0, 5}};
    btk::core::Triangle t2;
    t2.points = {btk::core::Vec3d{-5, 0, -5}, btk::core::Vec3d{35, 0, 5}, btk::core::Vec3d{-5, 0, 5}};
    floor.packed = btk::core::pack_triangles({t1, t2});

    btk::extract::SceneObject reset;
    reset.name = "PR_Resetpoint_01";
    reset.visible = true;
    reset.groups = {"PR_Resetpoints"};
    reset.at = {0.0, 1.0, 0.0};

    btk::extract::SceneObject cp;
    cp.name = "PC_TwoFlames_01";
    cp.visible = true;
    cp.groups = {"PC_Checkpoints"};
    cp.at = {15.0, 1.0, 0.0};

    btk::extract::SceneObject balloon;
    balloon.name = "PE_Balloon_01";
    balloon.visible = true;
    balloon.groups = {"PE_Levelende"};
    balloon.at = {30.0, 1.0, 0.0};

    return {floor, reset, cp, balloon};
}

} // namespace

TEST_CASE("view::sheet renders multi-panel contact sheets and around_box framing", "[specialized][view]") {
    auto scene = make_flat_level_scene();
    auto box = btk::view::around_box(scene, "PC_TwoFlames_01", 10.0);
    REQUIRE(box.has_value());
    CHECK((*box)[0] == 5.0);
    CHECK((*box)[1] == 25.0);

    btk::view::MapViewOptions opts;
    opts.views = {"top", "front", "iso", "view"};
    opts.scale = 4.0;
    opts.route_points = {{0.0, 0.0, std::nullopt, std::nullopt}, {15.0, 0.0, std::nullopt, 30}, {30.0, 0.0, std::nullopt, std::nullopt}};
    auto res = btk::view::render_map_view_sheet(scene, opts);
    CHECK(res.panel_count == 7); // top + front + 4 iso + view
    CHECK(res.image.width() > 200);
    CHECK(res.image.height() > 200);
}

TEST_CASE("autoplay::plan builds default plans, routes legs, and applies steer fixes", "[specialized][autoplay]") {
    auto scene = make_flat_level_scene();
    auto plan_txt = btk::autoplay::default_autopilot_plan_json(scene);
    auto plan_doc = btk::core::JsonDoc::parse(plan_txt);
    auto pts = btk::autoplay::play_autopilot_plan(scene, plan_doc.root());
    REQUIRE(pts.size() >= 2);

    btk::autoplay::SteerPoint p1, p2;
    p1.x = 5.0; p1.z = 1.0;
    p2.x = 25.0; p2.z = 1.0;
    auto fixed = btk::autoplay::fix_steer_points(
        pts, {-10.0, 40.0, -10.0, 10.0}, {p1, p2}, 0);
    REQUIRE(fixed.size() == 2);
    CHECK(fixed[0].x == 5.0);
}

TEST_CASE("autoplay::learn observation, PolicyNetwork BC/PPO steps, and checkpoint I/O", "[specialized][learn]") {
    CHECK(btk::autoplay::kLearnObsSize == 112);
    CHECK(btk::autoplay::normalize_key_mask(btk::runtime::kKeyUp | btk::runtime::kKeyDown | btk::runtime::kKeyLeft) == btk::runtime::kKeyLeft);
    CHECK(btk::autoplay::key_mask_to_index(btk::runtime::kKeyUp | btk::runtime::kKeyRight) == 6);

    btk::autoplay::PolicyNetwork net(32, 42);
    std::vector<std::array<float, btk::autoplay::kLearnObsSize>> obs(4);
    obs[0][0] = 1.0f; obs[1][1] = 1.0f; obs[2][2] = -1.0f; obs[3][3] = 0.5f;
    std::vector<int> acts{1, 2, 3, 4};

    const float loss0 = net.bc_step(obs, acts, 5e-3f);
    float loss_last = loss0;
    for (int i = 0; i < 10; ++i) loss_last = net.bc_step(obs, acts, 5e-3f);
    CHECK(std::isfinite(loss_last));
    CHECK(loss_last < loss0);

    std::vector<float> old_lp(4, -2.0f), adv{1.0f, -0.5f, 0.25f, -0.75f}, ret{2.0f, -1.0f, 0.5f, 0.0f};
    const float ppo_l = net.ppo_step(obs, acts, old_lp, adv, ret);
    CHECK(std::isfinite(ppo_l));

    auto tmp = make_temp_dir("learn_net");
    auto model_p = tmp / "player.btknet";
    net.save(model_p);
    btk::autoplay::PolicyNetwork loaded(16, 99);
    loaded.load(model_p);
    CHECK(loaded.hidden_size() == 32);
    const auto f1 = net.forward(obs[0]);
    const auto f2 = loaded.forward(obs[0]);
    CHECK(std::abs(f1.value - f2.value) < 1e-6f);
    CHECK(std::abs(f1.probs[1] - f2.probs[1]) < 1e-6f);
    std::filesystem::remove_all(tmp);
}

TEST_CASE("verify::specialized compiles scenarios/shortcuts, checks native probes, and pool search helpers", "[specialized][verify]") {
    auto rdoc = btk::core::JsonDoc::parse(R"({
        "schema_version": 1,
        "name": "SpecRoute",
        "start": {"x": 0, "y": 0, "z": 0, "heading": "+x"},
        "sectors": [[{"road": 20}, {"area": [15, 15], "name": "hub1"}, {"road": 25}]]
    })");
    auto layout = btk::route::layout_route(rdoc.root());

    // 1. Scenarios compiler
    auto sdoc = btk::core::JsonDoc::parse(R"({
        "version": 1,
        "scenarios": [{
            "id": "sc_1",
            "mechanism": "hub1",
            "ball": "Wood",
            "spawn": [0, 2, 0],
            "points": [[0, 0, 0], [10, 0, 0]],
            "frames": 1200,
            "expect": "complete",
            "conditions": [{"type": "ball_region", "radius": 2.0}]
        }]
    })");
    auto compiled_sc = btk::verify::compile_scenarios(sdoc.root(), layout);
    REQUIRE(compiled_sc.size() == 1);
    CHECK(compiled_sc[0].id == "sc_1");

    // 2. Shortcuts compiler (exact route point anchors + unknown owner rejection)
    const auto& hub = layout.named.at("hub1");
    REQUIRE(layout.points3d.size() >= 3);
    const double dx0 = layout.points3d[0].x - hub.position.x;
    const double dz0 = layout.points3d[0].z - hub.position.z;
    const double dx2 = layout.points3d[2].x - hub.position.x;
    const double dz2 = layout.points3d[2].z - hub.position.z;
    std::ostringstream sc_json;
    sc_json << R"({"version": 1, "shortcuts": [{"id": "cut_1",)"
            << R"("leave_after": {"owner": "hub1", "at": [)" << dx0 << "," << dz0 << R"(]},)"
            << R"("resume_before": {"owner": "hub1", "at": [)" << dx2 << "," << dz2 << R"(]},)"
            << R"("waypoints": [{"owner": "hub1", "at": [5, 2], "drive": 30}],)"
            << R"("departure": {"owner": "hub1", "at": [0, 0, 5]},)"
            << R"("landing": {"owner": "hub1", "at": [15, 0, 0]},)"
            << R"("landing_radius": 2.0, "ball": "Wood", "minimum_saved_frames": 30, "tradeoff": "skips outer rail loop"}]})";
    auto cdoc = btk::core::JsonDoc::parse(sc_json.str());
    auto cuts = btk::verify::compile_shortcuts(cdoc.root(), layout);
    REQUIRE(cuts.size() == 1);
    CHECK(cuts[0].id == "cut_1");
    auto spliced = btk::verify::splice_shortcut_points(layout.points3d, cuts);
    CHECK(!spliced.empty());
    auto bad_cdoc = btk::core::JsonDoc::parse(R"({
        "version": 1,
        "shortcuts": [{
            "id": "bad_1",
            "leave_after": {"owner": "nonexistent_hub", "at": [0, 0]},
            "resume_before": {"owner": "hub1", "at": [0, 0]},
            "waypoints": [{"owner": "hub1", "at": [0, 0]}],
            "departure": {"owner": "hub1", "at": [0, 0, 0]},
            "landing": {"owner": "hub1", "at": [1, 0, 0]},
            "landing_radius": 2.0, "ball": "Wood", "minimum_saved_frames": 10, "tradeoff": "bad"
        }]
    })");
    REQUIRE_THROWS(btk::verify::compile_shortcuts(bad_cdoc.root(), layout));

    // 3. Native motion probe specs
    CHECK(btk::verify::native_motion_probe_specs().size() == 7);

    // 4. Pool search observation_digest, completion_reversal, compare_pool_search_outcomes
    auto snap1 = btk::core::JsonDoc::parse(R"({
        "frame": 400, "keys": 1, "ball": {"id": 10},
        "gameplay": {"deaths": 0, "checkpoints": 0, "finished": false},
        "ivp": [
            [20, 1, 0, 0, 1,2,3, 0,0,0,1, 0,0,0, 0,0,0],
            [10, 1, 0, 0, 4,5,6, 0,0,0,1, 0,0,0, 0,0,0]
        ]
    })");
    auto snap2 = btk::core::JsonDoc::parse(R"({
        "frame": 400, "keys": 1, "ball": {"id": 10},
        "gameplay": {"deaths": 0, "checkpoints": 0, "finished": false},
        "ivp": [
            [10, 1, 0, 0, 4,5,6, 0,0,0,1, 0,0,0, 0,0,0],
            [20, 1, 0, 0, 1,2,3, 0,0,0,1, 0,0,0, 0,0,0]
        ]
    })");
    CHECK(btk::verify::pool_observation_digest(snap1.root()) == btk::verify::pool_observation_digest(snap2.root()));

    auto rev = btk::verify::find_completion_reversal({{1}, {2}, {3}}, {{3}, {2, 1}});
    CHECK(rev[0] == 1);
    CHECK(rev[1] == 3);

    btk::verify::PoolSearchOutcome oa;
    oa.root_digest = "abc";
    oa.frame = 500;
    btk::verify::PoolSearchOutcome ob = oa;
    REQUIRE_NOTHROW(btk::verify::compare_pool_search_outcomes(oa, ob));
    ob.frame = 501;
    REQUIRE_THROWS(btk::verify::compare_pool_search_outcomes(oa, ob));
}

TEST_CASE("TAS records keep modes separate and leave unplayed levels empty", "[specialized][cli]") {
    const auto tmp = make_temp_dir("records");
    const auto folder = tmp / "hr" / "2";
    std::filesystem::create_directories(folder);
    std::ofstream(folder / "route.ctl") << "step 1 0\n";
    std::ofstream(folder / "best.json") << R"({"level":"2","mode":"hr","score":2345,"elapsed_ms":135.5,"replay_ok":true})";
    const auto result = run_cli({"records", "--work", tmp.string(), "--json"});
    REQUIRE(result.exit_code == 0);
    const auto doc = btk::core::JsonDoc::parse(result.stdout_text);
    REQUIRE(yyjson_arr_size(doc.root()) == 13);
    auto* row = yyjson_arr_get(doc.root(), 1);
    CHECK(yyjson_is_null(yyjson_obj_get(row, "sr")));
    CHECK(btk::core::json_int(yyjson_obj_get(row, "hr"), "score") == 2345);
    CHECK(yyjson_is_null(yyjson_obj_get(yyjson_arr_get(doc.root(), 12), "hr")));
    std::ofstream(folder / "best.json") << R"({"level":"2","mode":"sr","score":3000,"elapsed_ms":42})";
    CHECK(run_cli({"records", "--work", tmp.string()}).exit_code != 0);
    std::filesystem::remove_all(tmp);
}

TEST_CASE("CLI specialized commands: distinct help pages and view/autopilot execution", "[specialized][cli]") {
    for (const char* cmd : {"seek", "records", "autopilot", "explore", "learn", "view",
                            "verify-scenarios", "verify-shortcuts",
                            "verify-native-motion", "verify-pool-search"}) {
        auto h = run_cli({"help", cmd});
        REQUIRE(h.exit_code == 0);
        REQUIRE(h.stdout_text.find(std::string("ballance ") + cmd) != std::string::npos);
    }

    auto tmp = make_temp_dir("spec_cli");
    auto proj = tmp / "proj";
    REQUIRE(run_cli({"init", proj.string(), "--name", "ViewTest"}).exit_code == 0);
    auto built = tmp / "built";
    REQUIRE(run_cli({"build", (proj / "route.json").string(), "-o", built.string(), "--name", "ViewTest"}).exit_code == 0);

    auto png = tmp / "sheet.png";
    auto vr = run_cli({"view", built.string(), "-o", png.string(), "--views", "top,iso", "--scale", "4", "--json"});
    REQUIRE(vr.exit_code == 0);
    REQUIRE(std::filesystem::exists(png));
    auto vdoc = btk::core::JsonDoc::parse(vr.stdout_text);
    REQUIRE(btk::core::json_int(vdoc.root(), "panels").value_or(0) == 5);

    auto plan_path = tmp / "plan.json";
    {
        std::ofstream pf(plan_path);
        pf << R"({"start": [15.0, 0.0, 0.0], "legs": [{"to": [65.0, 0.0, 0.0]}]})";
    }
    auto ar = run_cli({"autopilot", built.string(), "--plan", plan_path.string(), "--json"});
    REQUIRE(ar.exit_code == 0);
    auto adoc = btk::core::JsonDoc::parse(ar.stdout_text);
    REQUIRE(btk::core::json_int(adoc.root(), "points").value_or(0) >= 2);

    std::filesystem::remove_all(tmp);
}
