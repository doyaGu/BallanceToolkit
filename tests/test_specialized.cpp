#include <catch2/catch_test_macros.hpp>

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
    const auto result = run_cli({"tas", "records", "--work", tmp.string(), "--json"});
    REQUIRE(result.exit_code == 0);
    const auto doc = btk::core::JsonDoc::parse(result.stdout_text);
    REQUIRE(yyjson_arr_size(doc.root()) == 13);
    auto* row = yyjson_arr_get(doc.root(), 1);
    CHECK(yyjson_is_null(yyjson_obj_get(row, "sr")));
    CHECK(btk::core::json_int(yyjson_obj_get(row, "hr"), "score") == 2345);
    CHECK(yyjson_is_null(yyjson_obj_get(yyjson_arr_get(doc.root(), 12), "hr")));
    std::ofstream(folder / "best.json") << R"({"level":"2","mode":"sr","score":3000,"elapsed_ms":42})";
    CHECK(run_cli({"tas", "records", "--work", tmp.string()}).exit_code != 0);
    std::filesystem::remove_all(tmp);
}

TEST_CASE("CLI specialized subcommands: distinct help pages and view sheet execution", "[specialized][cli]") {
    const std::vector<std::vector<std::string>> help_targets = {
        {"help", "tas", "seek"},
        {"help", "tas", "solve"},
        {"help", "tas", "refine"},
        {"help", "tas", "records"},
        {"help", "view"},
        {"help", "view", "preview"},
        {"help", "view", "glb"},
        {"help", "view", "trace"},
        {"help", "verify", "scenarios"},
        {"help", "verify", "shortcuts"},
        {"help", "verify", "motion"},
        {"help", "verify", "pool"},
    };
    for (const auto& args : help_targets) {
        auto h = run_cli(args);
        REQUIRE(h.exit_code == 0);
        REQUIRE(h.stdout_text.find("Options") != std::string::npos);
        REQUIRE(h.stdout_text.find(std::string("ballance ") + args[1]) != std::string::npos);
    }

    auto tmp = make_temp_dir("spec_cli");
    auto proj = tmp / "proj";
    REQUIRE(run_cli({"new", proj.string(), "--name", "ViewTest"}).exit_code == 0);
    auto built = tmp / "built";
    REQUIRE(run_cli({"build", (proj / "route.json").string(), "-o", built.string(), "--name", "ViewTest"}).exit_code == 0);

    auto png = tmp / "sheet.png";
    auto vr = run_cli({"view", built.string(), "-o", png.string(), "--views", "top,iso", "--scale", "4", "--json"});
    REQUIRE(vr.exit_code == 0);
    REQUIRE(std::filesystem::exists(png));
    auto vdoc = btk::core::JsonDoc::parse(vr.stdout_text);
    REQUIRE(btk::core::json_int(vdoc.root(), "panels").value_or(0) == 5);

    std::filesystem::remove_all(tmp);
}
