#include <catch2/catch_test_macros.hpp>
#include "btk/route/layout.hpp"
#include "btk/extract/surfaces.hpp"
#include "btk/core/project.hpp"
#include "btk/core/bridge.hpp"
#include <chrono>
#include <set>
#include <cmath>
#include "btk/verify/room_trials.hpp"
#include "btk/verify/geometry.hpp"
#include "btk/kit/sculpt.hpp"

namespace {
namespace fs = std::filesystem;
struct Workshop {
    fs::path root =
        fs::temp_directory_path() /
        ("btk-room-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::path file = root / "scene.json", out = root / "work";
    Workshop() { fs::create_directory(root); }
    ~Workshop() {
        std::error_code ec;
        fs::remove_all(root, ec);
    }
    auto build(const std::string& types, const std::string& instances = R"([{"type":"unit","id":"A"}])") {
        core_write(
            file,
            R"({"format":"btk.scene.v1","manifest":{"scenes":[{"objects":[]}]},"meshes":{},"room_types":{"unit":)" +
                types + R"(},"rooms":)" + instances + "}");
        btk::route::BuildRouteOptions opts;
        opts.incremental = true;
        return btk::route::build_route_file(file, out, opts);
    }
    static void core_write(const fs::path& path, const std::string& text) {
        btk::core::write_text_atomic(path, text);
    }
    auto audit() {
        auto doc = btk::core::JsonDoc::parse_file(out / "scene_checks.json");
        auto scene = btk::extract::load_scene(out, btk::core::Nmo("unused", false), true);
        return btk::extract::inspect_surfaces(scene, yyjson_obj_get(doc.root(), "surface_checks"));
    }
};
} // namespace
TEST_CASE("Room ports share skew rims, split widths and check grade separation", "[room-component]") {
    Workshop w;
    std::string layout = R"({"ports":{
 "in":{"at":[-10,0,0],"width":7,"balls":["Stone"]},
 "fork":{"at":[0,0,0],"width":12,"forward":[1,0,0.1]},
 "l":{"at":[12,0,5],"width":5},"r":{"at":[12,0,-5],"width":5},
 "low":{"forward":[0,0,1],"at":[-5,-8,-12]},"far":{"forward":[0,0,1],"at":[-5,-8,12]}},
 "runs":[{"id":"panel","from":"in","to":"fork","marking":{"width":1,"offset":3.8}},
 {"id":"branch1","from":"fork","from_half":"left","to":"l","edge":"guard"},
 {"id":"branch2","from":"fork","from_half":"right","to":"r"},
 {"id":"under","from":"low","to":"far"}],
 "overpasses":[{"upper":"panel","lower":"under"}]})";
    auto result = w.build(layout);
    CHECK(result.object_count == 6);
    auto report = w.audit();
    INFO(report.to_json());
    REQUIRE(report.status == "passed");
    CHECK(report.joints == 2);
    CHECK(report.receivers == 4);
    CHECK(w.build(layout).reused_meshes == 6);
    btk::route::BuildRouteOptions opts;
    opts.incremental = true;
    opts.scene_reuse_from = w.out;
    CHECK(btk::route::build_route_file(w.file, w.root / "draft", opts).reused_meshes == 6);
    auto pos = layout.find("-8");
    layout.replace(pos, 2, "-1");
    layout.replace(layout.find("-8"), 2, "-1");
    CHECK_THROWS(w.build(layout));
}
TEST_CASE("Room rail ports feed named sweeps and connectors under a rotated placement",
          "[room-component]") {
    Workshop w;
    auto layout = R"({"ports":{"a":{"section":"rail"},"b":{"section":"rail","at":[10,0,0]},
 "c":{"section":"rail","at":[30,0,0]},"d":{"section":"rail","at":[42,0,0],"gauge":3.5}},
 "runs":[{"id":"before","from":"a","to":"b"},{"id":"after","from":"c","to":"d"},
 {"id":"join","kind":"connect","from":"before","to":"after"}]})";
    w.build(layout, R"([{"type":"unit","id":"B","at":[15,10,8],"yaw":90}])");
    auto report = w.audit();
    INFO(report.to_json());
    CHECK(report.status == "passed");
    CHECK(report.joints == 32);
    CHECK_THROWS(w.build(
        R"({"ports":{"a":{"balls":["Stone"]},"b":{"at":[10,0,0],"balls":["Paper"]}},"runs":[{"id":"x","from":"a","to":"b"}]})"));
}

namespace {
constexpr auto relay = R"({
 "ports":{"near":{},"far":{"along":1},"s":{"at":[-14,0,0]},"p":{"at":[-9,0,0]},
 "k":{"at":[-10,0,10]},"r":{"at":[-15,0,-10]},"call":{"at":[10,0,0],"along":1},"gate":{"at":[15,0,0],"along":1}},
 "runs":[{"from":"near","to":"far","id":"Bridge","role":"moving_deck"}],
 "bridge":{"run":"Bridge","travel":[0,0,12],"reset":"r","recall":"call"},
 "counterweight":{"start":"s","socket":"p","balls":["Wood","Stone"]},
 "lock":{"at":"gate","key":"k"}})";
}
TEST_CASE("Native relays bind their own objects, state, ball filters and events", "[room-component]") {
    Workshop w;
    w.build(relay, R"([{"type":"unit","id":"X","span":16},{"type":"unit","id":"Y","yaw":90,
                    "at":[80,15,20],"span":24,"weight_balls":["Stone"]}])");
    auto doc = btk::core::JsonDoc::parse_file(w.out / "scripts.json");
    auto list = yyjson_obj_get(doc.root(), "scripts");
    REQUIRE(yyjson_arr_size(list) == 2);
    using namespace btk::core;
    auto x = BridgeProgram::parse(yyjson_arr_get(list, 0));
    auto y = BridgeProgram::parse(yyjson_arr_get(list, 1));
    CHECK(x.deck == "X_Bridge");
    CHECK(x.balls.size() == 2);
    CHECK(y.balls == std::vector<std::string>{"Stone"});
    CHECK(v_dist(y.home, {80, 15, 8}) < 1e-5);
    CHECK(v_dist(y.away, {92, 15, 8}) < 1e-5);
    CHECK(x.event("Reset") != y.event("Reset"));
    CHECK(w.audit().status == "passed");
    CHECK_THROWS(w.build(relay, R"([{"type":"unit","id":"X","weight_balls":["Rubber"]}])"));
    CHECK_THROWS(w.build(relay, R"([{"type":"unit","id":"X"},{"type":"unit","id":"X"}])"));
}

TEST_CASE("Continuous room sweeps catch a thin obstruction between clear endpoints", "[room-component]") {
    auto box = [](btk::core::Vec3d center, btk::core::Vec3d half, double angle = 0) {
        btk::kit::SculptMesh mesh;
        mesh.add_box("Floor_Wood", center, half, angle);
        btk::extract::SceneObject o;
        o.packed = btk::core::pack_triangles(btk::core::read_obj_text(mesh.mesh().to_obj_text()));
        return o;
    };
    using btk::verify::sweep_intersects;
    auto slab = box({0, 1, 0}, {1, 1, 2});
    auto wall = box({6, 2, 0}, {.05, 3, 4}, 17);
    CHECK_FALSE(sweep_intersects(slab, {}, wall));
    CHECK_FALSE(sweep_intersects(slab, {-12, 0, 0}, wall));
    CHECK(sweep_intersects(slab, {12, 0, 0}, wall));
    CHECK_FALSE(sweep_intersects(slab, {12, 0, 0}, box({6, -1, 0}, {10, 1, 4})));
    CHECK_THROWS(sweep_intersects({}, {1, 0, 0}, wall));
}

TEST_CASE("Wide bridge landings cover both dock positions after span and frame changes",
          "[room-component]") {
    Workshop w;
    std::string spec = relay;
    spec.insert(
        spec.find(R"("near":)"),
        R"("a":{"at":[-8,0,0],"width":36},"b":{"width":36},"c":{"along":1,"width":36},"d":{"along":1,"at":[8,0,0],"width":36},)");
    spec.insert(spec.find(R"("runs":[)") + 8,
                R"({"from":"a","to":"b","id":"A"},{"from":"c","to":"d","id":"B"},)");
    spec.insert(spec.find(R"("travel":)"), R"("banks":["A","B"],)");
    auto pair =
        R"([{"type":"unit","id":"E","span":18},{"type":"unit","id":"W","yaw":90,"at":[90,-12,-10],"span":24,"weight_balls":["Stone"]}])";
    w.build(spec, pair);
    auto report = w.audit();
    INFO(report.to_json());
    CHECK(report.joints == 8);
    CHECK(report.status == "passed");
    spec.replace(spec.find(",12]"), 4, ",18]");
    w.build(spec, pair);
    CHECK(w.audit().status == "failed");
    spec.replace(spec.find(R"("A","B")"), 7, R"("A","Z")");
    CHECK_THROWS(w.build(spec, pair));
}

TEST_CASE("Striping follows both triangles of a sloping turn", "[room-component]") {
    Workshop w;
    w.build(R"({"ports":{"a":{"width":9},"b":{"at":[17,-6,-7],"forward":[1,0,-1],"width":9}},
               "runs":[{"id":"Drop","from":"a","to":"b","marking":{"width":0.6}}]})");
    CHECK(w.audit().status == "passed");
    CHECK(fs::exists(w.out / "A_Drop_mark.obj"));
    auto scene = btk::extract::load_scene(w.out, btk::core::Nmo("unused", false), true);
    auto stripe = std::find_if(scene.begin(), scene.end(), [](auto& o) { return o.name == "A_Drop_mark"; });
    REQUIRE(stripe != scene.end());
    CHECK(stripe->has_group("Shadow"));
    CHECK_FALSE(stripe->has_group("Phys_Floors"));
}

TEST_CASE("A sampled diagonal seam is distinct from an overlapping floor", "[room-component]") {
    auto slab = [](std::string name, std::string face) {
        btk::extract::SceneObject o;
        o.name = name;
        o.groups = {"Phys_Floors"};
        o.packed = btk::core::pack_triangles(
            btk::core::read_obj_text("v 0 0 0\nv 0 0 5\nv 5 0 5\nv 5 0 0\n" + face + "\n"));
        return o;
    };
    auto a = slab("A", "f 1 2 3");
    auto b = slab("B", "f 1 3 4");
    CHECK(btk::verify::check_geometry({a, b}, true).findings.empty());
    b.packed = a.packed;
    CHECK_FALSE(btk::verify::check_geometry({a, b}, true).findings.empty());
}

TEST_CASE("Guard tube ends share the same plane on a descending corner", "[room-component]") {
    Workshop w;
    w.build(
        R"({"ports":{"a":{"edge":"guard"},"b":{"at":[17,-6,-7],"edge":"guard","forward":[1,0,-1]},"c":{"at":[24,-12,-24],"forward":[0,0,-1]}},
               "runs":[{"id":"first","from":"a","to":"b"},{"id":"second","from":"b","to":"c"}]})");
    auto scene = btk::extract::load_scene(w.out, btk::core::Nmo("unused", false), true);
    REQUIRE(scene.size() == 4);
    auto report = btk::verify::check_geometry(scene, true);
    for (auto& f : report.findings) {
        INFO(f.what);
        CHECK(f.kind != "overlap");
    }
    // Count the two cap centers and sixteen vertices in the diagonal cut.
    for (const auto& obj : scene)
        if (obj.name.ends_with("_guard")) {
            std::set<std::pair<int, int>> seam;
            auto& points = obj.packed.positions;
            for (size_t i = 0; i < points.size(); i += 3) {
                if (std::abs(points[i] - points[i + 2] - 24) < 1e-4)
                    seam.emplace(std::lround(points[i] * 100), std::lround(points[i + 1] * 100));
            }
            CHECK(seam.size() == 18);
        }
}

TEST_CASE("Local trials skip only cases explicitly scoped away from edited rooms", "[room-component]") {
    using namespace btk::verify;
    auto plan =
        btk::core::JsonDoc::parse(R"({"dependencies":{"move":["A"],"cross":["A","B"],"always":["*"]}})");
    TrialScope changed{"", std::set<std::string>{"B"}};
    CHECK_FALSE(trial_selected(plan.root(), "move", changed));
    for (auto id : {"cross", "always", "unknown"})
        CHECK(trial_selected(plan.root(), id, changed));
    changed.changed->insert("*");
    CHECK(trial_selected(plan.root(), "move", changed));
    changed.only = "move";
    CHECK_FALSE(trial_selected(plan.root(), "cross", changed));
}
