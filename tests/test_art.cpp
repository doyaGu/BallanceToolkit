#include "btk/kit/sculpt.hpp"
#include "btk/extract/surfaces.hpp"
#include "btk/verify/gaps.hpp"
#include <catch2/catch_test_macros.hpp>
#include "btk/route/layout.hpp"
#include "btk/core/project.hpp"
#include <chrono>
#include <map>
#include <cmath>

namespace {
using namespace btk;
auto model(std::string spec) {
    auto doc = core::JsonDoc::parse("[" + spec + "]");
    return kit::build_sculpt_from_spec(doc.root());
}
void closed(const kit::SculptMesh& mesh) {
    using Key = std::array<double, 3>;
    std::map<std::pair<Key, Key>, int> edges;
    for (auto& tri : core::read_obj_text(mesh.mesh().to_obj_text())) {
        auto& p = tri.points;
        auto cross = v_cross(v_sub(p[1], p[0]), v_sub(p[2], p[0]));
        REQUIRE(v_len(cross) > 1e-8);
        for (int i = 0; i < 3; ++i) {
            auto a = p[i], b = p[(i + 1) % 3];
            CHECK(v_dot(cross, tri.normals->at(i)) > 0);
            ++edges[{{a.x, a.y, a.z}, {b.x, b.y, b.z}}];
        }
    }
    for (auto& [edge, count] : edges) {
        REQUIRE(count == 1);
        CHECK(edges.contains({edge.second, edge.first}));
    }
}
} // namespace
TEST_CASE("Turned profiles close their UV seam, preserve bevel creases and wrap around tilted axes", "[p7]") {
    auto m = model(R"({"lathe":{"material":"Rail","center":[1,2,3],"axis":[1,1,0],"sides":8,"repeats":3,
        "profile":[[0,1],[1,1],[1,2],[2,2]],"bands":["Rail","TowerRoof","Rail"]}})");
    CHECK(m.face_count() == 64);
    CHECK(m.boxes().size() == 64);
    CHECK(m.materials().size() == 2);
    closed(m);
    auto tris = core::read_obj_text(m.mesh().to_obj_text());
    CHECK(tris[0].points[0] == tris[14].points[1]);
    CHECK(tris[0].normals->at(0) == tris[14].normals->at(1));
    CHECK(tris[14].uvs->at(1).x == 3);
    CHECK(std::abs(v_dot(tris[0].normals->at(2), tris[16].normals->at(1))) < 1e-5);
    for (auto profile : {"[[0,1],[1,0]]", "[[0,1],[0,2]]", "[[0,1],[-1,2]]"})
        CHECK_THROWS(model(std::string(R"({"lathe":{"material":"Rail","center":[0,0,0],"profile":)") +
                           profile + "}}"));
}

TEST_CASE("Concave panels have a continuous bevel, separate rim material and no open edges", "[p7]") {
    auto m = model(R"({"panel":{"center":[0,0,0],"normal":[0,0,1],"right":[1,0,0],"thickness":1,"bevel":0.1,
        "outline":[[0,0],[0,4],[1,4],[1,1],[4,1],[4,0]],"material":"Floor_Wood","edge":"Rail"}})");
    CHECK(m.materials().size() == 2);
    CHECK(m.face_count() == 44);
    closed(m);
    std::vector<core::Vec2d> rect{{0, 0}, {2, 0}, {2, 1}, {0, 1}};
    auto add = [&](core::Vec3d right, double bevel) {
        kit::SculptMesh panel;
        panel.add_panel("Rail", "Rail", {}, {0, 1, 0}, right, rect, 4, bevel);
        return panel;
    };
    closed(add({1, 0, 0}, 0));
    CHECK_THROWS(add({0, 1, 0}, .1));
    CHECK_THROWS(add({1, 0, 0}, .6));
    CHECK_THROWS(add({1, 0, 0}, 2));
}

namespace {
namespace fs = std::filesystem;
struct Studio {
    fs::path root =
        fs::temp_directory_path() /
        ("btk-model-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::path out = root / "out";
    Studio() { fs::create_directory(root); }
    ~Studio() {
        std::error_code ec;
        fs::remove_all(root, ec);
    }
    auto build(std::string src) {
        core::write_text_atomic(root / "scene.json", R"({"format":"btk.scene.v1",)" + src + "}");
        route::BuildRouteOptions opts;
        opts.incremental = true;
        return route::build_route_file(root / "scene.json", out, opts);
    }
};
} // namespace
TEST_CASE("Sculpt sources resolve stock finishes, rotate grain, and invalidate only their own mesh", "[p7]") {
    Studio w;
    auto spec = [](std::string finish) {
        return R"("manifest":{"scenes":[{"objects":[{"name":"Timber","mesh":{"obj":"T.obj"}}]}]},
        "meshes":{"T.obj":{"sculpt":[{"box":{"center":[0,0,0],"half":[1,1,1],"material":"beam"}}],
        "finishes":{"beam":)" +
               finish + "}}}";
    };
    auto src = spec(R"({"material":"Floor_Wood","projection":"box","tile":[2,4],"angle":90,"offset":[1,0]})");
    CHECK(w.build(src).rebuilt_meshes == 1);
    auto mesh = core::read_obj(w.out / "T.obj");
    REQUIRE(mesh.size() == 12);
    for (auto& face : mesh) {
        CHECK(face.material == "Floor_Wood");
        for (auto uv : *face.uvs) {
            CHECK(std::abs(uv.x - 1) == .5);
            CHECK(std::abs(uv.y) == .25);
        }
    }
    CHECK(w.build(src).reused_meshes == 1);
    auto hash = core::sha256_file(w.out / "T.obj");
    CHECK_THROWS(w.build(spec(R"({"projection":"xz","material":"Rail"})")));
    CHECK_THROWS(w.build(spec(R"({"tile":[1,0]})")));
    CHECK_THROWS(w.build(spec(R"({"material":"NotAStockMaterial"})")));
    CHECK(core::sha256_file(w.out / "T.obj") == hash);
    CHECK(w.build(spec(R"({"material":"Rail","projection":"box"})")).rebuilt_meshes == 1);
}

TEST_CASE("Detail arrays measure 3D length and share one mesh across banked and upright frames", "[p7]") {
    Studio w;
    std::string src = R"("manifest":{"scenes":[{"objects":[{"name":"Deck","mesh":{"obj":"D.obj"},
            "transform":{"position":[1,0,4],"rotation_euler_deg":[0,90,0]}}]}]},
        "meshes":{"D.obj":{"sweep":{"kind":"floor","segments":[{"line":[12,0,5]}],"width":6,"bank":12}},
                  "C.obj":{"sculpt":[{"box":{"material":"Rail","center":[0,0,0],"half":[1,1,1]}}]}},
        "details":[{"id":"Tie","mesh":"C.obj","along":"D.obj","spacing":6.5},
                   {"id":"Pier","mesh":"C.obj","along":"D.obj","edge":"left","spacing":6,"start":1,"end":1,"upright":true}])";
    CHECK(w.build(src).object_count == 6);
    auto doc = core::JsonDoc::parse_file(w.out / "manifest.json");
    auto list = yyjson_obj_get(yyjson_arr_get_first(yyjson_obj_get(doc.root(), "scenes")), "objects");
    auto obj = [&](size_t i) { return yyjson_arr_get(list, i); };
    auto m = [&](int i, int k) {
        return yyjson_get_num(
            yyjson_arr_get(yyjson_obj_get(yyjson_obj_get(obj(i), "transform"), "matrix"), k));
    };
    CHECK(core::json_str(yyjson_obj_get(obj(1), "mesh"), "obj") == "C.obj");
    CHECK(core::json_str(yyjson_obj_get(obj(5), "mesh"), "of") == "Tie_0");
    CHECK(std::abs(m(2, 13) - 2.5) < 1e-6);
    CHECK(std::abs(m(2, 14) + 2) < 1e-6);
    CHECK(std::abs(m(2, 1) - 5. / 13) < 1e-6);
    CHECK(m(4, 5) == 1);
    CHECK(m(4, 12) > 3);
    CHECK_FALSE(fs::exists(w.out / "scripts.json"));
    src.replace(src.find("6.5"), 3, "0");
    CHECK_THROWS(w.build(src));
}

TEST_CASE("Inlays retain their outline across sloped triangles without creating invisible floors", "[p7]") {
    Studio w;
    auto spec = [](double z, double scale) {
        return R"("manifest":{"scenes":[{"objects":[{"name":"Hill","mesh":{"obj":"D.obj"}}]}]},
        "meshes":{"D.obj":{"sweep":{"kind":"floor","segments":[{"line":[10,0,2]}],"width":6}}},
        "inlays":[{"id":"Rose","on":"Hill","at":[5,1,)" +
               std::to_string(z) + R"(],"material":"Rail","ring":[1,2],"min_scale":)" +
               std::to_string(scale) + "}]";
    };
    CHECK(w.build(spec(0, 1)).object_count == 2);
    auto check = [&](double radius) {
        auto tris = core::read_obj(w.out / "Rose.obj");
        REQUIRE(tris.size() >= 96);
        double largest = 0, error = 0;
        for (auto& tri : tris)
            for (auto p : tri.points) {
                largest = std::max(largest, std::hypot(p.x, p.z));
                error = std::max(error, std::abs(p.y - .2 * p.x - .016));
            }
        CHECK(std::abs(largest - radius) < 1e-5);
        CHECK(error < 1e-5);
    };
    check(2);
    CHECK_THROWS(w.build(spec(2, 1)));
    check(2);
    CHECK(w.build(spec(2, .4)).reused_meshes == 1);
    check(1);
    auto doc = core::JsonDoc::parse_file(w.out / "manifest.json");
    auto objs = yyjson_obj_get(yyjson_arr_get_first(yyjson_obj_get(doc.root(), "scenes")), "objects");
    auto groups = yyjson_obj_get(yyjson_arr_get(objs, 1), "groups");
    REQUIRE(yyjson_arr_size(groups) == 1);
    CHECK(std::string(yyjson_get_str(yyjson_arr_get_first(groups))) == "Shadow");
}

TEST_CASE("Twisted torus knots weld both seams with independent UVs and periodic normals", "[p7]") {
    auto m = model(R"({"knot":{"material":"Rail","trim":"TowerRoof","center":[1,2,3],"axis":[1,2,-3],
        "major":7,"orbit":2,"width":0.5,"height":0.3,"phase":37,"twists":-2,"segments":64,"sides":8}})");
    CHECK(m.face_count() == 1024);
    CHECK(m.materials().size() == 2);
    closed(m);
    auto tris = core::read_obj_text(m.mesh().to_obj_text());
    auto seam = tris[63 * 16 + 1];
    CHECK(tris.front().points[0] == seam.points[2]);
    CHECK(tris.front().normals->at(0) == seam.normals->at(2));
    CHECK(seam.uvs->at(2).x == 12);
    CHECK(tris[14].uvs->at(1).y == 1);
    kit::TorusKnot k{8, 2, .5, .3};
    auto make = [&] { kit::SculptMesh().add_knot("A", "B", {}, {1, 0, 0}, k); };
    k.q = 4;
    CHECK_THROWS(make());
    k.q = 3;
    k.width = 2.1;
    CHECK_THROWS(make());
    k.width = .5;
    k.segments = 10;
    CHECK_THROWS(make());
}

TEST_CASE("Warped cages have closed window reveals and an optional full-length opening", "[p7]") {
    auto make = [](int open) {
        return model(R"({"cage":{"material":"Colums_blue","rim":"Rail","center":[0,0,0],"axis":[1,0,0],
          "radius":7,"length":14,"thickness":0.3,"waist":1,"flare":0.5,"wave":0.8,"lobes":3,
          "bays":2,"ribs":5,"twist":65,"open":)" +
                     std::to_string(open) + "}}");
    };
    auto full = make(0), cut = make(2);
    closed(full);
    closed(cut);
    CHECK(cut.face_count() < full.face_count());
    CHECK(cut.materials().size() == 2);
    CHECK_THROWS(make(5));
    kit::RibCage c{14, 6, .4};
    c.waist = 5;
    c.wave = 1;
    CHECK_THROWS(kit::SculptMesh().add_cage("A", "B", {}, {0, 0, 1}, c));
}

TEST_CASE("Viewing gaps seal every strand even across the knot seam", "[p7]") {
    auto m = model(R"({"knot":{"material":"Rail","trim":"TowerRoof","center":[0,0,0],"axis":[1,0,0],
       "major":10,"orbit":3,"width":0.6,"segments":80,"sides":8,"opening":90,"opening_angle":0}})");
    CHECK(m.face_count() == (60 * 2 + 4) * 8);
    closed(m);
    for (const auto& box : m.boxes()) CHECK(box[2] > -10);
    kit::TorusKnot k{8, 2, .5, .3};
    k.opening = .02;
    CHECK_THROWS(kit::SculptMesh().add_knot("A", "B", {}, {1, 0, 0}, k));
}

TEST_CASE("Swept floors leave real voids with capped lips and no floating path details", "[p7]") {
    Studio w;
    auto spec = [](std::string gaps) {
        return R"("manifest":{"scenes":[{"objects":[{"name":"Jump","mesh":{"obj":"D.obj"}}]}]},
        "meshes":{"D.obj":{"sweep":{"kind":"floor","segments":[{"line":[40,0,0]}],"step":3,
                   "gaps":)" +
               gaps + R"(,"width":6}},
                  "C.obj":{"sculpt":[{"box":{"material":"Rail","center":[0,0,0],"half":[1,1,1]}}]}},
        "details":[{"id":"Pin","mesh":"C.obj","along":"D.obj","spacing":5}])";
    };
    CHECK(w.build(spec("[[0.25,0.5],[0.6,0.8]]")).object_count == 7);
    std::map<int, double> ends;
    for (const auto& tri : core::read_obj(w.out / "D.obj")) {
        auto [a, b, c] = tri.points;
        auto lo = std::min({a.x, b.x, c.x}), hi = std::max({a.x, b.x, c.x});
        CHECK((hi <= 10 || lo >= 20));
        CHECK((hi <= 24 || lo >= 32));
        if (hi == lo) ends[int(lo)] += v_cross(v_sub(b, a), v_sub(c, a)).x;
    }
    for (int x : {10, 24, 40}) CHECK(ends[x] > 0);
    for (int x : {0, 20, 32}) CHECK(ends[x] < 0);
    for (auto invalid : {"[[0,0.5]]", "[[0.2,0.1]]", "[[0.1,0.4],[0.3,0.6]]", "[[0.1,1]]", "3"})
        CHECK_THROWS(w.build(spec(invalid)));
}

TEST_CASE("Independent signed floor edges can place an entire island beside a banked spine", "[p7]") {
    Studio w;
    auto spec = [](std::string edges) {
        return R"("manifest":{"scenes":[{"objects":[{"name":"Spur","mesh":{"obj":"D.obj"}}]}]},
        "meshes":{"D.obj":{"sweep":{"kind":"floor","segments":[{"line":[20,0,0]}],
                    "bank":30,"edges":)" +
               edges + "}}}";
    };
    REQUIRE(w.build(spec("[[0,-2,2],[0.5,3,9],[1,-1,5]]")).object_count == 1);
    bool left = false, right = false;
    for (const auto& tri : core::read_obj(w.out / "D.obj"))
        for (auto p : tri.points)
            if (std::abs(p.x - 10) < 1e-6) {
                left |= v_dist(p, {10, 1.5, -3 * std::sqrt(.75)}) < 1e-6;
                right |= v_dist(p, {10, 4.5, -9 * std::sqrt(.75)}) < 1e-6;
            }
    CHECK(left);
    CHECK(right);
    for (auto bad : {"[[0,1,1],[1,-1,1]]", "[[0,-2,2],[0.8,-2,2]]", "[[0,-1,1],[1,-1,1]],\"width\":5"})
        CHECK_THROWS(w.build(spec(bad)));
}

TEST_CASE("A trace must cross real empty space and return to a floor without skipped samples", "[p7]") {
    auto deck = [](double a, double b) {
        extract::SceneObject o;
        o.groups = {"Phys_Floors"};
        core::Triangle t1, t2;
        t1.points = {core::Vec3d{a, 0, -2}, {a, 0, 2}, {b, 0, 2}};
        t2.points = {core::Vec3d{a, 0, -2}, {b, 0, 2}, {b, 0, -2}};
        o.packed = core::pack_triangles({t1, t2});
        return o;
    };
    std::vector scene{deck(-5, 0), deck(5, 10)};
    std::vector<verify::TraceRow> path(17);
    for (int i = 0; i < 17; ++i) {
        path[i].frame = i;
        path[i].pos = {i * .5 - 1, i >= 9 && i <= 13 ? 3. : 2., 0};
    }
    auto run = [&] { return verify::inspect_floor_gaps(scene, path, 1); };
    auto report = run();
    REQUIRE(report.crossings.size() == 1);
    CHECK(report.crossings[0].first_void == 4);
    CHECK(report.crossings[0].last_void == 11);
    CHECK(report.crossings[0].landing == 14);
    auto rim = deck(-2, 9);
    for (size_t i = 2; i < rim.packed.positions.size(); i += 3) rim.packed.positions[i] += 2.5f;
    scene.push_back(rim);
    auto rolling = path;
    for (auto& row : rolling) row.pos.y = 2;
    CHECK(verify::inspect_floor_gaps(scene, rolling, 1).status == "failed");
    scene.pop_back();
    auto bridge = deck(0, 5);
    bridge.visible = false;
    scene.push_back(bridge);
    CHECK(run().status == "failed");
    scene.back().groups = {"Shadow"};
    CHECK(run().status == "passed");
    path.pop_back();
    path.pop_back();
    path.pop_back();
    CHECK(run().status == "failed");
    path.erase(path.begin() + 6);
    CHECK_THROWS(run());
}

TEST_CASE("Declared floor gaps require every gap ID to be crossed even when total count matches", "[gaps][scene]") {
    auto deck = [](double a, double b) {
        extract::SceneObject o;
        o.groups = {"Phys_Floors"};
        core::Triangle t1, t2;
        t1.points = {core::Vec3d{a, 0, -2}, {a, 0, 2}, {b, 0, 2}};
        t2.points = {core::Vec3d{a, 0, -2}, {b, 0, 2}, {b, 0, -2}};
        o.packed = core::pack_triangles({t1, t2});
        return o;
    };
    std::vector scene{deck(-5, 0), deck(5, 15), deck(20, 30)};
    std::vector<verify::DeclaredGap> declared{
        {"Track/gap_0", "Track", {0, 0, 0}, {5, 0, 0}, 4.0},
        {"Track/gap_1", "Track", {15, 0, 0}, {20, 0, 0}, 4.0},
    };

    // Trace 1 crosses gap_0 forward AND backward (count == 2), but misses gap_1!
    std::vector<verify::TraceRow> bounce;
    int f = 0;
    for (int i = 0; i <= 16; ++i) bounce.push_back({f++, {i * 0.5 - 1.0, 2.0, 0}, {}, {}, {}});
    for (int i = 15; i >= 0; --i) bounce.push_back({f++, {i * 0.5 - 1.0, 2.0, 0}, {}, {}, {}});
    auto rep_miss = verify::inspect_floor_gaps(scene, bounce, 2, declared);
    CHECK(rep_miss.crossings.size() == 2);
    CHECK(rep_miss.status == "failed");
    REQUIRE(rep_miss.missed_gaps.size() == 1);
    CHECK(rep_miss.missed_gaps[0] == "Track/gap_1");
    CHECK(rep_miss.declared_gaps[0].crossings == 2);
    CHECK(rep_miss.declared_gaps[0].status == "checked");
    CHECK(rep_miss.declared_gaps[1].crossings == 0);
    CHECK(rep_miss.declared_gaps[1].status == "unchecked");

    // Trace 2 crosses both gap_0 and gap_1
    std::vector<verify::TraceRow> full;
    for (int i = 0; i <= 50; ++i) full.push_back({i, {i * 0.5 - 1.0, 2.0, 0}, {}, {}, {}});
    auto rep_ok = verify::inspect_floor_gaps(scene, full, 2, declared);
    CHECK(rep_ok.status == "passed");
    REQUIRE(rep_ok.crossings.size() == 2);
    CHECK(rep_ok.crossings[0].gap_id == "Track/gap_0");
    CHECK(rep_ok.crossings[1].gap_id == "Track/gap_1");
    CHECK(rep_ok.missed_gaps.empty());
    CHECK(rep_ok.undeclared_crossings == 0);

    // Swept floor with gaps exports surface_checks.gaps automatically into scene_checks.json
    Studio w;
    REQUIRE(w.build(R"("manifest":{"scenes":[{"objects":[{"name":"Jump","mesh":{"obj":"D.obj"}}]}]},
        "meshes":{"D.obj":{"sweep":{"kind":"floor","segments":[{"line":[40,0,0]}],"step":3,
                   "gaps":[[0.25,0.5],[0.6,0.8]],"width":6}}})")
                .object_count == 1);
    auto checks = core::JsonDoc::parse_file(w.out / "scene_checks.json");
    auto* gaps = yyjson_obj_get(yyjson_obj_get(checks.root(), "surface_checks"), "gaps");
    REQUIRE(yyjson_is_arr(gaps));
    CHECK(yyjson_arr_size(gaps) == 2);
}

TEST_CASE("Non-planar floor channels morph smoothly along curved banked paths and stitch to flat decks",
          "[scene][channel]") {
    Studio w;
    // A descending curved wood chute that starts flat (attached to a platform port), morphs into a curved U-trough
    // and asymmetric trough through a banked turn, and returns to flat at the exit.
    const std::string src = R"("manifest":{"scenes":[{"objects":[
            {"name":"Entry","mesh":{"obj":"entry.obj"}},
            {"name":"Chute","mesh":{"obj":"chute.obj"}},
            {"name":"Exit","mesh":{"obj":"exit.obj"}}
        ]}]},
        "meshes":{
            "entry.obj":{"platform":{"outline":[[-10,-5],[0,-5],[0,5],[-10,5]],"height":4,"depth":4,
                         "paving":"wood","ports":[{"start":"chute.obj"}]}},
            "chute.obj":{"sweep":{"kind":"floor","paving":"wood","width":7,"depth":4,"origin":[0,4,0],
                         "bank":[[0,0],[0.5,14],[1,0]],
                         "elevation":[[0,0,0],[1,-4,0]],
                         "sections":[[0,"flat"],[0.25,"u"],[0.55,{"trough":{"depth":1.8,"segments":8,"bias":-0.15}}],[0.8,"chute"],[1,"flat"]],
                         "segments":[{"arc":{"radius":18,"angle":90}}]}},
            "exit.obj":{"sweep":{"kind":"floor","paving":"wood","width":7,"depth":4,"origin":[40,-10,-16],
                         "yaw":45,"section":"u","segments":[{"line":[12,0,0]}]}}
        })";
    REQUIRE(w.build(src).object_count == 3);
    auto chute = core::read_obj(w.out / "chute.obj");
    REQUIRE(chute.size() > 120);
    // Verify curved non-planar cross-section depth inside the channel (sides higher than center!)
    bool saw_concave_u = false;
    for (const auto& t : chute) {
        if (t.material != "Floor_Wood") continue;
        for (const auto& p : t.points) {
            if (p.x > 10 && p.x < 24 && std::abs(p.y) > 0.1) saw_concave_u = true;
        }
    }
    CHECK(saw_concave_u);
    auto checks = core::JsonDoc::parse_file(w.out / "scene_checks.json");
    auto scene_objs = extract::load_scene(w.out, core::Nmo("unused", false), true);
    auto audit = extract::inspect_surfaces(scene_objs, yyjson_obj_get(checks.root(), "surface_checks"));
    INFO(audit.to_json());
    CHECK(audit.status == "passed");
    CHECK(audit.joints >= 6);
    CHECK(audit.open_shells.empty());

    // Invalid section specs fail cleanly
    CHECK_THROWS(w.build(R"("manifest":{"scenes":[{"objects":[{"name":"Bad","mesh":{"obj":"b.obj"}}]}]},
        "meshes":{"b.obj":{"sweep":{"kind":"floor","section":"u","sections":[[0,"flat"],[1,"u"]],
                  "segments":[{"line":[10,0,0]}]}}})"));
    CHECK_THROWS(w.build(R"("manifest":{"scenes":[{"objects":[{"name":"Bad","mesh":{"obj":"b.obj"}}]}]},
        "meshes":{"b.obj":{"sweep":{"kind":"floor","section":{"trough":{"depth":1.5,"bias":0.9}},
                  "segments":[{"line":[10,0,0]}]}}})"));
}
