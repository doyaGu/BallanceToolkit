#include <catch2/catch_test_macros.hpp>
#include "btk/core/machine.hpp"
#include "btk/core/project.hpp"
#include "btk/route/layout.hpp"
#include "btk/extract/elements.hpp"
#include "btk/extract/surfaces.hpp"

#include "btk/verify/physics.hpp"
#include <sstream>
#include <chrono>
#include <cstdlib>
#include <filesystem>

namespace {
namespace fs = std::filesystem;
using namespace btk;
struct Bench {
    fs::path root =
        fs::temp_directory_path() /
        ("btk-physical-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::path out = root / "out";
    Bench() { fs::create_directory(root); }
    ~Bench() {
        std::error_code ec;
        fs::remove_all(root, ec);
    }
    auto build(std::string machines) {
        core::write_text_atomic(
            root / "scene.json",
            R"({"format":"btk.scene.v1","manifest":{"scenes":[{"objects":[]}]},"machines":)" + machines + "}");
        return route::build_route_file(root / "scene.json", out);
    }
};
auto machine(std::string spec) { return core::Machine::parse(core::JsonDoc::parse(spec).root()); }
} // namespace
TEST_CASE("Machines keep body meshes, script binding and shadow channels together", "[p5]") {
    Bench b;
    auto built = b.build(R"([{"id":"Tip","at":[10,0,0],"yaw":90,"bodies":[
        {"id":"Deck","at":[2,3,0],"size":[10,1,5],"deck":true,"mass":12},
        {"id":"Base","at":[2,0,0],"size":[2,4,2],"shape":"cylinder","fixed":true}]}])");
    CHECK(built.object_count == 2);
    auto doc = core::JsonDoc::parse_file(b.out / "scripts.json");
    auto spec = yyjson_arr_get_first(yyjson_obj_get(doc.root(), "scripts"));
    CHECK(core::json_str(spec, "kind") == "machine");
    auto m = core::Machine::parse(spec);
    REQUIRE(m.bodies.size() == 2);
    CHECK(m.bodies.front().name == "Tip_Deck");
    CHECK(m.bodies.front().mass == 12);
    CHECK(m.bodies.back().fixed);
    CHECK(std::abs(m.bodies[0].center.z + 2) < 1e-8);
    auto scene = extract::load_scene(b.out, core::Nmo("unused", false), true);
    auto checks = core::JsonDoc::parse_file(b.out / "scene_checks.json");
    auto audit = extract::inspect_surfaces(scene, yyjson_obj_get(checks.root(), "surface_checks"));
    CHECK(audit.findings.empty());
    CHECK(audit.receivers == 1);
}
TEST_CASE("Reject ambiguous, nonphysical or mistyped bodies before publishing", "[p5]") {
    Bench b;
    for (std::string field :
         {R"("mass":0)", R"("fricton":0.1)", R"("deck":1)", R"("elasticity":1.2)", R"("shape":"cylinder")"})
        CHECK_THROWS(
            b.build(R"([{"id":"A","bodies":[{"id":"B","at":[0,0,0],"size":[1,2,3],)" + field + "}]}]"));
    CHECK_FALSE(fs::exists(b.out));
    CHECK_THROWS(machine(R"({"id":"Empty","bodies":[]})"));
}

namespace {
std::string rig(std::string joint) {
    return R"({"id":"Tip","yaw":90,"at":[10,0,0],"bodies":[
        {"id":"Beam","size":[6,1,2],"at":[0,0,0]},
        {"id":"Base","size":[1,1,2],"at":[0,-1,0],"fixed":true}],
        "joints":[{"id":"Axle","body":"Beam","other":"Base","pivot":[1,0,0],)" +
           joint + "}]}";
}
} // namespace
TEST_CASE("Spatial joints transform anchors, normalize axes and reject unsatisfied constraints", "[p5]") {
    auto m = machine(rig(R"("kind":"hinge","axis":[0,0,2],"limits":[-20,30])"));
    auto& j = m.joints.at(0);
    CHECK(std::abs(j.pivot.z + 1) < 1e-6);
    CHECK(std::abs(j.axis.x - 1) < 1e-6);
    CHECK(j.lower == -20);
    Bench b;
    CHECK(b.build("[" + rig(R"("kind":"slider","axis":[0,1,0])") + "]").object_count == 4);
    CHECK(b.build("[" + rig(R"("kind":"ball")") + "]").object_count == 2);
    CHECK_THROWS(machine(rig(R"("kind":"hinge","axis":[0,0,0])")));
    CHECK_THROWS(machine(rig(R"("kind":"hinge","axis":[0,1,0],"limits":[-200,0])")));
    CHECK_THROWS(machine(rig(R"("kind":"slider","axis":[0,1,0],"limits":[2,5])")));
    CHECK_THROWS(machine(rig(R"("kind":"ball","axis":[0,1,0])")));
}

TEST_CASE("Spring anchors and off-center drives follow the assembly frame", "[p5]") {
    auto src = rig(R"("kind":"ball")");
    src.pop_back();
    src += R"(,"springs":[{"id":"Cable","body":"Beam","other":"Base","offset":[2,0,0],"stiffness":25}],
        "drives":[{"id":"Thrust","kind":"force","body":"Beam","direction":[0,0,2],"magnitude":3},
                  {"id":"Tap","kind":"impulse","body":"Beam","offset":[1,0,0],"direction":[0,1,0],"magnitude":8}]})";
    auto m = machine(src);
    CHECK(std::abs(m.springs.at(0).length - std::sqrt(5.)) < 1e-6);
    CHECK(std::abs(m.drives.at(0).direction.x - 1) < 1e-6);
    CHECK(std::abs(m.drives.at(1).offset.z + 1) < 1e-6);
    for (auto [before, after] : std::vector<std::pair<std::string, std::string>>{{"[0,0,2]", "[0,0,0]"},
                                                                                 {"[2,0,0]", "[0,-1,0]"},
                                                                                 {"Thrust", "Cable"},
                                                                                 {"25", "-1"},
                                                                                 {"Beam", "missing"},
                                                                                 {"force", "motor"}}) {
        auto bad = src;
        bad.replace(bad.find(before), before.size(), after);
        CHECK_THROWS(machine(bad));
    }
}

TEST_CASE("Drive triggers distinguish the active player from a moving body", "[p5]") {
    auto parse = [](std::string trigger) {
        auto base = rig(R"("kind":"ball")");
        base.pop_back();
        return machine(
            base +
            R"(,"drives":[{"kind":"force","id":"Load","direction":[1,0,0],"magnitude":3,"body":"Beam"}],"trigger":{"at":[2,0,0],)" +
            trigger + "}}");
    };
    auto s = parse(R"("balls":["Wood","Paper"])").trigger;
    REQUIRE(s);
    CHECK(s->player());
    CHECK(s->balls.size() == 2);
    CHECK(std::abs(s->at.z + 2) < 1e-6);
    CHECK(parse(R"("body":"Beam")").trigger->body == "Tip_Beam");
    CHECK_THROWS(parse(R"("body":"Base")"));
    CHECK_THROWS(parse(R"("body":"Beam","balls":["Paper"])"));
    CHECK_THROWS(parse(R"("balls":["Wood","Wood"])"));
    CHECK_THROWS(parse(R"("radius":-1)"));
}

TEST_CASE("Reset regions are scoped and cannot race an overlapping trigger", "[p5]") {
    auto spec = rig(R"("kind":"ball")");
    spec.pop_back();
    auto passive = machine(spec + R"(,"reset":{"at":[0,0,0]}})");
    CHECK(passive.reset->name == "Tip_ResetPad");
    CHECK_FALSE(passive.trigger);
    CHECK_THROWS(machine(spec + R"(,"reset":{"body":"Ghost","at":[0,0,0]}})"));
    CHECK_THROWS(machine(spec + R"(,"trigger":{"at":[2,0,0]},"reset":{"at":[3,0,0]},
        "drives":[{"id":"Up","kind":"force","body":"Beam","direction":[0,1,0],"magnitude":2}]})"));
}

TEST_CASE("Machine presets instantiate independently and expand into portable scripts", "[p5]") {
    Bench b;
    b.build(R"([{"id":"A","preset":"seesaw","overrides":{"Deck":{"mass":12},"Hinge":{"limits":[-8,8]}}},
        {"id":"B","preset":"seesaw"},{"id":"C","preset":"pendulum"},{"id":"D","preset":"spring_lift"},
        {"id":"E","preset":"sliding_gate"}])");
    auto doc = core::JsonDoc::parse_file(b.out / "scripts.json");
    auto list = yyjson_obj_get(doc.root(), "scripts");
    REQUIRE(yyjson_arr_size(list) == 5);
    auto get = [&](int i) { return core::Machine::parse(yyjson_arr_get(list, i)); };
    CHECK(get(0).bodies[0].mass == 12);
    CHECK(get(1).bodies[0].mass == 6);
    CHECK(get(0).joints[0].upper == 8);
    CHECK(get(2).drives[0].kind == "impulse");
    CHECK(get(3).springs.size() == 1);
    CHECK(get(4).reset.has_value());
    CHECK_THROWS(b.build(R"([{"id":"A","preset":"pendulum","overrides":{"Typo":{"mass":1}}}])"));
    CHECK_THROWS(b.build(R"([{"id":"A","preset":"unknown"}])"));
}
TEST_CASE("Nested room mechanisms inherit translation, yaw and object scope", "[p5]") {
    Bench b;
    core::write_text_atomic(b.root / "scene.json",
                            R"({"format":"btk.scene.v1","manifest":{"scenes":[{"objects":[]}]},
    "machine_types":{"crate":{"bodies":[{"id":"Box","at":[1,0,0],"size":[1,1,1]}]}},
    "room_types":{"room":{"ports":{},"runs":[],"machines":[{"type":"crate","id":"Rig","at":[2,0,0]}]}},
    "rooms":[{"id":"North","type":"room","at":[0,2,4],"yaw":90},{"id":"South","type":"room","yaw":180}]})");
    route::build_route_file(b.root / "scene.json", b.out);
    auto doc = core::JsonDoc::parse_file(b.out / "scripts.json");
    auto list = yyjson_obj_get(doc.root(), "scripts");
    REQUIRE(yyjson_arr_size(list) == 2);
    auto part = core::Machine::parse(yyjson_arr_get_first(list)).bodies[0];
    CHECK(part.name == "North_Rig_Box");
    CHECK(std::abs(part.center.z - 1) < 1e-6);
    CHECK(part.center.y == 2);
}

TEST_CASE("Measure actual travel, complete cycles and signed hinge rotation from IVP matrices", "[p5]") {
    auto pose = [](int f, int id, double x, double y) {
        return std::to_string(f) + "," + std::to_string(id) + ",\"M\",1,0,0,0,0,1,0,0,0,0,1,0," +
               std::to_string(x) + "," + std::to_string(y) + ",0,1\n";
    };
    auto inspect = [](std::string rows, int last = 4, bool angular = false) {
        std::istringstream csv("frame,id,name,m0,...\n" + rows);
        return verify::measure_motion(csv, "M", 1, last, {1, 0, 0},
                                      angular ? core::Vec3d{0, 0, 1} : core::Vec3d{0, 1, 0},
                                      angular ? std::optional<core::Vec3d>({0, 0, 0}) : std::nullopt, .1, 1.8);
    };
    auto slide = inspect(pose(1, 7, 1, 0) + pose(2, 7, 1, 2) + pose(3, 7, 1.5, 2) + pose(4, 7, 1, 0));
    REQUIRE(slide);
    CHECK(slide->cycles == 1);
    CHECK(slide->drift == .5);
    CHECK(slide->drift_frame == 3);
    auto turn = inspect(pose(1, 7, 1, 0) + "2,7,\"M\",0,-1,0,0,1,0,0,0,0,0,1,0,0,-1,0,1\n", 2, true);
    REQUIRE(turn);
    CHECK(turn->minimum == -90);
    CHECK(turn->drift == 0);
    CHECK_FALSE(inspect(pose(1, 7, 1, 0) + pose(3, 7, 1, 0), 3));
    CHECK_FALSE(inspect(pose(1, 7, 1, 0) + pose(2, 8, 1, 0), 2));
    CHECK_FALSE(inspect(pose(1, 7, 1, 0) + pose(1, 7, 1, 0), 2));
}

TEST_CASE("Native physics keeps a driven slider alive across repeated resets", "[p5][ivp]") {
    const auto* cli = std::getenv("NMO_TEST_CLI");
    const auto* game = std::getenv("BALLANCE");
    if (!cli || !game || !std::getenv("NMO_TEST_PHYSICS"))
        SKIP("Requires NMO_TEST_CLI, BALLANCE and NMO_TEST_PHYSICS");

    Bench b;
    core::Nmo nmo{std::string(cli)};
    // Generate the minimum playable environment so the fixture needs no authored level or recording.
    route::BuildRouteOptions options;
    options.elements_dir = extract::cached_elements(game, nmo);
    auto road = core::JsonDoc::parse(R"({"schema_version":1,"start":{"x":0,"z":0,"heading":"+x"},
        "sectors":[[{"road":25}],[{"road":25}]]})");
    auto base = route::build_route_doc(road.root(), b.root / "base", options);
    auto manifest = core::JsonDoc::parse_file(base.manifest_path);
    auto machine_scene = core::JsonDoc::parse(R"({"format":"btk.scene.v1","machines":[
        {"id":"Lift","bodies":[{"id":"Base","at":[0,10,18],"size":[1,1,1],"fixed":true},
            {"id":"Weight","at":[2,6,18],"size":[3,0.8,1],"mass":2}],
        "joints":[{"id":"Guide","kind":"slider","body":"Weight","other":"Base",
                   "pivot":[0,6,18],"axis":[0,1,0],"limits":[-1,2]}],
        "drives":[{"id":"Push","kind":"force","body":"Weight","direction":[0,1,0],"magnitude":100}],
        "trigger":{"body":"Weight","at":[2,5,18],"radius":0.2},
        "reset":{"body":"Weight","at":[2,8,18],"radius":0.15}}]})");
    core::JsonMutDoc scene;
    auto* doc = scene.get();
    auto* root = yyjson_val_mut_copy(doc, machine_scene.root());
    yyjson_mut_doc_set_root(doc, root);
    yyjson_mut_obj_add_val(doc, root, "manifest", yyjson_val_mut_copy(doc, manifest.root()));
    auto* meshes = yyjson_mut_obj_add_obj(doc, root, "meshes");
    auto* objects = yyjson_obj_get(yyjson_arr_get_first(yyjson_obj_get(manifest.root(), "scenes")), "objects");
    size_t i, n;
    yyjson_val* object;
    yyjson_arr_foreach(objects, i, n, object) {
        auto file = core::json_str(yyjson_obj_get(object, "mesh"), "obj");
        if (!file) continue;
        std::string name(*file);
        if (yyjson_mut_obj_get(meshes, name.c_str())) continue;
        auto* mesh = yyjson_mut_obj(doc);
        yyjson_mut_obj_add_strcpy(doc, mesh, "source", ("base/" + name).c_str());
        yyjson_mut_obj_add(meshes, yyjson_mut_strcpy(doc, name.c_str()), mesh);
    }
    core::write_text_atomic(b.root / "scene.json", scene.dump());
    route::build_route_file(b.root / "scene.json", b.out);
    auto level = b.root / "level.nmo";
    core::pack_project_release(b.out, level, nmo);
    auto suite = b.root / "suite.json";
    core::write_text_atomic(suite, R"({"version":1,"cases":[{"id":"lift","frames":240,"keys":"Up@230-232","motion":[
        {"body":"Lift_Weight","first":10,"last":235,"axis":[0,1,0],"origin":[2,6,18],
         "min":-1.1,"max":2.1,"min_span":2.4,"max_drift":0.08,"max_tilt":0.1,
         "cycles":{"low":-0.6,"high":1.65,"min":8}}]}]})");
    auto report = verify::run_physics(level, suite, b.root / "results", nmo, game);
    INFO(report.json);
    REQUIRE(report.status == "passed");
}
