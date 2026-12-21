#include <catch2/catch_test_macros.hpp>
#include "btk/core/machine.hpp"
#include "btk/core/project.hpp"
#include "btk/route/layout.hpp"
#include "btk/extract/surfaces.hpp"

#include <chrono>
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
