#include "btk/kit/sculpt.hpp"
#include <catch2/catch_test_macros.hpp>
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
