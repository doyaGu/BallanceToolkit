#include "btk/core/json_util.hpp"
#include "btk/core/obj.hpp"
#include "btk/core/path.hpp"
#include "btk/core/project.hpp"
#include "btk/route/layout.hpp"
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <map>
#include <stdexcept>

namespace {
auto path(std::string_view json, double tolerance = 0.025) {
  return btk::core::sample_path(btk::core::JsonDoc::parse(json).root(), 5,
                                tolerance);
}
} // namespace

TEST_CASE(
    "Interpolating splines inherit the incoming frame and hit nonuniform knots",
    "[p4]") {
  constexpr auto curve =
      R"([{"line":[10,0,2]},{"spline":[[16,1,4],[35,-4,2],[46,-4,2]]},{"line":[50,-4,2]}])";
  const auto samples = path(curve, 0.003);
  CHECK(samples.size() > path(curve, 0.3).size());
  const auto at = [&](double f) {
    const auto it = std::find_if(samples.begin(), samples.end(),
                                 [=](auto p) { return p.fwd == f; });
    REQUIRE(it != samples.end());
    return *it;
  };
  CHECK(std::abs(at(10).slope - 0.2) < 1e-10);
  CHECK(at(10).dz == 0);
  CHECK(at(16).right == 1);
  CHECK(at(35).up == 2);
  CHECK(at(46).slope == 0);
  for (std::size_t i = 1; i < samples.size(); ++i) {
    CHECK(samples[i].distance > samples[i - 1].distance);
    CHECK(samples[i].distance - samples[i - 1].distance <= 5.00001);
  }
  CHECK_THROWS(path(R"([{"spline":[[1,0,0]]}])"));
  CHECK_THROWS(path(R"([{"spline":[[1,0,0],[1,0,2]]}])"));
  CHECK_THROWS(path(R"([{"spline":[[1,0,0],[0,0,0]]}])"));
}

TEST_CASE("Continuous grades follow plan stations while UV distance follows "
          "the surface",
          "[p4]") {
  auto graded = [](std::string_view profile,
                   std::string_view segments = R"([{"line":[40,0,0]}])") {
    return btk::core::sample_path(btk::core::JsonDoc::parse(segments).root(), 2,
                                  0.01, {0.25},
                                  btk::core::JsonDoc::parse(profile).root());
  };
  auto samples = graded("[[0,0,0],[0.5,4,0.3],[1,0,0]]");
  bool found = false;
  for (std::size_t i = 1; i < samples.size(); ++i) {
    const auto &s = samples[i];
    CHECK(s.distance - samples[i - 1].distance <= 2.00001);
    if (s.u == 0.5) {
      found = true;
      CHECK(s.up == 4);
      CHECK(std::abs(s.slope - 0.3) < 1e-9);
    }
    if (s.u == 0.25)
      CHECK(std::abs(s.up - 1.25) < 1e-9);
  }
  CHECK(found);
  CHECK(samples.back().distance > 40);
  CHECK(std::abs(samples.back().slope) < 1e-10);
  auto arc =
      graded("[[0,0,0],[1,3,0]]", R"([{"arc":{"radius":15,"angle":90}}])");
  CHECK(arc.back().up == 3);
  CHECK_THROWS(graded("[[0,0,0],[1,2,0]]", R"([{"line":[5,0,1]}])"));
  CHECK_THROWS(graded("[[0,0,0],[0,3,0],[1,0,0]]"));
  CHECK_THROWS(graded("[[0,0,0],[1,1e9,0]]"));
}

TEST_CASE("MeshBuilder::smooth_normals removes helicoid diagonal jumps while keeping sharp side walls",
          "[obj][smooth]") {
  btk::core::MeshBuilder mesh;
  // Twisted helicoid quad (inner arc drops steeply, outer arc drops gently)
  const btk::core::Vec3d p0{0.0, 0.0, 0.0};
  const btk::core::Vec3d p1{0.0, 0.0, 4.0};
  const btk::core::Vec3d p2{6.0, -1.0, 4.0};
  const btk::core::Vec3d p3{2.0, -1.0, 0.0};
  mesh.add_quad("Floor_Top_Flat", {0.0, 1.0, 0.0},
                {p0, {0, 0}, {}}, {p1, {1, 0}, {}},
                {p2, {1, 1}, {}}, {p3, {0, 1}, {}});
  // Attached 90-degree vertical side wall sharing p0 and p3
  const btk::core::Vec3d b0{0.0, -2.0, 0.0};
  const btk::core::Vec3d b3{2.0, -3.0, 0.0};
  mesh.add_quad("Floor_Side", {0.0, 0.0, -1.0},
                {p0, {0, 0}, {}}, {p3, {1, 0}, {}},
                {b3, {1, 1}, {}}, {b0, {0, 1}, {}});

  const auto flat_tris = btk::core::read_obj_text(mesh.to_obj_text());
  REQUIRE(flat_tris.size() == 4);
  // Flat triangles across the twisted quad diagonal have distinct normals
  CHECK(btk::core::v_dist(flat_tris[0].normals->at(0), flat_tris[1].normals->at(0)) > 0.05);

  const auto smoothed = mesh.smooth_normals();
  CHECK(smoothed.vertex_count() < mesh.vertex_count());
  const auto smooth_tris = btk::core::read_obj_text(smoothed.to_obj_text());
  REQUIRE(smooth_tris.size() == 4);
  // Shared diagonal corners (p0 and p2) now have identical smooth normals
  CHECK(btk::core::v_dist(smooth_tris[0].normals->at(0), smooth_tris[1].normals->at(0)) < 1e-5);
  CHECK(btk::core::v_dist(smooth_tris[0].normals->at(2), smooth_tris[1].normals->at(1)) < 1e-5);
  // Side wall triangles remain crisp and orthogonal to the top surface
  for (std::size_t ti = 2; ti < 4; ++ti) {
    for (int ci = 0; ci < 3; ++ci) {
      const auto& sn = smooth_tris[ti].normals->at(static_cast<std::size_t>(ci));
      CHECK(std::abs(sn.y) < 1e-5);
      CHECK(std::abs(btk::core::v_len(sn) - 1.0) < 1e-4);
    }
  }
}

TEST_CASE("Floor sweep smooth option eliminates sloped U-turn diagonal normal jumps",
          "[sweep][smooth]") {
  namespace fs = std::filesystem;
  const fs::path root =
      fs::temp_directory_path() /
      ("btk-smooth-sweep-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  fs::create_directories(root);
  struct Guard {
    fs::path p;
    ~Guard() {
      std::error_code ec;
      fs::remove_all(p, ec);
    }
  } guard{root};

  auto build_arc = [&](std::string_view extra_field, std::string_view tag) {
    const fs::path dir = root / std::string(tag);
    fs::create_directories(dir);
    std::string scene = R"({
      "format":"btk.scene.v1",
      "meshes":{"arc.obj":{"sweep":{
        "kind":"floor","paving":"stone","width":4.8,"depth":1.5,"step":1.0,
        "segments":[{"arc":{"radius":5.5,"angle":180}}],
        "elevation":[[0,0,0],[1,-9,0]])";
    if (!extra_field.empty()) {
      scene += ",";
      scene += extra_field;
    }
    scene += R"(}}},
      "manifest":{"scenes":[{"name":"Level","objects":[
        {"name":"Arc","mesh":{"obj":"arc.obj"}}
      ]}]}
    })";
    btk::core::write_text_atomic(dir / "scene.json", scene);
    btk::route::BuildRouteOptions opts;
    opts.incremental = false;
    btk::route::build_route_file(dir / "scene.json", dir / "out", opts);
    return btk::core::read_obj(dir / "out" / "arc.obj");
  };

  auto max_top_normal_spread = [](const std::vector<btk::core::Triangle>& tris) {
    using PosKey = std::array<long long, 3>;
    auto key_of = [](const btk::core::Vec3d& p) -> PosKey {
      return {static_cast<long long>(std::llround(p.x * 1e4)),
              static_cast<long long>(std::llround(p.y * 1e4)),
              static_cast<long long>(std::llround(p.z * 1e4))};
    };
    std::map<PosKey, std::vector<btk::core::Vec3d>> normals_by_pos;
    for (const auto& tri : tris) {
      if (tri.material != "Floor_Top_Flat" || !tri.normals) continue;
      for (int c = 0; c < 3; ++c) {
        normals_by_pos[key_of(tri.points[static_cast<std::size_t>(c)])]
            .push_back(tri.normals->at(static_cast<std::size_t>(c)));
      }
    }
    double worst = 0.0;
    for (const auto& [_, ns] : normals_by_pos) {
      for (std::size_t i = 0; i < ns.size(); ++i) {
        for (std::size_t j = i + 1; j < ns.size(); ++j) {
          worst = std::max(worst, btk::core::v_dist(ns[i], ns[j]));
        }
      }
    }
    return worst;
  };

  const auto flat_tris = build_arc("", "flat");
  const auto smooth_tris = build_arc(R"("smooth":true)", "smooth");
  REQUIRE(flat_tris.size() == smooth_tris.size());
  CHECK(max_top_normal_spread(flat_tris) > 0.10);
  CHECK(max_top_normal_spread(smooth_tris) < 1e-5);

  // Side walls stay sharp (near-horizontal) even when smooth is enabled
  bool checked_side = false;
  for (const auto& tri : smooth_tris) {
    if (tri.material != "Floor_Side" || !tri.normals) continue;
    const auto fn = btk::core::obj_unit(
        btk::core::v_cross(btk::core::v_sub(tri.points[1], tri.points[0]),
                           btk::core::v_sub(tri.points[2], tri.points[0])));
    if (std::abs(fn.y) < 0.05) {
      checked_side = true;
      for (int c = 0; c < 3; ++c) {
        CHECK(std::abs(tri.normals->at(static_cast<std::size_t>(c)).y) < 0.05);
      }
    }
  }
  CHECK(checked_side);

  // Also test merged line + 180-deg arc + line with global elevation (where elevation cuts create sliver quads)
  auto build_uturn = [&](std::string_view tag) {
    const fs::path dir = root / std::string(tag);
    fs::create_directories(dir);
    std::string scene = R"({
      "format":"btk.scene.v1",
      "meshes":{"uturn.obj":{"sweep":{
        "kind":"floor","paving":"stone","width":4.8,"depth":1.5,"step":0.8,"smooth":true,
        "segments":[
          {"line":[26,0,0]},
          {"arc":{"radius":5.5,"angle":-180}},
          {"line":[24,-11,0]}
        ],
        "elevation":[[0,0,0],[1,-9,0]]}}},
      "manifest":{"scenes":[{"name":"Level","objects":[
        {"name":"UTurn","mesh":{"obj":"uturn.obj"}}
      ]}]}
    })";
    btk::core::write_text_atomic(dir / "scene.json", scene);
    btk::route::BuildRouteOptions opts;
    opts.incremental = false;
    btk::route::build_route_file(dir / "scene.json", dir / "out", opts);
    return btk::core::read_obj(dir / "out" / "uturn.obj");
  };
  const auto uturn_tris = build_uturn("uturn_smooth");
  CHECK(max_top_normal_spread(uturn_tris) < 1e-5);
  // Inner arc edge normals must vary monotonically (no sawtooth reversals across sliver quads)
  std::map<double, btk::core::Vec3d> inner_normals;
  for (const auto& tri : uturn_tris) {
    if (tri.material != "Floor_Top_Flat" || !tri.normals) continue;
    for (int c = 0; c < 3; ++c) {
      const auto& p = tri.points[static_cast<std::size_t>(c)];
      if (p.x <= 26.05) continue;
      const double r = std::hypot(p.x - 26.0, p.z - 5.5);
      if (r < 4.0) {
        const double ang = std::atan2(p.z - 5.5, p.x - 26.0);
        inner_normals[ang] = tri.normals->at(static_cast<std::size_t>(c));
      }
    }
  }
  REQUIRE(inner_normals.size() >= 20);
  int ny_reversals = 0;
  std::vector<btk::core::Vec3d> ordered_ns;
  for (const auto& [_, n] : inner_normals) ordered_ns.push_back(n);
  for (std::size_t i = 2; i < ordered_ns.size(); ++i) {
    const double d0 = ordered_ns[i - 1].y - ordered_ns[i - 2].y;
    const double d1 = ordered_ns[i].y - ordered_ns[i - 1].y;
    if (d0 * d1 < -1e-6) ++ny_reversals;
  }
  CHECK(ny_reversals == 0);

  // Non-boolean smooth must be rejected
  CHECK_THROWS(build_arc(R"("smooth":1)", "bad"));
}
