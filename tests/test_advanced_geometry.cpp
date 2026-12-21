#include "btk/core/json_util.hpp"
#include "btk/core/path.hpp"
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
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
