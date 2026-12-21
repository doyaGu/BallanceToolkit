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
