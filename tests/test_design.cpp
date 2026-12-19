#include <catch2/catch_test_macros.hpp>
#include "btk/verify/traces.hpp"
using namespace btk::verify;

TEST_CASE("Layered revisits retain entry context without bridging trace gaps", "[design]") {
    std::vector<TraceRow> rows;
    auto add = [&](int x, int y) {
        TraceRow r;
        r.frame = int(rows.size());
        r.pos = {double(x), double(y), 1};
        r.object_name = y ? "Paper" : "Wood";
        rows.push_back(r);
    };
    for (int x = 1; x < 35; ++x)
        add(x, 0);
    for (int x = 35; x > 0; --x)
        add(x, 0);
    for (int x = 1; x < 35; ++x)
        add(x, 9);
    PacingOptions opts;
    opts.areas.push_back({"Hall", {0, -2, 0}, {9, 2, 8}, "hub"});
    opts.events = {{30, "Switch"}};
    auto result = btk::core::JsonDoc::parse(analyze_space(rows, opts));
    CHECK(btk::core::json_int(result.root(), "reverse_visits").value() >= 1);
    CHECK(btk::core::json_int(result.root(), "stacked").value() >= 1);
    auto visits = yyjson_obj_get(yyjson_arr_get(yyjson_obj_get(result.root(), "areas"), 0), "visits");
    REQUIRE(yyjson_arr_size(visits) == 2);
    CHECK(btk::core::json_str(yyjson_arr_get(visits, 1), "since").value() == "Switch");
    for (size_t i = 34; i < rows.size(); ++i)
        rows[i].frame += int(i);
    result = btk::core::JsonDoc::parse(analyze_space(rows, opts));
    CHECK(yyjson_arr_size(yyjson_obj_get(result.root(), "returns")) == 0);
}
