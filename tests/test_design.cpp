#include <catch2/catch_test_macros.hpp>
#include "btk/verify/traces.hpp"
#include "btk/core/project.hpp"
#include <chrono>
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

TEST_CASE("Rhythm separates coasting, gaps, transforms and key motifs", "[design]") {
    std::vector<TraceRow> rows;
    for (int i = 0; i < 41; ++i) {
        TraceRow r;
        r.frame = i;
        r.pos = {double(i), 0, 0};
        r.object_name = "Ball_Wood";
        r.keys = i > 20 ? "" : i % 2 ? "U" : "L";
        rows.push_back(r);
    }
    PacingOptions opts;
    opts.frame_ms = 100;
    opts.minimum_seconds = 1;
    opts.events = {{5, "Checkpoint reached"}, {18, "Ball Off"}};
    auto doc = btk::core::JsonDoc::parse(analyze_tempo(rows, opts));
    CHECK(btk::core::json_num(doc.root(), "longest_straight_s").value() == 4);
    CHECK(btk::core::json_num(doc.root(), "no_input_s").value() == 2);
    CHECK(yyjson_is_null(yyjson_obj_get(doc.root(), "annotated_decisions_per_min")));
    auto events = yyjson_obj_get(doc.root(), "markers");
    auto has = [&](std::string key) {
        size_t i, n;
        yyjson_val* value;
        yyjson_arr_foreach(events, i, n,
                           value) if (btk::core::json_str(value, "kind").value() == key) return true;
        return false;
    };
    CHECK(has("repeat"));
    CHECK(has("lost_progress"));
    CHECK(has("no_input"));
    for (size_t i = 21; i < rows.size(); ++i) {
        rows[i].frame++;
        rows[i].object_name = "Ball_Paper";
        rows[i].has_input = false;
    }
    CHECK(nearby_change(rows[20], rows[21]));
    doc = btk::core::JsonDoc::parse(analyze_tempo(rows, opts));
    events = yyjson_obj_get(doc.root(), "markers");
    CHECK(has("transform"));
    CHECK(yyjson_is_null(yyjson_obj_get(doc.root(), "no_input_s")));
    CHECK(btk::core::json_num(doc.root(), "longest_straight_s").value() == 2);
    rows[21].frame = 169;
    rows[21].pos.x = 23;
    CHECK_FALSE(nearby_change(rows[20], rows[21], opts));
    opts.events = {{18, "Trafo"}, {168, "BallNav activate"}};
    CHECK(nearby_change(rows[20], rows[21], opts));
    opts.events.emplace_back(32, "Ball Off");
    CHECK_FALSE(nearby_change(rows[20], rows[21], opts));
    rows[21].pos.x = 40;
    CHECK_FALSE(nearby_change(rows[20], rows[21]));
}

TEST_CASE("Solution orders compare matching runs and collapse equivalent choices", "[design]") {
    namespace fs = std::filesystem;
    auto root =
        fs::temp_directory_path() /
        ("btk-order-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directories(root);
    PacingOptions opts;
    opts.beats = root / "beats.json";
    btk::core::write_text_atomic(*opts.beats,
                                 R"([{"signal":"A","kind":"decision"},{"signal":"B","kind":"decision"}])");
    auto run = [&](std::string name, std::string events, std::string hash) {
        auto path = root / name;
        opts.solutions.push_back(path);
        fs::create_directories(path);
        btk::core::write_text_atomic(
            path / "steer.csv", "frame,x,y,z,speed,ball\n1,0,0,0,0,Wood\n2,1,0,0,0,Wood\n3,2,0,0,0,Wood\n");
        btk::core::write_text_atomic(path / "result.json", R"({"map_sha256":")" + hash +
                                                               R"(","finish":3,"falls":[],"signals":[)" +
                                                               events + R"(,[3,"Level_Finish"]]})");
    };
    run("one", R"([1,"A"],[2,"B"])", "hash");
    run("two", R"([1,"A"],[1,"A"],[2,"B"])", "hash");
    run("three", R"([1,"B"],[2,"A"])", "hash");
    auto rows = read_trace_csv(root / "one/steer.csv");
    auto result = btk::core::JsonDoc::parse(analyze_tempo(rows, opts));
    CHECK(yyjson_arr_size(yyjson_obj_get(result.root(), "observed_orders")) == 2);
    run("wrong", R"([1,"A"])", "wrong");
    CHECK_THROWS(analyze_tempo(rows, opts));
    fs::remove_all(root);
}
