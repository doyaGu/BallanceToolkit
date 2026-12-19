#include <catch2/catch_test_macros.hpp>
#include "btk/verify/native_evidence.hpp"
#include "btk/verify/playback.hpp"
#include "btk/core/project.hpp"
#include <chrono>
namespace {
namespace fs = std::filesystem;
using btk::core::write_text_atomic;
struct Cold {
    fs::path root =
        fs::temp_directory_path() /
        ("btk-cold-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    std::string hash = std::string(64, 'a');
    ~Cold() {
        std::error_code ec;
        fs::remove_all(root, ec);
    }
    void run(int i, std::string mode = "keys", int shift = 0) {
        auto dir = root / std::to_string(i);
        fs::create_directories(dir);
        write_text_atomic(
            dir / "movie.json",
            R"({"format":"btk.tas.v1","first":1,"last":2,"inputs":[],"frame_ms":16.667,"map_sha256":")" +
                hash + R"("})");
        auto tape = btk::verify::prepare_playback(dir / "movie.json", hash);
        write_text_atomic(
            dir / "playback.json",
            R"({"platform":"Ballanced + BML+","level_number":2,"render_schedule":"normal","inputs_match":true,"rendered":2,"observed":2,"last":2,"playback":")" +
                mode + R"(","map_sha256":")" + hash + R"(","base_sha256":")" + hash +
                R"(","player_sha256":")" + hash + R"(","loader_sha256":")" + hash +
                R"(","probe_sha256":")" + hash + R"(","tape_sha256":")" +
                btk::core::sha256_text(tape.tape) + R"("})");
        write_text_atomic(dir / "replay.log", std::to_string(i) + " [ToolkitProbe] replay-end 2 2 2\n");
        std::string csv = "frame,id,name,m0,m1,m2,m3,m4,m5,m6,m7,m8,m9,m10,m11,m12,m13,m14,m15\n";
        for (int f : {1, 2})
            for (std::string name : {"Ball_Wood", "Deck"})
                csv += std::to_string(f) + "," + std::to_string(i) + ",\"" + name +
                       "\",1,0,0,0,0,1,0,0,0,0,1,0," +
                       std::to_string(name == "Deck" && f == 2 ? shift : 0) + ",2,0,1\n";
        write_text_atomic(dir / "motion.csv", csv);
    }
};
} // namespace
TEST_CASE("Cold launches compare sampled bodies by name and reject assisted or copied runs",
          "[native-evidence]") {
    Cold c;
    for (int i = 1; i <= 10; ++i)
        c.run(i);
    auto check = [&] { return btk::verify::verify_stability(c.root); };
    REQUIRE(check().status == "passed");
    c.run(4, "keys", 1);
    auto diff = check();
    CHECK(diff.status == "failed");
    CHECK(diff.json.find("Deck m12") != std::string::npos);
    c.run(4, "assisted");
    CHECK(check().status == "failed");
    c.run(4);
    fs::copy_file(c.root / "1/replay.log", c.root / "4/replay.log", fs::copy_options::overwrite_existing);
    CHECK(check().status == "failed");
}

TEST_CASE("Receiver checks require the top face, channel and matching screenshot", "[native-evidence]") {
    Cold c;
    c.run(1);
    auto dir = c.root / "1";
    std::string manifest = R"({"map_sha256":")" + c.hash + R"(","frames":[)";
    std::string matrix = "[1,0,0,0,0,1,0,0,0,0,1,0,0,2,0,1]";
    std::string log;
    for (auto tick : {"1", "2"}) {
        auto png = dir / ("frame-" + std::string(tick) + ".png");
        write_text_atomic(png, "image");
        if (tick == std::string("2")) manifest += ",";
        manifest += std::string(R"({"frame":)") + tick + R"(,"sha256":")" + btk::core::sha256_file(png) +
                    R"(","view":[1,0,0,0,0,1,0,0,0,0,1,0,0,-6,0,1],"material":"Ball_Wood","ball":)" +
                    matrix + R"(,"bodies":{"Deck":)" + matrix + "}}";
        log += std::string("[ToolkitProbe] receiver ") + tick +
               " Floor TT_SimpleShadow Material\n[ToolkitProbe] receivers " + tick + " 1\n";
    }
    std::string end = "[ToolkitProbe] replay-end 2 2 2\n";
    write_text_atomic(dir / "frames.json", manifest + "]}");
    write_text_atomic(dir / "replay.log", log + end);
    btk::extract::SceneObject floor;
    floor.name = "Floor";
    floor.groups = {"Phys_Floors", "Shadow"};
    floor.packed.positions = {-4, 0, -4, 0, 0, 4, 4, 0, -4};
    std::vector scene{floor};
    auto check = [&](yyjson_val* names = nullptr) {
        return btk::verify::verify_receivers(scene, c.hash, dir, names);
    };
    REQUIRE(check().status == "passed");
    auto branches = btk::core::JsonDoc::parse(R"({"covered":["Floor"],"missing":["Floor","Exit"]})");
    auto partial = check(branches.root());
    CHECK(partial.status == "review");
    auto doc = btk::core::JsonDoc::parse(partial.json);
    CHECK(yyjson_arr_size(yyjson_obj_get(doc.root(), "unverified_branches")) == 1);
    SECTION("missing channel despite membership") {
        write_text_atomic(dir / "replay.log",
                          "[ToolkitProbe] receivers 1 1\n[ToolkitProbe] receivers 2 1\n" + end);
        CHECK(check().status == "failed");
    }
    SECTION("changed image") {
        write_text_atomic(dir / "frame-2.png", "other");
        CHECK(check().json.find("image_mismatch") != std::string::npos);
    }
    SECTION("decoration over a valid receiver") {
        auto decal = floor;
        decal.name = "Mark";
        decal.groups.clear();
        for (int i : {1, 4, 7})
            decal.packed.positions[i] = .02f;
        scene.push_back(decal);
        CHECK(check().status == "review");
        CHECK(check().json.find("\"overlay\"") != std::string::npos);
    }
    SECTION("raised moving gates obscure the receiver along the camera ray") {
        auto gate = floor;
        gate.name = "Deck";
        gate.groups.clear();
        gate.bind[13] = -2;
        scene.push_back(gate);
        CHECK(check().json.find("sightline_blocker") != std::string::npos);
        scene[1].visible = false;
        CHECK(check().json.find("sightline_blocker") == std::string::npos);
    }
    SECTION("contact over a visible edge outside the centre ray") {
        scene[0].packed.positions = {.5f, 0, -1, .5f, 0, 1, 4, 0, -1};
        auto hit = check();
        CHECK(hit.status == "passed");
        CHECK(hit.json.find("edge_contact") != std::string::npos);
    }
    SECTION("hidden physics") {
        scene[0].visible = false;
        CHECK(check().json.find("no_visible_support") != std::string::npos);
    }
    SECTION("rail") {
        scene[0].groups = {"Phys_FloorRails"};
        CHECK(check().json.find("\"rail\"") != std::string::npos);
    }
    SECTION("air and finish") {
        scene.clear();
        CHECK(check().json.find("airborne") != std::string::npos);
        floor.groups = {"PE_Levelende"};
        floor.packed = {};
        scene.push_back(floor);
        CHECK(check().json.find("\"finish\"") != std::string::npos);
    }
    SECTION("moving mesh uses the render transform") {
        scene[0].name = "Deck";
        scene[0].bind[13] = 2;
        write_text_atomic(
            dir / "replay.log",
            "[ToolkitProbe] receiver 1 Deck TT_SimpleShadow Material\n[ToolkitProbe] receivers 1 "
            "1\n[ToolkitProbe] receiver 2 Deck TT_SimpleShadow Material\n[ToolkitProbe] receivers 2 1\n" +
                end);
        CHECK(check().status == "passed");
        scene[0].bind[13] = 6;
        CHECK(check().json.find("airborne") != std::string::npos);
    }
}

TEST_CASE("Native branch witnesses expand logical passages into directed grounded port contacts",
          "[native-evidence]") {
    auto checks = btk::core::JsonDoc::parse(
        R"({"journey":{"progression":{"edges":[{"id":"go","from":"a","to":"b"},{"id":"join","from":"b","to":"c"}]}},"surface_checks":{"ports":{"a":{"at":[0,0,0]},"b":{"at":[6,0,0]},"c":{"at":[12,0,0]}}}})");
    auto plan = btk::core::JsonDoc::parse(R"({"route":["go","join"],"cross":["Road","Dock"]})");
    auto run = [](int a, int b, int c) {
        std::string s =
            R"({"mode":"keys","inputs_match":true,"map_sha256":"map","tape_sha256":"tape","logical":3,"rendered":3,"captured":3,"frames":[)";
        int f = 0;
        for (int x : {a, b, c}) {
            if (f) s += ",";
            ++f;
            s += R"({"frame":)" + std::to_string(f) + R"(,"kind":"receiver","surface":")" +
                 (f == 3 ? "Dock" : "Road") + R"(","ball":"Ball_Wood","position":[)" + std::to_string(x) +
                 ",2,0]}";
        }
        return s + "]}";
    };
    auto verify = [&](std::vector<std::string> rows) {
        return btk::verify::branch_coverage(checks.root(), plan.root(), rows);
    };
    CHECK(verify({run(0, 6, 12)}).status == "passed");
    CHECK(verify({run(12, 6, 0)}).status == "review");
    CHECK(verify({run(0, 3, 12)}).status == "review");
    CHECK(verify({run(0, 6, 7), run(6, 7, 12)}).status == "review");
    auto altered = run(0, 6, 12);
    altered.replace(altered.find("keys"), 4, "assisted");
    CHECK_THROWS(verify({altered}));
}
