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
