#include <catch2/catch_test_macros.hpp>
#include "btk/view/visual.hpp"
#include "btk/core/project.hpp"
#include <chrono>
#include <fstream>
#include "btk/view/client.hpp"
#include "btk/verify/playback.hpp"
using namespace btk::view;
TEST_CASE("Client evidence requires matched frames, matrices and successful readback", "[client]") {
    CHECK_THROWS(client_samples("5,5", {}));
    CHECK_THROWS(client_samples("0", {}));
    CHECK_THROWS(client_samples("1", {"Foo\""}));
    auto sample = client_samples("30,60", {"Bridge"});
    std::string tag = "[ToolkitProbe] visual 30 ";
    std::string mat = " 1 0 0 0 0 1 0 0 0 0 1 0 2 3 4 1\n";
    auto data = tag + "ball Ball_Stone" + mat + tag + "view" + mat + tag + "projection" + mat;
    auto ok = tag + "capture 0 640 480\n";
    CHECK(read_client_frames(sample, data + ok).empty());
    data += tag + "body 0" + mat;
    CHECK(read_client_frames(sample, data + tag + "capture -1 640 480\n").empty());
    CHECK(read_client_frames(sample, data + ok + ok).empty());
    auto rows = read_client_frames(sample, data + ok);
    REQUIRE(rows.size() == 1);
    CHECK(rows.front().bodies.at("Bridge")[14] == 4);
}

TEST_CASE("Small local visual regressions survive a global tolerance", "[client]") {
    Canvas a(100, 100, {0, 0, 0, 255}), b = a;
    b.pixels()[0] = 200;
    CHECK(changed_fraction(a, b, {"whole", 0, 0, 100, 100, .01}) < .01);
    CHECK(changed_fraction(a, b, {"tiny", 0, 0, 1, 1, .01}) == 1.);
    CHECK_THROWS(changed_fraction(a, b, {"bad", 90, 90, 15, 15, .5}));
}

TEST_CASE("Capture comparison fails a missing player patch and rejects stale pixels", "[client]") {
    namespace fs = std::filesystem;
    auto root =
        fs::temp_directory_path() /
        ("btk-visual-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    auto ref = root / "ref", current = root / "current";
    // Release the file before atomic replacement or directory cleanup on Windows.
    auto read = [](const fs::path& path) {
        std::ifstream input(path, std::ios::binary);
        REQUIRE(input.is_open());
        return std::string(std::istreambuf_iterator<char>(input), {});
    };
    auto write = [&](fs::path dir, bool absent) {
        fs::create_directories(dir);
        Canvas image(200, 200, {20, 20, 20, 255});
        image.pixels()[0] = 200;
        if (!absent)
            for (int y = 90; y < 110; ++y)
                for (int x = 90; x < 110; ++x)
                    image.pixels()[4 * (200 * y + x)] = 220;
        image.write_png(dir / "frame-1.png");
        std::string identity = "[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1]";
        btk::core::write_text_atomic(
            dir / "frames.json",
            R"({"map_sha256":"level","missing":[],"frames":[{"frame":1,"material":"Ball_Wood","bodies":{},"view":)" +
                identity + R"(,"ball":)" + identity +
                R"(,"projection":[0.05,0,0,0,0,0.05,0,0,0,0,1,0,0,0,0,1],"sha256":")" +
                btk::core::sha256_file(dir / "frame-1.png") + R"("}]})");
    };
    write(ref, false);
    write(current, false);
    CHECK(compare_captures(ref, current).status == "passed");
    write(current, true);
    { // Require aligned darkening and explicit suppression for native controls.
        using btk::core::write_text_atomic;
        for (auto dir : {ref, current}) {
            write_text_atomic(dir / "movie.json", "{}");
            write_text_atomic(dir / "playback.json",
                R"({"platform":"Ballanced + BML+","playback":"keys","render_schedule":"normal","level_number":2,)"
                R"("inputs_match":true,"observed":1,"last":1,"rendered":1,"captured_frames":1,)"
                R"("map_sha256":"level","player_sha256":"p","loader_sha256":"l","base_sha256":"b",)"
                R"("tape_sha256":"t","shadow_control":")" + std::string(dir == ref ? "disabled" : "normal") + R"("})");
        }
        const auto check = [&](const std::vector<btk::extract::SceneObject>* mesh = nullptr) {
            return shadow_pixels(current, ref, R"({"map_sha256":"level","logical":1,"rendered":1,
                "frames":[{"frame":1,"kind":"receiver","receiver":"Floor","receiver_y":0}]})", mesh);
        };
        CHECK_THROWS(check());
        write_text_atomic(ref / "replay.log", "[ToolkitProbe] shadow-off 1 Floor\n");
        CHECK(check().status == "passed");
        auto watch = [&](fs::path dir, std::string shift) {
            auto record = read(dir / "frames.json");
            record.replace(record.find("{}"), 2, R"({"Gate":[1,0,0,0,0,1,0,0,0,0,1,0,)" + shift + ",0,0,1]}");
            write_text_atomic(dir / "frames.json", record);
        };
        btk::extract::SceneObject gate;
        gate.name = "Gate";
        gate.packed.positions = {-1,0,0,1,0,0,0,0,1};
        std::vector scene{gate};
        watch(ref, "0");
        watch(current, "0.0005");
        CHECK(check().status == "review");
        CHECK(check(&scene).status == "passed");
        write(current, true);
        watch(current, "0.01");
        CHECK(check(&scene).status == "review");
        write(ref, false);
        write(current, false);
        CHECK(check().status == "failed");
        write(current, true);
        write_text_atomic(ref / "replay.log", "[ToolkitProbe] shadow-off 1 Other\n");
        CHECK(check().status == "review");
        write_text_atomic(current / "movie.json", "changed");
        CHECK_THROWS(check());
    }
    auto page = root / "comparison.html";
    auto regions = root / "regions.json";
    btk::core::write_text_atomic(regions, R"([{"frame":1,"name":"</script>","rect":[0,0,20,20],"limit":0.2}])");
    CHECK_THROWS(compare_captures(ref, current, regions, {}, page));
    CHECK(compare_captures(ref, current, regions, root / "diff", page).status == "failed");
    const auto html = read(page);
    CHECK(html.find("data:image/png;base64,iVBOR") != std::string::npos);
    CHECK(html.find(R"(\u003c/script>)") != std::string::npos);
    CHECK_THROWS(compare_captures(ref, current, regions, root / "diff", page));
    auto editor = root / "editor.html";
    std::string movie = R"({"map_sha256":"level","first":1,"last":2,"inputs":[]})";
    CHECK_THROWS(write_tas_editor(current, editor, "{}"));
    write_tas_editor(current, editor, movie);
    CHECK(fs::file_size(editor) > 1000);
    CHECK_THROWS(write_tas_editor(current, editor, movie));
    btk::core::write_text_atomic(current / "frame-1.png", "invalid");
    CHECK_THROWS(write_tas_editor(current, root / "stale.html", movie));
    CHECK_THROWS(compare_captures(ref, current));
    fs::remove_all(root);
}

TEST_CASE("TAS replays only arrow ticks, checks native finish and detects prefix drift", "[client]") {
    namespace fs = std::filesystem;
    using namespace btk::verify;
    using btk::core::write_text_atomic;
    auto dir = fs::temp_directory_path() /
        ("btk-play-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directories(dir);
    write_text_atomic(dir / "result.json",
        R"({"map_sha256":"level","finish":12,"falls":[],"signals":[[10,"BallNav activate"],[11,"Checkpoint reached"],[12,"Level_Finish"]]})");
    std::string rows = "frame,x,y,z,keymask,ball\n10,0,2,0,0,Ball_Wood\n";
    std::string end = "12,2,2,0,0,Ball_Wood\n";
    write_text_atomic(dir / "steer.csv", rows + end);
    CHECK_THROWS(prepare_playback(dir, "level", false));
    write_text_atomic(dir / "steer.csv", rows + "11,1,2,0,oops,Ball_Wood\n" + end);
    CHECK_THROWS(prepare_playback(dir, "level", false));
    write_text_atomic(dir / "steer.csv", rows + "11,1,2,0,5,Ball_Wood\n" + end);
    CHECK_THROWS(prepare_playback(dir, "stale", false));
    auto tape = prepare_playback(dir, "level");
    REQUIRE(tape.tape.size() == 9 + 3);
    CHECK(tape.tape[10] == 5);
    std::string done = "[ToolkitProbe] replay-end 12 3 3\n";
    std::string events = "On Message PreCheckpoint\n" + done;
    std::string poses="frame,id,name,m0,\n";
    for (int k = 0; k < 3; ++k)
        poses += std::to_string(k+10) + ",1,\"Ball_Wood\",1,0,0,0,0,1,0,0,0,0,1,0," +
                 std::to_string(k) + ",2,0,1\n";
    auto csv = dir/"motion.csv";
    write_text_atomic(csv,poses);
    auto keys=tape.tape.substr(9);
    auto check=[&](std::string log){return check_playback(tape,log,keys,csv).complete;};
    CHECK_FALSE(check(events));
    CHECK_FALSE(check(done + "On Message LevelFinish\n"));
    events+="On Message LevelFinish\n";
    CHECK(check(events));
    CHECK_FALSE(check(events+done));
    CHECK_FALSE(check(events+"On Message BallOff\n"));
    CHECK_FALSE(check_playback(tape,events,"bad",csv).complete);
    auto path=dir/"movie.json";
    write_text_atomic(path,input_movie(tape,keys));
    CHECK(prepare_playback(path,"level").tape==tape.tape);
    write_text_atomic(dir/"playback.json",R"({"map_sha256":"level","playback":"keys"})");
    CHECK(recording_targets(tape,dir).size() == 24);
    write_text_atomic(dir/"guide.json",R"({"format":"btk.tas.targets.v1","map_sha256":"level","first":10,"xz":[[0,0],[1,0],[2,0]]})");
    CHECK(recording_targets(tape,dir/"guide.json") == recording_targets(tape,dir));
    write_text_atomic(dir/"guide.json",R"({"format":"btk.tas.targets.v1","map_sha256":"level","first":10,"xz":[[0,0],[1,0]]})");
    CHECK_THROWS(recording_targets(tape,dir/"guide.json"));
    write_text_atomic(csv,poses.substr(0,poses.find("12,1,")));
    CHECK_THROWS(recording_targets(tape,dir));
    write_text_atomic(csv,poses);
    auto sparse = tape;
    sparse.sparse = true;
    sparse.samples = {10, 12};
    write_text_atomic(path, input_movie(sparse, keys));
    CHECK(prepare_playback(path, "level").samples == sparse.samples);
    CHECK(prepare_playback(path, "level", 11).samples == std::vector<int>{10});
    write_text_atomic(path, input_movie(sparse, keys.substr(0, 2)));
    CHECK(prepare_playback(path, "level").samples == std::vector<int>{10});
    sparse.samples = {11, 10};
    write_text_atomic(path, input_movie(sparse, keys));
    CHECK_THROWS(prepare_playback(path, "level"));
    write_text_atomic(path, input_movie(tape, keys));
    auto branch=prepare_playback(path,"level",11,{"11-11:8"});
    CHECK(branch.edited==11);
    CHECK(branch.tape.back()==8);
    auto extended = prepare_playback(path, "level", 16, {"15-16:4"});
    CHECK(extended.edited == 13);
    CHECK(extended.tape.substr(9) == keys + std::string("\0\0\4\4", 4));
    CHECK(prepare_playback(path, "level", 16, {"11-13:4"}).edited == 11);
    CHECK_THROWS(prepare_playback(dir, "level", 16));
    CHECK_THROWS(prepare_playback(path, "level", 2000001));
    CHECK_THROWS(prepare_playback(path,"level",11,{"11-12:8"}));
    CHECK_THROWS(prepare_playback(path,"level",11,{"11-11:16"}));
    CHECK_THROWS(prepare_playback(path,"level",11,{"10-11:1"}));
    write_text_atomic(dir/"other.csv",poses.substr(0,poses.find("12,1,")));
    CHECK(compare_motion(csv,dir/"other.csv",10,11)==0);
    CHECK(compare_motion(csv,dir/"other.csv",10,12)==12);
    CHECK(prepare_playback({},"level",0,{},120).recording);
    fs::remove_all(dir);
}

TEST_CASE("Native model attribution excludes occluded surfaces and identifies a missing patch", "[client]") {
    ClientFrame camera;
    camera.view=camera.projection=camera.ball=btk::core::kIdentityMat4d;
    camera.ball[14]=-1;
    Canvas ref(100,100,{10,10,10,255}), current=ref;
    for(int y=25;y<75;++y)for(int x=25;x<75;++x)current.pixels()[4*(100*y+x)]=200;
    btk::extract::SceneObject front;
    front.name="Shield";
    front.packed.positions={-.5,-.5,.1,.5,-.5,.1,0,.5,.1};
    auto back=front;
    back.name="Behind";
    for(int i:{2,5,8})back.packed.positions[i]=.5;
    auto seen=model_pixels(ref,current,camera,{back,front});
    REQUIRE(seen.size()==1);
    CHECK(seen.front().name=="Shield");
    CHECK(seen.front().visible==seen.front().changed);
    CHECK(model_pixels(ref,ref,camera,{front})[0].changed==0);
}
