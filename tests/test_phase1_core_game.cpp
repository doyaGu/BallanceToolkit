#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "btk/core/config.hpp"
#include "btk/core/geometry.hpp"
#include "btk/core/libnmo_locator.hpp"
#include "btk/core/obj.hpp"
#include "btk/core/process.hpp"
#include "btk/core/types.hpp"
#include "btk/game/catalog.hpp"
#include "btk/game/death_zone_timing.hpp"

#include <chrono>
#include <filesystem>
#include <fstream>
#include <thread>

using Catch::Approx;

TEST_CASE("Core vector, heading, and Virtools matrix transforms", "[phase1][core]") {
    using namespace btk::core;

    CHECK(normalize_ball_kind("  Ball_Wood ") == BallKind::Wood);
    CHECK(normalize_ball_kind("STONE") == BallKind::Stone);
    CHECK(normalize_ball_kind("paper") == BallKind::Paper);
    CHECK(!normalize_ball_kind("metal").has_value());

    CHECK(dir_name_of(1.0, 0.0) == DirName::PosX);
    CHECK(dir_name_of(0.0, -1.0) == DirName::NegZ);
    CHECK(!dir_name_of(0.7, 0.7).has_value());

    CHECK(right_of({-1.0, 0.0}) == Vec2d{0.0, 1.0});
    CHECK(turn_of({0.0, -1.0}) == Approx(90.0));
    CHECK(turn_of({-1.0, 0.0}) == Approx(180.0));

    Mat4d m = kIdentityMat4d;
    m[12] = 10.0;
    m[13] = -5.0;
    m[14] = 20.0;
    CHECK(place_point(m, {1.0, 2.0, 3.0}) == Vec3d{11.0, -3.0, 23.0});
    CHECK(turn_vec(m, {1.0, 2.0, 3.0}) == Vec3d{1.0, 2.0, 3.0});
}

TEST_CASE("OBJ read, MeshBuilder dedup, split, and PackedGeometry", "[phase1][core][obj]") {
    using namespace btk::core;

    CHECK(obj_decimal(1e-20) == "0");
    CHECK(obj_decimal(12.5) == "12.5");

    MeshBuilder mb;
    mb.add_quad(
        "Floor_Top",
        {0.0, 1.0, 0.0},
        {{0.0, 0.0, 0.0}, {0.0, 0.0}, std::nullopt},
        {{4.0, 0.0, 0.0}, {1.0, 0.0}, std::nullopt},
        {{4.0, 0.0, 4.0}, {1.0, 1.0}, std::nullopt},
        {{0.0, 0.0, 4.0}, {0.0, 1.0}, std::nullopt});
    CHECK(mb.face_count() == 2);
    CHECK(mb.vertex_count() == 4);

    const std::string text = mb.to_obj_text();
    auto tris = read_obj_text(text);
    REQUIRE(tris.size() == 2);
    CHECK(tris[0].material == "Floor_Top");
    REQUIRE(tris[0].normals.has_value());
    // Winding must agree with facing (+Y)
    CHECK((*tris[0].normals)[0].y == Approx(1.0));

    auto packed = pack_triangles(tris);
    CHECK(packed.triangle_count() == 2);
    CHECK(packed.bbox_min == Vec3d{0.0, 0.0, 0.0});
    CHECK(packed.bbox_max == Vec3d{4.0, 0.0, 4.0});

    // Split with tight cap forces multiple chunks while preserving all faces
    auto chunks = mb.split(3);
    REQUIRE(chunks.size() == 2);
    CHECK(chunks[0].face_count() == 1);
    CHECK(chunks[1].face_count() == 1);
}

TEST_CASE("Config file resolution resolves relative paths against btk.toml", "[phase1][core][config]") {
    const auto tmp = std::filesystem::temp_directory_path() / "btk_phase1_config_test";
    std::error_code ec;
    std::filesystem::remove_all(tmp, ec);
    std::filesystem::create_directories(tmp / "sub" / "nested", ec);
    REQUIRE(!ec);

    {
        std::ofstream out(tmp / "btk.toml");
        out << "nmo = \"tools/nmo\"\n";
        out << "game = \"./game_dir\"\n";
    }

    auto found = btk::core::project_config_path(tmp / "sub" / "nested");
    REQUIRE(found.has_value());
    auto vals = btk::core::read_config_file(*found);
    CHECK(std::filesystem::path(vals["nmo"]).generic_string().ends_with("tools/nmo"));
    CHECK(std::filesystem::path(vals["game"]).generic_string().ends_with("game_dir"));

    std::filesystem::remove_all(tmp, ec);
}

TEST_CASE("Process runner executes subprocess cleanly and captures stdout", "[phase1][core][process]") {
#if !defined(_WIN32)
    auto res = btk::core::run_process({"/bin/echo", "btk-ok"});
    CHECK(res.exit_code == 0);
    CHECK(res.stdout_text == "btk-ok\n");
#endif
}

TEST_CASE("Game catalog, collision groups, element kind, and death zone timing", "[phase1][game]") {
    using namespace btk::game;

    const auto& cat = catalog();
    CHECK(cat.level_classes.contains("CK3dObject"));
    CHECK(!cat.element_kinds.empty());
    CHECK(is_fan_blocker_kind("P_Box"));
    CHECK(is_fan_blocker_kind("P_Ball_Stone"));
    CHECK(!is_fan_blocker_kind("P_Modul_01"));

    CHECK(element_kind("P_Box_03") == "P_Box");
    CHECK(element_kind("P_Modul_18_07") == "P_Modul_18");
    CHECK(!element_kind("Phys_Floor_01").has_value());

    CHECK(finish_balloon_ball_error("Stone").has_value());
    CHECK(!finish_balloon_ball_error("Wood").has_value());
    CHECK(!finish_balloon_ball_error("Paper").has_value());

    auto floor_groups = resolve_collision_groups("floor");
    CHECK(floor_groups == std::vector<std::string>{
        "Phys_Floors", "Sound_RollID_01", "Sound_HitID_01", "Shadow",
    });

    auto rail_groups = resolve_collision_groups("railing");
    CHECK(rail_groups == std::vector<std::string>{
        "Phys_FloorRails", "Sound_HitID_03",
    });

    DeathSlabEvalParams p;
    p.box_count = 10;
    p.slab_thickness = 2.0;
    p.drop_height = 50.0;
    auto budget = evaluate_death_slab_timing(p);
    CHECK(budget.revisit_frames == 11);
    CHECK(budget.passes == false);
    CHECK(budget.min_required_thickness > 2.0);

    p.slab_thickness = budget.min_required_thickness + 5.0;
    auto budget_ok = evaluate_death_slab_timing(p);
    CHECK(budget_ok.passes == true);
    CHECK(budget_ok.recommendation == "slab_ok");
}

#if !defined(_WIN32)
TEST_CASE("PipeProcess running() preserves exit code and peak RSS after child exits", "[phase1][core][process]") {
    using namespace btk::core;
    auto proc = PipeProcess::spawn({"/bin/sh", "-c", "exit 42"});
    // Wait until running() observes exit (reaping inside running() must record exit_code_)
    for (int i = 0; i < 200 && proc.running(); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    CHECK_FALSE(proc.running());
    CHECK(proc.wait() == 42);
    CHECK(proc.peak_rss_bytes().has_value());
}
#endif
