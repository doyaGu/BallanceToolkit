#include <catch2/catch_test_macros.hpp>

#include "btk/core/obj.hpp"
#include "btk/extract/scene.hpp"
#include "btk/game/catalog.hpp"
#include "btk/view/canvas.hpp"
#include "btk/view/overlays.hpp"
#include "btk/view/preview.hpp"
#include "btk/view/render.hpp"
#include "btk/view/sheet.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>

namespace {

std::filesystem::path make_temp_dir(std::string_view tag) {
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                        std::chrono::steady_clock::now().time_since_epoch())
                        .count();
    const auto dir = std::filesystem::temp_directory_path() /
                     ("btk_test_view_" + std::string(tag) + "_" + std::to_string(ms));
    std::filesystem::create_directories(dir);
    return dir;
}

btk::extract::SceneObject make_wall_z(
    std::string name,
    std::vector<std::string> groups,
    float x0, float x1,
    float y0, float y1,
    float z) {
    btk::extract::SceneObject obj;
    obj.name = std::move(name);
    obj.groups = std::move(groups);
    obj.visible = true;
    obj.at = {0.5 * (x0 + x1), 0.5 * (y0 + y1), z};
    obj.packed = btk::core::pack_triangles({
        btk::core::Triangle{std::nullopt, {{{x0, y0, z}, {x1, y0, z}, {x1, y1, z}}}, std::nullopt, std::nullopt},
        btk::core::Triangle{std::nullopt, {{{x0, y0, z}, {x1, y1, z}, {x0, y1, z}}}, std::nullopt, std::nullopt},
    });
    return obj;
}

btk::extract::SceneObject make_wall_x_spanning_z(
    std::string name,
    std::vector<std::string> groups,
    float x,
    float y0, float y1,
    float z0, float z1) {
    btk::extract::SceneObject obj;
    obj.name = std::move(name);
    obj.groups = std::move(groups);
    obj.visible = true;
    obj.at = {x, 0.5 * (y0 + y1), 0.5 * (z0 + z1)};
    obj.packed = btk::core::pack_triangles({
        btk::core::Triangle{std::nullopt, {{{x, y0, z0}, {x, y0, z1}, {x, y1, z1}}}, std::nullopt, std::nullopt},
        btk::core::Triangle{std::nullopt, {{{x, y0, z0}, {x, y1, z1}, {x, y1, z0}}}, std::nullopt, std::nullopt},
    });
    return obj;
}

} // namespace

TEST_CASE("view::render near-plane clipping preserves walls straddling vz=0.25", "[view]") {
    using namespace btk::view;
    // Camera at (0, 2, 0) looking toward +Z (0, 2, 10).
    // Background wall at z=10 in green (PS_Start_01), foreground occluder spanning z=-2..2 at x=0?
    // Even clearer: a horizontal floor/ceiling wall spanning z=-2..2 at y=2 (or angled wall crossing near plane)
    // directly across the center of the view: y from 0..4, x = -2..2? No, a quad from (-2, 0, -2) to (2, 4, 2)
    // has one edge at vz=-2 (behind camera) and one edge at vz=2 (in front), crossing vz=0.25 right across the center!
    btk::extract::SceneObject bg = make_wall_z("PS_Start_01", {"PS_Levelstart"}, -20.0f, 20.0f, -10.0f, 14.0f, 10.0f);

    btk::extract::SceneObject straddling_wall;
    straddling_wall.name = "A01_Floor_Straddle";
    straddling_wall.groups = {"Phys_Floors"};
    straddling_wall.visible = true;
    straddling_wall.packed = btk::core::pack_triangles({
        btk::core::Triangle{std::nullopt, {{{-8.0, 0.0, -1.0}, {8.0, 0.0, 2.0}, {8.0, 4.0, 2.0}}}, std::nullopt, std::nullopt},
        btk::core::Triangle{std::nullopt, {{{-8.0, 0.0, -1.0}, {8.0, 4.0, 2.0}, {-8.0, 4.0, -1.0}}}, std::nullopt, std::nullopt},
    });

    RenderOptions opts;
    opts.width = 160;
    opts.height = 120;
    opts.near_plane = 0.25;

    const auto bg_only = render_scene_perspective({bg}, {0.0, 2.0, 0.0}, {0.0, 2.0, 10.0}, 58.0, opts);
    const auto occluded = render_scene_perspective({bg, straddling_wall}, {0.0, 2.0, 0.0}, {0.0, 2.0, 10.0}, 58.0, opts);

    // At center pixel (80, 60), bg_only is reddish (PS_ catalog color {230, 40, 40}),
    // while occluded must show the straddling Phys_Floors wall (warm stone {205, 190, 155} * shade), NOT bg!
    const Rgba bg_px = bg_only.get_pixel(80, 60);
    const Rgba occ_px = occluded.get_pixel(80, 60);
    CHECK(bg_px.r > bg_px.g + 40);
    CHECK(occ_px.r != bg_px.r);
    CHECK(occ_px.g > 60);
    CHECK(occ_px.b > 50);
    CHECK(occluded.is_inv_depth());
    CHECK(occluded.depth_at(80, 60) > 0.2f);
}

TEST_CASE("view::Canvas 1/z depth ordering and perspective-correct oblique sorting", "[view]") {
    using namespace btk::view;
    Canvas c(64, 64, {0, 0, 0, 255});
    c.enable_inv_depth();
    // Draw farther triangle (inv_z = 0.1) in blue, then closer (inv_z = 0.5) in red, then even farther (inv_z = 0.2) in green.
    c.fill_triangle_inv_z(5.0f, 5.0f, 0.1f, 55.0f, 5.0f, 0.1f, 30.0f, 55.0f, 0.1f, {0, 0, 255, 255});
    c.fill_triangle_inv_z(10.0f, 10.0f, 0.5f, 50.0f, 10.0f, 0.5f, 30.0f, 50.0f, 0.5f, {255, 0, 0, 255});
    c.fill_triangle_inv_z(5.0f, 5.0f, 0.2f, 55.0f, 5.0f, 0.2f, 30.0f, 55.0f, 0.2f, {0, 255, 0, 255});

    const Rgba center = c.get_pixel(30, 25);
    CHECK(center.r == 255);
    CHECK(center.g == 0);
    CHECK(center.b == 0);

    // Steep oblique triangle in perspective: from z=1 at x=-2 to z=41 at x=+18 (at x=0, true z = 1 + 40*(2/20) = 5.0!).
    // Linear screen-space z would interpolate midway between 1 and 41 (~21), wrongly losing to a wall at z=8!
    // With 1/z depth interpolation, at x=0 the oblique triangle has z=5 < 8 and MUST win over the z=8 wall!
    btk::extract::SceneObject oblique;
    oblique.name = "PS_Oblique_01";
    oblique.groups = {"PS_Levelstart"};
    oblique.visible = true;
    oblique.packed = btk::core::pack_triangles({
        btk::core::Triangle{std::nullopt, {{{-2.0, -4.0, 1.0}, {18.0, -4.0, 41.0}, {18.0, 4.0, 41.0}}}, std::nullopt, std::nullopt},
        btk::core::Triangle{std::nullopt, {{{-2.0, -4.0, 1.0}, {18.0, 4.0, 41.0}, {-2.0, 4.0, 1.0}}}, std::nullopt, std::nullopt},
    });
    btk::extract::SceneObject wall_z8 = make_wall_z("A01_Floor_Z8", {"Phys_Floors"}, -10.0f, 20.0f, -5.0f, 5.0f, 8.0f);

    RenderOptions opts;
    opts.width = 160;
    opts.height = 120;
    const auto img = render_scene_perspective({wall_z8, oblique}, {0.0, 0.0, 0.0}, {0.0, 0.0, 10.0}, 60.0, opts);
    // At center pixel (80, 60), ray goes straight along +Z (x=0): oblique z=5 is in front of wall z=8!
    const Rgba px_center = img.get_pixel(80, 60);
    CHECK(px_center.r > px_center.g + 40); // PS_Levelstart red wins over Phys_Floors stone
}

TEST_CASE("view::render textures and polished steel rail specular shading", "[view]") {
    using namespace btk::view;
    const auto tmp = make_temp_dir("tex_rail");

    // Write a solid bright cyan texture "TestMat.png"
    Canvas tex_img(8, 8, {20, 220, 240, 255});
    tex_img.write_png(tmp / "TestMat.png");

    btk::extract::SceneObject floor;
    floor.name = "A01_Floor_01";
    floor.groups = {"Phys_Floors"};
    floor.visible = true;
    floor.packed = btk::core::pack_triangles({
        btk::core::Triangle{"TestMat", {{{0.0, 0.0, 0.0}, {0.0, 0.0, 10.0}, {10.0, 0.0, 10.0}}},
            std::array<btk::core::Vec2d, 3>{{{0.0, 0.0}, {0.0, 1.0}, {1.0, 1.0}}}, std::nullopt},
        btk::core::Triangle{"TestMat", {{{0.0, 0.0, 0.0}, {10.0, 0.0, 10.0}, {10.0, 0.0, 0.0}}},
            std::array<btk::core::Vec2d, 3>{{{0.0, 0.0}, {1.0, 1.0}, {1.0, 0.0}}}, std::nullopt},
    });

    RenderOptions opts;
    opts.width = 100;
    opts.height = 100;
    opts.textures_dir = tmp;
    const auto ortho = render_scene_ortho({floor}, opts);
    const Rgba ortho_px = ortho.get_pixel(50, 50);
    CHECK(ortho_px.b > ortho_px.r + 60);
    CHECK(ortho_px.g > ortho_px.r + 60);

    // Rail with smooth vertex normals aligned with half-vector (between LIGHT and view_dir +Y)
    btk::extract::SceneObject rail;
    rail.name = "A01_Rail_01";
    rail.groups = {"Phys_FloorRails"};
    rail.visible = true;
    // half = normalize(LIGHT + (0, 1, 0)) ~ (0.19, 0.97, -0.27)
    const btk::core::Vec3d nh{0.186, 0.965, -0.180};
    const btk::core::Vec3d n_side{0.9, 0.4, 0.0};
    rail.packed = btk::core::pack_triangles({
        btk::core::Triangle{"Rail_Mat", {{{0.0, 0.0, 0.0}, {0.0, 0.0, 10.0}, {10.0, 0.0, 10.0}}},
            std::nullopt, std::array<btk::core::Vec3d, 3>{nh, nh, n_side}},
        btk::core::Triangle{"Rail_Mat", {{{0.0, 0.0, 0.0}, {10.0, 0.0, 10.0}, {10.0, 0.0, 0.0}}},
            std::nullopt, std::array<btk::core::Vec3d, 3>{nh, n_side, nh}},
    });
    const auto rail_img = render_scene_ortho({rail}, opts);
    uint8_t peak = 0;
    for (int y = 10; y < 90; ++y) {
        for (int x = 10; x < 90; ++x) {
            const Rgba p = rail_img.get_pixel(x, y);
            peak = std::max({peak, p.r, p.g, p.b});
        }
    }
    // Diffuse-only rail max is 210; Blinn-Phong specular highlight pushes peak near 255.
    CHECK(peak > 220);

    std::error_code ec;
    std::filesystem::remove_all(tmp, ec);
}

TEST_CASE("view::overlays draw_line thickness and mechanism_labels catalog parity", "[view]") {
    using namespace btk::view;

    auto count_lit = [](const Canvas& c) {
        int n = 0;
        for (int y = 0; y < c.height(); ++y) {
            for (int x = 0; x < c.width(); ++x) {
                if (c.get_pixel(x, y).r > 100) ++n;
            }
        }
        return n;
    };
    ProjectFn identity_proj = [](btk::core::Vec3d p) { return std::array<double, 3>{p.x, p.y, 1.0}; };

    Canvas c_thin(64, 64, {0, 0, 0, 255});
    draw_overlays(c_thin, {OverlayItem{OverlayItem::Kind::Line, {{8, 32, 0}, {56, 32, 0}}, {255, 255, 255, 255}, 1, ""}}, identity_proj);
    Canvas c_thick(64, 64, {0, 0, 0, 255});
    draw_overlays(c_thick, {OverlayItem{OverlayItem::Kind::Line, {{8, 32, 0}, {56, 32, 0}}, {255, 255, 255, 255}, 5, ""}}, identity_proj);
    CHECK(count_lit(c_thick) >= count_lit(c_thin) * 3);

    btk::extract::SceneObject pusher;
    pusher.name = "MyPusher";
    pusher.groups = {"P_Modul_01", "Sector_01"};
    pusher.at = {5.0, 1.0, 5.0};

    btk::extract::SceneObject fan;
    fan.name = "P_Modul_18_01";
    fan.groups = {"P_Modul_18", "Sector_02"};
    fan.at = {10.0, 2.0, 10.0};

    btk::extract::SceneObject trafo;
    trafo.name = "StonePad";
    trafo.groups = {"P_Trafo_Stone", "Sector_01"};
    trafo.at = {12.0, 1.0, 8.0};

    btk::extract::SceneObject reset;
    reset.name = "PR_Reset_01";
    reset.groups = {"PR_Resetpoints", "Sector_02"};
    reset.at = {14.0, 1.0, 6.0};

    const auto [labels, present] = mechanism_labels({pusher, fan, trafo, reset}, {0.0, 20.0, 0.0, 20.0});
    REQUIRE(labels.size() == 4);
    CHECK(labels[0].text == "pusher S1");
    CHECK(labels[0].colour.r == 255);
    CHECK(labels[0].colour.g == 120);
    CHECK(labels[0].colour.b == 60);

    CHECK(labels[1].text == "fan S2");
    CHECK(labels[1].colour.r == 80);
    CHECK(labels[1].colour.g == 200);
    CHECK(labels[1].colour.b == 255);

    CHECK(labels[2].text == "to stone S1");
    CHECK(labels[3].text == "reset point S2");

    CHECK(present.at("P_Modul_01") == 1);
    CHECK(present.at("P_Modul_18") == 1);
    CHECK(present.at("P_Trafo_Stone") == 1);
    CHECK(present.at("PR_") == 1);
}

TEST_CASE("view::sheet legend uses MECHANISMS order/colours and cropped bounds", "[view]") {
    using namespace btk::view;

    btk::extract::SceneObject floor = make_wall_z("A01_Floor_01", {"Phys_Floors"}, -10.0f, 30.0f, 0.0f, 0.5f, 0.0f);
    btk::extract::SceneObject outside = make_wall_z("A01_Outside_Wall", {"Phys_FloorRails"}, 50.0f, 60.0f, 0.0f, 5.0f, 50.0f);

    btk::extract::SceneObject reset;
    reset.name = "PR_Reset_01";
    reset.groups = {"PR_Resetpoints", "Sector_01"};
    reset.at = {5.0, 1.0, 5.0};

    btk::extract::SceneObject pusher;
    pusher.name = "P_Modul_01_01";
    pusher.groups = {"P_Modul_01", "Sector_01"};
    pusher.at = {8.0, 1.0, 5.0};

    btk::extract::SceneObject fan;
    fan.name = "P_Modul_18_01";
    fan.groups = {"P_Modul_18", "Sector_01"};
    fan.at = {12.0, 1.0, 5.0};

    MapViewOptions opts;
    opts.views = {"top"};
    opts.scale = 4.0;
    opts.box = std::array<double, 4>{0.0, 20.0, 0.0, 20.0}; // cropped box excludes `outside`
    const auto res = render_map_view_sheet({floor, outside, reset, pusher, fan}, opts);

    CHECK(res.panel_count == 1);
    CHECK(res.mechanisms_present.size() == 3);

    // Legend rows appear at bottom in MECHANISMS order: P_Modul_01 ({255,120,60}), P_Modul_18 ({80,200,255}), PR_ ({240,110,110}).
    // Scan x = 12 (inside kGap=8 .. kGap+10=18 swatch) from bottom up for the 3 legend swatch colours.
    int y_pusher = -1, y_fan = -1, y_reset = -1;
    for (int y = 0; y < res.image.height(); ++y) {
        const Rgba px = res.image.get_pixel(12, y);
        if (px.r == 255 && px.g == 120 && px.b == 60 && y_pusher < 0) y_pusher = y;
        if (px.r == 80 && px.g == 200 && px.b == 255 && y_fan < 0) y_fan = y;
        if (px.r == 240 && px.g == 110 && px.b == 110 && y_reset < 0) y_reset = y;
    }
    REQUIRE(y_pusher >= 0);
    REQUIRE(y_fan >= 0);
    REQUIRE(y_reset >= 0);
    CHECK(y_pusher < y_fan);
    CHECK(y_fan < y_reset);
}

TEST_CASE("view::preview render_camera_pov_sheet uses +1.0u target, status headers, and crosshair", "[view]") {
    using namespace btk::view;
    const auto tmp = make_temp_dir("pov");

    // Target position = (0, 0, 0) -> ball_pos = (0, 1.0, 0).
    // +X eye = (22, 36, 0). Sightline ray from (22, 36, 0) to (0, 1.0, 0) at x = 0.5 passes through y = 1.0 + 35/44 = 1.795.
    // A blocker at x = 0.5 spanning y in [1.4, 2.2] blocks (0, 1.0, 0) but would NOT block (0, 0.0, 0) (y=0.818)!
    const auto blocker = make_wall_x_spanning_z(
        "BlockerWall", {"Phys_Floors"}, 0.5f, 1.4f, 2.2f, -3.0f, 3.0f);

    const auto out_png = tmp / "pov.png";
    const std::map<std::string, CameraPovDirDetail> details{
        {"+X", CameraPovDirDetail{1.0, "BlockerWall", true}},
        {"+Z", CameraPovDirDetail{0.0, "", false}},
    };
    const auto written = render_camera_pov_sheet(
        {blocker}, {0.0, 0.0, 0.0}, out_png, "SpotA", "blind_spot", details, 160, 120);
    REQUIRE(std::filesystem::is_regular_file(written));
    const Canvas sheet = Canvas::read_png(written);

    // Header 0 (+X, top-left): y0=28..49, x0=0..159 -> red blocked header {110, 28, 28}
    const Rgba hdr_px_x = sheet.get_pixel(2, 30);
    CHECK(hdr_px_x.r == 110);
    CHECK(hdr_px_x.g == 28);
    CHECK(hdr_px_x.b == 28);

    // Header 1 (+Z, top-right): y0=28..49, x0=164..323 -> green CLEAR header {24, 78, 42}
    const Rgba hdr_px_z = sheet.get_pixel(166, 30);
    CHECK(hdr_px_z.r == 24);
    CHECK(hdr_px_z.g == 78);
    CHECK(hdr_px_z.b == 42);

    // Panel 0 (+X) center (x=80, y=50+60=110) must have RED crosshair {255, 70, 70} proving +1.0u occlusion!
    const Rgba cross_px = sheet.get_pixel(80, 110);
    CHECK(cross_px.r == 255);
    CHECK(cross_px.g == 70);
    CHECK(cross_px.b == 70);

    // Panel 1 (+Z) ring at (164+80+10, 50+60) = (254, 110) must be GREEN {80, 255, 110}, center (244, 110) not red crosshair!
    const Rgba ring_px = sheet.get_pixel(254, 110);
    CHECK(ring_px.r == 80);
    CHECK(ring_px.g == 255);
    CHECK(ring_px.b == 110);

    // Defensive fallback when details map is empty: occluded_pix drives red BLOCKED header vs green CLEAR header.
    const auto out_fallback = tmp / "pov_fallback.png";
    const Canvas fb_sheet = Canvas::read_png(render_camera_pov_sheet(
        {blocker}, {0.0, 0.0, 0.0}, out_fallback, "SpotA", "blind_spot", {}, 160, 120));
    const Rgba fb_hdr_x = fb_sheet.get_pixel(2, 30);
    CHECK(fb_hdr_x.r == 110);
    CHECK(fb_hdr_x.g == 28);
    CHECK(fb_hdr_x.b == 28);
    const Rgba fb_hdr_z = fb_sheet.get_pixel(166, 30);
    CHECK(fb_hdr_z.r == 24);
    CHECK(fb_hdr_z.g == 78);
    CHECK(fb_hdr_z.b == 42);

    std::error_code ec;
    std::filesystem::remove_all(tmp, ec);
}
