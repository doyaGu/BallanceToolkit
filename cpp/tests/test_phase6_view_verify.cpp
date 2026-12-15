#include <catch2/catch_test_macros.hpp>

#include "btk/extract/scene.hpp"
#include "btk/verify/camera_occlusion.hpp"
#include "btk/verify/compare.hpp"
#include "btk/verify/shadow_render.hpp"
#include "btk/view/canvas.hpp"
#include "btk/view/diagnostic_export.hpp"
#include "btk/view/render.hpp"

#include <filesystem>

namespace {

btk::extract::SceneObject make_quad_object(
    std::string name,
    std::vector<std::string> groups,
    float x0, float x1, float y, float z0, float z1) {
    btk::extract::SceneObject obj;
    obj.name = std::move(name);
    obj.groups = std::move(groups);
    obj.visible = true;
    obj.at = {(x0 + x1) * 0.5, y, (z0 + z1) * 0.5};
    // Upward normal (+Y) in left-handed Y-up: (x0,y,z0), (x0,y,z1), (x1,y,z0)
    obj.packed.positions = {
        x0, y, z0,  x0, y, z1,  x1, y, z0,
        x1, y, z0,  x0, y, z1,  x1, y, z1,
    };
    obj.packed.bbox_min = {x0, y, z0};
    obj.packed.bbox_max = {x1, y, z1};
    return obj;
}

} // namespace

TEST_CASE("view::Canvas PNG round-trip, software 3D render, and GLB diagnostic export", "[phase6][view]") {
    using namespace btk::view;
    Canvas c(128, 96, {10, 20, 30, 255});
    c.fill_rect(10, 10, 40, 40, {200, 100, 50, 255});
    c.draw_line(0, 0, 127, 95, {255, 255, 255, 255}, 2);
    c.fill_circle(80, 50, 15, {50, 220, 120, 200});
    c.draw_text(8, 8, "BTK-CPP 2026", {255, 255, 255, 255}, 1);

    const auto tmp = std::filesystem::temp_directory_path() / "btk_test_phase6_view";
    std::error_code ec;
    std::filesystem::remove_all(tmp, ec);
    const auto png_path = tmp / "canvas.png";
    c.write_png(png_path);
    const auto reloaded = Canvas::read_png(png_path);
    const auto diff = compare_canvases(c, reloaded, 0);
    CHECK(diff.diff_pixels == 0);
    CHECK(diff.max_abs_diff == 0.0);

    std::vector<btk::extract::SceneObject> scene = {
        make_quad_object("A01_Floor_01", {"Phys_Floors", "Shadow"}, 0, 20, 0, 0, 20),
        make_quad_object("Quader01", {"DepthTestCubes"}, -10, 30, -25, -10, 30),
    };
    const auto files = render_preview_bundle(scene, tmp / "preview", {160, 120});
    CHECK(files.size() == 3);
    for (const auto& f : files) CHECK(std::filesystem::is_regular_file(f));

    // GLB export without trace must emit zero trace layers
    const auto glb_path = tmp / "diag.glb";
    const auto rep = export_diagnostic_glb(scene, glb_path);
    CHECK(std::filesystem::is_regular_file(glb_path));
    CHECK(rep.node_count >= 2);
    CHECK(rep.triangle_count >= 4);
    for (const auto& l : rep.emitted_layers) CHECK(l != "trace");

    std::filesystem::remove_all(tmp, ec);
}

TEST_CASE("verify::compare, shadow_geometry, and camera_occlusion detect hazards accurately", "[phase6][verify]") {
    using namespace btk::verify;
    const auto floor_low = make_quad_object("A01_Floor_Low", {"Phys_Floors", "Shadow"}, 0, 20, 0, 0, 20);
    const auto floor_high = make_quad_object("A01_Floor_High", {"Phys_Floors", "Shadow"}, 0, 20, 3.5f, 0, 20);
    const auto wall = make_quad_object("Wall_Blocker", {"Phys_FloorStopper"}, 5, 15, 5.0f, 5, 15);

    const auto snap_a = snapshot_scene({floor_low}, "A");
    const auto snap_b = snapshot_scene({floor_low}, "B");
    CHECK(compare_snapshots(snap_a, snap_b).identical);

    const auto snap_c = snapshot_scene({floor_low, floor_high}, "C");
    const auto cmp_ac = compare_snapshots(snap_a, snap_c);
    CHECK_FALSE(cmp_ac.identical);
    CHECK(cmp_ac.only_in_b.size() == 1);

    // Shadow bleed between y=0 and y=3.5 (gap=2.5, ball_height=4.0)
    const auto srep = verify_shadow_geometry({floor_low, floor_high}, 2.5, 4.0);
    CHECK(srep.status == "failed");
    CHECK(!srep.findings.empty());

    // Camera sightline from (10, 15, 10) down to ball at (10, 0, 10) is blocked by wall at y=5
    const auto orep = analyze_camera_occlusion(
        {wall},
        {CameraSample{{10.0, 0.0, 10.0}, {10.0, 15.0, 10.0}, 100}});
    CHECK(orep.status == "failed");
    CHECK(orep.occluded_samples == 1);
    CHECK(orep.hits[0].blocker_object == "Wall_Blocker");
}
