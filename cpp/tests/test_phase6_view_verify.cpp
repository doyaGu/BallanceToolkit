#include <catch2/catch_test_macros.hpp>

#include "btk/extract/scene.hpp"
#include "btk/verify/camera_occlusion.hpp"
#include "btk/verify/compare.hpp"
#include "btk/verify/shadow_render.hpp"
#include "btk/view/canvas.hpp"
#include "btk/view/diagnostic_export.hpp"
#include "btk/view/overlays.hpp"
#include "btk/view/preview.hpp"
#include "btk/view/render.hpp"
#include "btk/view/web3d.hpp"

#include <algorithm>
#include <filesystem>
#include <fstream>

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

    // Verify GLB includes NORMAL accessor and passages/anchors layers when provided
    const auto passages_p = tmp / "passages.json";
    const auto anchors_p = tmp / "anchors.json";
    {
        std::ofstream pf(passages_p);
        pf << R"({"passages": [{"points": [[5, 0, 5], [15, 0, 15]]}]})";
        std::ofstream af(anchors_p);
        af << R"({"anchors": {"start": {"at": [2, 1, 2]}}})";
    }
    DiagnosticExportOptions full_opts;
    full_opts.passages_json = passages_p;
    full_opts.anchors_json = anchors_p;
    const auto rep2 = export_diagnostic_glb(scene, tmp / "diag_full.glb", full_opts);
    CHECK(std::find(rep2.emitted_layers.begin(), rep2.emitted_layers.end(), "passages") != rep2.emitted_layers.end());
    CHECK(std::find(rep2.emitted_layers.begin(), rep2.emitted_layers.end(), "anchors") != rep2.emitted_layers.end());
    {
        std::ifstream gf(tmp / "diag_full.glb", std::ios::binary);
        std::string gdata((std::istreambuf_iterator<char>(gf)), std::istreambuf_iterator<char>());
        CHECK(gdata.find("\"NORMAL\"") != std::string::npos);
    }

    // web3d: build_web_scene produces /scene.json + /scene.bin matching view3d.js protocol
    const auto web = build_web_scene(scene);
    CHECK(web.triangle_count == 4);
    CHECK(web.meta_json.find("\"format\":1") != std::string::npos);
    CHECK(web.bin_bytes.size() == 4 * (9 + 9 + 6) * sizeof(float));

    // overlays: trace_overlays, occlusion_overlays, mechanism_labels, draw_overlays
    const auto tr_ov = trace_overlays({
        TraceSample{0, {0.0, 0.0, 0.0}, 2.0},
        TraceSample{50, {10.0, 0.0, 0.0}, 12.0},
        TraceSample{100, {20.0, 0.0, 0.0}, 22.0},
    });
    CHECK(tr_ov.size() >= 3);
    const auto occ_ov = occlusion_overlays({{5.0, 0.0, 5.0}, {6.0, 0.0, 5.5}}, {{15.0, 0.0, 15.0}});
    CHECK(occ_ov.size() == 3); // 1 clustered partial dot + 1 blind dot + 1 BLIND text
    auto scene_with_mech = scene;
    btk::extract::SceneObject fan;
    fan.name = "P_Modul_18_01";
    fan.groups = {"Phys_Floors", "Sector_01"};
    fan.visible = true;
    fan.at = {10.0, 0.0, 10.0};
    scene_with_mech.push_back(fan);
    const auto [mech_ov, mech_counts] = mechanism_labels(scene_with_mech, {0.0, 20.0, 0.0, 20.0});
    CHECK(mech_ov.size() == 1);
    CHECK(mech_counts.at("P_Modul_18") == 1);

    // render_review_bundle + render_camera_pov_sheet
    PreviewBundleOptions pbo;
    pbo.width = 160;
    pbo.height = 120;
    pbo.include_iso_4way = true;
    pbo.blind_spot_points = {{10.0, 0.0, 10.0}};
    const auto manifest = render_review_bundle(scene_with_mech, tmp / "review", pbo);
    CHECK(std::filesystem::is_regular_file(manifest.manifest_path));
    CHECK(manifest.files.contains("panorama"));
    CHECK(manifest.files.contains("overview"));
    CHECK(manifest.files.contains("iso_4way"));
    const auto pov_path = render_camera_pov_sheet(
        scene_with_mech, {10.0, 0.0, 10.0}, tmp / "pov.png", "TestHotspot", "blind_spot", {}, 120, 90);
    CHECK(std::filesystem::is_regular_file(pov_path));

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

    // Sloped lower mesh whose ymax is above hi.ymax - gap, while its low end bleeds into hi
    btk::extract::SceneObject sloped_lo;
    sloped_lo.name = "A01_Sloped_Lo";
    sloped_lo.visible = true;
    sloped_lo.groups = {"Shadow"};
    sloped_lo.packed = btk::core::pack_triangles({
        btk::core::Triangle{std::nullopt, {{{0.0, 0.0, 0.0}, {0.0, 0.0, 20.0}, {20.0, 6.0, 0.0}}}, std::nullopt, std::nullopt},
    });
    btk::extract::SceneObject deck_hi = make_quad_object("A01_Deck_Hi", {"Shadow"}, 0.0f, 8.0f, 3.5f, 0.0f, 8.0f);
    const auto slope_rep = verify_shadow_geometry({sloped_lo, deck_hi}, 2.5, 4.0);
    CHECK(slope_rep.status == "failed");
    bool saw_cross = false;
    for (const auto& f : slope_rep.findings) {
        if (f.kind == "cross_mesh_bleed" && f.object == "A01_Deck_Hi" && f.other_object == "A01_Sloped_Lo") {
            saw_cross = true;
        }
    }
    CHECK(saw_cross);

    // 18-column physics trace.csv with string ball name in col 2 and XYZ in cols 15..17
    const auto tmp = std::filesystem::temp_directory_path() / "btk_test_phase6_trace";
    std::filesystem::create_directories(tmp);
    const auto trace_csv = tmp / "trace.csv";
    {
        std::ofstream tf(trace_csv);
        tf << "frame,keys,ball,deaths,cp,fin,a,b,c,d,e,f,g,h,i,x,y,z\n";
        tf << "10,1,Ball_Wood,0,0,0,0,0,0,0,0,0,0,0,0,5.0,1.0,6.0\n";
        tf << "20,1,Ball_Wood,0,0,0,0,0,0,0,0,0,0,0,0,8.0,1.0,6.0\n";
    }
    btk::view::DiagnosticExportOptions topts;
    topts.trace_csv = trace_csv;
    const auto trep = btk::view::export_diagnostic_glb({deck_hi}, tmp / "trace.glb", topts);
    CHECK(std::find(trep.emitted_layers.begin(), trep.emitted_layers.end(), "trace") != trep.emitted_layers.end());
    std::filesystem::remove_all(tmp);
}
