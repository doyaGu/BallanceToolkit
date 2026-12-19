#include <catch2/catch_test_macros.hpp>

#include "btk/core/json_util.hpp"
#include "btk/extract/scene.hpp"
#include <limits>
#include "btk/verify/camera_occlusion.hpp"
#include "btk/verify/compare.hpp"
#include "btk/verify/geometry.hpp"
#include "btk/verify/models.hpp"
#include "btk/verify/shadow_render.hpp"
#include "btk/verify/suites.hpp"
#include "btk/verify/traces.hpp"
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
    const auto meta = btk::core::JsonDoc::parse(web.meta_json);
    auto* material = yyjson_arr_get(yyjson_obj_get(meta.root(), "batches"),0);
    CHECK(yyjson_arr_size(yyjson_obj_get(material,"diffuse"))==4);
    CHECK(yyjson_arr_size(yyjson_obj_get(material,"emissive"))==3);
    CHECK(yyjson_arr_size(yyjson_obj_get(material,"specular"))==3);
    CHECK(yyjson_is_num(yyjson_obj_get(material,"power")));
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

TEST_CASE("verify::geometry, 4-way camera, shadow differential, compare changes, pacing, routes, and client", "[phase6][verify][full]") {
    using namespace btk::verify;

    // 1. Geometry overlap detection between two coplanar Phys_Floors
    const auto f1 = make_quad_object("Floor_A", {"Phys_Floors"}, 0, 10, 0.0f, 0, 10);
    const auto f2 = make_quad_object("Floor_B", {"Phys_Floors"}, 4, 14, 0.1f, 0, 10);
    const auto grep = check_geometry({f1, f2}, true);
    CHECK(grep.status == "failed");
    CHECK(!grep.findings.empty());

    // 2. Human change summary with rename pairing
    auto f1_renamed = f1;
    f1_renamed.name = "Floor_A_Renamed";
    const auto sa = snapshot_scene({f1}, "a");
    const auto sb = snapshot_scene({f1_renamed}, "b");
    const auto cr = compare_snapshots(sa, sb);
    const auto changes = describe_changes(sa, sb, cr);
    REQUIRE(changes.size() == 1);
    CHECK(changes[0].verb == "renamed");
    CHECK(changes[0].detail == "was Floor_A");

    // 3. 4-way InGameCam occlusion + blind spot + hotspot ranking
    const auto roof = make_quad_object("BigRoof", {"Phys_Floors"}, -40, 60, 10.0f, -40, 60);
    const auto cam4 = analyze_camera_occlusion_4way(
        {f1, roof},
        {TrackCameraSample{{5.0, 0.0, 5.0}, "Floor_A", "c1", std::nullopt, 0.0}});
    CHECK(cam4.status == "review");
    CameraOcclusion4WayOptions strict;
    strict.strict = true;
    CHECK(analyze_camera_occlusion_4way({f1, roof}, {}, strict).status == "failed");
    CHECK(analyze_camera_occlusion_4way({}).status == "unavailable");
    CHECK(cam4.blind_spots == 1);
    const auto hps = hotspot_points(cam4, 3, 18.0);
    REQUIRE(hps.size() == 1);
    CHECK(hps[0].kind == "blind_spot");

    // 4. Positive-control shadow differential check (active OK + upper bleed caught)
    const int n_px = 100;
    std::vector<uint8_t> subj(n_px * 3, 100);
    std::vector<uint8_t> off(n_px * 3, 100);
    std::vector<uint8_t> low_mask(n_px, 0);
    std::vector<uint8_t> up_mask(n_px, 0);
    for (int i = 0; i < 50; ++i) { low_mask[i] = 1; subj[i * 3] = 60; } // delta=40 on 50 pixels -> active OK
    for (int i = 50; i < 80; ++i) { up_mask[i] = 1; subj[i * 3] = 70; } // delta=30 on 30 upper pixels -> bleed!
    const auto sdiff = evaluate_shadow_differential(subj, off, low_mask, up_mask);
    CHECK(sdiff.active_shadow_ok);
    CHECK(sdiff.bleed_detected);
    CHECK(sdiff.status == "failed");

    // 5. Pacing trace + offline HTML timeline + landings + Phase 2A decoy route evaluation
    const auto tmp = std::filesystem::temp_directory_path() / "btk_test_verify_full";
    std::error_code ec;
    std::filesystem::remove_all(tmp, ec);
    std::filesystem::create_directories(tmp);
    const auto scsv = tmp / "steer.csv";
    {
        std::ofstream f(scsv);
        f << "frame,x,y,z,object_id,object_name,keys\n";
        for (int fr = 1; fr <= 300; ++fr) {
            f << fr << "," << (fr * 0.1) << ",2.0,0.0,1,Ball_Wood,1\n";
        }
    }
    PacingOptions popts;
    popts.minimum_seconds = 1.0;
    popts.html_out = tmp / "timeline.html";
    const auto prep = inspect_trace(scsv, popts);
    CHECK(prep.samples == 300);
    CHECK(!prep.spans.empty());
    CHECK(std::filesystem::is_regular_file(tmp / "timeline.html"));

    // Phase 2A winning route & decoy gate
    RouteTrace rt;
    rt.nmo_sha256 = "abc";
    rt.finished_frame = 250;
    rt.checkpoints = {120};
    for (int fr = 1; fr <= 250; ++fr) {
        rt.ball_trace.push_back(TraceRow{fr, {fr * 0.2, 2.0, 0.0}, 1, "Ball_Wood", "", 1});
    }
    SectionPlane req_sec{"s1", {10.0, 0.0, 0.0}, {1.0, 0.0}, 4.0, -1.5, 5.5, "Wood"};
    const auto wv = evaluate_winning_route("p1", {req_sec}, {}, 1, 1000, rt, "abc");
    CHECK(wv.verdict == "PASS");
    CHECK(routes_exit_code({wv}) == 0);

    // Tolerance 4-axis grid & Ballanced milestone classifier
    const auto tgrid = sample_tolerance_grid({-5.0, 5.0}, {-1.0, 1.0}, {-2, 2}, {0, 10}, false);
    CHECK(tgrid.size() == 8);
    const std::string events =
        "[ToolkitProbe] probe-ready\n[ToolkitProbe] activated Menu_Main Start\n"
        "[ToolkitProbe] map-command 0 0\nCustom map load #1 completed: Maps/Toolkit.nmo (level 2)\n"
        "On Message StartLevel\nOn Message BallNavActive\n[ToolkitProbe] menus-closed\n"
        "[ToolkitProbe] active-ball Ball_Wood\n";
    const auto cls = classify_ballanced_log(events, 0);
    CHECK(cls.status == "review");
    CHECK(cls.active_ball == "Ball_Wood");
    CHECK(cls.milestones.size() == 8);
    CHECK(classify_ballanced_log(events, 1).status == "failed");
    CHECK(classify_ballanced_log(events + "[BML/ERROR] failed\n", 0).status == "failed");
    CHECK(classify_ballanced_log(events.substr(events.find('\n')) + "[ToolkitProbe] probe-ready\n", 0).status == "failed");
    CHECK(classify_ballanced_log("probe_ready\nlevel_menu\nmap_requested\nmap_loaded\nlevel_started\ncontrol_enabled\nmenus_closed\nball_active\n", 0).status == "failed");

    // compare_snapshots is translation-invariant (moved != reshaped) and face-order invariant
    {
        btk::extract::SceneObject obj_a;
        obj_a.name = "Floor_01";
        obj_a.visible = true;
        obj_a.at = {0.0, 0.0, 0.0};
        obj_a.groups = {"Phys_Floors"};
        obj_a.packed.positions = {
            0.0f, 0.0f, 0.0f,  1.0f, 0.0f, 0.0f,  0.0f, 0.0f, 1.0f,
            1.0f, 0.0f, 0.0f,  1.0f, 0.0f, 1.0f,  0.0f, 0.0f, 1.0f,
        };
        btk::extract::SceneObject obj_b = obj_a;
        // Permute face order and translate by +0.5 on Y
        obj_b.at = {0.0, 0.5, 0.0};
        obj_b.packed.positions = {
            1.0f, 0.5f, 0.0f,  1.0f, 0.5f, 1.0f,  0.0f, 0.5f, 1.0f,
            0.0f, 0.5f, 0.0f,  1.0f, 0.5f, 0.0f,  0.0f, 0.5f, 1.0f,
        };
        const auto cmp_moved = compare_snapshots(snapshot_scene({obj_a}, "a"), snapshot_scene({obj_b}, "b"));
        REQUIRE(cmp_moved.modified.size() == 1);
        CHECK(cmp_moved.modified[0].position_diff > 0.49);
        CHECK(cmp_moved.modified[0].geometry_changed == false);
    }

    std::filesystem::remove_all(tmp, ec);
}

TEST_CASE("Scene comparison binds UVs and material names to oriented faces", "[verify][compare]") {
    using namespace btk::verify;
    auto obj = make_quad_object("Deck", {}, 0, 5, 0, 0, 5);
    auto& mesh = obj.packed;
    mesh.uvs = {0,0, 1,0, 0,1, 1,0, 1,1, 0,1};
    mesh.tri_material_id = {1, 2};
    mesh.material_names_by_id = {{1, "Edge"}, {2, "Top"}};
    const auto ref = snapshot_scene({obj});
    mesh.tri_material_id = {8, 9};
    mesh.material_names_by_id = {{8, "Edge"}, {9, "Top"}};
    std::rotate(mesh.positions.begin(), mesh.positions.begin() + 9, mesh.positions.end());
    std::rotate(mesh.uvs.begin(), mesh.uvs.begin() + 6, mesh.uvs.end());
    std::swap(mesh.tri_material_id[0], mesh.tri_material_id[1]);
    std::rotate(mesh.positions.begin(), mesh.positions.begin() + 3, mesh.positions.begin() + 9);
    std::rotate(mesh.uvs.begin(), mesh.uvs.begin() + 2, mesh.uvs.begin() + 6);
    REQUIRE(compare_snapshots(ref, snapshot_scene({obj})).identical);
    SECTION("material swapped") {
        std::swap(mesh.tri_material_id[0], mesh.tri_material_id[1]);
    }
    SECTION("UV shifted") {
        mesh.uvs[1] += 0.1f;
    }
    const auto rep = compare_snapshots(ref, snapshot_scene({obj}));
    REQUIRE_FALSE(rep.identical);
    REQUIRE(rep.modified.size() == 1);
    CHECK_FALSE(rep.modified.front().geometry_changed);
    CHECK(rep.modified.front().surface_changed);
}

TEST_CASE("Overlooks need an early, unblocked stock view of a lower entrance", "[design]") {
    using namespace btk::verify;
    TrackCameraSample sample;
    sample.position = {0, 10, 0};
    sample.frame = 1;
    CameraOcclusion4WayOptions opts;
    opts.destinations = {{"Lower", {10, 2, 0}, 200}, {"Soon", {10, 2, 0}, 30},
                         {"Away", {100, 2, 0}, 300}, {"Upper", {10, 12, 0}, 500}};
    auto floor = make_quad_object("Landing", {}, -50, 50, 0, -50, 50);
    auto report = analyze_camera_occlusion_4way({floor}, {sample}, opts);
    REQUIRE(report.overlooks.size() == 1);
    CHECK(report.overlooks.front().target.area == "Lower");
    CHECK(report.overlooks.front().frame == 1);
    CHECK(report.to_json().find("Lower") != std::string::npos);
    auto roof = make_quad_object("Roof", {}, -50, 50, 7, -50, 50);
    CHECK(analyze_camera_occlusion_4way({floor, roof}, {sample}, opts).overlooks.empty());
}

TEST_CASE("Model findings retain legacy name bytes and identify invalid bounds", "[models]") {
    auto obj = make_quad_object("A\xe4", {}, 0, 2, 0, 0, 2);
    obj.packed.bbox_max.y = std::numeric_limits<double>::infinity();
    auto report = btk::verify::inspect_models({obj});
    CHECK(report.failures == 1);
    const auto doc = btk::core::JsonDoc::parse(report.json);
    auto finding = yyjson_arr_get_first(yyjson_obj_get(doc.root(), "findings"));
    CHECK(btk::core::json_str(finding, "object_bytes_hex") == "41e4");
    CHECK(btk::core::json_str(finding, "kind") == "invalid_bounds");
    CHECK(yyjson_is_null(yyjson_arr_get(yyjson_obj_get(finding, "position"), 1)));
    obj.name = "护栏";
    CHECK(btk::verify::inspect_models({obj}).json.find(obj.name) != std::string::npos);
}

TEST_CASE("Model checks distinguish planar panels from new holes, missing pieces and lost UVs", "[models]") {
    using namespace btk::verify;
    using btk::core::Vec3d;
    auto panel = make_quad_object("Panel", {}, 0, 2, 0, 0, 2);
    auto& g = panel.packed;
    g.uvs = {0,0, 1,0, 1,1, 0,0, 1,1, 0,1};
    CHECK(inspect_models({panel}).status == "passed");
    std::vector original{panel};
    g.uvs.assign(12,0);
    CHECK(inspect_models({panel},&original).json.find("lost_uv_mapping") != std::string::npos);
    auto missing = inspect_models({},&original);
    CHECK(missing.status == "failed");
    CHECK(missing.json.find("missing_or_hidden") != std::string::npos);
    Vec3d a{0,0,0}, b{1,0,0}, c{0,1,0}, d{0,0,1};
    std::vector<btk::core::Triangle> faces;
    for(auto t : {std::array{a,b,c},std::array{a,d,b},std::array{b,d,c},std::array{c,d,a}}) {
        btk::core::Triangle tri;
        tri.points=t;
        faces.push_back(tri);
    }
    original[0].packed=btk::core::pack_triangles(faces);
    CHECK(inspect_models(original,&original).status == "passed");
    faces.pop_back();
    g=btk::core::pack_triangles(faces);
    auto hole=inspect_models({panel},&original);
    CHECK(hole.status=="failed");
    CHECK(hole.json.find("opened_solid")!=std::string::npos);
    CHECK(hole.json.find("lost_surface")!=std::string::npos);
    auto ambiguous=inspect_models({panel,panel},&original);
    CHECK(ambiguous.status=="unavailable");
    CHECK(ambiguous.json.find("ambiguous_name")!=std::string::npos);
    std::vector<btk::extract::SceneObject> pieces(5,original.front());
    pieces.back()=panel;
    for(size_t i=0;i<pieces.size();++i)pieces[i].name="Gate_"+std::to_string(i);
    CHECK(inspect_models(pieces).json.find("incomplete_instance")!=std::string::npos);
}

TEST_CASE("Recorded mechanism sweeps cover between-tick translation, rotation and missing observations", "[models]") {
    using btk::verify::inspect_penetration;
    auto slab = make_quad_object("Lift", {}, -4, 4, 10, -4, 4);
    slab.bind[13] = 10;
    auto dir = std::filesystem::temp_directory_path() / "btk_test_mechanism_sweep";
    std::filesystem::create_directories(dir);
    auto path = dir / "motion.csv";
    auto run = [&](int y0, int y1, int last = 2, bool rotate = false, int id = 2) {
        std::ofstream out(path);
        out << "frame,id,name,m0,m1,m2,m3,m4,m5,m6,m7,m8,m9,m10,m11,m12,m13,m14,m15\n";
        for (int f : {1, last}) {
            out << f << ",1,\"Ball_Wood\",1,0,0,0,0,1,0,0,0,0,1,0,3,0,0,1\n";
            double c = rotate ? .5 : 1., s = rotate ? (f == 1 ? -.8660254 : .8660254) : 0.;
            out << f << "," << (f == 1 ? 2 : id) << ",\"Lift\"," << c << ',' << s << ",0,0,"
                << -s << ',' << c << ",0,0,0,0,1,0,0," << (f == 1 ? y0 : y1) << ",0,1\n";
        }
        out.close();
        return inspect_penetration({slab}, path, {"Lift"});
    };
    std::ofstream(dir / "replay.log") << "[ToolkitProbe] physicalize 0 2 true true Lift\n";
    CHECK(run(-4, -2).status == "passed");
    CHECK(run(-40, -35).status == "review");
    CHECK(run(-2, -2).status == "review");
    auto swept = run(-4, 4);
    CHECK(swept.status == "failed");
    CHECK(swept.json.find("1.5") != std::string::npos);
    CHECK(run(0, 0, 2, true).failures == 1);
    CHECK(run(-4, 4, 3).status == "unavailable");
    CHECK(run(-4, 4, 2, false, 3).status == "unavailable");
    CHECK(inspect_penetration({slab}, path, {"Absent"}).status == "unavailable");
    CHECK_THROWS(inspect_penetration({slab}, path, {}, 2., 2.));
    std::ofstream(dir / "replay.log") << "[ToolkitProbe] physicalize 0 3 true true Lift\n";
    CHECK(run(-4, -2).status == "review");
    slab.bind[0] = 2;
    CHECK(run(-4, 4).status == "unavailable");
    std::filesystem::remove_all(dir);
}

TEST_CASE("Script comparison follows owner slots and decoded binding values", "[compare][scripts]") {
    using namespace btk::verify;
    auto fixture = [](int offset, int delay, std::string target) {
        auto parse = [&](std::string s) {
            for (auto& c : s) if (c >= 'A' && c <= 'D') c = char('1' + (c - 'A') + offset);
            return btk::core::JsonDoc::parse(s);
        };
        auto graph = parse(R"({
            "root_behavior_id":A,"reference_validation":{"broken_count":0},"nodes":[
            {"object_id":A,"name":"gate","kind":"behavior","owner_behavior_id":0,"owner_slot_index":-1,"owner_slot_kind":0},
            {"object_id":B,"kind":"behavior","owner_behavior_id":A,"owner_slot_index":0,"owner_slot_kind":7},
            {"object_id":C,"kind":"link","owner_behavior_id":A,"owner_slot_index":0,"owner_slot_kind":8}],
            "control_edges":[{"link_id":C,"source":{"object_id":A},"target":{"object_id":B},
                "initial_activation_delay":75,"activation_delay":)" + std::to_string(delay) + R"(}],"data_edges":[]})");
        auto view = parse(R"json({"graphs":[{"id":A,"inputs":[],"nodes":[{"id":B,"prototype":"physicalize",
            "uses":[],"inputs":[{"name":"(target)","type":"entity","source":"gate#A.target (local = #D ()json"
            + target + R"json())"}]}]}]})json");
        return ScriptSnapshot{{"gate", script_fields(graph.root(), view.root())}};
    };
    auto a = fixture(0, 75, "lift");
    CompareReport report;
    compare_scripts(report, a, fixture(4, 75, "lift"));
    CHECK(report.identical);
    compare_scripts(report, a, fixture(0, 76, "wheel"));
    CHECK_FALSE(report.identical);
    REQUIRE(report.semantic_changes.size() == 2);
    CHECK(report.to_json().find("activation_delay") != std::string::npos);
    CHECK(report.to_json().find("wheel") != std::string::npos);
    CompareReport removed;
    compare_scripts(removed, a, {});
    REQUIRE(removed.semantic_changes.size() == 1);
    CHECK(removed.semantic_changes.front().field == "script");
    auto panel = make_quad_object("deck", {"Phys_Floors"}, 0, 2, 0, 0, 2);
    auto before = snapshot_scene({panel});
    panel.groups.clear();
    auto diff = compare_snapshots(before, snapshot_scene({panel}));
    REQUIRE(diff.semantic_changes.size() == 1);
    CHECK(diff.semantic_changes.front().scope == "physics_groups");
    CHECK_FALSE(diff.scripts_unchecked.empty());
}
