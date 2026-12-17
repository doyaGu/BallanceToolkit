#include <catch2/catch_test_macros.hpp>

#include "btk/core/embedded_assets.hpp"
#include "btk/core/json_util.hpp"
#include "btk/core/process.hpp"
#include "btk/core/project.hpp"
#include "btk/extract/scene.hpp"
#include "btk/route/layout.hpp"
#include "btk/runtime/control.hpp"
#include "btk/verify/camera_occlusion.hpp"
#include "btk/verify/geometry.hpp"
#include "btk/verify/report.hpp"
#include "btk/verify/specialized.hpp"
#include "btk/verify/suites.hpp"
#include "btk/verify/traces.hpp"

#include <chrono>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <vector>

namespace {

std::filesystem::path make_temp_dir(std::string_view tag) {
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                        std::chrono::steady_clock::now().time_since_epoch())
                        .count();
    std::filesystem::path p = std::filesystem::temp_directory_path() /
                              ("btk_p2_verify_" + std::string(tag) + "_" + std::to_string(ns));
    std::filesystem::create_directories(p);
    return p;
}

struct DirGuard {
    std::filesystem::path dir;
    ~DirGuard() {
        std::error_code ec;
        std::filesystem::remove_all(dir, ec);
    }
};

void write_file(const std::filesystem::path& p, std::string_view content) {
    if (p.has_parent_path()) std::filesystem::create_directories(p.parent_path());
    std::ofstream out(p, std::ios::binary);
    out.write(content.data(), static_cast<std::streamsize>(content.size()));
}

btk::core::ProcessResult run_cli(const std::vector<std::string>& args) {
    std::vector<std::string> argv;
    argv.emplace_back(BTK_BIN);
    argv.insert(argv.end(), args.begin(), args.end());
    btk::core::ProcessOptions opts;
    return btk::core::run_process(argv, opts);
}

btk::extract::SceneObject make_quad_object(
    std::string name,
    std::vector<std::string> groups,
    float x0, float x1, float y, float z0, float z1) {
    btk::extract::SceneObject obj;
    obj.name = std::move(name);
    obj.groups = std::move(groups);
    obj.visible = true;
    obj.at = {(x0 + x1) * 0.5, y, (z0 + z1) * 0.5};
    obj.packed.positions = {
        x0, y, z0, x0, y, z1, x1, y, z0,
        x1, y, z0, x0, y, z1, x1, y, z1,
    };
    obj.packed.bbox_min = {x0, y, z0};
    obj.packed.bbox_max = {x1, y, z1};
    return obj;
}

} // namespace

TEST_CASE("verify::check_resources parity: provenance, SHA-256, native dynamics, and status rollup", "[phase2][verify][resources]") {
    const auto tmp = make_temp_dir("resources");
    DirGuard guard{tmp};

    // 1. Missing resources.json -> unavailable
    CHECK(btk::verify::check_resources(tmp).status == "unavailable");

    // 2. native_assets=false without findings -> review
    write_file(tmp / "resources.json", R"({"schema_version":1,"native_assets":false,"resources":{},"instances":[]})");
    CHECK(btk::verify::check_resources(tmp).status == "review");

    // 3. native_assets=true, native==null -> failed ("missing native provenance")
    write_file(tmp / "resources.json",
               R"({"schema_version":1,"native_assets":true,"resources":{"Box":{"native":null}},"instances":[]})");
    {
        const auto rep = btk::verify::check_resources(tmp);
        CHECK(rep.status == "failed");
        REQUIRE(!rep.findings.empty());
        CHECK(rep.findings[0].kind == "missing native provenance");
        CHECK(rep.findings[0].resource == "Box");
    }

    // 4. Full valid catalog resource export + game_dir SHA-256 -> passed, and source/asset mutation -> failed
    auto cat_txt = btk::core::load_asset_text("data/resource_catalog.json");
    REQUIRE(cat_txt.has_value());
    auto cdoc = btk::core::JsonDoc::parse(*cat_txt);
    yyjson_val* cat_res = yyjson_obj_get(cdoc.root(), "resources");
    REQUIRE(cat_res != nullptr);
    yyjson_val* box_desc = yyjson_obj_get(cat_res, "Box");
    REQUIRE(box_desc != nullptr);

    const std::string desc_sha = btk::core::canonical_json_sha256(box_desc);
    const auto proj = tmp / "proj";
    const auto game = tmp / "game";
    std::filesystem::create_directories(proj);
    std::filesystem::create_directories(game);

    // Build expected assets and sources from catalog description
    btk::core::JsonMutDoc rdoc;
    yyjson_mut_val* rroot = yyjson_mut_obj(rdoc.get());
    yyjson_mut_doc_set_root(rdoc.get(), rroot);
    yyjson_mut_obj_add_int(rdoc.get(), rroot, "schema_version", 1);
    yyjson_mut_obj_add_bool(rdoc.get(), rroot, "native_assets", true);
    yyjson_mut_val* res_obj = yyjson_mut_obj(rdoc.get());
    yyjson_mut_val* box_entry = yyjson_mut_obj(rdoc.get());
    yyjson_mut_val* nat_obj = yyjson_mut_obj(rdoc.get());
    yyjson_mut_obj_add_strcpy(rdoc.get(), nat_obj, "description_sha256", desc_sha.c_str());

    yyjson_mut_val* assets_obj = yyjson_mut_obj(rdoc.get());
    yyjson_mut_val* sources_obj = yyjson_mut_obj(rdoc.get());
    yyjson_val* parts = yyjson_obj_get(box_desc, "parts");
    REQUIRE(parts != nullptr);
    std::size_t pi = 0, pm = 0;
    yyjson_val* pv = nullptr;
    std::string first_source_rel;
    yyjson_arr_foreach(parts, pi, pm, pv) {
        const std::string pname(btk::core::json_str(pv, "name").value());
        for (const char* suf : {".obj", ".mtl"}) {
            const std::string fn = pname + suf;
            write_file(proj / fn, std::string("synthetic ") + fn + "\n");
            const std::string h = btk::core::sha256_file(proj / fn);
            yyjson_mut_obj_add(assets_obj, yyjson_mut_strcpy(rdoc.get(), fn.c_str()),
                               yyjson_mut_strcpy(rdoc.get(), h.c_str()));
        }
        if (yyjson_val* ext = yyjson_obj_get(pv, "extract")) {
            if (auto sf = btk::core::json_str(ext, "file")) {
                first_source_rel = std::string(*sf);
                write_file(game / first_source_rel, "synthetic nmo source bytes\n");
                const std::string sh = btk::core::sha256_file(game / first_source_rel);
                yyjson_mut_obj_add(sources_obj, yyjson_mut_strcpy(rdoc.get(), first_source_rel.c_str()),
                                   yyjson_mut_strcpy(rdoc.get(), sh.c_str()));
            }
        }
    }
    if (yyjson_val* rt = yyjson_obj_get(box_desc, "runtime"); rt && yyjson_is_obj(rt)) {
        auto add_rt_source = [&](std::string_view rel_sv) {
            const std::string rel(rel_sv);
            if (!std::filesystem::exists(game / rel)) {
                write_file(game / rel, "synthetic runtime source bytes\n");
            }
            if (!yyjson_mut_obj_get(sources_obj, rel.c_str())) {
                const std::string sh = btk::core::sha256_file(game / rel);
                yyjson_mut_obj_add(sources_obj, yyjson_mut_strcpy(rdoc.get(), rel.c_str()),
                                   yyjson_mut_strcpy(rdoc.get(), sh.c_str()));
            }
        };
        if (auto tpl = btk::core::json_str(rt, "template")) add_rt_source(*tpl);
        if (yyjson_val* deps = yyjson_obj_get(rt, "dependencies"); deps && yyjson_is_arr(deps)) {
            std::size_t di = 0, dm = 0;
            yyjson_val* dv = nullptr;
            yyjson_arr_foreach(deps, di, dm, dv) {
                if (yyjson_is_str(dv)) {
                    add_rt_source(std::string_view(yyjson_get_str(dv), yyjson_get_len(dv)));
                }
            }
        }
    }
    yyjson_mut_obj_add_val(rdoc.get(), nat_obj, "assets", assets_obj);
    yyjson_mut_obj_add_val(rdoc.get(), nat_obj, "sources", sources_obj);
    yyjson_mut_obj_add_val(rdoc.get(), box_entry, "native", nat_obj);
    yyjson_mut_obj_add_val(rdoc.get(), res_obj, "Box", box_entry);
    yyjson_mut_obj_add_val(rdoc.get(), rroot, "resources", res_obj);
    yyjson_mut_obj_add_val(rdoc.get(), rroot, "instances", yyjson_mut_arr(rdoc.get()));
    write_file(proj / "resources.json", rdoc.dump(true));

    // Without game_dir -> review; with matching game_dir -> passed
    CHECK(btk::verify::check_resources(proj).status == "review");
    {
        const auto rep = btk::verify::check_resources(proj, game);
        CHECK(rep.status == "passed");
        CHECK(rep.native_sources_checked);
        CHECK(rep.resource_count == 1);
    }

    // Mutate game source file -> failed
    REQUIRE(!first_source_rel.empty());
    write_file(game / first_source_rel, "tampered source\n");
    {
        const auto rep = btk::verify::check_resources(proj, game);
        CHECK(rep.status == "failed");
        REQUIRE(!rep.findings.empty());
        CHECK(rep.findings[0].kind == "native source changed or missing");
    }

    // Restore game source, add runtime_variant instance without native_dynamics.json -> failed
    write_file(game / first_source_rel, "synthetic nmo source bytes\n");
    write_file(proj / "resources.json",
               R"({"schema_version":1,"native_assets":true,"resources":{},"instances":[{"id":"m1","resource":"Hinge","runtime_variant":"Var_01","components":[{"part":"Arm","status":"ok"}]}]})");
    {
        const auto rep = btk::verify::check_resources(proj, game);
        CHECK(rep.status == "failed");
        CHECK(rep.findings.back().kind == "missing native dynamics bundle");
    }

    // Add native_dynamics.json with valid files & sources -> passed; tamper source -> failed
    write_file(proj / "3D Entities/PH/Var_01.nmo", "variant bytes");
    write_file(game / "3D Entities/PH/Hinge.nmo", "template bytes");
    const std::string vsha = btk::core::sha256_file(proj / "3D Entities/PH/Var_01.nmo");
    const std::string tsha = btk::core::sha256_file(game / "3D Entities/PH/Hinge.nmo");
    write_file(proj / "native_dynamics.json",
               "{\"schema_version\":1,\"files\":{\"3D Entities/PH/Var_01.nmo\":\"" + vsha +
               "\"},\"sources\":{\"3D Entities/PH/Hinge.nmo\":\"" + tsha + "\"}}");
    CHECK(btk::verify::check_resources(proj, game).status == "passed");
    write_file(game / "3D Entities/PH/Hinge.nmo", "modified template");
    {
        const auto rep = btk::verify::check_resources(proj, game);
        CHECK(rep.status == "failed");
        CHECK(rep.findings.back().kind == "native dynamics source changed");
    }

    // Missing component status -> failed
    write_file(proj / "resources.json",
               R"({"schema_version":1,"native_assets":true,"resources":{},"instances":[{"id":"m1","resource":"Hinge","components":[{"part":"Arm","status":"missing"}]}]})");
    {
        const auto rep = btk::verify::check_resources(proj, game);
        CHECK(rep.status == "failed");
        CHECK(rep.findings[0].kind == "missing component");
        CHECK(rep.findings[0].part == "Arm");
    }
}

TEST_CASE("verify::format_steer_points_json & stage_native_dynamics preserve hints and dependencies", "[phase2][verify][play]") {
    auto doc = btk::core::JsonDoc::parse(R"([
        [0, 0],
        [10.5, -20.25, 1.5, "precision"],
        [20, -20, null, "rush"],
        [30, -20, 2.0, 45, "Elev_01", 30, -20, 3.0]
    ])");
    const std::string text = btk::verify::format_steer_points_json(doc.root());
    CHECK(text == "0,0;10.5,-20.25,1.5,precision;20,-20,,rush;30,-20,2,45,Elev_01,30,-20,3");

    const auto tmp = make_temp_dir("stage_nd");
    DirGuard guard{tmp};
    const auto src = tmp / "src";
    const auto dst = tmp / "dst";
    write_file(src / "3D Entities/Levelinit.nmo", "init-bytes");
    write_file(src / "3D Entities/PH/Var_01.nmo", "ph-bytes");
    write_file(src / "native_dynamics.json",
               R"({"schema_version":1,"files":{"3D Entities/Levelinit.nmo":"a","3D Entities/PH/Var_01.nmo":"b"}})");

    btk::verify::stage_native_dynamics(src, dst);
    CHECK(std::filesystem::is_regular_file(dst / "native_dynamics.json"));
    CHECK(std::filesystem::is_regular_file(dst / "3D Entities/Levelinit.nmo"));
    CHECK(std::filesystem::is_regular_file(dst / "3D Entities/PH/Var_01.nmo"));

    std::filesystem::remove(src / "3D Entities/PH/Var_01.nmo");
    REQUIRE_THROWS(btk::verify::stage_native_dynamics(src, dst));
}

TEST_CASE("verify::fuzz_anti_cheese invariants (all 4 kinds) and cheese_witnesses JSON", "[phase2][verify][fuzz]") {
    // 1. Derive invariants from synthetic gameplay_semantics.json & routes_witness.json
    auto sem = btk::core::JsonDoc::parse(R"({
        "rooms": [{
            "entity_id": "room_1",
            "sector": 1,
            "tiles": [
                {"local_id": "t0", "center": [0.0, 0.0, 0.0]},
                {"local_id": "t1", "center": [10.0, 0.0, 0.0]}
            ],
            "boxes": [{"native_name": "P_Box_MF001", "spawn_position": [0.0, 1.0, 0.0]}],
            "blocked_box_pushes": [{"from_tile": "t0", "to_tile": "t1"}]
        }],
        "checkpoints": [{"sector_before": 1}, {"sector_before": 2}]
    })");
    auto wit = btk::core::JsonDoc::parse(R"({
        "probes": [
            {
                "probe_id": "decoy_a",
                "role": "decoy_deadend",
                "forbidden_sections": [
                    {"section_id": "wall_plane", "center": [25.0, 0.0, 0.0], "normal": [1.0, 0.0, 0.0], "half_width": 4.0},
                    {"center": [40.0, 2.0, 0.0], "half_width": 3.0, "half_height": 2.0}
                ]
            },
            {
                "probe_id": "main_1",
                "role": "main",
                "forbidden_sections": [{"center": [99.0, 0.0, 0.0]}]
            }
        ]
    })");

    const auto invs = btk::verify::derive_anti_cheese_invariants(sem.root(), wit.root(), 1);
    REQUIRE(invs.size() == 4);
    CHECK(invs[0].kind == "blocked_push");
    CHECK(invs[1].kind == "early_finish");
    CHECK(invs[1].min_checkpoints == 2);
    CHECK(invs[2].kind == "forbidden_section");
    CHECK(invs[3].kind == "forbidden_zone");

    // 2. Evaluate forbidden_zone (including grounded_only & death suppression)
    {
        btk::verify::AntiCheeseInvariant zone = invs[3];
        btk::runtime::State air;
        air.frame = 50;
        air.ball = "Wood";
        air.at = {40.0, 2.0, 0.0};
        CHECK(btk::verify::evaluate_invariant_breach(zone, air).has_value());
        CHECK_FALSE(btk::verify::evaluate_invariant_breach(zone, air, nullptr, true).has_value());
        air.grounded = btk::core::Vec3d{0.0, 1.0, 0.0};
        CHECK(btk::verify::evaluate_invariant_breach(zone, air, nullptr, true).has_value());
        air.deaths = 1;
        CHECK_FALSE(btk::verify::evaluate_invariant_breach(zone, air).has_value());
    }

    // 3. Evaluate forbidden_section
    {
        btk::verify::AntiCheeseInvariant sec = invs[2];
        btk::runtime::State prev, cur;
        prev.frame = 100;
        prev.ball = "Wood";
        prev.at = {24.0, 1.0, 0.0};
        cur.frame = 101;
        cur.ball = "Wood";
        cur.at = {26.0, 1.0, 0.0};
        const auto hit = btk::verify::evaluate_invariant_breach(sec, cur, &prev);
        REQUIRE(hit.has_value());
        CHECK(hit->kind == "forbidden_section");
        CHECK(hit->frame == 101);
        CHECK(hit->direction == 1);

        // Outside half_width -> no breach
        prev.at.z = 10.0;
        cur.at.z = 10.0;
        CHECK_FALSE(btk::verify::evaluate_invariant_breach(sec, cur, &prev).has_value());
    }

    // 4. Evaluate blocked_push (directed seam crossing vs reverse crossing)
    {
        btk::verify::AntiCheeseInvariant push = invs[0];
        btk::runtime::State prev, cur;
        prev.frame = 200;
        prev.ball = "Stone";
        prev.bodies_decoded = true;
        prev.bodies_cache = std::map<int, btk::runtime::BodyState>{{7, {"P_Box_MF001", {4.0, 0.0, 0.0}}}};
        cur.frame = 201;
        cur.ball = "Stone";
        cur.bodies_decoded = true;
        cur.bodies_cache = std::map<int, btk::runtime::BodyState>{{7, {"P_Box_MF001", {6.0, 0.0, 0.0}}}};

        const auto hit = btk::verify::evaluate_invariant_breach(push, cur, &prev, false, 7);
        REQUIRE(hit.has_value());
        CHECK(hit->kind == "blocked_push");
        CHECK(hit->body == "P_Box_MF001");

        // Reverse direction (from target -> from_target) must NOT trigger
        CHECK_FALSE(btk::verify::evaluate_invariant_breach(push, prev, &cur, false, 7).has_value());
    }

    // 5. Evaluate early_finish
    {
        btk::verify::AntiCheeseInvariant ef = invs[1];
        btk::runtime::State st;
        st.frame = 400;
        st.ball = "Wood";
        st.finished = true;
        st.checkpoints = 1;
        const auto hit = btk::verify::evaluate_invariant_breach(ef, st);
        REQUIRE(hit.has_value());
        CHECK(hit->kind == "early_finish");
        st.checkpoints = 2;
        CHECK_FALSE(btk::verify::evaluate_invariant_breach(ef, st).has_value());
    }

    // 6. FuzzReport::to_json serializes full cheese_witnesses array
    btk::verify::FuzzReport rep;
    rep.status = "failed";
    rep.verdict = "BREACHED";
    rep.seed = 42;
    rep.trials_run = 8;
    rep.episodes_completed = 3;
    btk::verify::FuzzWitness w;
    w.trial_index = 2;
    w.invariant_id = "witness/decoy_a/forbidden_1";
    w.kind = "forbidden_section";
    w.frame = 315;
    w.finish_frame = 315;
    w.checkpoints_hit = 0;
    w.replay_confirmed = true;
    w.position = {25.0, 1.0, 0.0};
    w.ball = "Wood";
    w.commands = {"step 35 1", "steer 60 0 25,0"};
    rep.cheese_witnesses.push_back(w);

    auto jdoc = btk::core::JsonDoc::parse(rep.to_json(true));
    yyjson_val* arr = yyjson_obj_get(jdoc.root(), "cheese_witnesses");
    REQUIRE(arr != nullptr);
    REQUIRE(yyjson_arr_size(arr) == 1);
    yyjson_val* w0 = yyjson_arr_get(arr, 0);
    CHECK(btk::core::json_str(w0, "invariant_id") == "witness/decoy_a/forbidden_1");
    CHECK(btk::core::json_str(w0, "kind") == "forbidden_section");
    CHECK(btk::core::json_int(w0, "frame") == 315);
    CHECK(btk::core::json_str(w0, "ball") == "Wood");
    CHECK(yyjson_arr_size(yyjson_obj_get(w0, "position")) == 3);
    CHECK(yyjson_arr_size(yyjson_obj_get(w0, "commands")) == 2);
}

TEST_CASE("verify::camera_occlusion JSON emits primary_occluder and blocked for timeline.html", "[phase2][verify][camera]") {
    const auto floor = make_quad_object("Floor_01", {"Phys_Floors"}, 0, 20, 0.0f, 0, 20);
    const auto roof = make_quad_object("Ceiling_Blocker", {"Phys_Floors"}, -40, 60, 10.0f, -40, 60);
    const auto cam4 = btk::verify::analyze_camera_occlusion_4way(
        {floor, roof},
        {btk::verify::TrackCameraSample{{10.0, 0.0, 10.0}, "frame 420", "c1", std::nullopt, 0.0}});
    REQUIRE(cam4.blind_spots == 1);

    const std::string cam_json = cam4.to_json(false);
    auto doc = btk::core::JsonDoc::parse(cam_json);
    yyjson_val* findings = yyjson_obj_get(doc.root(), "findings");
    REQUIRE(findings != nullptr);
    REQUIRE(yyjson_arr_size(findings) == 1);
    yyjson_val* f0 = yyjson_arr_get(findings, 0);
    CHECK(btk::core::json_str(f0, "primary_occluder") == "Ceiling_Blocker");
    yyjson_val* blocked = yyjson_obj_get(f0, "blocked");
    REQUIRE(blocked != nullptr);
    REQUIRE(yyjson_arr_size(blocked) == 4);
    CHECK(std::string_view(yyjson_get_str(yyjson_arr_get(blocked, 0))) == "+X");
    CHECK(std::string_view(yyjson_get_str(yyjson_arr_get(blocked, 1))) == "+Z");
    CHECK(std::string_view(yyjson_get_str(yyjson_arr_get(blocked, 2))) == "-X");
    CHECK(std::string_view(yyjson_get_str(yyjson_arr_get(blocked, 3))) == "-Z");

    // Verify PacingReport::to_json round-trips primary_occluder -> objects & blocked -> blocked for timeline.html
    const auto tmp = make_temp_dir("cam_timeline");
    DirGuard guard{tmp};
    const auto scsv = tmp / "steer.csv";
    write_file(scsv, "frame,x,y,z,object_id,object_name,keys\n420,10,2,10,1,Ball_Wood,1\n421,11,2,10,1,Ball_Wood,1\n");
    btk::verify::PacingOptions popts;
    popts.camera_json = cam_json;
    const auto prep = btk::verify::inspect_trace(scsv, popts);
    auto pdoc = btk::core::JsonDoc::parse(prep.to_json(false));
    yyjson_val* pf0 = yyjson_arr_get(yyjson_obj_get(yyjson_obj_get(pdoc.root(), "camera"), "findings"), 0);
    REQUIRE(pf0 != nullptr);
    CHECK(btk::core::json_int(pf0, "frame") == 420);
    CHECK(yyjson_arr_size(yyjson_obj_get(pf0, "blocked")) == 4);
    REQUIRE(yyjson_arr_size(yyjson_obj_get(pf0, "objects")) == 1);
    CHECK(std::string_view(yyjson_get_str(yyjson_arr_get(yyjson_obj_get(pf0, "objects"), 0))) == "Ceiling_Blocker");
}

TEST_CASE("verify::verify_level emits all gates, dependencies, and status rollup on synthetic project", "[phase2][verify][gates]") {
    const auto tmp = make_temp_dir("verify_gates");
    DirGuard guard{tmp};
    const auto built = tmp / "built";

    auto rdoc = btk::core::JsonDoc::parse(R"({
        "schema_version": 1,
        "name": "SyntheticVerify",
        "start": {"x": 0, "y": 0, "z": 0, "heading": "+x"},
        "sectors": [[
            {"road": 40}
        ]]
    })");
    btk::route::BuildRouteOptions bopts;
    bopts.name = "SyntheticVerify";
    const auto bres = btk::route::build_route_doc(rdoc.root(), built, bopts);
    REQUIRE(bres.exit_code == 0);

    btk::verify::VerifyLevelOptions vopts;
    vopts.work_dir = tmp / "work";
    const auto rep = btk::verify::verify_level(built, vopts);

    auto find_gate = [&](std::string_view id) -> const btk::verify::VerifyGateResult* {
        for (const auto& g : rep.gates) {
            if (g.gate_id == id) return &g;
        }
        return nullptr;
    };

    for (const char* expected_gate : {
             "build", "resources", "scene_load", "geometry", "shadow_geometry",
             "surfaces", "design", "connections", "finish_balloon", "scenery",
             "mechanisms", "clearance", "camera_occlusion", "play",
             "gameplay", "mechanism_motion", "landings"}) {
        INFO("Checking gate: " << expected_gate);
        CHECK(find_gate(expected_gate) != nullptr);
    }

    CHECK(find_gate("build")->status == "passed");
    CHECK(find_gate("resources")->status == "review"); // native_assets == false & no game dir
    CHECK(find_gate("connections")->status == "passed");
    CHECK(find_gate("finish_balloon")->status == "passed");
    CHECK(find_gate("clearance")->status == "passed");
    CHECK(find_gate("play")->status == "skipped");
    CHECK(rep.status == "review");

    // Dependency ordering: if resources fails, run_play=true skips play rather than attempting execution
    write_file(built / "resources.json",
               R"({"schema_version":1,"native_assets":true,"resources":{"Box":{"native":null}},"instances":[]})");
    vopts.run_play = true;
    vopts.game = tmp / "dummy_game";
    std::filesystem::create_directories(*vopts.game);
    const auto rep_blocked = btk::verify::verify_level(built, vopts);
    CHECK(rep_blocked.status == "failed");
    const btk::verify::VerifyGateResult* play_gate = nullptr;
    for (const auto& g : rep_blocked.gates) {
        if (g.gate_id == "play" || g.gate_id == "autoplay_solve") play_gate = &g;
    }
    REQUIRE(play_gate != nullptr);
    CHECK(play_gate->status == "skipped");
}

TEST_CASE("runtime::supports_checkpoint_pool caches false and specialized guards empty executable", "[phase2][runtime][specialized]") {
    const auto tmp = make_temp_dir("pool_cache");
    DirGuard guard{tmp};

    // 1. Dummy executable that always returns invalid/unsupported reply -> cached as false
    btk::runtime::clear_capability_cache();
    const auto dummy_exe = tmp / "nonexistent_nmo_bin";
    btk::core::Nmo bad_nmo(dummy_exe.string(), false);

    CHECK_FALSE(btk::runtime::supports_checkpoint_pool(bad_nmo));
    // Even if an executable suddenly appeared at that path, cached false must persist until cleared
    write_file(dummy_exe, "#!/bin/sh\necho '{\"id\":999,\"ok\":false}'\n");
    std::filesystem::permissions(
        dummy_exe,
        std::filesystem::perms::owner_exec | std::filesystem::perms::owner_read | std::filesystem::perms::owner_write);
    CHECK_FALSE(btk::runtime::supports_checkpoint_pool(bad_nmo));
    btk::runtime::clear_capability_cache();
    // After clearing cache, a script returning bad id/ok=false must STILL cache false (no infinite re-probe)
    CHECK_FALSE(btk::runtime::supports_checkpoint_pool(bad_nmo));

    // 2. specialized::run_pool_search_verification guards missing executable cleanly
    btk::core::Nmo missing_nmo((tmp / "nonexistent_pool_nmo").string(), false);
    const auto pool_rep = btk::verify::run_pool_search_verification(
        missing_nmo, tmp, tmp / "missing.nmo", tmp / "pool_verify.json");
    CHECK_FALSE(pool_rep.passed);
    CHECK(pool_rep.executable_sha256.empty());
    CHECK_FALSE(pool_rep.error.empty());
}

TEST_CASE("CLI end-to-end: btk resources, check, verify, and help checks on synthetic project", "[phase2][cli]") {
    const auto tmp = make_temp_dir("cli_e2e");
    DirGuard guard{tmp};

    // Help pages exit 0
    for (const auto& args : std::vector<std::vector<std::string>>{
             {"--help"},
             {"verify", "--help"},
             {"extract", "resources", "--help"},
             {"verify", "fuzz", "--help"},
         }) {
        const auto res = run_cli(args);
        CHECK(res.exit_code == 0);
        CHECK(res.stdout_text.find("btk") != std::string::npos);
    }

    const auto proj = tmp / "proj";
    const auto built = tmp / "built";
    REQUIRE(run_cli({"new", proj.string(), "--name", "SyntheticCli"}).exit_code == 0);
    REQUIRE(run_cli({"build", (proj / "route.json").string(), "-o", built.string(), "--name", "SyntheticCli"}).exit_code == 0);

    // btk extract resources <built> -> passed (with game config) or review (without game config)
    const auto rres = run_cli({"extract", "resources", built.string(), "--json"});
    CHECK(rres.exit_code == 0);
    auto rdoc = btk::core::JsonDoc::parse(rres.stdout_text);
    const auto r_status = btk::core::json_str(rdoc.root(), "status");
    CHECK((r_status == "passed" || r_status == "review"));

    // btk verify <built> --json -> contains full gate list & non-failed rollup status
    const auto vres = run_cli({"verify", built.string(), "--json"});
    auto vdoc = btk::core::JsonDoc::parse(vres.stdout_text);
    const auto v_status = btk::core::json_str(vdoc.root(), "status");
    CHECK((v_status == "passed" || v_status == "review"));
    yyjson_val* gates = yyjson_obj_get(vdoc.root(), "gates");
    REQUIRE(gates != nullptr);
    CHECK(yyjson_arr_size(gates) >= 15);
}
