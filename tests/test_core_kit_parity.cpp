#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "btk/core/config.hpp"
#include "btk/core/gltf.hpp"
#include "btk/core/json_util.hpp"
#include "btk/core/nmo.hpp"
#include "btk/core/obj.hpp"
#include "btk/core/path.hpp"
#include "btk/core/project.hpp"
#include "btk/kit/sculpt.hpp"

#include <array>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#if !defined(_WIN32)
#include <sys/stat.h>
#endif

using Catch::Approx;

namespace {

struct ScopedEnv {
    std::string name;
    bool had_old = false;
    std::string old_val;

    explicit ScopedEnv(std::string n, const std::string* new_val = nullptr)
        : name(std::move(n)) {
        if (const char* cur = std::getenv(name.c_str())) {
            had_old = true;
            old_val = cur;
        }
        if (new_val != nullptr) {
#if defined(_WIN32)
            _putenv_s(name.c_str(), new_val->c_str());
#else
            setenv(name.c_str(), new_val->c_str(), 1);
#endif
        } else {
#if defined(_WIN32)
            _putenv_s(name.c_str(), "");
#else
            unsetenv(name.c_str());
#endif
        }
    }

    ~ScopedEnv() {
#if defined(_WIN32)
        _putenv_s(name.c_str(), had_old ? old_val.c_str() : "");
#else
        if (had_old) setenv(name.c_str(), old_val.c_str(), 1);
        else unsetenv(name.c_str());
#endif
    }
};

std::string read_text(const std::filesystem::path& p) {
    std::ifstream in(p, std::ios::binary);
    REQUIRE(in.good());
    std::ostringstream oss;
    oss << in.rdbuf();
    return oss.str();
}

void write_text(const std::filesystem::path& p, const std::string& content) {
    if (p.has_parent_path()) std::filesystem::create_directories(p.parent_path());
    std::ofstream out(p, std::ios::binary | std::ios::trunc);
    REQUIRE(out.good());
    out << content;
}

} // namespace

TEST_CASE("kit::sculpt validates required dimensions per primitive", "[kit][sculpt]") {
    using namespace btk::kit;

    auto expect_invalid = [](const char* json_str, const char* expected_substr) {
        auto doc = btk::core::JsonDoc::parse(json_str);
        try {
            (void)build_sculpt_from_spec(doc.root());
            FAIL("Expected std::invalid_argument for: " << json_str);
        } catch (const std::invalid_argument& ex) {
            CHECK(std::string(ex.what()).find(expected_substr) != std::string::npos);
        }
    };

    // ring requires y_bottom, y_top, r_in, r_out (must not default to 0.0)
    expect_invalid(R"([{"ring": {"material": "Rail", "y_top": 2, "r_in": 1, "r_out": 2}}])", "ring.y_bottom");
    expect_invalid(R"([{"ring": {"material": "Rail", "y_bottom": 0, "r_in": 1, "r_out": 2}}])", "ring.y_top");
    expect_invalid(R"([{"ring": {"material": "Rail", "y_bottom": 0, "y_top": 2, "r_out": 2}}])", "ring.r_in");
    expect_invalid(R"([{"ring": {"material": "Rail", "y_bottom": 0, "y_top": 2, "r_in": 1}}])", "ring.r_out");
    expect_invalid(R"([{"ring": {"material": "Rail", "y_bottom": 0, "y_top": 2, "r_in": 3, "r_out": 2}}])", "ring_prism");
    expect_invalid(R"([{"ring": {"material": "Rail", "y_bottom": 2, "y_top": 2, "r_in": 1, "r_out": 2}}])", "ring_prism");

    // bipyramid requires radius and half_height
    expect_invalid(R"([{"bipyramid": {"material": "Rail", "center": [0, 0, 0], "half_height": 2}}])", "bipyramid.radius");
    expect_invalid(R"([{"bipyramid": {"material": "Rail", "center": [0, 0, 0], "radius": 2}}])", "bipyramid.half_height");

    // arch requires span_radius and height
    expect_invalid(R"([{"arch": {"material": "Rail", "center": [0, 0, 0], "height": 5}}])", "arch.span_radius");
    expect_invalid(R"([{"arch": {"material": "Rail", "center": [0, 0, 0], "span_radius": 5}}])", "arch.height");

    // tunnel requires half_width
    expect_invalid(R"([{"tunnel": {"material": "Rail", "from": [0, 0, 0], "to": [10, 0, 0]}}])", "tunnel.half_width");

    // cylinder radius array must have 2 finite numbers
    expect_invalid(R"([{"cylinder": {"material": "Rail", "from": [0, 0, 0], "to": [0, 5, 0], "radius": [1]}}])", "cylinder.radius");
    expect_invalid(R"([{"cylinder": {"material": "Rail", "from": [0, 0, 0], "to": [0, 5, 0], "radius": "bad"}}])", "cylinder.radius");

    // Valid sweep and primitives succeed
    auto ok_doc = btk::core::JsonDoc::parse(R"([
        {"ring": {"material": "Rail", "y_bottom": 0, "y_top": 2, "r_in": 1.5, "r_out": 3.0}},
        {"sweep": {"material": "Rail", "spine": [[0, 0, 0], [0, 5, 0]], "profile": [0.5, 0.5]}}
    ])");
    auto mesh = build_sculpt_from_spec(ok_doc.root());
    CHECK(mesh.face_count() > 20);
}

TEST_CASE("core::obj drop_derivable_normals, face extraction, packing, and box ops", "[core][obj]") {
    using namespace btk::core;
    const auto tmp = std::filesystem::temp_directory_path() / "btk_obj_test";
    std::error_code ec;
    std::filesystem::remove_all(tmp, ec);
    std::filesystem::create_directories(tmp, ec);
    REQUIRE(!ec);

    // 1. Box built with MeshBuilder has flat face normals matching CK BuildNormals?
    // Wait: on a shared-corner cube, corners with distinct normals aren't shared across faces,
    // so each corner only belongs to 2 coplanar tris on the same face -> BuildNormals reproduces it!
    MeshBuilder mb;
    mb.add_quad(
        "Floor_Top", {0.0, 1.0, 0.0},
        {{0.0, 0.0, 0.0}, {0.0, 0.0}, std::nullopt},
        {{4.0, 0.0, 0.0}, {1.0, 0.0}, std::nullopt},
        {{4.0, 0.0, 4.0}, {1.0, 1.0}, std::nullopt},
        {{0.0, 0.0, 4.0}, {0.0, 1.0}, std::nullopt});
    const auto quad_path = tmp / "quad.obj";
    mb.write_obj(quad_path);
    REQUIRE(drop_derivable_normals(quad_path));
    const std::string stripped = read_text(quad_path);
    CHECK(stripped.find("\nvn ") == std::string::npos);
    CHECK(stripped.find("f 1/1 2/2 3/3") != std::string::npos);
    // Calling again on vn-free OBJ returns false
    CHECK_FALSE(drop_derivable_normals(quad_path));

    // 2. All-zero normals are intentionally preserved (e.g. unlit flame quads)
    const auto zero_path = tmp / "zero.obj";
    write_text(zero_path,
        "v 0 0 0\nvt 0 0\nvn 0 0 0\n"
        "v 1 0 0\nvt 1 0\nvn 0 0 0\n"
        "v 1 0 1\nvt 1 1\nvn 0 0 0\n"
        "f 1/1/1 2/2/2 3/3/3\n");
    CHECK_FALSE(drop_derivable_normals(zero_path));
    CHECK(read_text(zero_path).find("vn 0 0 0") != std::string::npos);

    // 3. Non-derivable custom normals are preserved
    const auto custom_path = tmp / "custom.obj";
    write_text(custom_path,
        "v 0 0 0\nvt 0 0\nvn 1 0 0\n"
        "v 1 0 0\nvt 1 0\nvn 1 0 0\n"
        "v 1 0 1\nvt 1 1\nvn 1 0 0\n"
        "f 1/1/1 2/2/2 3/3/3\n");
    CHECK_FALSE(drop_derivable_normals(custom_path));

    // 4. mesh_bbox, extract_faces, append_faces, pack_tagged_meshes
    auto bb = mesh_bbox(mb);
    REQUIRE(bb.has_value());
    CHECK(*bb == Box{0.0, 4.0, 0.0, 0.0, 0.0, 4.0});

    MeshBuilder mb2;
    mb2.add_quad(
        "Floor_Side", {0.0, 1.0, 0.0},
        {{10.0, 0.0, 0.0}, {0.0, 0.0}, std::nullopt},
        {{14.0, 0.0, 0.0}, {1.0, 0.0}, std::nullopt},
        {{14.0, 0.0, 4.0}, {1.0, 1.0}, std::nullopt},
        {{10.0, 0.0, 4.0}, {0.0, 1.0}, std::nullopt});
    auto packed = pack_tagged_meshes({
        {{"b", "a"}, mb},
        {{"c"}, mb2},
    }, 5);
    REQUIRE(packed.size() == 2);
    CHECK(packed[0].owner_ids == std::vector<std::string>{"a", "b"});
    CHECK(packed[1].owner_ids == std::vector<std::string>{"c"});

    // 5. Box helpers & write_boxes
    const Box box_a{0.0, 10.0, 0.0, 10.0, 0.0, 10.0};
    const Box box_b{4.0, 6.0, 0.0, 10.0, 0.0, 10.0};
    CHECK(box_intersects(box_a, box_b));
    CHECK_FALSE(box_intersects(box_a, {10.0, 12.0, 0.0, 10.0, 0.0, 10.0}));
    CHECK(inset_box(box_a, 0.5) == Box{0.5, 9.5, 0.5, 9.5, 0.5, 9.5});
    const auto rem = subtract_box(box_a, box_b);
    CHECK(rem.size() == 2);
    const auto boxes_path = tmp / "boxes.obj";
    write_boxes(boxes_path, rem);
    auto box_tris = read_obj(boxes_path);
    CHECK(box_tris.size() == 24); // 2 boxes * 6 quads * 2 tris

    std::filesystem::remove_all(tmp, ec);
}

TEST_CASE("core::config validation, _applied attribution, write_config, game_cache_dir, BALLANCE_GAME_DIR", "[core][config]") {
    using namespace btk::core;
    const auto tmp = std::filesystem::temp_directory_path() / "btk_config_parity";
    std::error_code ec;
    std::filesystem::remove_all(tmp, ec);
    std::filesystem::create_directories(tmp / "proj", ec);
    std::filesystem::create_directories(tmp / "game_a", ec);
    std::filesystem::create_directories(tmp / "game_b", ec);
    REQUIRE(!ec);

    const auto user_cfg = tmp / "user_config.toml";
    const auto cache_root = tmp / "cache";
    const std::string user_cfg_str = user_cfg.string();
    const std::string cache_root_str = cache_root.string();

    ScopedEnv env_cfg("BTK_CONFIG", &user_cfg_str);
    ScopedEnv env_cache("BTK_CACHE_DIR", &cache_root_str);
    ScopedEnv env_nmo("NMO", nullptr);
    ScopedEnv env_bal("BALLANCE", nullptr);
    ScopedEnv env_bgd("BALLANCE_GAME_DIR", nullptr);
    ScopedEnv env_elm("BTK_ELEMENTS_DIR", nullptr);

    // Unknown key / empty string / non-string rejected
    write_text(tmp / "bad_unknown.toml", "unknown_key = \"abc\"\n");
    CHECK_THROWS_AS(read_config_file(tmp / "bad_unknown.toml"), std::invalid_argument);
    write_text(tmp / "bad_empty.toml", "game = \"\"\n");
    CHECK_THROWS_AS(read_config_file(tmp / "bad_empty.toml"), std::invalid_argument);
    write_text(tmp / "bad_type.toml", "nmo = 123\n");
    CHECK_THROWS_AS(read_config_file(tmp / "bad_type.toml"), std::invalid_argument);

    // write_config + read_config_file roundtrip
    const auto fake_nmo_path = tmp / "fake_nmo";
    write_config(user_cfg, {
        {"nmo", fake_nmo_path.string()},
        {"game", (tmp / "game_a").string()},
        {"ignored_unknown", "xyz"},
    });
    auto read_user = read_config_file(user_cfg);
    CHECK(read_user.size() == 2);
    CHECK(std::filesystem::weakly_canonical(read_user["nmo"]) == std::filesystem::weakly_canonical(fake_nmo_path));

    // Project config overrides user config
    write_config(tmp / "proj" / "btk.toml", {{"game", (tmp / "game_b").string()}});
    apply_config(tmp / "proj");

    // After apply_config(), resolved_config must still attribute to "user" and "project", NOT "env"!
    auto res = resolved_config(tmp / "proj");
    REQUIRE(res.count("nmo") == 1);
    CHECK(res.at("nmo").source == "user");
    REQUIRE(res.count("game") == 1);
    CHECK(res.at("game").source == "project");
    CHECK(std::filesystem::weakly_canonical(res.at("game").value) == std::filesystem::weakly_canonical(tmp / "game_b"));

    // Explicit env override takes precedence and reads as "env"
#if defined(_WIN32)
    _putenv_s("NMO", "/env/nmo");
#else
    setenv("NMO", "/env/nmo", 1);
#endif
    auto res_env = resolved_config(tmp / "proj");
    CHECK(res_env.at("nmo").value == "/env/nmo");
    CHECK(res_env.at("nmo").source == "env");

    // BALLANCE_GAME_DIR fallback when BALLANCE is unset
#if defined(_WIN32)
    _putenv_s("BALLANCE", "");
    _putenv_s("BALLANCE_GAME_DIR", (tmp / "game_a").string().c_str());
#else
    unsetenv("BALLANCE");
    setenv("BALLANCE_GAME_DIR", (tmp / "game_a").string().c_str(), 1);
#endif
    auto res_bgd = resolved_config(tmp / "proj");
    CHECK(res_bgd.at("game").value == (tmp / "game_a").string());
    CHECK(res_bgd.at("game").source == "env");

    // game_cache_dir: cache_dir() / what / 12-char SHA-1 hex
    const auto gc_dir = game_cache_dir(tmp / "game_a", "elements");
    CHECK(gc_dir.parent_path() == cache_root / "elements");
    CHECK(gc_dir.filename().string().size() == 12);
    for (char c : gc_dir.filename().string()) {
        CHECK(((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f')));
    }

    std::filesystem::remove_all(tmp, ec);
}

TEST_CASE("core::project inspect_project detects stale embedded tool hashes", "[core][project]") {
    using namespace btk::core;
    const auto tmp = std::filesystem::temp_directory_path() / "btk_project_tools_test";
    std::error_code ec;
    std::filesystem::remove_all(tmp, ec);
    std::filesystem::create_directories(tmp, ec);
    REQUIRE(!ec);

    write_text(tmp / "floor.obj", "v 0 0 0\nv 1 0 0\nv 0 0 1\nf 1 2 3\n");
    write_text(tmp / "manifest.json", R"({
        "scenes": [{"objects": [{"name": "Floor_01", "mesh": {"obj": "floor.obj"}}]}]
    })");
    const std::string route_txt = R"({"schema_version":1,"name":"SynTest","sectors":[[{"road":10}]]})";
    record_project_build(tmp, route_txt, {}, false);

    auto insp_ok = inspect_project(tmp);
    CHECK(insp_ok.status == "passed");
    CHECK(insp_ok.changed.empty());
    CHECK(insp_ok.missing.empty());

    // Tamper with one tool hash in build_info.json -> must report mismatch and status "failed"
    const auto rec_path = tmp / std::string(kBuildRecordFile);
    std::string rec = read_text(rec_path);
    auto doc = JsonDoc::parse(rec);
    yyjson_val* tools = yyjson_obj_get(doc.root(), "tools");
    REQUIRE(tools != nullptr);
    auto old_hash = json_str(tools, "specs/game_rules.json");
    REQUIRE(old_hash.has_value());
    const auto pos = rec.find(*old_hash);
    REQUIRE(pos != std::string::npos);
    std::string mutated = rec;
    mutated[pos] = (mutated[pos] == '0') ? '1' : '0';
    write_text(rec_path, mutated);

    auto insp_stale = inspect_project(tmp);
    CHECK(insp_stale.status == "failed");
    CHECK(std::find(insp_stale.changed.begin(), insp_stale.changed.end(), "specs/game_rules.json") !=
          insp_stale.changed.end());

    std::filesystem::remove_all(tmp, ec);
}

#if !defined(_WIN32)
TEST_CASE("core::project_extras emits physics_elevator, latch, bob/rotate/waypoints, and script_graphs codecs", "[core][extras]") {
    using namespace btk::core;
    const auto tmp = std::filesystem::temp_directory_path() / "btk_extras_test";
    std::error_code ec;
    std::filesystem::remove_all(tmp, ec);
    std::filesystem::create_directories(tmp / "proj", ec);
    REQUIRE(!ec);

    const auto proj = tmp / "proj";
    const auto capture_dir = tmp / "captured";
    std::filesystem::create_directories(capture_dir, ec);

    // Minimal valid manifest + mesh
    write_text(proj / "floor.obj", "v 0 0 0\nv 1 0 0\nv 0 0 1\nf 1 2 3\n");
    write_text(proj / "manifest.json", R"({
        "scenes": [{"objects": [{"name": "LiftPlat", "mesh": {"obj": "floor.obj"}}]}]
    })");

    // scripts.json exercising physics_elevator, latch, bob, rotate (deg_per_sec), waypoints (ping_pong + leg_ms)
    write_text(proj / "scripts.json", R"({
        "dispatcher_name": "Script_Dispatcher",
        "scripts": [
            {
                "kind": "physics_elevator",
                "script_name": "Elev01",
                "platform": "LiftPlat",
                "anchor": "LiftAnc",
                "axis_start": "Ax0",
                "axis_end": "Ax1",
                "position": [10.0, 2.0, 0.0],
                "rise": 8.0,
                "sector": 2
            },
            {
                "kind": "latch",
                "id": "GateLock",
                "mode": "collect",
                "sector": 1,
                "duration_ms": 1200,
                "sensors": [
                    {"body": "Ball_Wood", "socket": "SockA", "radius": 2.0},
                    {"body": "BoxB", "socket": "SockB", "radius": 1.5}
                ],
                "moves": [
                    {"target": "DoorA", "from": [0, 0, 0], "to": [0, 5, 0], "solid": "before"},
                    {"target": "BridgeB", "from": [0, -5, 0], "to": [0, 0, 0], "solid": "after"}
                ]
            },
            {
                "kind": "bob",
                "target": "Bobber",
                "center": [0, 0, 0],
                "amplitude": 2.0,
                "period_ms": 4000,
                "segments": 8,
                "dwell_ms": 500
            },
            {
                "kind": "rotate",
                "target": "Spinner",
                "deg_per_sec": 90.0
            },
            {
                "kind": "waypoints",
                "target": "Mover",
                "points": [[0, 0, 0], [10, 0, 0], [20, 0, 0]],
                "ping_pong": true,
                "leg_ms": 750.0,
                "dwell_ms": 200.0
            }
        ]
    })");

    // script_graphs.json exercising all typed buffer codecs + graph_ref + object
    write_text(proj / "script_graphs.json", R"({
        "schema_version": 1,
        "scripts": [
            {
                "sym": "g0",
                "kind": "graph",
                "name": "CodecTest",
                "interface": {"layouts_hex": "0000000000000000", "labels": [1, 2]},
                "local_parameters": [
                    {"sym": "p_bool", "name": "B", "type_guid": "{1AD52A8E-5E741920}", "bool": true},
                    {"sym": "p_int", "name": "I", "type_guid": "{5A5716FD-44E276D7}", "int": -7},
                    {"sym": "p_flt", "name": "F", "type_guid": "{47884C3F-432C2C20}", "float": 1.5},
                    {"sym": "p_v2", "name": "V2", "type_guid": "{4EFCB34A-6079E42F}", "vec2": [1.0, 2.0]},
                    {"sym": "p_v3", "name": "V3", "type_guid": "{48824EAE-2FE47960}", "vec3": [1.0, 2.0, 3.0]},
                    {"sym": "p_v4", "name": "V4", "type_guid": "{4E4D4F08-00800003}", "vec4": [1.0, 2.0, 3.0, 4.0]},
                    {"sym": "p_mat", "name": "M", "type_guid": "{643F046E-65211B71}", "matrix": [1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1]},
                    {"sym": "p_str", "name": "S", "type_guid": "{6BD010E2-115617EA}", "string": "hi"},
                    {"sym": "p_hex", "name": "H", "type_guid": "{47884C3F-432C2C20}", "hex": "0000803f"},
                    {"sym": "p_gref", "name": "GR", "type_guid": "{7EA4176D-1B405D30}", "graph_ref": "g0"},
                    {"sym": "p_obj", "name": "OB", "type_guid": "{5B8A05D5-31EA28D4}", "object": {"class": "CK3dObject", "name": "LiftPlat", "occurrence": 0}},
                    {"sym": "p_oarr_empty", "name": "Loaded Objects", "type_guid": "{71DF7142-C437133A}", "object_array": []},
                    {"sym": "p_unnamed", "name": "", "type_guid": "{5A5716FD-44E276D7}", "int": 2}
                ],
                "sub_behaviors": [
                    {
                        "sym": "bb0",
                        "kind": "bb",
                        "name": "DummyBB",
                        "block_guid": "{15D472A5-3BEA409F}",
                        "in_parameters": [
                            {
                                "sym": "bb_in0",
                                "name": "",
                                "type_guid": "{5A5716FD-44E276D7}",
                                "inline_value": {"name": "", "type_guid": "{5A5716FD-44E276D7}", "int": 3}
                            }
                        ]
                    }
                ]
            },
            {
                "sym": "g1",
                "kind": "graph",
                "name": "SecondScript",
                "interface": {"layouts_hex": "0000000000000000", "labels": [3]},
                "local_parameters": []
            }
        ]
    })");

    // Fake nmo script capturing plans and returning object lists
    const auto fake_nmo = tmp / "fake_nmo.sh";
    std::ostringstream sh;
    sh << "#!/bin/sh\n"
       << "CAP_DIR='" << capture_dir.string() << "'\n"
       << "if [ \"$1\" = \"-f\" ] && [ \"$2\" = \"json\" ]; then\n"
       << "  shift 2\n"
       << "fi\n"
       << "if [ \"$1\" = \"object\" ] && [ \"$2\" = \"list\" ]; then\n"
       << "  cat << 'EOF'\n"
       << "{\"data\":{\"objects\":[\n"
       << "  {\"id\":10,\"class\":\"CKBeObject\",\"name\":\"Script_Dispatcher\"},\n"
       << "  {\"id\":101,\"class\":\"CK3dObject\",\"name\":\"LiftPlat\"},\n"
       << "  {\"id\":102,\"class\":\"CK3dObject\",\"name\":\"LiftAnc\"},\n"
       << "  {\"id\":103,\"class\":\"CK3dObject\",\"name\":\"Ax0\"},\n"
       << "  {\"id\":104,\"class\":\"CK3dObject\",\"name\":\"Ax1\"},\n"
       << "  {\"id\":105,\"class\":\"CK3dObject\",\"name\":\"SockA\"},\n"
       << "  {\"id\":106,\"class\":\"CK3dObject\",\"name\":\"SockB\"},\n"
       << "  {\"id\":107,\"class\":\"CK3dObject\",\"name\":\"BoxB\"},\n"
       << "  {\"id\":108,\"class\":\"CK3dObject\",\"name\":\"DoorA\"},\n"
       << "  {\"id\":109,\"class\":\"CK3dObject\",\"name\":\"BridgeB\"},\n"
       << "  {\"id\":110,\"class\":\"CK3dObject\",\"name\":\"Bobber\"},\n"
       << "  {\"id\":111,\"class\":\"CK3dObject\",\"name\":\"Spinner\"},\n"
       << "  {\"id\":112,\"class\":\"CK3dObject\",\"name\":\"Mover\"}\n"
       << "]}}\n"
       << "EOF\n"
       << "  exit 0\n"
       << "fi\n"
       << "if [ \"$1\" = \"object\" ] && [ \"$2\" = \"export\" ]; then\n"
       << "  cat << 'EOF'\n"
       << "{\"data\":{\"objects\":[\n"
       << "  {\"id\":101,\"name\":\"LiftPlat\",\"fields\":[{\"name\":\"current_mesh\",\"value\":201}]},\n"
       << "  {\"id\":102,\"name\":\"LiftAnc\",\"fields\":[{\"name\":\"current_mesh\",\"value\":202}]},\n"
       << "  {\"id\":108,\"name\":\"DoorA\",\"fields\":[{\"name\":\"current_mesh\",\"value\":208}]},\n"
       << "  {\"id\":109,\"name\":\"BridgeB\",\"fields\":[{\"name\":\"current_mesh\",\"value\":209}]}\n"
       << "]}}\n"
       << "EOF\n"
       << "  exit 0\n"
       << "fi\n"
       << "if [ \"$1\" = \"patch\" ] && [ \"$2\" = \"apply\" ]; then\n"
       << "  if [ -f \"$3\" ]; then\n"
       << "    cp \"$3\" \"$CAP_DIR/$(basename \"$3\")\"\n"
       << "  fi\n"
       << "  prev=\"\"\n"
       << "  for arg in \"$@\"; do\n"
       << "    if [ \"$prev\" = \"-o\" ]; then\n"
       << "      printf 'NMO' > \"$arg\"\n"
       << "    fi\n"
       << "    prev=\"$arg\"\n"
       << "  done\n"
       << "  # Also create output specified inside plan json if applicable\n"
       << "  if [ -f \"$3\" ]; then\n"
       << "    out_p=$(sed -n 's/.*\"output\": *\"\\([^\"]*\\)\".*/\\1/p' \"$3\" | head -n1)\n"
       << "    if [ -n \"$out_p\" ]; then printf 'NMO' > \"$out_p\"; fi\n"
       << "  fi\n"
       << "  exit 0\n"
       << "fi\n"
       << "prev=\"\"\n"
       << "for arg in \"$@\"; do\n"
       << "  if [ \"$prev\" = \"-o\" ]; then printf 'NMO' > \"$arg\"; fi\n"
       << "  prev=\"$arg\"\n"
       << "done\n"
       << "exit 0\n";
    write_text(fake_nmo, sh.str());
    ::chmod(fake_nmo.c_str(), 0755);

    const auto out_nmo = tmp / "out.nmo";
    Nmo nmo(fake_nmo.string(), false);
    auto pack_res = pack_project_release(proj, out_nmo, nmo);
    CHECK(std::filesystem::is_regular_file(out_nmo));

    // Verify scripts_plan.json
    const auto sp_path = capture_dir / "scripts_plan.json";
    REQUIRE(std::filesystem::is_regular_file(sp_path));
    auto sp_doc = JsonDoc::parse(read_text(sp_path));
    yyjson_val* sops = yyjson_obj_get(sp_doc.root(), "operations");
    REQUIRE(yyjson_is_arr(sops));

    bool has_elev_cycle = false, has_elev_ctrl = false, has_latch_graph = false;
    bool has_slider = false, has_force = false, has_wake = false, has_proximity = false;
    bool has_boot_msg = false, has_death_msg = false, has_cp_msg = false;
    int bob_dwell_count = 0;
    bool rotate_4s = false;
    int waypoint_750ms_count = 0;
    std::set<int> dwell_node_ops;

    std::size_t i = 0, m = 0;
    yyjson_val* op = nullptr;
    int op_idx_1based = 0;
    yyjson_arr_foreach(sops, i, m, op) {
        ++op_idx_1based;
        auto op_type = json_str(op, "op").value_or("");
        auto name = json_str(op, "name").value_or("");
        auto val = json_str(op, "value").value_or("");
        if (op_type == "add_graph") {
            if (name == "Elev01 Cycle") has_elev_cycle = true;
            if (name == "Elev01 Controller") has_elev_ctrl = true;
            if (name == "GateLock") has_latch_graph = true;
        }
        if (op_type == "add_node") {
            if (name == "Elev Slider") has_slider = true;
            if (name == "Elev Up Force") has_force = true;
            if (name == "Wake Platform") has_wake = true;
            if (name.starts_with("Sense ")) has_proximity = true;
            if (name.starts_with("Leg ") && name.ends_with(" Dwell")) {
                dwell_node_ops.insert(op_idx_1based);
            }
        }
        if (op_type == "set_parameter_value") {
            if (val == "Counter active") has_boot_msg = true;
            if (val == "Ball Off") has_death_msg = true;
            if (val == "Checkpoint reached") has_cp_msg = true;
            const int param_op = static_cast<int>(json_int(op, "parameter_operation").value_or(0));
            if (val == "500.0" && dwell_node_ops.count(param_op) > 0) ++bob_dwell_count;
            if (val == "4000.0") rotate_4s = true;
            if (val == "750.0") ++waypoint_750ms_count;
        }
    }
    CHECK(has_elev_cycle);
    CHECK(has_elev_ctrl);
    CHECK(has_latch_graph);
    CHECK(has_slider);
    CHECK(has_force);
    CHECK(has_wake);
    CHECK(has_proximity);
    CHECK(has_boot_msg);
    CHECK(has_death_msg);
    CHECK(has_cp_msg);
    CHECK(bob_dwell_count == 2); // Only at positive & negative peaks!
    CHECK(rotate_4s);            // 360 / 90 deg_per_sec = 4000ms
    CHECK(waypoint_750ms_count == 4); // 3 points ping-pong: [0->1, 1->2, 2->1, 1->0]

    // Verify script_graphs_plan.json
    const auto gp_path = capture_dir / "script_graphs_plan.json";
    REQUIRE(std::filesystem::is_regular_file(gp_path));
    auto gp_doc = JsonDoc::parse(read_text(gp_path));
    yyjson_val* gops = yyjson_obj_get(gp_doc.root(), "operations");
    REQUIRE(yyjson_is_arr(gops));

    std::vector<std::string> byte_hexes;
    bool saw_graph_ref_obj = false;
    bool saw_direct_obj_id = false;
    int add_param_count = 0;
    bool saw_unnamed_fallback_sym = false;
    bool saw_unnamed_fallback_in = false;
    bool saw_unnamed_fallback_inline = false;
    int set_iface_count = 0;
    std::vector<int> set_iface_first_labels;
    yyjson_arr_foreach(gops, i, m, op) {
        auto op_type = json_str(op, "op").value_or("");
        if (op_type == "add_parameter") {
            ++add_param_count;
            auto pname = json_str(op, "name").value_or("");
            CHECK(!pname.empty());
            if (pname == "p_unnamed") saw_unnamed_fallback_sym = true;
            if (pname == "bb_in0") saw_unnamed_fallback_in = true;
            if (pname == "Local") saw_unnamed_fallback_inline = true;
        } else if (op_type == "set_parameter_value") {
            CHECK(!json_str(op, "value").value_or("").empty());
        } else if (op_type == "set_parameter_bytes") {
            CHECK(json_bool(op, "resize").value_or(false) == true);
            byte_hexes.emplace_back(json_str(op, "hex").value_or(""));
        } else if (op_type == "set_parameter_object") {
            if (yyjson_obj_get(op, "object_operation")) saw_graph_ref_obj = true;
            if (json_int(op, "object_id").value_or(0) == 101) saw_direct_obj_id = true;
        } else if (op_type == "set_interface") {
            ++set_iface_count;
            yyjson_val* la = yyjson_obj_get(op, "labels");
            if (la && yyjson_is_arr(la) && yyjson_arr_size(la) > 0) {
                set_iface_first_labels.push_back(static_cast<int>(yyjson_get_sint(yyjson_arr_get_first(la))));
            }
        }
    }
    REQUIRE(byte_hexes.size() == 11);
    CHECK(add_param_count == 15);
    CHECK(set_iface_count == 3); // g0, g1, then g0 re-emitted after g1
    REQUIRE(set_iface_first_labels.size() == 3);
    CHECK(set_iface_first_labels == std::vector<int>{1, 3, 1});
    CHECK(saw_unnamed_fallback_sym);
    CHECK(saw_unnamed_fallback_in);
    CHECK(saw_unnamed_fallback_inline);
    // Pass 2a (inline_value on in_parameter) runs before Pass 2b (local_parameters)
    CHECK(byte_hexes[0] == "03000000"); // inline int 3 (unnamed w/o sym -> "Local")
    CHECK(byte_hexes[1] == "01000000"); // bool true
    CHECK(byte_hexes[2] == "f9ffffff"); // int -7 little-endian
    CHECK(byte_hexes[3] == "0000c03f"); // float 1.5f
    CHECK(byte_hexes[4] == "0000803f00000040"); // vec2 [1.0, 2.0]
    CHECK(byte_hexes[5].size() == 24);  // vec3
    CHECK(byte_hexes[6].size() == 32);  // vec4
    CHECK(byte_hexes[7].size() == 128); // matrix 16 floats
    CHECK(byte_hexes[8] == "686900");   // "hi\0"
    CHECK(byte_hexes[9] == "0000803f"); // raw hex
    CHECK(byte_hexes[10] == "02000000"); // int 2 (unnamed w/ sym -> "p_unnamed")
    CHECK(saw_graph_ref_obj);
    CHECK(saw_direct_obj_id);

    std::filesystem::remove_all(tmp, ec);
}
#endif

TEST_CASE("core::gltf wraps yaw_deg_vt into [-180, 180] and preserves node extras", "[core][gltf]") {
    using namespace btk::core;
    const auto tmp = std::filesystem::temp_directory_path() / "btk_gltf_test";
    std::error_code ec;
    std::filesystem::remove_all(tmp, ec);
    std::filesystem::create_directories(tmp, ec);
    REQUIRE(!ec);

    // Rotation about Y by +90 deg in glTF: q = (0, sin(45), 0, cos(45)) = (0, 0.70710678, 0, 0.70710678).
    // Local +X rotated by +90 deg about +Y in RH glTF becomes (0, 0, -1).
    // After flip_z -> forward_vt = (0, 0, +1). atan2(-1, 0) = -90 deg (NOT +270 deg!).
    const auto gltf_path = tmp / "yaw_test.gltf";
    write_text(gltf_path, R"({
        "asset": {"version": "2.0"},
        "scene": 0,
        "scenes": [{"nodes": [0, 1]}],
        "nodes": [
            {
                "name": "TurnNeg90",
                "rotation": [0, 0.7071067811865475, 0, 0.7071067811865476],
                "extras": {"ballance": {"role": "marker"}}
            },
            {
                "name": "Turn180",
                "rotation": [0, 1, 0, 0]
            }
        ]
    })");

    const auto asset = load_gltf_asset(gltf_path);
    REQUIRE(asset.nodes.size() == 2);
    CHECK(asset.nodes[0].yaw_deg_vt == Approx(-90.0).margin(1e-6));
    CHECK(asset.nodes[0].yaw_deg_vt >= -180.0);
    CHECK(asset.nodes[0].yaw_deg_vt <= 180.0);
    CHECK(asset.nodes[0].extras_ballance_json.find("\"marker\"") != std::string::npos);
    CHECK(std::abs(asset.nodes[1].yaw_deg_vt) == Approx(180.0).margin(1e-6));

    std::filesystem::remove_all(tmp, ec);
}

TEST_CASE("core::path Bezier S-curve subdivision, connector 0.3905/certify, StationSeries, and first-segment tangency", "[core][path]") {
    using namespace btk::core;

    // 1. S-curve cubic Bezier starting tangent to (1, 0) whose midpoint lies on the chord:
    //    B(0.5) = (15, -6, 0) = (p0 + p3) / 2, so midpoint-only check sees zero deviation,
    //    whereas off_chord(p1) and off_chord(p2) force subdivision.
    {
        auto pdoc = JsonDoc::parse(R"({
            "segments": [
                {"bezier": [[10, 0, 0], [20, -12, 0], [30, -12, 0]]}
            ]
        })");
        const auto samples = sample_path(yyjson_obj_get(pdoc.root(), "segments"), 5.0, 0.025);
        CHECK(samples.size() > 16);
        CHECK(samples.back().distance > 32.3);
    }

    // 2. First segment must meet initial cursor heading (1, 0) tangentially
    {
        auto bad_line = JsonDoc::parse(R"({"segments": [{"line": [0, 10, 0]}]})");
        CHECK_THROWS_AS(sample_path(yyjson_obj_get(bad_line.root(), "segments")), std::invalid_argument);

        auto bad_bez = JsonDoc::parse(R"({"segments": [{"bezier": [[0, 5, 0], [5, 10, 0], [10, 10, 0]]}]})");
        CHECK_THROWS_AS(sample_path(yyjson_obj_get(bad_bez.root(), "segments")), std::invalid_argument);
    }

    // 3. StationSeries::parse rejects duplicate u and missing 0 or 1 endpoints
    {
        auto dup_u = JsonDoc::parse(R"([[0.0, 1.0], [0.5, 2.0], [0.5, 3.0], [1.0, 4.0]])");
        CHECK_THROWS_AS(StationSeries::parse(dup_u.root(), 0.0), std::invalid_argument);

        auto miss_0 = JsonDoc::parse(R"([[0.2, 1.0], [1.0, 2.0]])");
        CHECK_THROWS_AS(StationSeries::parse(miss_0.root(), 0.0), std::invalid_argument);

        auto miss_1 = JsonDoc::parse(R"([[0.0, 1.0], [0.8, 2.0]])");
        CHECK_THROWS_AS(StationSeries::parse(miss_1.root(), 0.0), std::invalid_argument);

        auto one_elem = JsonDoc::parse(R"([[0.0, 1.0]])");
        CHECK_THROWS_AS(StationSeries::parse(one_elem.root(), 0.0), std::invalid_argument);

        auto valid = JsonDoc::parse(R"([[0.0, 5.0], [0.5, 8.0], [1.0, 5.0]])");
        auto s = StationSeries::parse(valid.root(), 0.0);
        CHECK(s.at(0.25) == Approx(6.5));
    }

    // 4. solve_connector_bezier: 90-degree arc of R=10 with min_radius=9.5 needs 0.3905 scale
    {
        const auto bez = solve_connector_bezier({10.0, 10.0, 0.0}, {0.0, 1.0}, 0.0, 0.0, 9.5, 1.0);
        CHECK(bez.min_radius >= 9.5 - 1e-3);
        CHECK(bez.p1[0] == Approx(std::hypot(10.0, 10.0) * 0.3905).margin(1e-4));

        // Explicit handles are absolute lengths
        const auto exp_bez = solve_connector_bezier({20.0, 0.0, 0.0}, {1.0, 0.0}, 0.0, 0.0, 8.0, 1.0, std::make_pair(6.0, 6.0));
        CHECK(exp_bez.p1[0] == Approx(6.0));
        CHECK(exp_bez.p2[0] == Approx(14.0));

        // Uncertifiable tight turn must throw
        CHECK_THROWS_AS(
            solve_connector_bezier({5.0, 5.0, 0.0}, {0.0, 1.0}, 0.0, 0.0, 20.0, 1.0),
            std::invalid_argument);
    }
}
