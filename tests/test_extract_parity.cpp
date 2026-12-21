#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "btk/core/json_util.hpp"
#include "btk/core/nmo.hpp"
#include "btk/core/obj.hpp"
#include "btk/core/project.hpp"
#include "btk/extract/check.hpp"
#include "btk/extract/elements.hpp"
#include "btk/extract/motion.hpp"
#include "btk/extract/release.hpp"
#include "btk/extract/scene.hpp"
#include "btk/extract/summary.hpp"
#include "btk/extract/surfaces.hpp"
#include "btk/extract/unpack.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>

using Catch::Approx;

namespace {

struct TempDir {
    std::filesystem::path path;
    explicit TempDir(const char* tag) {
        static std::atomic<uint64_t> seq{0};
        path = std::filesystem::temp_directory_path() /
            ("btk_p4_extract_" + std::string(tag) + "_" +
             std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) +
             "_" + std::to_string(++seq));
        std::filesystem::create_directories(path);
    }
    ~TempDir() {
        std::error_code ec;
        std::filesystem::remove_all(path, ec);
    }
};

void write_file(const std::filesystem::path& p, const std::string& content) {
    if (p.has_parent_path()) std::filesystem::create_directories(p.parent_path());
    std::ofstream out(p, std::ios::binary | std::ios::trunc);
    out << content;
}

#if !defined(_WIN32)
void write_executable_script(const std::filesystem::path& p, const std::string& content) {
    write_file(p, content);
    std::filesystem::permissions(
        p,
        std::filesystem::perms::owner_read | std::filesystem::perms::owner_write |
            std::filesystem::perms::owner_exec | std::filesystem::perms::group_read |
            std::filesystem::perms::group_exec | std::filesystem::perms::others_read |
            std::filesystem::perms::others_exec);
}

std::string read_text(const std::filesystem::path& p) {
    std::ifstream in(p, std::ios::binary);
    std::ostringstream oss;
    oss << in.rdbuf();
    return oss.str();
}
#endif

} // namespace

TEST_CASE("scene::load_scene reads groups.objects & groups.members and transforms normals with adj(M)^T", "[extract][scene]") {
    TempDir tmp("scene");
    write_file(tmp.path / "meshes" / "wedge.obj",
               "v 0 0 0\n"
               "v 1 0 0\n"
               "v 0 1 0\n"
               "vt 0 0\n"
               "vn 0.70710678 0.70710678 0\n"
               "f 1/1/1 2/1/1 3/1/1\n");

    // Wedge face from (1,0,0) to (0,1,0) scaled by (2, 0.5, 1) -> edges (-2, 0.5, 0) and (0,0,1),
    // or specifically normal should become proportional to (1/2, 1/0.5, 0) = (0.5, 2, 0), NOT (2, 0.5, 0).
    // Also test reflection (-1, 1, 1) on a second object.
    write_file(tmp.path / "manifest.json", R"({
  "version": 1,
  "document": {"name": "synth", "kind": "objects"},
  "groups": [
    {"name": "GrpObjects", "objects": ["WedgeA"]},
    {"name": "GrpMembers", "members": ["WedgeB"]}
  ],
  "scenes": [{
    "name": "synth",
    "objects": [
      {
        "name": "WedgeA",
        "class": "CK3dObject",
        "mesh": {"obj": "meshes/wedge.obj"},
        "transform": {
          "matrix": [
            2, 0, 0, 0,
            0, 0.5, 0, 0,
            0, 0, 1, 0,
            10, 0, 0, 1
          ]
        }
      },
      {
        "name": "WedgeB",
        "class": "CK3dObject",
        "mesh": {"obj": "meshes/wedge.obj"},
        "transform": {
          "position": [0, 0, 0],
          "rotation_euler_deg": [0, 0, 0],
          "scale": [-2, 0.5, 1]
        }
      }
    ]
  }]
})");

    btk::core::Nmo nmo;
    auto scene = btk::extract::load_scene(tmp.path, nmo, true);
    REQUIRE(scene.size() == 2);

    const auto& a = scene[0];
    CHECK(a.name == "WedgeA");
    CHECK(a.has_group("GrpObjects"));
    REQUIRE(a.packed.normals.size() == 9);
    // Expected normal = unit(0.5, 2.0, 0) = (1/sqrt(17), 4/sqrt(17), 0)
    const double inv_s17 = 1.0 / std::sqrt(17.0);
    CHECK(a.packed.normals[0] == Approx(1.0 * inv_s17).margin(1e-4));
    CHECK(a.packed.normals[1] == Approx(4.0 * inv_s17).margin(1e-4));
    CHECK(a.packed.normals[2] == Approx(0.0).margin(1e-4));

    const auto& b = scene[1];
    CHECK(b.name == "WedgeB");
    CHECK(b.has_group("GrpMembers"));
    REQUIRE(b.packed.normals.size() == 9);
    // Reflection (-2, 0.5, 1): cofactor transpose yields (-0.5, 2.0, 0) normalized.
    CHECK(b.packed.normals[0] == Approx(-1.0 * inv_s17).margin(1e-4));
    CHECK(b.packed.normals[1] == Approx(4.0 * inv_s17).margin(1e-4));
    CHECK(b.packed.normals[2] == Approx(0.0).margin(1e-4));
}

TEST_CASE("Surface roles distinguish decks, barriers, rails and historical receivers", "[extract][surfaces]") {
    btk::extract::SceneObject floor;
    floor.name = "floor";
    floor.groups = {"Phys_Floors"};
    floor.packed = btk::core::pack_triangles({
        btk::core::Triangle{"Floor_Top_Profile", {{{0, 0, 0}, {0, 0, 2}, {2, 0, 0}}}, {}, {}}
    });
    auto rail = floor, barrier = floor, art = floor, collider = floor, bridge = floor;
    rail.name = "rail";
    barrier.name = "stop";
    art.name = "art";
    art.groups.clear();
    collider.name = "hidden";
    collider.visible = false;
    bridge.name = "bridge";
    bridge.groups.clear();
    auto spec = btk::core::JsonDoc::parse(R"({"roles":{"rail":"rail","stop":"barrier",
         "art":"decoration","hidden":"hidden_collider"},"script_physics":["bridge"]})");
    auto rep = btk::extract::inspect_surfaces({rail, barrier, art, collider, floor, bridge}, spec.root());
    CHECK(rep.receivers == 2);
    REQUIRE(rep.findings.size() == 2);
    CHECK(rep.findings[0].detail.find("triangle[0] material=Floor_Top_Profile") != std::string::npos);
    CHECK(rep.findings[1].detail.find("Physicalize") != std::string::npos);
    CHECK(rep.status == "review");
    auto prior = btk::core::JsonDoc::parse(R"({"previous_receivers":["bridge"]})");
    CHECK(btk::extract::inspect_surfaces({bridge}, prior.root()).receivers == 1);
    auto required = btk::core::JsonDoc::parse(R"({"roles":{"bridge":"moving_deck","floor":"deck"}})");
    CHECK(btk::extract::inspect_surfaces({bridge, floor}, required.root()).status == "failed");
}

TEST_CASE("surfaces::inspect_surfaces handles nullptr spec, missing receivers, and layered shadow receiver checks", "[extract][surfaces]") {
    btk::extract::SceneObject base;
    base.name = "Prop_Platform";
    base.visible = false;
    base.packed = btk::core::pack_triangles({
        btk::core::Triangle{"Floor_Top", {{{0, 0, 0}, {0, 0, 2}, {2, 0, 0}}}, std::nullopt, std::nullopt},
        btk::core::Triangle{"Floor_Side", {{{0, 0, 0}, {2, 0, 0}, {2, -1, 0}}}, std::nullopt, std::nullopt},
    });

    btk::extract::SceneObject view1;
    view1.name = "Prop_Platform_View1";
    view1.visible = true;
    view1.groups = {"Shadow"};
    // Incorrectly includes Floor_Side (non-shadow material & not upward) inside Shadow layer!
    view1.packed = base.packed;

    auto props = btk::core::JsonDoc::parse(R"([
      {"name": "Prop_Platform", "shadow": "layered", "shadow_materials": ["Floor_Top"]}
    ])");

    // 1. nullptr spec_obj treated cleanly as {}
    auto rep_bad = btk::extract::inspect_surfaces({base, view1}, nullptr, props.root());
    CHECK(rep_bad.status == "failed");
    bool has_incorrect = false;
    for (const auto& f : rep_bad.findings) {
        if (f.kind == "incorrect_receiver_layer" && f.object == "Prop_Platform_View1") {
            has_incorrect = true;
        }
    }
    CHECK(has_incorrect);

    // 2. Properly split _View1 (Shadow, Floor_Top) + _View2 (no Shadow, Floor_Side) passes
    view1.packed = btk::core::pack_triangles({
        btk::core::Triangle{"Floor_Top", {{{0, 0, 0}, {0, 0, 2}, {2, 0, 0}}}, std::nullopt, std::nullopt},
    });
    btk::extract::SceneObject view2;
    view2.name = "Prop_Platform_View2";
    view2.visible = true;
    view2.packed = btk::core::pack_triangles({
        btk::core::Triangle{"Floor_Side", {{{0, 0, 0}, {2, 0, 0}, {2, -1, 0}}}, std::nullopt, std::nullopt},
    });
    auto rep_ok = btk::extract::inspect_surfaces({base, view1, view2}, nullptr, props.root());
    CHECK(rep_ok.status == "passed");
    CHECK(rep_ok.findings.empty());
    CHECK(rep_ok.triangles_matched == 2);

    auto shifted = view1;
    for (std::size_t i = 1; i < shifted.packed.positions.size(); i += 3) shifted.packed.positions[i] += .25f;
    auto gap = btk::extract::inspect_surfaces({base, shifted, view2}, nullptr, props.root());
    CHECK(gap.status == "failed");
    CHECK(gap.to_json().find("changed_surface") != std::string::npos);

    // 3. Missing layered views detected when _View parts are absent
    auto rep_missing_view = btk::extract::inspect_surfaces({base}, nullptr, props.root());
    REQUIRE(rep_missing_view.findings.size() == 1);
    CHECK(rep_missing_view.findings[0].kind == "missing_layered_views");

    // 4. Unknown explicit receiver throws std::invalid_argument
    auto bad_spec = btk::core::JsonDoc::parse(R"({"receivers": ["NonExistentFloor"]})");
    CHECK_THROWS_AS(
        btk::extract::inspect_surfaces({base, view1, view2}, bad_spec.root(), nullptr),
        std::invalid_argument);
}

#if !defined(_WIN32)
TEST_CASE("release::pack_release runs prop shadow checks when surface_checks is absent from route.json", "[extract][release]") {
    TempDir tmp("release");
    const auto proj = tmp.path / "proj";
    std::filesystem::create_directories(proj / "meshes");
    write_file(proj / "meshes" / "deck.obj",
               "v 0 0 0\nv 0 0 2\nv 2 0 0\n"
               "vt 0 0\nvt 0 1\nvt 1 0\n"
               "vn 0 1 0\n"
               "usemtl Floor_Top\n"
               "f 1/1/1 2/2/1 3/3/1\n");
    write_file(proj / "manifest.json", R"({
  "version": 1,
  "document": {"name": "rel", "kind": "objects"},
  "materials": [{"name": "Floor_Top", "diffuse": [1,1,1,1], "ambient": [1,1,1,1], "specular": [0,0,0,1], "emissive": [0,0,0,1], "specular_power": 0}],
  "groups": [],
  "scenes": [{"name": "rel", "objects": [
    {"name": "Prop_Deck", "class": "CK3dObject", "mesh": {"obj": "meshes/deck.obj"}, "transform": {"position": [0,0,0]}}
  ]}]
})");
    // route.json has a shadow: "deck" prop (missing Shadow group!), and NO surface_checks key.
    write_file(proj / "route.json", R"({
  "props": [{"name": "Prop_Deck", "shadow": "deck"}]
})");

    const auto mock_nmo = tmp.path / "mock_nmo.py";
    write_executable_script(mock_nmo, R"(#!/usr/bin/env python3
import json, sys, shutil
from pathlib import Path

args = sys.argv[1:]
as_json = False
if args and args[0] == '-f':
    as_json = (args[1] == 'json')
    args = args[2:]

def out_path(a):
    for i, x in enumerate(a):
        if x == '-o' and i + 1 < len(a):
            return a[i + 1]
    return None

if args[:2] == ['patch', 'apply']:
    Path(out_path(args)).write_bytes(b'MOCKNMO')
elif args[:2] == ['validate', 'all']:
    pass
elif args[:2] == ['convert', 'version']:
    print(json.dumps({'data': {'file_version': 8}}))
elif args[:2] == ['object', 'list']:
    print(json.dumps({'data': {'objects': [
        {'id': 1, 'class_id': 1, 'class': 'CK3dObject', 'name': 'Prop_Deck'}
    ]}}))
elif args[:2] == ['group', 'list']:
    print(json.dumps({'data': {'groups': []}}))
elif args[:2] == ['mesh', 'list']:
    print(json.dumps({'data': {'meshes': []}}))
elif args[:3] == ['object', 'export', '--class']:
    cls = args[3]
    if cls == 'CK3dObject':
        print(json.dumps({'data': {'objects': [
            {'id': 1, 'name': 'Prop_Deck', 'fields': [
                {'name': 'visibility_flags', 'value': 'CK_OBJECT_INTERFACEOBJ'},
                {'name': 'world_matrix', 'value': '[1,0,0,0;0,1,0,0;0,0,1,0;0,0,0,1]'}
            ]}
        ]}}))
    else:
        print(json.dumps({'data': {'objects': []}}))
)");

    btk::core::Nmo nmo(mock_nmo.string(), false);
    btk::extract::ReleasePackOptions opts;
    opts.optimize = false;
    opts.compress = 0;
    opts.check = true;
    // pack_release must run inspect_surfaces for Prop_Deck (shadow: "deck") and reject missing Shadow group!
    bool threw_missing_receiver = false;
    try {
        (void)btk::extract::pack_release(proj, tmp.path / "out.nmo", nmo, opts);
    } catch (const std::exception& ex) {
        std::string msg = ex.what();
        if (msg.find("missing_receiver") != std::string::npos && msg.find("Prop_Deck") != std::string::npos) {
            threw_missing_receiver = true;
        }
    }
    CHECK(threw_missing_receiver);
}

TEST_CASE("check::check_level skips prelit meshes in CLI fallback and rejects empty-DLL BBs", "[extract][check]") {
    TempDir tmp("check");
    const auto data_dir = tmp.path / "nmo_data";
    std::filesystem::create_directories(data_dir);
    write_file(data_dir / "virtools_building_blocks.json", R"([
  {"name": "EmptyDllBB", "dll": "", "guid_hex": "{0x11111111-0x22222222}"}
])");
    write_file(data_dir / "virtools_operation_types.json", "[]");

    const auto mock_nmo = tmp.path / "bin" / "nmo";
    write_executable_script(mock_nmo, R"(#!/usr/bin/env python3
import json, sys
args = sys.argv[1:]
if args[:2] == ['-f', 'json']:
    args = args[2:]

if args[:2] == ['convert', 'version']:
    print(json.dumps({'data': {'file_version': 8}}))
elif args[:2] == ['object', 'list']:
    print(json.dumps({'data': {'objects': [
        {'id': 1, 'class_id': 1, 'class': 'CK3dObject', 'name': 'PrelitQuad'},
        {'id': 2, 'class_id': 1, 'class': 'CK3dObject', 'name': 'BadNormObj'},
        {'id': 3, 'class_id': 2, 'class': 'CKMesh', 'name': 'PrelitMesh'},
        {'id': 4, 'class_id': 2, 'class': 'CKMesh', 'name': 'BadNormMesh'},
        {'id': 5, 'class_id': 3, 'class': 'CKBehavior', 'name': 'BadEmptyDllNode'}
    ]}}))
elif args[:2] == ['group', 'list']:
    print(json.dumps({'data': {'groups': []}}))
elif args[:2] == ['mesh', 'list']:
    print(json.dumps({'data': {'meshes': [
        {'id': 3, 'name': 'PrelitMesh', 'vertices': 3},
        {'id': 4, 'name': 'BadNormMesh', 'vertices': 3}
    ]}}))
elif args[:3] == ['object', 'export', '--class']:
    cls = args[3]
    if cls == 'CK3dObject':
        print(json.dumps({'data': {'objects': [
            {'id': 1, 'name': 'PrelitQuad', 'fields': [
                {'name': 'current_mesh', 'value': 3},
                {'name': 'visibility_flags', 'value': 'CK_OBJECT_INTERFACEOBJ'},
                {'name': 'world_matrix', 'value': '[1,0,0,0;0,1,0,0;0,0,1,0;0,0,0,1]'}
            ]},
            {'id': 2, 'name': 'BadNormObj', 'fields': [
                {'name': 'current_mesh', 'value': 4},
                {'name': 'visibility_flags', 'value': 'CK_OBJECT_INTERFACEOBJ'},
                {'name': 'world_matrix', 'value': '[1,0,0,0;0,1,0,0;0,0,1,0;0,0,0,1]'}
            ]}
        ]}}))
    elif cls == 'CKMesh':
        print(json.dumps({'data': {'objects': [
            {'id': 3, 'name': 'PrelitMesh', 'fields': [
                {'name': 'flags', 'value': 'VXMESH_PRELITMODE'},
                {'name': 'vertices', 'items': [
                    {'fields': [{'name': 'position', 'value': '0,0,0'}, {'name': 'normal', 'value': '3,0,0'}]},
                    {'fields': [{'name': 'position', 'value': '1,0,0'}, {'name': 'normal', 'value': '3,0,0'}]},
                    {'fields': [{'name': 'position', 'value': '0,1,0'}, {'name': 'normal', 'value': '3,0,0'}]}
                ]}
            ]},
            {'id': 4, 'name': 'BadNormMesh', 'fields': [
                {'name': 'flags', 'value': ''},
                {'name': 'vertices', 'items': [
                    {'fields': [{'name': 'position', 'value': '0,0,0'}, {'name': 'normal', 'value': '2,0,0'}]},
                    {'fields': [{'name': 'position', 'value': '1,0,0'}, {'name': 'normal', 'value': '2,0,0'}]},
                    {'fields': [{'name': 'position', 'value': '0,1,0'}, {'name': 'normal', 'value': '2,0,0'}]}
                ]}
            ]}
        ]}}))
    elif cls == 'CKBehavior':
        print(json.dumps({'data': {'objects': [
            {'id': 5, 'name': 'BadEmptyDllNode', 'fields': [
                {'name': 'block_guid', 'value': '{0x11111111-0x22222222}'}
            ]}
        ]}}))
)");

    const auto lvl = tmp.path / "synth.nmo";
    write_file(lvl, "NMO");
    // Ensure NMO_DATA_DIR points to our synthetic virtools_building_blocks.json
    setenv("NMO_DATA_DIR", data_dir.string().c_str(), 1);
    btk::core::Nmo nmo(mock_nmo.string(), false);
    auto rep = btk::extract::check_level(lvl, nmo);
    unsetenv("NMO_DATA_DIR");

    bool saw_bad_norm = false;
    bool saw_prelit_in_bad_norm = false;
    bool saw_disallowed_bb = false;
    for (const auto& item : rep.items) {
        if (item.code == "mesh_non_unit_normals") {
            saw_bad_norm = (item.message.find("BadNormMesh") != std::string::npos);
            saw_prelit_in_bad_norm = (item.message.find("PrelitMesh") != std::string::npos);
        }
        if (item.code == "disallowed_behavior_bb" && item.message.find("BadEmptyDllNode") != std::string::npos) {
            saw_disallowed_bb = true;
        }
    }
    CHECK(saw_bad_norm);
    CHECK_FALSE(saw_prelit_in_bad_norm);
    CHECK(saw_disallowed_bb);
}

TEST_CASE("summary::summarize_level uses btk::game::mechanism_of for mechanisms, elements, and markers", "[extract][summary]") {
    TempDir tmp("summary");
    const auto mock_nmo = tmp.path / "mock_nmo.py";
    write_executable_script(mock_nmo, R"(#!/usr/bin/env python3
import json, sys
args = sys.argv[1:]
if args[:2] == ['-f', 'json']:
    args = args[2:]

groups = {
    1: ('Sector_01', [{'id': 10, 'class_id': 1, 'class': 'CK3dObject', 'name': 'P_Modul_17_01'},
                      {'id': 11, 'class_id': 1, 'class': 'CK3dObject', 'name': 'P_Box_01'}]),
    2: ('P_Modul_17', [{'id': 10, 'class_id': 1, 'class': 'CK3dObject', 'name': 'P_Modul_17_01'}]),
    3: ('P_Box', [{'id': 11, 'class_id': 1, 'class': 'CK3dObject', 'name': 'P_Box_01'}]),
    4: ('PS_Levelstart', [{'id': 12, 'class_id': 1, 'class': 'CK3dObject', 'name': 'PS_FourFlames_01'}]),
    5: ('PE_Levelende', [{'id': 13, 'class_id': 1, 'class': 'CK3dObject', 'name': 'PE_Balloon_01'}]),
    6: ('PR_Resetpoints', [{'id': 14, 'class_id': 1, 'class': 'CK3dObject', 'name': 'PR_Resetpoint_01'}]),
}

if args[:2] == ['group', 'list']:
    print(json.dumps({'data': {'groups': [{'id': gid, 'name': name} for gid, (name, _) in groups.items()]}}))
elif args[:3] == ['group', 'show', '--id']:
    gid = int(args[3])
    print(json.dumps({'data': {'members': groups[gid][1]}}))
elif args[:2] == ['texture', 'list']:
    print(json.dumps({'data': {'textures': []}}))
elif args[:2] == ['file', 'info']:
    print(json.dumps({'data': {'object_count': 5}}))
)");

    const auto lvl = tmp.path / "synth.nmo";
    write_file(lvl, "NMO");
    btk::core::Nmo nmo(mock_nmo.string(), false);
    auto sum = btk::extract::summarize_level(lvl, nmo);

    REQUIRE(sum.sectors.size() == 1);
    CHECK(sum.sectors[0].holds["rotating arms"] == 1);
    CHECK(sum.sectors[0].holds["box"] == 1);
    CHECK(sum.elements["rotating arms"] == 1);
    CHECK(sum.elements["box"] == 1);
    CHECK(sum.elements["start"] == 1);
    CHECK(sum.elements["balloon"] == 1);
    CHECK(sum.elements["reset point"] == 1);
}

TEST_CASE("motion::measure_motions_json extracts assembly contracts/joints, body matrix/points, and P_Modul_37 hulls", "[extract][motion]") {
    TempDir tmp("motion");
    const auto game = tmp.path / "game";
    const auto ph = game / "3D Entities" / "PH";
    std::filesystem::create_directories(ph);
    write_file(game / "3D Entities" / "Levelinit.nmo", "LEVELINIT");
    write_file(ph / "P_Modul_01.nmo", "M01");
    write_file(ph / "P_Modul_17.nmo", "M17");
    write_file(ph / "P_Modul_37.nmo", "M37");

    const auto mock_nmo = tmp.path / "mock_nmo.py";
    write_executable_script(mock_nmo, R"(#!/usr/bin/env python3
import json, sys
from pathlib import Path

args = sys.argv[1:]
if args[:2] == ['-f', 'json']:
    args = args[2:]

path = Path(args[-1]).name

if args[:2] == ['mesh', 'export']:
    out_dir = Path(args[args.index('--out-dir') + 1])
    out_dir.mkdir(parents=True, exist_ok=True)
    if path == 'P_Modul_01.nmo':
        (out_dir / 'frame_100.obj').write_text('v -1 -1 -1\nv 1 1 1\n')
        (out_dir / 'key_101.obj').write_text('v -0.5 -0.5 -0.5\nv 0.5 0.5 0.5\n')
    elif path == 'P_Modul_17.nmo':
        (out_dir / 'arms_100.obj').write_text('v -2 0 -2\nv 2 1 2\n')
    elif path == 'P_Modul_37.nmo':
        (out_dir / 'bridge_100.obj').write_text('v -1 0 -1\nv 1 0.5 1\n')
        (out_dir / 'hull_201.obj').write_text('v 0 0 0\nv 1 0 0\nv 0 1 0\n')
        (out_dir / 'hull_202.obj').write_text('v 1 0 0\nv 2 0 0\nv 1 1 0\n')
        (out_dir / 'hull_203.obj').write_text('v 2 0 0\nv 3 0 0\nv 2 1 0\n')
    sys.exit(0)

if args[:3] == ['object', 'export', '--class']:
    cls = args[3]
    if path == 'P_Modul_01.nmo':
        objs = [
            {'id': 1, 'name': 'M01_Frame', 'class_name': 'CK3dEntity', 'fields': [
                {'name': 'current_mesh', 'value': 100},
                {'name': 'world_matrix', 'value': '[1,0,0,0;0,1,0,0;0,0,1,0;0,0,0,1]'}
            ]},
            {'id': 2, 'name': 'M01_Key', 'class_name': 'CK3dEntity', 'fields': [
                {'name': 'current_mesh', 'value': 101},
                {'name': 'world_matrix', 'value': '[1,0,0,0;0,1,0,0;0,0,1,0;5,0,0,1]'}
            ]},
            {'id': 3, 'name': 'M01_Pt1', 'class_name': 'CK3dEntity', 'fields': [
                {'name': 'world_matrix', 'value': '[1,0,0,0;0,1,0,0;0,0,1,0;1,2,3,1]'}
            ]},
            {'id': 4, 'name': 'M01_Pt2', 'class_name': 'CK3dEntity', 'fields': [
                {'name': 'world_matrix', 'value': '[1,0,0,0;0,1,0,0;0,0,1,0;1,2,6,1]'}
            ]},
            {'id': 10, 'name': 'TgtFrame', 'class_name': 'CKParameterLocal', 'fields': [{'name': 'object_ref', 'value': 1}]},
            {'id': 11, 'name': 'TgtKey', 'class_name': 'CKParameterLocal', 'fields': [{'name': 'object_ref', 'value': 2}]},
            {'id': 12, 'name': 'BoolTrue', 'class_name': 'CKParameterLocal', 'fields': []},
            {'id': 13, 'name': 'BoolFalse', 'class_name': 'CKParameterLocal', 'fields': []},
            {'id': 14, 'name': 'FixCube Object', 'class_name': 'CKParameterLocal', 'fields': []},
            {'id': 15, 'name': 'Pt1Ref', 'class_name': 'CKParameterLocal', 'fields': [{'name': 'object_ref', 'value': 3}]},
            {'id': 16, 'name': 'Pt2Ref', 'class_name': 'CKParameterLocal', 'fields': [{'name': 'object_ref', 'value': 4}]},
        ]
        if cls == 'CK3dEntity':
            objs = [o for o in objs if o['class_name'] == 'CK3dEntity']
        print(json.dumps({'data': {'objects': objs}}))
    elif path == 'P_Modul_17.nmo':
        if cls == 'CK3dEntity':
            print(json.dumps({'data': {'objects': [
                {'id': 1, 'name': 'Modul17_Dreharme', 'fields': [
                    {'name': 'current_mesh', 'value': 100},
                    {'name': 'world_matrix', 'value': '[1,0,0,0;0,1,0,0;0,0,1,0;0,0,0,1]'}
                ]},
                {'id': 2, 'name': 'P_Modul_17_HingeFrame', 'fields': [
                    {'name': 'world_matrix', 'value': '[1,0,0,0;0,1,0,0;0,0,1,0;0,2,0,1]'}
                ]}
            ]}}))
        elif cls == 'CKParameterLocal':
            print(json.dumps({'data': {'objects': [
                {'id': 50, 'name': 'Limitations (-180 to 180 degree)', 'fields': []}
            ]}}))
    elif path == 'P_Modul_37.nmo':
        if cls == 'CK3dEntity':
            print(json.dumps({'data': {'objects': [
                {'id': 1, 'name': 'P_Modul_37_Bridge', 'fields': [
                    {'name': 'current_mesh', 'value': 100},
                    {'name': 'world_matrix', 'value': '[1,0,0,0;0,1,0,0;0,0,1,0;0,0,0,1]'}
                ]},
                {'id': 2, 'name': 'P_Modul_37_HingeFrame', 'fields': [
                    {'name': 'world_matrix', 'value': '[1,0,0,0;0,1,0,0;0,0,1,0;0,0,0,1]'}
                ]}
            ]}}))
        elif cls == 'CKParameterLocal':
            print(json.dumps({'data': {'objects': [
                {'id': 50, 'name': 'Limitations (-180 to 180 degree)', 'fields': []},
                {'id': 61, 'name': 'C1', 'fields': [{'name': 'object_ref', 'value': 201}]},
                {'id': 62, 'name': 'C2', 'fields': [{'name': 'object_ref', 'value': 202}]},
                {'id': 63, 'name': 'C3', 'fields': [{'name': 'object_ref', 'value': 203}]},
            ]}}))
elif args[:2] == ['behavior', 'find']:
    if path == 'P_Modul_01.nmo':
        print(json.dumps({'data': {'results': [{'id': 500}, {'id': 501}, {'id': 502}]}}))
    elif path == 'P_Modul_37.nmo':
        print(json.dumps({'data': {'results': [{'id': 600}]}}))
elif args[:2] == ['behavior', 'show']:
    bid = int(args[2])
    if bid == 500:
        print(json.dumps({'data': {'id': 500, 'name': 'Physicalize', 'target_parameter_id': 10,
            'input_parameters': [{'name': 'Fixed ?', 'source_id': 12}, {'name': 'Start Frozen', 'source_id': 13}]}}))
    elif bid == 501:
        print(json.dumps({'data': {'id': 501, 'name': 'Physicalize', 'target_parameter_id': 11,
            'input_parameters': [{'name': 'Fixed ?', 'source_id': 13}, {'name': 'Start Frozen', 'source_id': 12}]}}))
    elif bid == 502:
        print(json.dumps({'data': {'id': 502, 'name': 'Set Physics Slider', 'target_parameter_id': 11,
            'input_parameters': [
                {'name': 'Limitations (meter)', 'source_id': 13},
                {'name': 'Object2', 'source_id': 14},
                {'name': 'Axis first Point', 'source_id': 15},
                {'name': 'Axis second Point', 'source_id': 16},
            ]}}))
    elif bid == 600:
        print(json.dumps({'data': {'id': 600, 'name': 'Physicalize', 'target_parameter_id': 1,
            'input_parameters': [
                {'name': 'convex 1', 'source_id': 61},
                {'name': 'convex 2', 'source_id': 62},
                {'name': 'convex 3', 'source_id': 63},
            ]}}))
elif args[:2] == ['parameter', 'show']:
    pid = int(args[2])
    val = 'true' if pid == 12 else 'false'
    print(json.dumps({'data': {'value': val}}))
)");

    btk::core::Nmo nmo(mock_nmo.string(), false);
    const std::string json_out = btk::extract::measure_motions_json(game, nmo, true);
    auto doc = btk::core::JsonDoc::parse(json_out);
    yyjson_val* recipes = yyjson_obj_get(doc.root(), "recipes");
    REQUIRE(recipes != nullptr);

    // Check P_Modul_01 assembly contracts, joints, body matrix + points
    yyjson_val* m01 = yyjson_obj_get(recipes, "P_Modul_01");
    REQUIRE(m01 != nullptr);
    CHECK(btk::core::json_str(m01, "type").value_or("") == "assembly");
    yyjson_val* m01_bodies = yyjson_obj_get(m01, "bodies");
    yyjson_val* key_body = yyjson_obj_get(m01_bodies, "M01_Key");
    REQUIRE(key_body != nullptr);
    CHECK(yyjson_arr_size(yyjson_obj_get(key_body, "mesh_box")) == 6);
    CHECK(yyjson_arr_size(yyjson_obj_get(key_body, "matrix")) == 16);
    yyjson_val* pts = yyjson_obj_get(key_body, "points");
    REQUIRE(yyjson_arr_size(pts) == 8);
    // Translated by +5 along X from [-0.5, 0.5] -> first corner X should be 4.5
    CHECK(yyjson_get_num(yyjson_arr_get(yyjson_arr_get(pts, 0), 0)) == Approx(4.5));

    yyjson_val* contracts = yyjson_obj_get(m01, "contracts");
    yyjson_val* key_contract = yyjson_obj_get(contracts, "M01_Key");
    REQUIRE(key_contract != nullptr);
    CHECK(btk::core::json_str(key_contract, "type").value_or("") == "slider");
    CHECK(btk::core::json_bool(key_contract, "physical").value_or(false) == true);
    CHECK(btk::core::json_bool(key_contract, "start_frozen").value_or(false) == true);
    yyjson_val* joints = yyjson_obj_get(m01, "joints");
    REQUIRE(yyjson_arr_size(joints) == 1);
    yyjson_val* j0 = yyjson_arr_get(joints, 0);
    CHECK(btk::core::json_str(j0, "type").value_or("") == "slider");
    CHECK(btk::core::json_str(j0, "other").value_or("") == "FixCube");
    CHECK(btk::core::json_bool(j0, "limits_enabled").value_or(true) == false);

    // Check P_Modul_37 collision_hulls & stop_runtime
    yyjson_val* m37 = yyjson_obj_get(recipes, "P_Modul_37");
    REQUIRE(m37 != nullptr);
    yyjson_val* sr = yyjson_obj_get(m37, "stop_runtime");
    REQUIRE(sr != nullptr);
    CHECK(btk::core::json_str(sr, "template").value_or("") == "3D Entities/Levelinit.nmo");
    CHECK(btk::core::json_str(sr, "sha256").value_or("").size() == 64);
    yyjson_val* bridge_body = yyjson_obj_get(yyjson_obj_get(m37, "bodies"), "P_Modul_37_Bridge");
    REQUIRE(bridge_body != nullptr);
    CHECK(yyjson_arr_size(yyjson_obj_get(bridge_body, "collision_hulls")) == 3);
}

TEST_CASE("unpack::unpack_level handles all 8 script classes, parent/camera/light, material disambiguation, data_arrays, and script_graphs", "[extract][unpack]") {
    TempDir tmp("unpack");
    const auto src_nmo = tmp.path / "synth_level.nmo";
    write_file(src_nmo, "SYNTH_NMO");

    const auto mock_nmo = tmp.path / "mock_nmo.py";
    write_executable_script(mock_nmo, R"(#!/usr/bin/env python3
import json, struct, sys
from pathlib import Path

args = sys.argv[1:]
if args[:2] == ['-f', 'json']:
    args = args[2:]

if args[:2] == ['object', 'list']:
    print(json.dumps({'data': {'objects': [
        {'id': 1, 'class_id': 1, 'class': 'CKMaterial', 'name': 'SharedMat'},
        {'id': 2, 'class_id': 1, 'class': 'CKMaterial', 'name': 'SharedMat'},
        {'id': 3, 'class_id': 2, 'class': 'CKMesh', 'name': 'BoxMesh'},
        {'id': 4, 'class_id': 3, 'class': 'CK3dObject', 'name': 'ParentBox'},
        {'id': 5, 'class_id': 4, 'class': 'CKTargetCamera', 'name': 'Cam1'},
        {'id': 6, 'class_id': 5, 'class': 'CKLight', 'name': 'Sun1'},
        {'id': 7, 'class_id': 6, 'class': 'CKDataArray', 'name': 'ConfigTable'},
        {'id': 8, 'class_id': 7, 'class': 'CKBehavior', 'name': 'MainScript'},
        {'id': 9, 'class_id': 8, 'class': 'CKBehaviorIO', 'name': 'In'},
        {'id': 10, 'class_id': 7, 'class': 'CKBehavior', 'name': 'ChildBB'},
        {'id': 11, 'class_id': 8, 'class': 'CKBehaviorIO', 'name': 'In'},
        {'id': 12, 'class_id': 9, 'class': 'CKBehaviorLink', 'name': ''},
        {'id': 13, 'class_id': 10, 'class': 'CKParameterLocal', 'name': 'Count'},
        {'id': 14, 'class_id': 11, 'class': 'CKParameterIn', 'name': 'TargetPin'},
        {'id': 15, 'class_id': 12, 'class': 'CKParameterOut', 'name': 'OutPin'},
        {'id': 16, 'class_id': 13, 'class': 'CKParameterOperation', 'name': 'Op1'},
        {'id': 17, 'class_id': 14, 'class': 'CKParameter', 'name': 'BareParam'},
        {'id': 18, 'class_id': 15, 'class': 'CKGroup', 'name': 'MyGroup'},
    ]}}))
elif args[:3] == ['object', 'export', '--class']:
    cls = args[3]
    if cls == 'CKMaterial':
        print(json.dumps({'data': {'objects': [
            {'id': 1, 'class_name': 'CKMaterial', 'name': 'SharedMat', 'fields': [
                {'name': 'diffuse', 'value': [{'value': 1.0}, {'value': 0.0}, {'value': 0.0}, {'value': 1.0}]},
                {'name': 'ambient', 'value': [{'value': 0.1}, {'value': 0.1}, {'value': 0.1}, {'value': 1.0}]},
                {'name': 'specular', 'value': [{'value': 0.0}, {'value': 0.0}, {'value': 0.0}, {'value': 1.0}]},
                {'name': 'emissive', 'value': [{'value': 0.0}, {'value': 0.0}, {'value': 0.0}, {'value': 1.0}]},
                {'name': 'power', 'value': 0.0}
            ]},
            {'id': 2, 'class_name': 'CKMaterial', 'name': 'SharedMat', 'fields': [
                {'name': 'diffuse', 'value': [{'value': 0.0}, {'value': 0.0}, {'value': 1.0}, {'value': 1.0}]},
                {'name': 'ambient', 'value': [{'value': 0.1}, {'value': 0.1}, {'value': 0.1}, {'value': 1.0}]},
                {'name': 'specular', 'value': [{'value': 0.0}, {'value': 0.0}, {'value': 0.0}, {'value': 1.0}]},
                {'name': 'emissive', 'value': [{'value': 0.0}, {'value': 0.0}, {'value': 0.0}, {'value': 1.0}]},
                {'name': 'power', 'value': 0.0}
            ]}
        ]}}))
    elif cls == 'CKGroup':
        print(json.dumps({'data': {'objects': [
            {'id': 18, 'class_name': 'CKGroup', 'name': 'MyGroup', 'fields': [
                {'name': 'object_ids', 'items': [4]}
            ]}
        ]}}))
    elif cls == 'CKMesh':
        print(json.dumps({'data': {'objects': [
            {'id': 3, 'class_name': 'CKMesh', 'name': 'BoxMesh', 'fields': [
                {'name': 'material_groups', 'items': [
                    {'fields': [{'name': 'material', 'value': 0}]},
                    {'fields': [{'name': 'material', 'value': 2}]}
                ]},
                {'name': 'vertices', 'items': [
                    {'fields': [{'name': 'position', 'value': '0,0,0'}, {'name': 'normal', 'value': '0,1,0'}, {'name': 'uv', 'value': '0,0'}]},
                    {'fields': [{'name': 'position', 'value': '1,0,0'}, {'name': 'normal', 'value': '0,1,0'}, {'name': 'uv', 'value': '1,0'}]},
                    {'fields': [{'name': 'position', 'value': '0,0,1'}, {'name': 'normal', 'value': '0,1,0'}, {'name': 'uv', 'value': '0,1'}]}
                ]},
                {'name': 'face_vertex_indices', 'items': [0, 1, 2, 0, 2, 1]},
                {'name': 'faces', 'items': [
                    {'fields': [{'name': 'material_group_idx', 'value': 0}]},
                    {'fields': [{'name': 'material_group_idx', 'value': 1}]}
                ]},
                {'name': 'vertex_colors', 'items': ['255, 0, 0', '0, 255, 0', '0, 0, 255']},
                {'name': 'zero_normals_stored', 'value': False}
            ]}
        ]}}))
    elif cls == 'CKBeObject':
        print(json.dumps({'data': {'objects': [
            {'id': 4, 'class_name': 'CK3dObject', 'name': 'ParentBox', 'fields': [
                {'name': 'current_mesh', 'value': 3},
                {'name': 'world_matrix', 'value': '[1,0,0,0;0,1,0,0;0,0,1,0;0,0,0,1]'},
                {'name': 'visibility_flags', 'value': 'CK_OBJECT_INTERFACEOBJ'},
                {'name': 'has_single_activity', 'value': True},
                {'name': 'single_activity_flags', 'value': 65, 'raw_hex': '41000000'},
                {'name': 'scripts', 'items': [8]}
            ]},
            {'id': 5, 'class_name': 'CKTargetCamera', 'name': 'Cam1', 'fields': [
                {'name': 'parent', 'value': 4},
                {'name': 'world_matrix', 'value': '[1,0,0,0;0,1,0,0;0,0,1,0;0,5,-10,1]'},
                {'name': 'visibility_flags', 'value': ''},
                {'name': 'fov', 'value': 0.785398},
                {'name': 'near_plane', 'value': 0.5},
                {'name': 'far_plane', 'value': 1000.0},
                {'name': 'target', 'value': 4}
            ]},
            {'id': 6, 'class_name': 'CKLight', 'name': 'Sun1', 'fields': [
                {'name': 'world_matrix', 'value': '[1,0,0,0;0,1,0,0;0,0,1,0;0,20,0,1]'},
                {'name': 'visibility_flags', 'value': 'CK_OBJECT_INTERFACEOBJ'},
                {'name': 'light_data', 'value': [
                    {'name': 'type', 'value': 'VX_LIGHTDIREC'},
                    {'name': 'diffuse', 'value': [{'name': 'r', 'value': 1.0}, {'name': 'g', 'value': 0.9}, {'name': 'b', 'value': 0.8}, {'name': 'a', 'value': 1.0}]},
                    {'name': 'range', 'value': 2500.0}
                ]}
            ]},
            {'id': 7, 'class_name': 'CKDataArray', 'name': 'ConfigTable', 'fields': [
                {'name': 'order', 'value': 0},
                {'name': 'column_index', 'value': 0},
                {'name': 'key_column', 'value': 0},
                {'name': 'column_formats', 'items': [
                    {'fields': [{'name': 'parameter_type_guid', 'value': '{00000000-00000000}'}]},
                    {'fields': [{'name': 'parameter_type_guid', 'value': '{6BD010E2-115617EA}'}]}
                ]}
            ]}
        ]}}))
    elif cls == 'CKBehavior':
        print(json.dumps({'data': {'objects': [
            {'id': 8, 'class_name': 'CKBehavior', 'name': 'MainScript', 'fields': [
                {'name': 'flags', 'value': 2},
                {'name': 'inputs', 'items': [9]},
                {'name': 'sub_behaviors', 'items': [10]},
                {'name': 'sub_behavior_links', 'items': [12]},
                {'name': 'local_parameters', 'items': [13]}
            ]},
            {'id': 10, 'class_name': 'CKBehavior', 'name': 'ChildBB', 'fields': [
                {'name': 'flags', 'value': 0x8000},
                {'name': 'block_guid', 'value': '{12345678-9ABCDEF0}'},
                {'name': 'inputs', 'items': [11]},
                {'name': 'in_parameters', 'items': [14]}
            ]}
        ]}}))
    elif cls == 'CKBehaviorIO':
        print(json.dumps({'data': {'objects': [
            {'id': 9, 'class_name': 'CKBehaviorIO', 'name': 'In', 'fields': [{'name': 'old_flags', 'value': 0x0100}]},
            {'id': 11, 'class_name': 'CKBehaviorIO', 'name': 'In', 'fields': [{'name': 'old_flags', 'value': 0}]}
        ]}}))
    elif cls == 'CKBehaviorLink':
        print(json.dumps({'data': {'objects': [
            {'id': 12, 'class_name': 'CKBehaviorLink', 'name': '', 'fields': [
                {'name': 'in_io', 'value': 9},
                {'name': 'out_io', 'value': 11},
                {'name': 'initial_activation_delay', 'value': 2}
            ]}
        ]}}))
    elif cls == 'CKParameterIn':
        print(json.dumps({'data': {'objects': [
            {'id': 14, 'class_name': 'CKParameterIn', 'name': 'TargetPin', 'fields': [
                {'name': 'type_guid', 'value': '{5A5716FD-44E276D7}'},
                {'name': 'source', 'value': 13}
            ]}
        ]}}))
    elif cls == 'CKParameter':
        print(json.dumps({'data': {'objects': [
            {'id': 13, 'class_name': 'CKParameterLocal', 'name': 'Count', 'fields': [
                {'name': 'has_state', 'value': True},
                {'name': 'mode', 'value': 'CKPARAM_MODE_BUFFER'},
                {'name': 'type_guid', 'value': '{5A5716FD-44E276D7}'},
                {'name': 'buffer_data', 'raw_hex': '2a000000'}
            ]}
        ]}}))
    else:
        print(json.dumps({'data': {'objects': []}}))
elif args[:2] == ['mesh', 'export']:
    pass
elif args[:3] == ['data', 'show', '--id']:
    print(json.dumps({'data': {'columns': [{'name': 'Obj', 'type': 'object'}, {'name': 'Param', 'type': 'parameter'}]}}))
elif args[:3] == ['data', 'dump', '--id']:
    print(json.dumps({'data': {'rows': [[4, 17]]}}))
elif args[:2] == ['parameter', 'show']:
    print(json.dumps({'data': {'mode': 'object', 'object_id': 5, 'value': '#5 Cam1'}}))
)");

    const auto out_dir = tmp.path / "unpacked";
    btk::core::Nmo nmo(mock_nmo.string(), false);
    auto res = btk::extract::unpack_level(src_nmo, out_dir, nmo);

    CHECK(res.counts.objects == 4);
    CHECK(res.counts.meshes == 1);
    CHECK(res.counts.materials == 2);
    CHECK(res.counts.groups == 1);
    CHECK(res.counts.scripts == 1);
    CHECK(res.counts.behaviors == 2);
    CHECK(res.counts.data_arrays == 1);

    // Check manifest.json
    auto mdoc = btk::core::JsonDoc::parse_file(out_dir / "manifest.json");
    yyjson_val* mats = yyjson_obj_get(mdoc.root(), "materials");
    REQUIRE(yyjson_arr_size(mats) == 2);
    CHECK(btk::core::json_str(yyjson_arr_get(mats, 0), "name").value_or("") == "SharedMat");
    CHECK(btk::core::json_str(yyjson_arr_get(mats, 1), "name").value_or("") == "SharedMat__2");

    yyjson_val* objs = yyjson_obj_get(yyjson_arr_get(yyjson_obj_get(mdoc.root(), "scenes"), 0), "objects");
    REQUIRE(yyjson_arr_size(objs) == 4);
    yyjson_val* parent_box = yyjson_arr_get(objs, 0);
    yyjson_val* cam1 = yyjson_arr_get(objs, 1);
    yyjson_val* sun1 = yyjson_arr_get(objs, 2);

    // Activity flags are omitted on CK3dObject (unsupported by nmo_object_edit_set_fields)
    CHECK(yyjson_obj_get(parent_box, "fields") == nullptr);

    // Parent, camera, and light
    CHECK(btk::core::json_str(cam1, "parent").value_or("") == "ParentBox");
    CHECK(btk::core::json_bool(cam1, "visible").value_or(true) == false);
    yyjson_val* cam_cfg = yyjson_obj_get(cam1, "camera");
    REQUIRE(cam_cfg != nullptr);
    CHECK(btk::core::json_num(cam_cfg, "fov").value_or(0.0) == Approx(0.785398));
    CHECK(btk::core::json_str(cam_cfg, "target").value_or("") == "ParentBox");

    yyjson_val* lgt_cfg = yyjson_obj_get(sun1, "light");
    REQUIRE(lgt_cfg != nullptr);
    CHECK(btk::core::json_str(lgt_cfg, "type").value_or("") == "directional");
    CHECK(btk::core::json_num(lgt_cfg, "range").value_or(0.0) == Approx(2500.0));

    // Check OBJ mesh: vertex_rgb, unassigned face BEFORE usemtl, disambiguated usemtl SharedMat__2
    const std::string obj_rel(btk::core::json_str(yyjson_obj_get(parent_box, "mesh"), "obj").value_or(""));
    const std::string obj_txt = read_text(out_dir / obj_rel);
    CHECK(obj_txt.find("v 0 0 0 1 0 0\n") != std::string::npos);
    const auto pos_unassigned = obj_txt.find("f 1/1/1 2/2/2 3/3/3\n");
    const auto pos_usemtl = obj_txt.find("usemtl SharedMat__2\n");
    const auto pos_assigned = obj_txt.find("f 1/1/1 3/3/3 2/2/2\n");
    REQUIRE(pos_unassigned != std::string::npos);
    REQUIRE(pos_usemtl != std::string::npos);
    REQUIRE(pos_assigned != std::string::npos);
    CHECK(pos_unassigned < pos_usemtl);
    CHECK(pos_usemtl < pos_assigned);

    // Check data_arrays.json object & parameter rebinding anchors
    auto dadoc = btk::core::JsonDoc::parse_file(out_dir / "data_arrays.json");
    yyjson_val* da0 = yyjson_arr_get(yyjson_obj_get(dadoc.root(), "arrays"), 0);
    REQUIRE(da0 != nullptr);
    yyjson_val* row0 = yyjson_arr_get(yyjson_obj_get(da0, "rows"), 0);
    REQUIRE(yyjson_arr_size(row0) == 2);
    CHECK(btk::core::json_str(yyjson_arr_get(row0, 0), "name").value_or("") == "ParentBox");
    yyjson_val* p_cell = yyjson_obj_get(yyjson_arr_get(row0, 1), "object");
    REQUIRE(p_cell != nullptr);
    CHECK(btk::core::json_str(p_cell, "name").value_or("") == "Cam1");
    CHECK(btk::core::json_str(p_cell, "class").value_or("") == "CKTargetCamera");

    // Check script_graphs.json
    auto sgdoc = btk::core::JsonDoc::parse_file(out_dir / "script_graphs.json");
    yyjson_val* sarr = yyjson_obj_get(sgdoc.root(), "scripts");
    REQUIRE(yyjson_arr_size(sarr) == 1);
    yyjson_val* s0 = yyjson_arr_get(sarr, 0);
    CHECK(btk::core::json_str(s0, "name").value_or("") == "MainScript");
    CHECK(btk::core::json_str(yyjson_obj_get(s0, "owner"), "name").value_or("") == "ParentBox");
    yyjson_val* lp0 = yyjson_arr_get(yyjson_obj_get(s0, "local_parameters"), 0);
    CHECK(btk::core::json_int(lp0, "int").value_or(0) == 42);
    yyjson_val* sub0 = yyjson_arr_get(yyjson_obj_get(s0, "sub_behaviors"), 0);
    CHECK(btk::core::json_str(sub0, "kind").value_or("") == "bb");
    CHECK(btk::core::json_str(sub0, "block_guid").value_or("") == "{12345678-9ABCDEF0}");
    yyjson_val* lk0 = yyjson_arr_get(yyjson_obj_get(s0, "links"), 0);
    CHECK(btk::core::json_int(lk0, "delay").value_or(0) == 2);
}

TEST_CASE("unpack::unpack_level prefers value over raw_hex for ids and emits null for 0xFFFFFFFF object_ref", "[extract][unpack]") {
    TempDir tmp("unpack_reg");
    const auto src_nmo = tmp.path / "reg_level.nmo";
    write_file(src_nmo, "SYNTH_NMO");

    const auto mock_nmo = tmp.path / "mock_nmo.py";
    write_executable_script(mock_nmo, R"(#!/usr/bin/env python3
import json, struct, sys

args = sys.argv[1:]
if args[:2] == ['-f', 'json']:
    args = args[2:]

if args[:2] == ['object', 'list']:
    print(json.dumps({'data': {'objects': [
        {'id': 3, 'class_id': 2, 'class': 'CKMesh', 'name': 'MeshOne'},
        {'id': 4, 'class_id': 3, 'class': 'CK3dObject', 'name': 'ActorObj'},
        {'id': 5, 'class_id': 3, 'class': 'CK3dObject', 'name': 'RotObj'},
        {'id': 6, 'class_id': 1, 'class': 'CKBeObject', 'name': 'HostBe'},
        {'id': 7, 'class_id': 2, 'class': 'CKMesh', 'name': 'ColHull_Mesh'},
        {'id': 8, 'class_id': 7, 'class': 'CKBehavior', 'name': 'ActorScript'},
        {'id': 9, 'class_id': 8, 'class': 'CKTexture', 'name': 'SmokeTex'},
        {'id': 13, 'class_id': 10, 'class': 'CKParameterLocal', 'name': 'UnlinkedTarget'},
        {'id': 14, 'class_id': 10, 'class': 'CKParameterLocal', 'name': 'HullRef'},
        {'id': 15, 'class_id': 10, 'class': 'CKParameterLocal', 'name': 'TexRef'},
    ]}}))
elif args[:3] == ['object', 'export', '--class']:
    cls = args[3]
    if cls == 'CKTexture':
        print(json.dumps({'data': {'objects': [
            {'id': 9, 'class_name': 'CKTexture', 'name': 'SmokeTex', 'fields': [
                {'name': 'bitmap_kind', 'value': 0},
                {'name': 'slot_filenames', 'items': ['"SmokeTex.bmp"']},
                {'name': 'has_desired_video_format', 'value': True},
                {'name': 'desired_video_format', 'value': '_16_ARGB1555'}
            ]}
        ]}}))
    elif cls == 'CKMesh':
        print(json.dumps({'data': {'objects': [
            {'id': 3, 'class_name': 'CKMesh', 'name': 'MeshOne', 'fields': [
                {'name': 'vertices', 'items': [
                    {'fields': [{'name': 'position', 'value': '0,0,0'}, {'name': 'normal', 'value': '0,1,0'}, {'name': 'uv', 'value': '0,0'}]},
                    {'fields': [{'name': 'position', 'value': '1,0,0'}, {'name': 'normal', 'value': '0,1,0'}, {'name': 'uv', 'value': '1,0'}]},
                    {'fields': [{'name': 'position', 'value': '0,0,1'}, {'name': 'normal', 'value': '0,1,0'}, {'name': 'uv', 'value': '0,1'}]}
                ]},
                {'name': 'face_vertex_indices', 'items': [0, 1, 2]},
                {'name': 'zero_normals_stored', 'value': False}
            ]},
            {'id': 7, 'class_name': 'CKMesh', 'name': 'ColHull_Mesh', 'fields': []}
        ]}}))
    elif cls == 'CKBeObject':
        rot_hex = struct.pack('<16f', 0.0, 0.0, -1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0).hex().upper()
        print(json.dumps({'data': {'objects': [
            {'id': 4, 'class_name': 'CK3dObject', 'name': 'ActorObj', 'fields': [
                {'name': 'current_mesh', 'value': 3, 'raw_hex': '020000000300000001000000'},
                {'name': 'world_matrix',
                 'value': '(1, 0, 0, 0; 0, 1, 0, 0; 0, 0, 1, 0; 54.0956, 12.7619, -153.086, 1)',
                 'raw_hex': '0000803F000000000000000000000000000000000000803F000000000000000000000000000000000000803F00000000EB615842E1304C41181619C30000803F'},
                {'name': 'visibility_flags', 'value': 'CK_OBJECT_INTERFACEOBJ'},
                {'name': 'has_single_activity', 'value': True},
                {'name': 'single_activity_flags', 'value': 'CK_OBJECT_ACTIVE', 'raw_hex': '41000000'},
                {'name': 'priority', 'value': 3},
                {'name': 'scripts', 'items': [8]}
            ]},
            {'id': 5, 'class_name': 'CK3dObject', 'name': 'RotObj', 'fields': [
                {'name': 'world_matrix', 'value': '[0,0,-1,0;0,1,0,0;1,0,0,0;0,0,0,1]', 'raw_hex': rot_hex},
                {'name': 'visibility_flags', 'value': 'CK_OBJECT_INTERFACEOBJ'}
            ]},
            {'id': 6, 'class_name': 'CKBeObject', 'name': 'HostBe', 'fields': [
                {'name': 'has_single_activity', 'value': True},
                {'name': 'single_activity_flags', 'value': 'CK_OBJECT_ACTIVE', 'raw_hex': '41000000'},
                {'name': 'priority', 'value': 7}
            ]}
        ]}}))
    elif cls == 'CKBehavior':
        print(json.dumps({'data': {'objects': [
            {'id': 8, 'class_name': 'CKBehavior', 'name': 'ActorScript', 'fields': [
                {'name': 'flags', 'value': 'CKBEHAVIOR_SCRIPT', 'raw_hex': '02000000'},
                {'name': 'local_parameters', 'items': [13, 14, 15]}
            ]}
        ]}}))
    elif cls == 'CKParameter':
        print(json.dumps({'data': {'objects': [
            {'id': 13, 'class_name': 'CKParameterLocal', 'name': 'UnlinkedTarget', 'fields': [
                {'name': 'has_state', 'value': True},
                {'name': 'mode', 'value': 'CKPARAM_MODE_OBJECT'},
                {'name': 'type_guid', 'value': '{310C15F9-09214A8F}'},
                {'name': 'object_ref', 'value': 4294967295}
            ]},
            {'id': 14, 'class_name': 'CKParameterLocal', 'name': 'HullRef', 'fields': [
                {'name': 'has_state', 'value': True},
                {'name': 'mode', 'value': 'CKPARAM_MODE_OBJECT'},
                {'name': 'type_guid', 'value': '{310C15F9-09214A8F}'},
                {'name': 'object_ref', 'value': 7}
            ]},
            {'id': 15, 'class_name': 'CKParameterLocal', 'name': 'TexRef', 'fields': [
                {'name': 'has_state', 'value': True},
                {'name': 'mode', 'value': 'CKPARAM_MODE_OBJECT'},
                {'name': 'type_guid', 'value': '{310C15F9-09214A8F}'},
                {'name': 'object_ref', 'value': 9}
            ]}
        ]}}))
    else:
        print(json.dumps({'data': {'objects': []}}))
elif args[:2] == ['mesh', 'export']:
    pass
)");

    const auto out_dir = tmp.path / "unpacked";
    btk::core::Nmo nmo(mock_nmo.string(), false);
    auto res = btk::extract::unpack_level(src_nmo, out_dir, nmo);

    CHECK(res.warnings.empty());
    CHECK(res.counts.meshes == 1);
    CHECK(res.counts.scripts == 1);

    auto mdoc = btk::core::JsonDoc::parse_file(out_dir / "manifest.json");
    yyjson_val* mats = yyjson_obj_get(mdoc.root(), "materials");
    REQUIRE(yyjson_arr_size(mats) == 1);
    yyjson_val* m0 = yyjson_arr_get(mats, 0);
    CHECK(btk::core::json_str(m0, "texture_name").value_or("") == "SmokeTex");
    CHECK(btk::core::json_str(m0, "texture").value_or("") == "SmokeTex.bmp");
    CHECK(btk::core::json_str(m0, "texture_save").value_or("") == "external");
    CHECK(btk::core::json_str(m0, "texture_format").value_or("") == "argb1555");

    yyjson_val* objs = yyjson_obj_get(yyjson_arr_get(yyjson_obj_get(mdoc.root(), "scenes"), 0), "objects");
    REQUIRE(yyjson_arr_size(objs) == 4);
    yyjson_val* actor = yyjson_arr_get(objs, 0);
    REQUIRE(yyjson_obj_get(actor, "mesh") != nullptr);
    yyjson_val* pos = yyjson_obj_get(yyjson_obj_get(actor, "transform"), "position");
    REQUIRE(yyjson_arr_size(pos) == 3);
    CHECK(yyjson_get_num(yyjson_arr_get(pos, 0)) == Approx(54.09562301635742).margin(1e-6));
    CHECK(yyjson_get_num(yyjson_arr_get(pos, 2)) == Approx(-153.0863037109375).margin(1e-6));
    CHECK(yyjson_obj_get(actor, "fields") == nullptr);

    yyjson_val* rot = yyjson_arr_get(objs, 1);
    yyjson_val* rot_tr = yyjson_obj_get(rot, "transform");
    CHECK(yyjson_obj_get(rot_tr, "matrix") != nullptr);

    yyjson_val* host_be = yyjson_arr_get(objs, 2);
    CHECK(btk::core::json_str(host_be, "class").value_or("") == "CKBeObject");
    yyjson_val* hfields = yyjson_obj_get(host_be, "fields");
    REQUIRE(hfields != nullptr);
    CHECK(btk::core::json_str(hfields, "has_single_activity").value_or("") == "true");
    CHECK(btk::core::json_str(hfields, "single_activity_flags").value_or("") == "65");
    CHECK(btk::core::json_str(hfields, "priority").value_or("") == "7");

    yyjson_val* unattached_mesh = yyjson_arr_get(objs, 3);
    CHECK(btk::core::json_str(unattached_mesh, "name").value_or("") == "ColHull_Mesh");
    CHECK(btk::core::json_str(unattached_mesh, "class").value_or("") == "CKMesh");

    auto sgdoc = btk::core::JsonDoc::parse_file(out_dir / "script_graphs.json");
    yyjson_val* sarr = yyjson_obj_get(sgdoc.root(), "scripts");
    REQUIRE(yyjson_arr_size(sarr) == 1);
    yyjson_val* s0 = yyjson_arr_get(sarr, 0);
    yyjson_val* lparams = yyjson_obj_get(s0, "local_parameters");
    REQUIRE(yyjson_arr_size(lparams) == 3);
    yyjson_val* obj_val = yyjson_obj_get(yyjson_arr_get(lparams, 0), "object");
    REQUIRE(obj_val != nullptr);
    CHECK(yyjson_is_null(obj_val));
    CHECK(btk::core::json_str(yyjson_obj_get(yyjson_arr_get(lparams, 1), "object"), "name").value_or("") == "ColHull_Mesh");
    CHECK(btk::core::json_str(yyjson_obj_get(yyjson_arr_get(lparams, 2), "object"), "name").value_or("") == "SmokeTex");
}
#endif


TEST_CASE("Element cache checks require catalog coverage and never repair inputs", "[extract][elements]") {
    TempDir tmp("cache");
    const auto index = tmp.path / "resource_index.json";
    write_file(index, R"({"schema_version":1,"resources":{}})");
    const auto missing = btk::extract::stale_resources(tmp.path, tmp.path);
    CHECK(std::find(missing.begin(), missing.end(), "FanTower") != missing.end());
    CHECK(std::filesystem::file_size(index) == std::string_view(R"({"schema_version":1,"resources":{}})").size());
    write_file(index, R"({"schema_version":2,"resources":{}})");
    CHECK(btk::extract::stale_resources(tmp.path) == std::vector<std::string>{"the index"});
}

TEST_CASE("Shadow reports retain every receiver and ordered pair behind sampled messages", "[extract]") {
    btk::extract::LevelCheckReport rep;
    rep.add("warning", "shadow_vertical_overlap", "sample");
    rep.add("warning", "shadow_aabb_bleed", "sample");
    rep.overlaps = {{"a","ma","wa"}, {"b","mb","wb"}};
    rep.bleeds.push_back({rep.overlaps[1], rep.overlaps[0]});
    auto doc = btk::core::JsonDoc::parse(rep.to_json("sample.nmo"));
    auto* items = yyjson_obj_get(doc.root(), "findings");
    CHECK(yyjson_arr_size(yyjson_obj_get(yyjson_arr_get(items, 0), "object_details")) == 2);
    auto* pair = yyjson_arr_get(yyjson_obj_get(yyjson_arr_get(items, 1), "pair_details"), 0);
    CHECK(btk::core::json_str(pair, "upper_world_sha256") == "wb");
    CHECK(btk::core::json_str(pair, "lower_world_sha256") == "wa");
}

TEST_CASE("Surface coverage counts only constraints that ran", "[extract][surfaces]") {
    btk::extract::SceneObject a;
    a.name = "a";
    a.packed = btk::core::pack_triangles({
        btk::core::Triangle{"Floor_Top", {{{0, 0, 0}, {0, 0, 2}, {2, 0, 0}}}, {}, {}}
    });
    auto b = a;
    b.name = "b";
    b.packed = btk::core::pack_triangles({
        btk::core::Triangle{"Floor_Top", {{{0, 0, 2}, {0, 0, 0}, {-2, 0, 0}}}, {}, {}}
    });
    auto empty = btk::extract::inspect_surfaces({a,b});
    auto doc = btk::core::JsonDoc::parse(empty.to_json());
    auto* coverage = yyjson_obj_get(doc.root(), "coverage");
    CHECK(btk::core::json_str(yyjson_obj_get(coverage, "joints"), "status") == "unchecked");
    auto spec = btk::core::JsonDoc::parse(R"({
        "joints":[{"left":"a","right":"b","start":[0,0,0],"end":[0,0,2]},
                  {"left":"a","right":"b","start":[0,0,0],"end":[0,0,0]}],
        "sweeps":[{"target":"a","to":[0,1,0],"avoid":"missing"},
                  {"target":"b","to":[0,0,"bad"],"avoid":"a"}]})");
    auto rep = btk::extract::inspect_surfaces({a,b}, spec.root());
    CHECK(rep.status == "failed");
    CHECK(rep.declared_joints == 2);
    CHECK(rep.joints == 1);
    CHECK(rep.declared_sweeps == 2);
    CHECK(rep.sweeps == 0);
    CHECK(rep.findings.size() == 3);
}

TEST_CASE("Sweeps can refine disconnected obstacle bounds without missing a wall", "[extract][surfaces]") {
    btk::extract::SceneObject deck, walls;
    deck.name = "deck";
    walls.name = "walls";
    deck.packed = btk::core::pack_triangles({
        btk::core::Triangle{"Floor_Top", {{{-1,0,-1},{0,0,1},{1,0,-1}}}, {}, {}}
    });
    walls.packed = btk::core::pack_triangles({
        btk::core::Triangle{"wall", {{{-3,-1,-2},{-3,1,-2},{-3,0,2}}}, {}, {}},
        btk::core::Triangle{"wall", {{{3,-1,-2},{3,1,-2},{3,0,2}}}, {}, {}}
    });
    auto doc = btk::core::JsonDoc::parse(R"({"sweeps":[
        {"target":"deck","avoid":"walls","to":[0,0,5],"obstacle_bounds":"triangles"},
        {"target":"deck","avoid":"walls","to":[2,0,0],"allow_touch":true,"obstacle_bounds":"triangles"},
        {"target":"deck","avoid":"walls","to":[5,0,0],"allow_touch":true,"obstacle_bounds":"triangles"}]})");
    auto report = btk::extract::inspect_surfaces({deck,walls}, doc.root());
    CHECK(report.sweeps == 3);
    REQUIRE(report.findings.size() == 1);
    CHECK(report.findings[0].kind == "swept_bounds_contact");
}

TEST_CASE("Coverage distinguishes intentional gaps, manual splices, missing faces, and not-applicable checks",
          "[extract][surfaces]") {
    auto box = [](std::string name, double x0, double x1, bool drop_top_tri = false) {
        btk::extract::SceneObject o;
        o.name = std::move(name);
        o.groups = {"Phys_Floors", "Shadow"};
        btk::core::Vec3d p000{x0, -2, -2}, p100{x1, -2, -2}, p101{x1, -2, 2}, p001{x0, -2, 2};
        btk::core::Vec3d p010{x0, 0, -2}, p110{x1, 0, -2}, p111{x1, 0, 2}, p011{x0, 0, 2};
        std::vector<btk::core::Triangle> tris;
        auto quad = [&](btk::core::Vec3d a, btk::core::Vec3d b, btk::core::Vec3d c, btk::core::Vec3d d,
                        std::string mat, bool skip_second = false) {
            tris.push_back({mat, {a, b, c}, {}, {}});
            if (!skip_second) tris.push_back({mat, {a, c, d}, {}, {}});
        };
        quad(p010, p011, p111, p110, "Floor_Top_Flat", drop_top_tri); // top (+Y)
        quad(p000, p100, p101, p001, "Floor_Side");                   // bottom (-Y)
        quad(p000, p001, p011, p010, "Floor_Side");                   // -X
        quad(p100, p110, p111, p101, "Floor_Side");                   // +X
        quad(p000, p010, p110, p100, "Floor_Side");                   // -Z
        quad(p001, p101, p111, p011, "Floor_Side");                   // +Z
        o.packed = btk::core::pack_triangles(tris);
        return o;
    };

    // 1. Two manually spliced closed slabs without joint declarations
    auto a = box("A", 0, 10);
    auto b = box("B", 10, 20);
    auto rep_manual = btk::extract::inspect_surfaces({a, b});
    CHECK(rep_manual.status == "passed");
    CHECK(rep_manual.detected_splices == 1);
    CHECK(rep_manual.declared_splices == 0);
    REQUIRE(rep_manual.uncovered_splices.size() == 1);
    CHECK(rep_manual.uncovered_splices[0].left == "A");
    CHECK(rep_manual.uncovered_splices[0].right == "B");
    CHECK(rep_manual.closed_shells == 2);
    CHECK(rep_manual.open_shells.empty());
    auto j_manual = btk::core::JsonDoc::parse(rep_manual.to_json());
    auto* cov = yyjson_obj_get(j_manual.root(), "coverage");
    CHECK(btk::core::json_str(yyjson_obj_get(cov, "splices"), "status") == "unchecked");
    CHECK(btk::core::json_str(yyjson_obj_get(cov, "missing_faces"), "status") == "checked");
    CHECK(btk::core::json_str(yyjson_obj_get(cov, "intentional_gaps"), "status") == "not_applicable");
    CHECK(btk::core::json_str(yyjson_obj_get(cov, "sweeps"), "status") == "not_applicable");

    // 2. Declare the joint between A and B -> splices becomes checked
    auto jspec = btk::core::JsonDoc::parse(R"({
        "joints":[{"id":"AB","scope":"top","left":["A"],"right":["B"],"start":[10,0,-2],"end":[10,0,2]}]
    })");
    auto rep_joint = btk::extract::inspect_surfaces({a, b}, jspec.root());
    CHECK(rep_joint.status == "passed");
    CHECK(rep_joint.checked_splices == 1);
    CHECK(rep_joint.uncovered_splices.empty());
    auto j_joint = btk::core::JsonDoc::parse(rep_joint.to_json());
    CHECK(btk::core::json_str(yyjson_obj_get(yyjson_obj_get(j_joint.root(), "coverage"), "splices"), "status") == "checked");

    // 3. Missing face (dropped top triangle) is caught by missing_faces open-shell inspection
    auto broken = box("B", 10, 20, true);
    auto rep_hole = btk::extract::inspect_surfaces({a, broken});
    CHECK(rep_hole.closed_shells == 1);
    REQUIRE(rep_hole.open_shells.size() == 1);
    CHECK(rep_hole.open_shells[0].object == "B");
    CHECK(rep_hole.open_shells[0].open_edges == 3);
    auto j_hole = btk::core::JsonDoc::parse(rep_hole.to_json());
    CHECK(btk::core::json_str(yyjson_obj_get(yyjson_obj_get(j_hole.root(), "coverage"), "missing_faces"), "status") == "incomplete");

    // 4. Separated slabs with a declared intentional gap (and bridge detection)
    auto far = box("C", 16, 26);
    auto gspec = btk::core::JsonDoc::parse(R"({
        "gaps":[{"id":"Jump_0","start":[10,0,0],"end":[16,0,0],"width":4}]
    })");
    auto rep_gap = btk::extract::inspect_surfaces({a, far}, gspec.root());
    CHECK(rep_gap.status == "passed");
    CHECK(rep_gap.detected_splices == 0);
    CHECK(rep_gap.gaps == 1);
    auto j_gap = btk::core::JsonDoc::parse(rep_gap.to_json());
    auto* gcov = yyjson_obj_get(j_gap.root(), "coverage");
    CHECK(btk::core::json_str(yyjson_obj_get(gcov, "splices"), "status") == "not_applicable");
    CHECK(btk::core::json_str(yyjson_obj_get(gcov, "intentional_gaps"), "status") == "checked");

    auto bridge = box("Stray", 11, 15);
    auto rep_bridged = btk::extract::inspect_surfaces({a, far, bridge}, gspec.root());
    CHECK(rep_bridged.status == "failed");
    REQUIRE(rep_bridged.findings.size() == 1);
    CHECK(rep_bridged.findings[0].kind == "bridged_gap");
}

#if !defined(_WIN32)
TEST_CASE("check::check_level flags walking Phys_Floors missing visible Shadow receiver", "[extract][check]") {
    TempDir tmp("missing-shadow");
    const auto mock_nmo = tmp.path / "mock_nmo.py";
    write_executable_script(mock_nmo, R"(#!/usr/bin/env python3
import json, sys
from pathlib import Path
args = sys.argv[1:]
if args[:2] == ['-f', 'json']:
    args = args[2:]

if args[:2] == ['validate', 'all']:
    print(json.dumps({'data': {'passed': True, 'errors': [], 'warnings': []}}))
elif args[:2] == ['file', 'info']:
    print(json.dumps({'data': {'ck_version': 0x13022002, 'file_version': 8}}))
elif args[:2] == ['object', 'list']:
    print(json.dumps({'data': {'objects': [
        {'id': 1, 'name': 'UnshadowedRoad', 'class_name': 'CK3dObject'},
        {'id': 2, 'name': 'CoveredCollider', 'class_name': 'CK3dObject'},
        {'id': 3, 'name': 'CoveredCollider_View1', 'class_name': 'CK3dObject'},
        {'id': 4, 'name': 'DecorTower', 'class_name': 'CK3dObject'},
        {'id': 5, 'name': 'NarrowBumper', 'class_name': 'CK3dObject'},
        {'id': 6, 'name': 'A01_Block_01', 'class_name': 'CK3dObject'},
        {'id': 11, 'name': 'M1', 'class_name': 'CKMesh'},
        {'id': 12, 'name': 'M2', 'class_name': 'CKMesh'},
        {'id': 13, 'name': 'M3', 'class_name': 'CKMesh'},
        {'id': 14, 'name': 'M4', 'class_name': 'CKMesh'},
        {'id': 15, 'name': 'M5', 'class_name': 'CKMesh'},
        {'id': 16, 'name': 'M6', 'class_name': 'CKMesh'},
    ]}}))
elif args[:2] == ['group', 'list']:
    print(json.dumps({'data': {'groups': [
        {'id': 101, 'name': 'Phys_Floors'},
        {'id': 102, 'name': 'Shadow'},
        {'id': 103, 'name': 'Sector_1'},
        {'id': 104, 'name': 'PS_Levelstart'},
        {'id': 105, 'name': 'PE_Levelende'},
        {'id': 106, 'name': 'PC_Checkpoints'},
        {'id': 107, 'name': 'PR_Resetpoints'},
    ]}}))
elif args[:2] == ['group', 'show']:
    gid = int(args[args.index('--id') + 1])
    members_by_gid = {
        101: [
            {'id': 1, 'name': 'UnshadowedRoad', 'class': 'CK3dObject'},
            {'id': 2, 'name': 'CoveredCollider', 'class': 'CK3dObject'},
            {'id': 4, 'name': 'DecorTower', 'class': 'CK3dObject'},
            {'id': 5, 'name': 'NarrowBumper', 'class': 'CK3dObject'},
            {'id': 6, 'name': 'A01_Block_01', 'class': 'CK3dObject'},
        ],
        102: [{'id': 3, 'name': 'CoveredCollider_View1', 'class': 'CK3dObject'}],
        103: [
            {'id': 1, 'name': 'UnshadowedRoad', 'class': 'CK3dObject'},
            {'id': 2, 'name': 'CoveredCollider', 'class': 'CK3dObject'},
            {'id': 3, 'name': 'CoveredCollider_View1', 'class': 'CK3dObject'},
            {'id': 4, 'name': 'DecorTower', 'class': 'CK3dObject'},
            {'id': 5, 'name': 'NarrowBumper', 'class': 'CK3dObject'},
            {'id': 6, 'name': 'A01_Block_01', 'class': 'CK3dObject'},
        ],
        104: [{'id': 1, 'name': 'UnshadowedRoad', 'class': 'CK3dObject'}],
        105: [{'id': 1, 'name': 'UnshadowedRoad', 'class': 'CK3dObject'}],
        106: [{'id': 1, 'name': 'UnshadowedRoad', 'class': 'CK3dObject'}],
        107: [{'id': 1, 'name': 'UnshadowedRoad', 'class': 'CK3dObject'}],
    }
    print(json.dumps({'data': {'members': members_by_gid.get(gid, [])}}))
elif args[:2] == ['mesh', 'export']:
    out_dir = Path(args[args.index('--out-dir') + 1])
    out_dir.mkdir(parents=True, exist_ok=True)
    def slab(x0, x1, z1, mat):
        return (
            f"usemtl {mat}\n"
            f"v {x0} 0 0\nv {x0} 0 {z1}\nv {x1} 0 {z1}\nv {x1} 0 0\n"
            "vn 0 1 0\n"
            "f 1//1 2//1 3//1\nf 1//1 3//1 4//1\n"
        )
    (out_dir / 'M1_11.obj').write_text(slab(0, 10, 4, 'Floor_Top_Flat'))
    (out_dir / 'M2_12.obj').write_text(slab(20, 30, 4, 'Floor_Wood'))
    (out_dir / 'M3_13.obj').write_text(slab(20, 30, 4, 'Floor_Wood'))
    (out_dir / 'M4_14.obj').write_text(slab(40, 50, 4, 'TowerRoof'))
    (out_dir / 'M5_15.obj').write_text(slab(60, 61, 12, 'Floor_Wood'))
    (out_dir / 'M6_16.obj').write_text(slab(80, 90, 4, 'Floor_Top_Flat'))
    print(json.dumps({'data': {'exported': [
        {'id': 11, 'path': str(out_dir / 'M1_11.obj')},
        {'id': 12, 'path': str(out_dir / 'M2_12.obj')},
        {'id': 13, 'path': str(out_dir / 'M3_13.obj')},
        {'id': 14, 'path': str(out_dir / 'M4_14.obj')},
        {'id': 15, 'path': str(out_dir / 'M5_15.obj')},
        {'id': 16, 'path': str(out_dir / 'M6_16.obj')},
    ]}}))
elif args[:3] == ['object', 'export', '--class']:
    cls = args[3]
    if cls in ('CK3dEntity', 'CK3dObject'):
        print(json.dumps({'data': {'objects': [
            {'id': 1, 'name': 'UnshadowedRoad', 'fields': [
                {'name': 'visibility_flags', 'value': 'CK_OBJECT_INTERFACEOBJ'}, {'name': 'current_mesh', 'value': 11},
                {'name': 'world_matrix', 'value': '[1,0,0,0;0,1,0,0;0,0,1,0;0,0,0,1]'}]},
            {'id': 2, 'name': 'CoveredCollider', 'fields': [
                {'name': 'visibility_flags', 'value': ''}, {'name': 'current_mesh', 'value': 12},
                {'name': 'world_matrix', 'value': '[1,0,0,0;0,1,0,0;0,0,1,0;0,0,0,1]'}]},
            {'id': 3, 'name': 'CoveredCollider_View1', 'fields': [
                {'name': 'visibility_flags', 'value': 'CK_OBJECT_INTERFACEOBJ'}, {'name': 'current_mesh', 'value': 13},
                {'name': 'world_matrix', 'value': '[1,0,0,0;0,1,0,0;0,0,1,0;0,0,0,1]'}]},
            {'id': 4, 'name': 'DecorTower', 'fields': [
                {'name': 'visibility_flags', 'value': 'CK_OBJECT_INTERFACEOBJ'}, {'name': 'current_mesh', 'value': 14},
                {'name': 'world_matrix', 'value': '[1,0,0,0;0,1,0,0;0,0,1,0;0,0,0,1]'}]},
            {'id': 5, 'name': 'NarrowBumper', 'fields': [
                {'name': 'visibility_flags', 'value': 'CK_OBJECT_INTERFACEOBJ'}, {'name': 'current_mesh', 'value': 15},
                {'name': 'world_matrix', 'value': '[1,0,0,0;0,1,0,0;0,0,1,0;0,0,0,1]'}]},
            {'id': 6, 'name': 'A01_Block_01', 'fields': [
                {'name': 'visibility_flags', 'value': 'CK_OBJECT_INTERFACEOBJ'}, {'name': 'current_mesh', 'value': 16},
                {'name': 'world_matrix', 'value': '[1,0,0,0;0,1,0,0;0,0,1,0;0,0,0,1]'}]},
        ]}}))
    elif cls == 'CKMesh':
        print(json.dumps({'data': {'objects': []}}))
    else:
        print(json.dumps({'data': {'objects': []}}))
else:
    print(json.dumps({'data': {}}))
)");
    const auto lvl = tmp.path / "shadow_cov.nmo";
    write_file(lvl, "NMO");
    btk::core::Nmo nmo(mock_nmo.string(), false);
    auto rep = btk::extract::check_level(lvl, nmo);

    std::string msg;
    for (const auto& item : rep.items) {
        if (item.code == "missing_shadow_receiver") {
            msg = item.message;
        }
    }
    REQUIRE_FALSE(msg.empty());
    CHECK(msg.find("UnshadowedRoad") != std::string::npos);
    CHECK(msg.find("CoveredCollider") == std::string::npos);
    CHECK(msg.find("DecorTower") == std::string::npos);
    CHECK(msg.find("NarrowBumper") == std::string::npos);
    CHECK(msg.find("A01_Block_01") == std::string::npos);
}
#endif
