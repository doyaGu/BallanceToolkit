#include <catch2/catch_test_macros.hpp>

#include "btk/core/nmo.hpp"
#include "btk/core/obj.hpp"
#include "btk/extract/scene.hpp"
#include "btk/extract/surfaces.hpp"
#include "btk/core/project.hpp"
#include "btk/core/shadow.hpp"
#include "btk/core/types.hpp"
#include "btk/route/layout.hpp"

#include <atomic>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <vector>

namespace {

struct TempDirGuard {
    std::filesystem::path path;
    explicit TempDirGuard(const std::string& tag) {
        static std::atomic<int> seq{0};
        path = std::filesystem::temp_directory_path() /
               ("btk_test_layout_" + tag + "_" + std::to_string(++seq));
        std::filesystem::remove_all(path);
        std::filesystem::create_directories(path);
    }
    ~TempDirGuard() {
        std::error_code ec;
        std::filesystem::remove_all(path, ec);
    }
};

std::string read_text(const std::filesystem::path& p) {
    std::ifstream f(p, std::ios::binary);
    std::ostringstream ss;
    ss << f.rdbuf();
    return ss.str();
}

void write_text(const std::filesystem::path& p, const std::string& body) {
    std::filesystem::create_directories(p.parent_path());
    std::ofstream f(p, std::ios::binary | std::ios::trunc);
    f << body;
}

void write_native_box_with_mat(
    const std::filesystem::path& p,
    btk::core::Box b,
    const std::string& mat) {
    btk::core::MeshBuilder mb;
    auto add_quad = [&](btk::core::Vec3d n,
                        btk::core::Vec3d a,
                        btk::core::Vec3d c0,
                        btk::core::Vec3d c1,
                        btk::core::Vec3d c2) {
        mb.add_triangle(mat, n, {a, {0, 0}, n}, {c0, {1, 0}, n}, {c1, {1, 1}, n});
        mb.add_triangle(mat, n, {a, {0, 0}, n}, {c1, {1, 1}, n}, {c2, {0, 1}, n});
    };
    add_quad({0, 1, 0}, {b[0], b[3], b[4]}, {b[0], b[3], b[5]}, {b[1], b[3], b[5]}, {b[1], b[3], b[4]});
    add_quad({0, -1, 0}, {b[0], b[2], b[4]}, {b[1], b[2], b[4]}, {b[1], b[2], b[5]}, {b[0], b[2], b[5]});
    add_quad({1, 0, 0}, {b[1], b[2], b[4]}, {b[1], b[3], b[4]}, {b[1], b[3], b[5]}, {b[1], b[2], b[5]});
    add_quad({-1, 0, 0}, {b[0], b[2], b[4]}, {b[0], b[2], b[5]}, {b[0], b[3], b[5]}, {b[0], b[3], b[4]});
    add_quad({0, 0, 1}, {b[0], b[2], b[5]}, {b[1], b[2], b[5]}, {b[1], b[3], b[5]}, {b[0], b[3], b[5]});
    add_quad({0, 0, -1}, {b[0], b[2], b[4]}, {b[0], b[3], b[4]}, {b[1], b[3], b[4]}, {b[1], b[2], b[4]});
    mb.write_obj(p);
}

void create_synthetic_elements_dir(const std::filesystem::path& ed) {
    std::filesystem::create_directories(ed);
    write_text(ed / "resource_index.json", "{\"schema_version\":1,\"resources\":{}}\n");
    write_native_box_with_mat(ed / "Floor_Start.obj", {-7.5, 7.5, -5.0, 0.7, -7.5, 7.5}, "Floor_Top_Checkpoint");
    write_native_box_with_mat(ed / "Floor_Checkpoint.obj", {-5.0, 5.0, -5.0, 0.7, -5.0, 5.0}, "Floor_Top_Checkpoint");
    write_native_box_with_mat(ed / "Floor_Modul_18.obj", {-2.5, 2.5, -5.0, 0.0, -2.5, 2.5}, "Modul18_Top");
    write_native_box_with_mat(ed / "Tower.obj", {-2.5, 2.5, 0.0, 10.0, -2.5, 2.5}, "Tower_Floor_Side");
    write_native_box_with_mat(ed / "Pillar.obj", {-1.5, 1.5, -10.0, 0.0, -1.5, 1.5}, "Colums_beige");
    write_native_box_with_mat(ed / "Stick.obj", {-1.0, 1.0, -6.0, 6.0, -1.0, 1.0}, "Stick_Stripes");
    write_native_box_with_mat(ed / "PR_Resetpoint.obj", {-0.5, 0.5, 0.0, 1.0, -0.5, 0.5}, "Laterne_Metal");
    write_native_box_with_mat(ed / "PS_FourFlames.obj", {-0.5, 0.5, 0.0, 1.0, -0.5, 0.5}, "Laterne_Metal");
    write_native_box_with_mat(ed / "PC_TwoFlames.obj", {-0.5, 0.5, 0.0, 1.0, -0.5, 0.5}, "Laterne_Metal");
    write_native_box_with_mat(ed / "PE_Balloon.obj", {-2.0, 2.0, 0.0, 8.0, -2.0, 2.0}, "Rail");
    write_native_box_with_mat(ed / "P_Extra_Point.obj", {-0.5, 0.5, -0.5, 0.5, -0.5, 0.5}, "Rail");
    write_native_box_with_mat(ed / "P_Modul_17.obj", {-2.5, 2.5, 0.0, 2.0, -2.5, 2.5}, "Rail");
    write_native_box_with_mat(ed / "P_Modul_18.obj", {-2.0, 2.0, 0.0, 2.0, -2.0, 2.0}, "Modul18_Top");
    write_native_box_with_mat(ed / "P_Modul_37.obj", {-2.5, 2.5, -2.0, 2.0, -2.5, 2.5}, "Rail");
    write_native_box_with_mat(ed / "P_Ball_Stone.obj", {-2.0, 2.0, -2.0, 2.0, -2.0, 2.0}, "Rail");
    write_native_box_with_mat(ed / "SkyLayer.obj", {-50.0, 50.0, -0.1, 0.1, -50.0, 50.0}, "SkyLayer");
    // FanTower parts (including FanTower_Pillar support)
    write_native_box_with_mat(ed / "Floor_FanTower.obj", {-3.5, 3.5, 0.0, 12.0, -3.5, 3.5}, "Floor_Top_Flat");
    write_native_box_with_mat(ed / "Rail_FanTower.obj", {-1.0, 1.0, 0.0, 12.0, -3.0, -2.5}, "Rail");
    write_native_box_with_mat(ed / "Railing_FanTower.obj", {-5.0, 5.0, 7.5, 9.5, -13.5, -13.0}, "Rail");
    write_native_box_with_mat(ed / "Clamps_FanTower.obj", {-1.0, 1.0, 6.0, 6.5, -9.0, -8.0}, "Rail");
    write_native_box_with_mat(ed / "FanTower_Cap.obj", {-3.5, 3.5, 21.0, 25.0, -3.5, 3.5}, "TowerRoof");
    write_native_box_with_mat(ed / "FanTower_Pillar.obj", {-3.3, -0.6, -20.0, -1.6, 1.1, 3.8}, "Colums_beige");
    write_native_box_with_mat(ed / "FanTower_Hidden.obj", {-3.5, 3.5, 29.0, 29.1, -3.5, 3.5}, "Floor_Side");
}

} // namespace

TEST_CASE("route::layout manifest naming, railings, stoppers, fan housing, stand-ins, and FLAMES_TEXTURE", "[route][layout]") {
    TempDirGuard tmp("naming");
    const std::string route_json = R"({
        "name": "SyntheticNaming",
        "start": {"x": 0, "y": 0, "z": 0, "heading": "+x"},
        "sectors": [
            [
                {"road": 20, "railings": "both"},
                {"area": [15, 15], "blocks": [[7.5, 0, 5]], "elements": [{"kind": "P_Modul_18", "at": [7.5, 0]}]},
                {"rail_path": {"segments": [{"line": [25, 0, 0]}], "ribs": {"spacing": 10, "depth": 2}}}
            ],
            [
                {"room": {
                    "tile_size": 7.5,
                    "entry_tile": "t0",
                    "exit_tile": "t1",
                    "exit_dir": "+x",
                    "tiles": [
                        {"id": "t0", "gx": 0, "gz": 0},
                        {"id": "t1", "gx": 1, "gz": 0, "stopper_sides": ["+z"]}
                    ],
                    "links": [{"u": "t0", "v": "t1", "dir": "+x"}]
                }},
                {"module": "P_Modul_17", "side": "right"},
                {"rail": 15},
                {"tower": true}
            ]
        ]
    })";
    auto doc = btk::core::JsonDoc::parse(route_json);
    const auto out_dir = tmp.path / "out_standin";
    btk::route::BuildRouteOptions opts;
    const auto res = btk::route::build_route_doc(doc.root(), out_dir, opts);
    REQUIRE(res.exit_code == 0);

    // Stand-in placeholder meshes must exist when --elements is omitted
    CHECK(std::filesystem::is_regular_file(out_dir / "start_pad.obj"));
    CHECK(std::filesystem::is_regular_file(out_dir / "checkpoint_pad.obj"));
    CHECK(std::filesystem::is_regular_file(out_dir / "fan_pad.obj"));
    CHECK(std::filesystem::is_regular_file(out_dir / "marker.obj"));

    auto mdoc = btk::core::JsonDoc::parse(read_text(out_dir / "manifest.json"));
    yyjson_val* objects = yyjson_obj_get(yyjson_arr_get(yyjson_obj_get(mdoc.root(), "scenes"), 0), "objects");
    REQUIRE(objects != nullptr);

    std::map<std::string, yyjson_val*> by_name;
    std::size_t i = 0, m = 0;
    yyjson_val* ov = nullptr;
    yyjson_arr_foreach(objects, i, m, ov) {
        if (auto nm = btk::core::json_str(ov, "name")) by_name[std::string(*nm)] = ov;
    }

    // Exact sector-prefixed naming
    CHECK(by_name.contains("Support_Ribs_01"));
    CHECK(by_name.contains("A01_Floor_02"));
    CHECK(by_name.contains("A01_Block_01"));
    CHECK(by_name.contains("A01_Rail_01"));
    CHECK(by_name.contains("A01_Railing_01"));
    CHECK(by_name.contains("A02_Floor_02"));
    CHECK(by_name.contains("A02_Stopper_01"));
    CHECK(by_name.contains("Quader01"));
    CHECK(by_name.contains("A01_Floor_Modul_18_01"));
    CHECK_FALSE(by_name.contains("A01_Floor_Modul_18_01_Under"));
    CHECK(by_name.contains("A02_FanTower_Pillar_01"));

    // Railing must be in Phys_FloorRails + Sound_HitID_03, NEVER Phys_FloorStopper
    auto has_group = [](yyjson_val* o, const char* target) {
        yyjson_val* ga = yyjson_obj_get(o, "groups");
        std::size_t gi = 0, gm = 0;
        yyjson_val* gv = nullptr;
        yyjson_arr_foreach(ga, gi, gm, gv) {
            if (yyjson_is_str(gv) && std::string_view(yyjson_get_str(gv), yyjson_get_len(gv)) == target) return true;
        }
        return false;
    };
    CHECK(has_group(by_name["A01_Railing_01"], "Phys_FloorRails"));
    CHECK(has_group(by_name["A01_Railing_01"], "Sound_HitID_03"));
    CHECK_FALSE(has_group(by_name["A01_Railing_01"], "Phys_FloorStopper"));

    // Stopper must have visible: false and Phys_FloorStopper
    CHECK(has_group(by_name["A02_Stopper_01"], "Phys_FloorStopper"));
    CHECK(btk::core::json_bool(by_name["A02_Stopper_01"], "visible") == false);

    // Every marker/element/fan/module_floor must have a mesh key even without --elements
    CHECK(yyjson_obj_get(by_name["PS_FourFlames_01"], "mesh") != nullptr);
    CHECK(yyjson_obj_get(by_name["PE_Balloon_01"], "mesh") != nullptr);
    CHECK(yyjson_obj_get(by_name["A01_Floor_Modul_18_01"], "mesh") != nullptr);

    // FLAMES_TEXTURE (Particle_Flames) omitted when checkpoints exist
    yyjson_val* mats = yyjson_obj_get(mdoc.root(), "materials");
    bool has_flames = false;
    yyjson_arr_foreach(mats, i, m, ov) {
        if (btk::core::json_str(ov, "name") == "Particle_Flames") has_flames = true;
    }
    CHECK_FALSE(has_flames);

    // Verify 1-sector route DOES emit Particle_Flames
    const std::string one_sec = R"({
        "name": "OneSector",
        "start": {"x": 0, "y": 0, "z": 0, "heading": "+x"},
        "sectors": [[{"road": 20}]]
    })";
    auto doc1 = btk::core::JsonDoc::parse(one_sec);
    const auto out1 = tmp.path / "out_one";
    btk::route::build_route_doc(doc1.root(), out1, opts);
    auto mdoc1 = btk::core::JsonDoc::parse(read_text(out1 / "manifest.json"));
    yyjson_val* mats1 = yyjson_obj_get(mdoc1.root(), "materials");
    bool has_flames_1 = false;
    yyjson_arr_foreach(mats1, i, m, ov) {
        if (btk::core::json_str(ov, "name") == "Particle_Flames") has_flames_1 = true;
    }
    CHECK(has_flames_1);
}

TEST_CASE("route::layout lay_branches preserves last_ball and route_points, supports forward take and visit", "[route][layout]") {
    SECTION("!visit && !take branch restores last_ball and omits branch route_points") {
        const std::string route = R"({
            "name": "BranchIsolation",
            "start": {"x": 0, "y": 0, "z": 0, "heading": "+x"},
            "sectors": [[
                {
                    "area": [15, 15],
                    "branches": [{
                        "side": "left",
                        "route": [
                            {"road": 10},
                            {"trafo": "stone"}
                        ]
                    }]
                },
                {"road": 15}
            ]]
        })";
        auto doc = btk::core::JsonDoc::parse(route);
        const auto layout = btk::route::layout_route(doc.root());
        CHECK(layout.last_ball == "Wood");
        CHECK(layout.branch_records.size() == 1);
        CHECK(layout.branch_records[0].entry_ball == "Wood");
        CHECK(layout.branch_records[0].exit_ball == "Stone");
        // No negative-z branch waypoint should remain in layout.points
        for (const auto& pt : layout.points) {
            CHECK(pt[1] > -5.0);
        }
    }

    SECTION("forward take branch splices route_points and propagates last_ball") {
        const std::string route = R"({
            "name": "ForwardTake",
            "start": {"x": 0, "y": 0, "z": 0, "heading": "+x"},
            "sectors": [[
                {
                    "area": [15, 15],
                    "branches": [{
                        "side": "right",
                        "take": true,
                        "to": "Merge",
                        "route": [
                            {"road": 10},
                            {"trafo": "paper"},
                            {"turn": "left"},
                            {"road": 15},
                            {"turn": "left"},
                            {"road": 10}
                        ]
                    }]
                },
                {"road": 15},
                {"area": [15, 15], "name": "Merge"},
                {"trafo": "wood"},
                {"road": 10}
            ]]
        })";
        auto doc = btk::core::JsonDoc::parse(route);
        const auto layout = btk::route::layout_route(doc.root());
        bool saw_right_detour = false;
        for (const auto& pt : layout.points) {
            if (pt[1] < -15.0) saw_right_detour = true;
        }
        CHECK(saw_right_detour);
        CHECK(layout.last_ball == "Wood");
    }

    SECTION("forward switch push branch waits for P_Modul_37") {
        const std::string route = R"({
            "name": "ForwardSwitch",
            "start": {"x": 0, "y": 0, "z": 0, "heading": "+x"},
            "sectors": [[
                {
                    "area": [15, 15],
                    "branches": [{
                        "side": "straight",
                        "push": true,
                        "to": "SW",
                        "route": [{"rail": 20, "drop": 5.0}]
                    }]
                },
                {"turn": "right"},
                {"road": 15},
                {"module": "P_Modul_37", "side": "right", "name": "SW"}
            ]]
        })";
        auto doc = btk::core::JsonDoc::parse(route);
        const auto layout = btk::route::layout_route(doc.root());
        CHECK(layout.switches.contains("SW"));
        CHECK(layout.last_ball == "Wood");
    }
}

TEST_CASE("route::layout placements object, mechanisms object, scenery fit/check, pruning, sharing, textures, normals, cache", "[route][layout]") {
    TempDirGuard tmp("full");
    const auto ed = tmp.path / "elements";
    create_synthetic_elements_dir(ed);
    const auto rdir = tmp.path / "route_src";
    std::filesystem::create_directories(rdir);
    write_text(rdir / "custom_tex.png", "FAKEPNGDATA");

    const std::string route_json = R"({
        "name": "SyntheticFull",
        "start": {"x": 0, "y": 0, "z": 0, "heading": "+x"},
        "materials": [
            {"name": "Floor_Top_Custom", "texture": "custom_tex.png", "texture_format": "argb8888", "texture_save": "embedded"}
        ],
        "placements": {
            "route/id/first_road": {"position": [22.5, -0.7, 0.0], "heading": [1.0, 0.0]}
        },
        "mechanisms": {
            "instances": {
                "route/id/swinger/mechanism/P_Modul_17/0": {"offset": [0.0, 0.0, 0.0], "yaw": 0.0, "sector": 1, "physics": {"speed": 1.5}}
            },
            "detached": [
                {"id": "det_point", "kind": "P_Extra_Point", "sector": 1, "position": [30.0, 2.5, 0.0], "yaw": 45.0}
            ]
        },
        "scenery": {
            "omit_supports": ["FanTower_Pillar"]
        },
        "sectors": [
            [
                {"id": "first_road", "road": 25},
                {"area": [15, 15], "elements": [{"kind": "P_Extra_Point", "at": [7.5, 0]}, {"kind": "P_Extra_Point", "at": [10.0, 0]}]},
                {"id": "swinger", "module": "P_Modul_17", "side": "right"},
                {"rail": 15},
                {"tower": true}
            ],
            [
                {"floor_path": {"segments": [{"line": [30, 0, 0]}], "width": 5.0, "bank": 0.0, "depth": 5.0}, "material": "Floor_Top_Custom"}
            ]
        ]
    })";
    auto doc = btk::core::JsonDoc::parse(route_json);
    const auto out_dir = tmp.path / "build1";
    btk::route::BuildRouteOptions opts;
    opts.elements_dir = ed;
    opts.route_dir = rdir;
    const auto res = btk::route::build_route_doc(doc.root(), out_dir, opts);
    CHECK(res.exit_code == 0);

    // Custom texture copied from route_dir -> out_dir
    CHECK(std::filesystem::is_regular_file(out_dir / "custom_tex.png"));

    // native_dynamics.json emitted for physics override
    CHECK(std::filesystem::is_regular_file(out_dir / "native_dynamics.json"));

    auto mdoc = btk::core::JsonDoc::parse(read_text(out_dir / "manifest.json"));
    yyjson_val* objects = yyjson_obj_get(yyjson_arr_get(yyjson_obj_get(mdoc.root(), "scenes"), 0), "objects");
    std::vector<yyjson_val*> obj_vec;
    std::map<std::string, yyjson_val*> by_name;
    std::size_t i = 0, m = 0;
    yyjson_val* ov = nullptr;
    yyjson_arr_foreach(objects, i, m, ov) {
        obj_vec.push_back(ov);
        if (auto nm = btk::core::json_str(ov, "name")) by_name[std::string(*nm)] = ov;
    }

    // Scenery emitted with native Pillar + omit_supports omitted FanTower_Pillar
    CHECK(by_name.contains("Tower_01"));
    CHECK(by_name.contains("Floor_Columns_01"));
    CHECK(by_name.contains("Stick_01"));
    CHECK_FALSE(by_name.contains("A01_FanTower_Pillar_01"));

    // Mesh sharing: identical non-Shadow meshes share via {"of": ...}, Shadow never shares
    CHECK(by_name.contains("P_Extra_Point_01"));
    CHECK(by_name.contains("P_Extra_Point_02"));
    CHECK(by_name.contains("P_Extra_Point_03")); // detached
    CHECK(yyjson_obj_get(yyjson_obj_get(by_name["P_Extra_Point_01"], "mesh"), "obj") != nullptr);
    CHECK(btk::core::json_str(yyjson_obj_get(by_name["P_Extra_Point_02"], "mesh"), "of") == "P_Extra_Point_01");
    for (auto* o : obj_vec) {
        bool is_shadow = false;
        yyjson_val* ga = yyjson_obj_get(o, "groups");
        std::size_t gi = 0, gm = 0;
        yyjson_val* gv = nullptr;
        yyjson_arr_foreach(ga, gi, gm, gv) {
            if (yyjson_is_str(gv) && std::string_view(yyjson_get_str(gv), yyjson_get_len(gv)) == "Shadow") is_shadow = true;
        }
        if (is_shadow) {
            CHECK(yyjson_obj_get(yyjson_obj_get(o, "mesh"), "of") == nullptr);
        }
    }

    // Unused FLOOR_MATERIALS pruned; custom + used materials kept
    yyjson_val* mats = yyjson_obj_get(mdoc.root(), "materials");
    std::set<std::string> mat_names;
    yyjson_arr_foreach(mats, i, m, ov) {
        if (auto mn = btk::core::json_str(ov, "name")) mat_names.insert(std::string(*mn));
    }
    CHECK(mat_names.contains("Floor_Top_Custom"));
    CHECK_FALSE(mat_names.contains("Floor_Top_Border"));

    // drop_derivable_normals stripped vn from generated sector1.obj while preserving native Floor_Start.obj
    const std::string s1_text = read_text(out_dir / "sector1.obj");
    CHECK(s1_text.find("\nvn ") == std::string::npos);

    // Incremental cache invalidation: same input reuses both sectors; changing sector 1 invalidates sector 2
    opts.incremental = true;
    btk::route::build_route_doc(doc.root(), out_dir, opts);
    auto rdoc1 = btk::core::JsonDoc::parse(read_text(out_dir / "rebuild.json"));
    CHECK(yyjson_arr_size(yyjson_obj_get(rdoc1.root(), "reused_sectors")) == 2);

    const std::string modified_route = R"({
        "name": "SyntheticFull",
        "start": {"x": 0, "y": 0, "z": 0, "heading": "+x"},
        "materials": [
            {"name": "Floor_Top_Custom", "texture": "custom_tex.png", "texture_format": "argb8888", "texture_save": "embedded"}
        ],
        "placements": {
            "route/id/first_road": {"position": [22.5, -0.7, 0.0], "heading": [1.0, 0.0]}
        },
        "mechanisms": {
            "instances": {
                "route/id/swinger/mechanism/P_Modul_17/0": {"offset": [0.0, 0.0, 0.0], "yaw": 0.0, "sector": 1, "physics": {"speed": 1.5}}
            },
            "detached": [
                {"id": "det_point", "kind": "P_Extra_Point", "sector": 1, "position": [30.0, 2.5, 0.0], "yaw": 45.0}
            ]
        },
        "scenery": {
            "omit_supports": ["FanTower_Pillar"]
        },
        "sectors": [
            [
                {"id": "first_road", "road": 30},
                {"area": [15, 15], "elements": [{"kind": "P_Extra_Point", "at": [7.5, 0]}, {"kind": "P_Extra_Point", "at": [10.0, 0]}]},
                {"id": "swinger", "module": "P_Modul_17", "side": "right"},
                {"rail": 15},
                {"tower": true}
            ],
            [
                {"floor_path": {"segments": [{"line": [30, 0, 0]}], "width": 5.0, "bank": 0.0, "depth": 5.0}, "material": "Floor_Top_Custom"}
            ]
        ]
    })";
    auto mdoc_mod = btk::core::JsonDoc::parse(modified_route);
    btk::route::build_route_doc(mdoc_mod.root(), out_dir, opts);
    auto rdoc2 = btk::core::JsonDoc::parse(read_text(out_dir / "rebuild.json"));
    CHECK(yyjson_arr_size(yyjson_obj_get(rdoc2.root(), "reused_sectors")) == 0);
    CHECK(yyjson_arr_size(yyjson_obj_get(rdoc2.root(), "rebuilt_sectors")) == 2);
}

TEST_CASE("route::layout emits 4-column route_points.json with lift_y and hints", "[route][layout]") {
    TempDirGuard tmp("rpts");
    const std::string route = R"({
        "name": "FourColPoints",
        "start": {"x": 0, "y": 0, "z": 0, "heading": "+x"},
        "sectors": [[
            {"rail": 10},
            {"beam": 10},
            {"beam_path": {"segments": [{"line": [25, 0, 0]}]}},
            {"rail": 10},
            {"road": 10},
            {"fan_shaft": {"rise": 10, "exit": "straight"}}
        ]]
    })";
    auto doc = btk::core::JsonDoc::parse(route);
    const auto out_dir = tmp.path / "out";
    btk::route::build_route_doc(doc.root(), out_dir, {});
    auto pdoc = btk::core::JsonDoc::parse(read_text(out_dir / "route_points.json"));
    REQUIRE(yyjson_is_arr(pdoc.root()));
    bool found_hint = false;
    bool found_lift = false;
    std::size_t i = 0, m = 0;
    yyjson_val* pv = nullptr;
    yyjson_arr_foreach(pdoc.root(), i, m, pv) {
        if (yyjson_is_arr(pv) && yyjson_arr_size(pv) >= 3 && yyjson_is_num(yyjson_arr_get(pv, 2))) {
            found_lift = true;
        }
        if (yyjson_is_arr(pv) && yyjson_arr_size(pv) == 4) {
            if (yyjson_is_str(yyjson_arr_get(pv, 3)) &&
                std::string_view(yyjson_get_str(yyjson_arr_get(pv, 3))) == "precision") {
                found_hint = true;
            }
        }
    }
    CHECK(found_hint);
    CHECK(found_lift);
}

TEST_CASE("route::layout emits routes_witness.json on branch roles and normalizes subdir custom textures", "[route][layout]") {
    TempDirGuard tmp("witness_tex");
    const auto rdir = tmp.path / "src";
    write_text(rdir / "sub" / "tex_main.png", "PNG1");
    write_text(rdir / "nested" / "tex_alt.png", "PNG2");

    const std::string route = R"({
        "name": "WitnessAndSubdirTex",
        "start": {"x": 0, "y": 0, "z": 0, "heading": "+x"},
        "materials": [
            {
                "name": "Floor_Top_Sub",
                "texture": "sub/tex_main.png",
                "textures": ["nested/tex_alt.png"],
                "texture_format": "argb8888",
                "texture_save": "embedded"
            }
        ],
        "sectors": [[
            {
                "area": [15, 15],
                "branches": [{
                    "side": "left",
                    "role": "decoy_deadend",
                    "end_mode": "deadend",
                    "route": [{"road": 10}]
                }]
            },
            {"floor_path": {"segments": [{"line": [20, 0, 0]}], "width": 5.0, "bank": 0.0, "depth": 5.0}, "material": "Floor_Top_Sub"}
        ]]
    })";
    auto doc = btk::core::JsonDoc::parse(route);
    const auto out_dir = tmp.path / "out";
    btk::route::BuildRouteOptions opts;
    opts.route_dir = rdir;
    btk::route::build_route_doc(doc.root(), out_dir, opts);

    CHECK(std::filesystem::is_regular_file(out_dir / "routes_witness.json"));
    CHECK(std::filesystem::is_regular_file(out_dir / "tex_main.png"));
    CHECK(std::filesystem::is_regular_file(out_dir / "tex_alt.png"));

    auto mdoc = btk::core::JsonDoc::parse(read_text(out_dir / "manifest.json"));
    yyjson_val* mats = yyjson_obj_get(mdoc.root(), "materials");
    bool checked_mat = false;
    std::size_t i = 0, m = 0;
    yyjson_val* mv = nullptr;
    yyjson_arr_foreach(mats, i, m, mv) {
        if (btk::core::json_str(mv, "name") == "Floor_Top_Sub") {
            checked_mat = true;
            CHECK(btk::core::json_str(mv, "texture") == "tex_main.png");
            yyjson_val* ta = yyjson_obj_get(mv, "textures");
            REQUIRE(ta != nullptr);
            REQUIRE(yyjson_arr_size(ta) == 1);
            CHECK(std::string_view(yyjson_get_str(yyjson_arr_get(ta, 0))) == "tex_alt.png");
        }
    }
    CHECK(checked_mat);
}

TEST_CASE("Editable scenes resolve pinned faces, author meshes and ordered graphs", "[route][scene]") {
    TempDirGuard temp("scene");
    const auto root = temp.path / "source";
    const auto elem = temp.path / "elements";
    const auto out = temp.path / "built";
    const auto src = root / "scene.json";
    std::filesystem::create_directories(elem);
    write_native_box_with_mat(elem / "pad.obj", {0, 1, 0, 1, 0, 1}, "Floor_Top");
    write_text(root / "model.obj", "v 0 0 0\nv 1 0 0\nv 0 0 1\nf 1 2 3\n");
    write_text(root / "lift.json", R"({"sym":"lift","name":"First"})");
    write_text(root / "gate.json", R"({"sym":"gate","name":"Second"})");
    btk::route::BuildRouteOptions opts;
    opts.elements_dir = elem;
    auto recipe = [&](std::string faces, std::string model = "model.obj") {
        write_text(src, R"({"format":"btk.scene.v1","manifest":{"groups":[{"name":"Sector_01"}],
            "scenes":[{"objects":[{"name":"Top","mesh":{"obj":"top.obj"}},
             {"name":"Art","mesh":{"obj":"art.obj"}},{"name":"Under","mesh":{"obj":"bottom.obj"}}]}]},
            "meshes":{"top.obj":{"element":"pad.obj","faces":)" + faces +
            R"(,"sha256":")" + btk::core::sha256_file(elem / "pad.obj") +
            R"("},"bottom.obj":{"element":"pad.obj","underside":true},"art.obj":{"source":")" +
            model + R"("}},"graphs":["lift.json","gate.json"]})");
    };
    recipe("[0,1]");
    SECTION("compile") {
        auto res = btk::route::build_route_file(src, out, opts);
        CHECK(res.object_count == 3);
        CHECK(res.sector_count == 1);
        CHECK(btk::core::read_obj(out / "top.obj").size() == 2);
        CHECK(btk::core::read_obj(out / "bottom.obj").size() == 2);
        CHECK(read_text(out / "art.obj") == read_text(root / "model.obj"));
        auto graphs = read_text(out / "script_graphs.json");
        CHECK(graphs.find("First") < graphs.find("Second"));
        CHECK(graphs.find("Second") != std::string::npos);
        CHECK(btk::route::build_route_file(src, out, opts).rebuilt_meshes == 3);
        CHECK(read_text(out / "script_graphs.json") == graphs);
    }
    SECTION("incremental publication validates reuse, rollback and ownership") {
        opts.incremental = true;
        auto package = temp.path / "release.nmo";
        opts.scene_package = package;
        opts.pack_scene = [](const auto& candidate, const auto& target) {
            REQUIRE(btk::core::inspect_project(candidate).status == "passed");
            write_text(target, "initial");
        };
        auto run = [&] { return btk::route::build_route_file(src, out, opts); };
        REQUIRE(run().rebuilt_meshes == 3);
        auto before = read_text(out / "build_info.json");
        write_text(root / "lift.json", R"({"sym":"lift","name":"First","delay":76})");
        bool rejected = true;
        SECTION("only a script changed") {
            rejected = false;
            auto res = run();
            CHECK(res.reused_meshes == 3);
            CHECK(res.rebuilt_meshes == 0);
            CHECK(read_text(out / "build_info.json") != before);
            write_text(root / "model.obj", read_text(root / "model.obj") + "# revised\n");
            CHECK(run().reused_meshes == 2);
            opts.incremental = false;
            btk::route::build_route_file(src, temp.path / "clean", opts);
            CHECK(read_text(temp.path / "clean/build_info.json") == read_text(out / "build_info.json"));
        }
        SECTION("in-project package is tracked") {
            rejected = false;
            opts.scene_package = out / "level.nmo";
            CHECK(run().reused_meshes == 3);
            CHECK(run().reused_meshes == 3);
            write_text(*opts.scene_package, "manual edit");
            CHECK(btk::core::inspect_project(out).status == "failed");
            CHECK_THROWS(run());
            CHECK(read_text(*opts.scene_package) == "manual edit");
        }
        SECTION("invalid source") { recipe("[999]"); }
        SECTION("pack rejects a staged candidate") {
            opts.pack_scene = [](const auto&, const auto& path) {
                write_text(path, "rejected");
                throw std::runtime_error("rejected");
            };
        }
        SECTION("destination conflict after validation rolls back the directory swap") {
            opts.scene_package = temp.path / "occupied.nmo";
            opts.pack_scene = [&](const auto&, const auto& path) {
                write_text(path, "rejected");
                std::filesystem::create_directory(*opts.scene_package);
            };
        }
        SECTION("untracked file") { write_text(out / "author.txt", "keep"); }
        SECTION("edited generated file") { write_text(out / "art.obj", "keep"); }
        if (rejected) {
            CHECK_THROWS(run());
            CHECK(read_text(out / "build_info.json") == before);
            CHECK(read_text(package) == "initial");
            CHECK(read_text(out / "script_graphs.json").find("76") == std::string::npos);
            if (std::filesystem::exists(out / "author.txt")) CHECK(read_text(out / "author.txt") == "keep");
        }
    }
    SECTION("compiled Physicalize targets survive removal of declared receivers and groups") {
        write_text(root / "lift.json", R"({"sym":"lift","local_parameters":[{"sym":"deck",
            "object":{"name":"Top"}}],"sub_behaviors":[{"block_guid":"{7522370E-37EC15EC}",
            "target_parameter":{"source":"deck"}}]})");
        btk::route::build_route_file(src, out, opts);
        auto checks = btk::core::JsonDoc::parse_file(out / "scene_checks.json");
        auto* spec = yyjson_obj_get(checks.root(), "surface_checks");
        auto* names = yyjson_obj_get(spec, "script_physics");
        REQUIRE(yyjson_arr_size(names) == 1);
        CHECK(std::string(yyjson_get_str(yyjson_arr_get_first(names))) == "Top");
    }
    SECTION("scene evidence identifies external dependencies and source fields") {
        btk::route::build_route_file(src, out, opts);
        REQUIRE(btk::core::inspect_project(out).status == "passed");
        auto info = read_text(out / "build_info.json");
        CHECK(info.find("/manifest/scenes/0/objects/1") != std::string::npos);
        CHECK(info.find("/meshes/top.obj/element") != std::string::npos);
        SECTION("external graph") { write_text(root / "lift.json", "{}"); }
        SECTION("OBJ") { write_text(root / "model.obj", "changed"); }
        SECTION("element") { write_text(elem / "pad.obj", "changed"); }
        SECTION("source") { recipe("[1,0]"); }
        auto stale = btk::core::inspect_project(out);
        REQUIRE(stale.status == "failed");
        REQUIRE_FALSE(stale.changed.empty());
        CHECK(stale.changed.front().find(" -> ") != std::string::npos);
    }
    SECTION("invalid input leaves the project unpublished") {
        SECTION("changed element") { write_text(elem / "pad.obj", "changed"); }
        SECTION("duplicate faces") { recipe("[1,1]"); }
        SECTION("unknown face") { recipe("[200]"); }
        SECTION("outside source") { recipe("[1]", "../elements/pad.obj"); }
        SECTION("duplicate symbol") { write_text(root / "gate.json", R"({"sym":"lift"})"); }
        CHECK_THROWS(btk::route::build_route_file(src, out, opts));
        CHECK_FALSE(std::filesystem::exists(out));
    }
}

namespace {
void build_tracks(const TempDirGuard& tmp, const std::map<std::string, std::string>& tracks) {
    std::string objects, meshes;
    for (const auto& [name, spec] : tracks) {
        if (!objects.empty()) { objects += ","; meshes += ","; }
        objects += R"({"name":")" + name + R"(","mesh":{"obj":")" + name + R"(.obj"}})";
        meshes += "\"" + name + ".obj\":" + spec;
    }
    write_text(tmp.path / "scene.json",
        R"({"format":"btk.scene.v1","manifest":{"scenes":[{"objects":[)" + objects +
        R"(]}]},"meshes":{)" + meshes + "}}");
    btk::route::build_route_file(tmp.path / "scene.json", tmp.path / "out");
}
}

TEST_CASE("Scene sweeps build tapered concave solids and playable tracks", "[route][scene][sweep]") {
    TempDirGuard tmp("sweep");
    const auto out = tmp.path / "out";
    SECTION("closed L-section with taper, cut at half length and nonzero origin") {
        build_tracks(tmp, {{"girder", R"({"sweep":{"kind":"loft","origin":[4,2,9],"step":10,
            "section":[[0,0],[2,0],[2,1],[1,1],[1,3],[0,3]],"scale_y":[[0,1],[0.5,2],[1,1]],
            "segments":[{"line":[10,0,0]}]}})"}});
        auto tris = btk::core::read_obj(out / "girder.obj");
        REQUIRE(tris.size() == 32);
        double volume = 0, highest = 0;
        for (const auto& t : tris) {
            const auto& p = t.points;
            volume += v_dot(p[0], v_cross(p[1], p[2])) / 6;
            for (auto v : p) highest = std::max(highest, v.y);
        }
        CHECK(std::abs(volume - 60) < 1e-6);
        CHECK(highest == 8);
    }
    SECTION("banked floor, rail and beam") {
        build_tracks(tmp, {
            {"road", R"({"sweep":{"kind":"floor","section":"v","bank":[[0,0],[1,8]],
                "width":[[0,5],[1,8]],"segments":[{"arc":{"angle":60,"radius":18}}]}})"},
            {"rail", R"({"sweep":{"kind":"rail","segments":[{"line":[2,0,0]}]}})"},
            {"beam", R"({"sweep":{"kind":"beam","segments":[{"line":[2,0,0]}]}})"}});
        CHECK(btk::core::read_obj(out / "road.obj").size() > 12);
        CHECK(btk::core::read_obj(out / "rail.obj").size() == 64);
        CHECK(btk::core::read_obj(out / "beam.obj").size() == 32);
    }
    SECTION("invalid input leaves the project unpublished") {
        SECTION("crossed outline") {
            CHECK_THROWS(build_tracks(tmp, {{"x", R"({"sweep":{"kind":"loft","section":[[0,0],[1,1],[0,1],[1,0]],
                "segments":[{"line":[3,0,0]}]}})"}}));
        }
        SECTION("inside of curve turns backwards") {
            CHECK_THROWS(build_tracks(tmp, {{"x", R"({"sweep":{"kind":"floor","width":10,
                "segments":[{"arc":{"angle":90,"radius":3}}]}})"}}));
        }
        SECTION("tubes touch midway") {
            CHECK_THROWS(build_tracks(tmp, {{"x", R"({"sweep":{"kind":"rail","gauge":[[0,4],[0.37,0.7],[1,4]],
                "segments":[{"line":[3,0,0]}]}})"}}));
        }
        CHECK_FALSE(std::filesystem::exists(out));
    }
}

TEST_CASE("Scene connectors weld transformed rail ports without internal caps", "[route][scene][connect]") {
    TempDirGuard tmp("port");
    const auto out = tmp.path / "out";
    const auto src = tmp.path / "scene.json";
    auto scene = [&](std::string spec) {
        write_text(src, R"({"format":"btk.scene.v1","manifest":{"scenes":[{"objects":[
            {"name":"A","mesh":{"obj":"a.obj"},"transform":{"position":[-6,0,0]}},
            {"name":"B","mesh":{"obj":"b.obj"},"transform":{"position":[20,3,-20],"rotation_euler_deg":[0,90,0]}},
            {"name":"C","mesh":{"obj":"c.obj"}}]}]},"meshes":{
            "a.obj":{"sweep":{"kind":"rail","bank":5,"segments":[{"line":[6,0,0]}]}},
            "b.obj":{"sweep":{"kind":"rail","bank":-3,"gauge":3.5,"radius":0.3,"segments":[{"line":[6,0,0]}]}},
            "c.obj":{"connect":)" + spec + "}}}");
        btk::route::build_route_file(src, out);
    };
    SECTION("incremental rail joins share invalidation and retain materials") {
        scene(R"({"from":"a.obj","to":"b.obj"})");
        btk::route::BuildRouteOptions options;
        options.incremental = true;
        auto before = read_text(out / "build_info.json");
        CHECK(btk::route::build_route_file(src, out, options).reused_meshes == 3);
        CHECK(read_text(out / "build_info.json") == before);
        auto input = read_text(src);
        input.replace(input.find("20,3,-20"), 8, "21,3,-20");
        write_text(src, input);
        CHECK(btk::route::build_route_file(src, out, options).rebuilt_meshes == 3);
        btk::route::build_route_file(src, tmp.path / "fresh");
        CHECK(read_text(out / "build_info.json") == read_text(tmp.path / "fresh/build_info.json"));
    }
    SECTION("downstream tube centres, gauge, bank and vertices are inherited") {
        scene(R"({"from":"a.obj","to":"b.obj"})");
        auto doc = btk::core::JsonDoc::parse_file(out / "scene_checks.json");
        auto* checks = yyjson_obj_get(doc.root(), "surface_checks");
        auto world = btk::extract::load_scene(out, btk::core::Nmo("unused", false), true);
        auto audit = btk::extract::inspect_surfaces(world, checks);
        REQUIRE(audit.joints == 32);
        REQUIRE(audit.findings.empty());
        for (auto& obj : world) {
            if (obj.name != "B") continue;
            for (std::size_t k = 2; k < obj.packed.positions.size(); k += 3)
                obj.packed.positions[k] -= 0.05f;
        }
        auto shifted = btk::extract::inspect_surfaces(world, checks);
        CHECK(shifted.status == "failed");
        REQUIRE(shifted.findings.size() == 16);
        for (const auto& finding : shifted.findings) CHECK(finding.kind == "open_joint");
        const auto link = btk::core::read_obj(out / "c.obj");
        const auto a = btk::core::read_obj(out / "a.obj");
        const auto b = btk::core::read_obj(out / "b.obj");
        REQUIRE(a.size() == 112);
        REQUIRE(b.size() == 112);
        for (int side : {0,1}) {
            int matches = 0;
            for (const auto& tri : (side ? b : a)) {
                for (auto p : tri.points) {
                    if (std::abs(p.x - (side ? 0 : 6)) > 1e-6) continue;
                    ++matches;
                    if (side) p = {20 + p.z, p.y + 3, -20};
                    else p.x -= 6;
                    bool hit = false;
                    for (const auto& lt : link) for (auto q : lt.points)
                        if (v_dist(p,q) < 1e-5) hit = true;
                    REQUIRE(hit);
                }
            }
            CHECK(matches == 48);
        }
    }
    SECTION("invalid input leaves the project unpublished") {
        SECTION("grade cannot reach target") {
            CHECK_THROWS(scene(R"({"from":"a.obj","to":"b.obj","max_grade":0.01})"));
        }
        SECTION("absent target") {
            CHECK_THROWS(scene(R"({"from":"a.obj","to":"other.obj"})"));
        }
        SECTION("two links using one end") {
            CHECK_THROWS(build_tracks(tmp, {
                {"a", R"({"sweep":{"kind":"floor","segments":[{"line":[5,0,0]}]}})"},
                {"b", R"({"sweep":{"kind":"floor","origin":[20,0,0],"segments":[{"line":[10,0,0]}]}})"},
                {"c", R"({"connect":{"from":"a.obj","to":"b.obj"}})"},
                {"d", R"({"connect":{"from":"a.obj","to":"b.obj"}})"}}));
        }
        CHECK_FALSE(std::filesystem::exists(out));
    }
}

TEST_CASE("Connected paving keeps its texture phase and imports only used stock materials", "[route][scene][paving]") {
    TempDirGuard tmp("paving");
    auto path = [&](std::string style) {
        build_tracks(tmp, {
            {"a", R"({"sweep":{"kind":"floor","paving":"stone","segments":[{"line":[7,0,0]}]}})"},
            {"b", R"({"sweep":{"kind":"floor","paving":")" + style +
                   R"(","width":7,"origin":[23,0,0],"segments":[{"line":[5,0,0]}]}})"},
            {"join", R"({"connect":{"from":"a.obj","to":"b.obj"}})"}
        });
    };
    SECTION("tapered deck") {
        path("stone");
        for (auto name : {"a.obj","join.obj","b.obj"}) {
            auto mesh = btk::core::read_obj(tmp.path / "out" / name);
            int top = 0;
            for (const auto& t : mesh) {
                if (t.material != "Floor_Top_Flat") continue;
                ++top;
                REQUIRE(t.uvs);
                for (int j = 0; j < 3; ++j) {
                    const auto uv = (*t.uvs)[j];
                    CHECK(std::abs(uv.y - t.points[j].x / 5) < 1e-5);
                    CHECK((uv.x == 0 || uv.x == 0.5 || uv.x == 1));
                }
            }
            CHECK(top > 0);
        }
        auto file = read_text(tmp.path / "out/manifest.json");
        CHECK(file.find("Floor_Top_Flat.bmp") != std::string::npos);
        CHECK(file.find("Floor_Side.bmp") != std::string::npos);
        CHECK(file.find("Floor_Wood") == std::string::npos);
    }
    SECTION("incompatible finishes") { CHECK_THROWS(path("wood")); }
    SECTION("rail does not reverse a texture over its wrap seam") {
        build_tracks(tmp, {{"r", R"({"sweep":{"kind":"rail","segments":[{"line":[4,0,0]}]}})"}});
        for (const auto& t : btk::core::read_obj(tmp.path / "out/r.obj")) {
            if (t.points[0].x == t.points[1].x && t.points[1].x == t.points[2].x) continue;
            REQUIRE(t.uvs);
            for (int j = 0; j < 3; ++j)
                CHECK(std::abs((*t.uvs)[j].x - (*t.uvs)[(j+1)%3].x) <= 0.125);
        }
    }
}

TEST_CASE("Graph instances scope links and bind typed mechanism inputs", "[route][scene][instances]") {
    TempDirGuard tmp("graph");
    auto src = tmp.path / "scene.json";
    auto out = tmp.path / "out";
    auto make = [&](std::string bindings, std::string id = "west", std::string target = "in") {
        write_text(tmp.path / "gate.json", R"({"kind":"graph","sym":"gate","name":"${side} gate",
            "inputs":[{"sym":"start"}],"local_parameters":[
                {"sym":"point","vec3":[1,{"$bind":"height"},3]},
                {"sym":"door","object":{"class":"CK3dObject","name":"${side}Door"}},
                {"sym":"pulse","message":"Open_${side}"}],
            "sub_behaviors":[{"kind":"bb","sym":"open","inputs":[{"sym":"in"}],
                "in_parameters":[{"sym":"dest","source":"point"}]}],
            "links":[{"from":"start","to":")" + target + R"(","delay":{"$bind":"wait"}}]})");
        write_text(src, R"({"format":"btk.scene.v1","manifest":{"scenes":[{"objects":[
            {"name":"EastDoor"},{"name":"WestDoor"}]}]},"meshes":{},"graphs":[
            {"template":"gate.json","id":"east","bindings":{"side":"East","height":2,"wait":0}},
            {"template":"gate.json","id":")" + id + R"(","bindings":)" + bindings + "}]}");
        btk::route::build_route_file(src, out);
    };
    const std::string valid = R"({"side":"West","height":0.5,"wait":7})";
    SECTION("independent bindings with preserved order") {
        make(valid);
        auto doc = btk::core::JsonDoc::parse_file(out / "script_graphs.json");
        auto* scripts = yyjson_obj_get(doc.root(), "scripts");
        REQUIRE(yyjson_arr_size(scripts) == 2);
        auto* w = yyjson_arr_get(scripts, 1);
        CHECK(btk::core::json_str(w,"sym") == "west_gate");
        auto* locals = yyjson_obj_get(w, "local_parameters");
        CHECK(btk::core::json_str(yyjson_arr_get(locals,2),"message") == "Open_West");
        auto* pt = yyjson_obj_get(yyjson_arr_get(locals,0),"vec3");
        CHECK(yyjson_get_num(yyjson_arr_get(pt,1)) == 0.5);
        auto* link = yyjson_arr_get(yyjson_obj_get(w,"links"),0);
        CHECK(btk::core::json_str(link,"from") == "west_start");
        CHECK(btk::core::json_str(link,"to") == "west_in");
        CHECK(btk::core::json_int(link,"delay") == 7);
        CHECK(read_text(out / "script_graphs.json").find("west_point") != std::string::npos);
    }
    SECTION("invalid input leaves the project unpublished") {
        SECTION("bad target") { CHECK_THROWS(make(R"({"side":"North","height":1,"wait":7})")); }
        SECTION("bad delay") { CHECK_THROWS(make(R"({"side":"West","height":1,"wait":-1})")); }
        SECTION("missing parameter") { CHECK_THROWS(make(R"({"side":"West","wait":1})")); }
        SECTION("unused parameter") { CHECK_THROWS(make(R"({"side":"West","height":1,"wait":1,"waitt":2})")); }
        SECTION("cross-instance alias") { CHECK_THROWS(make(valid,"east")); }
        SECTION("wrong direction") { CHECK_THROWS(make(valid,"west","start")); }
        CHECK_FALSE(std::filesystem::exists(out));
    }
}

TEST_CASE("Closed scene sweeps weld their ends without coincident caps", "[route][scene][closed]") {
    TempDirGuard tmp("closed");
    SECTION("inconsistent end section") {
        CHECK_THROWS(build_tracks(tmp, {{"ring", R"({"sweep":{"kind":"rail","gauge":[[0,3.8],[1,4]],
            "segments":[{"arc":{"radius":10,"angle":360}}]}})"}}));
    }
    SECTION("closed profile") {
        build_tracks(tmp, {{"ring", R"({"sweep":{"kind":"loft","section":[[-1,0],[0,1],[1,0]],
            "segments":[{"arc":{"radius":10,"angle":360}}]}})"}});
        auto mesh = btk::core::read_obj(tmp.path / "out/ring.obj");
        double max_v = 0;
        for (const auto& tri : mesh) {
            const auto& p = tri.points;
            CHECK_FALSE((p[0].x == 0 && p[1].x == 0 && p[2].x == 0));
            REQUIRE(tri.uvs);
            for (auto uv : *tri.uvs) max_v = std::max(max_v, uv.y);
        }
        CHECK(max_v == 13);
    }
}

TEST_CASE("Generated track groups follow the stock presets unless explicitly authored", "[scene][groups]") {
    TempDirGuard tmp("group_defaults");
    const auto src = tmp.path / "scene.json", out = tmp.path / "out";
    write_text(src, R"({"format":"btk.scene.v1","manifest":{"groups":[{"name":"Shadow"}],"scenes":[{
        "objects":[{"name":"A","mesh":{"obj":"stone.obj"}},{"name":"B","mesh":{"obj":"wood.obj"}},
                   {"name":"C","mesh":{"obj":"rail.obj"}},{"name":"D","mesh":{"obj":"rail.obj"},"groups":[]}]
        }]},"meshes":{
        "stone.obj":{"sweep":{"kind":"floor","segments":[{"line":[2,0,0]}]}},
        "wood.obj":{"sweep":{"kind":"floor","paving":"wood","segments":[{"line":[2,0,0]}]}},
        "rail.obj":{"sweep":{"kind":"rail","segments":[{"line":[2,0,0]}]}}}})");
    btk::route::build_route_file(src, out);
    auto doc = btk::core::JsonDoc::parse_file(out / "manifest.json");
    auto* items = yyjson_obj_get(yyjson_arr_get(yyjson_obj_get(doc.root(),"scenes"),0),"objects");
    auto groups = [&](int index) {
        std::set<std::string> result;
        std::size_t i,n;
        yyjson_val* name;
        yyjson_arr_foreach(yyjson_obj_get(yyjson_arr_get(items,index),"groups"),i,n,name)
            result.insert(yyjson_get_str(name));
        return result;
    };
    CHECK(groups(0) == std::set<std::string>{"Phys_Floors","Shadow","Sound_HitID_01","Sound_RollID_01"});
    CHECK(groups(1) == std::set<std::string>{"Phys_Floors","Shadow","Sound_HitID_02","Sound_RollID_02"});
    CHECK(groups(2) == std::set<std::string>{"Phys_FloorRails","Sound_HitID_03","Sound_RollID_03"});
    CHECK(groups(3).empty());
    CHECK(yyjson_arr_size(yyjson_obj_get(doc.root(),"groups")) == 9);
}

TEST_CASE("Twisted sweeps rotate about their spatial tangent even on sparse grades", "[p4][sweep]") {
    TempDirGuard tmp("twist");
    build_tracks(tmp, {{"deck", R"({"sweep":{"kind":"floor","width":4,"step":10,"twist":360,
        "paving":"plain","segments":[{"line":[20,0,10]}]}})"}});
    const auto mesh = btk::core::read_obj(tmp.path / "out" / "deck.obj");
    REQUIRE(mesh.size() >= 90*8);
    bool inverted = false, pitched = false;
    for (const auto& tri : mesh) {
        for (auto p : tri.points) {
            if (std::abs(p.x + 0.5*p.y - 12.5) < 1e-5 && p.y > 5.1) inverted = true;
            if (p.x < 10 && std::abs(p.x + 0.5*p.y - 25.*22/90) < 1e-5 &&
                std::abs(p.y - 2.5) > 0.5) pitched = true;
        }
    }
    CHECK(inverted);
    CHECK(pitched);
    CHECK_THROWS(build_tracks(tmp, {{"x", R"({"sweep":{"kind":"rail","twist":1e9,
        "segments":[{"line":[20,0,0]}]}})"}}));
}

namespace {
auto crossroads(std::string fields = "") {
    return std::map<std::string, std::string>{
        {"west", R"({"sweep":{"kind":"floor","width":5,"origin":[-20,0,0],"segments":[{"line":[10,0,1]}]}})"},
        {"east", R"({"sweep":{"kind":"floor","width":8,"origin":[10,-1,0],"segments":[{"line":[12,0,0]}]}})"},
        {"north",
         R"({"sweep":{"kind":"floor","depth":2,"yaw":90,"origin":[0,0,-10],"segments":[{"line":[10,0,0]}]}})"},
        {"south", R"({"sweep":{"kind":"floor","yaw":-90,"origin":[0,0,10],"segments":[{"line":[10,0,0]}]}})"},
        {"hub",
         R"({"junction":{"center":[0,0,0],"ports":[{"end":"west.obj"},{"start":"south.obj"},
             {"start":"north.obj"},{"start":"east.obj"}])" +
             fields + "}}"}};
}
} // namespace
TEST_CASE("Junctions share noncoplanar floor rims, including the underside", "[p4][scene]") {
    TempDirGuard tmp("junction");
    auto spec = crossroads();
    SECTION("each attachment is open and shares the entire ring") {
        build_tracks(tmp, spec);
        const auto out = tmp.path / "out";
        auto doc = btk::core::JsonDoc::parse_file(out / "scene_checks.json");
        auto world = btk::extract::load_scene(out, btk::core::Nmo("unused", false), true);
        auto audit = btk::extract::inspect_surfaces(world, yyjson_obj_get(doc.root(), "surface_checks"));
        REQUIRE(audit.joints == 24);
        REQUIRE(audit.findings.empty());
        for (const auto& t : btk::core::read_obj(out / "hub.obj")) {
            const auto& p = t.points;
            CHECK_FALSE((p[0].x == -10 && p[1].x == -10 && p[2].x == -10));
        }
        btk::route::BuildRouteOptions opts;
        opts.incremental = true;
        REQUIRE(btk::route::build_route_file(tmp.path / "scene.json", out, opts).reused_meshes == 5);
    }
    SECTION("steep transitions fail closed") {
        CHECK_THROWS(build_tracks(tmp, crossroads(R"(,"max_grade":0.04)")));
    }
    SECTION("double claim") {
        spec["other"] = spec["hub"];
        CHECK_THROWS(build_tracks(tmp, spec));
    }
    SECTION("outside the kernel") { CHECK_THROWS(build_tracks(tmp, crossroads(R"(,"core_ratio":1)"))); }
}

TEST_CASE("Deck cutouts have matched top, underside and shaft walls", "[p4][scene]") {
    TempDirGuard tmp("openings");
    auto plate = [&](std::string openings) {
        build_tracks(tmp, {{"p", R"({"platform":{"outline":[[-9,-5],[9,-5],[9,5],[-9,5]],"height":1,"depth":2,
                       "openings":)" +
                                     openings + "}}"}});
    };
    SECTION("split slab edges share vertices and no triangle covers the hole centers") {
        plate(R"([{"ellipse":[-5,0,2,1]},{"rounded_rect":[0,0,4,3,0.5]},
                  {"polygon":[[3,-2],[7,-2],[7,2],[5,1],[3,2]]}])");
        using Point = std::array<double, 3>;
        std::map<std::pair<Point, Point>, int> counts;
        for (const auto& t : btk::core::read_obj(tmp.path / "out/p.obj")) {
            for (int i = 0; i < 3; ++i) {
                auto a = t.points[i], b = t.points[(i + 1) % 3];
                Point p{a.x, a.y, a.z}, q{b.x, b.y, b.z};
                counts[std::minmax(p, q)]++;
            }
            auto [a, b, c] = t.points;
            if (a.y != b.y || b.y != c.y) continue;
            for (double x : {-5., 0., 5.}) {
                btk::core::Vec3d p{x, a.y, 0};
                const auto side = [&](auto r, auto s) { return v_cross(v_sub(r, p), v_sub(s, p)).y; };
                CHECK(std::min({side(a, b), side(b, c), side(c, a)}) < -1e-8);
                CHECK(std::max({side(a, b), side(b, c), side(c, a)}) > 1e-8);
            }
        }
        REQUIRE_FALSE(counts.empty());
        for (auto& [_, count] : counts) REQUIRE(count == 2);
    }
    SECTION("junction core") {
        build_tracks(tmp, crossroads(R"(,"openings":[{"ellipse":[0,0,1.5,2]}])"));
        CHECK_FALSE(btk::core::read_obj(tmp.path / "out/hub.obj").empty());
    }
    SECTION("touching or nested contours cannot publish") {
        CHECK_THROWS(plate(R"([{"ellipse":[7,0,2,1]}])"));
        CHECK_THROWS(plate(R"([{"ellipse":[0,0,2,2]},{"ellipse":[0,0,1,1]}])"));
        CHECK_THROWS(plate(R"([{"rounded_rect":[0,0,3,1,1]}])"));
        CHECK_THROWS(build_tracks(tmp, crossroads(R"(,"openings":[{"ellipse":[0,0,6,2]}])")));
    }
}

TEST_CASE("Auto paving fits whole repeats across a graded or tapered chain", "[p4][paving]") {
    TempDirGuard tmp("autopave");
    auto build = [&](int width) {
        build_tracks(tmp, {
            {"a", R"({"sweep":{"kind":"floor","paving":"auto","width":)" + std::to_string(width) +
                  R"(,"segments":[{"line":[7,0,0]}]}})"},
            {"b", R"({"sweep":{"kind":"floor","paving":"auto","width":)" + std::to_string(width+2) +
                  R"(,"origin":[23,0,0],"segments":[{"line":[5,0,0]}]}})"},
            {"join", R"({"connect":{"from":"a.obj","to":"b.obj"}})"}
        });
    };
    for (int width : {4,10}) {
        build(width);
        for (auto name : {"a.obj","join.obj","b.obj"}) {
            const auto mesh = btk::core::read_obj(tmp.path / "out" / name);
            double low=100, high=-100;
            bool border = false;
            for (const auto& tri : mesh) {
                if (tri.material == "Floor_Top_Border") border = true;
                if (tri.material != (width==4 ? "Floor_Top_Flat" : "Floor_Top_Boderless")) continue;
                REQUIRE(tri.uvs);
                for (int i=0;i<3;++i) {
                    const auto uv=(*tri.uvs)[i];
                    low=std::min(low,uv.x);
                    high=std::max(high,uv.x);
                    CHECK(std::abs(uv.y-tri.points[i].x*6/28) < 1e-6);
                }
            }
            CHECK(border == (width==10));
            CHECK(low==0);
            CHECK(high==(width==4?1:2));
        }
    }
    CHECK_THROWS(build_tracks(tmp,{{"v",R"({"sweep":{"kind":"floor","paving":"auto",
        "section":"v","segments":[{"line":[10,0,0]}]}})"}}));
}

TEST_CASE("Variable-height rollable platforms seal concave bowls, holes, and multi-height road ports",
          "[scene][platform]") {
    TempDirGuard tmp("rollable_platform");

    SECTION("standalone concave sloped bowl with eccentric hole is watertight and open through the shaft") {
        build_tracks(tmp, {
            {"bowl", R"({"platform":{
                "outline":[[-14,-12],[14,-12],[14,12],[4,12],[4,6],[-4,6],[-4,12],[-14,12]],
                "height":2.0,
                "depth":3.0,
                "paving":"stone",
                "openings":[{"ellipse":[-4,-2,2.5,2.0]}],
                "surface":{
                    "step":2.0,
                    "grade":[-0.05,0.03],
                    "features":[
                        {"bowl":{"center":[0,0],"radius":[13,11],"depth":1.8}},
                        {"trough":{"from":[2,-8],"to":[10,-8],"width":3.0,"depth":0.4}},
                        {"ramp":{"from":[-12,4],"to":[-6,4],"rise":0.6}}
                    ]
                }
            }})"}});

        const auto out = tmp.path / "out";
        const auto tris = btk::core::read_obj(out / "bowl.obj");
        REQUIRE(tris.size() > 200);

        using Pt = std::array<int64_t, 3>;
        auto q = [](btk::core::Vec3d v) -> Pt {
            return {static_cast<int64_t>(std::llround(v.x * 1e4)),
                    static_cast<int64_t>(std::llround(v.y * 1e4)),
                    static_cast<int64_t>(std::llround(v.z * 1e4))};
        };
        std::map<std::pair<Pt, Pt>, int> directed;
        double top_min_y = 1e9, top_max_y = -1e9;
        int top_faces = 0, bottom_faces = 0, wall_faces = 0;
        for (const auto& t : tris) {
            const auto& p = t.points;
            const auto n = v_cross(v_sub(p[1], p[0]), v_sub(p[2], p[0]));
            REQUIRE(v_len(n) > 1e-8);
            REQUIRE(t.normals.has_value());
            for (int i = 0; i < 3; ++i) {
                CHECK(v_dot(n, (*t.normals)[i]) > 0.0);
                ++directed[{q(p[i]), q(p[(i + 1) % 3])}];
            }
            if (t.material == "Floor_Top_Flat") {
                ++top_faces;
                CHECK(n.y > 0.0);
                for (const auto& v : p) {
                    top_min_y = std::min(top_min_y, v.y);
                    top_max_y = std::max(top_max_y, v.y);
                }
                const btk::core::Vec3d c{(p[0].x + p[1].x + p[2].x) / 3.0, 0.0, (p[0].z + p[1].z + p[2].z) / 3.0};
                const double ux = (c.x + 4.0) / 2.5, uz = (c.z + 2.0) / 2.0;
                CHECK(ux * ux + uz * uz >= 1.0 - 1e-3);
            } else if (n.y < -1e-6) {
                ++bottom_faces;
                const btk::core::Vec3d c{(p[0].x + p[1].x + p[2].x) / 3.0, 0.0, (p[0].z + p[1].z + p[2].z) / 3.0};
                const double ux = (c.x + 4.0) / 2.5, uz = (c.z + 2.0) / 2.0;
                CHECK(ux * ux + uz * uz >= 1.0 - 1e-3);
            } else {
                ++wall_faces;
                CHECK(std::abs(n.y) < 1e-6);
            }
        }
        CHECK(top_faces == bottom_faces);
        CHECK(wall_faces > 20);
        CHECK(top_max_y - top_min_y > 1.5);
        for (const auto& [edge, cnt] : directed) {
            REQUIRE(cnt == 1);
            REQUIRE(directed.contains({edge.second, edge.first}));
        }

        // Verify shadow receiver group and solid audit pass
        auto world = btk::extract::load_scene(out, btk::core::Nmo("unused", false), true);
        auto doc = btk::core::JsonDoc::parse_file(out / "scene_checks.json");
        auto audit = btk::extract::inspect_surfaces(world, yyjson_obj_get(doc.root(), "surface_checks"));
        CHECK(audit.status == "passed");
        CHECK(audit.receivers == 1);
    }

    SECTION("multi-height road ports stitch seamlessly with verified perimeter joints and rollback on invalid edits") {
        auto valid_scene = [&] {
            return std::map<std::string, std::string>{
                {"entry", R"({"sweep":{"kind":"floor","width":5,"depth":4,"origin":[-24,1.2,0],"segments":[{"line":[10,0,-0.4]}]}})"},
                {"high_out", R"({"sweep":{"kind":"floor","width":5,"depth":3,"origin":[14,1.5,6],"segments":[{"line":[10,0,0.3]}]}})"},
                {"low_out", R"({"sweep":{"kind":"floor","width":5,"depth":5,"origin":[14,-1.2,-6],"segments":[{"line":[10,0,-0.5]}]}})"},
                {"bowl", R"({"platform":{
                    "outline":[[-14,-14],[14,-14],[14,14],[-14,14]],
                    "height":0.0,
                    "depth":4.0,
                    "port_blend":6.0,
                    "openings":[{"ellipse":[-3,2,2.5,2.5]}],
                    "ports":[{"end":"entry.obj"},{"start":"high_out.obj"},{"start":"low_out.obj"}],
                    "surface":{"step":2.0,"features":[{"bowl":{"center":[0,0],"radius":13,"depth":1.5}}]}
                }})"}};
        };
        build_tracks(tmp, valid_scene());
        const auto out = tmp.path / "out";
        auto doc = btk::core::JsonDoc::parse_file(out / "scene_checks.json");
        auto world = btk::extract::load_scene(out, btk::core::Nmo("unused", false), true);
        auto audit = btk::extract::inspect_surfaces(world, yyjson_obj_get(doc.root(), "surface_checks"));
        INFO(audit.to_json());
        REQUIRE(audit.status == "passed");
        REQUIRE(audit.joints == 18);
        REQUIRE(audit.findings.empty());

        btk::route::BuildRouteOptions opts;
        opts.incremental = true;
        REQUIRE(btk::route::build_route_file(tmp.path / "scene.json", out, opts).reused_meshes == 4);

        const auto prev_obj_sha = btk::core::sha256_file(out / "bowl.obj");
        const auto prev_manifest_sha = btk::core::sha256_file(out / "manifest.json");

        // Invalid inputs must fail with mesh locator and leave previous output intact
        auto check_fails_cleanly = [&](std::map<std::string, std::string> bad, const std::string& expected_substr) {
            bool threw = false;
            try {
                build_tracks(tmp, bad);
            } catch (const std::exception& e) {
                threw = true;
                CHECK(std::string(e.what()).find(expected_substr) != std::string::npos);
            }
            CHECK(threw);
            CHECK(btk::core::sha256_file(out / "bowl.obj") == prev_obj_sha);
            CHECK(btk::core::sha256_file(out / "manifest.json") == prev_manifest_sha);
        };

        // 1. Steep grade exceeds max_grade
        auto steep = valid_scene();
        steep["bowl"] = R"({"platform":{
            "outline":[[-14,-14],[14,-14],[14,14],[-14,14]],
            "height":0.0,"depth":4.0,"max_grade":0.05,
            "ports":[{"end":"entry.obj"},{"start":"high_out.obj"},{"start":"low_out.obj"}],
            "surface":{"step":2.0,"features":[{"bowl":{"center":[0,0],"radius":13,"depth":2.0}}]}
        }})";
        check_fails_cleanly(steep, "meshes.bowl.obj");

        // 2. Port not on outline edge
        auto off_edge = valid_scene();
        off_edge["high_out"] = R"({"sweep":{"kind":"floor","width":5,"depth":3,"origin":[16,1.5,6],"segments":[{"line":[10,0,0]}]}})";
        check_fails_cleanly(off_edge, "meshes.bowl.obj");

        // 3. Port facing inward instead of outward
        auto inward = valid_scene();
        inward["high_out"] = R"({"sweep":{"kind":"floor","width":5,"depth":3,"yaw":180,"origin":[14,1.5,6],"segments":[{"line":[10,0,0]}]}})";
        check_fails_cleanly(inward, "meshes.bowl.obj");

        // 4. Invalid surface step
        auto bad_step = valid_scene();
        bad_step["bowl"] = R"({"platform":{
            "outline":[[-14,-14],[14,-14],[14,14],[-14,14]],
            "surface":{"step":0.01}
        }})";
        check_fails_cleanly(bad_step, "meshes.bowl.obj");
    }

    SECTION("diagonal port on octagonal parabolic wood bowl passes joint and geometry checks") {
        // Octagon with a 45-degree NE edge from (14, 6) to (6, 14), midpoint (10, 10), outward (1, 1)/sqrt(2) (yaw -45)
        build_tracks(tmp, {
            {"diag_out", R"({"sweep":{"kind":"floor","paving":"wood","width":5,"depth":4,"origin":[10,0.8,10],"yaw":-45,"segments":[{"line":[10,0,0]}]}})"},
            {"oct", R"({"platform":{
                "outline":[[-14,-6],[-6,-14],[6,-14],[14,-6],[14,6],[6,14],[-6,14],[-14,6]],
                "height":0.0,
                "depth":4.0,
                "paving":"wood",
                "openings":[{"rounded_rect":[-3,-3,4,4,0.8]}],
                "ports":[{"start":"diag_out.obj"}],
                "surface":{"step":2.0,"features":[{"bowl":{"center":[0,0],"radius":14,"depth":1.2,"profile":"parabolic"}}]}
            }})"}});
        const auto out = tmp.path / "out";
        auto doc = btk::core::JsonDoc::parse_file(out / "scene_checks.json");
        auto world = btk::extract::load_scene(out, btk::core::Nmo("unused", false), true);
        auto audit = btk::extract::inspect_surfaces(world, yyjson_obj_get(doc.root(), "surface_checks"));
        INFO(audit.to_json());
        REQUIRE(audit.status == "passed");
        REQUIRE(audit.joints == 6);
        CHECK(world.size() == 2);
        for (const auto& obj : world) {
            CHECK(obj.has_group("Phys_Floors"));
            CHECK(obj.has_group("Shadow"));
            CHECK(obj.has_group("Sound_RollID_02"));
        }
    }

    SECTION("scattered TPS control points and bicubic height grids interpolate exact elevations") {
        // 2D thin-plate spline control points at (-10,-10)=1, (10,-10)=-1, (10,10)=1.5, (-10,10)=0, (0,0)=-1.2
        build_tracks(tmp, {
            {"tps", R"({"platform":{
                "outline":[[-10,-10],[10,-10],[10,10],[-10,10]],
                "depth":3.0,
                "surface":{
                    "step":2.0,
                    "points":[[-10,-10,1.0],[10,-10,-1.0],[10,10,1.5],[-10,10,0.0],[0,0,-1.2]]
                }
            }})"}});
        auto tris = btk::core::read_obj(tmp.path / "out/tps.obj");
        REQUIRE(tris.size() > 100);
        auto check_height_at = [&](const std::vector<btk::core::Triangle>& mesh, double x, double z, double expected) {
            bool found = false;
            for (const auto& t : mesh) {
                if (t.material != "Floor_Top_Boderless") continue;
                for (const auto& p : t.points) {
                    if (std::hypot(p.x - x, p.z - z) < 1e-4) {
                        CHECK(std::abs(p.y - expected) < 1e-4);
                        found = true;
                    }
                }
            }
            CHECK(found);
        };
        check_height_at(tris, -10, -10, 1.0);
        check_height_at(tris, 10, -10, -1.0);
        check_height_at(tris, 10, 10, 1.5);
        check_height_at(tris, -10, 10, 0.0);
        check_height_at(tris, 0, 0, -1.2);

        // Collinear 1D wave control points + bicubic Catmull-Rom grid
        build_tracks(tmp, {
            {"wave", R"({"platform":{
                "outline":[[-8,-6],[8,-6],[8,6],[-8,6]],
                "depth":3.0,
                "surface":{
                    "step":2.0,
                    "points":[[-8,0,0.0],[0,0,1.5],[8,0,0.0]]
                }
            }})"}});
        auto wave_tris = btk::core::read_obj(tmp.path / "out/wave.obj");
        check_height_at(wave_tris, -8, 0, 0.0);
        check_height_at(wave_tris, 0, 0, 1.5);
        check_height_at(wave_tris, 8, 0, 0.0);

        build_tracks(tmp, {
            {"grid", R"({"platform":{
                "outline":[[-8,-8],[8,-8],[8,8],[-8,8]],
                "depth":3.0,
                "surface":{
                    "step":2.0,
                    "grid":{
                        "min":[-8,-8],"max":[8,8],
                        "heights":[[0.0,0.5,0.0],[0.5,-1.5,0.5],[0.0,1.0,0.0]]
                    }
                }
            }})"}});
        auto grid_tris = btk::core::read_obj(tmp.path / "out/grid.obj");
        check_height_at(grid_tris, 0, 0, -1.5);
        check_height_at(grid_tris, 0, 8, 1.0);
        check_height_at(grid_tris, -8, 0, 0.5);

        // Duplicate XZ points and non-rectangular grids fail cleanly
        CHECK_THROWS(build_tracks(tmp, {{"bad_dup", R"({"platform":{
            "outline":[[-8,-8],[8,-8],[8,8],[-8,8]],
            "surface":{"points":[[0,0,1.0],[0,0,2.0]]}}})"}}));
        CHECK_THROWS(build_tracks(tmp, {{"bad_grid", R"({"platform":{
            "outline":[[-8,-8],[8,-8],[8,8],[-8,8]],
            "surface":{"grid":{"min":[-8,-8],"max":[8,8],"heights":[[0,1],[0,1,2]]}}}})"}}));
    }

    SECTION("auto-outlined split and merge platforms flare smoothly between angled multi-height ports") {
        // Y-split: entry at (-16, 0, 0) splits into north (+25 deg, y=+1.5) and south (-25 deg, y=-1.2)
        build_tracks(tmp, {
            {"entry", R"({"sweep":{"kind":"floor","paving":"stone","width":6,"depth":4,"origin":[-28,0,0],"segments":[{"line":[12,0,0]}]}})"},
            {"north", R"({"sweep":{"kind":"floor","paving":"wood","width":5,"depth":4,"origin":[16,1.5,10],"yaw":-25,"segments":[{"line":[12,0,0]}]}})"},
            {"south", R"({"sweep":{"kind":"floor","paving":"stone","width":5,"depth":4,"origin":[16,-1.2,-10],"yaw":25,"segments":[{"line":[12,0,0]}]}})"},
            {"fork", R"({"platform":{
                "depth":4.0,
                "flare":0.35,
                "openings":[{"ellipse":[2,0,2.0,2.0]}],
                "ports":[{"end":"entry.obj"},{"start":"north.obj"},{"start":"south.obj"}]
            }})"}});
        const auto out = tmp.path / "out";
        auto doc = btk::core::JsonDoc::parse_file(out / "scene_checks.json");
        auto world = btk::extract::load_scene(out, btk::core::Nmo("unused", false), true);
        auto audit = btk::extract::inspect_surfaces(world, yyjson_obj_get(doc.root(), "surface_checks"));
        INFO(audit.to_json());
        REQUIRE(audit.status == "passed");
        REQUIRE(audit.joints == 18);
        CHECK(audit.checked_splices == 3);
        CHECK(audit.uncovered_splices.empty());
        CHECK(audit.open_shells.empty());

        // Parallel Y-merge without manual outline
        build_tracks(tmp, {
            {"in_a", R"({"sweep":{"kind":"floor","paving":"wood","width":5,"depth":4,"origin":[-26,1.0,7],"segments":[{"line":[10,0,0]}]}})"},
            {"in_b", R"({"sweep":{"kind":"floor","paving":"stone","width":5,"depth":4,"origin":[-26,-1.0,-7],"segments":[{"line":[10,0,0]}]}})"},
            {"out_c", R"({"sweep":{"kind":"floor","paving":"stone","width":6,"depth":4,"origin":[14,0.0,0],"segments":[{"line":[10,0,0]}]}})"},
            {"merge", R"({"platform":{
                "depth":4.0,
                "flare":0.4,
                "ports":[{"end":"in_a.obj"},{"end":"in_b.obj"},{"start":"out_c.obj"}]
            }})"}});
        auto doc2 = btk::core::JsonDoc::parse_file(out / "scene_checks.json");
        auto world2 = btk::extract::load_scene(out, btk::core::Nmo("unused", false), true);
        auto audit2 = btk::extract::inspect_surfaces(world2, yyjson_obj_get(doc2.root(), "surface_checks"));
        INFO(audit2.to_json());
        REQUIRE(audit2.status == "passed");
        REQUIRE(audit2.joints == 18);
        CHECK(audit2.checked_splices == 3);
        CHECK(audit2.open_shells.empty());

        // Invalid auto-outline requests fail cleanly
        CHECK_THROWS(build_tracks(tmp, {
            {"solo", R"({"sweep":{"kind":"floor","width":5,"origin":[-10,0,0],"segments":[{"line":[10,0,0]}]}})"},
            {"bad", R"({"platform":{"ports":[{"end":"solo.obj"}]}})"}}));
    }

    SECTION("sliced and fractured platforms split bowls into watertight shards with intentional gap checks") {
        // Cross-fractured sloped bowl with fault drop and inner opening
        build_tracks(tmp, {
            {"shattered", R"({"platform":{
                "outline":[[-14,-14],[14,-14],[14,14],[-14,14]],
                "height":1.0,
                "depth":3.0,
                "openings":[{"ellipse":[-7,-7,2.0,2.0]}],
                "surface":{"step":2.0,"features":[{"bowl":{"center":[0,0],"radius":14,"depth":1.5}}]},
                "cuts":[
                    {"from":[0,-14],"to":[0,14],"width":3.0,"drop":-0.8},
                    {"from":[-14,0],"to":[14,0],"width":2.5}
                ]
            }})"}});
        const auto out = tmp.path / "out";
        const auto tris = btk::core::read_obj(out / "shattered.obj");
        REQUIRE(tris.size() > 120);
        using Pt = std::array<int64_t, 3>;
        auto q = [](btk::core::Vec3d v) -> Pt {
            return {static_cast<int64_t>(std::llround(v.x * 1e4)),
                    static_cast<int64_t>(std::llround(v.y * 1e4)),
                    static_cast<int64_t>(std::llround(v.z * 1e4))};
        };
        std::map<std::pair<Pt, Pt>, int> directed;
        for (const auto& t : tris) {
            const auto& p = t.points;
            const auto c = btk::core::Vec3d{(p[0].x + p[1].x + p[2].x) / 3.0, 0.0,
                                            (p[0].z + p[1].z + p[2].z) / 3.0};
            const auto n = v_cross(v_sub(p[1], p[0]), v_sub(p[2], p[0]));
            if (std::abs(n.y) > 1e-6) {
                CHECK(std::abs(c.x) >= 1.5 - 1e-4);
                CHECK(std::abs(c.z) >= 1.25 - 1e-4);
            }
            for (int i = 0; i < 3; ++i) ++directed[{q(p[i]), q(p[(i + 1) % 3])}];
        }
        for (const auto& [edge, cnt] : directed) {
            REQUIRE(cnt == 1);
            REQUIRE(directed.contains({edge.second, edge.first}));
        }
        auto doc = btk::core::JsonDoc::parse_file(out / "scene_checks.json");
        auto world = btk::extract::load_scene(out, btk::core::Nmo("unused", false), true);
        auto audit = btk::extract::inspect_surfaces(world, yyjson_obj_get(doc.root(), "surface_checks"));
        INFO(audit.to_json());
        REQUIRE(audit.status == "passed");
        CHECK(audit.gaps == 2);
        CHECK(audit.open_shells.empty());

        // Fractured platform with connected entry/exit ports on opposite shards
        build_tracks(tmp, {
            {"in_road", R"({"sweep":{"kind":"floor","paving":"stone","width":5,"depth":4,"origin":[-24,0,0],"segments":[{"line":[10,0,0]}]}})"},
            {"out_road", R"({"sweep":{"kind":"floor","paving":"stone","width":5,"depth":4,"origin":[14,0,0],"segments":[{"line":[10,0,0]}]}})"},
            {"chasm", R"({"platform":{
                "outline":[[-14,-10],[14,-10],[14,10],[-14,10]],
                "height":0.0,
                "depth":4.0,
                "ports":[{"end":"in_road.obj"},{"start":"out_road.obj"}],
                "cuts":[{"from":[0,-10],"to":[0,10],"width":4.0}]
            }})"}});
        auto doc2 = btk::core::JsonDoc::parse_file(out / "scene_checks.json");
        auto world2 = btk::extract::load_scene(out, btk::core::Nmo("unused", false), true);
        auto audit2 = btk::extract::inspect_surfaces(world2, yyjson_obj_get(doc2.root(), "surface_checks"));
        INFO(audit2.to_json());
        REQUIRE(audit2.status == "passed");
        CHECK(audit2.joints == 12);
        CHECK(audit2.gaps == 1);
        CHECK(audit2.checked_splices == 2);
        CHECK(audit2.open_shells.empty());

        // Cut hitting a connected port or erasing entire platform fails cleanly
        CHECK_THROWS(build_tracks(tmp, {
            {"in_road", R"({"sweep":{"kind":"floor","paving":"stone","width":5,"depth":4,"origin":[-24,0,0],"segments":[{"line":[10,0,0]}]}})"},
            {"bad_cut", R"({"platform":{
                "outline":[[-14,-10],[14,-10],[14,10],[-14,10]],
                "ports":[{"end":"in_road.obj"}],
                "cuts":[{"from":[-14,0],"to":[14,0],"width":2.0}]
            }})"}}));
        CHECK_THROWS(build_tracks(tmp, {
            {"gone", R"({"platform":{
                "outline":[[-10,-10],[10,-10],[10,10],[-10,10]],
                "cuts":[{"from":[0,-10],"to":[0,10],"width":40.0}]
            }})"}}));
    }

    SECTION("port-aligned platform UVs match sweep seam phase and grain orientation without jumps") {
        // 45-degree diagonal wood sweep entering an octagonal wood platform with uv: "port"
        build_tracks(tmp, {
            {"diag_in", R"({"sweep":{"kind":"floor","paving":"wood","width":5,"depth":4,
                          "origin":[-20,0,-20],"yaw":-45,"segments":[{"line":[14.1421356237,0,0]}]}})"},
            {"plaza", R"({"platform":{
                "outline":[[-14,-6],[-6,-14],[6,-14],[14,-6],[14,6],[6,14],[-6,14],[-14,6]],
                "height":0.0,
                "depth":4.0,
                "paving":"wood",
                "uv":"port",
                "ports":[{"end":"diag_in.obj"}]
            }})"}});
        const auto out = tmp.path / "out";
        const auto sweep_tris = btk::core::read_obj(out / "diag_in.obj");
        const auto deck_tris = btk::core::read_obj(out / "plaza.obj");
        // Compare exact (u, v) at every shared top vertex along the diagonal seam!
        std::vector<std::pair<btk::core::Vec3d, btk::core::Vec2d>> sweep_rim;
        for (const auto& t : sweep_tris) {
            if (t.material != "Floor_Wood") continue;
            for (int i = 0; i < 3; ++i) {
                const auto p = t.points[i];
                if (std::abs((p.x + p.z) - (-20.0)) < 1e-4) sweep_rim.emplace_back(p, (*t.uvs)[i]);
            }
        }
        REQUIRE_FALSE(sweep_rim.empty());
        int matched = 0;
        for (const auto& t : deck_tris) {
            if (t.material != "Floor_Wood") continue;
            for (int i = 0; i < 3; ++i) {
                const auto p = t.points[i];
                const auto uv = (*t.uvs)[i];
                for (const auto& [sp, suv] : sweep_rim) {
                    if (v_dist(p, sp) < 1e-4) {
                        CHECK(std::abs(uv.x - suv.x) < 1e-4);
                        CHECK(std::abs(uv.y - suv.y) < 1e-4);
                        ++matched;
                        break;
                    }
                }
            }
        }
        CHECK(matched >= 3);

        // Sliced platform chains horizontal wall V smoothly (u = vertical depth [0..depth/5], v = perimeter arc / 5)
        build_tracks(tmp, {
            {"slab", R"({"platform":{
                "outline":[[-10,-10],[10,-10],[10,10],[-10,10]],
                "height":0.0,"depth":4.0,"uv":{"angle":30,"offset":[0.2,0.4],"scale":[1.5,1.5]},
                "surface":{"step":2.0,"features":[{"bowl":{"center":[0,0],"radius":10,"depth":1.0}}]},
                "cuts":[{"from":[0,-10],"to":[0,10],"width":3.0}]
            }})"}});
        double max_wall_u = 0.0, max_wall_v = 0.0;
        for (const auto& t : btk::core::read_obj(out / "slab.obj")) {
            if (t.material != "Floor_Side" || !t.uvs) continue;
            const auto n = v_cross(v_sub(t.points[1], t.points[0]), v_sub(t.points[2], t.points[0]));
            if (std::abs(n.y) < 1e-5) {
                for (const auto& uv : *t.uvs) {
                    max_wall_u = std::max(max_wall_u, uv.x);
                    max_wall_v = std::max(max_wall_v, uv.y);
                }
            }
        }
        CHECK(std::abs(max_wall_u - 0.8) < 1e-4);
        CHECK(max_wall_v > 4.0);

        // Invalid uv options fail cleanly
        CHECK_THROWS(build_tracks(tmp, {{"bad_uv", R"({"platform":{
            "outline":[[-8,-8],[8,-8],[8,8],[-8,8]],"uv":"port"}})"}}));
        CHECK_THROWS(build_tracks(tmp, {{"bad_uv2", R"({"platform":{
            "outline":[[-8,-8],[8,-8],[8,8],[-8,8]],"uv":{"scale":0}}})"}}));
    }
}

TEST_CASE("Freeform scenes generate adaptive and layered fall boxes below low finishes and stacked decks",
          "[scene][falls]") {
    TempDirGuard tmp("scene_falls");

    auto build_scene = [&](const std::string& body) {
        btk::core::write_text_atomic(tmp.path / "scene.json", R"({"format":"btk.scene.v1",)" + body + "}");
        btk::route::BuildRouteOptions opts;
        opts.incremental = true;
        return btk::route::build_route_file(tmp.path / "scene.json", tmp.path / "out", opts);
    };

    SECTION("descending floor to y=-61 replaces stale y=-60 DepthTestCubes with safe lower fall boxes") {
        const std::string scene_json = R"(
            "manifest":{
                "groups":[{"name":"DepthTestCubes"}],
                "scenes":[{"objects":[
                    {"name":"LowDeck","mesh":{"obj":"low.obj"}},
                    {"name":"OldFall","visible":false,"groups":["DepthTestCubes"],"mesh":{"obj":"old_fall.obj"}}
                ]}]
            },
            "meshes":{
                "low.obj":{"platform":{"outline":[[-10,-10],[10,-10],[10,10],[-10,10]],"height":-61.0,"depth":4.0}},
                "old_fall.obj":{"sculpt":[{"box":{"material":"Floor_Side","center":[0,-65,0],"half":[20,5,20]}}]}
            },
            "death_zones":{"mode":"under","clearance":12.0}
        )";
        auto res = build_scene(scene_json);
        REQUIRE(res.object_count >= 2);
        auto world = btk::extract::load_scene(tmp.path / "out", btk::core::Nmo("unused", false), true);
        int fall_count = 0;
        for (const auto& obj : world) {
            CHECK(obj.name != "OldFall");
            if (!obj.has_group("DepthTestCubes")) continue;
            ++fall_count;
            CHECK_FALSE(obj.visible);
            // Every fall box top must lie safely below the y=-61 deck (top <= -61 - 4 - 12 = -77 quantized)
            CHECK(obj.packed.bbox_max.y <= -73.0);
        }
        CHECK(fall_count >= 2);
        auto mdoc = btk::core::JsonDoc::parse_file(tmp.path / "out/manifest.json");
        auto* mobjs = yyjson_obj_get(yyjson_arr_get_first(yyjson_obj_get(mdoc.root(), "scenes")), "objects");
        std::size_t mi = 0, mn = 0;
        yyjson_val* mobj = nullptr;
        yyjson_arr_foreach(mobjs, mi, mn, mobj) {
            if (btk::core::json_str(mobj, "name").value_or("").starts_with("Quader")) {
                CHECK(btk::core::json_str(mobj, "class") == "CK3dObject");
            }
        }

        // Incremental rebuild reuses generated fall box meshes cleanly
        auto res2 = build_scene(scene_json);
        CHECK(res2.reused_meshes >= static_cast<std::size_t>(fall_count) + 1);
    }

    SECTION("layered mode adds inter-layer catch slabs and carves explicit drop corridors") {
        auto make_stacked = [](const std::string& extra_dz) {
            return R"(
                "manifest":{"scenes":[{"objects":[
                    {"name":"Upper","mesh":{"obj":"upper.obj"}},
                    {"name":"Lower","mesh":{"obj":"lower.obj"}}
                ]}]},
                "meshes":{
                    "upper.obj":{"platform":{"outline":[[-12,-12],[12,-12],[12,12],[-12,12]],"height":0.0,"depth":3.0}},
                    "lower.obj":{"platform":{"outline":[[-12,-12],[12,-12],[12,12],[-12,12]],"height":-28.0,"depth":3.0}}
                },
                "death_zones":{"mode":"layered")" + extra_dz + "}";
        };
        build_scene(make_stacked(""));
        auto world_slab = btk::extract::load_scene(tmp.path / "out", btk::core::Nmo("unused", false), true);
        int inter_slabs = 0;
        int under_boxes = 0;
        for (const auto& obj : world_slab) {
            if (!obj.has_group("DepthTestCubes")) continue;
            if (obj.packed.bbox_min.y > -28.0 && obj.packed.bbox_max.y < 0.0) ++inter_slabs;
            if (obj.packed.bbox_max.y < -30.0) ++under_boxes;
        }
        CHECK(inter_slabs >= 1);
        CHECK(under_boxes >= 1);

        // Carve a central legal drop corridor through the inter-layer slab
        build_scene(make_stacked(R"(,"corridors":[[-4,4,-28,0,-4,4]])"));
        auto world_corr = btk::extract::load_scene(tmp.path / "out", btk::core::Nmo("unused", false), true);
        for (const auto& obj : world_corr) {
            if (!obj.has_group("DepthTestCubes")) continue;
            if (obj.packed.bbox_min.y > -28.0 && obj.packed.bbox_max.y < 0.0) {
                // Center point (0, -14, 0) must not lie inside any inter-layer death slab
                const bool covers_center =
                    obj.packed.bbox_min.x < 0.0 && obj.packed.bbox_max.x > 0.0 &&
                    obj.packed.bbox_min.z < 0.0 && obj.packed.bbox_max.z > 0.0;
                CHECK_FALSE(covers_center);
            }
        }
    }
}

TEST_CASE("Freeform scene shadow_split partitions a 450-degree helix into non-overlapping Shadow views",
          "[scene][shadow_split]") {
    TempDirGuard tmp("scene_helix_shadow");

    auto make_scene = [](bool enable_split) {
        return std::string(R"({"format":"btk.scene.v1",
            "manifest":{"scenes":[{"objects":[
                {"name":"Helix","class":"CK3dObject","mesh":{"obj":"helix.obj"}}
            ]}]},
            "meshes":{
                "helix.obj":{"sweep":{
                    "kind":"floor","paving":"stone","width":6,"depth":3,
                    "elevation":[[0,0,0],[1,-18,0]],
                    "segments":[{"arc":{"radius":14,"angle":450}}]
                }}
            })") + (enable_split ? R"(,"shadow_split":true})" : "}");
    };
    auto check_overlap = [](const btk::extract::SceneObject& obj) {
        std::vector<btk::core::ShadowTri3> tris;
        const auto& pos = obj.packed.positions;
        for (std::size_t t = 0; t + 9 <= pos.size(); t += 9) {
            tris.push_back({{{pos[t], pos[t + 1], pos[t + 2]},
                             {pos[t + 3], pos[t + 4], pos[t + 5]},
                             {pos[t + 6], pos[t + 7], pos[t + 8]}}});
        }
        return btk::core::has_intra_vertical_overlap(btk::core::index_upward_triangles(tris));
    };

    // 1. Unsplit 450-degree helix exhibits intra-mesh vertical shadow overlap
    {
        btk::core::write_text_atomic(tmp.path / "scene_raw.json", make_scene(false));
        btk::route::build_route_file(tmp.path / "scene_raw.json", tmp.path / "out_raw");
        auto world = btk::extract::load_scene(tmp.path / "out_raw", btk::core::Nmo("unused", false), true);
        REQUIRE(world.size() == 1);
        CHECK(world[0].visible);
        CHECK(world[0].has_group("Shadow"));
        CHECK(check_overlap(world[0]));
    }

    // 2. With shadow_split enabled, Helix becomes hidden physics and *_View* layers are shadow-safe and exact
    btk::core::write_text_atomic(tmp.path / "scene.json", make_scene(true));
    btk::route::BuildRouteOptions opts;
    opts.incremental = true;
    auto res1 = btk::route::build_route_file(tmp.path / "scene.json", tmp.path / "out", opts);
    REQUIRE(res1.object_count >= 3);

    auto world = btk::extract::load_scene(tmp.path / "out", btk::core::Nmo("unused", false), true);
    int view_count = 0;
    bool saw_hidden_helix = false;
    for (const auto& obj : world) {
        if (obj.name == "Helix") {
            saw_hidden_helix = true;
            CHECK_FALSE(obj.visible);
            CHECK(obj.has_group("Phys_Floors"));
            CHECK_FALSE(obj.has_group("Shadow"));
        } else if (obj.name.starts_with("Helix_View")) {
            ++view_count;
            CHECK(obj.visible);
            CHECK(obj.has_group("Shadow"));
            CHECK_FALSE(obj.has_group("Phys_Floors"));
            CHECK_FALSE(check_overlap(obj));
        }
    }
    CHECK(saw_hidden_helix);
    CHECK(view_count >= 2);

    auto doc = btk::core::JsonDoc::parse_file(tmp.path / "out/scene_checks.json");
    auto audit = btk::extract::inspect_surfaces(world, yyjson_obj_get(doc.root(), "surface_checks"));
    INFO(audit.to_json());
    REQUIRE(audit.status == "passed");
    CHECK(audit.layered_objects == 1);
    CHECK(audit.triangles_matched > 100);
    CHECK(audit.findings.empty());

    // 3. Incremental rebuild reuses Helix and all Helix_View* meshes
    auto res2 = btk::route::build_route_file(tmp.path / "scene.json", tmp.path / "out", opts);
    CHECK(res2.reused_meshes == static_cast<std::size_t>(view_count) + 1);
}

TEST_CASE("Bordered platforms emit watertight Floor_Top_Border rims around outlines, holes, and multi-port edges",
          "[scene][platform]") {
    TempDirGuard tmp("bordered_platform");

    // 1. Sculpted concave bowl with eccentric hole, smooth normals, and Floor_Top_Border rim + hole collar
    {
        build_tracks(tmp, {
            {"bowl", R"({"platform":{
                "outline":[[-12,-20],[12,-20],[20,-12],[20,12],[12,20],[-12,20],[-20,12],[-20,-12]],
                "height":0.0,
                "depth":5.0,
                "paving":"plain",
                "border":true,
                "smooth":true,
                "openings":[{"ellipse":[-2,1,4.5,4.5]}],
                "surface":{"step":2.0,"features":[{"bowl":{"center":[0,0],"radius":18,"depth":1.8}}]}
            }})"}});

        const auto tris = btk::core::read_obj(tmp.path / "out" / "bowl.obj");
        REQUIRE(tris.size() > 200);
        using Pt = std::array<int64_t, 3>;
        auto q = [](btk::core::Vec3d v) -> Pt {
            return {static_cast<int64_t>(std::llround(v.x * 1e4)),
                    static_cast<int64_t>(std::llround(v.y * 1e4)),
                    static_cast<int64_t>(std::llround(v.z * 1e4))};
        };
        std::map<std::pair<Pt, Pt>, int> directed;
        int plain_faces = 0, border_faces = 0, side_faces = 0;
        for (const auto& t : tris) {
            const auto& p = t.points;
            const auto n = v_cross(v_sub(p[1], p[0]), v_sub(p[2], p[0]));
            REQUIRE(v_len(n) > 1e-8);
            for (int i = 0; i < 3; ++i) ++directed[{q(p[i]), q(p[(i + 1) % 3])}];
            if (t.material == "Floor_Top_Boderless") { ++plain_faces; CHECK(n.y > 0.0); }
            else if (t.material == "Floor_Top_Border") { ++border_faces; CHECK(n.y > 0.0); }
            else if (t.material == "Floor_Side") {
                ++side_faces;
                // Vertical side walls must map Floor_Side.bmp with u=vertical depth [0..depth/5], v=horizontal arc.
                if (std::abs(n.y) < 1e-6 && t.uvs.has_value()) {
                    const double y_hi = std::max({p[0].y, p[1].y, p[2].y});
                    const double y_lo = std::min({p[0].y, p[1].y, p[2].y});
                    for (int i = 0; i < 3; ++i) {
                        if (std::abs(p[i].y - y_hi) < 1e-4) CHECK(std::abs((*t.uvs)[i].x) < 1e-4);
                        if (std::abs(p[i].y - y_lo) < 1e-4) CHECK(std::abs((*t.uvs)[i].x - 1.0) < 1e-4);
                    }
                }
            }
        }
        CHECK(plain_faces > 50);
        CHECK(border_faces > 40);
        CHECK(side_faces > 50);
        for (const auto& [edge, cnt] : directed) {
            REQUIRE(cnt == 1);
            REQUIRE(directed.contains({edge.second, edge.first}));
        }
    }

    // 2. Multi-port bordered platform with TWO ports on the same edge + one opposing port + inner hole
    {
        build_tracks(tmp, {
            {"in_road", R"({"sweep":{"kind":"floor","paving":"stone","width":5,"depth":5,"origin":[-22,0,0],"segments":[{"line":[10,0,0]}]}})"},
            {"out_a", R"({"sweep":{"kind":"floor","paving":"stone","width":5,"depth":5,"origin":[12,0,-6],"segments":[{"line":[10,0,0]}]}})"},
            {"out_b", R"({"sweep":{"kind":"floor","paving":"wood","width":5,"depth":5,"origin":[12,1,6],"segments":[{"line":[10,0,0]}]}})"},
            {"plaza", R"({"platform":{
                "outline":[[-12,-14],[12,-14],[12,14],[-12,14]],
                "height":0.0,
                "depth":5.0,
                "paving":"plain",
                "border":0.75,
                "openings":[{"ellipse":[0,0,2.5,2.5]}],
                "ports":[{"end":"in_road.obj"},{"start":"out_a.obj"},{"start":"out_b.obj"}],
                "surface":{"step":2.0}
            }})"}});
        const auto out = tmp.path / "out";
        auto doc = btk::core::JsonDoc::parse_file(out / "scene_checks.json");
        auto world = btk::extract::load_scene(out, btk::core::Nmo("unused", false), true);
        auto audit = btk::extract::inspect_surfaces(world, yyjson_obj_get(doc.root(), "surface_checks"));
        INFO(audit.to_json());
        REQUIRE(audit.status == "passed");
        CHECK(audit.open_shells.empty());
        CHECK(audit.joints >= 3);
    }

    // 3. Invalid border specs fail cleanly
    CHECK_THROWS_AS(build_tracks(tmp, {
        {"bad", R"({"platform":{"outline":[[-10,-10],[10,-10],[10,10],[-10,10]],"border":-0.5}})"}}),
        std::invalid_argument);
    CHECK_THROWS_AS(build_tracks(tmp, {
        {"bad2", R"({"platform":{"outline":[[-10,-10],[10,-10],[10,10],[-10,10]],"border":"yes"}})"}}),
        std::invalid_argument);
}
