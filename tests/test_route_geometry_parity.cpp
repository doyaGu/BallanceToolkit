#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "btk/core/json_util.hpp"
#include "btk/core/obj.hpp"
#include "btk/core/path.hpp"
#include "btk/kit/floors.hpp"
#include "btk/route/analysis.hpp"
#include "btk/route/falls.hpp"
#include "btk/route/layout.hpp"
#include "btk/route/shadow_split.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <limits>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

struct TempDirGuard {
    std::filesystem::path dir;
    explicit TempDirGuard(std::string_view name)
        : dir(std::filesystem::temp_directory_path() / name) {
        std::error_code ec;
        std::filesystem::remove_all(dir, ec);
        std::filesystem::create_directories(dir, ec);
    }
    ~TempDirGuard() {
        std::error_code ec;
        std::filesystem::remove_all(dir, ec);
    }
};

std::string wrap_single_sector(std::string_view pieces_json) {
    return std::string(R"({
        "schema_version": 1,
        "name": "SyntheticRoute",
        "start": {"x": 0, "y": 0, "z": 0, "heading": "+x"},
        "sectors": [ )") +
           std::string(pieces_json) + " ] }";
}

btk::core::Triangle make_tri(btk::core::Vec3d a, btk::core::Vec3d b, btk::core::Vec3d c) {
    btk::core::Triangle t;
    t.points = {a, b, c};
    return t;
}

} // namespace

TEST_CASE("freeform tilted_profile, mouth heights/UVs, hole normals, stops, bank+profile, fold & continuity",
          "[freeform]") {
    SECTION("tilted_profile and emit_platform_mouth use width*cross_slope and exact UVs") {
        // Cross slope = 0.2 across width = 10 -> half-width tilt offset = +/- 0.5 * 10 * 0.2 = +/- 1.0
        auto doc = btk::core::JsonDoc::parse(wrap_single_sector(R"([
            {"road": 10, "width": "wide"},
            {
                "floor_polygon": {
                    "outline": [[0, -10], [20, -10], [20, 10], [0, 10]],
                    "entry": {"edge": 3, "at": 0.5, "width": 10},
                    "exit": {"edge": 1, "at": 0.5, "width": 10},
                    "slope": [0.0, 0.2]
                }
            }
        ])"));
        const auto layout = btk::route::layout_route(doc.root());
        REQUIRE(layout.sectors.size() == 1);
        const auto tris = btk::core::read_obj_text(layout.sectors[0].extras_mesh.to_obj_text());
        REQUIRE(!tris.empty());

        REQUIRE(layout.points3d.size() >= 4);
        // points3d: [0]=start(0), [1]=funnel_end(12.39), [2]=road10_end(22.39), [3]=polygon_exit
        // Entry mouth c station sits at road10_end + 5.0 (x = 27.39); cross_slope=0.2, width=10 -> y = kFloorRise + 1.0 = 1.7
        const double mouth_c_x = layout.points3d[2].x + 5.0;
        double max_uv_abs_v = 0.0;
        bool saw_mouth_mid_height = false;
        for (const auto& t : tris) {
            for (std::size_t i = 0; i < 3; ++i) {
                const auto& p = t.points[i];
                if (t.uvs.has_value()) {
                    max_uv_abs_v = std::max(max_uv_abs_v, std::abs((*t.uvs)[i].y));
                }
                // right = +5 (u = +0.5) maps to world z = -5.0 when heading = +x; layout_route starts tr.h = -kFloorRise = -0.7, so y = -0.7 + kFloorRise + 0.5*10*0.2 = 1.0
                if (std::abs(p.x - mouth_c_x) < 0.05 && std::abs(p.z - (-5.0)) < 0.05 && p.y > 0.5) {
                    saw_mouth_mid_height = true;
                    // Should be 1.0 (-0.7 + kFloorRise + 0.5*10*0.2), NOT 5.0 (+width*0.5)
                    CHECK(std::abs(p.y - 1.0) < 0.2);
                }
            }
        }
        CHECK(saw_mouth_mid_height);
        // World distance / 5 gives reasonable UV coords bounded by platform length (~5..10, NOT 0..2 from double /5)
        CHECK(max_uv_abs_v >= 0.5);
    }

    SECTION("CW and CCW hole walls point inward into the hole interior") {
        auto check_hole = [](std::string_view hole_json) {
            std::string body = R"([
                {"road": 10},
                {
                    "floor_polygon": {
                        "outline": [[0, -15], [30, -15], [30, 15], [0, 15]],
                        "holes": [ )" +
                               std::string(hole_json) + R"( ],
                        "entry": {"edge": 3, "at": 0.5, "width": 5},
                        "exit": {"edge": 1, "at": 0.5, "width": 5}
                    }
                }
            ])";
            auto doc = btk::core::JsonDoc::parse(wrap_single_sector(body));
            const auto layout = btk::route::layout_route(doc.root());
            const auto tris = btk::core::read_obj_text(layout.sectors[0].extras_mesh.to_obj_text());
            REQUIRE(layout.points3d.size() >= 3);
            // Polygon origin sits kFunnelLength (5.0) past entry road end (points3d[2]); hole [11..19]x[-4..4] is centered at +15 in fwd.
            const double hole_cx = layout.points3d[2].x + 5.0 + 15.0;
            const double hole_cz = 0.0;

            int wall_tris = 0;
            for (const auto& t : tris) {
                const auto& a = t.points[0];
                const auto& b = t.points[1];
                const auto& c = t.points[2];
                const double ux = b.x - a.x, uy = b.y - a.y, uz = b.z - a.z;
                const double vx = c.x - a.x, vy = c.y - a.y, vz = c.z - a.z;
                const double nx = uy * vz - uz * vy;
                const double ny = uz * vx - ux * vz;
                const double nz = ux * vy - uy * vx;
                const double nlen = std::sqrt(nx * nx + ny * ny + nz * nz);
                if (nlen < 1e-8 || std::abs(ny / nlen) > 0.1) continue;
                const double cx = (a.x + b.x + c.x) / 3.0;
                const double cz = (a.z + b.z + c.z) / 3.0;
                if (cx > hole_cx - 4.1 && cx < hole_cx + 4.1 && cz > -4.1 && cz < 4.1) {
                    ++wall_tris;
                    const double to_hole_x = hole_cx - cx;
                    const double to_hole_z = hole_cz - cz;
                    CHECK((nx * to_hole_x + nz * to_hole_z) > 0.0);
                }
            }
            CHECK(wall_tris >= 8);
        };

        // CCW vs CW windings of same hole
        check_hole("[[11, -4], [19, -4], [19, 4], [11, 4]]");
        check_hole("[[11, -4], [11, 4], [19, 4], [19, -4]]");
    }

    SECTION("parse_stops validates [fraction, frames] and records pause + precision beam waypoints") {
        auto doc = btk::core::JsonDoc::parse(wrap_single_sector(R"([
            {"road": 10},
            {"rail": 10},
            {
                "beam_path": {
                    "segments": [{"line": [20, 0, 0]}],
                    "stops": [[0.25, 12], [0.75, 40]]
                }
            },
            {"rail": 10}
        ])"));
        const auto layout = btk::route::layout_route(doc.root());
        int hold12 = 0, hold40 = 0, precision_hints = 0;
        for (const auto& pe : layout.point_entries) {
            if (pe.hold_frames == 12) {
                ++hold12;
                CHECK(!pe.lift_y.has_value());
            }
            if (pe.hold_frames == 40) {
                ++hold40;
                CHECK(!pe.lift_y.has_value());
            }
            if (pe.hint == "precision") {
                ++precision_hints;
            }
        }
        CHECK(hold12 == 1);
        CHECK(hold40 == 1);
        CHECK(precision_hints >= 2);

        auto check_bad_stops = [](std::string_view stops_json) {
            auto bad = btk::core::JsonDoc::parse(wrap_single_sector(
                std::string(R"([{"road": 10}, {"floor_path": {"segments": [{"line": [20, 0, 0]}], "stops": )") +
                std::string(stops_json) + R"(}}])"));
            CHECK_THROWS_AS(btk::route::layout_route(bad.root()), std::invalid_argument);
        };
        check_bad_stops("[[0.0, 10]]");         // fraction <= 0
        check_bad_stops("[[1.1, 10]]");         // fraction > 1
        check_bad_stops("[[0.5, 0]]");          // frames < 1
        check_bad_stops("[[0.5, 10001]]");      // frames > 10000
        check_bad_stops("[[0.5, 10.5]]");       // non-integer frames
        check_bad_stops("[[0.5, 10], [0.5, 20]]"); // duplicate fraction
        check_bad_stops("[0.5]");               // not [fraction, frames] pairs
    }

    SECTION("place_freeform_elements applies bank roll and cross-section profile height") {
        // Banked V-section road with element at aside = 2.0 (right of centerline):
        // flat at center, v-section profile gives upward height near edge, and positive bank lifts right side.
        auto doc_bank = btk::core::JsonDoc::parse(wrap_single_sector(R"([
            {"road": 10},
            {
                "floor_path": {
                    "segments": [{"line": [20, 0, 0]}],
                    "width": 5.0,
                    "section": "v",
                    "bank": 20.0
                },
                "elements": [
                    {"kind": "P_Ball_Paper", "at": [10.0, 2.0]}
                ]
            }
        ])"));
        auto doc_flat = btk::core::JsonDoc::parse(wrap_single_sector(R"([
            {"road": 10},
            {
                "floor_path": {
                    "segments": [{"line": [20, 0, 0]}],
                    "width": 5.0,
                    "section": "flat",
                    "bank": 0.0
                },
                "elements": [
                    {"kind": "P_Ball_Paper", "at": [10.0, 2.0]}
                ]
            }
        ])"));
        const auto l_bank = btk::route::layout_route(doc_bank.root());
        const auto l_flat = btk::route::layout_route(doc_flat.root());
        REQUIRE(l_bank.elements.size() == 1);
        REQUIRE(l_flat.elements.size() == 1);
        // Bank raises right side (+v * sin(bank)) + v-section profile raises outer edge (+y)
        CHECK(l_bank.elements[0].position.y > l_flat.elements[0].position.y + 0.5);
    }

    SECTION("bend self-fold and port continuity mismatch throw std::invalid_argument") {
        auto tight_rail = btk::core::JsonDoc::parse(wrap_single_sector(R"([
            {"road": 10},
            {"rail_path": {"segments": [{"arc": {"radius": 1.5, "angle": 90}}]}}
        ])"));
        CHECK_THROWS_AS(btk::route::layout_route(tight_rail.root()), std::invalid_argument);

        auto tight_floor = btk::core::JsonDoc::parse(wrap_single_sector(R"([
            {"road": 10, "width": "wide"},
            {"floor_path": {"segments": [{"arc": {"radius": 3.0, "angle": 90}}], "width": 10.0}}
        ])"));
        CHECK_THROWS_AS(btk::route::layout_route(tight_floor.root()), std::invalid_argument);

        // Incoming track width is narrow (5), but floor_polygon entry claims width 10 -> mismatch!
        auto port_mismatch = btk::core::JsonDoc::parse(wrap_single_sector(R"([
            {"road": 10, "width": "narrow"},
            {
                "floor_polygon": {
                    "outline": [[0, -10], [20, -10], [20, 10], [0, 10]],
                    "entry": {"edge": 3, "at": 0.5, "width": 10},
                    "exit": {"edge": 1, "at": 0.5, "width": 10}
                }
            }
        ])"));
        CHECK_THROWS_AS(btk::route::layout_route(port_mismatch.root()), std::invalid_argument);
    }
}

TEST_CASE("analysis mirror, branches, resource validation, layered shadows, elevators, and surface_cells",
          "[analysis]") {
    SECTION("mirror_piece_mut + expand_piece_list preserves mirrored branches and param substitution") {
        auto doc = btk::core::JsonDoc::parse(R"({
            "schema_version": 1,
            "name": "MirrorExpandTest",
            "start": {"x": 0, "y": 0, "z": 0, "heading": "+x"},
            "definitions": {
                "banked_fork": [
                    {"floor_path": {"segments": [{"wave": {"length": 40, "amplitude": 6, "cycles": 2}}]}},
                    {"floor_path": {"segments": [{"weave": {"length": 60, "width": 20, "hand": 1}}]}},
                    {"floor_path": {"segments": [{"eased_turn": {"length": 40, "angle": 90}}]}},
                    {
                        "floor_path": {
                            "segments": [{"line": [20, 0, 0]}],
                            "bank": [[0.0, 0.2], [1.0, 0.4]]
                        }
                    },
                    {
                        "area": [15, 15],
                        "branches": [
                            {"side": "${br_side}", "pieces": [{"road": 10}]}
                        ]
                    }
                ]
            },
            "sectors": [
                [
                    {"use": "banked_fork", "mirror": true, "with": {"br_side": "left"}}
                ]
            ]
        })");
        const std::string expanded = btk::route::expand_route_templates(doc.root());
        auto edoc = btk::core::JsonDoc::parse(expanded);
        yyjson_val* sectors = yyjson_obj_get(edoc.root(), "sectors");
        REQUIRE(yyjson_arr_size(sectors) == 1);
        yyjson_val* sec0 = yyjson_arr_get(sectors, 0);
        REQUIRE(yyjson_arr_size(sec0) == 5);

        yyjson_val* p0_seg0 = yyjson_arr_get(yyjson_obj_get(yyjson_obj_get(yyjson_arr_get(sec0, 0), "floor_path"), "segments"), 0);
        CHECK(std::abs(btk::core::json_num(yyjson_obj_get(p0_seg0, "wave"), "amplitude").value_or(0.0) - (-6.0)) < 1e-6);

        yyjson_val* p1_seg0 = yyjson_arr_get(yyjson_obj_get(yyjson_obj_get(yyjson_arr_get(sec0, 1), "floor_path"), "segments"), 0);
        CHECK(btk::core::json_int(yyjson_obj_get(p1_seg0, "weave"), "hand") == -1);

        yyjson_val* p2_seg0 = yyjson_arr_get(yyjson_obj_get(yyjson_obj_get(yyjson_arr_get(sec0, 2), "floor_path"), "segments"), 0);
        CHECK(std::abs(btk::core::json_num(yyjson_obj_get(p2_seg0, "eased_turn"), "angle").value_or(0.0) - (-90.0)) < 1e-6);

        yyjson_val* p3 = yyjson_arr_get(sec0, 3);
        yyjson_val* bank_arr = yyjson_obj_get(yyjson_obj_get(p3, "floor_path"), "bank");
        REQUIRE(yyjson_is_arr(bank_arr));
        CHECK(std::abs(yyjson_get_num(yyjson_arr_get(yyjson_arr_get(bank_arr, 0), 1)) - (-0.2)) < 1e-6);
        CHECK(std::abs(yyjson_get_num(yyjson_arr_get(yyjson_arr_get(bank_arr, 1), 1)) - (-0.4)) < 1e-6);

        yyjson_val* p4 = yyjson_arr_get(sec0, 4);
        yyjson_val* branches = yyjson_obj_get(p4, "branches");
        REQUIRE(yyjson_is_arr(branches));
        REQUIRE(yyjson_arr_size(branches) == 1);
        // "${br_side}" substituted to "left", then mirror_piece_mut flipped "left" -> "right"!
        CHECK(btk::core::json_str(yyjson_arr_get(branches, 0), "side") == "right");
    }

    SECTION("mirror_piece_mut mirrors floor_polygon and room fields") {
        auto doc = btk::core::JsonDoc::parse(R"({
            "schema_version": 1,
            "name": "MirrorPolyRoomTest",
            "start": {"x": 0, "y": 0, "z": 0, "heading": "+x"},
            "definitions": {
                "fp_and_room": [
                    {
                        "floor_polygon": {
                            "outline": [[0, -10], [20, -10], [20, 10], [0, 10]],
                            "slope": [0.1, 0.25],
                            "holes": [[[5, 1], [10, 1], [10, 4], [5, 4]]]
                        }
                    },
                    {
                        "room": {
                            "exit_dir": "left",
                            "tiles": [{"gx": 1, "gz": 2, "open_sides": ["left"], "stopper_sides": ["right"]}],
                            "links": [{"dir": "left"}],
                            "stoppers": [{"side": "left"}]
                        }
                    }
                ]
            },
            "sectors": [[{"use": "fp_and_room", "mirror": true}]]
        })");
        const std::string expanded = btk::route::expand_route_templates(doc.root());
        auto edoc = btk::core::JsonDoc::parse(expanded);
        yyjson_val* sec0 = yyjson_arr_get(yyjson_obj_get(edoc.root(), "sectors"), 0);

        yyjson_val* fp = yyjson_obj_get(yyjson_arr_get(sec0, 0), "floor_polygon");
        yyjson_val* sl = yyjson_obj_get(fp, "slope");
        CHECK(std::abs(yyjson_get_num(yyjson_arr_get(sl, 0)) - 0.1) < 1e-6);
        CHECK(std::abs(yyjson_get_num(yyjson_arr_get(sl, 1)) - (-0.25)) < 1e-6);
        yyjson_val* h0p0 = yyjson_arr_get(yyjson_arr_get(yyjson_arr_get(yyjson_obj_get(fp, "holes"), 0), 0), 1);
        CHECK(std::abs(yyjson_get_num(h0p0) - (-1.0)) < 1e-6);

        yyjson_val* rm = yyjson_obj_get(yyjson_arr_get(sec0, 1), "room");
        CHECK(btk::core::json_str(rm, "exit_dir") == "right");
        yyjson_val* tile0 = yyjson_arr_get(yyjson_obj_get(rm, "tiles"), 0);
        CHECK(btk::core::json_int(tile0, "gz") == -2);
        CHECK(std::string(yyjson_get_str(yyjson_arr_get(yyjson_obj_get(tile0, "open_sides"), 0))) == "right");
        CHECK(std::string(yyjson_get_str(yyjson_arr_get(yyjson_obj_get(tile0, "stopper_sides"), 0))) == "left");
        CHECK(btk::core::json_str(yyjson_arr_get(yyjson_obj_get(rm, "links"), 0), "dir") == "right");
        CHECK(btk::core::json_str(yyjson_arr_get(yyjson_obj_get(rm, "stoppers"), 0), "side") == "right");
    }

    SECTION("expand_resource_piece_mut validates parameters, count_range, and nested branches") {
        auto bad_param = btk::core::JsonDoc::parse(R"({
            "sectors": [[{"resource": "Spiral", "nonexistent_param": 1}]]
        })");
        CHECK_THROWS_WITH(
            btk::route::expand_route_templates(bad_param.root()),
            Catch::Matchers::ContainsSubstring("unexpected parameter 'nonexistent_param'"));

        auto bad_range = btk::core::JsonDoc::parse(R"({
            "sectors": [[{"resource": "TiltingSlab", "count": 999}]]
        })");
        CHECK_THROWS_WITH(
            btk::route::expand_route_templates(bad_range.root()),
            Catch::Matchers::ContainsSubstring("count must be an integer within 2..8"));

        auto bad_count_type = btk::core::JsonDoc::parse(R"({
            "sectors": [[{"resource": "TiltingSlab", "count": 2.5}]]
        })");
        CHECK_THROWS_WITH(
            btk::route::expand_route_templates(bad_count_type.root()),
            Catch::Matchers::ContainsSubstring("count must be an integer"));

        auto nested = btk::core::JsonDoc::parse(R"({
            "sectors": [[
                {
                    "area": [15, 15],
                    "branches": [
                        {"side": "left", "pieces": [{"resource": "Spiral"}]}
                    ]
                }
            ]]
        })");
        const std::string exp = btk::route::expand_route_templates(nested.root());
        auto edoc = btk::core::JsonDoc::parse(exp);
        yyjson_val* br_pieces = yyjson_obj_get(
            yyjson_arr_get(yyjson_obj_get(yyjson_arr_get(yyjson_arr_get(yyjson_obj_get(edoc.root(), "sectors"), 0), 0), "branches"), 0),
            "pieces");
        REQUIRE(yyjson_is_arr(br_pieces));
        CHECK(yyjson_obj_get(yyjson_arr_get(br_pieces, 0), "spiral") != nullptr);
    }

    SECTION("import_props_and_gltf layered shadows keep non-upward faces visible in non-Shadow views") {
        TempDirGuard tmp("btk_test_props");
        auto doc = btk::core::JsonDoc::parse(R"({
            "schema_version": 1,
            "name": "LayeredPropTest",
            "props": [
                {
                    "name": "SteppedDeck",
                    "position": [10, 0, 20],
                    "collision": "floor",
                    "shadow": "layered",
                    "parts": [
                        {"box": {"material": "Floor_Top_Flat", "center": [5, 1, 5], "half": [5, 1, 5]}},
                        {"box": {"material": "Floor_Top_Flat", "center": [5, 4, 5], "half": [3, 2, 3]}}
                    ]
                }
            ]
        })");
        const auto res = btk::route::import_props_and_gltf(doc.root(), tmp.dir, tmp.dir);
        // Intact hidden collision object + Shadow views + non-upward visible view
        REQUIRE(res.objects.size() >= 4);
        CHECK(res.objects[0].name == "SteppedDeck");
        CHECK(res.objects[0].visible == false);
        CHECK(!res.support_layers.empty());
        CHECK(!res.shadow_receiver_boxes.empty());

        int shadow_views = 0;
        int non_shadow_views = 0;
        std::size_t non_shadow_faces = 0;
        for (std::size_t i = 1; i < res.objects.size(); ++i) {
            const auto& obj = res.objects[i];
            CHECK(obj.visible == true);
            const auto tris = btk::core::read_obj(tmp.dir / obj.mesh_file);
            if (!obj.groups.empty() && obj.groups[0] == "Shadow") {
                ++shadow_views;
                CHECK(!tris.empty());
            } else {
                ++non_shadow_views;
                non_shadow_faces += tris.size();
            }
        }
        CHECK(shadow_views >= 2);     // Two distinct Y levels (y=2 and y=6) -> >=2 bands
        CHECK(non_shadow_views == 1); // Side walls + bottoms preserved!
        CHECK(non_shadow_faces >= 16);

        // Check railing vs stopper collision group resolution (Phys_FloorRails + Sound_HitID_03 vs Phys_FloorStopper)
        auto grp_doc = btk::core::JsonDoc::parse(R"({
            "schema_version": 1,
            "name": "PropGroupTest",
            "props": [
                {
                    "name": "GuardRailing",
                    "collision": "railing",
                    "parts": [{"box": {"material": "Floor_Top_Flat", "center": [0, 1, 0], "half": [2, 1, 0.2]}}]
                },
                {
                    "name": "GateStopper",
                    "collision": "stopper",
                    "parts": [{"box": {"material": "Floor_Top_Flat", "center": [5, 1, 0], "half": [0.2, 1, 2]}}]
                }
            ]
        })");
        const auto gres = btk::route::import_props_and_gltf(grp_doc.root(), tmp.dir, tmp.dir);
        REQUIRE(gres.objects.size() == 2);
        CHECK(gres.objects[0].groups == std::vector<std::string>{"Phys_FloorRails", "Sound_HitID_03"});
        CHECK(gres.objects[1].groups == std::vector<std::string>{"Phys_FloorStopper"});
    }

    SECTION("compile_scripts_and_elevators populates ElevatorPlacement and dynamic platform with empty groups") {
        TempDirGuard tmp("btk_test_elev");
        auto doc = btk::core::JsonDoc::parse(R"({
            "schema_version": 1,
            "name": "ElevTest",
            "elevators": [
                {
                    "id": "elev_alpha",
                    "platform_name": "ElevPlatA",
                    "position": [30, 0, -10],
                    "size": [6, 1.2, 6],
                    "rise": 15.0,
                    "yaw": 90.0,
                    "sector": 1,
                    "guide_walls": ["left", "right"]
                }
            ]
        })");
        const auto res = btk::route::compile_scripts_and_elevators(doc.root(), tmp.dir);
        CHECK(res.has_scripts);
        REQUIRE(res.elevators.size() == 1);
        const auto& ep = res.elevators[0];
        CHECK(ep.id == "elev_alpha");
        CHECK(ep.platform_name == "ElevPlatA");
        CHECK(!ep.anchor.empty());
        CHECK(!ep.axis_start.empty());
        CHECK(!ep.axis_end.empty());
        CHECK(std::abs(ep.top_surface_bottom_y - 0.0) < 1e-6);
        CHECK(std::abs(ep.top_surface_top_y - 15.0) < 1e-6);
        CHECK(ep.groups.empty());
        CHECK(std::filesystem::is_regular_file(tmp.dir / ep.mesh_file));
        CHECK(!res.vertical_corridors.empty());

        // Platform object in generated_objects should have empty groups (layout builds Phys_Elevator_*)
        bool found_plat = false;
        bool found_guide = false;
        for (const auto& obj : res.generated_objects) {
            if (obj.name == "ElevPlatA") {
                found_plat = true;
                CHECK(obj.groups.empty());
            } else if (obj.name.find("_Guide_") != std::string::npos) {
                found_guide = true;
                CHECK(!obj.groups.empty());
            }
        }
        CHECK(found_plat);
        CHECK(found_guide);
    }

    SECTION("parse_fall_policy defaults and surface_cells in compute_layered_fall_boxes") {
        auto no_dz = btk::core::JsonDoc::parse(R"({"name": "DefaultPolicy"})");
        const auto p_none = btk::route::parse_fall_policy(no_dz.root(), false, std::nullopt);
        CHECK(!p_none.enabled);
        CHECK(std::abs(p_none.tile - 100.0) < 1e-6);
        CHECK(std::abs(p_none.clearance - 25.0) < 1e-6);
        CHECK(std::abs(p_none.depth - 35.0) < 1e-6);
        CHECK(std::abs(p_none.quantum - 30.0) < 1e-6);
        CHECK(std::abs(p_none.margin - 60.0) < 1e-6);

        const auto p_vert = btk::route::parse_fall_policy(no_dz.root(), true, std::nullopt);
        CHECK(p_vert.enabled);
        CHECK(std::abs(p_vert.tile - 100.0) < 1e-6);
        CHECK(std::abs(p_vert.clearance - 25.0) < 1e-6);
        CHECK(std::abs(p_vert.depth - 35.0) < 1e-6);
        CHECK(std::abs(p_vert.quantum - 30.0) < 1e-6);
        CHECK(std::abs(p_vert.margin - 60.0) < 1e-6);

        auto explicit_dz = btk::core::JsonDoc::parse(R"({"name": "ExplicitPolicy", "death_zones": {"enabled": false}})");
        const auto p_exp = btk::route::parse_fall_policy(explicit_dz.root(), false, std::nullopt);
        CHECK(std::abs(p_exp.tile - 25.0) < 1e-6);
        CHECK(std::abs(p_exp.clearance - 18.0) < 1e-6);
        CHECK(std::abs(p_exp.depth - 35.0) < 1e-6);
        CHECK(std::abs(p_exp.quantum - 5.0) < 1e-6);
        CHECK(std::abs(p_exp.margin - 60.0) < 1e-6);

        // Long sparse quad (0..100 in X, 0..5 in Z) at y=0 should merge into <=2 cubes, not explode!
        btk::route::SupportLayerInput layer;
        layer.owner = "LongBridge";
        layer.sector = 1;
        layer.triangles = {
            make_tri({0, 0, 0}, {100, 0, 0}, {100, 0, 5}),
            make_tri({0, 0, 0}, {100, 0, 5}, {0, 0, 5}),
        };
        auto policy = p_none;
        policy.enabled = true;
        const auto lfr = btk::route::compute_layered_fall_boxes({layer}, {}, policy);
        CHECK(lfr.layered);
        CHECK(lfr.under_box_count == 2);
        REQUIRE(lfr.boxes.size() >= 2);
        // Full 0..100 span covered in merged tile box + outer margin=60 box
        CHECK(lfr.boxes[0][0] <= 0.0);
        CHECK(lfr.boxes[0][1] >= 100.0);
        CHECK(lfr.boxes.back()[0] <= -60.0 + 1e-6);
        CHECK(lfr.boxes.back()[1] >= 160.0 - 1e-6);
    }
}

TEST_CASE("falls surface_cells, balloon keepout subtraction, and support_layers collection",
          "[falls]") {
    SECTION("surface_cells rasterizes footprints and ignores decorative towers") {
        btk::route::FallSurfaceObject deck;
        deck.name = "MainDeck";
        deck.groups = {"Phys_Floors"};
        deck.triangles = {
            make_tri({0, 0, 0}, {60, 0, 0}, {60, 0, 5}),
            make_tri({0, 0, 0}, {60, 0, 5}, {0, 0, 5}),
        };
        btk::route::FallSurfaceObject tower;
        tower.name = "Tower_01";
        tower.groups = {"Phys_Floors"};
        tower.triangles = {
            make_tri({500, -100, 500}, {510, -100, 500}, {510, 50, 510}),
        };
        const auto cells = btk::route::surface_cells({deck, tower}, 20.0);
        REQUIRE(!cells.empty());
        // Should cover intermediate X=20..40 cells too, NOT just vertices x=0 and x=60, and NOT include tower at x=500
        bool has_mid = false;
        for (const auto& c : cells) {
            CHECK(c.x < 100.0);
            if (c.x > 15.0 && c.x < 45.0) has_mid = true;
        }
        CHECK(has_mid);
    }

    SECTION("ball_keepout_boxes subtracts ONLY balloon keepout boxes from fall boxes") {
        const std::vector<btk::core::Triangle> tris = {
            make_tri({0, 0, -5}, {120, 0, -5}, {120, 0, 5}),
            make_tri({0, 0, -5}, {120, 0, 5}, {0, 0, 5}),
        };
        const auto base_boxes = btk::route::compute_fall_boxes_from_triangles(tris);
        REQUIRE(base_boxes.size() == 2);

        const auto keepouts = btk::route::ball_keepout_boxes({120.0, 0.0, 0.0}, {1.0, 0.0});
        REQUIRE(!keepouts.empty());
        const auto trimmed = btk::route::subtract_boxes(base_boxes, keepouts);
        REQUIRE(!trimmed.empty());

        // Upstream box volume under x=0 still intersects some trimmed box,
        // whereas inside the balloon keepout box no trimmed box overlaps!
        const auto& k0 = keepouts[0];
        for (const auto& b : trimmed) {
            const bool overlap_x = b[0] < k0[1] - 1e-6 && b[1] > k0[0] + 1e-6;
            const bool overlap_y = b[2] < k0[3] - 1e-6 && b[3] > k0[2] + 1e-6;
            const bool overlap_z = b[4] < k0[5] - 1e-6 && b[5] > k0[4] + 1e-6;
            CHECK(!(overlap_x && overlap_y && overlap_z));
        }
    }

    SECTION("collect_support_layers collects sector floors, rails, pads, props, and elevators") {
        TempDirGuard tmp("btk_test_support");
        auto doc = btk::core::JsonDoc::parse(wrap_single_sector(R"([
            {"road": 20},
            {"rail": 20},
            {"road": 10}
        ])"));
        auto layout = btk::route::layout_route(doc.root());

        // Write synthetic start_pad.obj, Prop_Custom.obj, Elevator_LiftA.obj
        btk::route::write_box_obj(tmp.dir / "start_pad.obj", {-2, 2, -1, 0, -2, 2});
        btk::route::write_box_obj(tmp.dir / "Prop_Custom.obj", {40, 50, 0, 1, -5, 5});
        btk::route::write_box_obj(tmp.dir / "Elevator_LiftA.obj", {-3, 3, -0.5, 0.5, -3, 3});

        btk::route::ElevatorPlacement ep;
        ep.id = "lift_a";
        ep.platform_name = "LiftA";
        ep.rest_position = {70.0, 2.0, 0.0};
        ep.mesh_file = "Elevator_LiftA.obj";
        ep.sector = 1;
        layout.elevators.push_back(ep);

        btk::route::GeneratedPropObject prop_obj;
        prop_obj.name = "PropCustom";
        prop_obj.mesh_file = "Prop_Custom.obj";
        prop_obj.groups = {"Phys_Floors"};

        const auto layers = btk::route::collect_support_layers(layout, tmp.dir, std::nullopt, {prop_obj});
        std::set<std::string> owners;
        bool saw_rail = false;
        for (const auto& l : layers) {
            owners.insert(l.owner);
            if (l.is_rail) saw_rail = true;
            CHECK(!l.triangles.empty());
        }
        CHECK(owners.contains("Sector1_Floors"));
        CHECK(owners.contains("Sector1_Rails"));
        CHECK(saw_rail);
        CHECK(owners.contains("Floor_Start"));
        CHECK(owners.contains("PropCustom"));
        CHECK(owners.contains("LiftA"));
    }
}

TEST_CASE("shadow_split rules, hazard detection, sloped/oversized splitting, and receiver collection",
          "[shadow_split]") {
    const auto& rules = btk::route::shadow_rules();
    CHECK(std::abs(rules.pad - 2.5) < 1e-6);
    CHECK(std::abs(rules.height_band - 8.0) < 1e-6);
    CHECK(std::abs(rules.vertical_gap - 2.5) < 1e-6);

    // Tall slab overlapping horizontally with nearby receiver is hazardous
    const btk::route::Box6 slab_a{0, 10, 0, 1, 0, 10};
    const btk::route::Box6 tall_b{8, 18, 0, 10, 0, 10};
    CHECK(btk::route::aabb_shadow_hazard(slab_a, tall_b));

    // Disjoint horizontally beyond pad -> safe
    const btk::route::Box6 far_c{20, 30, 0, 10, 0, 10};
    CHECK(!btk::route::aabb_shadow_hazard(slab_a, far_c));

    // Large sloped triangle (0..30 in X, 0..16 in Y) next to an external receiver at y=4..6:
    // split_shadow_triangles must subdivide oversized & sloped triangles and keep chunks shadow-safe.
    const std::vector<btk::core::Triangle> sloped = {
        make_tri({0, 0, 0}, {30, 16, 0}, {30, 16, 10}),
        make_tri({0, 0, 0}, {30, 16, 10}, {0, 0, 10}),
    };
    const std::vector<btk::route::Box6> ext = {{10, 15, 4, 6, 0, 10}};
    const auto meshes = btk::route::split_shadow_triangles(sloped, ext);
    CHECK(meshes.size() >= 2);
    for (const auto& mb : meshes) {
        const auto mtris = btk::core::read_obj_text(mb.to_obj_text());
        REQUIRE(!mtris.empty());
        CHECK(!btk::route::triangles_have_vertical_overlap(mtris, rules.vertical_gap));
        // No individual triangle edge should wildly exceed cell_size where subdivided near hazard
        double min_x = std::numeric_limits<double>::infinity(), max_x = -min_x;
        double min_y = min_x, max_y = -min_x;
        double min_z = min_x, max_z = -min_x;
        for (const auto& t : mtris) {
            for (const auto& p : t.points) {
                min_x = std::min(min_x, p.x); max_x = std::max(max_x, p.x);
                min_y = std::min(min_y, p.y); max_y = std::max(max_y, p.y);
                min_z = std::min(min_z, p.z); max_z = std::max(max_z, p.z);
            }
        }
        CHECK((max_y - min_y) <= rules.height_band + 0.25);
        (void)min_x; (void)max_x; (void)min_z; (void)max_z;
    }

    TempDirGuard tmp("btk_test_recv");
    auto rdoc = btk::core::JsonDoc::parse(wrap_single_sector(R"([{"road": 20}])"));
    const auto layout = btk::route::layout_route(rdoc.root());
    btk::route::write_box_obj(tmp.dir / "start_pad.obj", {-2, 2, -1, 0, -2, 2});
    const auto rset = btk::route::collect_level_shadow_receivers(
        layout, tmp.dir, std::nullopt, {{100, 110, 0, 1, 0, 10}});
    CHECK(rset.all_receivers.size() >= 3); // sector grid + start_pad + extra box
}

TEST_CASE("pieces (lay_log, lay_spiral) and vertical parity", "[pieces][vertical]") {
    SECTION("lay_log records end-25.0 and climb hold_frames=30 + lift_y waypoints with visit/unvisited branch isolation") {
        // 1. visit=true preserves climb lift_y, hold_frames=30, and log end-25.0 waypoints
        auto doc_visit = btk::core::JsonDoc::parse(wrap_single_sector(R"([
            {"road": 10},
            {
                "area": [15, 15],
                "branches": [
                    {
                        "side": "left",
                        "visit": true,
                        "pieces": [
                            {"rail": 10},
                            {"fall": 10},
                            {"log": 50, "turn": "straight", "drop": 2.0, "climb": true}
                        ]
                    }
                ]
            },
            {"road": 10}
        ])"));
        const auto lay_visit = btk::route::layout_route(doc_visit.root());
        REQUIRE(lay_visit.points3d.size() >= 7);
        int lift_pts = 0, hold30_pts = 0;
        for (const auto& pe : lay_visit.point_entries) {
            if (pe.lift_y.has_value()) ++lift_pts;
            if (pe.hold_frames == 30) ++hold30_pts;
        }
        CHECK(lift_pts >= 3);
        CHECK(hold30_pts >= 1);
        // Branch runs along left_of(+x) = +z starting at z = +7.5 (half across of [15, 15] area):
        // rail +10 (17.5) -> fall -5 (12.5) -> log start (12.5 + 5 - 25 = -7.5) -> +50 + 333.3 (375.8) -> recorded at end - 25.0 = 350.8!
        const double expected_z = 7.5 + 10.0 - 5.0 + (-20.0 + 50.0 + 333.3 - 25.0);
        bool saw_log_end_minus_25 = false;
        bool saw_raw_end = false;
        for (const auto& pt : lay_visit.points3d) {
            if (std::abs(pt.z - expected_z) < 0.2) saw_log_end_minus_25 = true;
            if (std::abs(pt.z - (expected_z + 25.0)) < 0.2) saw_raw_end = true;
        }
        CHECK(saw_log_end_minus_25);
        CHECK(!saw_raw_end);

        // 2. !visit && !take isolates and excludes branch points from route_points/point_entries
        auto doc_unvisited = btk::core::JsonDoc::parse(wrap_single_sector(R"([
            {"road": 10},
            {
                "area": [15, 15],
                "branches": [
                    {
                        "side": "left",
                        "pieces": [
                            {"rail": 10},
                            {"fall": 10},
                            {"log": 50, "turn": "straight", "drop": 2.0, "climb": true}
                        ]
                    }
                ]
            },
            {"road": 10}
        ])"));
        const auto lay_iso = btk::route::layout_route(doc_unvisited.root());
        int iso_lift = 0, iso_hold30 = 0;
        for (const auto& pe : lay_iso.point_entries) {
            if (pe.lift_y.has_value()) ++iso_lift;
            if (pe.hold_frames == 30) ++iso_hold30;
        }
        CHECK(iso_lift == 0);
        CHECK(iso_hold30 == 0);
        bool iso_saw_log = false;
        for (const auto& pt : lay_iso.points3d) {
            if (std::abs(pt.z - expected_z) < 0.5) iso_saw_log = true;
        }
        CHECK(!iso_saw_log);
    }

    SECTION("lay_spiral requires FloorKind::Wide and records SPIRAL_PATH waypoints") {
        auto bad = btk::core::JsonDoc::parse(wrap_single_sector(R"([
            {"road": 10, "width": "narrow"},
            {"spiral": true}
        ])"));
        CHECK_THROWS_AS(btk::route::layout_route(bad.root()), std::invalid_argument);

        auto area_wide = btk::core::JsonDoc::parse(wrap_single_sector(R"([
            {"area": [10, 10]},
            {"spiral": true}
        ])"));
        CHECK_THROWS_AS(btk::route::layout_route(area_wide.root()), std::invalid_argument);

        auto ok = btk::core::JsonDoc::parse(wrap_single_sector(R"([
            {"road": 10, "width": "wide"},
            {"spiral": true}
        ])"));
        const auto layout = btk::route::layout_route(ok.root());
        // start + road + 6 SPIRAL_PATH + spiral_out = 9 points
        CHECK(layout.points3d.size() >= 8);
    }

    SECTION("vertical fan_shaft clearance, switchback, drop_shaft, and vertical_corridors") {
        auto bad_fan = btk::core::JsonDoc::parse(wrap_single_sector(R"([
            {"road": 10},
            {
                "fan_shaft": {"area": [15, 15], "rise": 8.0},
                "exit": "straight",
                "branches": [
                    {"side": "straight", "rise": 12.0, "pieces": [{"road": 10}]}
                ]
            }
        ])"));
        // |12 - 8| = 4 < 9.5u same-side vertical clearance
        CHECK_THROWS_AS(btk::route::layout_route(bad_fan.root()), std::invalid_argument);

        auto ok_vert = btk::core::JsonDoc::parse(wrap_single_sector(R"([
            {"road": 10},
            {
                "fan_shaft": {"area": [15, 15], "rise": 8.0},
                "exit": "straight",
                "branches": [
                    {"side": "left", "rise": 10.0, "pieces": [{"road": 10}]}
                ]
            },
            {"road": 10},
            {"switchback": {"legs": 3, "leg_length": 20, "leg_rise": 6.0, "turn": "right", "gap": 5}},
            {"drop_shaft": {"drop": 12.0, "lip": 5.0, "gap": 5.0, "landing": [15, 15]}}
        ])"));
        const auto layout = btk::route::layout_route(ok_vert.root());
        CHECK(layout.has_vertical_pieces);
        CHECK(layout.vertical_corridors.size() >= 3);
    }
}

TEST_CASE("Route templates reflect spline waypoints without reflecting the longitudinal grade", "[p4]") {
    auto doc = btk::core::JsonDoc::parse(R"({
        "schema_version":1,"name":"MirrorSpline","start":{"x":0,"z":0,"heading":"+x"},
        "definitions":{"rise":[{"floor_path":{
            "segments":[{"spline":[[12,3,0],[26,0,0],[36,0,0]]}],
            "elevation":[[0,0,0],[0.5,3,0],[1,0,0]]}}]},
        "sectors":[[{"use":"rise","mirror":true}]]
    })");
    auto expanded = btk::core::JsonDoc::parse(btk::route::expand_route_templates(doc.root()));
    const auto layout = btk::route::layout_route(expanded.root());
    auto tris = btk::core::read_obj_text(layout.sectors.at(0).extras_mesh.to_obj_text());
    double high = 0, left = 0, right = 0;
    for (const auto& tri : tris) {
        for (auto p : tri.points) {
            high = std::max(high, p.y);
            left = std::max(left, p.z);
            right = std::min(right, p.z);
        }
    }
    CHECK(high > 2.99);
    CHECK(left > 5.4);
    CHECK(right > -4);
}
