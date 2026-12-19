#include <catch2/catch_test_macros.hpp>

#include "btk/core/json_util.hpp"
#include "btk/core/obj.hpp"
#include "btk/extract/scene.hpp"
#include "btk/game/catalog.hpp"
#include "btk/view/canvas.hpp"
#include "btk/view/diagnostic_export.hpp"
#include "btk/view/web3d.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <string>
#include <vector>

namespace {

struct ParsedGlb {
    btk::core::JsonDoc json;
    std::vector<uint8_t> bin;
};

ParsedGlb parse_glb_file(const std::filesystem::path& path) {
    std::ifstream in(path, std::ios::binary | std::ios::ate);
    REQUIRE(in.good());
    const auto sz = static_cast<std::size_t>(in.tellg());
    in.seekg(0, std::ios::beg);
    std::vector<uint8_t> bytes(sz);
    in.read(reinterpret_cast<char*>(bytes.data()), static_cast<std::streamsize>(sz));
    REQUIRE(bytes.size() >= 20);

    auto read_u32 = [&](std::size_t off) -> uint32_t {
        uint32_t v = 0;
        std::memcpy(&v, bytes.data() + off, 4);
        return v;
    };
    REQUIRE(read_u32(0) == 0x46546C67u);
    REQUIRE(read_u32(4) == 2u);
    REQUIRE(read_u32(8) == bytes.size());

    const uint32_t json_len = read_u32(12);
    REQUIRE(read_u32(16) == 0x4E4F534Au);
    REQUIRE(20u + json_len <= bytes.size());
    std::string json_str(reinterpret_cast<const char*>(bytes.data() + 20), json_len);

    std::size_t bin_off = 20u + json_len;
    std::vector<uint8_t> bin;
    if (bin_off + 8 <= bytes.size()) {
        const uint32_t bin_len = read_u32(bin_off);
        REQUIRE(read_u32(bin_off + 4) == 0x004E4942u);
        REQUIRE(bin_off + 8u + bin_len <= bytes.size());
        bin.assign(bytes.data() + bin_off + 8u, bytes.data() + bin_off + 8u + bin_len);
    }
    return ParsedGlb{btk::core::JsonDoc::parse(json_str), std::move(bin)};
}

std::vector<float> read_accessor_f32(const ParsedGlb& glb, int acc_idx) {
    yyjson_val* acc = yyjson_arr_get(yyjson_obj_get(glb.json.root(), "accessors"), static_cast<std::size_t>(acc_idx));
    REQUIRE(acc != nullptr);
    const std::size_t bv_idx = static_cast<std::size_t>(yyjson_get_uint(yyjson_obj_get(acc, "bufferView")));
    const std::size_t count = static_cast<std::size_t>(yyjson_get_uint(yyjson_obj_get(acc, "count")));
    const std::string type = yyjson_get_str(yyjson_obj_get(acc, "type"));
    const std::size_t comps = (type == "VEC3") ? 3 : (type == "VEC2" ? 2 : 1);

    yyjson_val* bv = yyjson_arr_get(yyjson_obj_get(glb.json.root(), "bufferViews"), bv_idx);
    REQUIRE(bv != nullptr);
    const std::size_t off = static_cast<std::size_t>(yyjson_get_uint(yyjson_obj_get(bv, "byteOffset")));
    const std::size_t len = static_cast<std::size_t>(yyjson_get_uint(yyjson_obj_get(bv, "byteLength")));
    REQUIRE(len == count * comps * sizeof(float));
    REQUIRE(off + len <= glb.bin.size());

    std::vector<float> out(count * comps);
    std::memcpy(out.data(), glb.bin.data() + off, len);
    return out;
}

std::vector<uint32_t> read_accessor_u32(const ParsedGlb& glb, int acc_idx) {
    yyjson_val* acc = yyjson_arr_get(yyjson_obj_get(glb.json.root(), "accessors"), static_cast<std::size_t>(acc_idx));
    REQUIRE(acc != nullptr);
    const std::size_t bv_idx = static_cast<std::size_t>(yyjson_get_uint(yyjson_obj_get(acc, "bufferView")));
    const std::size_t count = static_cast<std::size_t>(yyjson_get_uint(yyjson_obj_get(acc, "count")));

    yyjson_val* bv = yyjson_arr_get(yyjson_obj_get(glb.json.root(), "bufferViews"), bv_idx);
    REQUIRE(bv != nullptr);
    const std::size_t off = static_cast<std::size_t>(yyjson_get_uint(yyjson_obj_get(bv, "byteOffset")));
    const std::size_t len = static_cast<std::size_t>(yyjson_get_uint(yyjson_obj_get(bv, "byteLength")));
    REQUIRE(len == count * sizeof(uint32_t));
    REQUIRE(off + len <= glb.bin.size());

    std::vector<uint32_t> out(count);
    std::memcpy(out.data(), glb.bin.data() + off, len);
    return out;
}

yyjson_val* find_node_by_name(const ParsedGlb& glb, const std::string& name) {
    yyjson_val* nodes = yyjson_obj_get(glb.json.root(), "nodes");
    if (!yyjson_is_arr(nodes)) return nullptr;
    std::size_t i = 0, m = 0;
    yyjson_val* n = nullptr;
    yyjson_arr_foreach(nodes, i, m, n) {
        yyjson_val* nv = yyjson_obj_get(n, "name");
        if (nv && std::string_view(yyjson_get_str(nv)) == name) return n;
    }
    return nullptr;
}

btk::extract::SceneObject make_synth_quad(
    std::string name,
    std::vector<std::string> groups,
    float x0, float x1, float y0, float y1, float z0, float z1,
    std::optional<std::string> material = std::nullopt,
    bool zero_normals = false) {
    btk::extract::SceneObject obj;
    obj.name = std::move(name);
    obj.groups = std::move(groups);
    obj.visible = true;
    obj.at = {(x0 + x1) * 0.5, y0, (z0 + z1) * 0.5};

    btk::core::Triangle t0;
    t0.material = material;
    t0.points = {{{x0, y0, z0}, {x0, y0, z1}, {x1, y0, z0}}};
    t0.uvs = {{{0.0, 0.0}, {0.0, 1.0}, {1.0, 0.0}}};

    btk::core::Triangle t1;
    t1.material = material;
    t1.points = {{{x1, y0, z0}, {x0, y0, z1}, {x1, y1, z1}}};
    t1.uvs = {{{1.0, 0.0}, {0.0, 1.0}, {1.0, 1.0}}};

    if (zero_normals) {
        t0.normals = std::array<btk::core::Vec3d, 3>{{{0, 0, 0}, {0, 0, 0}, {0, 0, 0}}};
        t1.normals = std::array<btk::core::Vec3d, 3>{{{0, 0, 0}, {0, 0, 0}, {0, 0, 0}}};
    }

    obj.packed = btk::core::pack_triangles({t0, t1});
    obj.packed.bbox_min = {std::min(x0, x1), std::min(y0, y1), std::min(z0, z1)};
    obj.packed.bbox_max = {std::max(x0, x1), std::max(y0, y1), std::max(z0, z1)};
    return obj;
}

} // namespace

TEST_CASE("diagnostic_export emits 24-vertex boxes with min_thickness=0.12 and orthogonal normals", "[view][glb]") {
    const auto tmp = std::filesystem::temp_directory_path() / "btk_test_glb_box";
    std::error_code ec;
    std::filesystem::remove_all(tmp, ec);
    std::filesystem::create_directories(tmp);

    // Thin slab on Y (span 0.01 centered at 5.005 -> should clamp to [4.945, 5.065])
    auto dz_obj = make_synth_quad("ThinDeath", {"DepthTestCubes"}, 0.0f, 10.0f, 5.0f, 5.01f, 0.0f, 10.0f);
    const auto glb_path = tmp / "box.glb";
    btk::view::DiagnosticExportOptions opts;
    opts.layers = {"death_zones"};
    const auto rep = btk::view::export_diagnostic_glb({dz_obj}, glb_path, opts);
    REQUIRE(std::filesystem::is_regular_file(glb_path));
    REQUIRE(rep.emitted_layers == std::vector<std::string>{"death_zones"});

    const auto glb = parse_glb_file(glb_path);
    yyjson_val* dz_node = find_node_by_name(glb, "DIAG_DeathZones");
    REQUIRE(dz_node != nullptr);
    const std::size_t mesh_idx = static_cast<std::size_t>(yyjson_get_uint(yyjson_obj_get(dz_node, "mesh")));
    yyjson_val* mesh = yyjson_arr_get(yyjson_obj_get(glb.json.root(), "meshes"), mesh_idx);
    yyjson_val* prim = yyjson_arr_get(yyjson_obj_get(mesh, "primitives"), 0);
    yyjson_val* attrs = yyjson_obj_get(prim, "attributes");

    const int pos_acc = static_cast<int>(yyjson_get_uint(yyjson_obj_get(attrs, "POSITION")));
    const int nrm_acc = static_cast<int>(yyjson_get_uint(yyjson_obj_get(attrs, "NORMAL")));
    const int idx_acc = static_cast<int>(yyjson_get_uint(yyjson_obj_get(prim, "indices")));

    const auto pos = read_accessor_f32(glb, pos_acc);
    const auto nrm = read_accessor_f32(glb, nrm_acc);
    const auto idx = read_accessor_u32(glb, idx_acc);

    CHECK(pos.size() == 24 * 3);
    CHECK(nrm.size() == 24 * 3);
    CHECK(idx.size() == 36);

    // Every normal must be a crisp orthogonal axis unit vector (not smoothed 1/sqrt(3) corner normal)
    for (std::size_t i = 0; i < 24; ++i) {
        const float nx = std::abs(nrm[i * 3 + 0]);
        const float ny = std::abs(nrm[i * 3 + 1]);
        const float nz = std::abs(nrm[i * 3 + 2]);
        const int ones = (nx > 0.99f ? 1 : 0) + (ny > 0.99f ? 1 : 0) + (nz > 0.99f ? 1 : 0);
        const int zeros = (nx < 1e-4f ? 1 : 0) + (ny < 1e-4f ? 1 : 0) + (nz < 1e-4f ? 1 : 0);
        CHECK(ones == 1);
        CHECK(zeros == 2);
    }

    yyjson_val* pos_acc_obj = yyjson_arr_get(yyjson_obj_get(glb.json.root(), "accessors"), static_cast<std::size_t>(pos_acc));
    const double y_min = yyjson_get_num(yyjson_arr_get(yyjson_obj_get(pos_acc_obj, "min"), 1));
    const double y_max = yyjson_get_num(yyjson_arr_get(yyjson_obj_get(pos_acc_obj, "max"), 1));
    CHECK(std::abs((y_max - y_min) - 0.12) < 1e-4);
    CHECK(std::abs(0.5 * (y_min + y_max) - 5.005) < 1e-4);

    std::filesystem::remove_all(tmp, ec);
}

TEST_CASE("diagnostic_export parses spatial_constraints occupancy/passages, markers, anchors, and textures", "[view][glb]") {
    const auto tmp = std::filesystem::temp_directory_path() / "btk_test_glb_full";
    std::error_code ec;
    std::filesystem::remove_all(tmp, ec);
    std::filesystem::create_directories(tmp / "game" / "Textures");
    std::filesystem::create_directories(tmp / "proj");

    // Create synthetic PNG texture named Floor_Top_Border.bmp (stb reads PNG regardless of extension,
    // or write a genuine PNG and reference it via project materials.json).
    btk::view::Canvas tex(4, 4, {200, 180, 140, 255});
    tex.write_png(tmp / "proj" / "custom_tile.png");
    {
        std::ofstream mf(tmp / "proj" / "materials.json");
        mf << R"({"materials": [{"name": "Synth_Tile_Mat", "diffuse": [0.9, 0.9, 0.9, 1.0], "texture": "custom_tile.png"}]})";
    }
    // Also place a steer.csv in project_dir to assert trace hard invariant (NOT emitted unless opts.trace_csv is set)
    {
        std::ofstream sf(tmp / "proj" / "steer.csv");
        sf << "frame,x,y,z\n1,0,0,0\n2,5,0,0\n";
    }

    const auto sc_path = tmp / "proj" / "spatial_constraints.json";
    {
        std::ofstream pf(sc_path);
        pf << R"({
            "occupancy": [
                {"kind": "floor passage", "box": [0, 4, 0, 2, 0, 6]},
                {"kind": "keepout", "box": [10, 12, 0, 5, 0, 5]},
                {"kind": "landing clearance", "box": [4, 8, -1, 3, 2, 2]}
            ]
        })";
    }
    const auto an_path = tmp / "proj" / "gltf_anchors.json";
    {
        std::ofstream af(an_path);
        af << R"({"anchors": [{"node": "n1", "kind": "start", "position": [2.0, 1.0, 3.0]}]})";
    }

    // Multi-object, multi-material scene
    btk::extract::SceneObject floor_obj;
    floor_obj.name = "A01_Floor_01";
    floor_obj.groups = {"Phys_Floors", "Shadow"};
    floor_obj.visible = true;
    {
        btk::core::Triangle t0;
        t0.material = "Synth_Tile_Mat";
        t0.points = {{{0, 0, 0}, {0, 0, 10}, {10, 0, 0}}};
        t0.uvs = {{{0, 0}, {0, 1}, {1, 0}}};
        btk::core::Triangle t1;
        t1.material = "Floor_Side";
        t1.points = {{{0, 0, 0}, {10, 0, 0}, {10, -2, 0}}};
        t1.uvs = {{{0, 0}, {1, 0}, {1, 1}}};
        floor_obj.packed = btk::core::pack_triangles({t0, t1});
    }

    btk::extract::SceneObject mech_obj = make_synth_quad("P_Modul_18_01", {"P_Modul_18"}, 4, 6, 1, 1, 4, 6);
    btk::extract::SceneObject start_obj;
    start_obj.name = "PS_Start_01";
    start_obj.groups = {"PS_Levelstart"};
    start_obj.at = {1.0, 0.0, 1.0};
    start_obj.visible = true;

    btk::view::DiagnosticExportOptions opts;
    opts.game_dir = tmp / "game";
    opts.project_dir = tmp / "proj";

    const auto glb_path = tmp / "full.glb";
    const auto rep = btk::view::export_diagnostic_glb({floor_obj, mech_obj, start_obj}, glb_path, opts);
    REQUIRE(std::filesystem::is_regular_file(glb_path));
    CHECK(std::find(rep.emitted_layers.begin(), rep.emitted_layers.end(), "passages") != rep.emitted_layers.end());
    CHECK(std::find(rep.emitted_layers.begin(), rep.emitted_layers.end(), "markers") != rep.emitted_layers.end());
    CHECK(std::find(rep.emitted_layers.begin(), rep.emitted_layers.end(), "anchors") != rep.emitted_layers.end());
    CHECK(std::find(rep.emitted_layers.begin(), rep.emitted_layers.end(), "shadow_chunks") != rep.emitted_layers.end());
    CHECK(std::find(rep.emitted_layers.begin(), rep.emitted_layers.end(), "trace") == rep.emitted_layers.end());

    const auto glb = parse_glb_file(glb_path);
    // Separate per-object scene nodes + textures
    yyjson_val* floor_node = find_node_by_name(glb, "A01_Floor_01");
    yyjson_val* mech_node = find_node_by_name(glb, "P_Modul_18_01");
    REQUIRE(floor_node != nullptr);
    REQUIRE(mech_node != nullptr);
    CHECK(find_node_by_name(glb, "LevelGeometry") == nullptr);
    CHECK(find_node_by_name(glb, "DIAG_Trace") == nullptr);

    // Multi-primitive floor mesh with TEXCOORD_0 and embedded PNG texture
    const std::size_t f_mesh_idx = static_cast<std::size_t>(yyjson_get_uint(yyjson_obj_get(floor_node, "mesh")));
    yyjson_val* f_mesh = yyjson_arr_get(yyjson_obj_get(glb.json.root(), "meshes"), f_mesh_idx);
    yyjson_val* f_prims = yyjson_obj_get(f_mesh, "primitives");
    CHECK(yyjson_arr_size(f_prims) == 2);
    yyjson_val* f_prim0 = yyjson_arr_get(f_prims, 0);
    CHECK(yyjson_obj_get(yyjson_obj_get(f_prim0, "attributes"), "TEXCOORD_0") != nullptr);
    CHECK(yyjson_arr_size(yyjson_obj_get(glb.json.root(), "images")) == 1);
    CHECK(yyjson_arr_size(yyjson_obj_get(glb.json.root(), "textures")) == 1);

    // Passages: 2 occupancy boxes ("floor passage" + "landing clearance", NOT "keepout") -> 2 * 24 = 48 verts
    yyjson_val* pg_node = find_node_by_name(glb, "DIAG_Passages");
    REQUIRE(pg_node != nullptr);
    yyjson_val* pg_mesh = yyjson_arr_get(
        yyjson_obj_get(glb.json.root(), "meshes"),
        static_cast<std::size_t>(yyjson_get_uint(yyjson_obj_get(pg_node, "mesh"))));
    yyjson_val* pg_prim = yyjson_arr_get(yyjson_obj_get(pg_mesh, "primitives"), 0);
    const int pg_pos_acc = static_cast<int>(yyjson_get_uint(yyjson_obj_get(yyjson_obj_get(pg_prim, "attributes"), "POSITION")));
    CHECK(read_accessor_f32(glb, pg_pos_acc).size() == 48 * 3);

    // Markers: 2 objects (P_Modul_18_01 + PS_Start_01), each an 8-tri octahedron -> 48 verts
    yyjson_val* mk_node = find_node_by_name(glb, "DIAG_Markers");
    REQUIRE(mk_node != nullptr);
    yyjson_val* mk_mesh = yyjson_arr_get(
        yyjson_obj_get(glb.json.root(), "meshes"),
        static_cast<std::size_t>(yyjson_get_uint(yyjson_obj_get(mk_node, "mesh"))));
    yyjson_val* mk_prim = yyjson_arr_get(yyjson_obj_get(mk_mesh, "primitives"), 0);
    const int mk_pos_acc = static_cast<int>(yyjson_get_uint(yyjson_obj_get(yyjson_obj_get(mk_prim, "attributes"), "POSITION")));
    CHECK(read_accessor_f32(glb, mk_pos_acc).size() == 48 * 3);

    // Anchors: 1 octahedron -> 24 verts
    yyjson_val* an_node = find_node_by_name(glb, "DIAG_Anchors");
    REQUIRE(an_node != nullptr);
    yyjson_val* an_mesh = yyjson_arr_get(
        yyjson_obj_get(glb.json.root(), "meshes"),
        static_cast<std::size_t>(yyjson_get_uint(yyjson_obj_get(an_node, "mesh"))));
    yyjson_val* an_prim = yyjson_arr_get(yyjson_obj_get(an_mesh, "primitives"), 0);
    const int an_pos_acc = static_cast<int>(yyjson_get_uint(yyjson_obj_get(yyjson_obj_get(an_prim, "attributes"), "POSITION")));
    CHECK(read_accessor_f32(glb, an_pos_acc).size() == 24 * 3);

    // Fallback passages[].box schema
    {
        {
            std::ofstream pf(sc_path);
            pf << R"({"passages": [{"box": [0, 2, 0, 2, 0, 2]}]})";
        }
        const auto glb2_path = tmp / "passages_fallback.glb";
        btk::view::DiagnosticExportOptions opts2;
        opts2.layers = {"passages"};
        opts2.passages_json = sc_path;
        const auto rep2 = btk::view::export_diagnostic_glb({floor_obj}, glb2_path, opts2);
        CHECK(rep2.emitted_layers == std::vector<std::string>{"passages"});
        const auto glb2 = parse_glb_file(glb2_path);
        yyjson_val* pg2 = find_node_by_name(glb2, "DIAG_Passages");
        REQUIRE(pg2 != nullptr);
        yyjson_val* m2 = yyjson_arr_get(
            yyjson_obj_get(glb2.json.root(), "meshes"),
            static_cast<std::size_t>(yyjson_get_uint(yyjson_obj_get(pg2, "mesh"))));
        const int p2_acc = static_cast<int>(yyjson_get_uint(yyjson_obj_get(
            yyjson_obj_get(yyjson_arr_get(yyjson_obj_get(m2, "primitives"), 0), "attributes"), "POSITION")));
        CHECK(read_accessor_f32(glb2, p2_acc).size() == 24 * 3);
    }

    std::filesystem::remove_all(tmp, ec);
}

TEST_CASE("web3d computes flat normals for zero-normal OBJs, parses multi-digit sectors, and marks see-through blend", "[view][web3d]") {
    // 1. Zero-normal OBJ packed geometry (packed.normals exists with all zeros)
    auto zn_floor = make_synth_quad("A100_Floor_02", {"Phys_Floors"}, 0, 10, 0, 0, 0, 10, "Floor_Top_Border", true);
    // 2. Multi-digit & non-matching prefixes + Sector_N group
    auto s7_obj = make_synth_quad("A7_Block_01", {"Phys_Floors"}, 0, 5, 0, 0, 0, 5, "Floor_Side");
    auto s1234_obj = make_synth_quad("A1234_Deck_01", {"Phys_Floors"}, 0, 5, 0, 0, 0, 5, "Laterne_Glas");
    auto non_sec_obj = make_synth_quad("A10Alpha", {"Phys_Floors"}, 0, 5, 0, 0, 0, 5, "Custom_Verlauf_Mat");
    auto grp_sec_obj = make_synth_quad("Prop_Custom", {"Sector_105", "Phys_Floors"}, 0, 5, 0, 0, 0, 5, "Window_Schatten");
    auto fade_obj = make_synth_quad("A01_Fade_01", {"Phys_Floors"}, 0, 5, 0, 0, 0, 5, "Column_fade");
    // 3. Mechanism classification & color separation via mechanism_of
    auto fan_obj = make_synth_quad("P_Modul_18_01", {"P_Modul_18"}, 0, 4, 0, 0, 0, 4);
    auto box_obj = make_synth_quad("P_Box_01", {"P_Box"}, 0, 4, 0, 0, 0, 4);

    const auto web = btk::view::build_web_scene(
        {zn_floor, s7_obj, s1234_obj, non_sec_obj, grp_sec_obj, fade_obj, fan_obj, box_obj});
    REQUIRE(web.triangle_count == 16);

    const auto meta = btk::core::JsonDoc::parse(web.meta_json);
    yyjson_val* batches = yyjson_obj_get(meta.root(), "batches");
    REQUIRE(yyjson_is_arr(batches));

    struct BatchInfo {
        int sector = -1;
        bool blend = false;
        std::array<double, 3> colour{};
        std::size_t first = 0;
        std::size_t count = 0;
    };
    std::map<std::string, BatchInfo> by_mat;
    std::size_t i = 0, m = 0;
    yyjson_val* b = nullptr;
    yyjson_arr_foreach(batches, i, m, b) {
        BatchInfo bi;
        bi.sector = static_cast<int>(yyjson_get_int(yyjson_obj_get(b, "sector")));
        bi.blend = yyjson_get_bool(yyjson_obj_get(b, "blend"));
        yyjson_val* carr = yyjson_obj_get(b, "colour");
        for (std::size_t k = 0; k < 3; ++k) bi.colour[k] = yyjson_get_num(yyjson_arr_get(carr, k));
        bi.first = static_cast<std::size_t>(yyjson_get_uint(yyjson_obj_get(b, "first")));
        bi.count = static_cast<std::size_t>(yyjson_get_uint(yyjson_obj_get(b, "count")));
        const std::string mat = yyjson_get_str(yyjson_obj_get(b, "material"));
        by_mat[mat] = bi;
    }

    // Sector parsing
    REQUIRE(by_mat.count("Floor_Top_Border"));
    CHECK(by_mat["Floor_Top_Border"].sector == 100);
    CHECK(by_mat["Floor_Top_Border"].blend == false);

    REQUIRE(by_mat.count("Floor_Side"));
    CHECK(by_mat["Floor_Side"].sector == 7);

    REQUIRE(by_mat.count("Laterne_Glas"));
    CHECK(by_mat["Laterne_Glas"].sector == 1234);
    CHECK(by_mat["Laterne_Glas"].blend == true);

    REQUIRE(by_mat.count("Custom_Verlauf_Mat"));
    CHECK(by_mat["Custom_Verlauf_Mat"].sector == 0); // A10Alpha lacks '_'
    CHECK(by_mat["Custom_Verlauf_Mat"].blend == true);

    REQUIRE(by_mat.count("Window_Schatten"));
    CHECK(by_mat["Window_Schatten"].sector == 105);
    CHECK(by_mat["Window_Schatten"].blend == true);

    REQUIRE(by_mat.count("Column_fade"));
    CHECK(by_mat["Column_fade"].sector == 1);
    CHECK(by_mat["Column_fade"].blend == true);

    // Zero-normal OBJ batch must have non-zero flat normals in scene.bin
    const std::size_t pos_bytes = web.triangle_count * 9 * sizeof(float);
    const auto& fb = by_mat["Floor_Top_Border"];
    for (std::size_t tri = fb.first; tri < fb.first + fb.count; ++tri) {
        for (std::size_t corner = 0; corner < 3; ++corner) {
            const std::size_t noff = pos_bytes + (tri * 9 + corner * 3) * sizeof(float);
            float nx = 0, ny = 0, nz = 0;
            std::memcpy(&nx, web.bin_bytes.data() + noff + 0, 4);
            std::memcpy(&ny, web.bin_bytes.data() + noff + 4, 4);
            std::memcpy(&nz, web.bin_bytes.data() + noff + 8, 4);
            const float len = std::sqrt(nx * nx + ny * ny + nz * nz);
            CHECK(std::abs(len - 1.0f) < 1e-4f);
            CHECK(std::abs(ny - 1.0f) < 1e-4f);
        }
    }

    // Mechanism colours via btk::game::mechanism_of
    REQUIRE(by_mat.count("P_Modul_18"));
    REQUIRE(by_mat.count("P_Box"));
    const auto fan_spec = btk::game::mechanism_of("P_Modul_18_01", {"P_Modul_18"});
    const auto box_spec = btk::game::mechanism_of("P_Box_01", {"P_Box"});
    REQUIRE(fan_spec.has_value());
    REQUIRE(box_spec.has_value());
    for (std::size_t k = 0; k < 3; ++k) {
        CHECK(std::abs(by_mat["P_Modul_18"].colour[k] - (fan_spec->colour[k] / 255.0)) < 0.01);
        CHECK(std::abs(by_mat["P_Box"].colour[k] - (box_spec->colour[k] / 255.0)) < 0.01);
    }
}

TEST_CASE("Editor hit ranges retain object ownership across shared materials", "[view][web3d]") {
    auto a = make_synth_quad("left", {"Phys_Floors"}, 0, 5, 0, 0, 0, 5);
    auto b = make_synth_quad("right", {"Phys_Floors"}, 5, 10, 0, 0, 0, 5);
    auto ordinary = btk::view::build_web_scene({a,b});
    auto editor = btk::view::build_web_scene({a,b}, std::nullopt, {}, true);
    CHECK(ordinary.triangle_count == editor.triangle_count);
    auto doc = btk::core::JsonDoc::parse(editor.meta_json);
    auto ranges = yyjson_obj_get(doc.root(), "batches");
    REQUIRE(yyjson_arr_size(ranges) == 2);
    CHECK(btk::core::json_str(yyjson_arr_get(ranges, 0), "object") == "left");
    CHECK(btk::core::json_str(yyjson_arr_get(ranges, 1), "object") == "right");
    CHECK(btk::core::json_int(yyjson_arr_get(ranges, 1), "first") == 2);
}
