#include "btk/view/diagnostic_export.hpp"

#include "btk/core/json_util.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <limits>
#include <stdexcept>

namespace btk::view {

namespace {

struct GlbMesh {
    std::string name;
    std::array<double, 4> rgba{0.7, 0.75, 0.8, 1.0};
    std::vector<float> positions; // flat xyz
    std::vector<uint32_t> indices;
};

void append_box_to_mesh(GlbMesh& m, const btk::core::Vec3d& lo, const btk::core::Vec3d& hi) {
    // Convert Virtools LH (x, y, z) to glTF RH (x, y, -z) with outward CCW winding.
    const uint32_t base = static_cast<uint32_t>(m.positions.size() / 3);
    const float x0 = static_cast<float>(lo.x), y0 = static_cast<float>(lo.y), z0 = static_cast<float>(-hi.z);
    const float x1 = static_cast<float>(hi.x), y1 = static_cast<float>(hi.y), z1 = static_cast<float>(-lo.z);
    const float verts[24] = {
        x0, y0, z0,  x1, y0, z0,  x1, y0, z1,  x0, y0, z1,
        x0, y1, z0,  x1, y1, z0,  x1, y1, z1,  x0, y1, z1,
    };
    m.positions.insert(m.positions.end(), verts, verts + 24);
    const uint32_t tris[36] = {
        0, 1, 2, 0, 2, 3,  4, 6, 5, 4, 7, 6,
        0, 5, 1, 0, 4, 5,  2, 7, 3, 2, 6, 7,
        1, 6, 2, 1, 5, 6,  3, 4, 0, 3, 7, 4,
    };
    for (uint32_t idx : tris) m.indices.push_back(base + idx);
}

void write_glb_file(const std::filesystem::path& out_path, const std::vector<GlbMesh>& meshes) {
    std::vector<uint8_t> bin;
    btk::core::JsonMutDoc jdoc;
    yyjson_mut_val* root = yyjson_mut_obj(jdoc.get());
    yyjson_mut_doc_set_root(jdoc.get(), root);

    yyjson_mut_val* asset = yyjson_mut_obj(jdoc.get());
    yyjson_mut_obj_add_str(jdoc.get(), asset, "version", "2.0");
    yyjson_mut_obj_add_str(jdoc.get(), asset, "generator", "BallanceToolkit");
    yyjson_mut_obj_add_val(jdoc.get(), root, "asset", asset);

    yyjson_mut_val* bvs = yyjson_mut_arr(jdoc.get());
    yyjson_mut_val* accs = yyjson_mut_arr(jdoc.get());
    yyjson_mut_val* mats = yyjson_mut_arr(jdoc.get());
    yyjson_mut_val* jmeshes = yyjson_mut_arr(jdoc.get());
    yyjson_mut_val* nodes = yyjson_mut_arr(jdoc.get());
    yyjson_mut_val* scene_nodes = yyjson_mut_arr(jdoc.get());

    auto pad4 = [&]() {
        while (bin.size() % 4 != 0) bin.push_back(0);
    };

    for (std::size_t mi = 0; mi < meshes.size(); ++mi) {
        const auto& m = meshes[mi];
        if (m.positions.empty() || m.indices.empty()) continue;

        // Material
        const std::size_t mat_idx = yyjson_mut_arr_size(mats);
        {
            yyjson_mut_val* mat = yyjson_mut_obj(jdoc.get());
            yyjson_mut_obj_add_strcpy(jdoc.get(), mat, "name", ("mat_" + m.name).c_str());
            yyjson_mut_val* pbr = yyjson_mut_obj(jdoc.get());
            yyjson_mut_val* col = yyjson_mut_arr(jdoc.get());
            for (double c : m.rgba) yyjson_mut_arr_add_real(jdoc.get(), col, c);
            yyjson_mut_obj_add_val(jdoc.get(), pbr, "baseColorFactor", col);
            yyjson_mut_obj_add_real(jdoc.get(), pbr, "metallicFactor", 0.0);
            yyjson_mut_obj_add_real(jdoc.get(), pbr, "roughnessFactor", 0.8);
            yyjson_mut_obj_add_val(jdoc.get(), mat, "pbrMetallicRoughness", pbr);
            if (m.rgba[3] < 0.99) yyjson_mut_obj_add_str(jdoc.get(), mat, "alphaMode", "BLEND");
            yyjson_mut_arr_append(mats, mat);
        }

        // Positions bufferView + accessor
        pad4();
        const std::size_t pos_off = bin.size();
        const std::size_t pos_bytes = m.positions.size() * sizeof(float);
        bin.resize(pos_off + pos_bytes);
        std::memcpy(bin.data() + pos_off, m.positions.data(), pos_bytes);

        float pmin[3] = {1e30f, 1e30f, 1e30f};
        float pmax[3] = {-1e30f, -1e30f, -1e30f};
        for (std::size_t i = 0; i < m.positions.size(); i += 3) {
            for (int k = 0; k < 3; ++k) {
                pmin[k] = std::min(pmin[k], m.positions[i + k]);
                pmax[k] = std::max(pmax[k], m.positions[i + k]);
            }
        }
        const std::size_t pos_bv = yyjson_mut_arr_size(bvs);
        {
            yyjson_mut_val* bv = yyjson_mut_obj(jdoc.get());
            yyjson_mut_obj_add_int(jdoc.get(), bv, "buffer", 0);
            yyjson_mut_obj_add_uint(jdoc.get(), bv, "byteOffset", pos_off);
            yyjson_mut_obj_add_uint(jdoc.get(), bv, "byteLength", pos_bytes);
            yyjson_mut_arr_append(bvs, bv);
        }
        const std::size_t pos_acc = yyjson_mut_arr_size(accs);
        {
            yyjson_mut_val* ac = yyjson_mut_obj(jdoc.get());
            yyjson_mut_obj_add_uint(jdoc.get(), ac, "bufferView", pos_bv);
            yyjson_mut_obj_add_int(jdoc.get(), ac, "componentType", 5126); // FLOAT
            yyjson_mut_obj_add_uint(jdoc.get(), ac, "count", m.positions.size() / 3);
            yyjson_mut_obj_add_str(jdoc.get(), ac, "type", "VEC3");
            yyjson_mut_val* mn = yyjson_mut_arr(jdoc.get());
            yyjson_mut_val* mx = yyjson_mut_arr(jdoc.get());
            for (int k = 0; k < 3; ++k) {
                yyjson_mut_arr_add_real(jdoc.get(), mn, pmin[k]);
                yyjson_mut_arr_add_real(jdoc.get(), mx, pmax[k]);
            }
            yyjson_mut_obj_add_val(jdoc.get(), ac, "min", mn);
            yyjson_mut_obj_add_val(jdoc.get(), ac, "max", mx);
            yyjson_mut_arr_append(accs, ac);
        }

        // Indices bufferView + accessor
        pad4();
        const std::size_t idx_off = bin.size();
        const std::size_t idx_bytes = m.indices.size() * sizeof(uint32_t);
        bin.resize(idx_off + idx_bytes);
        std::memcpy(bin.data() + idx_off, m.indices.data(), idx_bytes);
        const std::size_t idx_bv = yyjson_mut_arr_size(bvs);
        {
            yyjson_mut_val* bv = yyjson_mut_obj(jdoc.get());
            yyjson_mut_obj_add_int(jdoc.get(), bv, "buffer", 0);
            yyjson_mut_obj_add_uint(jdoc.get(), bv, "byteOffset", idx_off);
            yyjson_mut_obj_add_uint(jdoc.get(), bv, "byteLength", idx_bytes);
            yyjson_mut_arr_append(bvs, bv);
        }
        const std::size_t idx_acc = yyjson_mut_arr_size(accs);
        {
            yyjson_mut_val* ac = yyjson_mut_obj(jdoc.get());
            yyjson_mut_obj_add_uint(jdoc.get(), ac, "bufferView", idx_bv);
            yyjson_mut_obj_add_int(jdoc.get(), ac, "componentType", 5125); // UNSIGNED_INT
            yyjson_mut_obj_add_uint(jdoc.get(), ac, "count", m.indices.size());
            yyjson_mut_obj_add_str(jdoc.get(), ac, "type", "SCALAR");
            yyjson_mut_arr_append(accs, ac);
        }

        const std::size_t mesh_idx = yyjson_mut_arr_size(jmeshes);
        {
            yyjson_mut_val* jm = yyjson_mut_obj(jdoc.get());
            yyjson_mut_obj_add_strcpy(jdoc.get(), jm, "name", m.name.c_str());
            yyjson_mut_val* prims = yyjson_mut_arr(jdoc.get());
            yyjson_mut_val* prim = yyjson_mut_obj(jdoc.get());
            yyjson_mut_val* attrs = yyjson_mut_obj(jdoc.get());
            yyjson_mut_obj_add_uint(jdoc.get(), attrs, "POSITION", pos_acc);
            yyjson_mut_obj_add_val(jdoc.get(), prim, "attributes", attrs);
            yyjson_mut_obj_add_uint(jdoc.get(), prim, "indices", idx_acc);
            yyjson_mut_obj_add_uint(jdoc.get(), prim, "material", mat_idx);
            yyjson_mut_arr_append(prims, prim);
            yyjson_mut_obj_add_val(jdoc.get(), jm, "primitives", prims);
            yyjson_mut_arr_append(jmeshes, jm);
        }
        const std::size_t node_idx = yyjson_mut_arr_size(nodes);
        {
            yyjson_mut_val* nd = yyjson_mut_obj(jdoc.get());
            yyjson_mut_obj_add_strcpy(jdoc.get(), nd, "name", m.name.c_str());
            yyjson_mut_obj_add_uint(jdoc.get(), nd, "mesh", mesh_idx);
            yyjson_mut_arr_append(nodes, nd);
            yyjson_mut_arr_add_uint(jdoc.get(), scene_nodes, node_idx);
        }
    }

    pad4();
    yyjson_mut_val* bufs = yyjson_mut_arr(jdoc.get());
    yyjson_mut_val* buf0 = yyjson_mut_obj(jdoc.get());
    yyjson_mut_obj_add_uint(jdoc.get(), buf0, "byteLength", bin.size());
    yyjson_mut_arr_append(bufs, buf0);

    yyjson_mut_val* scenes = yyjson_mut_arr(jdoc.get());
    yyjson_mut_val* sc0 = yyjson_mut_obj(jdoc.get());
    yyjson_mut_obj_add_val(jdoc.get(), sc0, "nodes", scene_nodes);
    yyjson_mut_arr_append(scenes, sc0);

    yyjson_mut_obj_add_int(jdoc.get(), root, "scene", 0);
    yyjson_mut_obj_add_val(jdoc.get(), root, "scenes", scenes);
    yyjson_mut_obj_add_val(jdoc.get(), root, "nodes", nodes);
    yyjson_mut_obj_add_val(jdoc.get(), root, "meshes", jmeshes);
    yyjson_mut_obj_add_val(jdoc.get(), root, "materials", mats);
    yyjson_mut_obj_add_val(jdoc.get(), root, "accessors", accs);
    yyjson_mut_obj_add_val(jdoc.get(), root, "bufferViews", bvs);
    yyjson_mut_obj_add_val(jdoc.get(), root, "buffers", bufs);

    std::string json_str = jdoc.dump(false);
    while (json_str.size() % 4 != 0) json_str.push_back(' ');

    const uint32_t total_len = 12u + 8u + static_cast<uint32_t>(json_str.size()) +
                               8u + static_cast<uint32_t>(bin.size());
    if (out_path.has_parent_path()) std::filesystem::create_directories(out_path.parent_path());
    std::ofstream out(out_path, std::ios::binary);
    if (!out) throw std::runtime_error("cannot write GLB file: " + out_path.string());

    auto write_u32 = [&](uint32_t v) { out.write(reinterpret_cast<const char*>(&v), 4); };
    write_u32(0x46546C67u); // "glTF"
    write_u32(2u);          // version 2
    write_u32(total_len);
    write_u32(static_cast<uint32_t>(json_str.size()));
    write_u32(0x4E4F534Au); // "JSON"
    out.write(json_str.data(), static_cast<std::streamsize>(json_str.size()));
    write_u32(static_cast<uint32_t>(bin.size()));
    write_u32(0x004E4942u); // "BIN\0"
    if (!bin.empty()) {
        out.write(reinterpret_cast<const char*>(bin.data()), static_cast<std::streamsize>(bin.size()));
    }
}

} // namespace

DiagnosticExportReport export_diagnostic_glb(
    const std::vector<btk::extract::SceneObject>& scene,
    const std::filesystem::path& out_glb,
    const DiagnosticExportOptions& opts) {
    std::vector<GlbMesh> meshes;
    DiagnosticExportReport rep;
    rep.glb_path = out_glb;

    // 1. Level geometry (Virtools LH -> glTF RH: negate Z and flip triangle winding (i0, i2, i1))
    GlbMesh level_mesh;
    level_mesh.name = "LevelGeometry";
    level_mesh.rgba = {0.65, 0.70, 0.76, 1.0};
    for (const auto& obj : scene) {
        if (!obj.visible || obj.packed.empty()) continue;
        const uint32_t base = static_cast<uint32_t>(level_mesh.positions.size() / 3);
        const auto& pos = obj.packed.positions;
        const std::size_t n_verts = pos.size() / 3;
        level_mesh.positions.reserve(level_mesh.positions.size() + pos.size());
        for (std::size_t i = 0; i < n_verts; ++i) {
            level_mesh.positions.push_back(pos[i * 3 + 0]);
            level_mesh.positions.push_back(pos[i * 3 + 1]);
            level_mesh.positions.push_back(-pos[i * 3 + 2]);
        }
        const uint32_t n_tris = static_cast<uint32_t>(n_verts / 3);
        for (uint32_t t = 0; t < n_tris; ++t) {
            const uint32_t v0 = base + t * 3;
            level_mesh.indices.push_back(v0);
            level_mesh.indices.push_back(v0 + 2);
            level_mesh.indices.push_back(v0 + 1);
        }
    }
    if (!level_mesh.indices.empty()) {
        rep.triangle_count += level_mesh.indices.size() / 3;
        meshes.push_back(std::move(level_mesh));
    }

    // 2. Diagnostic layers
    if (opts.layers.contains("death_zones")) {
        GlbMesh dz;
        dz.name = "DIAG_DeathZones";
        dz.rgba = {0.9, 0.2, 0.2, 0.35};
        for (const auto& obj : scene) {
            if (std::find(obj.groups.begin(), obj.groups.end(), "DepthTestCubes") != obj.groups.end() &&
                !obj.packed.empty()) {
                append_box_to_mesh(dz, obj.packed.bbox_min, obj.packed.bbox_max);
            }
        }
        if (!dz.indices.empty()) {
            rep.emitted_layers.push_back("death_zones");
            rep.triangle_count += dz.indices.size() / 3;
            meshes.push_back(std::move(dz));
        }
    }

    if (opts.layers.contains("markers")) {
        GlbMesh mk;
        mk.name = "DIAG_Markers";
        mk.rgba = {0.2, 0.85, 0.35, 0.85};
        for (const auto& obj : scene) {
            const bool is_mark =
                std::find(obj.groups.begin(), obj.groups.end(), "PS_Levelstart") != obj.groups.end() ||
                std::find(obj.groups.begin(), obj.groups.end(), "PC_Checkpoints") != obj.groups.end() ||
                std::find(obj.groups.begin(), obj.groups.end(), "PE_Levelende") != obj.groups.end();
            if (is_mark) {
                const auto p = obj.at;
                append_box_to_mesh(mk, {p.x - 1.5, p.y, p.z - 1.5}, {p.x + 1.5, p.y + 3.0, p.z + 1.5});
            }
        }
        if (!mk.indices.empty()) {
            rep.emitted_layers.push_back("markers");
            rep.triangle_count += mk.indices.size() / 3;
            meshes.push_back(std::move(mk));
        }
    }

    if (opts.layers.contains("shadow_chunks")) {
        GlbMesh sc;
        sc.name = "DIAG_ShadowChunks";
        sc.rgba = {0.25, 0.6, 0.95, 0.25};
        for (const auto& obj : scene) {
            if (std::find(obj.groups.begin(), obj.groups.end(), "Shadow") != obj.groups.end() &&
                !obj.packed.empty()) {
                append_box_to_mesh(sc, obj.packed.bbox_min, obj.packed.bbox_max);
            }
        }
        if (!sc.indices.empty()) {
            rep.emitted_layers.push_back("shadow_chunks");
            rep.triangle_count += sc.indices.size() / 3;
            meshes.push_back(std::move(sc));
        }
    }

    // Hard invariant: DIAG_Trace emitted ONLY when trace_csv is explicitly provided!
    if (opts.trace_csv.has_value() && std::filesystem::is_regular_file(*opts.trace_csv)) {
        GlbMesh tr;
        tr.name = "DIAG_Trace";
        tr.rgba = {1.0, 0.85, 0.1, 0.95};
        std::ifstream in(*opts.trace_csv);
        std::string line;
        int col_x = 1, col_y = 2, col_z = 3;
        bool header_parsed = false;
        auto split_row = [](const std::string& row) {
            std::vector<std::string> cols;
            std::size_t s = 0;
            while (s <= row.size()) {
                auto c = row.find(',', s);
                if (c == std::string::npos) { cols.push_back(row.substr(s)); break; }
                cols.push_back(row.substr(s, c - s));
                s = c + 1;
            }
            for (auto& col : cols) {
                while (!col.empty() && (col.back() == '\r' || col.back() == ' ')) col.pop_back();
                while (!col.empty() && col.front() == ' ') col.erase(col.begin());
            }
            return cols;
        };
        while (std::getline(in, line)) {
            if (line.empty()) continue;
            auto cols = split_row(line);
            if (!header_parsed) {
                header_parsed = true;
                // Detect named x/y/z columns (handles both physics trace.csv cols 15-17 and simple frame,x,y,z)
                int fx = -1, fy = -1, fz = -1;
                for (std::size_t i = 0; i < cols.size(); ++i) {
                    if (cols[i] == "x" || cols[i] == "ball_x" || cols[i] == "pos_x") fx = static_cast<int>(i);
                    else if (cols[i] == "y" || cols[i] == "ball_y" || cols[i] == "pos_y") fy = static_cast<int>(i);
                    else if (cols[i] == "z" || cols[i] == "ball_z" || cols[i] == "pos_z") fz = static_cast<int>(i);
                }
                if (fx >= 0 && fy >= 0 && fz >= 0) {
                    col_x = fx; col_y = fy; col_z = fz;
                    continue;
                }
                if (cols.size() >= 18) {
                    // Headerless physics trace.csv: x,y,z at 15,16,17
                    col_x = 15; col_y = 16; col_z = 17;
                }
                // If first row looks like a header (non-numeric), skip it; otherwise parse it
                bool is_hdr = false;
                try {
                    if (static_cast<std::size_t>(std::max({col_x, col_y, col_z})) < cols.size()) {
                        (void)std::stod(cols[static_cast<std::size_t>(col_x)]);
                    } else {
                        is_hdr = true;
                    }
                } catch (...) {
                    is_hdr = true;
                }
                if (is_hdr) continue;
            }
            const std::size_t need = static_cast<std::size_t>(std::max({col_x, col_y, col_z})) + 1;
            if (cols.size() >= need) {
                try {
                    const double x = std::stod(cols[static_cast<std::size_t>(col_x)]);
                    const double y = std::stod(cols[static_cast<std::size_t>(col_y)]);
                    const double z = std::stod(cols[static_cast<std::size_t>(col_z)]);
                    if (std::isfinite(x) && std::isfinite(y) && std::isfinite(z)) {
                        append_box_to_mesh(tr, {x - 0.3, y - 0.3, z - 0.3}, {x + 0.3, y + 0.3, z + 0.3});
                    }
                } catch (...) {
                }
            }
        }
        if (!tr.indices.empty()) {
            rep.emitted_layers.push_back("trace");
            rep.triangle_count += tr.indices.size() / 3;
            meshes.push_back(std::move(tr));
        }
    }

    write_glb_file(out_glb, meshes);
    rep.node_count = meshes.size();
    return rep;
}

} // namespace btk::view
