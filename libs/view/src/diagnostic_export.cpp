#include "btk/view/diagnostic_export.hpp"

#include "btk/core/embedded_assets.hpp"
#include "btk/core/json_util.hpp"
#include "btk/core/registry.hpp"
#include "btk/game/catalog.hpp"

#include <stb_image.h>
#include <stb_image_write.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <tuple>

namespace btk::view {

namespace {

std::string to_lower(std::string_view s) {
    std::string out(s);
    for (char& c : out) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return out;
}

bool is_see_through_material(std::string_view material) noexcept {
    constexpr std::array<std::string_view, 4> kSeeThroughMaterials{
        "Glas", "Schatten", "_fade", "Verlauf"};
    for (const auto mark : kSeeThroughMaterials) {
        if (material.find(mark) != std::string_view::npos) return true;
    }
    return false;
}

struct GlbMaterialDef {
    std::string name;
    std::array<double, 4> base_color{0.7, 0.75, 0.8, 1.0};
    std::array<double, 3> emissive{0.0, 0.0, 0.0};
    double metallic = 0.0;
    double roughness = 0.8;
    bool blend = false;
    bool double_sided = false;
    int texture_index = -1; // index into glTF textures[]
};

struct GlbPrimitive {
    std::vector<float> positions; // flat xyz (glTF RH)
    std::vector<float> normals;   // flat xyz (glTF RH)
    std::vector<float> uvs;       // flat uv (optional)
    std::vector<uint32_t> indices;
    GlbMaterialDef material;
};

struct GlbNodeMesh {
    std::string name;
    std::vector<GlbPrimitive> primitives;
    std::optional<std::string> diagnostic_layer;
};

struct MatPreset {
    std::string texture_file;
    std::array<double, 4> diffuse{0.75, 0.75, 0.75, 1.0};
    std::array<double, 3> emissive{0.0, 0.0, 0.0};
    double roughness = 0.8;
    bool blend = false;
    bool double_sided = false;
};

void parse_materials_json(const std::string& txt, std::map<std::string, MatPreset>& out) {
    try {
        auto doc = btk::core::JsonDoc::parse(txt);
        yyjson_val* root = yyjson_obj_get(doc.root(), "materials");
        if (!root || !yyjson_is_arr(root)) return;
        std::size_t i = 0, m = 0;
        yyjson_val* item = nullptr;
        yyjson_arr_foreach(root, i, m, item) {
            auto name = btk::core::json_str(item, "name");
            if (!name.has_value() || name->empty()) continue;
            MatPreset p;
            if (auto tex = btk::core::json_str(item, "texture"); tex.has_value()) {
                p.texture_file = std::string(*tex);
            }
            if (yyjson_val* diff = yyjson_obj_get(item, "diffuse");
                diff && yyjson_is_arr(diff) && yyjson_arr_size(diff) >= 3) {
                p.diffuse[0] = yyjson_get_num(yyjson_arr_get(diff, 0));
                p.diffuse[1] = yyjson_get_num(yyjson_arr_get(diff, 1));
                p.diffuse[2] = yyjson_get_num(yyjson_arr_get(diff, 2));
                p.diffuse[3] = (yyjson_arr_size(diff) >= 4 && yyjson_is_num(yyjson_arr_get(diff, 3)))
                    ? yyjson_get_num(yyjson_arr_get(diff, 3))
                    : 1.0;
            }
            if (yyjson_val* em = yyjson_obj_get(item, "emissive");
                em && yyjson_is_arr(em) && yyjson_arr_size(em) >= 3) {
                for (std::size_t k = 0; k < 3; ++k) {
                    p.emissive[k] = yyjson_get_num(yyjson_arr_get(em, k));
                }
            }
            const double spec_pow = btk::core::json_num(item, "specular_power").value_or(0.0);
            if (spec_pow > 10.0) {
                p.roughness = std::clamp(1.0 - std::log10(spec_pow) * 0.25, 0.25, 0.85);
            }
            if (yyjson_obj_get(item, "blend") != nullptr || yyjson_obj_get(item, "alpha") != nullptr ||
                p.diffuse[3] < 0.999) {
                p.blend = true;
            }
            if (auto ts = btk::core::json_bool(item, "two_sided"); ts.has_value()) {
                p.double_sided = *ts;
            }
            out[std::string(*name)] = std::move(p);
        }
    } catch (...) {
    }
}

std::map<std::string, MatPreset> load_material_presets(
    const std::optional<std::filesystem::path>& project_dir) {
    std::map<std::string, MatPreset> out;
    if (auto txt = btk::core::load_asset_text("data/level_materials.json"); txt.has_value()) {
        parse_materials_json(*txt, out);
    }
    if (project_dir.has_value()) {
        const auto pmat = *project_dir / "materials.json";
        if (std::filesystem::is_regular_file(pmat)) {
            std::ifstream in(pmat);
            if (in) {
                std::string buf((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
                parse_materials_json(buf, out);
            }
        }
    }
    return out;
}

void png_write_cb(void* ctx, void* data, int size) {
    if (size > 0) {
        auto* buf = static_cast<std::string*>(ctx);
        buf->append(static_cast<const char*>(data), static_cast<std::size_t>(size));
    }
}

struct EncodedTexture {
    std::string name;
    std::string png_bytes;
    bool has_alpha = false;
};

class TextureLibrary {
public:
    explicit TextureLibrary(const DiagnosticExportOptions& opts)
        : project_dir_(opts.project_dir) {
        auto index_dir = [&](const std::filesystem::path& dir) {
            if (!std::filesystem::is_directory(dir)) return;
            std::error_code ec;
            for (const auto& ent : std::filesystem::directory_iterator(dir, ec)) {
                if (ent.is_regular_file()) {
                    files_by_leaf_[to_lower(ent.path().filename().string())] = ent.path();
                }
            }
        };
        if (opts.game_dir.has_value()) index_dir(*opts.game_dir / "Textures");
        if (opts.game_textures_dir.has_value()) index_dir(*opts.game_textures_dir);
        if (opts.project_dir.has_value()) {
            index_dir(*opts.project_dir / "Textures");
            index_dir(*opts.project_dir / "textures");
        }
    }

    // Returns (texture_index, has_alpha), or (-1, false) when unavailable.
    std::pair<int, bool> resolve(std::string_view mat_name, std::string_view tex_file) {
        std::optional<std::filesystem::path> found;
        if (!tex_file.empty()) {
            if (project_dir_.has_value()) {
                std::filesystem::path rel = *project_dir_ / std::filesystem::path(tex_file);
                if (std::filesystem::is_regular_file(rel)) found = rel;
            }
            if (!found.has_value()) {
                const auto leaf = to_lower(std::filesystem::path(tex_file).filename().string());
                if (auto it = files_by_leaf_.find(leaf); it != files_by_leaf_.end()) {
                    found = it->second;
                }
            }
        }
        if (!found.has_value() && !mat_name.empty()) {
            const std::string base = to_lower(mat_name);
            for (std::string_view ext : {".png", ".bmp", ".tga", ".jpg", ".jpeg"}) {
                const std::string key = base + std::string(ext);
                if (auto it = files_by_leaf_.find(key); it != files_by_leaf_.end()) {
                    found = it->second;
                    break;
                }
            }
        }
        if (!found.has_value()) return {-1, false};

        std::error_code ec;
        const auto canonical = std::filesystem::weakly_canonical(*found, ec);
        const std::string cache_key = ec ? found->string() : canonical.string();
        if (auto it = index_by_path_.find(cache_key); it != index_by_path_.end()) {
            if (it->second < 0) return {-1, false};
            return {it->second, textures_[static_cast<std::size_t>(it->second)].has_alpha};
        }

        int w = 0, h = 0, comp = 0;
        std::unique_ptr<unsigned char, decltype(&stbi_image_free)> raw(
            stbi_load(found->string().c_str(), &w, &h, &comp, 4),
            &stbi_image_free);
        if (!raw || w <= 0 || h <= 0) {
            index_by_path_[cache_key] = -1;
            return {-1, false};
        }
        bool has_alpha = false;
        const std::size_t n = static_cast<std::size_t>(w) * static_cast<std::size_t>(h);
        const unsigned char* px = raw.get();
        for (std::size_t i = 0; i < n; ++i) {
            if (px[i * 4 + 3] < 250) {
                has_alpha = true;
                break;
            }
        }
        std::string png;
        png.reserve(n / 2);
        bool ok = false;
        if (has_alpha) {
            ok = stbi_write_png_to_func(png_write_cb, &png, w, h, 4, px, w * 4) != 0;
        } else {
            std::vector<unsigned char> rgb(n * 3);
            for (std::size_t i = 0; i < n; ++i) {
                rgb[i * 3 + 0] = px[i * 4 + 0];
                rgb[i * 3 + 1] = px[i * 4 + 1];
                rgb[i * 3 + 2] = px[i * 4 + 2];
            }
            ok = stbi_write_png_to_func(png_write_cb, &png, w, h, 3, rgb.data(), w * 3) != 0;
        }
        if (!ok || png.empty()) {
            index_by_path_[cache_key] = -1;
            return {-1, false};
        }
        const int idx = static_cast<int>(textures_.size());
        textures_.push_back(EncodedTexture{found->filename().string(), std::move(png), has_alpha});
        index_by_path_[cache_key] = idx;
        return {idx, has_alpha};
    }

    const std::vector<EncodedTexture>& textures() const noexcept { return textures_; }

private:
    std::optional<std::filesystem::path> project_dir_;
    std::map<std::string, std::filesystem::path> files_by_leaf_;
    std::map<std::string, int> index_by_path_;
    std::vector<EncodedTexture> textures_;
};

std::array<double, 4> fallback_rgba_of_obj(
    const btk::extract::SceneObject& obj,
    std::string_view mat) {
    if (auto mech = btk::game::mechanism_of(obj.name, obj.groups); mech.has_value()) {
        return {mech->colour[0] / 255.0, mech->colour[1] / 255.0, mech->colour[2] / 255.0, 1.0};
    }
    for (const auto& g : obj.groups) {
        if (g == "Phys_FloorRails") return {175.0 / 255.0, 185.0 / 255.0, 210.0 / 255.0, 1.0};
        if (g == "Phys_FloorStopper") return {150.0 / 255.0, 100.0 / 255.0, 55.0 / 255.0, 1.0};
        if (g == "DepthTestCubes") return {0.85, 0.25, 0.25, 1.0};
    }
    if (obj.has_group("Phys_Floors")) {
        if (mat == "Floor_Side") return {140.0 / 255.0, 120.0 / 255.0, 95.0 / 255.0, 1.0};
        return {205.0 / 255.0, 190.0 / 255.0, 155.0 / 255.0, 1.0};
    }
    if (mat.find("Rail") != std::string_view::npos) return {175.0 / 255.0, 185.0 / 255.0, 210.0 / 255.0, 1.0};
    if (mat.find("Wood") != std::string_view::npos) return {0.74, 0.56, 0.34, 1.0};
    if (mat.find("Stone") != std::string_view::npos) return {0.58, 0.60, 0.64, 1.0};
    if (mat.find("Paper") != std::string_view::npos) return {0.88, 0.85, 0.76, 1.0};
    return {0.65, 0.70, 0.76, 1.0};
}

void append_box_to_primitive(
    GlbPrimitive& p,
    btk::core::Vec3d lo,
    btk::core::Vec3d hi,
    double min_thickness = 0.12) {
    if (lo.x > hi.x) std::swap(lo.x, hi.x);
    if (lo.y > hi.y) std::swap(lo.y, hi.y);
    if (lo.z > hi.z) std::swap(lo.z, hi.z);
    if (hi.x - lo.x < min_thickness) {
        const double mx = 0.5 * (lo.x + hi.x);
        lo.x = mx - 0.5 * min_thickness;
        hi.x = mx + 0.5 * min_thickness;
    }
    if (hi.y - lo.y < min_thickness) {
        const double my = 0.5 * (lo.y + hi.y);
        lo.y = my - 0.5 * min_thickness;
        hi.y = my + 0.5 * min_thickness;
    }
    if (hi.z - lo.z < min_thickness) {
        const double mz = 0.5 * (lo.z + hi.z);
        lo.z = mz - 0.5 * min_thickness;
        hi.z = mz + 0.5 * min_thickness;
    }

    // Virtools LH (x, y, z) -> glTF RH (x, y, -z) with 24 unshared face vertices
    // (4 per face with crisp orthogonal outward normals and RH CCW winding).
    const float x0 = static_cast<float>(lo.x), y0 = static_cast<float>(lo.y), z0 = static_cast<float>(-hi.z);
    const float x1 = static_cast<float>(hi.x), y1 = static_cast<float>(hi.y), z1 = static_cast<float>(-lo.z);
    struct Face {
        float nx, ny, nz;
        float v[4][3];
    };
    const Face faces[6] = {
        { 0.0f, -1.0f,  0.0f, {{x0, y0, z0}, {x1, y0, z0}, {x1, y0, z1}, {x0, y0, z1}}}, // -Y
        { 0.0f,  1.0f,  0.0f, {{x0, y1, z0}, {x0, y1, z1}, {x1, y1, z1}, {x1, y1, z0}}}, // +Y
        { 0.0f,  0.0f, -1.0f, {{x0, y0, z0}, {x0, y1, z0}, {x1, y1, z0}, {x1, y0, z0}}}, // -Z
        { 0.0f,  0.0f,  1.0f, {{x1, y0, z1}, {x1, y1, z1}, {x0, y1, z1}, {x0, y0, z1}}}, // +Z
        { 1.0f,  0.0f,  0.0f, {{x1, y0, z0}, {x1, y1, z0}, {x1, y1, z1}, {x1, y0, z1}}}, // +X
        {-1.0f,  0.0f,  0.0f, {{x0, y0, z1}, {x0, y1, z1}, {x0, y1, z0}, {x0, y0, z0}}}, // -X
    };
    for (const auto& f : faces) {
        const uint32_t base = static_cast<uint32_t>(p.positions.size() / 3);
        for (int i = 0; i < 4; ++i) {
            p.positions.push_back(f.v[i][0]);
            p.positions.push_back(f.v[i][1]);
            p.positions.push_back(f.v[i][2]);
            p.normals.push_back(f.nx);
            p.normals.push_back(f.ny);
            p.normals.push_back(f.nz);
        }
        p.indices.push_back(base + 0);
        p.indices.push_back(base + 1);
        p.indices.push_back(base + 2);
        p.indices.push_back(base + 0);
        p.indices.push_back(base + 2);
        p.indices.push_back(base + 3);
    }
}

void append_octahedron_to_primitive(
    GlbPrimitive& p,
    const btk::core::Vec3d& center_vt,
    double radius,
    double height) {
    // Convert Virtools LH (x, y, z) -> glTF RH (x, y, -z)
    const float cx = static_cast<float>(center_vt.x);
    const float cy = static_cast<float>(center_vt.y);
    const float cz = static_cast<float>(-center_vt.z);
    const float r = static_cast<float>(radius);
    const float h = static_cast<float>(height);
    const float mid_y = cy + 0.5f * h;

    const std::array<float, 3> top{cx, cy + h, cz};
    const std::array<float, 3> bot{cx, cy, cz};
    const std::array<std::array<float, 3>, 4> ring{{
        {cx + r, mid_y, cz},
        {cx, mid_y, cz - r},
        {cx - r, mid_y, cz},
        {cx, mid_y, cz + r},
    }};

    auto emit_tri = [&](const std::array<float, 3>& a,
                        const std::array<float, 3>& b,
                        const std::array<float, 3>& c) {
        const float ux = b[0] - a[0], uy = b[1] - a[1], uz = b[2] - a[2];
        const float vx = c[0] - a[0], vy = c[1] - a[1], vz = c[2] - a[2];
        float nx = uy * vz - uz * vy;
        float ny = uz * vx - ux * vz;
        float nz = ux * vy - uy * vx;
        const float len = std::sqrt(nx * nx + ny * ny + nz * nz);
        if (len > 1e-6f) {
            nx /= len; ny /= len; nz /= len;
        } else {
            nx = 0.0f; ny = 1.0f; nz = 0.0f;
        }
        const uint32_t base = static_cast<uint32_t>(p.positions.size() / 3);
        for (const auto& pt : {a, b, c}) {
            p.positions.push_back(pt[0]);
            p.positions.push_back(pt[1]);
            p.positions.push_back(pt[2]);
            p.normals.push_back(nx);
            p.normals.push_back(ny);
            p.normals.push_back(nz);
        }
        p.indices.push_back(base + 0);
        p.indices.push_back(base + 1);
        p.indices.push_back(base + 2);
    };

    for (int i = 0; i < 4; ++i) {
        const auto& p0 = ring[static_cast<std::size_t>(i)];
        const auto& p1 = ring[static_cast<std::size_t>((i + 1) % 4)];
        emit_tri(top, p0, p1);
        emit_tri(bot, p1, p0);
    }
}

void append_trace_ribbon_to_primitive(
    GlbPrimitive& p,
    const std::vector<btk::core::Vec3d>& points_vt,
    double half_width = 0.45,
    double y_offset = 0.35) {
    if (points_vt.size() < 2) return;
    for (std::size_t i = 0; i + 1 < points_vt.size(); ++i) {
        const auto& a = points_vt[i];
        const auto& b = points_vt[i + 1];
        const double dx = b.x - a.x;
        const double dz = b.z - a.z;
        const double horiz = std::hypot(dx, dz);
        double sx = half_width, sz = 0.0;
        if (horiz > 1e-6) {
            sx = (-dz / horiz) * half_width;
            sz = (dx / horiz) * half_width;
        }
        // Virtools LH -> glTF RH (x, y, -z) with upward +Y normal and CCW winding (0, 2, 1), (0, 3, 2)
        const float pts[4][3] = {
            {static_cast<float>(a.x - sx), static_cast<float>(a.y + y_offset), static_cast<float>(-(a.z - sz))},
            {static_cast<float>(a.x + sx), static_cast<float>(a.y + y_offset), static_cast<float>(-(a.z + sz))},
            {static_cast<float>(b.x + sx), static_cast<float>(b.y + y_offset), static_cast<float>(-(b.z + sz))},
            {static_cast<float>(b.x - sx), static_cast<float>(b.y + y_offset), static_cast<float>(-(b.z - sz))},
        };
        const uint32_t base = static_cast<uint32_t>(p.positions.size() / 3);
        for (int k = 0; k < 4; ++k) {
            p.positions.push_back(pts[k][0]);
            p.positions.push_back(pts[k][1]);
            p.positions.push_back(pts[k][2]);
            p.normals.push_back(0.0f);
            p.normals.push_back(1.0f);
            p.normals.push_back(0.0f);
        }
        p.indices.push_back(base + 0);
        p.indices.push_back(base + 2);
        p.indices.push_back(base + 1);
        p.indices.push_back(base + 0);
        p.indices.push_back(base + 3);
        p.indices.push_back(base + 2);
    }
}

struct BoxAabb {
    btk::core::Vec3d lo{};
    btk::core::Vec3d hi{};
};

std::optional<BoxAabb> parse_box6(yyjson_val* v) {
    if (!v || !yyjson_is_arr(v) || yyjson_arr_size(v) != 6) return std::nullopt;
    double vals[6]{};
    for (std::size_t i = 0; i < 6; ++i) {
        yyjson_val* elem = yyjson_arr_get(v, i);
        if (!yyjson_is_num(elem)) return std::nullopt;
        vals[i] = yyjson_get_num(elem);
        if (!std::isfinite(vals[i])) return std::nullopt;
    }
    return BoxAabb{
        {std::min(vals[0], vals[1]), std::min(vals[2], vals[3]), std::min(vals[4], vals[5])},
        {std::max(vals[0], vals[1]), std::max(vals[2], vals[3]), std::max(vals[4], vals[5])},
    };
}

struct DiagLayerSpec {
    std::string node_name;
    std::array<double, 4> color{0.7, 0.75, 0.8, 1.0};
    bool double_sided = true;
    double ribbon_half_width = 0.45;
    double y_offset = 0.35;
};

std::map<std::string, DiagLayerSpec> load_diag_layer_specs() {
    std::map<std::string, DiagLayerSpec> out{
        {"death_zones", {"DIAG_DeathZones", {0.95, 0.15, 0.15, 0.28}, true, 0.45, 0.35}},
        {"passages", {"DIAG_Passages", {0.15, 0.80, 0.95, 0.25}, true, 0.45, 0.35}},
        {"markers", {"DIAG_Markers", {1.0, 0.82, 0.15, 0.85}, true, 0.45, 0.35}},
        {"anchors", {"DIAG_Anchors", {0.85, 0.25, 0.95, 0.85}, true, 0.45, 0.35}},
        {"shadow_chunks", {"DIAG_ShadowChunks", {0.25, 0.85, 0.35, 0.22}, true, 0.45, 0.35}},
        {"trace", {"DIAG_Trace", {1.0, 0.45, 0.05, 0.95}, true, 0.45, 0.35}},
    };
    try {
        auto doc = btk::core::load_spec("gltf_rules");
        yyjson_val* dl = yyjson_obj_get(doc.root(), "diagnostic_layers");
        yyjson_val* layers = dl ? yyjson_obj_get(dl, "layers") : nullptr;
        if (layers && yyjson_is_obj(layers)) {
            std::size_t idx = 0, mx = 0;
            yyjson_val* k = nullptr;
            yyjson_val* v = nullptr;
            yyjson_obj_foreach(layers, idx, mx, k, v) {
                if (!yyjson_is_obj(v)) continue;
                std::string key(yyjson_get_str(k), yyjson_get_len(k));
                auto& spec = out[key];
                if (auto nn = btk::core::json_str(v, "node_name"); nn.has_value()) {
                    spec.node_name = std::string(*nn);
                }
                if (yyjson_val* col = yyjson_obj_get(v, "color");
                    col && yyjson_is_arr(col) && yyjson_arr_size(col) >= 4) {
                    for (std::size_t c = 0; c < 4; ++c) {
                        spec.color[c] = yyjson_get_num(yyjson_arr_get(col, c));
                    }
                }
                if (auto ds = btk::core::json_bool(v, "double_sided"); ds.has_value()) {
                    spec.double_sided = *ds;
                }
                if (auto hw = btk::core::json_num(v, "ribbon_half_width"); hw.has_value()) {
                    spec.ribbon_half_width = *hw;
                }
                if (auto yo = btk::core::json_num(v, "y_offset"); yo.has_value()) {
                    spec.y_offset = *yo;
                }
            }
        }
    } catch (...) {
    }
    return out;
}

std::size_t write_glb_file(
    const std::filesystem::path& out_path,
    const std::vector<GlbNodeMesh>& node_meshes,
    const std::vector<EncodedTexture>& textures) {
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
    yyjson_mut_val* jimages = yyjson_mut_arr(jdoc.get());
    yyjson_mut_val* jtextures = yyjson_mut_arr(jdoc.get());

    auto pad4 = [&]() {
        while (bin.size() % 4 != 0) bin.push_back(0);
    };

    auto append_bv = [&](const void* data, std::size_t byte_len, int target) -> std::size_t {
        pad4();
        const std::size_t off = bin.size();
        bin.resize(off + byte_len);
        if (byte_len > 0) std::memcpy(bin.data() + off, data, byte_len);
        const std::size_t bv_idx = yyjson_mut_arr_size(bvs);
        yyjson_mut_val* bv = yyjson_mut_obj(jdoc.get());
        yyjson_mut_obj_add_int(jdoc.get(), bv, "buffer", 0);
        yyjson_mut_obj_add_uint(jdoc.get(), bv, "byteOffset", off);
        yyjson_mut_obj_add_uint(jdoc.get(), bv, "byteLength", byte_len);
        if (target != 0) yyjson_mut_obj_add_int(jdoc.get(), bv, "target", target);
        yyjson_mut_arr_append(bvs, bv);
        return bv_idx;
    };

    // Embed PNG textures first so material indices stay clean.
    for (std::size_t ti = 0; ti < textures.size(); ++ti) {
        const auto& tex = textures[ti];
        const std::size_t img_bv = append_bv(tex.png_bytes.data(), tex.png_bytes.size(), 0);
        const std::size_t img_idx = yyjson_mut_arr_size(jimages);
        yyjson_mut_val* img = yyjson_mut_obj(jdoc.get());
        yyjson_mut_obj_add_uint(jdoc.get(), img, "bufferView", img_bv);
        yyjson_mut_obj_add_str(jdoc.get(), img, "mimeType", "image/png");
        if (!tex.name.empty()) yyjson_mut_obj_add_strcpy(jdoc.get(), img, "name", tex.name.c_str());
        yyjson_mut_arr_append(jimages, img);

        yyjson_mut_val* jtex = yyjson_mut_obj(jdoc.get());
        yyjson_mut_obj_add_uint(jdoc.get(), jtex, "sampler", 0);
        yyjson_mut_obj_add_uint(jdoc.get(), jtex, "source", img_idx);
        yyjson_mut_arr_append(jtextures, jtex);
    }

    // Deduplicate materials.
    struct MatKey {
        std::string name;
        std::array<int64_t, 4> base_q{};
        std::array<int64_t, 3> em_q{};
        int64_t met_q = 0;
        int64_t rough_q = 0;
        bool blend = false;
        bool double_sided = false;
        int tex_idx = -1;
        bool operator<(const MatKey& o) const noexcept {
            return std::tie(name, base_q, em_q, met_q, rough_q, blend, double_sided, tex_idx) <
                   std::tie(o.name, o.base_q, o.em_q, o.met_q, o.rough_q, o.blend, o.double_sided, o.tex_idx);
        }
    };
    std::map<MatKey, std::size_t> mat_cache;

    auto get_or_add_material = [&](const GlbMaterialDef& md) -> std::size_t {
        auto q = [](double v) -> int64_t { return static_cast<int64_t>(std::llround(v * 10000.0)); };
        MatKey key{
            md.name,
            {q(md.base_color[0]), q(md.base_color[1]), q(md.base_color[2]), q(md.base_color[3])},
            {q(md.emissive[0]), q(md.emissive[1]), q(md.emissive[2])},
            q(md.metallic),
            q(md.roughness),
            md.blend,
            md.double_sided,
            md.texture_index,
        };
        if (auto it = mat_cache.find(key); it != mat_cache.end()) return it->second;

        const std::size_t mat_idx = yyjson_mut_arr_size(mats);
        yyjson_mut_val* mat = yyjson_mut_obj(jdoc.get());
        yyjson_mut_obj_add_strcpy(jdoc.get(), mat, "name", md.name.c_str());
        yyjson_mut_val* pbr = yyjson_mut_obj(jdoc.get());
        yyjson_mut_val* col = yyjson_mut_arr(jdoc.get());
        for (double c : md.base_color) yyjson_mut_arr_add_real(jdoc.get(), col, c);
        yyjson_mut_obj_add_val(jdoc.get(), pbr, "baseColorFactor", col);
        if (md.texture_index >= 0) {
            yyjson_mut_val* bct = yyjson_mut_obj(jdoc.get());
            yyjson_mut_obj_add_int(jdoc.get(), bct, "index", md.texture_index);
            yyjson_mut_obj_add_val(jdoc.get(), pbr, "baseColorTexture", bct);
        }
        yyjson_mut_obj_add_real(jdoc.get(), pbr, "metallicFactor", md.metallic);
        yyjson_mut_obj_add_real(jdoc.get(), pbr, "roughnessFactor", md.roughness);
        yyjson_mut_obj_add_val(jdoc.get(), mat, "pbrMetallicRoughness", pbr);

        if (md.emissive[0] > 1e-5 || md.emissive[1] > 1e-5 || md.emissive[2] > 1e-5) {
            yyjson_mut_val* em = yyjson_mut_arr(jdoc.get());
            for (double e : md.emissive) yyjson_mut_arr_add_real(jdoc.get(), em, e);
            yyjson_mut_obj_add_val(jdoc.get(), mat, "emissiveFactor", em);
        }
        if (md.blend || md.base_color[3] < 0.999) {
            yyjson_mut_obj_add_str(jdoc.get(), mat, "alphaMode", "BLEND");
        }
        if (md.double_sided) {
            yyjson_mut_obj_add_bool(jdoc.get(), mat, "doubleSided", true);
        }
        yyjson_mut_arr_append(mats, mat);
        mat_cache[key] = mat_idx;
        return mat_idx;
    };

    for (const auto& nm : node_meshes) {
        yyjson_mut_val* prims = yyjson_mut_arr(jdoc.get());
        for (const auto& prim_in : nm.primitives) {
            if (prim_in.positions.empty() || prim_in.indices.empty()) continue;

            const std::size_t mat_idx = get_or_add_material(prim_in.material);

            // POSITION
            const std::size_t pos_bv = append_bv(
                prim_in.positions.data(), prim_in.positions.size() * sizeof(float), 34962);
            float pmin[3] = {1e30f, 1e30f, 1e30f};
            float pmax[3] = {-1e30f, -1e30f, -1e30f};
            for (std::size_t i = 0; i + 2 < prim_in.positions.size(); i += 3) {
                for (int k = 0; k < 3; ++k) {
                    pmin[k] = std::min(pmin[k], prim_in.positions[i + k]);
                    pmax[k] = std::max(pmax[k], prim_in.positions[i + k]);
                }
            }
            const std::size_t pos_acc = yyjson_mut_arr_size(accs);
            {
                yyjson_mut_val* ac = yyjson_mut_obj(jdoc.get());
                yyjson_mut_obj_add_uint(jdoc.get(), ac, "bufferView", pos_bv);
                yyjson_mut_obj_add_int(jdoc.get(), ac, "componentType", 5126); // FLOAT
                yyjson_mut_obj_add_uint(jdoc.get(), ac, "count", prim_in.positions.size() / 3);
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

            // NORMAL
            const std::size_t norm_bv = append_bv(
                prim_in.normals.data(), prim_in.normals.size() * sizeof(float), 34962);
            const std::size_t norm_acc = yyjson_mut_arr_size(accs);
            {
                yyjson_mut_val* ac = yyjson_mut_obj(jdoc.get());
                yyjson_mut_obj_add_uint(jdoc.get(), ac, "bufferView", norm_bv);
                yyjson_mut_obj_add_int(jdoc.get(), ac, "componentType", 5126); // FLOAT
                yyjson_mut_obj_add_uint(jdoc.get(), ac, "count", prim_in.normals.size() / 3);
                yyjson_mut_obj_add_str(jdoc.get(), ac, "type", "VEC3");
                yyjson_mut_arr_append(accs, ac);
            }

            // TEXCOORD_0 (if present)
            std::optional<std::size_t> uv_acc;
            if (!prim_in.uvs.empty() && prim_in.uvs.size() / 2 == prim_in.positions.size() / 3) {
                const std::size_t uv_bv = append_bv(
                    prim_in.uvs.data(), prim_in.uvs.size() * sizeof(float), 34962);
                uv_acc = yyjson_mut_arr_size(accs);
                yyjson_mut_val* ac = yyjson_mut_obj(jdoc.get());
                yyjson_mut_obj_add_uint(jdoc.get(), ac, "bufferView", uv_bv);
                yyjson_mut_obj_add_int(jdoc.get(), ac, "componentType", 5126); // FLOAT
                yyjson_mut_obj_add_uint(jdoc.get(), ac, "count", prim_in.uvs.size() / 2);
                yyjson_mut_obj_add_str(jdoc.get(), ac, "type", "VEC2");
                yyjson_mut_arr_append(accs, ac);
            }

            // INDICES
            const std::size_t idx_bv = append_bv(
                prim_in.indices.data(), prim_in.indices.size() * sizeof(uint32_t), 34963);
            const std::size_t idx_acc = yyjson_mut_arr_size(accs);
            {
                yyjson_mut_val* ac = yyjson_mut_obj(jdoc.get());
                yyjson_mut_obj_add_uint(jdoc.get(), ac, "bufferView", idx_bv);
                yyjson_mut_obj_add_int(jdoc.get(), ac, "componentType", 5125); // UNSIGNED_INT
                yyjson_mut_obj_add_uint(jdoc.get(), ac, "count", prim_in.indices.size());
                yyjson_mut_obj_add_str(jdoc.get(), ac, "type", "SCALAR");
                yyjson_mut_arr_append(accs, ac);
            }

            yyjson_mut_val* prim = yyjson_mut_obj(jdoc.get());
            yyjson_mut_val* attrs = yyjson_mut_obj(jdoc.get());
            yyjson_mut_obj_add_uint(jdoc.get(), attrs, "POSITION", pos_acc);
            yyjson_mut_obj_add_uint(jdoc.get(), attrs, "NORMAL", norm_acc);
            if (uv_acc.has_value()) {
                yyjson_mut_obj_add_uint(jdoc.get(), attrs, "TEXCOORD_0", *uv_acc);
            }
            yyjson_mut_obj_add_val(jdoc.get(), prim, "attributes", attrs);
            yyjson_mut_obj_add_uint(jdoc.get(), prim, "indices", idx_acc);
            yyjson_mut_obj_add_uint(jdoc.get(), prim, "material", mat_idx);
            yyjson_mut_obj_add_int(jdoc.get(), prim, "mode", 4);
            yyjson_mut_arr_append(prims, prim);
        }
        if (yyjson_mut_arr_size(prims) == 0) continue;

        const std::size_t mesh_idx = yyjson_mut_arr_size(jmeshes);
        yyjson_mut_val* jm = yyjson_mut_obj(jdoc.get());
        yyjson_mut_obj_add_strcpy(jdoc.get(), jm, "name", (nm.name + "_Mesh").c_str());
        yyjson_mut_obj_add_val(jdoc.get(), jm, "primitives", prims);
        yyjson_mut_arr_append(jmeshes, jm);

        const std::size_t node_idx = yyjson_mut_arr_size(nodes);
        yyjson_mut_val* nd = yyjson_mut_obj(jdoc.get());
        yyjson_mut_obj_add_strcpy(jdoc.get(), nd, "name", nm.name.c_str());
        yyjson_mut_obj_add_uint(jdoc.get(), nd, "mesh", mesh_idx);
        if (nm.diagnostic_layer.has_value()) {
            yyjson_mut_val* ex = yyjson_mut_obj(jdoc.get());
            yyjson_mut_obj_add_strcpy(jdoc.get(), ex, "ballance_diagnostic_layer", nm.diagnostic_layer->c_str());
            yyjson_mut_obj_add_val(jdoc.get(), nd, "extras", ex);
        }
        yyjson_mut_arr_append(nodes, nd);
        yyjson_mut_arr_add_uint(jdoc.get(), scene_nodes, node_idx);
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
    if (yyjson_mut_arr_size(nodes) > 0) yyjson_mut_obj_add_val(jdoc.get(), root, "nodes", nodes);
    if (yyjson_mut_arr_size(jmeshes) > 0) yyjson_mut_obj_add_val(jdoc.get(), root, "meshes", jmeshes);
    if (yyjson_mut_arr_size(mats) > 0) yyjson_mut_obj_add_val(jdoc.get(), root, "materials", mats);
    if (yyjson_mut_arr_size(jtextures) > 0) {
        yyjson_mut_val* samplers = yyjson_mut_arr(jdoc.get());
        yyjson_mut_val* samp0 = yyjson_mut_obj(jdoc.get());
        yyjson_mut_obj_add_int(jdoc.get(), samp0, "magFilter", 9729);  // LINEAR
        yyjson_mut_obj_add_int(jdoc.get(), samp0, "minFilter", 9987);  // LINEAR_MIPMAP_LINEAR
        yyjson_mut_obj_add_int(jdoc.get(), samp0, "wrapS", 10497);     // REPEAT
        yyjson_mut_obj_add_int(jdoc.get(), samp0, "wrapT", 10497);     // REPEAT
        yyjson_mut_arr_append(samplers, samp0);
        yyjson_mut_obj_add_val(jdoc.get(), root, "samplers", samplers);
        yyjson_mut_obj_add_val(jdoc.get(), root, "textures", jtextures);
        yyjson_mut_obj_add_val(jdoc.get(), root, "images", jimages);
    }
    if (yyjson_mut_arr_size(accs) > 0) yyjson_mut_obj_add_val(jdoc.get(), root, "accessors", accs);
    if (yyjson_mut_arr_size(bvs) > 0) yyjson_mut_obj_add_val(jdoc.get(), root, "bufferViews", bvs);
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
    return yyjson_mut_arr_size(nodes);
}

} // namespace

DiagnosticExportReport export_diagnostic_glb(
    const std::vector<btk::extract::SceneObject>& scene,
    const std::filesystem::path& out_glb,
    const DiagnosticExportOptions& opts) {
    const auto presets = load_material_presets(opts.project_dir);
    const auto layer_specs = load_diag_layer_specs();
    TextureLibrary tex_lib(opts);

    std::vector<GlbNodeMesh> node_meshes;
    DiagnosticExportReport rep;
    rep.glb_path = out_glb;

    // 1. Real scene geometry: per-object mesh + per-material primitives + UVs + PBR/PNG textures
    //    (Virtools LH (x, y, z) -> glTF RH (x, y, -z) with flipped triangle winding (i0, i2, i1))
    for (const auto& obj : scene) {
        if (!obj.visible || obj.packed.empty()) continue;
        const auto& pos = obj.packed.positions;
        const std::size_t n_tris = pos.size() / 9;
        if (n_tris == 0) continue;
        const bool has_norm = obj.packed.normals.size() == pos.size();
        const bool has_uv = obj.packed.uvs.size() == n_tris * 6;

        std::vector<std::string> mat_order;
        std::map<std::string, std::vector<std::size_t>> tris_by_mat;
        for (std::size_t t = 0; t < n_tris; ++t) {
            std::string mat_name;
            if (t < obj.packed.tri_material_id.size()) {
                auto mit = obj.packed.material_names_by_id.find(obj.packed.tri_material_id[t]);
                if (mit != obj.packed.material_names_by_id.end()) mat_name = mit->second;
            }
            auto it = tris_by_mat.find(mat_name);
            if (it == tris_by_mat.end()) {
                mat_order.push_back(mat_name);
                it = tris_by_mat.emplace(mat_name, std::vector<std::size_t>{}).first;
            }
            it->second.push_back(t);
        }

        GlbNodeMesh node;
        node.name = obj.name.empty() ? std::string("Object") : obj.name;

        for (const auto& mat_name : mat_order) {
            const auto& tri_indices = tris_by_mat.at(mat_name);
            GlbPrimitive prim;
            prim.positions.reserve(tri_indices.size() * 9);
            prim.normals.reserve(tri_indices.size() * 9);
            prim.uvs.reserve(tri_indices.size() * 6);
            prim.indices.reserve(tri_indices.size() * 3);

            for (std::size_t t : tri_indices) {
                const uint32_t base = static_cast<uint32_t>(prim.positions.size() / 3);
                const float* p = pos.data() + t * 9;
                const float p_rh[9] = {
                    p[0], p[1], -p[2],
                    p[3], p[4], -p[5],
                    p[6], p[7], -p[8],
                };
                prim.positions.insert(prim.positions.end(), p_rh, p_rh + 9);

                bool tri_has_norm = false;
                if (has_norm) {
                    const float* n = obj.packed.normals.data() + t * 9;
                    for (int k = 0; k < 9; ++k) {
                        if (std::abs(n[k]) > 1e-7f) {
                            tri_has_norm = true;
                            break;
                        }
                    }
                    if (tri_has_norm) {
                        for (int c = 0; c < 3; ++c) {
                            prim.normals.push_back(n[c * 3 + 0]);
                            prim.normals.push_back(n[c * 3 + 1]);
                            prim.normals.push_back(-n[c * 3 + 2]);
                        }
                    }
                }
                if (!tri_has_norm) {
                    // Flipped winding (0, 2, 1) in glTF RH
                    const float ux = p_rh[6] - p_rh[0], uy = p_rh[7] - p_rh[1], uz = p_rh[8] - p_rh[2];
                    const float vx = p_rh[3] - p_rh[0], vy = p_rh[4] - p_rh[1], vz = p_rh[5] - p_rh[2];
                    float nx = uy * vz - uz * vy;
                    float ny = uz * vx - ux * vz;
                    float nz = ux * vy - uy * vx;
                    const float len = std::sqrt(nx * nx + ny * ny + nz * nz);
                    if (len > 1e-6f) {
                        nx /= len; ny /= len; nz /= len;
                    } else {
                        nx = 0.0f; ny = 1.0f; nz = 0.0f;
                    }
                    for (int c = 0; c < 3; ++c) {
                        prim.normals.push_back(nx);
                        prim.normals.push_back(ny);
                        prim.normals.push_back(nz);
                    }
                }

                if (has_uv) {
                    const float* uv = obj.packed.uvs.data() + t * 6;
                    prim.uvs.insert(prim.uvs.end(), uv, uv + 6);
                } else {
                    for (int k = 0; k < 6; ++k) prim.uvs.push_back(0.0f);
                }

                prim.indices.push_back(base + 0);
                prim.indices.push_back(base + 2);
                prim.indices.push_back(base + 1);
            }

            GlbMaterialDef& md = prim.material;
            md.name = mat_name.empty() ? ("mat_" + node.name) : mat_name;
            std::string tex_file;
            if (!mat_name.empty()) {
                if (auto pit = presets.find(mat_name); pit != presets.end()) {
                    const auto& pr = pit->second;
                    md.base_color = pr.diffuse;
                    md.emissive = pr.emissive;
                    md.roughness = pr.roughness;
                    md.blend = pr.blend;
                    md.double_sided = pr.double_sided;
                    tex_file = pr.texture_file;
                } else {
                    md.base_color = fallback_rgba_of_obj(obj, mat_name);
                }
                if (is_see_through_material(mat_name)) md.blend = true;
                const auto [tex_idx, tex_alpha] = tex_lib.resolve(mat_name, tex_file);
                if (tex_idx >= 0) {
                    md.texture_index = tex_idx;
                    if (tex_alpha) md.blend = true;
                    if (presets.find(mat_name) == presets.end()) {
                        md.base_color = {1.0, 1.0, 1.0, 1.0};
                    }
                }
            } else {
                md.base_color = fallback_rgba_of_obj(obj, "");
            }

            rep.triangle_count += prim.indices.size() / 3;
            node.primitives.push_back(std::move(prim));
        }

        if (!node.primitives.empty()) {
            node_meshes.push_back(std::move(node));
        }
    }

    auto make_diag_node = [&](const std::string& layer_key, GlbPrimitive&& prim) {
        const auto& spec = layer_specs.at(layer_key);
        prim.material.name = spec.node_name + "_Mat";
        prim.material.base_color = spec.color;
        prim.material.metallic = 0.0;
        prim.material.roughness = 0.9;
        prim.material.blend = (spec.color[3] < 0.999);
        prim.material.double_sided = spec.double_sided;
        rep.emitted_layers.push_back(layer_key);
        rep.triangle_count += prim.indices.size() / 3;
        GlbNodeMesh nm;
        nm.name = spec.node_name;
        nm.diagnostic_layer = layer_key;
        nm.primitives.push_back(std::move(prim));
        node_meshes.push_back(std::move(nm));
    };

    // 2. Diagnostic layers
    if (opts.layers.contains("death_zones")) {
        GlbPrimitive dz;
        if (opts.project_dir.has_value()) {
            const auto dz_path = *opts.project_dir / "death_zones.json";
            if (std::filesystem::is_regular_file(dz_path)) {
                try {
                    auto doc = btk::core::JsonDoc::parse_file(dz_path);
                    yyjson_val* boxes = yyjson_obj_get(doc.root(), "boxes");
                    if (yyjson_is_arr(boxes)) {
                        std::size_t i = 0, m = 0;
                        yyjson_val* item = nullptr;
                        yyjson_arr_foreach(boxes, i, m, item) {
                            if (auto box = parse_box6(item); box.has_value()) {
                                append_box_to_primitive(dz, box->lo, box->hi);
                            }
                        }
                    }
                } catch (...) {
                }
            }
        }
        if (dz.indices.empty()) {
            for (const auto& obj : scene) {
                if (obj.has_group("DepthTestCubes") && !obj.packed.empty()) {
                    append_box_to_primitive(dz, obj.packed.bbox_min, obj.packed.bbox_max);
                }
            }
        }
        if (!dz.indices.empty()) make_diag_node("death_zones", std::move(dz));
    }

    if (opts.layers.contains("passages")) {
        std::optional<std::filesystem::path> sc_path = opts.passages_json;
        if (!sc_path.has_value() && opts.project_dir.has_value()) {
            sc_path = *opts.project_dir / "spatial_constraints.json";
        }
        if (sc_path.has_value() && std::filesystem::is_regular_file(*sc_path)) {
            GlbPrimitive pg;
            try {
                auto doc = btk::core::JsonDoc::parse_file(*sc_path);
                yyjson_val* root = doc.root();
                if (yyjson_is_obj(root)) {
                    yyjson_val* occ = yyjson_obj_get(root, "occupancy");
                    if (yyjson_is_arr(occ)) {
                        std::size_t i = 0, m = 0;
                        yyjson_val* item = nullptr;
                        yyjson_arr_foreach(occ, i, m, item) {
                            if (!yyjson_is_obj(item)) continue;
                            auto kind = btk::core::json_str(item, "kind");
                            if (!kind.has_value()) continue;
                            if (*kind != "floor passage" && *kind != "landing clearance") continue;
                            if (auto box = parse_box6(yyjson_obj_get(item, "box")); box.has_value()) {
                                append_box_to_primitive(pg, box->lo, box->hi);
                            }
                        }
                    }
                }
                if (pg.indices.empty()) {
                    yyjson_val* arr = yyjson_is_arr(root) ? root : yyjson_obj_get(root, "passages");
                    if (!arr && yyjson_is_obj(root)) arr = yyjson_obj_get(root, "points");
                    if (yyjson_is_arr(arr)) {
                        auto read_pt = [](yyjson_val* v) -> std::optional<btk::core::Vec3d> {
                            if (yyjson_is_arr(v) && yyjson_arr_size(v) >= 3) {
                                return btk::core::Vec3d{
                                    yyjson_get_num(yyjson_arr_get(v, 0)),
                                    yyjson_get_num(yyjson_arr_get(v, 1)),
                                    yyjson_get_num(yyjson_arr_get(v, 2))};
                            }
                            if (yyjson_is_obj(v)) {
                                if (yyjson_val* at = yyjson_obj_get(v, "at");
                                    yyjson_is_arr(at) && yyjson_arr_size(at) >= 3) {
                                    return btk::core::Vec3d{
                                        yyjson_get_num(yyjson_arr_get(at, 0)),
                                        yyjson_get_num(yyjson_arr_get(at, 1)),
                                        yyjson_get_num(yyjson_arr_get(at, 2))};
                                }
                                if (yyjson_val* xv = yyjson_obj_get(v, "x")) {
                                    return btk::core::Vec3d{
                                        yyjson_get_num(xv),
                                        yyjson_get_num(yyjson_obj_get(v, "y")),
                                        yyjson_get_num(yyjson_obj_get(v, "z"))};
                                }
                            }
                            return std::nullopt;
                        };
                        std::size_t idx = 0, mx = 0;
                        yyjson_val* item = nullptr;
                        yyjson_arr_foreach(arr, idx, mx, item) {
                            if (yyjson_is_obj(item)) {
                                if (auto box = parse_box6(yyjson_obj_get(item, "box")); box.has_value()) {
                                    append_box_to_primitive(pg, box->lo, box->hi);
                                    continue;
                                }
                            }
                            if (auto pt = read_pt(item); pt.has_value()) {
                                append_box_to_primitive(
                                    pg, {pt->x - 1.2, pt->y, pt->z - 1.2}, {pt->x + 1.2, pt->y + 2.4, pt->z + 1.2});
                            } else if (yyjson_is_obj(item)) {
                                if (yyjson_val* pts = yyjson_obj_get(item, "points"); yyjson_is_arr(pts)) {
                                    std::size_t pi = 0, pm = 0;
                                    yyjson_val* pv = nullptr;
                                    yyjson_arr_foreach(pts, pi, pm, pv) {
                                        if (auto pt2 = read_pt(pv); pt2.has_value()) {
                                            append_box_to_primitive(
                                                pg,
                                                {pt2->x - 1.0, pt2->y, pt2->z - 1.0},
                                                {pt2->x + 1.0, pt2->y + 2.0, pt2->z + 1.0});
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            } catch (...) {
            }
            if (!pg.indices.empty()) make_diag_node("passages", std::move(pg));
        }
    }

    if (opts.layers.contains("markers")) {
        GlbPrimitive mk;
        for (const auto& obj : scene) {
            const bool is_mark =
                obj.name.starts_with("PS_") || obj.name.starts_with("PC_") ||
                obj.name.starts_with("PR_") || obj.name.starts_with("PE_") ||
                obj.has_group("PS_Levelstart") || obj.has_group("PC_Checkpoints") ||
                obj.has_group("PE_Levelende") ||
                btk::game::mechanism_of(obj.name, obj.groups).has_value();
            if (is_mark) {
                append_octahedron_to_primitive(mk, obj.at, 1.4, 2.8);
            }
        }
        if (!mk.indices.empty()) make_diag_node("markers", std::move(mk));
    }

    if (opts.layers.contains("anchors")) {
        std::optional<std::filesystem::path> an_path = opts.anchors_json;
        if (!an_path.has_value() && opts.project_dir.has_value()) {
            an_path = *opts.project_dir / "gltf_anchors.json";
        }
        if (an_path.has_value() && std::filesystem::is_regular_file(*an_path)) {
            GlbPrimitive an;
            try {
                auto doc = btk::core::JsonDoc::parse_file(*an_path);
                yyjson_val* root = doc.root();
                auto emit_anchor_val = [&](yyjson_val* v) {
                    auto read_pos = [](yyjson_val* arr) -> std::optional<btk::core::Vec3d> {
                        if (!yyjson_is_arr(arr) || yyjson_arr_size(arr) < 3) return std::nullopt;
                        const double x = yyjson_get_num(yyjson_arr_get(arr, 0));
                        const double y = yyjson_get_num(yyjson_arr_get(arr, 1));
                        const double z = yyjson_get_num(yyjson_arr_get(arr, 2));
                        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) return std::nullopt;
                        return btk::core::Vec3d{x, y, z};
                    };
                    if (auto pt = read_pos(v); pt.has_value()) {
                        append_octahedron_to_primitive(an, *pt, 1.2, 2.4);
                    } else if (yyjson_is_obj(v)) {
                        yyjson_val* pos = yyjson_obj_get(v, "position");
                        if (!pos) pos = yyjson_obj_get(v, "at");
                        if (pos) {
                            if (auto pt2 = read_pos(pos); pt2.has_value()) {
                                append_octahedron_to_primitive(an, *pt2, 1.2, 2.4);
                            }
                        }
                    }
                };
                if (yyjson_is_obj(root)) {
                    yyjson_val* anchors = yyjson_obj_get(root, "anchors");
                    yyjson_val* target = anchors ? anchors : root;
                    if (yyjson_is_obj(target)) {
                        std::size_t idx = 0, mx = 0;
                        yyjson_val* k = nullptr;
                        yyjson_val* v = nullptr;
                        yyjson_obj_foreach(target, idx, mx, k, v) {
                            emit_anchor_val(v);
                        }
                    } else if (yyjson_is_arr(target)) {
                        std::size_t idx = 0, mx = 0;
                        yyjson_val* v = nullptr;
                        yyjson_arr_foreach(target, idx, mx, v) {
                            emit_anchor_val(v);
                        }
                    }
                } else if (yyjson_is_arr(root)) {
                    std::size_t idx = 0, mx = 0;
                    yyjson_val* v = nullptr;
                    yyjson_arr_foreach(root, idx, mx, v) {
                        emit_anchor_val(v);
                    }
                }
            } catch (...) {
            }
            if (!an.indices.empty()) make_diag_node("anchors", std::move(an));
        }
    }

    if (opts.layers.contains("shadow_chunks")) {
        GlbPrimitive sc;
        for (const auto& obj : scene) {
            if (obj.has_group("Shadow") && !obj.packed.empty()) {
                btk::core::Vec3d hi = obj.packed.bbox_max;
                hi.y += 0.08;
                append_box_to_primitive(sc, obj.packed.bbox_min, hi);
            }
        }
        if (!sc.indices.empty()) make_diag_node("shadow_chunks", std::move(sc));
    }

    // Hard invariant: DIAG_Trace emitted ONLY when trace_csv is explicitly provided!
    if (opts.trace_csv.has_value() && std::filesystem::is_regular_file(*opts.trace_csv)) {
        std::vector<btk::core::Vec3d> points;
        std::ifstream in(*opts.trace_csv);
        std::string line;
        int col_x = 1, col_y = 2, col_z = 3;
        bool header_parsed = false;
        auto split_row = [](const std::string& row) {
            std::vector<std::string> cols;
            std::size_t s = 0;
            while (s <= row.size()) {
                auto c = row.find(',', s);
                if (c == std::string::npos) {
                    cols.push_back(row.substr(s));
                    break;
                }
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
                int fx = -1, fy = -1, fz = -1;
                for (std::size_t i = 0; i < cols.size(); ++i) {
                    const std::string lo = to_lower(cols[i]);
                    if (lo == "x" || lo == "ball_x" || lo == "pos_x" || lo == "px") fx = static_cast<int>(i);
                    else if (lo == "y" || lo == "ball_y" || lo == "pos_y" || lo == "py") fy = static_cast<int>(i);
                    else if (lo == "z" || lo == "ball_z" || lo == "pos_z" || lo == "pz") fz = static_cast<int>(i);
                }
                if (fx >= 0 && fy >= 0 && fz >= 0) {
                    col_x = fx; col_y = fy; col_z = fz;
                    continue;
                }
                if (cols.size() >= 18) {
                    col_x = 15; col_y = 16; col_z = 17;
                }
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
                        const btk::core::Vec3d pt{x, y, z};
                        if (points.empty() || btk::core::v_dist(points.back(), pt) >= 0.05) {
                            points.push_back(pt);
                        }
                    }
                } catch (...) {
                }
            }
        }
        if (!points.empty()) {
            GlbPrimitive tr;
            const auto& spec = layer_specs.at("trace");
            if (points.size() >= 2) {
                append_trace_ribbon_to_primitive(tr, points, spec.ribbon_half_width, spec.y_offset);
            } else {
                const auto& pt = points.front();
                append_box_to_primitive(
                    tr, {pt.x - 0.3, pt.y - 0.3, pt.z - 0.3}, {pt.x + 0.3, pt.y + 0.3, pt.z + 0.3});
            }
            if (!tr.indices.empty()) make_diag_node("trace", std::move(tr));
        }
    }

    rep.node_count = write_glb_file(out_glb, node_meshes, tex_lib.textures());
    return rep;
}

} // namespace btk::view
