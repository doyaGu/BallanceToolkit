#include "btk/view/web3d.hpp"

#include "btk/core/embedded_assets.hpp"
#include "btk/core/json_util.hpp"
#include "btk/game/catalog.hpp"

#include <stb_image.h>
#include <stb_image_write.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstring>
#include <map>
#include <memory>

namespace btk::view {

namespace {

std::string to_lower(std::string_view s) {
    std::string out(s);
    for (char& c : out) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return out;
}

std::string safe_tex_key(std::string_view fname) {
    std::string lo = to_lower(fname);
    auto dot = lo.rfind('.');
    if (dot != std::string::npos) lo = lo.substr(0, dot);
    for (char& c : lo) {
        if (!(std::isalnum(static_cast<unsigned char>(c)) || c == '_' || c == '.' || c == '-')) {
            c = '_';
        }
    }
    return lo;
}

int sector_of_obj(const btk::extract::SceneObject& obj) {
    for (const auto& g : obj.groups) {
        if (g.rfind("Sector_", 0) == 0) {
            const std::size_t start = 7;
            std::size_t end = g.find('_', start);
            if (end == std::string::npos) end = g.size();
            if (end > start) {
                bool all_digits = true;
                for (std::size_t i = start; i < end; ++i) {
                    if (!std::isdigit(static_cast<unsigned char>(g[i]))) {
                        all_digits = false;
                        break;
                    }
                }
                if (all_digits) {
                    try { return std::stoi(g.substr(start, end - start)); } catch (...) {}
                }
            }
        }
    }
    if (obj.name.size() >= 3 && obj.name[0] == 'A' &&
        std::isdigit(static_cast<unsigned char>(obj.name[1]))) {
        std::size_t pos = 1;
        while (pos < obj.name.size() &&
               std::isdigit(static_cast<unsigned char>(obj.name[pos]))) {
            ++pos;
        }
        if (pos > 1 && pos < obj.name.size() && obj.name[pos] == '_') {
            try { return std::stoi(obj.name.substr(1, pos - 1)); } catch (...) {}
        }
    }
    return 0;
}

std::array<uint8_t, 3> colour_of_obj_u8(const btk::extract::SceneObject& obj, std::string_view mat) {
    if (auto mech = btk::game::mechanism_of(obj.name, obj.groups); mech.has_value()) {
        return mech->colour;
    }
    for (const auto& g : obj.groups) {
        if (g == "Phys_FloorRails") return {175, 185, 210};
        if (g == "Phys_FloorStopper") return {150, 100, 55};
        if (g == "DepthTestCubes") return {217, 64, 64};
    }
    if (obj.has_group("Phys_Floors")) {
        return (mat == "Floor_Side")
            ? std::array<uint8_t, 3>{140, 120, 95}
            : std::array<uint8_t, 3>{205, 190, 155};
    }
    if (mat.find("Rail") != std::string_view::npos) return {175, 185, 210};
    if (mat.find("Wood") != std::string_view::npos) return {189, 143, 87};
    if (mat.find("Stone") != std::string_view::npos) return {148, 153, 163};
    if (mat.find("Paper") != std::string_view::npos) return {224, 217, 194};
    return {130, 130, 130};
}

std::array<double, 3> u8_to_rgb_rounded(const std::array<uint8_t, 3>& rgb) noexcept {
    return {
        std::round((rgb[0] / 255.0) * 1000.0) / 1000.0,
        std::round((rgb[1] / 255.0) * 1000.0) / 1000.0,
        std::round((rgb[2] / 255.0) * 1000.0) / 1000.0,
    };
}

struct MatPreset {
    std::string texture_file;
    std::array<double, 3> diffuse{0.75, 0.75, 0.75};
    std::array<double, 3> emissive{}, specular{};
    double alpha = 1.0;
    double shininess = 16.0;
    bool blend = false;
};

std::map<std::string, MatPreset> load_material_presets() {
    std::map<std::string, MatPreset> out;
    auto txt = btk::core::load_asset_text("data/level_materials.json");
    if (!txt.has_value()) return out;
    try {
        auto doc = btk::core::JsonDoc::parse(*txt);
        yyjson_val* root = yyjson_obj_get(doc.root(), "materials");
        if (!root || !yyjson_is_arr(root)) return out;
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
                p.diffuse = {
                    yyjson_get_num(yyjson_arr_get(diff, 0)),
                    yyjson_get_num(yyjson_arr_get(diff, 1)),
                    yyjson_get_num(yyjson_arr_get(diff, 2)),
                };
                if (yyjson_arr_size(diff) >= 4) {
                    yyjson_val* alpha = yyjson_arr_get(diff, 3);
                    if (yyjson_is_num(alpha)) p.alpha = yyjson_get_num(alpha);
                }
            }
            auto vec = [&](const char* key, std::array<double, 3>& rgb) {
                yyjson_val* values = yyjson_obj_get(item, key);
                if (values && yyjson_is_arr(values) && yyjson_arr_size(values) >= 3) {
                    for (std::size_t k = 0; k < 3; ++k) {
                        rgb[k] = yyjson_get_num(yyjson_arr_get(values, k));
                    }
                }
            };
            vec("emissive", p.emissive);
            vec("specular", p.specular);
            p.shininess = std::max(1.0, btk::core::json_num(item, "specular_power").value_or(16.0));
            if (yyjson_obj_get(item, "blend") != nullptr || yyjson_obj_get(item, "alpha") != nullptr) {
                p.blend = true;
            }
            out.emplace(std::string(*name), std::move(p));
        }
    } catch (...) {
    }
    return out;
}

void png_write_cb(void* ctx, void* data, int size) {
    if (size > 0) {
        auto* buf = static_cast<std::string*>(ctx);
        buf->append(static_cast<const char*>(data), static_cast<std::size_t>(size));
    }
}

std::optional<std::pair<std::string, bool>> encode_texture_png(const std::filesystem::path& file) {
    int w = 0, h = 0, comp = 0;
    std::unique_ptr<unsigned char, decltype(&stbi_image_free)> raw(
        stbi_load(file.string().c_str(), &w, &h, &comp, 4),
        &stbi_image_free);
    if (!raw || w <= 0 || h <= 0) return std::nullopt;
    bool has_alpha = false;
    const std::size_t n = static_cast<std::size_t>(w) * static_cast<std::size_t>(h);
    const unsigned char* px = raw.get();
    for (std::size_t i = 0; i < n; ++i) {
        if (px[i * 4 + 3] < 250) { has_alpha = true; break; }
    }
    std::string png;
    png.reserve(n / 2);
    if (has_alpha) {
        if (!stbi_write_png_to_func(png_write_cb, &png, w, h, 4, px, w * 4)) {
            return std::nullopt;
        }
    } else {
        std::vector<unsigned char> rgb(n * 3);
        for (std::size_t i = 0; i < n; ++i) {
            rgb[i * 3 + 0] = px[i * 4 + 0];
            rgb[i * 3 + 1] = px[i * 4 + 1];
            rgb[i * 3 + 2] = px[i * 4 + 2];
        }
        if (!stbi_write_png_to_func(png_write_cb, &png, w, h, 3, rgb.data(), w * 3)) {
            return std::nullopt;
        }
    }
    return std::make_pair(std::move(png), has_alpha);
}

bool is_see_through_material(std::string_view material) noexcept {
    constexpr std::array<std::string_view, 4> kSeeThroughMaterials{
        "Glas", "Schatten", "_fade", "Verlauf"};
    for (const auto mark : kSeeThroughMaterials) {
        if (material.find(mark) != std::string_view::npos) return true;
    }
    return false;
}

} // namespace

WebScene build_web_scene(
    const std::vector<btk::extract::SceneObject>& scene,
    const std::optional<std::filesystem::path>& game_textures_dir,
    const std::vector<std::string>& unframed_prefixes, bool separate_objects) {
    const auto presets = load_material_presets();

    std::map<std::string, std::filesystem::path> tex_files;
    if (game_textures_dir.has_value() && std::filesystem::is_directory(*game_textures_dir)) {
        std::error_code ec;
        for (const auto& ent : std::filesystem::directory_iterator(*game_textures_dir, ec)) {
            if (ent.is_regular_file()) {
                tex_files[to_lower(ent.path().filename().string())] = ent.path();
            }
        }
    }

    struct BatchKey {
        int sector = 0;
        std::string material;
        std::array<uint8_t, 3> colour{};
        std::string object;
        bool operator<(const BatchKey& o) const noexcept {
            if (sector != o.sector) return sector < o.sector;
            if (material != o.material) return material < o.material;
            if (colour != o.colour) return colour < o.colour;
            return object < o.object;
        }
    };

    struct BatchData {
        int sector = 0;
        std::string material;
        std::array<double, 3> colour{0.7, 0.7, 0.7};
        std::vector<float> positions;
        std::vector<float> normals;
        std::vector<float> uvs;
    };

    std::map<BatchKey, BatchData> groups;
    float min_p[3] = {1e30f, 1e30f, 1e30f};
    float max_p[3] = {-1e30f, -1e30f, -1e30f};
    bool has_framed = false;
    float all_min[3] = {1e30f, 1e30f, 1e30f};
    float all_max[3] = {-1e30f, -1e30f, -1e30f};
    bool has_any = false;

    for (const auto& obj : scene) {
        if (!obj.visible || obj.packed.empty() || obj.name.rfind("SkyLayer", 0) == 0) continue;
        bool is_unframed = false;
        for (const auto& pfx : unframed_prefixes) {
            if (!pfx.empty() && obj.name.rfind(pfx, 0) == 0) { is_unframed = true; break; }
        }
        const int sec = sector_of_obj(obj);
        const auto& pos = obj.packed.positions;
        const std::size_t n_tris = pos.size() / 9;
        const bool has_norm = obj.packed.normals.size() == pos.size();
        const bool has_uv = obj.packed.uvs.size() == n_tris * 6;

        for (std::size_t t = 0; t < n_tris; ++t) {
            std::string mat;
            if (t < obj.packed.tri_material_id.size()) {
                auto mit = obj.packed.material_names_by_id.find(obj.packed.tri_material_id[t]);
                if (mit != obj.packed.material_names_by_id.end()) mat = mit->second;
            }
            if (mat.empty()) {
                mat = obj.groups.empty() ? std::string("Default") : obj.groups.front();
            }
            const auto col_u8 = colour_of_obj_u8(obj, mat);
            auto& b = groups[BatchKey{sec, mat, col_u8, separate_objects ? obj.name : ""}];
            if (b.material.empty()) {
                b.sector = sec;
                b.material = mat;
                b.colour = u8_to_rgb_rounded(col_u8);
            }
            const float* p = pos.data() + t * 9;
            b.positions.insert(b.positions.end(), p, p + 9);
            for (int c = 0; c < 3; ++c) {
                for (int ax = 0; ax < 3; ++ax) {
                    const float v = p[c * 3 + ax];
                    all_min[ax] = std::min(all_min[ax], v);
                    all_max[ax] = std::max(all_max[ax], v);
                    if (!is_unframed) {
                        min_p[ax] = std::min(min_p[ax], v);
                        max_p[ax] = std::max(max_p[ax], v);
                        has_framed = true;
                    }
                }
            }
            has_any = true;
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
                    b.normals.insert(b.normals.end(), n, n + 9);
                }
            }
            if (!tri_has_norm) {
                const float ux = p[3] - p[0], uy = p[4] - p[1], uz = p[5] - p[2];
                const float vx = p[6] - p[0], vy = p[7] - p[1], vz = p[8] - p[2];
                float nx = uy * vz - uz * vy;
                float ny = uz * vx - ux * vz;
                float nz = ux * vy - uy * vx;
                const float len = std::sqrt(nx * nx + ny * ny + nz * nz);
                if (len > 1e-6f) {
                    nx /= len; ny /= len; nz /= len;
                } else {
                    nx = 0.0f; ny = 0.0f; nz = 0.0f;
                }
                for (int c = 0; c < 3; ++c) {
                    b.normals.push_back(nx);
                    b.normals.push_back(ny);
                    b.normals.push_back(nz);
                }
            }
            if (has_uv) {
                const float* uv = obj.packed.uvs.data() + t * 6;
                b.uvs.insert(b.uvs.end(), uv, uv + 6);
            } else {
                for (int k = 0; k < 6; ++k) b.uvs.push_back(0.0f);
            }
        }
    }

    WebScene out;
    std::vector<float> all_pos, all_norm, all_uv;
    btk::core::JsonMutDoc jdoc;
    yyjson_mut_val* root = yyjson_mut_obj(jdoc.get());
    yyjson_mut_doc_set_root(jdoc.get(), root);
    yyjson_mut_val* batches = yyjson_mut_arr(jdoc.get());

    std::size_t first = 0;
    std::map<std::string, bool> tex_alpha;
    for (const auto& [batch, b] : groups) {
        const std::size_t count = b.positions.size() / 9;
        if (count == 0) continue;
        all_pos.insert(all_pos.end(), b.positions.begin(), b.positions.end());
        all_norm.insert(all_norm.end(), b.normals.begin(), b.normals.end());
        all_uv.insert(all_uv.end(), b.uvs.begin(), b.uvs.end());

        std::string tex_key;
        bool blend = is_see_through_material(b.material);
        MatPreset material;
        material.shininess = 1.0;
        std::array<double, 3> col = b.colour;
        if (auto pit = presets.find(b.material); pit != presets.end()) {
            const auto& pr = pit->second;
            col = pr.diffuse;
            material = pr;
            if (pr.blend) blend = true;
            if (!pr.texture_file.empty()) {
                auto fit = tex_files.find(to_lower(std::filesystem::path(pr.texture_file).filename().string()));
                if (fit != tex_files.end()) {
                    const std::string key = safe_tex_key(pr.texture_file);
                    if (out.textures_png.find(key) == out.textures_png.end()) {
                        if (auto enc = encode_texture_png(fit->second); enc.has_value()) {
                            out.textures_png.emplace(key, std::move(enc->first));
                            tex_alpha[key] = enc->second;
                        }
                    }
                    if (out.textures_png.count(key)) {
                        tex_key = key;
                        if (tex_alpha[key]) blend = true;
                    }
                }
            }
        }

        yyjson_mut_val* bo = yyjson_mut_obj(jdoc.get());
        if (separate_objects) yyjson_mut_obj_add_strcpy(jdoc.get(), bo, "object", batch.object.c_str());
        yyjson_mut_obj_add_int(jdoc.get(), bo, "sector", b.sector);
        yyjson_mut_obj_add_strcpy(jdoc.get(), bo, "material", b.material.c_str());
        if (!tex_key.empty()) yyjson_mut_obj_add_strcpy(jdoc.get(), bo, "texture", tex_key.c_str());
        else yyjson_mut_obj_add_null(jdoc.get(), bo, "texture");
        yyjson_mut_val* carr = yyjson_mut_arr(jdoc.get());
        for (double c : col) yyjson_mut_arr_add_real(jdoc.get(), carr, c);
        yyjson_mut_obj_add_val(jdoc.get(), bo, "colour", carr);
        auto add_vec3 = [&](const char* name, const std::array<double, 3>& rgb) {
            auto* array = yyjson_mut_obj_add_arr(jdoc.get(), bo, name);
            for (double v : rgb) yyjson_mut_arr_add_real(jdoc.get(), array, v);
            return array;
        };
        auto* rgba = add_vec3("diffuse", col);
        yyjson_mut_arr_add_real(jdoc.get(), rgba, material.alpha);
        add_vec3("emissive", material.emissive);
        add_vec3("specular", material.specular);
        yyjson_mut_obj_add_real(jdoc.get(), bo, "power", material.shininess);
        yyjson_mut_obj_add_bool(
            jdoc.get(), bo, "environment",
            to_lower(material.texture_file).find("_environment") != std::string::npos);
        yyjson_mut_obj_add_bool(jdoc.get(), bo, "blend", blend);
        yyjson_mut_obj_add_uint(jdoc.get(), bo, "first", first);
        yyjson_mut_obj_add_uint(jdoc.get(), bo, "count", count);
        yyjson_mut_arr_append(batches, bo);
        first += count;
    }

    const float* lo_p = has_framed ? min_p : (has_any ? all_min : nullptr);
    const float* hi_p = has_framed ? max_p : (has_any ? all_max : nullptr);
    yyjson_mut_obj_add_int(jdoc.get(), root, "format", 1);
    yyjson_mut_obj_add_uint(jdoc.get(), root, "triangles", first);
    yyjson_mut_val* bnds = yyjson_mut_arr(jdoc.get());
    yyjson_mut_val* lo = yyjson_mut_arr(jdoc.get());
    yyjson_mut_val* hi = yyjson_mut_arr(jdoc.get());
    for (int i = 0; i < 3; ++i) {
        yyjson_mut_arr_add_real(jdoc.get(), lo, lo_p ? std::round(lo_p[i] * 1000.0) / 1000.0 : 0.0);
        yyjson_mut_arr_add_real(jdoc.get(), hi, hi_p ? std::round(hi_p[i] * 1000.0) / 1000.0 : 0.0);
    }
    yyjson_mut_arr_append(bnds, lo);
    yyjson_mut_arr_append(bnds, hi);
    yyjson_mut_obj_add_val(jdoc.get(), root, "bounds", bnds);
    yyjson_mut_obj_add_val(jdoc.get(), root, "batches", batches);

    const std::size_t bp = all_pos.size() * sizeof(float);
    const std::size_t bn = all_norm.size() * sizeof(float);
    const std::size_t bu = all_uv.size() * sizeof(float);
    out.bin_bytes.resize(bp + bn + bu);
    if (bp) std::memcpy(out.bin_bytes.data(), all_pos.data(), bp);
    if (bn) std::memcpy(out.bin_bytes.data() + bp, all_norm.data(), bn);
    if (bu) std::memcpy(out.bin_bytes.data() + bp + bn, all_uv.data(), bu);
    out.meta_json = jdoc.dump(false);
    out.triangle_count = first;
    return out;
}

} // namespace btk::view
