#include "btk/extract/materials.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <map>
#include <tuple>

namespace btk::extract {

namespace {

const char* texture_blend_name(int v) {
    switch (v) {
        case 1: return "decal";
        case 2: return "modulate";
        case 3: return "decal_alpha";
        case 4: return "modulate_alpha";
        case 7: return "copy";
        case 8: return "add";
        default: return nullptr;
    }
}

const char* blend_factor_name(int v) {
    switch (v) {
        case 1: return "zero";
        case 2: return "one";
        case 3: return "src_color";
        case 4: return "inv_src_color";
        case 5: return "src_alpha";
        case 6: return "inv_src_alpha";
        case 7: return "dest_alpha";
        case 8: return "inv_dest_alpha";
        case 9: return "dest_color";
        case 10: return "inv_dest_color";
        default: return nullptr;
    }
}

const char* alpha_func_name(int v) {
    switch (v) {
        case 1: return "never";
        case 2: return "less";
        case 3: return "equal";
        case 4: return "less_equal";
        case 5: return "greater";
        case 6: return "not_equal";
        case 7: return "greater_equal";
        case 8: return "always";
        default: return nullptr;
    }
}

const char* texture_format_name(std::string_view v) {
    if (v == "_32_ARGB8888") return "argb8888";
    if (v == "_32_RGB888") return "rgb888";
    if (v == "_16_RGB565") return "rgb565";
    if (v == "_16_ARGB1555") return "argb1555";
    if (v == "_16_ARGB4444") return "argb4444";
    return nullptr;
}

const char* filter_mode_name(int v) {
    switch (v) {
        case 1: return "nearest";
        case 2: return "linear";
        case 3: return "mip_nearest";
        case 4: return "mip_linear";
        case 5: return "linear_mip_nearest";
        case 6: return "linear_mip_linear";
        case 7: return "anisotropic";
        default: return nullptr;
    }
}

const char* wrap_mode_name(int v) {
    switch (v) {
        case 1: return "wrap";
        case 2: return "mirror";
        case 3: return "clamp";
        case 4: return "border";
        default: return nullptr;
    }
}

yyjson_val* field_val(const ExportedObject& obj, const char* name) {
    auto it = obj.fields.find(name);
    if (it == obj.fields.end() || !it->second) return nullptr;
    return yyjson_obj_get(it->second, "value");
}

int field_int(const ExportedObject& obj, const char* name, int fallback) {
    yyjson_val* v = field_val(obj, name);
    if (!v) return fallback;
    if (yyjson_is_int(v)) return static_cast<int>(yyjson_get_sint(v));
    if (yyjson_is_bool(v)) return yyjson_get_bool(v) ? 1 : 0;
    if (yyjson_is_str(v)) {
        try { return std::stoi(std::string(yyjson_get_str(v), yyjson_get_len(v))); } catch (...) {}
    }
    return fallback;
}

bool field_bool(const ExportedObject& obj, const char* name, bool fallback) {
    yyjson_val* v = field_val(obj, name);
    if (!v) return fallback;
    if (yyjson_is_bool(v)) return yyjson_get_bool(v);
    if (yyjson_is_int(v)) return yyjson_get_sint(v) != 0;
    if (yyjson_is_str(v)) {
        std::string_view sv(yyjson_get_str(v), yyjson_get_len(v));
        return sv == "true" || sv == "1";
    }
    return fallback;
}

double field_double(const ExportedObject& obj, const char* name, double fallback) {
    yyjson_val* v = field_val(obj, name);
    if (!v) return fallback;
    if (yyjson_is_num(v)) return yyjson_get_num(v);
    if (yyjson_is_str(v)) {
        try { return std::stod(std::string(yyjson_get_str(v), yyjson_get_len(v))); } catch (...) {}
    }
    return fallback;
}

std::string field_string(const ExportedObject& obj, const char* name) {
    yyjson_val* v = field_val(obj, name);
    if (v && yyjson_is_str(v)) return std::string(yyjson_get_str(v), yyjson_get_len(v));
    return {};
}

double round_places(double v, int places) {
    double scale = 1.0;
    for (int i = 0; i < places; ++i) scale *= 10.0;
    double r = std::round(v * scale) / scale;
    return (r == 0.0) ? 0.0 : r;
}

yyjson_mut_val* make_color_arr(yyjson_mut_doc* doc, const ExportedObject& obj, const char* name) {
    yyjson_mut_val* arr = yyjson_mut_arr(doc);
    yyjson_val* v = field_val(obj, name);
    if (v && yyjson_is_arr(v)) {
        std::size_t i = 0, m = 0;
        yyjson_val* ch = nullptr;
        yyjson_arr_foreach(v, i, m, ch) {
            double c = 0.0;
            if (yyjson_is_obj(ch)) {
                c = btk::core::json_num(ch, "value").value_or(0.0);
            } else if (yyjson_is_num(ch)) {
                c = yyjson_get_num(ch);
            }
            yyjson_mut_arr_add_real(doc, arr, round_places(c, 6));
        }
    }
    while (yyjson_mut_arr_size(arr) < 4) {
        yyjson_mut_arr_add_real(doc, arr, yyjson_mut_arr_size(arr) == 3 ? 1.0 : 0.0);
    }
    return arr;
}

std::vector<std::string> texture_slot_filenames(const ExportedObject& tex) {
    std::vector<std::string> out;
    auto it = tex.fields.find("slot_filenames");
    if (it == tex.fields.end() || !it->second) return out;
    yyjson_val* items = yyjson_obj_get(it->second, "items");
    if (!items || !yyjson_is_arr(items)) items = yyjson_obj_get(it->second, "value");
    if (!items || !yyjson_is_arr(items)) return out;
    std::size_t i = 0, m = 0;
    yyjson_val* iv = nullptr;
    yyjson_arr_foreach(items, i, m, iv) {
        if (yyjson_is_str(iv)) {
            out.push_back(decode_slot_filename(std::string_view(yyjson_get_str(iv), yyjson_get_len(iv))));
        } else if (yyjson_is_obj(iv)) {
            if (auto sv = btk::core::json_str(iv, "value"); sv.has_value()) {
                out.push_back(decode_slot_filename(*sv));
            }
        }
    }
    return out;
}

} // namespace

std::vector<ExportedObject> export_objects_with_fields(
    const btk::core::Nmo& nmo,
    const std::filesystem::path& path,
    std::string_view class_name) {
    auto docs = nmo.objects(path, class_name);
    std::vector<ExportedObject> out;
    out.reserve(docs.size());
    for (auto& d : docs) {
        yyjson_val* root = d.root();
        if (!root || !yyjson_is_obj(root)) continue;
        ExportedObject eo;
        eo.id = static_cast<uint32_t>(btk::core::json_int(root, "id").value_or(0));
        eo.name = std::string(btk::core::json_str(root, "name").value_or(""));
        if (yyjson_val* flds = yyjson_obj_get(root, "fields"); flds && yyjson_is_arr(flds)) {
            std::size_t i = 0, m = 0;
            yyjson_val* f = nullptr;
            yyjson_arr_foreach(flds, i, m, f) {
                if (auto fn = btk::core::json_str(f, "name"); fn.has_value()) {
                    eo.fields.emplace(std::string(*fn), f);
                }
            }
        }
        eo.doc = std::move(d);
        out.push_back(std::move(eo));
    }
    return out;
}

std::string decode_slot_filename(std::string_view raw) {
    if (raw.size() >= 2 && raw.front() == '"' && raw.back() == '"') {
        try {
            auto d = btk::core::JsonDoc::parse(raw);
            if (d.root() && yyjson_is_str(d.root())) {
                return std::string(yyjson_get_str(d.root()), yyjson_get_len(d.root()));
            }
        } catch (...) {
        }
        return std::string(raw.substr(1, raw.size() - 2));
    }
    return std::string(raw);
}

std::string texture_file_stem(std::string_view path) {
    std::string norm(path);
    std::replace(norm.begin(), norm.end(), '\\', '/');
    auto slash = norm.rfind('/');
    std::string leaf = (slash == std::string::npos) ? norm : norm.substr(slash + 1);
    auto dot = leaf.rfind('.');
    if (dot != std::string::npos && dot > 0) {
        return leaf.substr(0, dot);
    }
    return leaf.empty() ? std::string(path) : leaf;
}

bool is_embedded_texture(const ExportedObject& tex) {
    return field_int(tex, "bitmap_kind", 0) != 0;
}

yyjson_mut_val* build_unpack_material_entry(
    yyjson_mut_doc* doc,
    const ExportedObject& material,
    const std::map<uint32_t, const ExportedObject*>& textures,
    const std::map<uint32_t, std::string>& embedded_paths,
    const std::optional<std::string>& name_override,
    std::vector<std::string>* warnings) {
    const std::string mat_name = name_override.value_or(material.name);
    yyjson_mut_val* entry = yyjson_mut_obj(doc);
    yyjson_mut_obj_add_strcpy(doc, entry, "name", mat_name.c_str());
    yyjson_mut_obj_add_val(doc, entry, "diffuse", make_color_arr(doc, material, "diffuse"));
    yyjson_mut_obj_add_val(doc, entry, "ambient", make_color_arr(doc, material, "ambient"));
    yyjson_mut_obj_add_val(doc, entry, "specular", make_color_arr(doc, material, "specular"));
    yyjson_mut_obj_add_val(doc, entry, "emissive", make_color_arr(doc, material, "emissive"));
    yyjson_mut_obj_add_real(doc, entry, "specular_power", round_places(field_double(material, "power", 0.0), 4));

    struct SlotSpec {
        int slot;
        std::string path;
        std::string tname;
        bool is_external;
        std::string fmt;
    };
    std::vector<SlotSpec> slot_specs;
    for (int slot = 0; slot < 4; ++slot) {
        const std::string key = "texture_" + std::to_string(slot);
        const uint32_t tid = static_cast<uint32_t>(field_int(material, key.c_str(), 0));
        if (tid == 0) continue;
        auto tit = textures.find(tid);
        if (tit == textures.end()) continue;
        const ExportedObject& tex = *tit->second;
        std::string fmt;
        if (field_bool(tex, "has_desired_video_format", false)) {
            if (const char* fn = texture_format_name(field_string(tex, "desired_video_format"))) {
                fmt = fn;
            }
        }
        auto eit = embedded_paths.find(tid);
        if (eit != embedded_paths.end()) {
            slot_specs.push_back(SlotSpec{slot, eit->second, tex.name, false, fmt});
        } else if (!is_embedded_texture(tex)) {
            auto names = texture_slot_filenames(tex);
            std::string p = (!names.empty() && !names[0].empty()) ? names[0] : tex.name;
            if (!p.empty()) {
                slot_specs.push_back(SlotSpec{slot, p, tex.name, true, fmt});
            } else if (warnings) {
                warnings->push_back("material " + mat_name + " slot " + std::to_string(slot) +
                                    ": empty external texture " + tex.name + " skipped");
            }
        } else if (warnings) {
            warnings->push_back("material " + mat_name + " slot " + std::to_string(slot) +
                                ": embedded texture " + tex.name + " was not extracted");
        }
    }

    if (!slot_specs.empty()) {
        const bool is_ext = slot_specs[0].is_external;
        if (is_ext) yyjson_mut_obj_add_str(doc, entry, "texture_save", "external");
        for (const auto& sp : slot_specs) {
            if (!sp.fmt.empty()) {
                yyjson_mut_obj_add_strcpy(doc, entry, "texture_format", sp.fmt.c_str());
                break;
            }
        }
        yyjson_mut_val* extra_slots = nullptr;
        for (const auto& sp : slot_specs) {
            if (sp.is_external != is_ext) {
                if (warnings) {
                    warnings->push_back("material " + mat_name + ": mixed external/embedded texture slots");
                }
                continue;
            }
            const std::string def_name = is_ext
                ? texture_file_stem(sp.path)
                : (sp.slot == 0 ? (mat_name + "_Texture") : (mat_name + "_Texture" + std::to_string(sp.slot)));
            const bool needs_name = !sp.tname.empty() && (!is_ext || sp.tname != def_name);
            if (sp.slot == 0) {
                yyjson_mut_obj_add_strcpy(doc, entry, "texture", sp.path.c_str());
                if (needs_name) yyjson_mut_obj_add_strcpy(doc, entry, "texture_name", sp.tname.c_str());
            } else {
                if (!extra_slots) extra_slots = yyjson_mut_arr(doc);
                yyjson_mut_val* so = yyjson_mut_obj(doc);
                yyjson_mut_obj_add_int(doc, so, "slot", sp.slot);
                yyjson_mut_obj_add_strcpy(doc, so, "path", sp.path.c_str());
                if (needs_name) yyjson_mut_obj_add_strcpy(doc, so, "name", sp.tname.c_str());
                yyjson_mut_arr_append(extra_slots, so);
            }
        }
        if (extra_slots) yyjson_mut_obj_add_val(doc, entry, "textures", extra_slots);
    }

    const int tb = field_int(material, "texture_blend", 4);
    const bool ab = field_bool(material, "alpha_blend", false);
    const int sb = field_int(material, "source_blend", 2);
    const int db = field_int(material, "dest_blend", 1);
    yyjson_mut_val* blend = nullptr;
    if (tb != 4) {
        if (const char* tbn = texture_blend_name(tb)) {
            blend = yyjson_mut_obj(doc);
            yyjson_mut_obj_add_str(doc, blend, "texture", tbn);
        }
    }
    if (ab) {
        if (!blend) blend = yyjson_mut_obj(doc);
        if (const char* sbn = blend_factor_name(sb)) yyjson_mut_obj_add_str(doc, blend, "source", sbn);
        if (const char* dbn = blend_factor_name(db)) yyjson_mut_obj_add_str(doc, blend, "destination", dbn);
    }
    if (blend) yyjson_mut_obj_add_val(doc, entry, "blend", blend);

    const int min_f = field_int(material, "min_filter", 2);
    const int mag_f = field_int(material, "mag_filter", 2);
    yyjson_mut_val* filt = nullptr;
    if (min_f != 2) {
        if (const char* mn = filter_mode_name(min_f)) {
            filt = yyjson_mut_obj(doc);
            yyjson_mut_obj_add_str(doc, filt, "min", mn);
        }
    }
    if (mag_f != 2) {
        if (const char* mgn = filter_mode_name(mag_f)) {
            if (!filt) filt = yyjson_mut_obj(doc);
            yyjson_mut_obj_add_str(doc, filt, "mag", mgn);
        }
    }
    if (filt) yyjson_mut_obj_add_val(doc, entry, "filter", filt);

    const int wrap = field_int(material, "address_mode", 1);
    if (wrap != 1) {
        if (const char* wn = wrap_mode_name(wrap)) yyjson_mut_obj_add_str(doc, entry, "wrap", wn);
    }

    if (field_bool(material, "alpha_test", false)) {
        const int af = field_int(material, "alpha_func", 8);
        const int aref = field_int(material, "alpha_ref", 0);
        if (const char* afn = alpha_func_name(af)) {
            yyjson_mut_val* alpha = yyjson_mut_obj(doc);
            yyjson_mut_obj_add_str(doc, alpha, "func", afn);
            yyjson_mut_obj_add_int(doc, alpha, "ref", aref);
            yyjson_mut_obj_add_val(doc, entry, "alpha", alpha);
        }
    }
    if (field_bool(material, "two_sided", false)) yyjson_mut_obj_add_bool(doc, entry, "two_sided", true);
    if (!field_bool(material, "z_write", true)) yyjson_mut_obj_add_bool(doc, entry, "z_write", false);

    return entry;
}

std::string extract_materials_json(
    const std::vector<std::filesystem::path>& levels,
    const btk::core::Nmo& nmo,
    bool pretty) {
    // Count canonical JSON definitions per material name across levels (majority vote)
    std::map<std::string, std::map<std::string, int>> variants;
    std::map<uint32_t, std::string> no_embedded;

    for (const auto& level : levels) {
        auto texs = export_objects_with_fields(nmo, level, "CKTexture");
        std::map<uint32_t, const ExportedObject*> tex_map;
        for (const auto& t : texs) tex_map[t.id] = &t;

        auto mats = export_objects_with_fields(nmo, level, "CKMaterial");
        for (const auto& m : mats) {
            btk::core::JsonMutDoc mdoc;
            yyjson_mut_val* entry = build_unpack_material_entry(mdoc.get(), m, tex_map, no_embedded);
            yyjson_mut_doc_set_root(mdoc.get(), entry);
            variants[m.name][mdoc.dump(false)]++;
        }
    }

    btk::core::JsonMutDoc out_doc;
    yyjson_mut_val* arr = yyjson_mut_arr(out_doc.get());
    yyjson_mut_doc_set_root(out_doc.get(), arr);
    for (const auto& [name, counts] : variants) {
        const std::string* best = nullptr;
        int best_n = -1;
        for (const auto& [json_str, n] : counts) {
            if (n > best_n) { best_n = n; best = &json_str; }
        }
        if (best) {
            auto parsed = btk::core::JsonDoc::parse(*best);
            yyjson_mut_arr_append(arr, yyjson_val_mut_copy(out_doc.get(), parsed.root()));
        }
    }
    return out_doc.dump(pretty);
}

} // namespace btk::extract
