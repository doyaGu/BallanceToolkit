#include "btk/extract/unpack.hpp"

#include "btk/core/geometry.hpp"
#include "btk/core/json_util.hpp"
#include "btk/core/obj.hpp"
#include "btk/core/project.hpp"
#include "btk/extract/materials.hpp"
#include "btk/extract/scene.hpp"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>

namespace btk::extract {

namespace {

const std::set<std::string> k3dEntityClasses = {
    "CK3dObject", "CK3dEntity", "CKCamera", "CKTargetCamera", "CKLight", "CKTargetLight",
};
const std::set<std::string> kManifestObjectClasses = {
    "CK3dObject", "CK3dEntity", "CKCamera", "CKTargetCamera", "CKLight", "CKTargetLight",
    "CKBeObject", "CKDataArray",
};
const std::set<std::string> kSupportedClasses = {
    "CKMesh", "CKMaterial", "CKTexture", "CKGroup",
    "CK3dObject", "CK3dEntity", "CKCamera", "CKTargetCamera", "CKLight", "CKTargetLight",
    "CKBeObject", "CKDataArray",
};

std::string to_lower(std::string_view s) {
    std::string out(s);
    for (char& c : out) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return out;
}

std::string sanitize_stem(std::string_view name, std::string_view fallback) {
    std::string out;
    out.reserve(name.size());
    bool prev_us = false;
    for (char c : name) {
        if (std::isalnum(static_cast<unsigned char>(c)) || c == '.' || c == '_' || c == '-') {
            out.push_back(c);
            prev_us = false;
        } else if (!prev_us) {
            out.push_back('_');
            prev_us = true;
        }
    }
    while (!out.empty() && (out.front() == '.' || out.front() == '_')) out.erase(out.begin());
    while (!out.empty() && (out.back() == '.' || out.back() == '_')) out.pop_back();
    return out.empty() ? std::string(fallback) : out;
}

std::string unique_relpath(
    std::string_view dir,
    std::string_view base,
    uint32_t id,
    std::string_view ext,
    std::set<std::string>& used_lower) {
    auto try_name = [&](const std::string& rel) -> bool {
        const std::string lo = to_lower(rel);
        if (used_lower.insert(lo).second) return true;
        return false;
    };
    std::string cand = std::string(dir) + "/" + std::string(base) + std::string(ext);
    if (try_name(cand)) return cand;
    cand = std::string(dir) + "/" + std::string(base) + "_" + std::to_string(id) + std::string(ext);
    if (try_name(cand)) return cand;
    for (int idx = 2;; ++idx) {
        cand = std::string(dir) + "/" + std::string(base) + "_" + std::to_string(id) + "_" +
               std::to_string(idx) + std::string(ext);
        if (try_name(cand)) return cand;
    }
}

double clean_float(double v) {
    if (std::abs(v) < 1e-12) return 0.0;
    return v;
}

yyjson_mut_val* format_transform(yyjson_mut_doc* doc, const btk::core::Mat4d& m) {
    for (double v : m) if (!std::isfinite(v)) return nullptr;
    constexpr double kTol = 1e-6;
    const double px = clean_float(m[12]), py = clean_float(m[13]), pz = clean_float(m[14]);

    auto make_pos = [&]() {
        yyjson_mut_val* arr = yyjson_mut_arr(doc);
        yyjson_mut_arr_add_real(doc, arr, px);
        yyjson_mut_arr_add_real(doc, arr, py);
        yyjson_mut_arr_add_real(doc, arr, pz);
        return arr;
    };

    // Pure translation (including identity)
    bool pure_trans = true;
    for (int i = 0; i < 16; ++i) {
        if (i == 12 || i == 13 || i == 14) continue;
        if (std::abs(m[static_cast<std::size_t>(i)] - btk::core::kIdentityMat4d[static_cast<std::size_t>(i)]) > kTol) {
            pure_trans = false;
            break;
        }
    }
    if (pure_trans) {
        yyjson_mut_val* tr = yyjson_mut_obj(doc);
        yyjson_mut_obj_add_val(doc, tr, "position", make_pos());
        return tr;
    }

    // Pure Y rotation
    const bool pure_y_rot =
        std::abs(m[1]) < kTol && std::abs(m[3]) < kTol &&
        std::abs(m[4]) < kTol && std::abs(m[5] - 1.0) < kTol && std::abs(m[6]) < kTol && std::abs(m[7]) < kTol &&
        std::abs(m[9]) < kTol && std::abs(m[11]) < kTol && std::abs(m[15] - 1.0) < kTol &&
        std::abs(m[0] - m[10]) < kTol && std::abs(m[2] + m[8]) < kTol &&
        std::abs(m[0] * m[0] + m[2] * m[2] - 1.0) < 1e-4;
    if (pure_y_rot) {
        double deg = std::atan2(-m[2], m[0]) * (180.0 / 3.14159265358979323846);
        deg = std::fmod(deg, 360.0);
        if (deg < 0.0) deg += 360.0;
        yyjson_mut_val* tr = yyjson_mut_obj(doc);
        yyjson_mut_obj_add_val(doc, tr, "position", make_pos());
        yyjson_mut_val* rot = yyjson_mut_arr(doc);
        yyjson_mut_arr_add_real(doc, rot, 0.0);
        yyjson_mut_arr_add_real(doc, rot, clean_float(deg));
        yyjson_mut_arr_add_real(doc, rot, 0.0);
        yyjson_mut_obj_add_val(doc, tr, "rotation_euler_deg", rot);
        return tr;
    }

    // Full 16-float matrix
    yyjson_mut_val* tr = yyjson_mut_obj(doc);
    yyjson_mut_val* mat = yyjson_mut_arr(doc);
    for (double v : m) yyjson_mut_arr_add_real(doc, mat, clean_float(v));
    yyjson_mut_obj_add_val(doc, tr, "matrix", mat);
    return tr;
}

std::string field_str_of(const ExportedObject& obj, const char* name) {
    auto it = obj.fields.find(name);
    if (it == obj.fields.end() || !it->second) return {};
    yyjson_val* v = yyjson_obj_get(it->second, "value");
    if (v && yyjson_is_str(v)) return std::string(yyjson_get_str(v), yyjson_get_len(v));
    return {};
}

uint32_t field_u32_of(const ExportedObject& obj, const char* name) {
    auto it = obj.fields.find(name);
    if (it == obj.fields.end() || !it->second) return 0;
    yyjson_val* v = yyjson_obj_get(it->second, "value");
    if (!v) return 0;
    if (yyjson_is_int(v)) return static_cast<uint32_t>(yyjson_get_uint(v));
    if (yyjson_is_str(v)) {
        try { return static_cast<uint32_t>(std::stoul(yyjson_get_str(v))); } catch (...) {}
    }
    return 0;
}

} // namespace

UnpackResult unpack_level(
    const std::filesystem::path& source_in,
    const std::filesystem::path& out_dir_in,
    const btk::core::Nmo& nmo,
    const UnpackOptions& opts) {
    const auto source = std::filesystem::weakly_canonical(source_in);
    if (!std::filesystem::is_regular_file(source)) {
        throw std::runtime_error("source .nmo file not found: " + source.string());
    }
    if (std::filesystem::is_symlink(out_dir_in)) {
        throw std::invalid_argument("unpack output directory must not be a symlink");
    }
    const auto out_dir = std::filesystem::absolute(out_dir_in);
    const auto cwd = std::filesystem::weakly_canonical(std::filesystem::current_path());
    {
        std::error_code ec;
        auto out_canon = std::filesystem::weakly_canonical(out_dir, ec);
        if (!ec && out_canon == cwd) {
            throw std::invalid_argument("unpack output directory must be a dedicated folder");
        }
    }
    if (std::filesystem::exists(out_dir) && !opts.overwrite) {
        if (!std::filesystem::is_directory(out_dir) || !std::filesystem::is_empty(out_dir)) {
            throw std::runtime_error("output directory exists and is non-empty (pass --overwrite): " + out_dir.string());
        }
    }

    UnpackResult res;
    res.source_name = source.filename().string();
    res.out_dir = out_dir;

    // 1. Validate object classes
    const auto all_objs = nmo.object_list(source);
    std::map<std::string, int> class_counts;
    for (const auto& o : all_objs) class_counts[o.class_name]++;
    std::vector<std::string> unsupported;
    for (const auto& [cls, cnt] : class_counts) {
        if (!kSupportedClasses.count(cls)) {
            unsupported.push_back(cls);
            res.skipped_classes[cls] = cnt;
        }
    }
    if (!unsupported.empty()) {
        std::ostringstream msg;
        for (std::size_t i = 0; i < unsupported.size(); ++i) {
            if (i > 0) msg << ", ";
            msg << unsupported[i] << " (" << res.skipped_classes[unsupported[i]] << ")";
        }
        if (!opts.allow_unsupported) {
            throw std::runtime_error("unsupported object classes in " + res.source_name + ": " + msg.str());
        }
        res.warnings.push_back("skipped unsupported classes: " + msg.str());
    }

    // Atomic staging directory
    std::filesystem::create_directories(out_dir.parent_path());
    static std::atomic<uint64_t> s_seq{0};
    const auto stage = out_dir.parent_path() /
        ("." + out_dir.filename().string() + ".unpack-" +
         std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + "-" +
         std::to_string(++s_seq));
    std::filesystem::create_directories(stage);
    const auto backup = out_dir.parent_path() / (stage.filename().string() + "-old");

    try {
        std::set<std::string> used_paths;

        // 2. Textures
        auto texs = export_objects_with_fields(nmo, source, "CKTexture");
        std::map<uint32_t, const ExportedObject*> tex_by_id;
        std::map<uint32_t, std::string> embedded_paths;
        for (const auto& t : texs) {
            tex_by_id[t.id] = &t;
            if (is_embedded_texture(t)) {
                auto ttmp = stage / (".tex_" + std::to_string(t.id));
                std::filesystem::create_directories(ttmp);
                try {
                    (void)nmo.run({"texture", "extract", "--id", std::to_string(t.id),
                                   "--format", "png", "--out-dir", ttmp.string(), source.string()});
                    std::filesystem::path png;
                    for (const auto& e : std::filesystem::directory_iterator(ttmp)) {
                        if (e.path().extension() == ".png") { png = e.path(); break; }
                    }
                    if (!png.empty()) {
                        std::filesystem::create_directories(stage / "textures");
                        std::string stem = sanitize_stem(t.name, "texture_" + std::to_string(t.id));
                        std::string rel = unique_relpath("textures", stem, t.id, ".png", used_paths);
                        std::filesystem::rename(png, stage / rel);
                        embedded_paths[t.id] = rel;
                        ++res.counts.textures_embedded;
                    } else {
                        res.warnings.push_back("embedded texture " + t.name + " produced no PNG");
                    }
                } catch (const std::exception& ex) {
                    res.warnings.push_back("failed to extract texture " + t.name + ": " + ex.what());
                }
                std::error_code ec;
                std::filesystem::remove_all(ttmp, ec);
            } else {
                ++res.counts.textures_external;
            }
        }

        // 3. Build manifest.json
        btk::core::JsonMutDoc mdoc;
        yyjson_mut_val* root = yyjson_mut_obj(mdoc.get());
        yyjson_mut_doc_set_root(mdoc.get(), root);
        yyjson_mut_obj_add_int(mdoc.get(), root, "version", 1);

        const std::string doc_name = source.stem().empty() ? "Level" : source.stem().string();
        yyjson_mut_val* dinfo = yyjson_mut_obj(mdoc.get());
        yyjson_mut_obj_add_strcpy(mdoc.get(), dinfo, "name", doc_name.c_str());
        yyjson_mut_obj_add_str(mdoc.get(), dinfo, "kind", "objects");
        yyjson_mut_obj_add_val(mdoc.get(), root, "document", dinfo);

        // Materials
        auto mats = export_objects_with_fields(nmo, source, "CKMaterial");
        yyjson_mut_val* mats_arr = yyjson_mut_arr(mdoc.get());
        std::map<std::string, std::string> mat_json_by_name;
        std::map<uint32_t, std::string> mat_name_by_id;
        for (const auto& m : mats) {
            std::string mname = m.name;
            if (mname.empty()) {
                mname = "Material_" + std::to_string(m.id);
                res.warnings.push_back("unnamed material #" + std::to_string(m.id) + " -> " + mname);
            }
            btk::core::JsonMutDoc tmp_d;
            yyjson_mut_val* entry = build_unpack_material_entry(
                tmp_d.get(), m, tex_by_id, embedded_paths, mname, &res.warnings);
            yyjson_mut_doc_set_root(tmp_d.get(), entry);
            const std::string serialized = tmp_d.dump(false);
            if (auto it = mat_json_by_name.find(mname); it != mat_json_by_name.end()) {
                if (it->second == serialized) {
                    mat_name_by_id[m.id] = mname;
                    continue;
                }
                mname = mname + "__" + std::to_string(m.id);
                res.warnings.push_back("disambiguated conflicting material name -> " + mname);
                entry = build_unpack_material_entry(
                    mdoc.get(), m, tex_by_id, embedded_paths, mname, &res.warnings);
                yyjson_mut_arr_append(mats_arr, entry);
            } else {
                mat_json_by_name[mname] = serialized;
                yyjson_mut_arr_append(mats_arr, yyjson_mut_val_mut_copy(mdoc.get(), entry));
            }
            mat_name_by_id[m.id] = mname;
            ++res.counts.materials;
        }
        yyjson_mut_obj_add_val(mdoc.get(), root, "materials", mats_arr);

        // Groups
        auto grp_map = nmo.groups(source);
        std::map<uint32_t, std::vector<std::string>> obj_groups_by_id;
        yyjson_mut_val* grps_arr = yyjson_mut_arr(mdoc.get());
        for (const auto& [gname, mems] : grp_map) {
            yyjson_mut_val* go = yyjson_mut_obj(mdoc.get());
            yyjson_mut_obj_add_strcpy(mdoc.get(), go, "name", gname.c_str());
            yyjson_mut_arr_append(grps_arr, go);
            for (const auto& mem : mems) {
                if (mem.id != 0) obj_groups_by_id[mem.id].push_back(gname);
            }
            ++res.counts.groups;
        }
        yyjson_mut_obj_add_val(mdoc.get(), root, "groups", grps_arr);

        // Bulk-export all meshes once into a temp dir so OBJ files keep full precision
        const auto mesh_tmp = stage / ".meshes_raw";
        std::filesystem::create_directories(mesh_tmp);
        std::map<uint32_t, std::filesystem::path> raw_mesh_objs;
        if (class_counts.count("CKMesh") > 0) {
            try {
                (void)nmo.run({"mesh", "export", "--all", "--out-dir", mesh_tmp.string(), source.string()});
                for (const auto& e : std::filesystem::directory_iterator(mesh_tmp)) {
                    if (e.path().extension() != ".obj") continue;
                    const std::string stem = e.path().stem().string();
                    auto us = stem.rfind('_');
                    if (us != std::string::npos) {
                        try {
                            uint32_t mid = static_cast<uint32_t>(std::stoul(stem.substr(us + 1)));
                            raw_mesh_objs[mid] = e.path();
                        } catch (...) {}
                    }
                }
            } catch (const std::exception& ex) {
                res.warnings.push_back(std::string("bulk mesh export failed: ") + ex.what());
            }
        }

        // Objects
        auto be_objs = export_objects_with_fields(nmo, source, "CKBeObject");
        std::map<uint32_t, std::string> class_by_id;
        for (const auto& o : all_objs) class_by_id[o.id] = o.class_name;

        std::vector<const ExportedObject*> manifest_objs;
        std::map<std::string, int> name_freq;
        for (const auto& eo : be_objs) {
            auto cit = class_by_id.find(eo.id);
            const std::string cls = (cit == class_by_id.end()) ? "CK3dObject" : cit->second;
            if (!kManifestObjectClasses.count(cls)) continue;
            manifest_objs.push_back(&eo);
            if (!eo.name.empty()) name_freq[eo.name]++;
        }
        std::sort(manifest_objs.begin(), manifest_objs.end(), [](const ExportedObject* a, const ExportedObject* b) {
            return a->id < b->id;
        });

        std::map<uint32_t, std::string> ref_by_id;
        for (const auto* eo : manifest_objs) {
            if (eo->name.empty() || name_freq[eo->name] > 1) {
                ref_by_id[eo->id] = "obj_" + std::to_string(eo->id);
            } else {
                ref_by_id[eo->id] = eo->name;
            }
        }

        std::map<uint32_t, std::string> mesh_owner_by_id;
        yyjson_mut_val* objs_arr = yyjson_mut_arr(mdoc.get());
        for (const auto* eo : manifest_objs) {
            const std::string cls = class_by_id.count(eo->id) ? class_by_id[eo->id] : "CK3dObject";
            std::string oname = eo->name;
            const bool unnamed = oname.empty();
            if (unnamed) {
                oname = "Object_" + std::to_string(eo->id);
                res.warnings.push_back("unnamed object #" + std::to_string(eo->id) + " -> " + oname);
            }
            const bool needs_id = unnamed || name_freq[eo->name] > 1;
            const std::string oref = ref_by_id[eo->id];

            yyjson_mut_val* o = yyjson_mut_obj(mdoc.get());
            if (needs_id) yyjson_mut_obj_add_strcpy(mdoc.get(), o, "id", oref.c_str());
            yyjson_mut_obj_add_strcpy(mdoc.get(), o, "name", oname.c_str());
            yyjson_mut_obj_add_strcpy(mdoc.get(), o, "class", cls.c_str());

            if (k3dEntityClasses.count(cls)) {
                const uint32_t mid = field_u32_of(*eo, "current_mesh");
                if (mid != 0) {
                    if (auto oit = mesh_owner_by_id.find(mid); oit != mesh_owner_by_id.end()) {
                        yyjson_mut_val* mo = yyjson_mut_obj(mdoc.get());
                        yyjson_mut_obj_add_strcpy(mdoc.get(), mo, "of", oit->second.c_str());
                        yyjson_mut_obj_add_val(mdoc.get(), o, "mesh", mo);
                        ++res.counts.shared_mesh_objects;
                    } else if (auto rit = raw_mesh_objs.find(mid); rit != raw_mesh_objs.end()) {
                        std::filesystem::create_directories(stage / "meshes");
                        std::string stem = sanitize_stem(oname, "mesh_" + std::to_string(mid));
                        std::string rel = unique_relpath("meshes", stem, mid, ".obj", used_paths);
                        std::filesystem::copy_file(rit->second, stage / rel,
                                                   std::filesystem::copy_options::overwrite_existing);
                        yyjson_mut_val* mo = yyjson_mut_obj(mdoc.get());
                        yyjson_mut_obj_add_strcpy(mdoc.get(), mo, "obj", rel.c_str());
                        yyjson_mut_obj_add_val(mdoc.get(), o, "mesh", mo);
                        mesh_owner_by_id[mid] = oref;
                        ++res.counts.meshes;
                    }
                }
                const std::string wm = field_str_of(*eo, "world_matrix");
                if (!wm.empty()) {
                    if (auto* tr = format_transform(mdoc.get(), parse_matrix_text(wm))) {
                        yyjson_mut_obj_add_val(mdoc.get(), o, "transform", tr);
                    }
                }
                const std::string vis = field_str_of(*eo, "visibility_flags");
                if (!vis.empty() && vis.find("CK_OBJECT_INTERFACEOBJ") == std::string::npos) {
                    yyjson_mut_obj_add_bool(mdoc.get(), o, "visible", false);
                }
            }

            if (auto git = obj_groups_by_id.find(eo->id); git != obj_groups_by_id.end() && !git->second.empty()) {
                yyjson_mut_val* ga = yyjson_mut_arr(mdoc.get());
                for (const auto& gn : git->second) yyjson_mut_arr_add_strcpy(mdoc.get(), ga, gn.c_str());
                yyjson_mut_obj_add_val(mdoc.get(), o, "groups", ga);
            }
            yyjson_mut_arr_append(objs_arr, o);
            ++res.counts.objects;
        }

        if (auto it = class_counts.find("CKBehavior"); it != class_counts.end()) {
            res.counts.behaviors = static_cast<std::size_t>(it->second);
        }
        if (auto it = class_counts.find("CKDataArray"); it != class_counts.end()) {
            res.counts.data_arrays = static_cast<std::size_t>(it->second);
            // Export CKDataArray tables into data_arrays.json so repack preserves them.
            btk::core::JsonMutDoc dadoc;
            yyjson_mut_val* daroot = yyjson_mut_obj(dadoc.get());
            yyjson_mut_doc_set_root(dadoc.get(), daroot);
            yyjson_mut_obj_add_int(dadoc.get(), daroot, "schema_version", 1);
            yyjson_mut_val* da_arr = yyjson_mut_arr(dadoc.get());
            std::map<std::pair<std::string, std::string>, int> da_occ;
            for (const auto& o : all_objs) {
                if (o.class_name != "CKDataArray") continue;
                const int occ = da_occ[{o.class_name, o.name}]++;
                try {
                    auto dumped = nmo.run_json({"data", "dump", "--id", std::to_string(o.id), source.string()});
                    yyjson_val* data = yyjson_obj_get(dumped.root(), "data");
                    yyjson_val* cols = data ? yyjson_obj_get(data, "columns") : nullptr;
                    yyjson_val* rows = data ? yyjson_obj_get(data, "rows") : nullptr;
                    if (!cols || !yyjson_is_arr(cols) || yyjson_arr_size(cols) == 0) continue;
                    yyjson_mut_val* entry = yyjson_mut_obj(dadoc.get());
                    yyjson_mut_val* tgt = yyjson_mut_obj_add_obj(dadoc.get(), entry, "target");
                    yyjson_mut_obj_add_str(dadoc.get(), tgt, "class", "CKDataArray");
                    yyjson_mut_obj_add_strcpy(dadoc.get(), tgt, "name", o.name.c_str());
                    if (occ > 0) yyjson_mut_obj_add_int(dadoc.get(), tgt, "occurrence", occ);
                    yyjson_mut_obj_add_val(dadoc.get(), entry, "columns", yyjson_val_mut_copy(dadoc.get(), cols));
                    if (rows && yyjson_is_arr(rows)) {
                        yyjson_mut_obj_add_val(dadoc.get(), entry, "rows", yyjson_val_mut_copy(dadoc.get(), rows));
                    } else {
                        yyjson_mut_obj_add_arr(dadoc.get(), entry, "rows");
                    }
                    yyjson_mut_arr_append(da_arr, entry);
                } catch (...) {
                    res.warnings.push_back("could not dump CKDataArray #" + std::to_string(o.id) + " (" + o.name + ")");
                }
            }
            if (yyjson_mut_arr_size(da_arr) > 0) {
                yyjson_mut_obj_add_val(dadoc.get(), daroot, "arrays", da_arr);
                btk::core::write_text_atomic(stage / "data_arrays.json", dadoc.dump(true) + "\n");
            }
        }

        std::error_code rm_ec;
        std::filesystem::remove_all(mesh_tmp, rm_ec);

        yyjson_mut_val* scenes = yyjson_mut_arr(mdoc.get());
        yyjson_mut_val* s0 = yyjson_mut_obj(mdoc.get());
        yyjson_mut_obj_add_strcpy(mdoc.get(), s0, "name", doc_name.c_str());
        yyjson_mut_obj_add_val(mdoc.get(), s0, "objects", objs_arr);
        yyjson_mut_arr_append(scenes, s0);
        yyjson_mut_obj_add_val(mdoc.get(), root, "scenes", scenes);

        btk::core::write_text_atomic(stage / "manifest.json", mdoc.dump(true) + "\n");

        // unpack_info.json
        btk::core::JsonMutDoc udoc;
        yyjson_mut_val* uroot = yyjson_mut_obj(udoc.get());
        yyjson_mut_doc_set_root(udoc.get(), uroot);
        yyjson_mut_obj_add_int(udoc.get(), uroot, "schema_version", 1);
        yyjson_mut_obj_add_strcpy(udoc.get(), uroot, "source", res.source_name.c_str());
        const std::string src_sha = btk::core::sha256_file(source);
        yyjson_mut_obj_add_strcpy(udoc.get(), uroot, "source_sha256", src_sha.c_str());
        btk::core::write_text_atomic(stage / "unpack_info.json", udoc.dump(true) + "\n");

        // Atomic publish
        std::error_code ec;
        bool had_existing = std::filesystem::exists(out_dir, ec);
        if (had_existing) {
            std::filesystem::rename(out_dir, backup);
        }
        try {
            std::filesystem::rename(stage, out_dir);
        } catch (...) {
            if (had_existing && std::filesystem::exists(backup, ec)) {
                std::filesystem::rename(backup, out_dir, ec);
            }
            throw;
        }
        std::filesystem::remove_all(backup, ec);
    } catch (...) {
        std::error_code ec;
        std::filesystem::remove_all(stage, ec);
        throw;
    }

    return res;
}

std::string UnpackResult::to_json(bool pretty) const {
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_strcpy(doc.get(), root, "source_name", source_name.c_str());
    auto os = out_dir.string();
    yyjson_mut_obj_add_strcpy(doc.get(), root, "out_dir", os.c_str());
    yyjson_mut_val* cnt = yyjson_mut_obj(doc.get());
    yyjson_mut_obj_add_uint(doc.get(), cnt, "objects", counts.objects);
    yyjson_mut_obj_add_uint(doc.get(), cnt, "meshes", counts.meshes);
    yyjson_mut_obj_add_uint(doc.get(), cnt, "shared_mesh_objects", counts.shared_mesh_objects);
    yyjson_mut_obj_add_uint(doc.get(), cnt, "materials", counts.materials);
    yyjson_mut_obj_add_uint(doc.get(), cnt, "textures_embedded", counts.textures_embedded);
    yyjson_mut_obj_add_uint(doc.get(), cnt, "textures_external", counts.textures_external);
    yyjson_mut_obj_add_uint(doc.get(), cnt, "groups", counts.groups);
    yyjson_mut_obj_add_uint(doc.get(), cnt, "scripts", counts.scripts);
    yyjson_mut_obj_add_uint(doc.get(), cnt, "behaviors", counts.behaviors);
    yyjson_mut_obj_add_uint(doc.get(), cnt, "data_arrays", counts.data_arrays);
    yyjson_mut_obj_add_val(doc.get(), root, "counts", cnt);
    yyjson_mut_val* wa = yyjson_mut_arr(doc.get());
    for (const auto& w : warnings) yyjson_mut_arr_add_strcpy(doc.get(), wa, w.c_str());
    yyjson_mut_obj_add_val(doc.get(), root, "warnings", wa);
    return doc.dump(pretty);
}

} // namespace btk::extract
