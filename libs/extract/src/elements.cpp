#include "btk/extract/elements.hpp"

#include "resource_cuts.hpp"
#include "btk/core/config.hpp"
#include "btk/core/embedded_assets.hpp"
#include "btk/core/geometry.hpp"
#include "btk/core/json_util.hpp"
#include "btk/core/project.hpp"
#include "btk/extract/materials.hpp"
#include "btk/extract/scene.hpp"
#include "btk/game/catalog.hpp"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <set>
#include <sstream>
#include <stdexcept>

namespace btk::extract {

namespace {

std::string to_lower(std::string_view s) {
    std::string out(s);
    for (char& c : out) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return out;
}

std::filesystem::path make_stage_dir(const std::filesystem::path& parent, std::string_view prefix) {
    static std::atomic<uint64_t> s_seq{0};
    auto p = parent / (std::string(prefix) + std::to_string(
        std::chrono::steady_clock::now().time_since_epoch().count()) + "-" + std::to_string(++s_seq));
    std::filesystem::create_directories(p);
    return p;
}

std::string read_file_str(const std::filesystem::path& p) {
    std::ifstream in(p, std::ios::binary);
    if (!in) return {};
    std::ostringstream oss;
    oss << in.rdbuf();
    return oss.str();
}

std::optional<std::string> match_element_kind_strict(std::string_view name) {
    if (name == "SkyLayer") return std::string("SkyLayer");
    const auto& gc = btk::game::catalog();
    auto check_list = [&](const std::vector<std::string>& list) -> std::optional<std::string> {
        for (const auto& k : list) {
            if (name.size() > k.size() + 1 && name.starts_with(k) && name[k.size()] == '_') {
                std::string_view rest = name.substr(k.size() + 1);
                if (!rest.empty() && std::all_of(rest.begin(), rest.end(), [](unsigned char c) {
                        return std::isdigit(c) != 0;
                    })) {
                    return k;
                }
            }
        }
        return std::nullopt;
    };
    if (auto m = check_list(gc.markers)) return m;
    return check_list(gc.element_kinds);
}

} // namespace

std::filesystem::path game_elements_cache_dir(const std::filesystem::path& game) {
    std::error_code ec;
    auto canon = std::filesystem::weakly_canonical(game, ec);
    const std::string key = (ec ? game : canon).string() + ":catalog-cuts-v1";
    const std::string tag = btk::core::sha256_text(key).substr(0, 12);
    return btk::core::cache_dir() / "elements" / tag;
}

RetailLevels::RetailLevels(std::filesystem::path game, const btk::core::Nmo& nmo)
    : game_(std::filesystem::weakly_canonical(game)), nmo_(nmo) {
    const auto lvl_dir = game_ / "3D Entities" / "Level";
    std::error_code ec;
    if (std::filesystem::is_directory(lvl_dir, ec)) {
        for (const auto& ent : std::filesystem::directory_iterator(lvl_dir, ec)) {
            if (!ent.is_regular_file()) continue;
            const std::string fn = ent.path().filename().string();
            const std::string lo = to_lower(fn);
            if (lo.starts_with("level_") && lo.ends_with(".nmo")) {
                files_.push_back(ent.path());
                by_name_[lo] = ent.path();
            }
        }
        std::sort(files_.begin(), files_.end());
    }
}

std::optional<std::filesystem::path> RetailLevels::by_name(std::string_view lower_name) const {
    auto it = by_name_.find(to_lower(lower_name));
    if (it == by_name_.end()) return std::nullopt;
    return it->second;
}

const std::map<std::string, RetailLevels::ObjMeta>& RetailLevels::objects(
    const std::filesystem::path& level_path) {
    const std::string key = std::filesystem::weakly_canonical(level_path).string();
    if (auto it = cache_.find(key); it != cache_.end()) return it->second;

    std::map<std::string, ObjMeta> out;
    for (const auto& eo : export_objects_with_fields(nmo_, level_path, "CK3dObject")) {
        ObjMeta m;
        m.id = eo.id;
        if (auto it = eo.fields.find("current_mesh"); it != eo.fields.end() && it->second) {
            if (yyjson_val* v = yyjson_obj_get(it->second, "value")) {
                if (yyjson_is_int(v)) m.current_mesh = static_cast<uint32_t>(yyjson_get_sint(v));
                else if (yyjson_is_str(v)) {
                    try { m.current_mesh = static_cast<uint32_t>(std::stoul(yyjson_get_str(v))); } catch (...) {}
                }
            }
        }
        if (auto it = eo.fields.find("world_matrix"); it != eo.fields.end() && it->second) {
            if (yyjson_val* v = yyjson_obj_get(it->second, "value"); v && yyjson_is_str(v)) {
                m.matrix = parse_matrix_text({yyjson_get_str(v), yyjson_get_len(v)});
            }
        }
        if (auto it = eo.fields.find("visibility_flags"); it != eo.fields.end() && it->second) {
            if (yyjson_val* v = yyjson_obj_get(it->second, "value"); v && yyjson_is_str(v)) {
                m.visibility.assign(yyjson_get_str(v), yyjson_get_len(v));
            }
        }
        out.emplace(eo.name, std::move(m));
    }
    return cache_.emplace(key, std::move(out)).first->second;
}

void copy_mesh_asset(
    const btk::core::Nmo& nmo,
    const std::filesystem::path& level_path,
    uint32_t mesh_id,
    std::string_view kind,
    const std::filesystem::path& out_dir) {
    std::filesystem::create_directories(out_dir);
    auto tmp = make_stage_dir(std::filesystem::temp_directory_path(), "btk_mesh_");
    struct Clean { std::filesystem::path p; ~Clean() { std::error_code e; std::filesystem::remove_all(p, e); } } cl{tmp};

    (void)nmo.run({"mesh", "export", "--id", std::to_string(mesh_id), "--out-dir", tmp.string(), level_path.string()});
    std::filesystem::path obj_src, mtl_src;
    for (const auto& e : std::filesystem::directory_iterator(tmp)) {
        if (e.path().extension() == ".obj") obj_src = e.path();
        else if (e.path().extension() == ".mtl") mtl_src = e.path();
    }
    if (obj_src.empty()) {
        throw std::runtime_error("mesh export produced no .obj for mesh #" + std::to_string(mesh_id));
    }
    std::string obj_text = read_file_str(obj_src);
    std::istringstream iss(obj_text);
    std::ostringstream oss;
    std::string line;
    while (std::getline(iss, line)) {
        if (line.rfind("mtllib ", 0) == 0) {
            oss << "mtllib " << kind << ".mtl\n";
        } else {
            oss << line << "\n";
        }
    }
    btk::core::write_text_atomic(out_dir / (std::string(kind) + ".obj"), oss.str());
    if (!mtl_src.empty()) {
        btk::core::write_text_atomic(out_dir / (std::string(kind) + ".mtl"), read_file_str(mtl_src));
    }
}

// Native pads are part of a larger retail floor. Keep triangles wholly
// inside the marker window, then snap the seam to the measured funnel.
static void cut_pad(const std::filesystem::path& obj, const RetailLevels::ObjMeta& floor,
                    const RetailLevels::ObjMeta& marker, yyjson_val* spec) {
    using namespace btk::core;
    const auto& m = marker.matrix;
    const double hx = json_num(spec, "half_x").value(), hz = json_num(spec, "half_z").value();
    auto snap = [&](double value, std::size_t axis) {
        auto* targets = yyjson_arr_get(yyjson_obj_get(spec, "snap"), axis);
        for (std::size_t k = 0; k < yyjson_arr_size(targets); ++k) {
            auto* item = yyjson_arr_get(targets, k);
            const double target = yyjson_get_num(yyjson_is_arr(item) ? yyjson_arr_get(item, 0) : item);
            const double tolerance = yyjson_is_arr(item) ? yyjson_get_num(yyjson_arr_get(item, 1)) : 0.06;
            if (std::abs(std::abs(value) - target) <= tolerance) return std::copysign(target, value);
        }
        return value;
    };
    std::vector<CutFace> cut;
    for (const auto& tri : read_obj(obj)) {
        std::array<MeshCorner,3> corners{};
        bool keep = true;
        for (int k = 0; k < 3; ++k) {
            const auto p = place_point(floor.matrix, tri.points[k]);
            if (std::abs(p.x - m[12]) > hx || std::abs(p.z - m[14]) > hz) { keep = false; break; }
            auto& corner = corners[k];
            corner.point = {snap(p.x-m[12], 0), snap(p.y-m[13], 1), snap(p.z-m[14], 2)};
            if (tri.uvs) corner.uv = (*tri.uvs)[k];
            if (tri.normals) {
                const auto normal = world_normal(floor.matrix, (*tri.normals)[k]);
                corner.normal = normal;
            }
        }
        if (keep) cut.push_back({tri.material.value_or(""),corners});
    }
    const auto path = obj.parent_path()/(obj.stem().string()+".mtl");
    write_cut(obj,cut,std::filesystem::is_regular_file(path) ? read_file_str(path) : "");
}

std::map<std::string, std::string> export_elements(
    RetailLevels& levels,
    const std::filesystem::path& out_dir) {
    std::filesystem::create_directories(out_dir);
    std::map<std::string, std::string> found;

    // 1. Export cataloged mesh-method resources and record resource_index.json
    btk::core::JsonMutDoc idx_doc;
    yyjson_mut_val* idx_root = yyjson_mut_obj(idx_doc.get());
    yyjson_mut_doc_set_root(idx_doc.get(), idx_root);
    yyjson_mut_obj_add_int(idx_doc.get(), idx_root, "schema_version", 1);
    std::map<std::string, btk::core::Vec3d> centers;
    const auto scratch = make_stage_dir(std::filesystem::temp_directory_path(), "btk_cut_");
    struct Cleanup { std::filesystem::path path; ~Cleanup() {
        std::error_code ec;
        std::filesystem::remove_all(path,ec);
    } } cleanup{scratch};
    yyjson_mut_val* res_obj = yyjson_mut_obj(idx_doc.get());

    std::map<std::string, std::string> source_hashes;
    if (auto cat_txt = btk::core::load_asset_text("data/resource_catalog.json"); cat_txt.has_value()) {
        auto cdoc = btk::core::JsonDoc::parse(*cat_txt);
        yyjson_val* resources = yyjson_obj_get(cdoc.root(), "resources");
        if (resources && yyjson_is_obj(resources)) {
            std::size_t ri = 0, rm = 0;
            yyjson_val* rk = nullptr;
            yyjson_val* rv = nullptr;
            yyjson_obj_foreach(resources, ri, rm, rk, rv) {
                std::string rname(yyjson_get_str(rk), yyjson_get_len(rk));
                std::string desc_sha = btk::core::canonical_json_sha256(rv);
                yyjson_mut_val* rec = yyjson_mut_obj(idx_doc.get());
                yyjson_mut_obj_add_strcpy(idx_doc.get(), rec, "description_sha256", desc_sha.c_str());

                std::set<std::string> sources;
                yyjson_mut_val* assets_map = yyjson_mut_obj(idx_doc.get());
                if (yyjson_val* parts = yyjson_obj_get(rv, "parts"); parts && yyjson_is_arr(parts)) {
                    std::size_t pi = 0, pm = 0;
                    yyjson_val* pv = nullptr;
                    yyjson_arr_foreach(parts, pi, pm, pv) {
                        std::string pname(btk::core::json_str(pv, "name").value_or(""));
                        yyjson_val* ext = yyjson_obj_get(pv, "extract");
                        if (!ext || !yyjson_is_obj(ext)) continue;
                        if (auto path = btk::core::json_str(ext, "file")) sources.emplace(*path);
                        const auto method = btk::core::json_str(ext, "method").value_or("");
                        if (method == "contained-faces" || method == "clip-and-close" ||
                            method == "chain" || method == "decoration") {
                            const auto source = levels.game() / std::string(btk::core::json_str(ext,"file").value());
                            if (std::filesystem::is_regular_file(source) &&
                                extract_cut(levels, source, out_dir, scratch, pname, ext, centers)) {
                                const auto file = pname + ".obj";
                                found[pname] = source.filename().string();
                                yyjson_mut_obj_add(assets_map,
                                    yyjson_mut_strcpy(idx_doc.get(),file.c_str()),
                                    yyjson_mut_strcpy(idx_doc.get(), btk::core::sha256_file(out_dir/file).c_str()));
                            }
                            continue;
                        }
                        if (method == "mesh" || method == "marker-cut") {
                            std::string frel(btk::core::json_str(ext, "file").value_or(""));
                            std::string oname(btk::core::json_str(ext, "object").value_or(""));
                            const auto src_path = levels.game() / frel;
                            if (std::filesystem::is_regular_file(src_path)) {
                                const auto& objs = levels.objects(src_path);
                                auto oit = objs.find(oname);
                                if (oit != objs.end() && oit->second.current_mesh != 0) {
                                    copy_mesh_asset(levels.nmo(), src_path, oit->second.current_mesh, pname, out_dir);
                                    if (method == "marker-cut") {
                                        const std::string frame(btk::core::json_str(ext, "frame_object").value());
                                        cut_pad(out_dir / (pname + ".obj"), oit->second, objs.at(frame), ext);
                                    }
                                    found[pname] = src_path.filename().string() + ":" + oname;
                                    const auto obj_p = out_dir / (pname + ".obj");
                                    if (std::filesystem::is_regular_file(obj_p)) {
                                        std::string h = btk::core::sha256_file(obj_p);
                                        yyjson_mut_obj_add(
                                            assets_map,
                                            yyjson_mut_strcpy(idx_doc.get(), (pname + ".obj").c_str()),
                                            yyjson_mut_strcpy(idx_doc.get(), h.c_str()));
                                    }
                                }
                            }
                        }
                    }
                }
                auto* source_map = yyjson_mut_obj(idx_doc.get());
                for (const auto& rel : sources) {
                    if (!std::filesystem::is_regular_file(levels.game() / rel)) continue;
                    auto& hash = source_hashes[rel];
                    if (hash.empty()) hash = btk::core::sha256_file(levels.game() / rel);
                    yyjson_mut_obj_add(source_map, yyjson_mut_strcpy(idx_doc.get(), rel.c_str()),
                                       yyjson_mut_strcpy(idx_doc.get(), hash.c_str()));
                }
                yyjson_mut_obj_add_val(idx_doc.get(), rec, "sources", source_map);
                yyjson_mut_obj_add_val(idx_doc.get(), rec, "assets", assets_map);
                yyjson_mut_obj_add(res_obj, yyjson_mut_strcpy(idx_doc.get(), rname.c_str()), rec);
            }
        }
    }
    yyjson_mut_obj_add_val(idx_doc.get(), idx_root, "resources", res_obj);

    // 2. Scan retail levels for any remaining native element / marker / SkyLayer kinds
    const auto& gc = btk::game::catalog();
    std::size_t target_count = found.size() + gc.markers.size() + gc.element_kinds.size() + 1;
    for (const auto& lvl : levels.files()) {
        for (const auto& [name, meta] : levels.objects(lvl)) {
            if (meta.current_mesh == 0) continue;
            auto kind = match_element_kind_strict(name);
            if (!kind.has_value() || found.count(*kind) > 0) continue;
            copy_mesh_asset(levels.nmo(), lvl, meta.current_mesh, *kind, out_dir);
            found[*kind] = lvl.filename().string() + ":" + name;
        }
        if (found.size() >= target_count) break;
    }

    btk::core::write_text_atomic(out_dir / "resource_index.json", idx_doc.dump(true) + "\n");
    return found;
}

std::vector<std::string> stale_resources(
    const std::filesystem::path& folder, const std::filesystem::path& game) {
    const auto idx_path = folder / "resource_index.json";
    if (!std::filesystem::is_regular_file(idx_path)) return {"the index"};
    try {
        auto idoc = btk::core::JsonDoc::parse(read_file_str(idx_path));
        if (btk::core::json_int(idoc.root(), "schema_version") != 1) return {"the index"};
        yyjson_val* recs = yyjson_obj_get(idoc.root(), "resources");
        if (!recs || !yyjson_is_obj(recs)) return {"the index"};

        auto cat_txt = btk::core::load_asset_text("data/resource_catalog.json");
        if (!cat_txt.has_value()) return {};
        auto cdoc = btk::core::JsonDoc::parse(*cat_txt);
        yyjson_val* described = yyjson_obj_get(cdoc.root(), "resources");
        if (!described || !yyjson_is_obj(described)) return {};

        std::vector<std::string> stale;
        std::map<std::string, std::string> hashes;
        std::size_t i = 0, m = 0;
        yyjson_val* k = nullptr;
        yyjson_val* spec = nullptr;
        yyjson_obj_foreach(described, i, m, k, spec) {
            std::string name(yyjson_get_str(k), yyjson_get_len(k));
            auto* v = yyjson_obj_getn(recs, name.data(), name.size());
            if (!yyjson_is_obj(v)) {
                stale.push_back(name);
                continue;
            }
            size_t pi, pn;
            yyjson_val* part;
            bool missing = false;
            yyjson_arr_foreach(yyjson_obj_get(spec, "parts"), pi, pn, part) {
                const auto file = std::string(btk::core::json_str(part, "name").value()) + ".obj";
                if (!game.empty()) {
                    const std::string rel(btk::core::json_str(yyjson_obj_get(part, "extract"), "file").value());
                    auto& hash = hashes[rel];
                    if (hash.empty() && std::filesystem::is_regular_file(game / rel))
                        hash = btk::core::sha256_file(game / rel);
                    if (hash.empty() || btk::core::json_str(yyjson_obj_get(v, "sources"), rel.c_str()) != hash) {
                        missing = true;
                        break;
                    }
                }
                auto expected = btk::core::json_str(yyjson_obj_get(v, "assets"), file.c_str());
                if (!expected || !std::filesystem::is_regular_file(folder/file) ||
                    btk::core::sha256_file(folder/file) != *expected) {
                    missing = true;
                    break;
                }
            }
            auto stored_sha = btk::core::json_str(v, "description_sha256").value_or("");
            if (missing || stored_sha != btk::core::canonical_json_sha256(spec)) {
                stale.push_back(std::move(name));
            }
        }
        std::sort(stale.begin(), stale.end());
        return stale;
    } catch (...) {
        return {"the index"};
    }
}

std::filesystem::path cached_elements(
    const std::filesystem::path& game,
    const btk::core::Nmo& nmo,
    const std::function<void(const std::string&)>& log) {
    const auto folder = game_elements_cache_dir(game);
    std::vector<std::string> stale;
    if (std::filesystem::is_regular_file(folder / "resource_index.json")) {
        stale = stale_resources(folder, game);
        if (stale.empty()) return folder;
    }
    RetailLevels levels(game, nmo);
    if (levels.files().empty()) {
        throw std::runtime_error("no Level_*.NMO under " + (game / "3D Entities" / "Level").string());
    }
    if (!stale.empty()) {
        for (const auto& f : levels.files()) {
            if (std::filesystem::is_regular_file(f.string() + ".orig")) {
                throw std::runtime_error(
                    "cached elements are stale but retail level was replaced with a custom level: " +
                    f.filename().string());
            }
        }
    }
    if (log) {
        log((stale.empty() ? "extracting game meshes once into " : "re-extracting game meshes into ") +
            folder.string());
    }
    std::filesystem::create_directories(folder.parent_path());
    auto staging = make_stage_dir(folder.parent_path(), ".elements-");
    auto retired = folder.parent_path() / (staging.filename().string() + "-old");
    try {
        (void)export_elements(levels, staging);
        if (auto missing = stale_resources(staging, game); !missing.empty()) {
            throw std::runtime_error("incomplete element export: " + missing.front());
        }
        std::error_code ec;
        if (std::filesystem::exists(folder, ec)) {
            std::filesystem::rename(folder, retired, ec);
        }
        std::filesystem::rename(staging, folder, ec);
        if (ec && !std::filesystem::is_regular_file(folder / "resource_index.json")) {
            throw std::runtime_error("failed to publish elements cache: " + ec.message());
        }
    } catch (...) {
        std::error_code e;
        std::filesystem::remove_all(staging, e);
        if (std::filesystem::exists(retired, e) && !std::filesystem::exists(folder, e)) {
            std::filesystem::rename(retired, folder, e);
        }
        throw;
    }
    std::error_code e;
    std::filesystem::remove_all(staging, e);
    std::filesystem::remove_all(retired, e);
    return folder;
}

} // namespace btk::extract
