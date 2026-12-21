#include "layout_internal.hpp"
#include "scene_tracks.hpp"
#include "scene_art.hpp"
#include "scene_inlays.hpp"
#include "scene_rooms.hpp"
#include "btk/core/bridge.hpp"
#include "btk/core/machine.hpp"
#include "btk/core/puzzle.hpp"
#include "scene_graphs.hpp"
#include "scene_evidence.hpp"
#include "scene_transaction.hpp"

#include "btk/core/geometry.hpp"
#include "btk/core/embedded_assets.hpp"
#include "btk/core/json_util.hpp"
#include "btk/core/obj.hpp"
#include "btk/core/project.hpp"
#include "btk/game/catalog.hpp"
#include "btk/route/analysis.hpp"
#include "btk/route/falls.hpp"
#include "btk/route/shadow_split.hpp"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <numbers>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>

namespace btk::route::detail {
namespace fs = std::filesystem;

btk::core::MeshBuilder floor_underside(const std::filesystem::path& file) {
    btk::core::MeshBuilder bottom;
    for (const auto& tri : btk::core::read_obj(file)) {
        const auto mat = tri.material.value_or("");
        if (!mat.starts_with("Floor_Top") && !mat.starts_with("Floor_Trafo") &&
            !mat.starts_with("Modul01_Floor")) {
            continue;
        }
        const auto& p = tri.points;
        const auto normal = v_cross(v_sub(p[1], p[0]), v_sub(p[2], p[0]));
        if (v_dot(normal, normal) <= 1e-12) continue;
        const auto up = tri.normals
            ? ((*tri.normals)[0].y + (*tri.normals)[1].y + (*tri.normals)[2].y) / 3.0
            : btk::core::obj_unit(normal).y;
        if (up <= 0.5) continue;
        auto corner = [](btk::core::Vec3d v) -> btk::core::MeshCorner {
            return {{v.x, v.y - 5.0, v.z}, {v.x / 5.0, v.z / 5.0}, btk::core::Vec3d{0.0, -1.0, 0.0}};
        };
        bottom.add_triangle("Floor_Side", {0.0, -1.0, 0.0}, corner(p[0]), corner(p[2]), corner(p[1]));
    }
    return bottom;
}

namespace {

// A scene source refers only to local files or to the caller's elements cache.
fs::path input_path(const fs::path& root, std::string_view rel) {
    const fs::path path(rel);
    if (rel.empty() || path.has_root_path() || rel.find('\0') != std::string_view::npos)
        throw std::invalid_argument("expected a relative scene input path");
    const auto file = fs::canonical(root / path);
    auto local = file.lexically_relative(fs::canonical(root));
    if (local.empty() || *local.begin() == ".." || !fs::is_regular_file(file))
        throw std::invalid_argument("invalid scene input: " + path.string());
    return file;
}

void emit_mesh(yyjson_val* spec, const fs::path& root, const BuildRouteOptions& opts,
               const fs::path& output, SceneEvidence& evidence, SceneTransaction& transaction) {
    auto source = btk::core::json_str(spec, "source");
    auto element = btk::core::json_str(spec, "element");
    if (source.has_value() == element.has_value())
        throw std::invalid_argument("specify exactly one of source or element");
    if (element && !opts.elements_dir) throw std::invalid_argument("element requires --elements");
    const auto file = element ? input_path(*opts.elements_dir, *element) : input_path(root, *source);
    if (file.extension() != ".obj") throw std::invalid_argument("expected OBJ input");
    auto key = evidence.mesh(output.filename().string(), spec, file, element.has_value());
    if (transaction.reuse(output.filename().string(), key)) return;
    auto* faces = yyjson_obj_get(spec, "faces");
    if (btk::core::json_bool(spec, "underside").value_or(false)) {
        if (faces) throw std::invalid_argument("cannot select faces of an underside");
        auto bottom = floor_underside(file);
        if (!bottom.face_count()) throw std::invalid_argument("empty underside");
        bottom.write_obj(output);
    } else if (faces) {
        // Face IDs are tied to the source ordering. Refuse a stale selection.
        if (!yyjson_is_arr(faces) || !yyjson_arr_size(faces) ||
            btk::core::json_str(spec, "sha256") != btk::core::sha256_file(file))
            throw std::invalid_argument("invalid face list or source digest mismatch");
        const auto triangles = btk::core::read_obj(file);
        std::set<std::size_t> used;
        btk::core::MeshBuilder mesh;
        std::size_t i, n;
        yyjson_val* face;
        yyjson_arr_foreach(faces, i, n, face) {
            if (!yyjson_is_uint(face) || yyjson_get_uint(face) >= triangles.size() ||
                !used.insert(yyjson_get_uint(face)).second)
                throw std::invalid_argument("duplicate or out-of-bounds triangle at faces[" + std::to_string(i) + "]");
            const auto& tri = triangles[yyjson_get_uint(face)];
            auto corner = [&](int k) {
                btk::core::MeshCorner c;
                c.point = tri.points[k];
                if (tri.uvs) c.uv = (*tri.uvs)[k];
                if (tri.normals) c.normal = (*tri.normals)[k];
                return c;
            };
            mesh.add_triangle(tri.material.value_or(""), {}, corner(0), corner(1), corner(2));
        }
        mesh.write_obj(output);
    } else {
        fs::copy_file(file, output);
    }
    if (btk::core::json_bool(spec, "simplify_normals").value_or(false))
        btk::core::drop_derivable_normals(output);
}

// Walk the instantiated graph. The target pin references a local symbol, not a display name.
void physical_targets(yyjson_val* graph, std::map<std::string, std::string> symbols,
                      std::set<std::string>& targets, size_t& unresolved) {
    size_t i, n;
    yyjson_val* item;
    yyjson_arr_foreach(yyjson_obj_get(graph, "local_parameters"), i, n, item) {
        auto sym = core::json_str(item, "sym");
        if (sym) symbols[std::string(*sym)] = core::json_str(yyjson_obj_get(item, "object"), "name").value_or("");
    }
    yyjson_arr_foreach(yyjson_obj_get(graph, "sub_behaviors"), i, n, item) {
        if (yyjson_obj_get(item, "sub_behaviors")) physical_targets(item, symbols, targets, unresolved);
        if (core::json_str(item, "block_guid") != "{7522370E-37EC15EC}") continue;
        auto pin = yyjson_obj_get(item, "target_parameter");
        auto it = symbols.find(std::string(core::json_str(pin, "source").value_or("")));
        if (it != symbols.end() && !it->second.empty()) targets.insert(it->second);
        else ++unresolved;
    }
}

// Explicit groups (including an empty list for decoration) always win.
void fill_track_groups(yyjson_mut_doc* doc, yyjson_mut_val* manifest, const SceneTracks& tracks) {
    if (tracks.group_presets.empty()) return;
    const auto& presets = game::catalog().group_presets;
    auto* groups = yyjson_mut_obj_get(manifest, "groups");
    if (groups && !yyjson_mut_is_arr(groups)) throw std::invalid_argument("expected manifest.groups array");
    std::set<std::string> declared;
    std::size_t i, n, j, m;
    yyjson_mut_val *group, *scene, *obj;
    yyjson_mut_arr_foreach(groups, i, n, group) {
        auto* name = yyjson_mut_is_str(group) ? group : yyjson_mut_obj_get(group, "name");
        if (yyjson_mut_is_str(name)) declared.emplace(yyjson_mut_get_str(name));
    }
    yyjson_mut_arr_foreach(yyjson_mut_obj_get(manifest, "scenes"), i, n, scene) {
        yyjson_mut_arr_foreach(yyjson_mut_obj_get(scene, "objects"), j, m, obj) {
            if (yyjson_mut_obj_get(obj, "groups")) continue;
            auto* file = yyjson_mut_obj_get(yyjson_mut_obj_get(obj, "mesh"), "obj");
            if (!yyjson_mut_is_str(file)) continue;
            auto it = tracks.group_presets.find(yyjson_mut_get_str(file));
            if (it == tracks.group_presets.end()) continue;
            auto* list = yyjson_mut_obj_add_arr(doc, obj, "groups");
            for (const auto& name : presets.at(it->second)) {
                yyjson_mut_arr_add_strcpy(doc, list, name.c_str());
                if (!declared.insert(name).second) continue;
                if (!groups) groups = yyjson_mut_obj_add_arr(doc, manifest, "groups");
                auto* entry = yyjson_mut_arr_add_obj(doc, groups);
                yyjson_mut_obj_add_strcpy(doc, entry, "name", name.c_str());
            }
        }
    }
}

void fill_track_materials(yyjson_mut_doc* doc, yyjson_mut_val* manifest, std::set<std::string> needed) {
    if (needed.empty()) return;
    auto* materials = yyjson_mut_obj_get(manifest, "materials");
    if (!materials) materials = yyjson_mut_obj_add_arr(doc, manifest, "materials");
    if (!yyjson_mut_is_arr(materials)) throw std::invalid_argument("expected manifest.materials array");
    std::size_t i, n;
    yyjson_mut_val* material;
    yyjson_mut_arr_foreach(materials, i, n, material) {
        if (auto* name = yyjson_mut_get_str(yyjson_mut_obj_get(material, "name"))) needed.erase(name);
    }
    if (needed.empty()) return;
    auto data = core::load_asset_text("data/level_materials.json");
    if (!data) throw std::runtime_error("missing stock material presets");
    auto presets = core::JsonDoc::parse(*data);
    yyjson_val* item;
    yyjson_arr_foreach(yyjson_obj_get(presets.root(), "materials"), i, n, item) {
        if (needed.erase(std::string(core::json_str(item, "name").value_or(""))))
            yyjson_mut_arr_append(materials, yyjson_val_mut_copy(doc, item));
    }
    if (!needed.empty()) throw std::invalid_argument("unknown scene material: " + *needed.begin());
}

core::Mat4d read_mut_transform(yyjson_mut_val* obj) {
    core::Mat4d mat = core::kIdentityMat4d;
    auto* tr = yyjson_mut_obj_get(obj, "transform");
    if (!tr || !yyjson_mut_is_obj(tr)) return mat;
    if (auto* mv = yyjson_mut_obj_get(tr, "matrix"); mv && yyjson_mut_is_arr(mv) && yyjson_mut_arr_size(mv) == 16) {
        for (std::size_t k = 0; k < 16; ++k) mat[k] = yyjson_mut_get_num(yyjson_mut_arr_get(mv, k));
        return mat;
    }
    core::Vec3d pos{0, 0, 0}, rot{0, 0, 0}, scale{1, 1, 1};
    auto read3 = [](yyjson_mut_val* v, core::Vec3d& dst) {
        if (v && yyjson_mut_is_arr(v) && yyjson_mut_arr_size(v) >= 3) {
            dst = {yyjson_mut_get_num(yyjson_mut_arr_get(v, 0)),
                   yyjson_mut_get_num(yyjson_mut_arr_get(v, 1)),
                   yyjson_mut_get_num(yyjson_mut_arr_get(v, 2))};
        }
    };
    read3(yyjson_mut_obj_get(tr, "position"), pos);
    read3(yyjson_mut_obj_get(tr, "rotation_euler_deg"), rot);
    read3(yyjson_mut_obj_get(tr, "scale"), scale);
    const double d2r = std::numbers::pi / 180.0;
    const double cx = std::cos(rot.x * d2r), sx = std::sin(rot.x * d2r);
    const double cy = std::cos(rot.y * d2r), sy = std::sin(rot.y * d2r);
    const double cz = std::cos(rot.z * d2r), sz = std::sin(rot.z * d2r);
    auto rot_vec = [&](core::Vec3d v) -> core::Vec3d {
        const double y1 = v.y * cx - v.z * sx;
        const double z1 = v.y * sx + v.z * cx;
        const double x2 = v.x * cy + z1 * sy;
        const double z2 = -v.x * sy + z1 * cy;
        return {x2 * cz - y1 * sz, x2 * sz + y1 * cz, z2};
    };
    const auto ax = rot_vec({scale.x, 0, 0});
    const auto ay = rot_vec({0, scale.y, 0});
    const auto az = rot_vec({0, 0, scale.z});
    mat[0] = ax.x; mat[1] = ax.y; mat[2] = ax.z;
    mat[4] = ay.x; mat[5] = ay.y; mat[6] = ay.z;
    mat[8] = az.x; mat[9] = az.y; mat[10] = az.z;
    mat[12] = pos.x; mat[13] = pos.y; mat[14] = pos.z;
    return mat;
}

void apply_scene_death_zones(
    yyjson_val* source,
    yyjson_mut_doc* doc,
    yyjson_mut_val* manifest,
    const fs::path& stage,
    const std::set<std::string>& user_meshes,
    SceneEvidence& evidence,
    SceneTransaction& transaction,
    BuildRouteResult& result) {
    auto* dz = yyjson_obj_get(source, "death_zones");
    if (!dz) return;
    if (!yyjson_is_obj(dz)) throw std::invalid_argument("death_zones must be a JSON object");
    const bool replace = core::json_bool(dz, "replace").value_or(true);

    std::vector<Box6> corridors;
    if (auto* corr = yyjson_obj_get(dz, "corridors")) {
        if (!yyjson_is_arr(corr)) throw std::invalid_argument("death_zones.corridors must be an array");
        std::size_t ci = 0, cn = 0;
        yyjson_val* cv = nullptr;
        yyjson_arr_foreach(corr, ci, cn, cv) {
            yyjson_val* bv = yyjson_is_obj(cv) ? yyjson_obj_get(cv, "box") : cv;
            if (!bv || !yyjson_is_arr(bv) || yyjson_arr_size(bv) != 6)
                throw std::invalid_argument("death_zones.corridors[" + std::to_string(ci) + "] requires a 6-number box");
            Box6 box{};
            for (std::size_t k = 0; k < 6; ++k) {
                auto* num = yyjson_arr_get(bv, k);
                if (!yyjson_is_num(num) || !std::isfinite(yyjson_get_num(num)))
                    throw std::invalid_argument("death_zones.corridors[" + std::to_string(ci) + "] must be finite");
                box[k] = yyjson_get_num(num);
            }
            if (box[1] <= box[0] || box[3] <= box[2] || box[5] <= box[4])
                throw std::invalid_argument("death_zones.corridors[" + std::to_string(ci) + "] has inverted bounds");
            corridors.push_back(box);
        }
    }

    auto* scenes = yyjson_mut_obj_get(manifest, "scenes");
    auto* scene0 = scenes ? yyjson_mut_arr_get_first(scenes) : nullptr;
    auto* objects = scene0 ? yyjson_mut_obj_get(scene0, "objects") : nullptr;
    if (!objects || !yyjson_mut_is_arr(objects)) throw std::invalid_argument("death_zones requires scene objects");

    auto obj_has_group = [](yyjson_mut_val* obj, std::string_view gname) {
        auto* gs = yyjson_mut_obj_get(obj, "groups");
        if (!gs || !yyjson_mut_is_arr(gs)) return false;
        std::size_t i = 0, n = 0;
        yyjson_mut_val* v = nullptr;
        yyjson_mut_arr_foreach(gs, i, n, v) {
            if (yyjson_mut_is_str(v) && std::string_view(yyjson_mut_get_str(v), yyjson_mut_get_len(v)) == gname)
                return true;
        }
        return false;
    };

    std::map<std::string, std::string> mesh_by_obj;
    std::size_t i = 0, n = 0;
    yyjson_mut_val* obj = nullptr;
    yyjson_mut_arr_foreach(objects, i, n, obj) {
        auto* name_v = yyjson_mut_obj_get(obj, "name");
        auto* mesh_v = yyjson_mut_obj_get(obj, "mesh");
        auto* file_v = mesh_v ? yyjson_mut_obj_get(mesh_v, "obj") : nullptr;
        if (yyjson_mut_is_str(name_v) && yyjson_mut_is_str(file_v)) {
            mesh_by_obj.emplace(yyjson_mut_get_str(name_v), yyjson_mut_get_str(file_v));
        }
    }

    std::map<std::string, std::vector<core::Triangle>> obj_cache;
    std::vector<SupportLayerInput> support_layers;
    std::optional<MarkerPlacement> balloon;
    yyjson_mut_arr_foreach(objects, i, n, obj) {
        auto* name_v = yyjson_mut_obj_get(obj, "name");
        const std::string name = yyjson_mut_is_str(name_v) ? std::string(yyjson_mut_get_str(name_v)) : "";
        const core::Mat4d mat = read_mut_transform(obj);
        if (name == "PE_Balloon" || name.starts_with("PE_Balloon")) {
            const double hx = mat[0], hz = mat[2];
            const double hlen = std::hypot(hx, hz);
            core::Heading2 heading = hlen > 1e-6 ? core::Heading2{hx / hlen, hz / hlen} : core::Heading2{1.0, 0.0};
            balloon = MarkerPlacement{{mat[12], mat[13], mat[14]}, heading};
        }
        if (obj_has_group(obj, "DepthTestCubes")) continue;
        const bool is_floor = obj_has_group(obj, "Phys_Floors");
        const bool is_rail = obj_has_group(obj, "Phys_FloorRails");
        const bool is_stopper = obj_has_group(obj, "Phys_FloorStopper");
        if (!is_floor && !is_rail && !is_stopper) continue;

        auto* mesh_v = yyjson_mut_obj_get(obj, "mesh");
        if (!mesh_v || !yyjson_mut_is_obj(mesh_v)) continue;
        std::string file;
        if (auto* f = yyjson_mut_obj_get(mesh_v, "obj"); yyjson_mut_is_str(f)) {
            file = yyjson_mut_get_str(f);
        } else if (auto* ref = yyjson_mut_obj_get(mesh_v, "of"); yyjson_mut_is_str(ref)) {
            if (auto it = mesh_by_obj.find(yyjson_mut_get_str(ref)); it != mesh_by_obj.end()) file = it->second;
        }
        if (file.empty() || !fs::is_regular_file(stage / file)) continue;
        auto it = obj_cache.find(file);
        if (it == obj_cache.end()) it = obj_cache.emplace(file, core::read_obj(stage / file)).first;
        if (it->second.empty()) continue;

        std::vector<core::Triangle> wtris;
        wtris.reserve(it->second.size());
        for (const auto& t : it->second) {
            core::Triangle wt = t;
            for (auto& pt : wt.points) {
                pt = {
                    pt.x * mat[0] + pt.y * mat[4] + pt.z * mat[8] + mat[12],
                    pt.x * mat[1] + pt.y * mat[5] + pt.z * mat[9] + mat[13],
                    pt.x * mat[2] + pt.y * mat[6] + pt.z * mat[10] + mat[14],
                };
            }
            wtris.push_back(std::move(wt));
        }
        support_layers.push_back({name, 1, is_rail && !is_floor, std::move(wtris)});
    }
    if (support_layers.empty())
        throw std::invalid_argument("death_zones: no physical floor or rail surfaces found");

    const auto policy = parse_fall_policy(source, false, balloon);
    const auto fall_res = compute_layered_fall_boxes(support_layers, corridors, policy);

    std::set<std::string> used_names;
    std::set<std::string> removed_meshes;
    if (replace) {
        auto* kept = yyjson_mut_arr(doc);
        yyjson_mut_arr_foreach(objects, i, n, obj) {
            if (obj_has_group(obj, "DepthTestCubes")) {
                if (auto* mv = yyjson_mut_obj_get(obj, "mesh")) {
                    if (auto* fv = yyjson_mut_obj_get(mv, "obj"); yyjson_mut_is_str(fv))
                        removed_meshes.emplace(yyjson_mut_get_str(fv));
                }
                if (result.object_count > 0) --result.object_count;
                continue;
            }
            if (auto* nv = yyjson_mut_obj_get(obj, "name"); yyjson_mut_is_str(nv))
                used_names.emplace(yyjson_mut_get_str(nv));
            yyjson_mut_arr_append(kept, yyjson_mut_val_mut_copy(doc, obj));
        }
        yyjson_mut_obj_replace(scene0, yyjson_mut_str(doc, "objects"), kept);
        objects = yyjson_mut_obj_get(scene0, "objects");
        // Remove orphaned .obj files in stage no longer referenced by any remaining object.
        if (!removed_meshes.empty()) {
            std::set<std::string> still_used;
            std::size_t si = 0, sn = 0;
            yyjson_mut_val* sc = nullptr;
            yyjson_mut_arr_foreach(scenes, si, sn, sc) {
                std::size_t oi = 0, on = 0;
                yyjson_mut_val* item = nullptr;
                yyjson_mut_arr_foreach(yyjson_mut_obj_get(sc, "objects"), oi, on, item) {
                    if (auto* mv = yyjson_mut_obj_get(item, "mesh")) {
                        if (auto* fv = yyjson_mut_obj_get(mv, "obj"); yyjson_mut_is_str(fv))
                            still_used.emplace(yyjson_mut_get_str(fv));
                    }
                }
            }
            for (const auto& orphan : removed_meshes) {
                if (!still_used.contains(orphan)) {
                    std::error_code ec;
                    fs::remove(stage / orphan, ec);
                }
            }
        }
    } else {
        yyjson_mut_arr_foreach(objects, i, n, obj) {
            if (auto* nv = yyjson_mut_obj_get(obj, "name"); yyjson_mut_is_str(nv))
                used_names.emplace(yyjson_mut_get_str(nv));
        }
    }

    auto* groups = yyjson_mut_obj_get(manifest, "groups");
    if (!groups) groups = yyjson_mut_obj_add_arr(doc, manifest, "groups");
    bool has_dtc_group = false;
    yyjson_mut_val* g = nullptr;
    yyjson_mut_arr_foreach(groups, i, n, g) {
        auto* gn = yyjson_mut_is_str(g) ? g : yyjson_mut_obj_get(g, "name");
        if (yyjson_mut_is_str(gn) && std::string_view(yyjson_mut_get_str(gn)) == "DepthTestCubes") {
            has_dtc_group = true;
            break;
        }
    }
    if (!has_dtc_group) {
        auto* entry = yyjson_mut_arr_add_obj(doc, groups);
        yyjson_mut_obj_add_str(doc, entry, "name", "DepthTestCubes");
    }

    std::size_t qnum = 1;
    std::size_t fnum = 1;
    for (const auto& box : fall_res.boxes) {
        std::string fname;
        do {
            char buf[64];
            std::snprintf(buf, sizeof(buf), "fall_%02zu.obj", fnum++);
            fname = buf;
        } while (user_meshes.contains(fname));

        std::string qname;
        do {
            char buf[64];
            std::snprintf(buf, sizeof(buf), "Quader%02zu", qnum++);
            qname = buf;
        } while (!used_names.insert(qname).second);

        std::ostringstream ks;
        ks.precision(10);
        ks << "fall-box-v1:" << box[0] << ',' << box[1] << ',' << box[2] << ',' << box[3] << ',' << box[4] << ',' << box[5];
        const auto key = core::sha256_text(ks.str());
        evidence.mesh_key(fname, key);
        if (!transaction.reuse(fname, key)) write_box_obj(stage / fname, box);

        auto* item = yyjson_mut_arr_add_obj(doc, objects);
        yyjson_mut_obj_add_strcpy(doc, item, "name", qname.c_str());
        yyjson_mut_obj_add_str(doc, item, "class", "CK3dObject");
        yyjson_mut_obj_add_bool(doc, item, "visible", false);
        auto* g_arr = yyjson_mut_obj_add_arr(doc, item, "groups");
        yyjson_mut_arr_add_str(doc, g_arr, "DepthTestCubes");
        auto* m_obj = yyjson_mut_obj_add_obj(doc, item, "mesh");
        yyjson_mut_obj_add_strcpy(doc, m_obj, "obj", fname.c_str());
        auto* t_obj = yyjson_mut_obj_add_obj(doc, item, "transform");
        auto* p_arr = yyjson_mut_obj_add_arr(doc, t_obj, "position");
        yyjson_mut_arr_add_real(doc, p_arr, 0.0);
        yyjson_mut_arr_add_real(doc, p_arr, 0.0);
        yyjson_mut_arr_add_real(doc, p_arr, 0.0);
        ++result.object_count;
    }
}

void apply_scene_shadow_split(
    yyjson_val* source,
    yyjson_mut_doc* doc,
    yyjson_mut_val* manifest,
    const fs::path& stage,
    const std::set<std::string>& user_meshes,
    SceneEvidence& evidence,
    SceneTransaction& transaction,
    BuildRouteResult& result) {
    auto* ss = yyjson_obj_get(source, "shadow_split");
    if (!ss) return;
    double gap = kShadowVerticalGap;
    double height_band = shadow_rules().height_band;
    if (yyjson_is_bool(ss)) {
        if (!yyjson_get_bool(ss)) return;
    } else if (yyjson_is_obj(ss)) {
        if (auto g = core::json_num(ss, "gap")) {
            if (!std::isfinite(*g) || *g <= 0.0) throw std::invalid_argument("shadow_split.gap must be positive");
            gap = *g;
        }
        if (auto hb = core::json_num(ss, "height_band")) {
            if (!std::isfinite(*hb) || *hb <= 0.0) throw std::invalid_argument("shadow_split.height_band must be positive");
            height_band = *hb;
        }
    } else {
        throw std::invalid_argument("shadow_split must be a boolean or object");
    }

    auto* scenes = yyjson_mut_obj_get(manifest, "scenes");
    auto* scene0 = scenes ? yyjson_mut_arr_get_first(scenes) : nullptr;
    auto* objects = scene0 ? yyjson_mut_obj_get(scene0, "objects") : nullptr;
    if (!objects || !yyjson_mut_is_arr(objects)) return;

    auto obj_has_group = [](yyjson_mut_val* obj, std::string_view gname) {
        auto* gs = yyjson_mut_obj_get(obj, "groups");
        if (!gs || !yyjson_mut_is_arr(gs)) return false;
        std::size_t i = 0, n = 0;
        yyjson_mut_val* v = nullptr;
        yyjson_mut_arr_foreach(gs, i, n, v) {
            if (yyjson_mut_is_str(v) && std::string_view(yyjson_mut_get_str(v), yyjson_mut_get_len(v)) == gname)
                return true;
        }
        return false;
    };

    std::map<std::string, std::string> mesh_by_obj;
    std::set<std::string> used_names;
    std::set<std::string> used_files = user_meshes;
    std::size_t i = 0, n = 0;
    yyjson_mut_val* obj = nullptr;
    yyjson_mut_arr_foreach(objects, i, n, obj) {
        if (auto* nv = yyjson_mut_obj_get(obj, "name"); yyjson_mut_is_str(nv))
            used_names.emplace(yyjson_mut_get_str(nv));
        auto* mv = yyjson_mut_obj_get(obj, "mesh");
        auto* fv = mv ? yyjson_mut_obj_get(mv, "obj") : nullptr;
        if (yyjson_mut_is_str(fv)) {
            used_files.emplace(yyjson_mut_get_str(fv));
            if (auto* nv = yyjson_mut_obj_get(obj, "name"); yyjson_mut_is_str(nv))
                mesh_by_obj.emplace(yyjson_mut_get_str(nv), yyjson_mut_get_str(fv));
        }
    }

    struct Candidate {
        yyjson_mut_val* obj = nullptr;
        std::string name;
        std::string file;
        core::Mat4d mat = core::kIdentityMat4d;
        std::vector<core::Triangle> local_tris;
        std::vector<core::Triangle> world_tris;
        Box6 world_box{};
    };
    std::vector<Candidate> candidates;
    yyjson_mut_arr_foreach(objects, i, n, obj) {
        if (auto* vis = yyjson_mut_obj_get(obj, "visible"); vis && yyjson_mut_is_false(vis)) continue;
        if (!obj_has_group(obj, "Shadow") || obj_has_group(obj, "DepthTestCubes")) continue;
        auto* nv = yyjson_mut_obj_get(obj, "name");
        if (!yyjson_mut_is_str(nv)) continue;
        std::string name = yyjson_mut_get_str(nv);
        if (name.find("_View") != std::string::npos) continue;

        auto* mv = yyjson_mut_obj_get(obj, "mesh");
        if (!mv || !yyjson_mut_is_obj(mv)) continue;
        std::string file;
        if (auto* f = yyjson_mut_obj_get(mv, "obj"); yyjson_mut_is_str(f)) {
            file = yyjson_mut_get_str(f);
        } else if (auto* ref = yyjson_mut_obj_get(mv, "of"); yyjson_mut_is_str(ref)) {
            if (auto it = mesh_by_obj.find(yyjson_mut_get_str(ref)); it != mesh_by_obj.end()) file = it->second;
        }
        if (file.empty() || !fs::is_regular_file(stage / file)) continue;
        auto local_tris = core::read_obj(stage / file);
        if (local_tris.empty()) continue;

        const core::Mat4d mat = read_mut_transform(obj);
        std::vector<core::Triangle> world_tris;
        world_tris.reserve(local_tris.size());
        Box6 bb{1e30, -1e30, 1e30, -1e30, 1e30, -1e30};
        for (const auto& t : local_tris) {
            core::Triangle wt = t;
            for (auto& pt : wt.points) {
                pt = {
                    pt.x * mat[0] + pt.y * mat[4] + pt.z * mat[8] + mat[12],
                    pt.x * mat[1] + pt.y * mat[5] + pt.z * mat[9] + mat[13],
                    pt.x * mat[2] + pt.y * mat[6] + pt.z * mat[10] + mat[14],
                };
                bb[0] = std::min(bb[0], pt.x); bb[1] = std::max(bb[1], pt.x);
                bb[2] = std::min(bb[2], pt.y); bb[3] = std::max(bb[3], pt.y);
                bb[4] = std::min(bb[4], pt.z); bb[5] = std::max(bb[5], pt.z);
            }
            world_tris.push_back(std::move(wt));
        }
        candidates.push_back({obj, std::move(name), std::move(file), mat,
                              std::move(local_tris), std::move(world_tris), bb});
    }

    // Partition any receiver mesh that has intra-mesh vertical overlap or tall AABB bleed against another receiver.
    // Partitioning preserves the exact face multiset of the hidden Phys_Floors object for inspect_surfaces.
    for (std::size_t ci = 0; ci < candidates.size(); ++ci) {
        auto& cand = candidates[ci];
        const bool intra = triangles_have_vertical_overlap(cand.world_tris, gap);
        bool tall_bleed = false;
        if (!intra && (cand.world_box[3] - cand.world_box[2]) > height_band) {
            for (std::size_t oi = 0; oi < candidates.size(); ++oi) {
                if (oi != ci && aabb_shadow_hazard(cand.world_box, candidates[oi].world_box)) {
                    tall_bleed = true;
                    break;
                }
            }
        }
        if (!intra && !tall_bleed) continue;

        // Build non-overlapping partitions without modifying or clipping original triangles.
        std::vector<core::MeshBuilder> views;
        if (intra) {
            // Split in world-order? Local and world vertical overlap match for yaw/translation;
            // pass local_tris directly so transforms remain identical to the parent object.
            views = split_overlapping_triangles(cand.local_tris, gap);
        } else {
            // Bin by centroid Y into height_band layers while keeping original triangles intact.
            std::map<int, core::MeshBuilder> bins;
            for (std::size_t ti = 0; ti < cand.local_tris.size(); ++ti) {
                const auto& wt = cand.world_tris[ti];
                const double cy = (wt.points[0].y + wt.points[1].y + wt.points[2].y) / 3.0;
                const int b = static_cast<int>(std::floor(cy / height_band));
                const auto& lt = cand.local_tris[ti];
                const auto cr = core::v_cross(core::v_sub(lt.points[1], lt.points[0]),
                                              core::v_sub(lt.points[2], lt.points[0]));
                auto make_c = [&](std::size_t k) -> core::MeshCorner {
                    return {lt.points[k],
                            lt.uvs ? (*lt.uvs)[k] : core::Vec2d{0, 0},
                            lt.normals ? std::optional<core::Vec3d>((*lt.normals)[k]) : std::nullopt};
                };
                bins[b].add_triangle(lt.material.value_or("Floor_Top_Boderless"), core::obj_unit(cr),
                                     make_c(0), make_c(1), make_c(2));
            }
            for (auto& [_, mb] : bins) {
                if (mb.face_count() > 0) views.push_back(std::move(mb));
            }
        }
        if (views.size() < 2) continue;

        // Hide original physics object and strip Shadow from it; emit *_View1..K visible Shadow layers.
        yyjson_mut_obj_put(cand.obj, yyjson_mut_str(doc, "visible"), yyjson_mut_bool(doc, false));
        auto* kept_groups = yyjson_mut_arr(doc);
        if (auto* gs = yyjson_mut_obj_get(cand.obj, "groups"); gs && yyjson_mut_is_arr(gs)) {
            std::size_t gi = 0, gn = 0;
            yyjson_mut_val* gv = nullptr;
            yyjson_mut_arr_foreach(gs, gi, gn, gv) {
                if (yyjson_mut_is_str(gv) && std::string_view(yyjson_mut_get_str(gv)) == "Shadow") continue;
                yyjson_mut_arr_append(kept_groups, yyjson_mut_val_mut_copy(doc, gv));
            }
        }
        yyjson_mut_obj_replace(cand.obj, yyjson_mut_str(doc, "groups"), kept_groups);

        auto* orig_tr = yyjson_mut_obj_get(cand.obj, "transform");
        for (std::size_t vi = 0; vi < views.size(); ++vi) {
            const std::string vname = cand.name + "_View" + std::to_string(vi + 1);
            if (!used_names.insert(vname).second)
                throw std::invalid_argument("shadow_split view name collision: " + vname);
            const std::string vfile = vname + ".obj";
            if (!used_files.insert(vfile).second)
                throw std::invalid_argument("shadow_split mesh filename collision: " + vfile);

            const std::string obj_text = views[vi].to_obj_text();
            const std::string key = core::sha256_text("shadow-view-v1:" + obj_text);
            evidence.mesh_key(vfile, key);
            if (!transaction.reuse(vfile, key)) core::write_text_atomic(stage / vfile, obj_text);

            auto* item = yyjson_mut_arr_add_obj(doc, objects);
            yyjson_mut_obj_add_strcpy(doc, item, "name", vname.c_str());
            yyjson_mut_obj_add_str(doc, item, "class", "CK3dObject");
            yyjson_mut_obj_add_bool(doc, item, "visible", true);
            auto* g_arr = yyjson_mut_obj_add_arr(doc, item, "groups");
            yyjson_mut_arr_add_str(doc, g_arr, "Shadow");
            auto* m_obj = yyjson_mut_obj_add_obj(doc, item, "mesh");
            yyjson_mut_obj_add_strcpy(doc, m_obj, "obj", vfile.c_str());
            if (orig_tr) {
                yyjson_mut_obj_add_val(doc, item, "transform", yyjson_mut_val_mut_copy(doc, orig_tr));
            }
            ++result.object_count;
        }
    }
}

} // namespace

BuildRouteResult build_scene(yyjson_val* source, const fs::path& file_path, std::string_view digest,
                             const fs::path& out, const BuildRouteOptions& opts) {
    const auto root = opts.scene_asset_root.value_or(file_path.parent_path());
    SceneEvidence evidence(file_path, digest);
    RoomParts rooms;
    if (yyjson_obj_get(source, "inlays") || yyjson_obj_get(source, "details") || yyjson_obj_get(source, "rooms") || yyjson_obj_get(source, "machines") || yyjson_obj_get(source, "puzzles")) {
        rooms = expand_rooms(source);
        source = rooms.expanded.root();
    }
    auto* manifest = yyjson_obj_get(source, "manifest");
    auto* scenes = yyjson_obj_get(manifest, "scenes");
    auto* meshes = yyjson_obj_get(source, "meshes");
    if (!yyjson_is_obj(meshes) || !yyjson_is_arr(scenes) || !yyjson_arr_size(scenes))
        throw std::invalid_argument("scene requires manifest.scenes and meshes");
    BuildRouteResult result;
    SceneTransaction transaction(opts, result, out, file_path);
    const auto& stage = transaction.directory();
    result.manifest_path = out / "manifest.json";
    std::set<std::string> needed;
    std::size_t i, n;
    yyjson_val* scene;
    yyjson_arr_foreach(scenes, i, n, scene) {
        auto* objects = yyjson_obj_get(scene, "objects");
        if (!yyjson_is_arr(objects)) throw std::invalid_argument("missing scene objects");
        std::size_t j, count;
        yyjson_val* obj;
        yyjson_arr_foreach(objects, j, count, obj) {
            ++result.object_count;
            auto it = rooms.fields.find(std::string(core::json_str(obj, "name").value_or("")));
            evidence.instance(scene, obj, i, j, it == rooms.fields.end() ? "" : it->second);
            auto* mesh = yyjson_obj_get(obj, "mesh");
            if (auto name = btk::core::json_str(mesh, "obj")) needed.emplace(*name);
        }
    }
    yyjson_val* group;
    yyjson_arr_foreach(yyjson_obj_get(manifest, "groups"), i, n, group) {
        auto name = yyjson_is_str(group) ? std::string_view(yyjson_get_str(group))
                                        : btk::core::json_str(group, "name").value_or("");
        if (name.starts_with("Sector_")) ++result.sector_count;
    }
    for (const auto& name : needed) {
        const fs::path path(name);
        if (path.has_parent_path() || path.extension() != ".obj" || name.find('\0') != std::string::npos)
            throw std::invalid_argument("invalid scene mesh name: " + name);
        auto* spec = yyjson_obj_get(meshes, name.c_str());
        if (rooms.inlays.contains(name)) continue;
        if (yyjson_obj_get(spec, "sculpt")) {
            try {
                auto key = core::sha256_text("sculpt-v1:" + core::canonical_json_sha256(spec));
                evidence.mesh_key(name, key);
                if (!transaction.reuse(name, key)) sculpt_model(spec).write_obj(stage / name);
                for (const auto& tri : core::read_obj(stage / name)) rooms.materials.insert(tri.material.value());
            } catch (const std::exception& e) {
                throw std::invalid_argument("meshes." + name + ": " + e.what());
            }
            continue;
        }
        if (auto part = rooms.shapes.find(name); part != rooms.shapes.end()) {
            auto bytes = part->second.to_obj_text();
            auto key = core::sha256_text("room-v1:" + bytes);
            evidence.mesh_key(name, key);
            if (!transaction.reuse(name, key)) core::write_text_atomic(stage / name, bytes);
            continue;
        }
        if (yyjson_obj_get(spec, "sweep") || yyjson_obj_get(spec, "connect") ||
            yyjson_obj_get(spec, "jump") || yyjson_obj_get(spec, "junction") ||
            yyjson_obj_get(spec, "platform")) continue;
        try {
            emit_mesh(spec, root, opts, stage / path, evidence, transaction);
        } catch (const std::exception& e) {
            throw std::runtime_error("meshes." + name + ": " + e.what());
        }
    }
    if (needed.size() != yyjson_obj_size(meshes)) throw std::invalid_argument("unreferenced scene meshes");
    auto tracks = build_scene_tracks(meshes, scenes, stage, evidence, transaction);
    if (!rooms.inlays.empty()) build_inlays(rooms,scenes,tracks,evidence,transaction);
    if (auto* scripts = yyjson_obj_get(source, "graphs")) {
        if (!yyjson_is_arr(scripts)) throw std::invalid_argument("expected graph paths");
        btk::core::JsonMutDoc doc;
        auto* graph_root = yyjson_mut_obj(doc.get());
        yyjson_mut_doc_set_root(doc.get(), graph_root);
        yyjson_mut_obj_add_int(doc.get(), graph_root, "schema_version", 1);
        auto* arr = yyjson_mut_obj_add_arr(doc.get(), graph_root, "scripts");
        std::set<std::string> symbols, instances;
        yyjson_val* path;
        yyjson_arr_foreach(scripts, i, n, path) {
            const bool instance = yyjson_is_obj(path);
            auto* file = instance ? yyjson_obj_get(path, "template") : path;
            if (!yyjson_is_str(file)) throw std::invalid_argument("expected graph path or template");
            const std::string rel(yyjson_get_str(file), yyjson_get_len(file));
            auto graph_path = input_path(root, rel);
            evidence.dependency(graph_path, "graph", "/graphs/" + std::to_string(i) +
                                (instance ? "/template" : ""), "script_graphs.json");
            auto graph = btk::core::JsonDoc::parse_file(graph_path);
            try {
                if (instance && !instances.emplace(core::json_str(path, "id").value_or("")).second)
                    throw std::invalid_argument("duplicate graph instance id");
                auto* script = instance ? instantiate_graph(doc.get(), graph.root(), path, scenes)
                                        : yyjson_val_mut_copy(doc.get(), graph.root());
                const auto* sym = yyjson_mut_get_str(yyjson_mut_obj_get(script, "sym"));
                if (!sym || !*sym || !symbols.emplace(sym).second)
                    throw std::invalid_argument("missing or duplicate graph symbol");
                yyjson_mut_arr_append(arr, script);
            } catch (const std::exception& e) {
                throw std::invalid_argument("graphs[" + std::to_string(i) + "] " + rel + ": " + e.what());
            }
        }
        btk::core::write_text_atomic(stage / "script_graphs.json", doc.dump(true));
    }
    auto* checks = yyjson_obj_get(source, "surface_checks");
    {
        if (checks && !yyjson_is_obj(checks)) throw std::invalid_argument("expected surface_checks object");
        btk::core::JsonMutDoc doc;
        auto* value = yyjson_mut_obj(doc.get());
        yyjson_mut_doc_set_root(doc.get(), value);
        if (yyjson_obj_get(source,"journey")) {
            auto model = compile_expanded_journey(source);
            yyjson_mut_obj_add_val(doc.get(),value,"journey",yyjson_val_mut_copy(doc.get(),model.root()));
        }
        auto* sc = checks ? yyjson_val_mut_copy(doc.get(), checks) : yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_val(doc.get(), value, "surface_checks", sc);
        for (const char* reserved : {"script_physics", "unresolved_physics", "previous_receivers"})
            if (yyjson_obj_get(checks, reserved)) throw std::invalid_argument(std::string("generated field: ") + reserved);
        std::set<std::string> targets;
        size_t unresolved = 0;
        if (fs::is_regular_file(stage / "script_graphs.json")) {
            auto graphs = core::JsonDoc::parse_file(stage / "script_graphs.json");
            yyjson_val* graph;
            yyjson_arr_foreach(yyjson_obj_get(graphs.root(), "scripts"), i, n, graph)
                physical_targets(graph, {}, targets, unresolved);
        }
        auto programs = yyjson_obj_get(source, "room_programs");
        auto machines = yyjson_obj_get(source, "machines");
        auto puzzles = yyjson_obj_get(source, "puzzles");
        if (programs || yyjson_arr_size(machines) || yyjson_arr_size(puzzles)) {
            core::JsonMutDoc native;
            auto data = yyjson_mut_obj(native.get());
            yyjson_mut_doc_set_root(native.get(), data);
            auto scripts = yyjson_mut_obj_add_arr(native.get(), data, "scripts");
            std::set<std::string> script_names;
            yyjson_val* entry;
            yyjson_arr_foreach(programs, i, n, entry) {
                auto p = core::BridgeProgram::parse(entry);
                script_names.insert(p.id);
                targets.insert({p.deck, p.gate, p.weight});
                yyjson_mut_arr_append(scripts, yyjson_val_mut_copy(native.get(), entry));
            }
            std::set<std::string> locks, sensors;
            yyjson_arr_foreach(puzzles, i, n, entry) {
                auto p = core::Puzzle::parse(entry);
                if (!script_names.insert(p.id).second) throw std::invalid_argument("duplicate program " + p.id);
                if (!p.analyze().valid()) throw std::invalid_argument("unsafe puzzle " + p.id + ", run check puzzle");
                locks.insert(p.id);
                sensors.merge(p.required_bodies());
                auto item = yyjson_val_mut_copy(native.get(), entry);
                if (!yyjson_obj_get(entry, "kind")) yyjson_mut_obj_add_str(native.get(), item, "kind", "puzzle");
                yyjson_mut_arr_append(scripts, item);
            }
            std::vector<core::MachineAnalysis> machine_reports;
            yyjson_arr_foreach(machines, i, n, entry) {
                auto m = core::Machine::parse(entry);
                if (!m.unlock.empty() && !locks.contains(m.unlock))
                    throw std::invalid_argument("unknown puzzle " + m.unlock);
                for (const auto& body : m.bodies)
                    if (!body.fixed) sensors.erase(body.name);
                if (!script_names.insert(m.id).second) throw std::invalid_argument("duplicate program " + m.id);
                for (const auto& body : m.bodies)
                    if (!targets.insert(body.name).second)
                        throw std::invalid_argument("multiple physics owners for " + body.name);
                machine_reports.push_back(core::analyze_machine(m));
                auto item = yyjson_val_mut_copy(native.get(), entry);
                if (!yyjson_obj_get(entry, "kind")) yyjson_mut_obj_add_str(native.get(), item, "kind", "machine");
                yyjson_mut_arr_append(scripts, item);
            }
            if (!sensors.empty()) throw std::invalid_argument("expected dynamic puzzle body " + *sensors.begin());
            core::write_text_atomic(stage / "scripts.json", native.dump(YYJSON_WRITE_PRETTY));
            if (!machine_reports.empty()) {
                auto* marr = yyjson_mut_obj_add_arr(doc.get(), value, "machines");
                for (const auto& mr : machine_reports) {
                    auto* item = yyjson_mut_arr_add_obj(doc.get(), marr);
                    yyjson_mut_obj_add_strcpy(doc.get(), item, "id", mr.id.c_str());
                    yyjson_mut_obj_add_bool(doc.get(), item, "vanilla_compatible", mr.vanilla_compatible);
                    yyjson_mut_obj_add_bool(doc.get(), item, "has_reset", mr.has_reset);
                    yyjson_mut_obj_add_bool(doc.get(), item, "reset_on_death", mr.reset_on_death);
                    yyjson_mut_obj_add_int(doc.get(), item, "fixed_bodies", mr.fixed_bodies);
                    yyjson_mut_obj_add_int(doc.get(), item, "mobile_bodies", mr.mobile_bodies);
                    yyjson_mut_obj_add_int(doc.get(), item, "joints", mr.joints);
                    yyjson_mut_obj_add_int(doc.get(), item, "springs", mr.springs);
                    yyjson_mut_obj_add_int(doc.get(), item, "drives", mr.drives);
                    auto* harr = yyjson_mut_obj_add_arr(doc.get(), item, "hinges");
                    for (const auto& hb : mr.hinges) {
                        auto* ho = yyjson_mut_arr_add_obj(doc.get(), harr);
                        yyjson_mut_obj_add_strcpy(doc.get(), ho, "joint", hb.joint.c_str());
                        yyjson_mut_obj_add_strcpy(doc.get(), ho, "body", hb.body.c_str());
                        yyjson_mut_obj_add_real(doc.get(), ho, "rest_torque", hb.rest_torque);
                        yyjson_mut_obj_add_real(doc.get(), ho, "deck_arm", hb.deck_arm);
                        yyjson_mut_obj_add_real(doc.get(), ho, "wood_torque", hb.wood_torque);
                        yyjson_mut_obj_add_real(doc.get(), ho, "stone_torque", hb.stone_torque);
                        yyjson_mut_obj_add_real(doc.get(), ho, "paper_torque", hb.paper_torque);
                        yyjson_mut_obj_add_bool(doc.get(), ho, "reverses_with_wood", hb.reverses_with_wood);
                        yyjson_mut_obj_add_bool(doc.get(), ho, "reverses_with_stone", hb.reverses_with_stone);
                    }
                    auto* farr = yyjson_mut_obj_add_arr(doc.get(), item, "findings");
                    for (const auto& f : mr.findings) yyjson_mut_arr_add_strcpy(doc.get(), farr, f.c_str());
                }
            }
            if (yyjson_arr_size(yyjson_obj_get(source, "graphs"))) {
                result.warnings.push_back("Handwritten graph effects are not simulated; see scene_checks.json extension_effects");
                auto effects = yyjson_obj_get(source, "extension_effects");
                if (effects && !yyjson_is_arr(effects)) throw std::invalid_argument("expected extension_effects array");
                auto list = yyjson_mut_obj_add_arr(doc.get(), sc, "extension_effects");
                for (size_t idx=0; idx<yyjson_arr_size(yyjson_obj_get(source,"graphs")); ++idx) {
                    auto item = yyjson_mut_arr_add_obj(doc.get(),list);
                    yyjson_mut_obj_add_uint(doc.get(),item,"graph",idx);
                    auto scope = yyjson_arr_get(effects,idx);
                    if (yyjson_arr_size(scope)) yyjson_mut_obj_add_val(doc.get(),item,"affects",yyjson_val_mut_copy(doc.get(),scope));
                    else yyjson_mut_obj_add_str(doc.get(),item,"affects","unknown: entire scene");
                }
            }
        }
        auto bindings = yyjson_mut_obj_add_arr(doc.get(), sc, "script_physics");
        for (const auto& name : targets) yyjson_mut_arr_add_strcpy(doc.get(), bindings, name.c_str());
        yyjson_mut_obj_add_uint(doc.get(), sc, "unresolved_physics", unresolved);
        if (auto baseline = core::json_str(checks, "baseline")) {
            auto path = input_path(root, *baseline);
            evidence.dependency(path, "baseline", "/surface_checks/baseline", "scene_checks.json");
            auto old = core::JsonDoc::parse_file(path);
            auto receivers = yyjson_obj_get(yyjson_obj_get(old.root(), "surface_checks"), "receivers");
            if (!yyjson_is_arr(receivers)) throw std::invalid_argument("baseline requires surface_checks.receivers");
            yyjson_mut_obj_add_val(doc.get(), sc, "previous_receivers", yyjson_val_mut_copy(doc.get(), receivers));
        }
        if (!tracks.joints.empty()) {
            auto* joints = yyjson_mut_obj_get(sc, "joints");
            if (!joints) joints = yyjson_mut_obj_add_arr(doc.get(), sc, "joints");
            if (!yyjson_mut_is_arr(joints)) throw std::invalid_argument("expected surface_checks.joints array");
            for (const auto& edge : tracks.joints) {
                auto* item = yyjson_mut_arr_add_obj(doc.get(), joints);
                auto id = edge.left + "/" + edge.right + "/" + std::to_string(yyjson_mut_arr_size(joints));
                yyjson_mut_obj_add_strcpy(doc.get(), item, "id", id.c_str());
                yyjson_mut_obj_add_str(doc.get(), item, "scope", "perimeter");
                yyjson_mut_arr_add_strcpy(doc.get(), yyjson_mut_obj_add_arr(doc.get(), item, "left"), edge.left.c_str());
                yyjson_mut_arr_add_strcpy(doc.get(), yyjson_mut_obj_add_arr(doc.get(), item, "right"), edge.right.c_str());
                auto point = [&](const char* key, core::Vec3d p) {
                    auto* arr = yyjson_mut_obj_add_arr(doc.get(), item, key);
                    for (auto x : {p.x, p.y, p.z}) yyjson_mut_arr_add_real(doc.get(), arr, x);
                };
                point("start", edge.start);
                point("end", edge.end);
            }
        }
        if (!tracks.gaps.empty()) {
            auto* gaps = yyjson_mut_obj_get(sc, "gaps");
            if (!gaps) gaps = yyjson_mut_obj_add_arr(doc.get(), sc, "gaps");
            if (!yyjson_mut_is_arr(gaps)) throw std::invalid_argument("expected surface_checks.gaps array");
            for (const auto& gap : tracks.gaps) {
                auto* item = yyjson_mut_arr_add_obj(doc.get(), gaps);
                yyjson_mut_obj_add_strcpy(doc.get(), item, "id", gap.id.c_str());
                yyjson_mut_obj_add_strcpy(doc.get(), item, "object", gap.object.c_str());
                yyjson_mut_obj_add_real(doc.get(), item, "width", gap.width);
                auto point = [&](const char* key, core::Vec3d p) {
                    auto* arr = yyjson_mut_obj_add_arr(doc.get(), item, key);
                    for (auto x : {p.x, p.y, p.z}) yyjson_mut_arr_add_real(doc.get(), arr, x);
                };
                point("start", gap.start);
                point("end", gap.end);
            }
        }
        if (!tracks.jumps.empty()) {
            auto* jarr = yyjson_mut_obj_add_arr(doc.get(), value, "jumps");
            auto add_vec = [&](yyjson_mut_val* obj, const char* key, core::Vec3d p) {
                auto* arr = yyjson_mut_obj_add_arr(doc.get(), obj, key);
                for (auto x : {p.x, p.y, p.z}) yyjson_mut_arr_add_real(doc.get(), arr, x);
            };
            for (const auto& j : tracks.jumps) {
                auto* item = yyjson_mut_arr_add_obj(doc.get(), jarr);
                yyjson_mut_obj_add_strcpy(doc.get(), item, "id", j.id.c_str());
                yyjson_mut_obj_add_strcpy(doc.get(), item, "object", j.object.c_str());
                yyjson_mut_obj_add_strcpy(doc.get(), item, "ball", j.ball.c_str());
                add_vec(item, "lip", j.lip);
                add_vec(item, "target", j.target);
                add_vec(item, "landing", j.landing);
                yyjson_mut_obj_add_real(doc.get(), item, "ramp_length", j.ramp_length);
                yyjson_mut_obj_add_real(doc.get(), item, "entry_grade", j.entry_grade);
                yyjson_mut_obj_add_real(doc.get(), item, "lip_grade", j.lip_grade);
                yyjson_mut_obj_add_real(doc.get(), item, "entry_speed", j.entry_speed);
                yyjson_mut_obj_add_real(doc.get(), item, "takeoff_speed", j.takeoff_speed);
                yyjson_mut_obj_add_real(doc.get(), item, "flight_frames", j.flight_frames);
                yyjson_mut_obj_add_real(doc.get(), item, "apex_y", j.apex_y);
                yyjson_mut_obj_add_real(doc.get(), item, "miss_distance", j.miss_distance);
                yyjson_mut_obj_add_real(doc.get(), item, "speed_min", j.speed_min);
                yyjson_mut_obj_add_real(doc.get(), item, "speed_max", j.speed_max);
                yyjson_mut_obj_add_int(doc.get(), item, "bounces", j.bounces);
                yyjson_mut_obj_add_int(doc.get(), item, "wind_steps", j.wind_steps);
                auto* bcs = yyjson_mut_obj_add_arr(doc.get(), item, "ball_checks");
                for (const auto& chk : j.ball_checks) {
                    auto* bc = yyjson_mut_arr_add_obj(doc.get(), bcs);
                    yyjson_mut_obj_add_strcpy(doc.get(), bc, "ball", chk.ball.c_str());
                    yyjson_mut_obj_add_bool(doc.get(), bc, "feasible", chk.feasible);
                    yyjson_mut_obj_add_real(doc.get(), bc, "entry_speed", chk.entry_speed);
                    yyjson_mut_obj_add_real(doc.get(), bc, "takeoff_speed", chk.takeoff_speed);
                    yyjson_mut_obj_add_real(doc.get(), bc, "miss_distance", chk.miss_distance);
                    yyjson_mut_obj_add_int(doc.get(), bc, "bounces", chk.bounces);
                    yyjson_mut_obj_add_int(doc.get(), bc, "wind_steps", chk.wind_steps);
                }
            }
        }
        btk::core::write_text_atomic(stage / "scene_checks.json", doc.dump(true));
    }
    btk::core::JsonMutDoc doc;
    yyjson_mut_doc_set_root(doc.get(), yyjson_val_mut_copy(doc.get(), manifest));
    auto* compiled = yyjson_mut_doc_get_root(doc.get());
    fill_track_groups(doc.get(), compiled, tracks);
    tracks.materials.merge(rooms.materials);
    fill_track_materials(doc.get(), compiled, std::move(tracks.materials));
    apply_scene_death_zones(source, doc.get(), compiled, stage, needed, evidence, transaction, result);
    apply_scene_shadow_split(source, doc.get(), compiled, stage, needed, evidence, transaction, result);
    btk::core::write_text_atomic(stage / "manifest.json", doc.dump(true));
    for (const auto& name : btk::core::project_inputs(stage)) (void)input_path(stage, name);
    transaction.publish(evidence);
    return result;
}

} // namespace btk::route::detail
