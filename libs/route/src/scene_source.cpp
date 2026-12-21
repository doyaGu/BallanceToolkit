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

#include <chrono>
#include <filesystem>
#include <set>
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
            yyjson_obj_get(spec, "junction") || yyjson_obj_get(spec, "platform")) continue;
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
                auto item = yyjson_val_mut_copy(native.get(), entry);
                if (!yyjson_obj_get(entry, "kind")) yyjson_mut_obj_add_str(native.get(), item, "kind", "machine");
                yyjson_mut_arr_append(scripts, item);
            }
            if (!sensors.empty()) throw std::invalid_argument("expected dynamic puzzle body " + *sensors.begin());
            core::write_text_atomic(stage / "scripts.json", native.dump(YYJSON_WRITE_PRETTY));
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
        btk::core::write_text_atomic(stage / "scene_checks.json", doc.dump(true));
    }
    btk::core::JsonMutDoc doc;
    yyjson_mut_doc_set_root(doc.get(), yyjson_val_mut_copy(doc.get(), manifest));
    auto* compiled = yyjson_mut_doc_get_root(doc.get());
    fill_track_groups(doc.get(), compiled, tracks);
    tracks.materials.merge(rooms.materials);
    fill_track_materials(doc.get(), compiled, std::move(tracks.materials));
    btk::core::write_text_atomic(stage / "manifest.json", doc.dump(true));
    for (const auto& name : btk::core::project_inputs(stage)) (void)input_path(stage, name);
    transaction.publish(evidence);
    return result;
}

} // namespace btk::route::detail
