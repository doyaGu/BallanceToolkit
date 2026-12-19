#pragma once
#include "btk/core/project.hpp"
#include "btk/core/scene_record.hpp"
#include <filesystem>
#include <map>
#include <set>

namespace btk::route::detail {
class SceneEvidence {
    core::JsonMutDoc doc;
    yyjson_mut_doc* d = doc.get();
    yyjson_mut_val* root = yyjson_mut_obj(d);
    yyjson_mut_val* deps = yyjson_mut_obj_add_arr(d, root, "dependencies");
    yyjson_mut_val* objects = yyjson_mut_obj_add_arr(d, root, "instances");
    yyjson_mut_val* meshes = yyjson_mut_obj_add_obj(d, root, "mesh_keys");
    std::map<std::filesystem::path, std::string> hashes;
    std::set<std::string> ids;
    bool native = false;
    void add(yyjson_mut_val* entry, const char* key, const std::string& value) {
        yyjson_mut_obj_add_strcpy(d, entry, key, value.c_str());
    }

  public:
    SceneEvidence(const std::filesystem::path& file, std::string_view digest) {
        yyjson_mut_doc_set_root(d, root);
        add(root, "source", file.lexically_normal().string());
        if (dependency(file, "scene", "/manifest", "manifest.json") != digest)
            throw std::runtime_error("scene changed while reading");
    }
    std::string dependency(const std::filesystem::path& file, const char* kind, const std::string& field,
                           const std::string& output) {
        auto* entry = yyjson_mut_arr_add_obj(d, deps);
        if (!hashes.contains(file)) hashes[file] = core::sha256_file(file);
        add(entry, "path", file.string());
        add(entry, "kind", kind);
        add(entry, "field", field);
        add(entry, "sha256", hashes.at(file));
        add(entry, "output", output);
        return hashes.at(file);
    }
    void instance(yyjson_val* scene, yyjson_val* object, size_t i, size_t j, std::string field) {
        auto* entry = yyjson_mut_arr_add_obj(d, objects);
        std::string name(core::json_str(object, "name").value_or(""));
        std::string scope(core::json_str(scene, "name").value_or(""));
        auto id = std::string(core::json_str(object, "instance_id").value_or(""));
        if (id.empty()) id = core::sha256_text(scope + '\0' + name);
        if (!ids.insert(id).second)
            throw std::invalid_argument(
                "duplicate scene identity, give each object a unique instance_id: " + name);
        add(entry, "id", id);
        add(entry, "name", name);
        add(entry, "field", !field.empty() ? field : "/manifest/scenes/" + std::to_string(i) + "/objects/" + std::to_string(j));
        add(entry, "mesh", std::string(core::json_str(yyjson_obj_get(object, "mesh"), "obj").value_or("")));
        add(entry, "sha256", core::canonical_json_sha256(object));
    }
    std::string mesh(const std::string& name, yyjson_val* spec, const std::filesystem::path& file,
                     bool element) {
        native |= element;
        std::string key;
        for (char c : name)
            key += c == '~' ? "~0" : std::string(1, c);
        auto hash = dependency(file, element ? "element" : "obj",
                               "/meshes/" + key + (element ? "/element" : "/source"), name);
        auto digest = core::sha256_text("mesh-v1:" + core::canonical_json_sha256(spec) + hash);
        mesh_key(name, digest);
        return digest;
    }
    void mesh_key(const std::string& name, const std::string& digest) {
        yyjson_mut_obj_add(meshes, yyjson_mut_strcpy(d, name.c_str()),
                           yyjson_mut_strcpy(d, digest.c_str()));
    }
    void package(const std::filesystem::path& file) {
        add(root, "package", file.filename().string());
        add(root, "package_sha256", core::sha256_file(file));
    }
    bool is_input(const std::filesystem::path& path) const {
        auto target = std::filesystem::weakly_canonical(path);
        for (const auto& [file, hash] : hashes)
            if (std::filesystem::weakly_canonical(file) == target) return true;
        return false;
    }
    void save(const std::filesystem::path& stage) {
        auto snapshot = core::JsonDoc::parse(doc.dump());
        core::record_scene_build(stage, snapshot.root(), native);
        verify(stage);
    }
    static void verify(const std::filesystem::path& stage) {
        auto check = core::inspect_project(stage);
        if (check.status != "passed")
            throw std::runtime_error("scene evidence failed: " +
                                     (!check.changed.empty()   ? check.changed.front()
                                      : !check.missing.empty() ? check.missing.front()
                                                               : check.reason));
    }
};
} // namespace btk::route::detail
