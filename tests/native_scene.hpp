#pragma once
#include "btk/core/project.hpp"
#include "btk/extract/elements.hpp"
#include "btk/route/layout.hpp"
#include <filesystem>

namespace btk::test {
inline std::filesystem::path pack_native_scene(const std::filesystem::path& dir, const core::Nmo& nmo,
                                               const std::filesystem::path& game, yyjson_val* spec) {
    // Generate the minimum playable environment so the fixture needs no authored level or recording.
    route::BuildRouteOptions options;
    options.elements_dir = extract::cached_elements(game, nmo);
    auto road = core::JsonDoc::parse(R"({"schema_version":1,"start":{"x":0,"z":0,"heading":"+x"},
        "sectors":[[{"road":25}],[{"road":25}]]})");
    auto base = route::build_route_doc(road.root(), dir / "base", options);
    auto manifest = core::JsonDoc::parse_file(base.manifest_path);
    core::JsonMutDoc scene;
    auto* doc = scene.get();
    auto* root = yyjson_val_mut_copy(doc, spec);
    yyjson_mut_doc_set_root(doc, root);
    yyjson_mut_obj_add_val(doc, root, "manifest", yyjson_val_mut_copy(doc, manifest.root()));
    auto* meshes = yyjson_mut_obj_add_obj(doc, root, "meshes");
    auto* objects =
        yyjson_obj_get(yyjson_arr_get_first(yyjson_obj_get(manifest.root(), "scenes")), "objects");
    size_t i, n;
    yyjson_val* object;
    yyjson_arr_foreach(objects, i, n, object) {
        auto file = core::json_str(yyjson_obj_get(object, "mesh"), "obj");
        if (!file) continue;
        std::string name(*file);
        if (yyjson_mut_obj_get(meshes, name.c_str())) continue;
        auto* mesh = yyjson_mut_obj(doc);
        yyjson_mut_obj_add_strcpy(doc, mesh, "source", ("base/" + name).c_str());
        yyjson_mut_obj_add(meshes, yyjson_mut_strcpy(doc, name.c_str()), mesh);
    }
    core::write_text_atomic(dir / "scene.json", scene.dump());
    route::build_route_file(dir / "scene.json", dir / "out");
    auto level = dir / "level.nmo";
    core::pack_project_release(dir / "out", level, nmo);
    return level;
}
} // namespace btk::test
