#include "btk/core/embedded_assets.hpp"
#include "btk/extract/elements.hpp"
#include "btk/route/layout.hpp"
#include "btk/view/preview.hpp"
#include "btk/view/web3d.hpp"
#include "cli_common.hpp"
#include <algorithm>
#include <iostream>
#include <sstream>

namespace btk::cli {
namespace {
std::string encode(std::string_view bytes) {
    constexpr std::string_view alphabet = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string result;
    result.reserve((bytes.size() + 2) / 3 * 4);
    unsigned value = 0, bits = 0;
    for (unsigned char c : bytes) {
        value = (value << 8) | c;
        bits += 8;
        while (bits >= 6) {
            bits -= 6;
            result += alphabet[(value >> bits) & 63];
        }
    }
    if (bits)
        result += alphabet[(value << (6 - bits)) & 63];
    while (result.size() % 4)
        result += '=';
    return result;
}
std::string route_for(yyjson_val *entry, const std::string &name) {
    auto source = btk::core::JsonDoc::parse(
        R"({"schema_version":1,"start":{"x":0,"z":0,"heading":"+x"},"sectors":[[{"road":10}],[{"road":15}]]})");
    btk::core::JsonMutDoc doc;
    auto d = doc.get();
    auto root = yyjson_val_mut_copy(d, source.root());
    yyjson_mut_doc_set_root(d, root);
    yyjson_mut_obj_add_strcpy(d, root, "name", name.c_str());
    auto pieces = yyjson_mut_arr_get_first(yyjson_mut_obj_get(root, "sectors"));
    for (auto key : {"before", "example", "after"}) {
        size_t i, n;
        yyjson_val *piece;
        yyjson_arr_foreach(yyjson_obj_get(entry, key), i, n, piece)
            yyjson_mut_arr_append(pieces, yyjson_val_mut_copy(d, piece));
    }
    auto road = yyjson_mut_arr_add_obj(d, pieces);
    yyjson_mut_obj_add_int(d, road, "road", 10);
    return doc.dump(false);
}
} // namespace
int build_gallery(const ParsedArgs &args, const std::filesystem::path &out) {
    namespace fs = std::filesystem;
    auto guide = btk::core::JsonDoc::parse(btk::core::load_asset_text("route/piece_guide.json").value());
    auto nmo = resolve_nmo(args);
    auto game = resolve_game(args);
    btk::route::BuildRouteOptions build;
    std::optional<fs::path> textures;
    if (game)
        textures = *game / "Textures";
    if (auto dir = args.get("--elements"))
        build.elements_dir = *dir;
    else if (game)
        build.elements_dir = btk::extract::cached_elements(*game, nmo);
    for (auto path : {"img", "scenes", "levels"})
        fs::create_directories(out / path);
    write_text_file(out / "view3d.js", btk::core::load_asset_text("web/view3d.js").value());
    std::ostringstream page;
    page << R"HTML(<!doctype html><meta charset="utf-8"><title>Ballance pieces</title>
<style>body{background:#141820;color:#e9ecf1;font:16px system-ui;margin:4vw}main{display:grid;grid-template-columns:repeat(auto-fit,minmax(280px,1fr));gap:1rem}button{border:0;background:#232a37;color:inherit;font:inherit;text-align:left;padding:16px;cursor:pointer}img{width:100%}dialog{background:#161a24;color:white}canvas{width:80vw;height:70vh}</style>
<h1>Ballance pieces</h1><main>)HTML";
    btk::core::JsonMutDoc doc, tex;
    auto d = doc.get(), rootdoc = tex.get();
    auto root = yyjson_mut_obj(d), images = yyjson_mut_obj(rootdoc);
    yyjson_mut_doc_set_root(d, root);
    yyjson_mut_doc_set_root(rootdoc, images);
    auto records = yyjson_mut_obj_add_arr(d, root, "pieces");
    auto index = fs::absolute(out / "index.html");
    yyjson_mut_obj_add_strcpy(d, root, "page", index.string().c_str());
    size_t i, n, failed = 0;
    yyjson_val *entry;
    yyjson_arr_foreach(yyjson_obj_get(guide.root(), "entries"), i, n, entry) {
        std::string id(btk::core::json_str(entry, "id").value());
        std::string name = id.starts_with("module:") ? id.substr(7) : id;
        for (auto &c : name)
            c = c == '_' ? '-' : static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        auto rec = yyjson_mut_arr_add_obj(d, records);
        yyjson_mut_obj_add_strcpy(d, rec, "id", id.c_str());
        auto warnings = yyjson_mut_obj_add_arr(d, rec, "warnings");
        try {
            auto input = out / "levels" / (name + ".json");
            auto level = out / "levels" / name;
            write_text_file(input, route_for(entry, name));
            build.name = name;
            auto built = btk::route::build_route_file(input, level, build);
            for (auto &warning : built.warnings)
                yyjson_mut_arr_add_strcpy(d, warnings, warning.c_str());
            auto scene = btk::extract::load_scene(level, nmo, false);
            btk::view::PreviewBundleOptions opts;
            opts.width = 480;
            opts.height = 300;
            opts.include_overview = false;
            auto preview = btk::view::render_review_bundle(scene, out / "img" / name, opts);
            auto path = "img/" + name + ".png";
            fs::copy_file(preview.files.at("panorama"), out / path, fs::copy_options::overwrite_existing);
            auto web = btk::view::build_web_scene(scene, textures);
            for (auto &[key, data] : web.textures_png)
                if (!yyjson_mut_obj_get(images, key.c_str()))
                    yyjson_mut_obj_add(
                        images, yyjson_mut_strcpy(rootdoc, key.c_str()),
                        yyjson_mut_strcpy(rootdoc, ("data:image/png;base64," + encode(data)).c_str()));
            write_text_file(out / "scenes" / (name + ".js"),
                            "(window.BallanceScenes=window.BallanceScenes||{})['" + name + "']={meta:" +
                                web.meta_json + ",data:'" + encode(web.bin_bytes) + "',marks:[]};\n");
            yyjson_mut_obj_add_strcpy(d, rec, "image", path.c_str());
            yyjson_mut_obj_add_strcpy(d, rec, "scene", name.c_str());
            yyjson_mut_obj_add_int(d, rec, "width", opts.width);
            yyjson_mut_obj_add_int(d, rec, "height", opts.height);
            yyjson_mut_obj_add_null(d, rec, "error");
            page << "<button data-id='" << name << "'><img loading=lazy src='" << path << "'><h2>"
                 << btk::core::json_str(entry, "title").value_or(id) << "</h2>"
                 << btk::core::json_str(entry, "summary").value_or("") << "</button>";
        } catch (const std::exception &ex) {
            ++failed;
            yyjson_mut_obj_add_null(d, rec, "image");
            yyjson_mut_obj_add_strcpy(d, rec, "error", ex.what());
            page << "<article>" << id << " (failed)</article>";
            std::cerr << id << ": " << ex.what() << "\n";
        }
    }
    page
        << R"HTML(</main><dialog><form method="dialog"><button>Close</button></form><canvas></canvas></dialog>
<script src="view3d.js"></script><script src="scenes/textures.js"></script>
<script>
const dialog=document.querySelector("dialog");let viewer;
for(const b of document.querySelectorAll("[data-id]")) b.onclick=()=>{
  const id=b.dataset.id,script=document.createElement("script");
  script.onload=()=>{
    const s=window.BallanceScenes[id];dialog.showModal();
    viewer??=new View3D(document.querySelector("canvas"),()=>{});
    viewer.load(s.meta,Uint8Array.from(atob(s.data),c=>c.charCodeAt(0)).buffer,key=>window.BallanceTextures[key]||'');
  };script.src='scenes/'+id+'.js';document.head.append(script);
};
</script>)HTML";
    write_text_file(index, page.str());
    write_text_file(out / "scenes/textures.js", "window.BallanceTextures=" + tex.dump(false) + ";\n");
    if (args.has_flag("--open"))
        open_page(index.string());
    if (args.has_flag("--json"))
        std::cout << doc.dump(YYJSON_WRITE_PRETTY) << "\n";
    else
        std::cout << "wrote " << index.string() << " (" << n - failed << " drawn, " << failed << " failed)\n";
    return failed ? 1 : 0;
}
} // namespace btk::cli
