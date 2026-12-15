#include "cli_common.hpp"

#include "btk/core/config.hpp"
#include "btk/core/embedded_assets.hpp"
#include "btk/core/json_util.hpp"
#include "btk/core/libnmo_locator.hpp"
#include "btk/core/version.hpp"
#include "btk/extract/scene.hpp"
#include "btk/route/layout.hpp"
#include "btk/view/diagnostic_export.hpp"

#include <httplib.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <map>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace btk::cli {

namespace {

std::atomic<bool> g_stop_dev{false};

void handle_sigint(int) {
    g_stop_dev.store(true);
}

struct WebScenePayload {
    std::string meta_json;
    std::string bin_bytes;
};

int sector_of_obj(const btk::extract::SceneObject& obj) {
    for (const auto& g : obj.groups) {
        if (g.rfind("Sector_", 0) == 0) {
            try { return std::stoi(g.substr(7)); } catch (...) {}
        }
    }
    if (obj.name.size() >= 3 && obj.name[0] == 'A' &&
        std::isdigit(static_cast<unsigned char>(obj.name[1]))) {
        try { return std::stoi(obj.name.substr(1, 2)); } catch (...) {}
    }
    return 0;
}

std::array<double, 3> colour_for_obj(const btk::extract::SceneObject& obj) {
    for (const auto& g : obj.groups) {
        if (g == "Phys_FloorRails") return {0.72, 0.74, 0.78};
        if (g == "Phys_FloorStopper") return {0.82, 0.62, 0.36};
        if (g == "DepthTestCubes") return {0.85, 0.25, 0.25};
    }
    return {0.74, 0.68, 0.56};
}

/// Packs scene geometry into the exact `/scene.json` + `/scene.bin` binary layout expected by `view3d.js`.
WebScenePayload build_web_scene(const std::vector<btk::extract::SceneObject>& scene) {
    struct BatchData {
        int sector = 0;
        std::string material;
        std::array<double, 3> colour{0.7, 0.7, 0.7};
        std::vector<float> positions;
        std::vector<float> normals;
        std::vector<float> uvs;
    };

    std::map<std::pair<int, std::string>, BatchData> groups;
    float min_p[3] = {1e30f, 1e30f, 1e30f};
    float max_p[3] = {-1e30f, -1e30f, -1e30f};
    bool has_bounds = false;

    for (const auto& obj : scene) {
        if (!obj.visible || obj.packed.empty() || obj.name.rfind("SkyLayer", 0) == 0) continue;
        const int sec = sector_of_obj(obj);
        const auto col = colour_for_obj(obj);
        const std::string mat = obj.groups.empty() ? std::string("Default") : obj.groups.front();
        auto& b = groups[{sec, mat}];
        if (b.material.empty()) {
            b.sector = sec;
            b.material = mat;
            b.colour = col;
        }
        const auto& pos = obj.packed.positions;
        const std::size_t n_tris = pos.size() / 9;
        const bool has_norm = obj.packed.normals.size() == pos.size();
        const bool has_uv = obj.packed.uvs.size() == n_tris * 6;

        b.positions.insert(b.positions.end(), pos.begin(), pos.end());
        for (std::size_t t = 0; t < n_tris; ++t) {
            const float* p = pos.data() + t * 9;
            for (int c = 0; c < 3; ++c) {
                min_p[0] = std::min(min_p[0], p[c * 3 + 0]);
                min_p[1] = std::min(min_p[1], p[c * 3 + 1]);
                min_p[2] = std::min(min_p[2], p[c * 3 + 2]);
                max_p[0] = std::max(max_p[0], p[c * 3 + 0]);
                max_p[1] = std::max(max_p[1], p[c * 3 + 1]);
                max_p[2] = std::max(max_p[2], p[c * 3 + 2]);
            }
            has_bounds = true;
            if (has_norm) {
                const float* n = obj.packed.normals.data() + t * 9;
                b.normals.insert(b.normals.end(), n, n + 9);
            } else {
                const float ux = p[3] - p[0], uy = p[4] - p[1], uz = p[5] - p[2];
                const float vx = p[6] - p[0], vy = p[7] - p[1], vz = p[8] - p[2];
                float nx = uy * vz - uz * vy;
                float ny = uz * vx - ux * vz;
                float nz = ux * vy - uy * vx;
                const float len = std::sqrt(nx * nx + ny * ny + nz * nz);
                if (len > 1e-6f) { nx /= len; ny /= len; nz /= len; }
                for (int c = 0; c < 3; ++c) {
                    b.normals.push_back(nx); b.normals.push_back(ny); b.normals.push_back(nz);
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

    std::vector<float> all_pos, all_norm, all_uv;
    btk::core::JsonMutDoc jdoc;
    yyjson_mut_val* root = yyjson_mut_obj(jdoc.get());
    yyjson_mut_doc_set_root(jdoc.get(), root);
    yyjson_mut_val* batches = yyjson_mut_arr(jdoc.get());

    std::size_t first = 0;
    for (const auto& [_, b] : groups) {
        const std::size_t count = b.positions.size() / 9;
        if (count == 0) continue;
        all_pos.insert(all_pos.end(), b.positions.begin(), b.positions.end());
        all_norm.insert(all_norm.end(), b.normals.begin(), b.normals.end());
        all_uv.insert(all_uv.end(), b.uvs.begin(), b.uvs.end());

        yyjson_mut_val* bo = yyjson_mut_obj(jdoc.get());
        yyjson_mut_obj_add_int(jdoc.get(), bo, "sector", b.sector);
        yyjson_mut_obj_add_strcpy(jdoc.get(), bo, "material", b.material.c_str());
        yyjson_mut_obj_add_null(jdoc.get(), bo, "texture");
        yyjson_mut_val* col = yyjson_mut_arr(jdoc.get());
        yyjson_mut_arr_add_real(jdoc.get(), col, b.colour[0]);
        yyjson_mut_arr_add_real(jdoc.get(), col, b.colour[1]);
        yyjson_mut_arr_add_real(jdoc.get(), col, b.colour[2]);
        yyjson_mut_obj_add_val(jdoc.get(), bo, "colour", col);
        yyjson_mut_obj_add_real(jdoc.get(), bo, "ambient", 0.45);
        yyjson_mut_obj_add_real(jdoc.get(), bo, "diffuse", 0.65);
        yyjson_mut_obj_add_real(jdoc.get(), bo, "specular", 0.15);
        yyjson_mut_obj_add_real(jdoc.get(), bo, "shininess", 16.0);
        yyjson_mut_obj_add_bool(jdoc.get(), bo, "blend", false);
        yyjson_mut_obj_add_uint(jdoc.get(), bo, "first", first);
        yyjson_mut_obj_add_uint(jdoc.get(), bo, "count", count);
        yyjson_mut_arr_append(batches, bo);
        first += count;
    }

    yyjson_mut_obj_add_int(jdoc.get(), root, "format", 1);
    yyjson_mut_obj_add_uint(jdoc.get(), root, "triangles", first);
    yyjson_mut_val* bnds = yyjson_mut_arr(jdoc.get());
    yyjson_mut_val* lo = yyjson_mut_arr(jdoc.get());
    yyjson_mut_val* hi = yyjson_mut_arr(jdoc.get());
    for (int i = 0; i < 3; ++i) {
        yyjson_mut_arr_add_real(jdoc.get(), lo, has_bounds ? min_p[i] : 0.0);
        yyjson_mut_arr_add_real(jdoc.get(), hi, has_bounds ? max_p[i] : 0.0);
    }
    yyjson_mut_arr_append(bnds, lo);
    yyjson_mut_arr_append(bnds, hi);
    yyjson_mut_obj_add_val(jdoc.get(), root, "bounds", bnds);
    yyjson_mut_obj_add_val(jdoc.get(), root, "batches", batches);

    const std::size_t bytes_pos = all_pos.size() * sizeof(float);
    const std::size_t bytes_norm = all_norm.size() * sizeof(float);
    const std::size_t bytes_uv = all_uv.size() * sizeof(float);
    std::string bin(bytes_pos + bytes_norm + bytes_uv, '\0');
    if (bytes_pos) std::memcpy(bin.data(), all_pos.data(), bytes_pos);
    if (bytes_norm) std::memcpy(bin.data() + bytes_pos, all_norm.data(), bytes_norm);
    if (bytes_uv) std::memcpy(bin.data() + bytes_pos + bytes_norm, all_uv.data(), bytes_uv);

    return WebScenePayload{jdoc.dump(false), std::move(bin)};
}

int cmd_config(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json", "--project"});

    if (!args.positionals.empty() && args.positionals[0] == "set") {
        const std::string key = args.require_positional(1, "key");
        const std::string val = args.require_positional(2, "value");
        if (key != "nmo" && key != "game" && key != "elements") {
            throw std::runtime_error("unknown config key (expected nmo, game, or elements): " + key);
        }
        std::filesystem::path target = args.has_flag("--project")
                                           ? (std::filesystem::current_path() / "ballance.toml")
                                           : btk::core::user_config_path();
        auto existing = std::filesystem::exists(target)
                            ? btk::core::read_config_file(target)
                            : std::map<std::string, std::string>{};
        existing[key] = val;
        std::ostringstream toml;
        for (const auto& [k, v] : existing) {
            std::string escaped;
            for (char c : v) {
                if (c == '\\' || c == '"') escaped.push_back('\\');
                escaped.push_back(c);
            }
            toml << k << " = \"" << escaped << "\"\n";
        }
        write_text_file(target, toml.str());
        std::cout << "saved " << key << " = " << val << " -> " << target.string() << "\n";
        return 0;
    }

    auto resolved = btk::core::resolved_config();
    auto user_path = btk::core::user_config_path();
    auto proj_path = btk::core::project_config_path();
    auto cache_p = btk::core::cache_dir();

    if (args.has_flag("--json")) {
        btk::core::JsonMutDoc doc;
        yyjson_mut_val* root = yyjson_mut_obj(doc.get());
        yyjson_mut_doc_set_root(doc.get(), root);
        auto up = user_path.string();
        auto cp = cache_p.string();
        yyjson_mut_obj_add_strcpy(doc.get(), root, "user_config", up.c_str());
        if (proj_path.has_value()) {
            auto pp = proj_path->string();
            yyjson_mut_obj_add_strcpy(doc.get(), root, "project_config", pp.c_str());
        }
        yyjson_mut_obj_add_strcpy(doc.get(), root, "cache_dir", cp.c_str());
        yyjson_mut_val* settings = yyjson_mut_obj(doc.get());
        for (const auto& [k, entry] : resolved) {
            yyjson_mut_val* eo = yyjson_mut_obj(doc.get());
            yyjson_mut_obj_add_strcpy(doc.get(), eo, "value", entry.value.c_str());
            yyjson_mut_obj_add_strcpy(doc.get(), eo, "source", entry.source.c_str());
            yyjson_mut_obj_add(settings, yyjson_mut_strcpy(doc.get(), k.c_str()), eo);
        }
        yyjson_mut_obj_add_val(doc.get(), root, "settings", settings);
        std::cout << doc.dump(true) << "\n";
    } else {
        std::cout << "user_config: " << user_path.string() << "\n";
        std::cout << "project_config: " << (proj_path.has_value() ? proj_path->string() : "(none)") << "\n";
        std::cout << "cache_dir: " << cache_p.string() << "\n";
        for (const auto& [k, entry] : resolved) {
            std::cout << "  " << k << " = " << entry.value << " [" << entry.source << "]\n";
        }
    }
    return 0;
}

int cmd_doctor(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json"});
    auto nmo = resolve_nmo(args);
    auto game = resolve_game(args);
    auto lib_path = btk::core::discover_library(std::filesystem::path(nmo.executable()));
    auto data_p = btk::core::data_dir(std::filesystem::path(nmo.executable()));
    bool native_ok = nmo.native_available();
    bool cli_ok = btk::core::find_executable_on_path(nmo.executable()).has_value();
    bool game_ok = game.has_value() && std::filesystem::exists(*game / "3D Entities" / "Level");

    if (args.has_flag("--json")) {
        btk::core::JsonMutDoc doc;
        yyjson_mut_val* root = yyjson_mut_obj(doc.get());
        yyjson_mut_doc_set_root(doc.get(), root);
        yyjson_mut_obj_add_strn(
            doc.get(), root, "version",
            btk::core::kToolkitVersion.data(), btk::core::kToolkitVersion.size());
        yyjson_mut_obj_add_strcpy(doc.get(), root, "nmo_executable", nmo.executable().c_str());
        yyjson_mut_obj_add_bool(doc.get(), root, "nmo_cli_found", cli_ok);
        yyjson_mut_obj_add_bool(doc.get(), root, "libnmo_native", native_ok);
        if (lib_path.has_value()) {
            auto ls = lib_path->string();
            yyjson_mut_obj_add_strcpy(doc.get(), root, "libnmo_library", ls.c_str());
        }
        if (data_p.has_value()) {
            auto ds = data_p->string();
            yyjson_mut_obj_add_strcpy(doc.get(), root, "libnmo_data_dir", ds.c_str());
        }
        if (game.has_value()) {
            auto gs = game->string();
            yyjson_mut_obj_add_strcpy(doc.get(), root, "game_dir", gs.c_str());
        }
        yyjson_mut_obj_add_bool(doc.get(), root, "game_valid", game_ok);
        yyjson_mut_obj_add_uint(doc.get(), root, "embedded_assets", btk::core::embedded_assets().size());
        std::cout << doc.dump(true) << "\n";
    } else {
        std::cout << "ballance " << btk::core::kToolkitVersion << "\n";
        std::cout << "  nmo CLI:       " << nmo.executable() << (cli_ok ? " [OK]" : " [MISSING]") << "\n";
        std::cout << "  libnmo native: " << (native_ok ? "available" : "unavailable")
                  << (lib_path.has_value() ? (" (" + lib_path->string() + ")") : "") << "\n";
        std::cout << "  libnmo data:   " << (data_p.has_value() ? data_p->string() : "(not found)") << "\n";
        std::cout << "  game dir:      " << (game.has_value() ? game->string() : "(unset)")
                  << (game_ok ? " [OK]" : " [NOT SET/INVALID]") << "\n";
        std::cout << "  assets:        " << btk::core::embedded_assets().size() << " embedded\n";
    }
    return cli_ok ? 0 : 1;
}

int cmd_assets(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json"});
    if (auto dump_path = args.get("--dump"); dump_path.has_value()) {
        auto bytes = btk::core::load_asset_bytes(*dump_path);
        if (!bytes.has_value()) {
            throw std::runtime_error("embedded asset not found: " + *dump_path);
        }
        std::cout.write(
            reinterpret_cast<const char*>(bytes->data()),
            static_cast<std::streamsize>(bytes->size()));
        return 0;
    }
    if (args.has_flag("--json")) {
        btk::core::JsonMutDoc doc;
        yyjson_mut_val* arr = yyjson_mut_arr(doc.get());
        yyjson_mut_doc_set_root(doc.get(), arr);
        for (const auto& a : btk::core::embedded_assets()) {
            yyjson_mut_val* o = yyjson_mut_obj(doc.get());
            yyjson_mut_obj_add_strn(doc.get(), o, "path", a.logical_path.data(), a.logical_path.size());
            yyjson_mut_obj_add_uint(doc.get(), o, "size", a.size);
            yyjson_mut_arr_add_val(arr, o);
        }
        std::cout << doc.dump(true) << "\n";
    } else {
        for (const auto& a : btk::core::embedded_assets()) {
            std::cout << a.logical_path << "\t" << a.size << "\n";
        }
    }
    return 0;
}

int cmd_dev(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--once"});
    const std::string host = args.get_or("--host", "127.0.0.1");
    const int port = args.get_int("--port", 8765);
    const auto game = resolve_game(args);
    auto nmo = resolve_nmo(args);

    std::filesystem::path target = args.positionals.empty()
                                       ? std::filesystem::current_path()
                                       : std::filesystem::path(args.positionals[0]);
    std::optional<std::filesystem::path> watch_route;
    std::filesystem::path build_dir = resolve_work_dir(args, "dev");
    if (std::filesystem::is_directory(target) && std::filesystem::exists(target / "route.json")) {
        watch_route = target / "route.json";
    } else if (target.extension() == ".json") {
        watch_route = target;
    }

    struct LiveState {
        std::mutex mu;
        int version = 0;
        int scene_rev = 0;
        std::string status = "building";
        std::string name;
        std::string error;
        std::vector<std::string> lines;
        std::vector<std::string> warnings;
        std::string scene_json;
        std::string scene_bin;
        std::string glb_bytes;
    };
    auto live = std::make_shared<LiveState>();
    live->name = target.filename().empty() ? "Level" : target.filename().string();

    auto rebuild = [&]() {
        std::filesystem::path scene_src = target;
        std::vector<std::string> warnings;
        std::vector<std::string> lines;
        std::string err;
        WebScenePayload web;
        std::string glb;
        try {
            if (watch_route.has_value()) {
                btk::route::BuildRouteOptions opts;
                opts.name = live->name;
                auto built = btk::route::build_route_file(*watch_route, build_dir / "project", opts);
                warnings = std::move(built.warnings);
                lines.push_back("built " + built.manifest_path.string() +
                                " (" + std::to_string(built.sector_count) + " sector(s), " +
                                std::to_string(built.object_count) + " object(s))");
                scene_src = build_dir / "project";
            } else {
                scene_src = resolve_level(target.string(), game).path;
                lines.push_back("loaded " + scene_src.string());
            }
            auto scene = btk::extract::load_scene(scene_src, nmo, true);
            web = build_web_scene(scene);
            std::filesystem::path glb_path = build_dir / "live.glb";
            btk::view::export_diagnostic_glb(scene, glb_path);
            glb = read_text_file(glb_path);
        } catch (const std::exception& ex) {
            err = ex.what();
        }
        std::lock_guard<std::mutex> lock(live->mu);
        live->version++;
        if (err.empty()) {
            live->status = "passed";
            live->error.clear();
            live->lines = std::move(lines);
            live->warnings = std::move(warnings);
            live->scene_json = std::move(web.meta_json);
            live->scene_bin = std::move(web.bin_bytes);
            live->glb_bytes = std::move(glb);
            live->scene_rev++;
        } else {
            live->status = "failed";
            live->error = std::move(err);
        }
    };

    rebuild();
    if (args.has_flag("--once")) {
        std::lock_guard<std::mutex> lock(live->mu);
        std::cout << "dev-check: status=" << live->status
                  << " scene_bin_bytes=" << live->scene_bin.size()
                  << " glb_bytes=" << live->glb_bytes.size()
                  << (live->error.empty() ? "" : (" error=" + live->error)) << "\n";
        return live->status == "passed" ? 0 : 1;
    }

    httplib::Server svr;
    const auto html_asset = btk::core::load_asset_text("web/live_page.html")
                                .value_or("<!doctype html><h1>Ballance Dev Preview</h1>");
    const auto js_asset = btk::core::load_asset_text("web/view3d.js").value_or("");

    svr.Get("/", [html_asset](const httplib::Request&, httplib::Response& res) {
        res.set_content(html_asset, "text/html; charset=utf-8");
    });
    svr.Get("/view3d.js", [js_asset](const httplib::Request&, httplib::Response& res) {
        res.set_content(js_asset, "application/javascript; charset=utf-8");
    });
    svr.Get("/scene.json", [live](const httplib::Request&, httplib::Response& res) {
        std::lock_guard<std::mutex> lock(live->mu);
        if (live->scene_json.empty()) {
            res.status = 404;
            res.set_content("{}", "application/json");
            return;
        }
        res.set_content(live->scene_json, "application/json");
    });
    svr.Get("/scene.bin", [live](const httplib::Request&, httplib::Response& res) {
        std::lock_guard<std::mutex> lock(live->mu);
        res.set_content(live->scene_bin, "application/octet-stream");
    });
    svr.Get("/path.json", [](const httplib::Request&, httplib::Response& res) {
        res.set_content("[]", "application/json");
    });
    svr.Get("/scene.glb", [live](const httplib::Request&, httplib::Response& res) {
        std::lock_guard<std::mutex> lock(live->mu);
        if (live->glb_bytes.empty()) {
            res.status = 404;
            res.set_content("scene not ready", "text/plain");
            return;
        }
        res.set_content(live->glb_bytes, "model/gltf-binary");
    });
    svr.Get("/state", [live, watch_route](const httplib::Request&, httplib::Response& res) {
        std::lock_guard<std::mutex> lock(live->mu);
        btk::core::JsonMutDoc doc;
        yyjson_mut_val* root = yyjson_mut_obj(doc.get());
        yyjson_mut_doc_set_root(doc.get(), root);
        yyjson_mut_obj_add_int(doc.get(), root, "version", live->version);
        yyjson_mut_obj_add_strcpy(doc.get(), root, "status", live->status.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), root, "name", live->name.c_str());
        if (watch_route.has_value()) {
            auto rs = watch_route->string();
            yyjson_mut_obj_add_strcpy(doc.get(), root, "route", rs.c_str());
        } else {
            yyjson_mut_obj_add_null(doc.get(), root, "route");
        }
        yyjson_mut_obj_add_int(doc.get(), root, "scene", live->scene_rev);
        yyjson_mut_obj_add_val(doc.get(), root, "pieces", yyjson_mut_arr(doc.get()));
        yyjson_mut_obj_add_null(doc.get(), root, "trial");
        yyjson_mut_val* larr = yyjson_mut_arr(doc.get());
        for (const auto& l : live->lines) yyjson_mut_arr_add_strcpy(doc.get(), larr, l.c_str());
        yyjson_mut_obj_add_val(doc.get(), root, "lines", larr);
        if (!live->error.empty()) {
            yyjson_mut_val* eo = yyjson_mut_obj(doc.get());
            yyjson_mut_obj_add_strcpy(doc.get(), eo, "message", live->error.c_str());
            yyjson_mut_obj_add_null(doc.get(), eo, "pointer");
            yyjson_mut_obj_add_null(doc.get(), eo, "line");
            yyjson_mut_obj_add_val(doc.get(), root, "error", eo);
        } else {
            yyjson_mut_obj_add_null(doc.get(), root, "error");
        }
        yyjson_mut_val* warr = yyjson_mut_arr(doc.get());
        for (const auto& w : live->warnings) {
            yyjson_mut_val* wo = yyjson_mut_obj(doc.get());
            yyjson_mut_obj_add_strcpy(doc.get(), wo, "message", w.c_str());
            yyjson_mut_obj_add_null(doc.get(), wo, "pointer");
            yyjson_mut_obj_add_null(doc.get(), wo, "n");
            yyjson_mut_obj_add_null(doc.get(), wo, "line");
            yyjson_mut_arr_add_val(warr, wo);
        }
        yyjson_mut_obj_add_val(doc.get(), root, "warnings", warr);
        res.set_content(doc.dump(false), "application/json");
    });

    g_stop_dev.store(false);
    struct SigGuard {
        void (*prev)(int) = SIG_DFL;
        explicit SigGuard(void (*handler)(int)) : prev(std::signal(SIGINT, handler)) {}
        ~SigGuard() { std::signal(SIGINT, prev); }
    } sig_guard(handle_sigint);

    std::thread watcher([&]() {
        std::filesystem::file_time_type last_mtime{};
        bool has_mtime = false;
        if (watch_route.has_value()) {
            std::error_code ec;
            auto mt = std::filesystem::last_write_time(*watch_route, ec);
            if (!ec) { last_mtime = mt; has_mtime = true; }
        }
        while (!g_stop_dev.load()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(250));
            if (g_stop_dev.load()) break;
            if (watch_route.has_value()) {
                std::error_code ec;
                auto mt = std::filesystem::last_write_time(*watch_route, ec);
                if (!ec && (!has_mtime || mt != last_mtime)) {
                    last_mtime = mt;
                    has_mtime = true;
                    rebuild();
                }
            }
        }
        // Wait briefly if SIGINT arrived right before svr.listen() started.
        for (int tries = 0; tries < 40 && !svr.is_running(); ++tries) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        if (svr.is_running()) svr.stop();
    });

    struct ThreadGuard {
        std::thread& t;
        httplib::Server& s;
        ~ThreadGuard() {
            g_stop_dev.store(true);
            if (s.is_running()) s.stop();
            if (t.joinable()) t.join();
        }
    } thread_guard{watcher, svr};

    std::cout << "ballance dev listening at http://" << host << ":" << port << "/ (Ctrl+C to stop)\n";
    if (!g_stop_dev.load()) {
        svr.listen(host, port);
    }
    return 0;
}

std::string make_completion_script(
    std::string_view shell,
    const std::vector<CommandSpec>& commands) {
    std::ostringstream out;
    if (shell == "zsh") {
        out << "#compdef ballance\n"
            << "_ballance() {\n"
            << "  local -a commands\n"
            << "  commands=(\n";
        for (const auto& c : commands) {
            out << "    '" << c.name << ":" << c.summary << "'\n";
        }
        out << "  )\n"
            << "  if (( CURRENT == 2 )); then\n"
            << "    _describe 'command' commands\n"
            << "    return\n"
            << "  fi\n"
            << "  case $words[2] in\n";
        for (const auto& c : commands) {
            out << "    " << c.name << ") _arguments";
            for (const auto& opt : c.options) {
                out << " '" << opt << "'";
            }
            out << " '*:file:_files' ;;\n";
        }
        out << "  esac\n"
            << "}\n"
            << "compdef _ballance ballance\n";
        return out.str();
    }
    if (shell == "bash") {
        out << "_ballance_complete() {\n"
            << "  local cur prev cmd\n"
            << "  cur=\"${COMP_WORDS[COMP_CWORD]}\"\n"
            << "  if [[ ${COMP_CWORD} -eq 1 ]]; then\n"
            << "    COMPREPLY=( $(compgen -W \"";
        for (const auto& c : commands) out << c.name << " ";
        out << "\" -- \"$cur\") )\n"
            << "    return 0\n"
            << "  fi\n"
            << "  cmd=\"${COMP_WORDS[1]}\"\n"
            << "  case \"$cmd\" in\n";
        for (const auto& c : commands) {
            out << "    " << c.name << ") COMPREPLY=( $(compgen -W \"";
            for (const auto& opt : c.options) out << opt << " ";
            out << "\" -- \"$cur\") ) ;;\n";
        }
        out << "  esac\n"
            << "}\n"
            << "complete -o default -F _ballance_complete ballance\n";
        return out.str();
    }
    if (shell == "fish") {
        for (const auto& c : commands) {
            out << "complete -c ballance -n '__fish_use_subcommand' -a '" << c.name
                << "' -d '" << c.summary << "'\n";
        }
        return out.str();
    }
    throw std::runtime_error("unsupported shell (expected zsh, bash, or fish): " + std::string(shell));
}

} // namespace

void register_tools_dev_commands(
    std::vector<CommandSpec>& out,
    const std::vector<CommandSpec>& all_commands) {
    out.push_back(CommandSpec{
        "config",
        "Inspect or save ballance.toml / user config settings",
        "ballance config [set <nmo|game|elements> <value> [--project]] [--json]",
        {"--project", "--json"},
        cmd_config,
    });
    out.push_back(CommandSpec{
        "doctor",
        "Diagnose nmo CLI, libnmo shared library, game directory, and embedded assets",
        "ballance doctor [--nmo PATH] [--game DIR] [--json]",
        {"--nmo", "--game", "--json"},
        cmd_doctor,
    });
    out.push_back(CommandSpec{
        "assets",
        "List or dump embedded BallanceToolkit specs, catalogs, and web assets",
        "ballance assets [--dump <logical_path>] [--json]",
        {"--dump", "--json"},
        cmd_assets,
    });
    out.push_back(CommandSpec{
        "dev",
        "Serve live 3D web preview (HTTP) and auto-rebuild on route.json changes",
        "ballance dev [dir|route.json|level.nmo] [--host 127.0.0.1] [--port 8765] [--once] [--nmo PATH] [--game DIR]",
        {"--host", "--port", "--once", "--nmo", "--game", "--work"},
        cmd_dev,
    });
    out.push_back(CommandSpec{
        "completion",
        "Print shell completion script for zsh, bash, or fish",
        "ballance completion <zsh|bash|fish>",
        {},
        [&all_commands](const std::vector<std::string>& raw) -> int {
            auto args = parse_args(raw, {});
            const std::string shell = args.positionals.empty() ? "zsh" : args.positionals[0];
            std::cout << make_completion_script(shell, all_commands);
            return 0;
        },
    });
}

} // namespace btk::cli
