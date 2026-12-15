#include "cli_common.hpp"

#include "btk/core/config.hpp"
#include "btk/core/embedded_assets.hpp"
#include "btk/core/json_util.hpp"
#include "btk/core/jsonlines.hpp"
#include "btk/core/libnmo_locator.hpp"
#include "btk/core/version.hpp"
#include "btk/extract/scene.hpp"
#include "btk/route/layout.hpp"
#include "btk/view/diagnostic_export.hpp"
#include "btk/view/web3d.hpp"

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

struct PieceMarker {
    std::string pointer;
    std::string label;
    int line = 0;
};

std::vector<PieceMarker> collect_piece_markers(const std::filesystem::path& route_path) {
    std::vector<PieceMarker> out;
    try {
        std::string text = read_text_file(route_path);
        auto line_map = btk::core::json_pointer_lines(text);
        auto doc = btk::core::JsonDoc::parse(text);
        yyjson_val* root = doc.root();
        yyjson_val* sectors = yyjson_is_obj(root) ? yyjson_obj_get(root, "sectors") : nullptr;
        if (!yyjson_is_arr(sectors)) return out;
        std::size_t si = 0, sm = 0;
        yyjson_val* sec = nullptr;
        yyjson_arr_foreach(sectors, si, sm, sec) {
            yyjson_val* pieces = yyjson_is_obj(sec) ? yyjson_obj_get(sec, "pieces") : nullptr;
            if (!yyjson_is_arr(pieces)) continue;
            std::size_t pi = 0, pm = 0;
            yyjson_val* pc = nullptr;
            yyjson_arr_foreach(pieces, pi, pm, pc) {
                std::string ptr = "/sectors/" + std::to_string(si) + "/pieces/" + std::to_string(pi);
                PieceMarker m;
                m.pointer = ptr;
                if (auto it = line_map.find(ptr); it != line_map.end()) m.line = it->second;
                std::string kind(btk::core::json_str(pc, "kind").value_or(""));
                std::string name(btk::core::json_str(pc, "name").value_or(""));
                m.label = name.empty() ? kind : (name + " (" + kind + ")");
                out.push_back(std::move(m));
            }
        }
    } catch (...) {
    }
    return out;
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
        std::vector<PieceMarker> pieces;
        std::string scene_json;
        std::string scene_bin;
        std::map<std::string, std::string> textures_png;
        std::string glb_bytes;
    };
    auto live = std::make_shared<LiveState>();
    live->name = target.filename().empty() ? "Level" : target.filename().string();

    auto rebuild = [&]() {
        std::filesystem::path scene_src = target;
        std::vector<std::string> warnings;
        std::vector<std::string> lines;
        std::vector<PieceMarker> pieces;
        std::string err;
        btk::view::WebScene web;
        std::string glb;
        try {
            if (watch_route.has_value()) {
                pieces = collect_piece_markers(*watch_route);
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
            std::optional<std::filesystem::path> tex_dir;
            if (game.has_value()) tex_dir = *game / "Textures";
            web = btk::view::build_web_scene(scene, tex_dir);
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
            live->pieces = std::move(pieces);
            live->scene_json = std::move(web.meta_json);
            live->scene_bin = std::move(web.bin_bytes);
            live->textures_png = std::move(web.textures_png);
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
    svr.Get(R"(/texture/(.+)\.png)", [live](const httplib::Request& req, httplib::Response& res) {
        std::lock_guard<std::mutex> lock(live->mu);
        const std::string key = req.matches[1];
        auto it = live->textures_png.find(key);
        if (it == live->textures_png.end()) {
            res.status = 404;
            res.set_content("texture not found", "text/plain");
            return;
        }
        res.set_content(it->second, "image/png");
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
        yyjson_mut_val* parr = yyjson_mut_arr(doc.get());
        for (const auto& pm : live->pieces) {
            yyjson_mut_val* po = yyjson_mut_obj(doc.get());
            yyjson_mut_obj_add_strcpy(doc.get(), po, "pointer", pm.pointer.c_str());
            yyjson_mut_obj_add_strcpy(doc.get(), po, "label", pm.label.c_str());
            if (pm.line > 0) yyjson_mut_obj_add_int(doc.get(), po, "line", pm.line);
            else yyjson_mut_obj_add_null(doc.get(), po, "line");
            yyjson_mut_arr_add_val(parr, po);
        }
        yyjson_mut_obj_add_val(doc.get(), root, "pieces", parr);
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
