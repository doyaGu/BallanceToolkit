#include "btk/autoplay/pool.hpp"
#include "btk/core/embedded_assets.hpp"
#include "btk/core/process.hpp"
#include "btk/core/project.hpp"
#include "btk/extract/elements.hpp"
#include "btk/extract/release.hpp"
#include "btk/route/layout.hpp"
#include "btk/runtime/harness.hpp"
#include "btk/view/web3d.hpp"
#include "btk/verify/room_trials.hpp"
#include "cli_common.hpp"
#include <chrono>
#include <set>
#include <httplib.h>
#include <iostream>
#include <mutex>
#include <random>
#include <sstream>
#include <stdexcept>

namespace btk::cli {
namespace {
namespace fs = std::filesystem;
using namespace btk::core;
using Sim = btk::autoplay::PoolSim;
using namespace btk::runtime;

std::string identifier() {
    std::random_device device;
    std::ostringstream out;
    for (int i = 0; i < 8; ++i)
        out << std::hex << device();
    return out.str();
}
std::string dump(yyjson_val *value) {
    if (!value)
        throw std::invalid_argument("missing document");
    auto *raw = yyjson_val_write(value, YYJSON_WRITE_PRETTY, nullptr);
    if (!raw)
        throw std::runtime_error("invalid document");
    std::string result(raw);
    std::free(raw);
    return result;
}
void add_json(yyjson_mut_doc *d, yyjson_mut_val *obj, const char *key, const std::string &text) {
    auto doc = JsonDoc::parse(text);
    yyjson_mut_obj_add_val(d, obj, key, yyjson_val_mut_copy(d, doc.root()));
}
using Signatures = std::map<std::string,std::string>;
// A room hash covers its instance and shared template. Inputs outside the
// room model invalidate all trials, including dependency file changes.
Signatures signatures(yyjson_val* src,yyjson_val* inventory) {
    Signatures out;
    size_t i,n;
    yyjson_val *k,*v;
    yyjson_obj_foreach(src,i,n,k,v) {
        std::string key=yyjson_get_str(k);
        if(key!="rooms"&&key!="room_types")out["*"]+=key+canonical_json_sha256(v);
    }
    yyjson_arr_foreach(yyjson_obj_get(inventory,"dependencies"),i,n,v) {
        if(json_str(v,"kind")!="scene")out["*"]+=canonical_json_sha256(v);
    }
    yyjson_arr_foreach(yyjson_obj_get(src,"rooms"),i,n,v) {
        auto id=std::string(json_str(v,"id").value());
        auto type=std::string(json_str(v,"type").value());
        out[id]=canonical_json_sha256(v)+canonical_json_sha256(yyjson_obj_get(yyjson_obj_get(src,"room_types"),type.c_str()));
    }
    return out;
}
struct Generation {
    std::string text;
    fs::path folder;
    btk::view::WebScene scene;
    std::vector<std::string> warnings;
    std::map<std::string, btk::route::NamedLocation> poses;
    size_t sectors = 0;
    std::string instances, checks;
    Signatures dependencies;
    double compile_ms = 0;
    size_t reused = 0;
};
struct Session {
    fs::path source, workspace, cache;
    std::optional<fs::path> game, elements;
    Nmo nmo;
    std::string original, revision, session;
    std::vector<std::string> undo, redo;
    Generation current, previous, preview;
    std::shared_ptr<Sim> play;
    std::map<int, std::shared_ptr<Sim>> saves;
    int next_node = 1;
    bool is_scene = false;
    std::optional<std::string> suite, issues;
    Signatures verified;
    std::string suite_hash;
    Session(const ParsedArgs &args)
        : source(fs::canonical(args.require_positional(0, "route"))),
          workspace(fs::absolute(args.require_positional(1, "workspace"))), game(resolve_game(args)),
          nmo(resolve_nmo(args)) {
        if (!fs::is_regular_file(source) || source.extension() != ".json")
            throw std::invalid_argument("expected a route or scene JSON file");
        if (auto path = args.get("--elements"))
            elements = *path;
        else if (game)
            elements = btk::extract::cached_elements(*game, nmo);
        fs::create_directories(workspace);
        cache = workspace / (".editor-" + identifier());
        if (!fs::create_directory(cache))
            throw std::runtime_error("cannot create editor cache");
        original = sha256_file(source);
        auto doc = JsonDoc::parse_file(source);
        is_scene = json_str(doc.root(), "format") == "btk.scene.v1";
        auto text = dump(doc.root());
        auto draft = workspace / "native-session.json";
        if (source == fs::weakly_canonical(draft))
            throw std::invalid_argument("workspace collides with source");
        if (fs::is_regular_file(draft)) {
            auto saved = JsonDoc::parse_file(draft);
            if (json_str(saved.root(), "source") != source.string() ||
                json_str(saved.root(), "source_hash") != original)
                throw std::invalid_argument("workspace belongs to a different source or source changed");
            text = dump(yyjson_obj_get(saved.root(), "route"));
        }
        suite=args.get("--suite");
        if(auto file=args.get("--issues")){
            auto report=JsonDoc::parse_file(*file);
            issues=dump(yyjson_obj_get(report.root(),"issues"));
        }
        current = build(text);
        revision = identifier();
    }
    ~Session() {
        stop();
        std::error_code ec;
        fs::remove_all(cache, ec);
    }
    void stop() {
        saves.clear();
        play.reset();
        session.clear();
        next_node = 1;
    }
    Generation build(const std::string &text) {
        const auto start=std::chrono::steady_clock::now();
        Generation g;
        auto route = JsonDoc::parse(text);
        if ((json_str(route.root(), "format") == "btk.scene.v1") != is_scene)
            throw std::invalid_argument("cannot change editor document format");
        g.folder = cache / identifier();
        g.text = text;
        btk::route::BuildRouteOptions opts;
        opts.elements_dir = elements;
        opts.route_dir = source.parent_path();
        opts.name = source.stem().string();
        btk::route::BuildRouteResult res;
        if (is_scene) {
            opts.scene_asset_root = source.parent_path();
            if (!current.folder.empty()) {
                opts.scene_reuse_from=current.folder;
                opts.incremental=true;
            }
            auto draft = fs::path(g.folder.string() + ".json");
            write_text_atomic(draft, text);
            res = btk::route::build_route_file(draft, g.folder, opts);
            auto record = JsonDoc::parse_file(g.folder / "build_info.json");
            g.dependencies=signatures(route.root(),yyjson_obj_get(record.root(),"scene"));
            g.instances = dump(yyjson_obj_get(yyjson_obj_get(record.root(),"scene"),"instances"));
            g.checks = read_text_file(g.folder / "scene_checks.json");
        } else {
            auto layout = btk::route::layout_route(route.root());
            g.poses = std::move(layout.entry_poses);
            res = btk::route::build_route_doc(route.root(), g.folder, opts);
        }
        g.compile_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
        g.reused=res.reused_meshes;
        g.sectors = res.sector_count;
        g.warnings = std::move(res.warnings);
        auto scene = btk::extract::load_scene(g.folder, nmo, true);
        g.scene = btk::view::build_web_scene(scene, game ? std::optional<fs::path>(*game / "Textures")
                                                         : std::nullopt, {}, is_scene);
        return g;
    }
    void persist(const std::string &text) {
        JsonMutDoc doc;
        auto d = doc.get();
        auto root = yyjson_mut_obj(d);
        yyjson_mut_doc_set_root(d, root);
        yyjson_mut_obj_add_strcpy(d, root, "source", source.string().c_str());
        yyjson_mut_obj_add_strcpy(d, root, "source_hash", original.c_str());
        add_json(d, root, "route", text);
        write_text_atomic(workspace / "native-session.json", doc.dump(YYJSON_WRITE_PRETTY));
    }
    void change(std::string action, yyjson_val *input) {
        if (action == "save") {
            if (original != sha256_file(source))
                throw std::runtime_error("source changed externally; preserving both files");
            write_text_atomic(source, current.text + "\n");
            original = sha256_file(source);
            persist(current.text);
            return;
        }
        if (action == "undo" && undo.empty())
            throw std::invalid_argument("nothing to undo");
        if (action == "redo" && redo.empty())
            throw std::invalid_argument("nothing to redo");
        auto text = action == "undo"   ? undo.back()
                    : action == "redo" ? redo.back()
                                       : dump(yyjson_obj_get(input, "route"));
        auto g = preview.text == text && action != "preview" ? std::move(preview) : build(text);
        if (action == "preview") {
            discard(preview);
            preview = std::move(g);
            return;
        }
        persist(text);
        stop();
        if (action == "undo") {
            redo.push_back(current.text);
            undo.pop_back();
        } else {
            if (action == "redo")
                redo.pop_back();
            else
                redo.clear();
            undo.push_back(current.text);
            if (undo.size() > 100)
                undo.erase(undo.begin());
        }
        discard(previous);
        previous = std::move(current);
        current = std::move(g);
        if (preview.folder != current.folder)
            discard(preview);
        preview = {};
        revision = identifier();
    }
    void discard(Generation &g) {
        if (!g.folder.empty() && g.folder.parent_path() == cache) {
            std::error_code ec;
            fs::remove_all(g.folder, ec);
            if (is_scene) fs::remove(g.folder.string()+".json", ec);
        }
        g = {};
    }
    std::set<std::string> changes(const Generation& g) const {
        std::set<std::string> changed;
        for (auto& [name,digest]:g.dependencies)
            if (!verified.contains(name)||verified.at(name)!=digest) changed.insert(name);
        for (auto& [name,digest]:verified)
            if (!g.dependencies.contains(name)) changed.insert("*");
        return changed;
    }
    std::string trials(yyjson_val* request) {
        if (!game || !is_scene) throw std::invalid_argument("scene trials require a scene and --game");
        verify::TrialScope selection;
        selection.only=std::string(json_str(request,"case").value_or(""));
        // A report carries the exact resolved trial, even after the source suite changes.
        if (!selection.only.empty() && issues) {
            auto list = JsonDoc::parse(*issues);
            size_t i, n;
            yyjson_val* issue;
            yyjson_arr_foreach(list.root(), i, n, issue) {
                auto trial = yyjson_obj_get(issue, "trial");
                if (json_str(trial, "id") != selection.only) continue;
                auto path = cache / "reproduce.json";
                write_text_atomic(path, R"({"cases":[)" + dump(trial) + "]}");
                return verify::run_room_trials(current.folder, path, workspace / "trial-reports", nmo,
                                               *game, selection).json;
            }
        }
        if (!suite) throw std::invalid_argument("no saved trial or --suite");
        auto hash=sha256_file(*suite);
        if (selection.only.empty() && !verified.empty() && suite_hash==hash && !yyjson_is_true(yyjson_obj_get(request,"all")))
            selection.changed=changes(current);
        if (selection.changed) {
            auto plan=JsonDoc::parse_file(*suite);
            size_t i,n,j,m;
            yyjson_val *key,*names,*name;
            yyjson_obj_foreach(yyjson_obj_get(plan.root(),"dependencies"),i,n,key,names)
                yyjson_arr_foreach(names,j,m,name)
                    if(!yyjson_is_str(name)||!current.dependencies.contains(yyjson_get_str(name)))
                        selection.changed->insert("*");
        }
        auto result=verify::run_room_trials(current.folder,*suite,workspace/"trial-reports",nmo,*game,selection);
        auto report=JsonDoc::parse(result.json);
        if(selection.only.empty()){
            issues=dump(yyjson_obj_get(report.root(),"issues"));
            // Advance the reuse baseline only on success.
            if(result.status=="passed"){
                verified=current.dependencies;
                suite_hash=hash;
            }
        }
        return result.json;
    }
    std::string state(const Generation &g) {
        JsonMutDoc doc;
        auto d = doc.get();
        auto o = yyjson_mut_obj(d);
        yyjson_mut_doc_set_root(d, o);
        yyjson_mut_obj_add_strcpy(d, o, "source", source.string().c_str());
        yyjson_mut_obj_add_strcpy(d, o, "workspace", workspace.string().c_str());
        yyjson_mut_obj_add_strcpy(d, o, "revision", revision.c_str());
        yyjson_mut_obj_add_uint(d, o, "undo_count", undo.size());
        yyjson_mut_obj_add_uint(d, o, "redo_count", redo.size());
        yyjson_mut_obj_add_bool(d, o, "before_available", !previous.text.empty());
        yyjson_mut_obj_add_bool(d, o, "saved", dump(JsonDoc::parse_file(source).root()) == g.text);
        yyjson_mut_obj_add_bool(d, o, "game", game.has_value());
        yyjson_mut_obj_add_uint(d, o, "sectors", g.sectors);
        yyjson_mut_obj_add_uint(d, o, "triangles", g.scene.triangle_count);
        add_json(d, o, "route", g.text);
        if (is_scene) {
            yyjson_mut_obj_add_bool(d,o,"suite",suite.has_value());
            if(issues)add_json(d,o,"issues",*issues);
            yyjson_mut_obj_add_real(d,o,"compile_ms",g.compile_ms);
            yyjson_mut_obj_add_uint(d,o,"reused",g.reused);
            auto changed=yyjson_mut_obj_add_arr(d,o,"changed");
            for(auto& id:changes(g))yyjson_mut_arr_add_strcpy(d,changed,id.c_str());
            add_json(d,o,"instances",g.instances);
            add_json(d,o,"checks",g.checks);
            if (fs::is_regular_file(g.folder/"scripts.json"))
                add_json(d,o,"programs",read_text_file(g.folder/"scripts.json"));
        }
        auto marks = yyjson_mut_obj_add_obj(d, o, "poses");
        for (auto &[id, p] : g.poses) {
            auto a = yyjson_mut_arr(d);
            for (auto v : {p.position.x, p.position.y, p.position.z})
                yyjson_mut_arr_add_real(d, a, v);
            yyjson_mut_obj_add(marks, yyjson_mut_strcpy(d, id.c_str()), a);
        }
        auto warnings = yyjson_mut_obj_add_arr(d, o, "warnings");
        for (auto &w : g.warnings)
            yyjson_mut_arr_add_strcpy(d, warnings, w.c_str());
        return doc.dump();
    }
    fs::path packed() {
        auto level = cache / (revision + ".nmo");
        if (!fs::is_regular_file(level))
            btk::extract::pack_release(current.folder, level, nmo);
        return level;
    }
    std::string local_play(yyjson_val *input) {
        if (!game)
            throw std::invalid_argument("local play needs --game");
        auto action = json_str(input, "action").value_or("");
        int node = 0;
        if (action == "start") {
            stop();
            int sector = static_cast<int>(json_int(input, "sector").value_or(1));
            auto ball = std::string(json_str(input, "ball").value_or("Wood"));
            if (sector < 1 || sector > static_cast<int>(current.sectors) ||
                (ball != "Stone" && ball != "Wood" && ball != "Paper"))
                throw std::invalid_argument("invalid start sector or ball");
            auto work = cache / "local";
            fs::create_directories(work);
            auto point = yyjson_obj_get(input, "position");
            if (yyjson_is_arr(point)) {
                if (yyjson_arr_size(point) != 3)
                    throw std::invalid_argument("invalid position");
                auto val = [&](size_t i) {
                    auto v = yyjson_arr_get(point, i);
                    if (!yyjson_is_num(v))
                        throw std::invalid_argument("invalid coordinate");
                    return yyjson_get_num(v);
                };
                ProbePlacement probe{*game, {val(0), val(1), val(2)}, {}, 0, std::nullopt};
                LaunchControlOptions opts;
                opts.sector = sector;
                opts.ball = ball;
                opts.pool = 1;
                opts.harness_override = work / "spawn.cmo";
                write_harness(*opts.harness_override, nmo, sector, ball, std::nullopt, probe);
                auto pool = std::make_shared<btk::autoplay::SimPool>(
                    launch_control(nmo, *game, packed(), work, opts), 1);
                auto reply = pool->request_setup();
                play = std::make_shared<Sim>(
                    pool, pool->parse_state_val(yyjson_obj_get(reply.root(), "state"), reply));
                play->step(370 + static_cast<int>(std::ceil(harness_setup_ms(sector) / 16.667)), 0);
            } else
                play = Sim::start(nmo, *game, packed(), work, sector, ball, 1);
            saves[0] = play->fork();
            session = identifier();
        } else {
            if (!play || json_str(input, "session") != session)
                throw std::invalid_argument("local play session changed");
            if (action == "step") {
                auto frames = json_int(input, "frames").value_or(1),
                     keys = json_int(input, "keys").value_or(0);
                if (frames < 1 || frames > 1000 || keys < 0 || keys > 15)
                    throw std::invalid_argument("invalid frame count or key mask");
                play->step(static_cast<int>(frames), static_cast<int>(keys));
            } else if (action == "save") {
                if (saves.size() > 128)
                    throw std::invalid_argument("checkpoint limit reached");
                node = next_node++;
                saves[node] = play->fork();
            } else if (action == "restore" || action == "retry") {
                node = action == "retry" ? 0 : static_cast<int>(json_int(input, "node").value_or(-1));
                if (!saves.contains(node))
                    throw std::invalid_argument("unknown checkpoint");
                play = saves.at(node)->fork();
            } else if (action == "stop") {
                stop();
                return R"({"stopped":true})";
            } else
                throw std::invalid_argument("unknown local play action");
        }
        const auto &s = play->state();
        JsonMutDoc doc;
        auto d = doc.get();
        auto o = yyjson_mut_obj(d);
        yyjson_mut_doc_set_root(d, o);
        yyjson_mut_obj_add_strcpy(d, o, "session", session.c_str());
        yyjson_mut_obj_add_int(d, o, "node", node);
        yyjson_mut_obj_add_int(d, o, "frame", s.frame);
        yyjson_mut_obj_add_int(d, o, "deaths", s.deaths);
        yyjson_mut_obj_add_bool(d, o, "finished", s.finished);
        yyjson_mut_obj_add_strcpy(d, o, "ball", s.ball.c_str());
        auto xyz = yyjson_mut_obj_add_arr(d, o, "position");
        for (auto v : {s.at.x, s.at.y, s.at.z})
            yyjson_mut_arr_add_real(d, xyz, v);
        return doc.dump();
    }
};
} // namespace

int cmd_editor(const std::vector<std::string> &raw) {
    auto args = parse_args(raw, {"--open"});
    Session s(args);
    httplib::Server server;
    std::mutex mutex;
    const auto token = identifier();
    auto port = args.get_int("--port", 0);
    if (port < 0 || port > 65535)
        throw std::invalid_argument("invalid port");
    const std::string host = "127.0.0.1";
    if (port == 0)
        port = server.bind_to_any_port(host);
    else if (!server.bind_to_port(host, port))
        port = -1;
    if (port < 1)
        throw std::runtime_error("cannot bind editor");
    auto address = host + ":" + std::to_string(port);
    auto url = "http://" + address;
    auto html = load_asset_text("web/editor.html").value();
    html.replace(html.find("__TOKEN__"), 9, token);
    server.set_payload_max_length(1000000);
    auto handler = [&](const httplib::Request &req, httplib::Response &res) {
        std::lock_guard lock(mutex);
        res.set_header("Cache-Control", "no-store");
        res.set_header("X-Content-Type-Options", "nosniff");
        auto json = [&](const std::string &str) { res.set_content(str, "application/json"); };
        if (req.get_header_value("Host") != address ||
            (req.has_header("Origin") && req.get_header_value("Origin") != url) ||
            (req.method == "POST" && req.get_header_value("X-Editor-Token") != token)) {
            res.status = 403;
            json(R"({"error":"Local editor request required"})");
            return;
        }
        try {
            auto path = req.path;
            if (req.method == "GET") {
                if (path == "/")
                    return res.set_content(html, "text/html; charset=utf-8");
                if (path == "/view3d.js")
                    return res.set_content(load_asset_text("web/view3d.js").value(),
                                           "application/javascript");
                if (path == "/palette")
                    return json(load_asset_text("route/piece_guide.json").value());
                if (path == "/state")
                    return json(s.state(s.current));
                auto mode = req.get_param_value("mode");
                auto &g = mode == "preview" ? s.preview : mode == "before" ? s.previous : s.current;
                if (g.text.empty())
                    throw std::invalid_argument("generation unavailable");
                if (path == "/scene")
                    return json(g.scene.meta_json);
                if (path == "/scene.bin")
                    return res.set_content(g.scene.bin_bytes, "application/octet-stream");
                if (path.starts_with("/texture/")) {
                    const auto key = path.substr(9);
                    auto it = g.scene.textures_png.find(key);
                    if (it == g.scene.textures_png.end()) {
                        res.status = 404;
                        return json(R"({"error":"Texture not found"})");
                    }
                    return res.set_content(it->second, "image/png");
                }
                if (path == "/level.nmo") {
                    auto start=std::chrono::steady_clock::now();
                    auto file=s.packed();
                    auto elapsed=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start);
                    res.set_header("Server-Timing","pack;dur="+std::to_string(elapsed.count()));
                    return res.set_content(read_text_file(file), "application/octet-stream");
                }
            } else {
                auto request = JsonDoc::parse(req.body);
                auto root = request.root();
                if (json_str(root, "revision") != s.revision) {
                    res.status = 409;
                    return json(R"({"error":"Revision changed. Reload before editing."})");
                }
                if (path == "/trials") return json(s.trials(root));
                if (path == "/local-play")
                    return json(s.local_play(root));
                if (path == "/preview" || path == "/apply" || path == "/save" || path == "/edit") {
                    auto action =
                        path == "/edit" ? std::string(json_str(root, "action").value_or("")) : path.substr(1);
                    if (action != "undo" && action != "redo" && action != "apply" && action != "preview" &&
                        action != "save")
                        throw std::invalid_argument("unknown edit action");
                    s.change(action, root);
                    return json(s.state(action == "preview" ? s.preview : s.current));
                }
                if (path == "/verify") {
                    std::vector<std::string> cmd{
                        cli_executable, "verify", s.current.folder.string(),    "--nmo", s.nmo.executable(),
                        "--json",       "--work", (s.cache / "verify").string()};
                    if (s.game) {
                        cmd.insert(cmd.end(), {"--game", s.game->string()});
                    }
                    if (auto frames = json_int(root, "frames"); frames && *frames > 0)
                        cmd.insert(cmd.end(), {"--play", std::to_string(*frames)});
                    auto result = run_process(cmd);
                    if (result.stdout_text.empty())
                        throw std::runtime_error(result.stderr_text);
                    return json(result.stdout_text);
                }
                if (path == "/close") {
                    server.stop();
                    return json(R"({"closed":true})");
                }
            }
            res.status = 404;
            json(R"({"error":"Unknown endpoint"})");
        } catch (const std::exception &ex) {
            JsonMutDoc doc;
            auto o = yyjson_mut_obj(doc.get());
            yyjson_mut_doc_set_root(doc.get(), o);
            yyjson_mut_obj_add_strcpy(doc.get(), o, "error", ex.what());
            res.status = 400;
            json(doc.dump());
        }
    };
    server.Get(".*", handler);
    server.Post(".*", handler);
    std::cout << url << "/" << std::endl;
    if (args.has_flag("--open"))
        open_page(url + "/");
    return server.listen_after_bind() ? 0 : 1;
}
} // namespace btk::cli
