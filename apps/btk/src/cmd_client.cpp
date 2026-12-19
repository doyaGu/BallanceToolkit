#include "btk/core/embedded_assets.hpp"
#include "btk/core/process.hpp"
#include "btk/core/project.hpp"
#include "btk/runtime/harness.hpp"
#include "btk/verify/suites.hpp"
#include "btk/verify/playback.hpp"
#include "btk/verify/models.hpp"
#include "btk/extract/scene.hpp"
#include "btk/view/client.hpp"
#include "btk/view/visual.hpp"
#include "cli_common.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <functional>
#include <sstream>
#include <thread>
#ifdef _WIN32
#include <io.h>
#else
#include <unistd.h>
#endif

namespace btk::cli {
namespace {
namespace fs = std::filesystem;
using namespace std::chrono_literals;
using btk::core::sha256_file;
using btk::verify::BallancedSmokeClassification;

std::string lower(std::string s) {
    for (auto &c : s)
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}
struct TemporaryGame {
    fs::path root;
    TemporaryGame() {
        root = resolve_work_dir({}, "client") / "Game";
        if (!fs::create_directory(root)) throw std::runtime_error("Client staging directory is not fresh");
    }
    ~TemporaryGame() {
        std::error_code ec;
        fs::remove_all(root, ec);
        fs::remove_all(root.parent_path() / "prefix", ec);
        fs::remove(root.parent_path(), ec);
    }
};

void copy_input(const fs::path &src, const fs::path &dst) {
    if (fs::is_symlink(src) || !fs::is_regular_file(src))
        throw std::runtime_error("Missing or linked client input: " + src.string());
    fs::create_directories(dst.parent_path());
    fs::copy_file(src, dst);
}

void stage_tree(const fs::path &src, const fs::path &dst, const fs::path &tree,
                const std::set<std::string> &extensions = {}, const std::set<std::string> &names = {}) {
    if (!fs::is_directory(src / tree) || fs::is_symlink(src / tree.parent_path()) || fs::is_symlink(src / tree))
        return;
    for (const auto &file : fs::recursive_directory_iterator(src / tree)) {
        if (file.is_symlink() || !file.is_regular_file()) continue;
        auto rel = file.path().lexically_relative(src);
        if (tree == "Bin" && rel.parent_path() != "Bin") continue;
        auto name = lower(rel.filename().string());
        if (name != "_marker_") {
            if (!extensions.empty() && !extensions.contains(lower(rel.extension().string())) &&
                !(tree == "Bin" && extensions.contains(".so") && name.find(".so.") != std::string::npos))
                continue;
            if (!names.empty() && !names.contains(name)) continue;
        }
        if (tree == "3D Entities" && !extensions.empty() &&
            lower(rel.generic_string()) == "3d entities/level/level_01.nmo")
            continue;
        copy_input(file.path(), dst / rel);
    }
}

void configure_native(const fs::path &bin, const fs::path &out) {
    std::map<std::string, std::map<std::string, std::string>> settings;
    if (fs::is_regular_file(bin / "Player.ini")) {
        std::istringstream stream(read_text_file(bin / "Player.ini"));
        std::string section, line;
        while (std::getline(stream, line)) {
            if (line.starts_with("\xef\xbb\xbf")) line.erase(0, 3);
            line.erase(line.find_last_not_of(" \t\r") + 1);
            line.erase(0, line.find_first_not_of(" \t"));
            if (line.empty() || line[0] == ';' || line[0] == '#') continue;
            if (line.front() == '[' && line.back() == ']')
                section = line.substr(1, line.size() - 2);
            else if (auto i = line.find('='); i != std::string::npos && !section.empty()) {
                auto key = line.substr(0, i), value = line.substr(i + 1);
                key.erase(key.find_last_not_of(" \t") + 1);
                value.erase(0, value.find_first_not_of(" \t"));
                settings[section][key] = value;
            }
        }
    }
    settings["Startup"]["ManualSetup"] = "0";
    settings["Startup"]["LogMode"] = "1";
    settings["Startup"]["Verbose"] = "1";
    settings["Graphics"]["FullScreen"] = "0";
    settings["Window"]["ClipCursor"] = "0";
    settings["Window"]["AlwaysHandleInput"] = "1";
    settings["Game"]["SkipOpening"] = "1";
    std::ostringstream ini;
    for (const auto &[section, values] : settings) {
        ini << "[" << section << "]\n";
        for (const auto &[k, v] : values)
            ini << k << "=" << v << "\n";
    }
    write_text_file(out, ini.str());
}

fs::path stage_native(const fs::path &root, const fs::path &runtime, const fs::path &game,
                      const fs::path &level, const std::string &probe) {
    for (auto tree : {"3D Entities", "Sounds", "Sounds_low", "Text", "Textures"})
        stage_tree(game, root, tree);
    for (auto tree : {"BuildingBlocks", "Managers", "Plugins", "RenderEngines", "ModLoader/Fonts", "Bin/data"})
        stage_tree(runtime, root, tree);
    stage_tree(runtime, root, "Bin", {".so", ".dylib", ".dll"});
#ifndef _WIN32
    // Keep version aliases local to the staged tree and preserve library identity.
    for (const auto *tree : {"Bin", "RenderEngines"}) {
        const auto source = fs::canonical(runtime / tree);
        for (const auto &file : fs::directory_iterator(source)) {
            if (!file.is_symlink()) continue;
            const auto name = file.path().filename();
            if (name.extension() != ".dylib" && name.extension() != ".so" &&
                name.string().find(".so.") == std::string::npos) continue;
            std::error_code ec;
            auto target = fs::canonical(file.path(), ec);
            if (ec || target.parent_path() != source) continue;
            const auto local = root / tree / target.filename();
            if (fs::is_regular_file(local))
                fs::create_symlink(target.filename(), root / tree / name);
        }
    }
#endif
    int managers = 0;
    for (const auto &file : fs::directory_iterator(root / "Managers")) {
        auto ext = lower(file.path().extension().string());
        if (file.is_regular_file() && file.path().filename().string().find("BMLPlus.") != std::string::npos &&
            (ext == ".dylib" || ext == ".so" || ext == ".dll"))
            ++managers;
    }
    if (managers != 1) throw std::runtime_error("Expected one BML+ manager");
    auto loader = root / "ModLoader";
    if (fs::exists(runtime / "ModLoader/BML.abi.json"))
        copy_input(runtime / "ModLoader/BML.abi.json", loader / "BML.abi.json");
    fs::create_directories(loader / "Configs");
    fs::create_directories(loader / "Mods");
    write_text_file(loader / "Configs/BML.cfg", "CustomMap {\n\tI LevelNumber 2\n}\n");
    write_text_file(loader / "Mods/ToolkitProbe.mod.as", probe);
    copy_input(level, loader / "Maps/Toolkit.nmo");
    copy_input(game / "base.cmo", root / "base.cmo");
#ifdef _WIN32
    const fs::path player = "Bin/Player.exe";
#else
    const fs::path player = "Bin/Player";
#endif
    copy_input(runtime / player, root / player);
    configure_native(runtime / "Bin", root / "Bin/Player.ini");
    return root / player;
}

fs::path stage_windows(const fs::path &root, const fs::path &game, const fs::path &level, const ParsedArgs &args,
                       const btk::core::Nmo &nmo) {
    stage_tree(game, root, "3D Entities", {".nmo"});
    stage_tree(game, root, "Textures", {".bmp", ".tga", ".jpg", ".jpc", ".avi", ".png"});
    stage_tree(game, root, "Sounds", {".wav", ".mp3"});
    stage_tree(game, root, "Text", {".txt"});
    stage_tree(game, root, "Bin", {".dll", ".bmp", ".ini"});
    stage_tree(game, root, "RenderEngines", {".dll", ".ini"});
    for (auto tree : {"Managers", "Plugins"})
        stage_tree(game, root, tree, {".dll"});
    const auto rules = btk::core::JsonDoc::parse(btk::core::load_asset_text("specs/script_rules.json").value());
    std::set<std::string> blocks;
    auto *stock = yyjson_obj_get(rules.root(), "retail_stock_dlls");
    for (size_t i = 0; i < yyjson_arr_size(stock); ++i)
        blocks.insert(lower(yyjson_get_str(yyjson_arr_get(stock, i))));
    if (blocks.empty()) throw std::runtime_error("Missing stock DLL list");
    stage_tree(game, root, "BuildingBlocks", {".dll"}, blocks);
    if (fs::exists(game / "Dsetup.dll")) copy_input(game / "Dsetup.dll", root / "Dsetup.dll");
    copy_input(game / (args.has_flag("--original") ? "Bin/Player.exe.orig" : "Bin/Player.exe"),
               root / "Bin/Player.exe");
    copy_input(level, root / "3D Entities/Level/Level_01.NMO");
    if (args.has_flag("--direct"))
        btk::runtime::write_harness(root / "base.cmo", nmo);
    else
        copy_input(game / "base.cmo", root / "base.cmo");
    return root / "Bin/Player.exe";
}

std::optional<int> launch(const std::vector<std::string> &cmd, btk::core::ProcessOptions opts, int seconds, bool playback = false, const std::function<void()>& update = {}) {
    opts.output_log = opts.cwd.value() / "client.log";
    auto child = btk::core::PipeProcess::spawn(cmd, opts);
    child.close_stdin();
    auto until = std::chrono::steady_clock::now() + std::chrono::seconds(seconds);
    while (child.running() && std::chrono::steady_clock::now() < until &&
           !(playback && fs::exists(*opts.cwd / "Toolkit.done"))) {
        if (update) update();
        std::this_thread::sleep_for(50ms);
    }
    if (!child.running()) return child.wait();
    child.kill();
    child.wait();
    return std::nullopt;
}

void configure_wine(const std::string &wine, btk::core::ProcessOptions &opts) {
    auto folder = opts.cwd->parent_path();
    opts.env_overrides["WINEPREFIX"] = (folder.parent_path() / "prefix").string();
    opts.env_overrides["WINEDEBUG"] = "-all";
    std::string path = "Z:" + folder.string();
    std::replace(path.begin(), path.end(), '/', '\\');
    auto file = folder / "Bin/Player.ini";
    if (fs::is_regular_file(file)) {
        auto ini = read_text_file(file);
        for (auto [a, b] :
             std::map<std::string, std::string>{{"Width=640", "Width=1280"},
                                                {"Height=480", "Height=800"},
                                                {"UnlockWidescreen=0", "UnlockWidescreen=1"},
                                                {"UnlockHighResolution=0", "UnlockHighResolution=1"}}) {
            if (auto i = ini.find(a); i != std::string::npos) ini.replace(i, a.size(), b);
        }
        write_text_file(file, ini);
    }
    for (auto [key, value] : std::map<std::string, std::string>{{"FullScreen", "0"},
                                                                {"VideoMode", "0x05000320"},
                                                                {"VideoDriver", "0"},
                                                                {"Language", "1"},
                                                                {"TargetDir", path}}) {
        if (launch({wine, "reg", "add", R"(HKLM\Software\Ballance\Settings)", "/v", key, "/t",
                    key == "TargetDir" ? "REG_SZ" : "REG_DWORD", "/d", value, "/f", "/reg:32"},
                   opts, 45) != 0)
            throw std::runtime_error("Cannot initialize disposable Wine prefix");
    }
}

using Doc = btk::core::JsonMutDoc;
using Val = yyjson_mut_val;
void field(Doc &d, Val *obj, const char *k, const std::string &v) {
    yyjson_mut_obj_add_strcpy(d.get(), obj, k, v.c_str());
}
void classification(Doc &d, Val *obj, const BallancedSmokeClassification &c) {
    field(d, obj, "stage", c.stage);
    field(d, obj, "diagnostics", c.diagnostics);
    if (c.active_ball.empty())
        yyjson_mut_obj_add_null(d.get(), obj, "active_ball");
    else
        field(d, obj, "active_ball", c.active_ball);
    auto *ms = yyjson_mut_obj_add_arr(d.get(), obj, "milestones");
    for (auto &m : c.milestones)
        yyjson_mut_arr_add_strcpy(d.get(), ms, m.c_str());
    auto *errors = yyjson_mut_obj_add_arr(d.get(), obj, "engine_errors");
    for (auto &m : c.engine_errors)
        yyjson_mut_arr_add_strcpy(d.get(), errors, m.c_str());
}

std::string observe(Doc &d, Val *obj) {
    auto *checks = yyjson_mut_obj_add_obj(d.get(), obj, "observations");
    std::string status = "passed";
    for (const auto *key : {"render", "input", "shadow", "respawn"}) {
        std::cerr << "Did " << key << " work correctly? [y/n/skip] " << std::flush;
        std::string answer;
        std::getline(std::cin, answer);
        answer = lower(answer);
        field(d, checks, key, answer == "y" ? "passed" : answer == "n" ? "failed" : "unverified");
        if (answer == "n")
            status = "failed";
        else if (answer != "y" && status == "passed")
            status = "review";
        if (answer != "y" && std::string_view(key) == "render") break;
    }
    return status;
}
} // namespace

int cmd_tas_resume(const std::vector<std::string> &raw) {
    auto args = parse_args(raw, {});
    fs::path dir(args.require_positional(0, "parked capture"));
    auto slot = core::JsonDoc::parse_file(dir / "parked.json");
    int frame = int(core::json_int(slot.root(), "frame").value_or(0));
    auto digest = std::string(core::json_str(slot.root(), "map_sha256").value_or(""));
    auto branch = verify::prepare_playback(dir / "source.json", digest, 0, args.get_all("--edit"));
    if (frame < branch.first || frame >= branch.last || (branch.edited && branch.edited <= frame))
        throw std::invalid_argument("resume edits must follow the parked frame");
    if (fs::exists(dir / "resume.json") || fs::exists(dir / "playback.json"))
        throw std::invalid_argument("parked run already consumed");
    core::write_text_atomic(dir / "resume.json", verify::input_movie(branch, branch.tape.substr(9)));
    return 0;
}

int cmd_tas_editor(const std::vector<std::string> &raw) {
    auto args = parse_args(raw, {}, {{"-o", "--out"}});
    fs::path dir(args.require_positional(0, "capture"));
    auto meta = core::JsonDoc::parse_file(dir / "playback.json");
    auto mode = core::json_str(meta.root(), "playback");
    if (mode != "keys" && mode != "record" && mode != "assisted") throw std::invalid_argument("expected native TAS capture");
    auto digest = std::string(core::json_str(meta.root(), "map_sha256").value_or(""));
    auto tape = verify::prepare_playback(dir / "movie.json", digest);
    view::write_tas_editor(dir, args.require_value("--out"),
                           verify::input_movie(tape, tape.tape.substr(9)));
    return 0;
}

int cmd_penetration(const std::vector<std::string> &raw) {
    auto args = parse_args(raw, {"--json"});
    const auto level = args.require_positional(0, "level");
    fs::path run(args.require_value("--run"));
    bool native = fs::exists(run / "playback.json");
    auto meta = core::JsonDoc::parse_file(run / (native ? "playback.json" : "result.json"));
    if (core::json_str(meta.root(), "map_sha256") != sha256_file(level))
        throw std::invalid_argument("motion and level differ");
    if (native && core::json_str(meta.root(), "playback") != "keys" &&
        core::json_str(meta.root(), "playback") != "record")
        throw std::invalid_argument("pose playback cannot establish physical contact");
    auto report = verify::inspect_penetration(extract::load_scene(level, resolve_nmo(args), true),
                                    run / (native ? "motion.csv" : "physics.csv"), args.get_all("--body"),
                                    args.get_double("--radius", 2.), args.get_double("--allowance", .2));
    if (args.has_flag("--json")) std::cout << report.json << "\n";
    else std::cout << report.status << " · " << report.scanned << " intervals, "
                   << report.failures << " penetrations, " << report.suspects << " for review\n";
    return report.status == "passed" ? 0 : report.status == "failed" ? 1 : 3;
}

int cmd_models(const std::vector<std::string> &raw) {
    auto args = parse_args(raw, {"--json"});
    const auto nmo = resolve_nmo(args);
    auto scene = extract::load_scene(args.require_positional(0, "level"), nmo);
    std::optional<std::vector<extract::SceneObject>> reference;
    if (auto path = args.get("--reference")) reference = extract::load_scene(*path, nmo);
    auto report = verify::inspect_models(scene, reference ? &*reference : nullptr);
    if (args.has_flag("--json")) std::cout << report.json << "\n";
    else std::cout << report.status << " · " << report.scanned << " meshes, " << report.failures
                   << " failures, " << report.suspects << " for review\n";
    return report.status == "passed" ? 0 : report.status == "failed" ? 1 : 3;
}

int cmd_visual(const std::vector<std::string> &raw) {
    auto args = parse_args(raw, {"--json"}, {{"-o", "--out"}});
    std::optional<view::ModelBaseline> models;
    if (auto path = args.get("--models"))
        models.emplace(view::ModelBaseline{sha256_file(*path), extract::load_scene(*path, resolve_nmo(args))});
    auto r = view::compare_captures(args.require_value("--baseline"), args.require_positional(0, "capture"),
                                    args.get("--regions"), args.get("--out"), args.get("--html"),
                                    models ? &*models : nullptr);
    std::cout << (args.has_flag("--json") ? r.json : r.status) << "\n";
    return r.status == "passed" ? 0 : r.status == "failed" ? 1 : 3;
}

int cmd_client(const std::vector<std::string> &raw) {
    auto args = parse_args(raw, {"--original", "--direct", "--control", "--review", "--fast", "--shadow-off", "--json"});
    if (args.has_value("--playback"))
        throw std::invalid_argument("only TAS arrow input is supported, use --replay MOVIE");
    auto replay = args.get("--replay");
    const int record = args.get_int("--record", 0);
    if (args.has_value("--record")) {
        if (replay || record < 2) throw std::invalid_argument("use either --record N or --replay");
        replay = "";
    }
    auto guide = args.get("--guide");
    int correct = args.get_int("--rerecord-from", 0);
    if (guide.has_value() != args.has_value("--rerecord-from") ||
        (guide && (!replay || record || args.has_value("--sync") || args.has_value("--park-at") ||
                   args.has_value("--edit") || args.has_value("--baseline"))))
        throw std::invalid_argument("use --guide DIR --rerecord-from FRAME with an unedited --replay movie");
    bool shadow_off = args.has_flag("--shadow-off");
    if (shadow_off && (!replay || record || guide || args.has_value("--park-at") || args.has_flag("--fast")))
        throw std::invalid_argument("--shadow-off needs a normal pure input replay");
    int park = args.get_int("--park-at", 0);
    if (args.has_value("--park-at") && (!replay || record || park < 1 || args.has_value("--sync")))
        throw std::invalid_argument("--park-at requires a standalone native input movie");
    if (args.has_flag("--fast") && (!replay || record)) throw std::invalid_argument("--fast requires --replay");
    if (!replay && (args.has_value("--until") || args.has_value("--edit") || args.has_value("--sync")))
        throw std::invalid_argument("TAS options require --replay");
    const int seconds = args.get_int("--seconds", replay ? 1800 : 25);
    if (seconds < 1 || seconds > (replay ? 7200 : 300)) throw std::invalid_argument("invalid client timeout");
    Doc d;
    auto *root = yyjson_mut_obj(d.get());
    yyjson_mut_doc_set_root(d.get(), root);
    auto finish = [&](const std::string &status) {
        field(d, root, "status", status);
        std::cout << d.dump(YYJSON_WRITE_ALLOW_INVALID_UNICODE |
                            (args.has_flag("--json") ? 0 : YYJSON_WRITE_PRETTY))
                  << "\n";
        return status == "review" ? 3 : status == "passed" ? 0 : 1;
    };
    if (auto log = args.get("--classify-log")) {
        if (replay) throw std::invalid_argument("log classification alone cannot prove playback");
        auto c = btk::verify::classify_ballanced_log(read_text_file(*log), 0);
        classification(d, root, c);
        return finish(c.status);
    }
#ifdef _WIN32
    if (args.has_value("--wine")) throw std::invalid_argument("Use --wine on a Unix host");
    const bool tty = ::_isatty(::_fileno(stdin));
#else
    const bool tty = ::isatty(STDIN_FILENO);
#endif
    if (args.has_flag("--review") && !tty)
        throw std::invalid_argument("--review requires an interactive terminal");
    auto wine = args.get("--wine");
    auto native = args.get("--ballanced");
    if (native && (wine || args.has_flag("--original")))
        throw std::invalid_argument("Choose a single player runtime");
    auto game = resolve_game(args);
    if (!native && !wine && !args.has_flag("--original")) {
        if (auto *p = std::getenv("BALLANCED_ROOT"); p && *p)
            native = p;
        else if (game && fs::is_regular_file(*game / "Bin/Player"))
            native = game->string();
    }
    if (!game && native) game = *native;
    if (!game) throw std::invalid_argument("client needs --game");
#ifndef _WIN32
    if (!native && !wine) throw std::invalid_argument("Set --ballanced or --wine");
#endif
    if (native && args.has_flag("--direct")) throw std::invalid_argument("--direct is for Windows Player only");
    const auto capture = args.get("--capture");
    if (!capture && args.has_value("--baseline")) throw std::invalid_argument("--baseline needs --capture");
    if (!capture && (args.has_value("--frames") || args.has_value("--watch")))
        throw std::invalid_argument("--frames and --watch require --capture");
    std::string probe;
    if (native) probe = core::load_asset_text("verify/ToolkitProbe.mod.as").value();
    const auto level = resolve_level(args.require_positional(0, "level"), game).path;
    std::optional<verify::ClientPlayback> tape;
    if (replay) {
        if (!native || !capture || args.has_flag("--control") || args.has_flag("--review"))
            throw std::invalid_argument("--replay needs a single native run and --capture");
        tape = verify::prepare_playback(*replay, sha256_file(level), args.get_int("--until", 0),
                                        args.get_all("--edit"), record);
        if (shadow_off) {
            if (tape->sparse) throw std::invalid_argument("sparse replay cannot be a shadow control");
            auto token = std::string("/* shadow control */");
            probe.replace(probe.find(token), token.size(), R"(if (mat !is null && BML::CK::GetName(mat) == "TT_SimpleShadow Material") {
                            mesh.SetChannelDestBlend(k, VXBLEND_ONE);
                            Visual(ctx, "shadow-off " + sample + " " + BML::CK::GetName(obj));
                        })");
        }
        if (auto sync = args.get("--sync")) {
            auto source = fs::path(*sync);
            auto ref = verify::prepare_playback(source / "movie.json", tape->map_digest);
            const int count = (tape->edited ? tape->edited : tape->last+1) - tape->first;
            if (record || count<1 || ref.first!=tape->first || ref.last<tape->first+count-1 ||
                ref.tape.compare(9,count,tape->tape,9,count)!=0 || !fs::is_regular_file(source / "motion.csv"))
                throw std::invalid_argument("TAS baseline lacks a matching unedited input prefix");
        }
        probe.insert(probe.find("    void OnProcess"), core::load_asset_text("verify/Playback.as").value());
        probe.insert(probe.find("        ctx.Events().OnPostStartMenu"),
                     "        Playback(ctx);\n        ctx.Events().OnBallOff(BML::EventCallback(this.Fall));\n");
        probe.insert(probe.find("    }\n    int sample"), "        Playback(ctx);\n");
        if (guide) {
            if (correct<=tape->first || correct>tape->last || !tape->reference.empty())
                throw std::invalid_argument("invalid guide correction range");
            probe.replace(probe.find("int correctFrom = 0;"), 20, "int correctFrom = " + std::to_string(correct) + ";");
        }
        if (park) {
            if (park < tape->first || park >= tape->last || !tape->reference.empty())
                throw std::invalid_argument("park frame must precede the end of a TAS movie");
            probe.replace(probe.find("int parkAt = 0;"), 15, "int parkAt = " + std::to_string(park) + ";");
        }
        probe.replace(probe.find("++sample;"), 9, "if (sample == 0 || done || Resume(ctx)) return; ++rendered;");
    }
    view::ClientSamples samples;
    if (capture) {
        if (!native || args.has_flag("--control") || args.has_flag("--review"))
            throw std::invalid_argument("--capture needs a single native Ballanced runtime");
        if (fs::exists(*capture) && (!fs::is_directory(*capture) || !fs::is_empty(*capture)))
            throw std::invalid_argument("Capture directory must be empty");
        std::string defaults = "270,360,450";
        if (tape) {
            defaults.clear();
            int count = std::min(24, tape->last - tape->first);
            for (int i = 0; i <= count; ++i) {
                if (i) defaults += ",";
                defaults += std::to_string(tape->first + i * (tape->last - tape->first) / std::max(1, count));
            }
        }
        if (tape && !tape->samples.empty()) {
            defaults.clear();
            for (int frame : tape->samples) {
                if (!defaults.empty()) defaults += ",";
                defaults += std::to_string(frame);
            }
        }
        const bool all = args.get("--frames") == "all";
        if (all && (!tape || args.has_flag("--fast") || tape->sparse))
            throw std::invalid_argument("--frames all requires normal native replay");
        samples = view::client_samples(all ? std::to_string(tape->first) : args.get("--frames").value_or(defaults),
                                       args.get_all("--watch"));
        if (all)
            for (int f = tape->first + 1; f <= tape->last; ++f) samples.frames.insert(f);
        if (tape && (*samples.frames.begin() < tape->first || *samples.frames.rbegin() > tape->last))
            throw std::invalid_argument("sample outside replay");
        std::string selected, watched;
        if (all) selected = " || true";
        else for (int frame : samples.frames) selected += " || sample == " + std::to_string(frame);
        probe.replace(probe.find("/* samples */"), 13, selected);
        for (size_t i = 0; i < samples.bodies.size(); ++i)
            watched += "Observe(ctx, engine, tag, \"" + samples.bodies[i] + "\", " + std::to_string(i) + ");\n";
        probe.replace(probe.find("// watched objects"), 18, watched);
        if (tape) {
            if (args.has_flag("--fast") || tape->sparse) {
                tape->sparse = true;
                tape->samples.assign(samples.frames.begin(), samples.frames.end());
                std::string render;
                for (int frame : samples.frames)
                    render += " || nextFrame == " + std::to_string(frame) +
                              " || nextFrame == " + std::to_string(frame - 1);
                // The Player checks its render limit before the next Process. Schedule a
                // warm-up before each requested backbuffer without skipping any logic tick.
                probe.insert(probe.find("        ++ticks;"),
                    "        tm.SetFrameRateLimit(0.0001f); tm.SetBehavioralRateLimit(100000);\n"
                    "        tm.ChangeLimitOptions((nextFrame % 120 == 0" + render +
                    ") ? CK_FRAMERATE_FREE : CK_FRAMERATE_LIMIT, CK_BEHRATE_LIMIT);\n");
            }
            std::string motion;
            for (auto& name : samples.bodies)
                if (name != "Ball_Wood" && name != "Ball_Paper" && name != "Ball_Stone")
                    motion += "Track(ctx, engine, \"" + name + "\");\n";
            probe.replace(probe.find("// tracked bodies"), 17, motion);
        }
    }
    auto nmo = resolve_nmo(args);
    auto run = [&](const fs::path &path, Val *obj) -> std::string {
        if (lower(path.extension().string()) != ".nmo") throw std::invalid_argument("Expected a packed .nmo");
        const auto digest = sha256_file(path);
        if (tape && digest != tape->map_digest) throw std::invalid_argument("map changed during playback staging");
        auto check = btk::core::run_process({nmo.executable(), "validate", "all", path.string()});
        if (check.exit_code != 0) {
            field(d, obj, "nmo_validation", "failed");
            field(d, obj, "diagnostics", check.stderr_text);
            return "failed";
        }
        TemporaryGame temp;
        auto &dir = temp.root;
        auto binary =
            native ? stage_native(dir, *native, *game, path, probe) : stage_windows(dir, *game, path, args, nmo);
        if (!fs::is_regular_file(dir / "3D Entities/Gameplay.nmo"))
            throw std::runtime_error("Missing Gameplay.nmo");
        if (fs::is_regular_file(*game / "Database.tdb")) copy_input(*game / "Database.tdb", dir / "Database.tdb");
        if (sha256_file(dir / (native ? "ModLoader/Maps/Toolkit.nmo" : "3D Entities/Level/Level_01.NMO")) !=
            digest)
            throw std::runtime_error("Level changed during validation");
        field(d, obj, "platform", native ? "Ballanced + BML+" : wine ? "Wine" : "Windows");
        field(d, obj, "startup",
              native                      ? "BML+ custom map"
              : args.has_flag("--direct") ? "test harness"
                                          : "original menu");
        field(d, obj, "map_sha256", digest);
        field(d, obj, "map_name", path.filename().string());
        field(d, obj, "player", args.has_flag("--original") ? "Player.exe.orig" : binary.filename().string());
        field(d, obj, "player_sha256", sha256_file(binary));
        field(d, obj, "base_sha256", sha256_file(dir / "base.cmo"));
        field(d, obj, "nmo_validation", "passed");
        if (native) {
            for (const auto &manager : fs::directory_iterator(dir / "Managers")) {
                if (manager.path().filename().string().find("BMLPlus.") != std::string::npos &&
                    manager.is_regular_file())
                    field(d, obj, "loader_sha256", sha256_file(manager.path()));
            }
            if (auto sync = args.get("--sync")) {
                auto meta = core::JsonDoc::parse_file(fs::path(*sync) / "playback.json");
                auto mode = core::json_str(meta.root(), "playback");
                if (mode != "keys" && mode != "record")
                    throw std::invalid_argument("TAS sync requires native input evidence");
                for (auto key : {"map_sha256", "base_sha256", "player_sha256", "loader_sha256"}) {
                    auto value = core::json_str(meta.root(), key);
                    auto current = yyjson_mut_get_str(yyjson_mut_obj_get(obj, key));
                    if (!current || !value || *value != current)
                        throw std::invalid_argument(std::string("TAS runtime mismatch in ") + key);
                }
            }
            field(d, obj, "probe_sha256", sha256_file(dir / "ModLoader/Mods/ToolkitProbe.mod.as"));
            yyjson_mut_obj_add_int(d.get(), obj, "level_number", 2);
        }
        btk::core::ProcessOptions opts;
        opts.cwd = binary.parent_path();
        opts.env_overrides = {{"HOME", dir.string()}, {"XDG_CONFIG_HOME", (dir / "config").string()}};
        std::vector<std::string> cmd{binary.string()};
        if (wine) {
            configure_wine(*wine, opts);
            cmd.insert(cmd.begin(), *wine);
        }
        if (args.has_flag("--review")) std::cerr << "Testing " << path.filename() << "\n";
        auto start = std::chrono::steady_clock::now();
        if (tape) {
            core::write_text_atomic(binary.parent_path() / "Toolkit.bin", tape->tape);
            field(d, obj, "shadow_control", shadow_off ? "disabled" : "normal");
            field(d, obj, "render_schedule", tape->sparse ? "sparse" : "normal");
            if (guide) {
                core::write_text_atomic(binary.parent_path() / "ToolkitGuide.bin", verify::recording_targets(*tape, *guide));
                yyjson_mut_obj_add_int(d.get(), obj, "rerecord_from", correct);
            }
            field(d, obj, "playback", guide ? "assisted" : record ? "record" : "keys");
            field(d, obj, "tape_sha256", core::sha256_text(tape->tape));
        }
        std::function<void()> update;
        bool published = false, resumed = false;
        if (park) {
            const fs::path slot(*capture);
            if (!fs::exists(slot)) fs::create_directories(slot);
            update = [&, slot] {
                if (resumed || !fs::exists(*opts.cwd / "Toolkit.parked")) return;
                if (!published) {
                    core::write_text_atomic(slot / "source.json", verify::input_movie(*tape, tape->tape.substr(9)));
                    core::write_text_atomic(slot / "parked.json", "{\"frame\":" + std::to_string(park) +
                                            ",\"map_sha256\":\"" + digest + "\"}");
                    published = true;
                }
                if (!fs::is_regular_file(slot / "resume.json")) return;
                auto branch = verify::prepare_playback(slot / "resume.json", digest);
                if (branch.first != tape->first || branch.last != tape->last ||
                    branch.sparse != tape->sparse || branch.samples != tape->samples ||
                    branch.tape.compare(0, 10 + park - tape->first, tape->tape, 0, 10 + park - tape->first))
                    throw std::invalid_argument("branch changes parked input history");
                core::write_text_atomic(*opts.cwd / "ToolkitBranch.bin", branch.tape);
                core::write_text_atomic(*opts.cwd / "Toolkit.resume", "ready");
                *tape = std::move(branch);
                resumed = true;
            };
        }
        auto code = launch(cmd, opts, seconds, tape.has_value(), update);
        if (park) {
            yyjson_mut_obj_add_int(d.get(), obj, "park_at", park);
            yyjson_mut_obj_add_bool(d.get(), obj, "branch_sent", resumed);
            field(d, obj, "branch_sha256", core::sha256_text(tape->tape));
        }
        yyjson_mut_obj_add_real(d.get(), obj, "seconds",
                                std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count());
        yyjson_mut_obj_add_bool(d.get(), obj, "survived", !code);
        if (code)
            yyjson_mut_obj_add_int(d.get(), obj, "exit_code", *code);
        else
            yyjson_mut_obj_add_null(d.get(), obj, "exit_code");
        if (wine) {
            auto server = fs::path(*wine).parent_path() / "wineserver";
            if (fs::is_regular_file(server)) launch({fs::absolute(server).string(), "-k"}, opts, 10);
        }
        auto *logs = yyjson_mut_obj_add_obj(d.get(), obj, "logs");
        auto log = [&](const fs::path &file) {
            if (!fs::is_regular_file(file) || fs::is_symlink(file)) return std::string{};
            auto text = read_text_file(file);
            auto key = file.lexically_relative(dir).generic_string();
            yyjson_mut_obj_add(
                logs, yyjson_mut_strcpy(d.get(), key.c_str()),
                yyjson_mut_strcpy(d.get(), text.c_str() + (text.size() > 1900 ? text.size() - 1900 : 0)));
            return text;
        };
        log(dir / "Bin/Player.log");
        log(dir / "Bin/client.log");
        std::string status;
        if (native) {
            auto events = log(dir / "ModLoader/ModLoader.log");
            auto c = btk::verify::classify_ballanced_log(events, code.value_or(0));
            classification(d, obj, c);
            status = c.status;
            if (tape) {
                auto visuals = dir / "Bin/ToolkitVisual.log";
                if (fs::is_regular_file(visuals) && !fs::is_symlink(visuals))
                    events += "\n" + read_text_file(visuals);
                fs::create_directories(*capture);
                core::write_text_atomic(fs::path(*capture) / "replay.log", events);
                auto motion = dir / "Bin/ToolkitMotion.csv";
                if (fs::is_regular_file(motion) && !fs::is_symlink(motion))
                    fs::copy_file(motion, fs::path(*capture) / "motion.csv");
            }
            if (capture && status == "review" && !code) {
                auto count = view::save_client_samples(samples, events, dir, *capture, digest);
                yyjson_mut_obj_add_uint(d.get(), obj, "captured_frames", count);
                field(d, obj, "capture", *capture);
                if (tape) {
                    std::string masks;
                    auto source = dir / "Bin/ToolkitInputs.bin";
                    if (fs::is_regular_file(source) && !fs::is_symlink(source)) masks = read_text_file(source);
                    if (!masks.empty()) core::write_text_atomic(fs::path(*capture) / "movie.json",
                                                                verify::input_movie(*tape, masks));
                    auto actual = fs::path(*capture) / "motion.csv";
                    const auto evidence = verify::check_playback(*tape, events, masks, actual);
                    yyjson_mut_obj_add_int(d.get(), obj, "last", evidence.last);
                    yyjson_mut_obj_add_int(d.get(), obj, "rendered", evidence.rendered);
                    yyjson_mut_obj_add_int(d.get(), obj, "observed", evidence.observed);
                    yyjson_mut_obj_add_int(d.get(), obj, "first_drift", evidence.drift);
                    yyjson_mut_obj_add_int(d.get(), obj, "material_mismatches", evidence.wrong);
                    yyjson_mut_obj_add_int(d.get(), obj, "checkpoints", evidence.checkpoints);
                    yyjson_mut_obj_add_bool(d.get(), obj, "native_finish", evidence.finish);
                    yyjson_mut_obj_add_bool(d.get(), obj, "fell", evidence.fell);
                    if (!record && !guide) yyjson_mut_obj_add_bool(d.get(), obj, "inputs_match", evidence.synced);
                    bool range = evidence.last == tape->last && !evidence.fell &&
                                 masks.size() == size_t(tape->last - tape->first + 1) &&
                                 evidence.observed == tape->last - tape->first + 1 && fs::is_regular_file(actual);
                    if (guide) {
                        field(d, obj, "physics_replay", "assisted");
                        status = range ? "review" : "failed";
                    } else {
                        field(d, obj, "physics_replay", evidence.complete ? "passed" : range ? "partial" : "failed");
                        status = evidence.complete ? "passed" : range && (record || (evidence.synced && !tape->full)) ? "review" : "failed";
                    }
                }
                if (auto sync = args.get("--sync")) {
                    int until = tape->edited ? tape->edited-1 : tape->last;
                    int drift = verify::compare_motion(fs::path(*sync) / "motion.csv",
                                                       fs::path(*capture) / "motion.csv", tape->first, until);
                    yyjson_mut_obj_add_int(d.get(), obj, "sync_until", until);
                    yyjson_mut_obj_add_int(d.get(), obj, "first_desync", drift);
                    if (drift) {
                        yyjson_mut_obj_remove_key(obj, "physics_replay");
                        field(d, obj, "physics_replay", "desynced");
                        status = "failed";
                    }
                }
                if (count != samples.frames.size() || status == "failed") status = "failed";
                else if (auto ref = args.get("--baseline")) {
                    auto diff = view::compare_captures(*ref, *capture, std::nullopt, fs::path(*capture) / "diff");
                    if (!tape || diff.status != "passed") status = diff.status;
                    field(d, obj, "comparison", (fs::path(*capture) / "diff/visual.json").string());
                }
            }
        } else {
            auto *errors = yyjson_mut_obj_add_arr(d.get(), obj, "engine_errors");
            for (const auto &f : fs::recursive_directory_iterator(dir)) {
                if (lower(f.path().extension().string()) != ".csv") continue;
                std::istringstream stream(log(f.path()));
                if (!lower(f.path().filename().string()).starts_with("error")) continue;
                std::string row;
                while (std::getline(stream, row))
                    if (std::count(row.begin(), row.end(), ',') >= 3 &&
                        lower(row).find("systemname") == std::string::npos) {
                        yyjson_mut_arr_add_strcpy(d.get(), errors,
                                                  f.path().lexically_relative(dir).string().c_str());
                        break;
                    }
            }
            status = code.value_or(0) || yyjson_mut_arr_size(errors) ? "failed" : "review";
        }
        if (status == "review" && args.has_flag("--review")) return observe(d, obj);
        return status;
    };
    std::string control;
    if (args.has_flag("--control")) {
        auto *ref = yyjson_mut_obj_add_obj(d.get(), root, "control");
        control = run(*game / "3D Entities/Level/Level_01.NMO", ref);
        field(d, ref, "status", control);
    }
    auto status = run(level, root);
    if (!control.empty()) {
        field(d, root, "target_status", status);
        if (control == "failed" || (control == "review" && status == "passed")) status = control;
    }
    if (replay && capture && fs::is_directory(*capture))
        core::write_text_atomic(fs::path(*capture) / "playback.json", d.dump(YYJSON_WRITE_ALLOW_INVALID_UNICODE));
    return finish(status);
}
} // namespace btk::cli
