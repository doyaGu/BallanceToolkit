#include "btk/extract/release.hpp"
#include "btk/core/project.hpp"
#include "btk/verify/traces.hpp"
#include "bounded.hpp"
#include "cli_common.hpp"

#include "btk/autoplay/pool.hpp"
#include "btk/autoplay/refine.hpp"
#include "btk/autoplay/solve.hpp"
#include "btk/core/json_util.hpp"
#include "btk/extract/check.hpp"
#include "btk/extract/scene.hpp"
#include "btk/extract/summary.hpp"
#include "btk/verify/camera_occlusion.hpp"
#include "btk/verify/compare.hpp"
#include "btk/verify/report.hpp"
#include "btk/verify/shadow_render.hpp"
#include "btk/view/diagnostic_export.hpp"
#include "btk/view/preview.hpp"
#include "btk/view/render.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace btk::cli {

namespace {

std::vector<std::string> split_csv_tokens(std::string_view text) {
    std::vector<std::string> out;
    std::size_t pos = 0;
    while (pos <= text.size()) {
        std::size_t comma = text.find(',', pos);
        std::string_view part = (comma == std::string_view::npos)
                                    ? text.substr(pos)
                                    : text.substr(pos, comma - pos);
        while (!part.empty() && (part.front() == ' ' || part.front() == '\t')) part.remove_prefix(1);
        while (!part.empty() && (part.back() == ' ' || part.back() == '\t')) part.remove_suffix(1);
        if (!part.empty()) out.emplace_back(part);
        if (comma == std::string_view::npos) break;
        pos = comma + 1;
    }
    return out;
}

std::vector<std::string> load_commands_file(const std::filesystem::path& path) {
    std::string text = read_text_file(path);
    auto trimmed = text;
    while (!trimmed.empty() && std::isspace(static_cast<unsigned char>(trimmed.front()))) {
        trimmed.erase(trimmed.begin());
    }
    std::vector<std::string> cmds;
    if (!trimmed.empty() && (trimmed.front() == '{' || trimmed.front() == '[')) {
        auto doc = btk::core::JsonDoc::parse(text);
        yyjson_val* arr = doc.root();
        if (yyjson_is_obj(arr)) {
            arr = yyjson_obj_get(arr, "commands");
        }
        if (!arr || !yyjson_is_arr(arr)) {
            throw std::runtime_error("JSON command file must be a string array or object with \"commands\"");
        }
        std::size_t idx = 0, max = 0;
        yyjson_val* v = nullptr;
        yyjson_arr_foreach(arr, idx, max, v) {
            if (yyjson_is_str(v)) cmds.emplace_back(yyjson_get_str(v), yyjson_get_len(v));
        }
        return cmds;
    }
    std::istringstream iss(text);
    std::string line;
    while (std::getline(iss, line)) {
        while (!line.empty() && (line.back() == '\r' || line.back() == '\n')) line.pop_back();
        if (!line.empty() && line[0] != '#') cmds.push_back(std::move(line));
    }
    return cmds;
}

int benchmark_solver(const ParsedArgs& args, const btk::autoplay::SolverConfig& cfg, int sector) {
    auto level = cfg.level_nmo;
    if (std::filesystem::is_directory(level)) {
        level = cfg.work / "benchmark.nmo";
        if (std::filesystem::exists(level)) throw std::invalid_argument("benchmark.nmo already exists");
        pack_project_dir(cfg.nmo, cfg.level_nmo, level);
    }
    auto ball = cfg.start_ball.value_or(cfg.official_level
        ? btk::runtime::retail_start_ball(*cfg.official_level) : "Wood");
    int frames = args.get_int("--step-frames", 20);
    if (frames < 1 || frames > btk::runtime::kMostFrames) throw std::invalid_argument("invalid --step-frames");
    btk::core::JsonMutDoc doc;
    auto d = doc.get();
    auto root = yyjson_mut_obj(d);
    yyjson_mut_doc_set_root(d, root);
    yyjson_mut_obj_add_strcpy(d, root, "level", level.string().c_str());
    yyjson_mut_obj_add_int(d, root, "sector", sector);
    yyjson_mut_obj_add_strcpy(d, root, "ball", ball.c_str());
    yyjson_mut_obj_add_int(d, root, "batches", 3);
    yyjson_mut_obj_add_int(d, root, "step_frames", frames);
    auto runs = yyjson_mut_obj_add_arr(d, root, "runs");
    double base = 0;
    std::istringstream list(args.get_or("--bench-workers", "1,4"));
    std::string token;
    while (std::getline(list, token, ',')) {
        std::istringstream input(token);
        int workers;
        char extra;
        if (!(input >> workers) || workers < 1 || workers > 32 || (input >> extra))
            throw std::invalid_argument("invalid --bench-workers");
        auto t0 = std::chrono::steady_clock::now();
        auto sim = btk::autoplay::PoolSim::start(cfg.nmo, cfg.game, level,
            cfg.work / ("bench-" + std::to_string(workers)), sector, ball, workers);
        auto pool = sim->pool();
        auto us = pool->benchmark_restores(*sim, frames);
        // A single-worker control session has no pool-wide stats operation.
        yyjson_mut_val* stats = yyjson_mut_null(d);
        if (workers > 1) {
            auto reply = pool->request_simple("stats");
            stats = yyjson_val_mut_copy(d, reply.root());
        }
        sim->close();
        const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        std::sort(us.begin(), us.end());
        const double fps = 36.0 * frames / wall;
        if (!base) base = fps;
        auto run = yyjson_mut_arr_add_obj(d, runs);
        yyjson_mut_obj_add_int(d, run, "workers", workers);
        yyjson_mut_obj_add_real(d, run, "wall_s", wall);
        yyjson_mut_obj_add_int(d, run, "total_frames", frames * 36);
        yyjson_mut_obj_add_real(d, run, "frames_per_sec", fps);
        yyjson_mut_obj_add_int(d, run, "nodes_expanded", 24);
        yyjson_mut_obj_add_real(d, run, "nodes_per_sec", 24 / wall);
        yyjson_mut_obj_add_int(d, run, "probes_run", 12);
        yyjson_mut_obj_add_real(d, run, "probes_per_sec", 12 / wall);
        yyjson_mut_obj_add_real(d, run, "median_restore_us", us.at(17));
        yyjson_mut_obj_add_real(d, run, "p95_restore_us", us.at(34));
        yyjson_mut_obj_add_real(d, run, "speedup_vs_first", fps / base);
        yyjson_mut_obj_add_val(d, run, "pool_stats", stats);
        if (auto rss = pool->peak_rss_bytes()) yyjson_mut_obj_add_uint(d, run, "peak_rss_bytes", *rss);
        else yyjson_mut_obj_add_null(d, run, "peak_rss_bytes");
        if (!args.has_flag("--json"))
            std::cout << "pool=" << workers << " " << fps << " frames/s, restore_med=" << us.at(17)
                      << " us, speedup=" << fps / base << "x\n";
    }
    if (!base) throw std::invalid_argument("--bench-workers requires at least one worker count");
    if (args.has_flag("--json")) std::cout << doc.dump(YYJSON_WRITE_PRETTY) << "\n";
    return 0;
}

int cmd_solve(const std::vector<std::string>& raw) {
    auto args = parse_args(
        raw,
        {"--benchmark", "--quick", "--json", "--quiet", "--on", "--no-race", "--no-shorten", "--no-sure", "--no-replay"},
        {{"-o", "--out"}, {"-w", "--workers"}, {"-q", "--quiet"}});
    const auto game = resolve_game(args);
    if (!game.has_value()) {
        throw std::runtime_error("solve requires --game or $BALLANCE");
    }
    if (args.positionals.size() + args.has_value("--level") != 1) throw std::invalid_argument("solve requires SOURCE or --level N");
    const auto level = resolve_level(args.has_value("--level") ? args.require_value("--level") : args.positionals.front(), game);

    btk::autoplay::SolverConfig cfg;
    cfg.nmo = resolve_nmo(args);
    cfg.game = *game;
    cfg.level_nmo = level.path;
    cfg.official_level = level.official_level;
    if (auto b = args.get("--ball"); b.has_value()) cfg.start_ball = *b;
    cfg.work = resolve_work_dir(args, "solve");
    cfg.workers = args.get_int("--workers", 1);
    std::optional<std::filesystem::path> physics;
    if (args.has_value("--trace-csv")) physics = std::filesystem::absolute(cfg.work / "verified-physics.csv");
    if ((physics || args.has_value("--route-out")) && args.has_flag("--no-replay"))
        throw std::invalid_argument("route and trace exports require replay");
    std::set<std::filesystem::path> outputs;
    for (auto key : {"--route-out", "--trace-csv", "--out"}) {
        if (auto path = args.get(key)) {
            auto p = std::filesystem::weakly_canonical(std::filesystem::absolute(*path));
            auto rel = p.lexically_relative(std::filesystem::weakly_canonical(*game));
            if ((!rel.empty() && *rel.begin() != "..") || p == std::filesystem::weakly_canonical(level.path) ||
                !outputs.insert(p).second) throw std::invalid_argument("output overlaps the game, source or another output");
        }
    }
    cfg.sector_beam = args.get_int("--sector-beam", 1);
    if (!args.has_flag("--quiet") && !args.has_flag("--json")) {
        cfg.log = [](const std::string& msg) { std::cerr << msg << "\n"; };
    }

    btk::autoplay::SolveOptions opts;
    opts.tries = args.get_int("--tries", 20000);
    opts.first = args.get_int("--sector", args.get_int("--first", 1));
    if (args.has_value("--last")) opts.last = args.get_int("--last", opts.first);
    opts.on = args.has_flag("--on");
    opts.race = !args.has_flag("--quick") && !args.has_flag("--no-race");
    opts.shorten = !args.has_flag("--quick") && !args.has_flag("--no-shorten");
    opts.sure = !args.has_flag("--quick") && !args.has_flag("--no-sure");
    opts.again_times = args.get_int("--again", 1);
    opts.seeds = args.get_int("--seeds", 1);
    if (args.has_value("--sector-beam")) opts.sector_beam = cfg.sector_beam;

    if (opts.first < 1 || opts.seeds < 1 || opts.tries < 1 || cfg.workers < 1 || cfg.workers > 32 ||
        cfg.sector_beam < 1 || (opts.last && *opts.last < opts.first)) throw std::invalid_argument("invalid solve bounds");
    if (!cfg.start_ball && std::filesystem::is_directory(level.path))
        cfg.start_ball = btk::runtime::project_sector_ball(level.path, opts.first);
    btk::autoplay::select_backend(cfg.nmo, args.get_or("--backend", "auto"), cfg.workers);
    if (cfg.nmo.fork_control && args.has_flag("--benchmark"))
        throw std::invalid_argument("--benchmark requires checkpoint pool support");
    if (args.has_flag("--benchmark")) return benchmark_solver(args, cfg, opts.first);
    if (args.has_value("--bench-workers")) throw std::invalid_argument("--bench-workers requires --benchmark");
    const bool bounded = args.has_value("--budget") || args.has_value("--step-frames") ||
                         args.has_value("--max-frames") || (!level.official_level && !args.has_value("--tries") &&
                         !args.has_value("--last") && !args.has_flag("--quick") && opts.seeds == 1 && cfg.sector_beam == 1);
    BoundedOptions limits{args.get_int("--budget", 240), args.get_int("--max-frames", 3600),
                          args.get_int("--step-frames", 20)};
    if (bounded && (opts.tries != 20000 || opts.seeds != 1 || cfg.sector_beam != 1))
        throw std::invalid_argument("choose a per-sector trial budget or a global node/frame budget");
    const auto t0 = std::chrono::steady_clock::now();
    btk::autoplay::Solver solver(cfg);
    auto sol = bounded ? solve_bounded(solver, cfg, opts, limits, level.path) : solver.solve(opts);
    const auto t1 = std::chrono::steady_clock::now();

    const bool completed = sol.finished || (opts.last && sol.missed.empty() && !sol.legs.empty() && sol.legs.back().sector == *opts.last);
    bool replay_ok = false;
    int replay_deaths = -1;
    int replay_frame = -1;
    double replay_ms = 0.0;
    if (!args.has_flag("--no-replay") && completed) {
        const auto r0 = std::chrono::steady_clock::now();
        auto rep = solver.replay(sol, opts.first, nullptr, physics);
        const auto r1 = std::chrono::steady_clock::now();
        replay_ms = std::chrono::duration<double, std::milli>(r1 - r0).count();
        replay_ok = sol.matches_replay(rep) && rep.deaths == 0;
        replay_deaths = rep.deaths;
        replay_frame = rep.frame;
    }
    const double solve_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    const auto all_cmds = sol.commands();

    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    auto lvl_str = sol.level_nmo.string();
    yyjson_mut_obj_add_strcpy(doc.get(), root, "level", lvl_str.c_str());
    yyjson_mut_obj_add_bool(doc.get(), root, "finished", sol.finished);
    if (bounded) {
        yyjson_mut_obj_add_int(doc.get(), root, "nodes_expanded", limits.used);
        yyjson_mut_obj_add_int(doc.get(), root, "node_budget", limits.nodes);
        yyjson_mut_obj_add_int(doc.get(), root, "max_frames", limits.frames);
        if (!limits.failed.empty()) yyjson_mut_obj_add_strcpy(doc.get(), root, "failed_subgoal_id", limits.failed.c_str());
    }
    yyjson_mut_obj_add_int(doc.get(), root, "frame", sol.frame);
    yyjson_mut_obj_add_uint(doc.get(), root, "legs", sol.legs.size());
    yyjson_mut_obj_add_uint(doc.get(), root, "missed", sol.missed.size());
    yyjson_mut_obj_add_real(doc.get(), root, "solve_ms", solve_ms);
    if (!args.has_flag("--no-replay") && completed) {
        yyjson_mut_obj_add_bool(doc.get(), root, "replay_ok", replay_ok);
        yyjson_mut_obj_add_int(doc.get(), root, "replay_frame", replay_frame);
        yyjson_mut_obj_add_int(doc.get(), root, "replay_deaths", replay_deaths);
        yyjson_mut_obj_add_real(doc.get(), root, "replay_ms", replay_ms);
    }
    yyjson_mut_val* cmds_arr = yyjson_mut_arr(doc.get());
    for (const auto& c : all_cmds) {
        yyjson_mut_arr_add_strcpy(doc.get(), cmds_arr, c.c_str());
    }
    yyjson_mut_obj_add_val(doc.get(), root, "commands", cmds_arr);

    const bool passed = completed && (args.has_flag("--no-replay") || replay_ok);
    yyjson_mut_obj_add_bool(doc.get(), root, "sector_completed", completed);
    yyjson_mut_obj_add_bool(doc.get(), root, "level_finished", sol.finished);
    yyjson_mut_obj_add_str(doc.get(), root, "status", passed ? "passed" : "failed");
    if (replay_ok && physics) {
        auto csv = args.require_value("--trace-csv");
        auto count = btk::verify::extract_ball_trace_csv(*physics, csv, btk::runtime::steer_from(opts.first));
        yyjson_mut_obj_add_uint(doc.get(), root, "trace_rows", count);
        yyjson_mut_obj_add_strcpy(doc.get(), root, "trace_csv", csv.c_str());
    }
    if (replay_ok && args.has_value("--route-out")) {
        auto path = args.require_value("--route-out");
        btk::core::JsonMutDoc route;
        auto* d = route.get();
        auto* obj = yyjson_mut_obj(d);
        yyjson_mut_doc_set_root(d, obj);
        yyjson_mut_obj_add_int(d, obj, "schema_version", 2);
        yyjson_mut_obj_add_bool(d, obj, "replay_verified", true);
        yyjson_mut_obj_add_str(d, obj, "strategy", bounded ? "bounded" : "sector_search");
        auto* input = yyjson_mut_obj_add_obj(d, obj, "run_input");
        yyjson_mut_obj_add_strcpy(d, input, "nmo_sha256", btk::core::sha256_file(sol.level_nmo).c_str());
        yyjson_mut_obj_add_int(d, input, "sector", opts.first);
        if (!sol.legs.empty()) yyjson_mut_obj_add_strcpy(d, input, "ball", sol.legs.front().ball.c_str());
        auto* objective = yyjson_mut_obj_add_obj(d, obj, "objective");
        yyjson_mut_obj_add_bool(d, objective, "require_finish", !opts.last);
        auto* replay = yyjson_mut_obj_add_obj(d, obj, "replay");
        yyjson_mut_obj_add_bool(d, replay, "replay_verified", true);
        yyjson_mut_obj_add_int(d, replay, "final_frame", replay_frame);
        yyjson_mut_obj_add_int(d, replay, "deaths", replay_deaths);
        yyjson_mut_obj_add_bool(d, replay, "finished", sol.finished);
        auto* opening = yyjson_mut_obj_add_arr(d, obj, "opening");
        for (const auto& c : sol.opening) yyjson_mut_arr_add_strcpy(d, opening, c.c_str());
        auto* commands = yyjson_mut_obj_add_arr(d, obj, "commands");
        for (std::size_t i = sol.opening.size(); i < all_cmds.size(); ++i)
            yyjson_mut_arr_add_strcpy(d, commands, all_cmds[i].c_str());
        write_text_file(path, route.dump(true) + "\n");
        yyjson_mut_obj_add_strcpy(doc.get(), root, "route_file", path.c_str());
    }
    const std::string json_out = doc.dump(true);
    if (auto out_path = args.get("--out"); out_path.has_value()) {
        write_text_file(*out_path, json_out + "\n");
    }

    if (args.has_flag("--json")) {
        std::cout << json_out << "\n";
    } else {
        std::cout << "solve: " << (sol.finished ? "FINISHED" : "INCOMPLETE")
                  << " frame=" << sol.frame
                  << " legs=" << sol.legs.size()
                  << " commands=" << all_cmds.size()
                  << " time=" << std::fixed << std::setprecision(2) << (solve_ms / 1000.0) << "s";
        if (!args.has_flag("--no-replay") && completed) {
            std::cout << " replay=" << (replay_ok ? "OK" : "DIFF")
                      << " (deaths=" << replay_deaths << ", " << replay_ms << "ms)";
        }
        std::cout << "\n";
    }
    return passed ? 0 : 1;
}

int cmd_refine(const std::vector<std::string>& raw) {
    auto args = parse_args(
        raw,
        {"--json", "--diagonal", "--no-diagonal", "--multiscale", "--quiet"},
        {{"-o", "--out"}, {"-w", "--workers"}});
    const auto game = resolve_game(args);
    if (!game.has_value()) {
        throw std::runtime_error("refine requires --game or $BALLANCE");
    }
    const auto by_id = args.has_value("--level");
    const auto by_file = args.has_value("--route");
    if (args.positionals.size() != static_cast<std::size_t>(!by_id + !by_file))
        throw std::invalid_argument("refine requires one level and one route");
    auto level = resolve_level(by_id ? args.require_value("--level") : args.positionals.front(), game);
    const std::filesystem::path cmds_path = by_file ? args.require_value("--route") : args.positionals.back();
    auto nmo = resolve_nmo(args);
    const auto work = resolve_work_dir(args, "refine");
    int workers = args.get_int("--workers", 1);
    const int passes = args.get_int("--passes", 1);
    if (passes < 1 || workers < 1 || workers > 32 || args.get_int("--beam", 2) < 1)
        throw std::invalid_argument("invalid refinement settings");
    btk::autoplay::select_backend(nmo, args.get_or("--backend", "auto"), workers);
    std::set<std::filesystem::path> protected_paths{std::filesystem::weakly_canonical(std::filesystem::absolute(cmds_path)),
        std::filesystem::weakly_canonical(std::filesystem::absolute(level.path))};
    for (auto key : {"--out", "--trace-csv", "--route-out"}) {
        if (auto file = args.get(key)) {
            auto p = std::filesystem::weakly_canonical(std::filesystem::absolute(*file));
            auto rel = p.lexically_relative(std::filesystem::weakly_canonical(*game));
            if ((!rel.empty() && *rel.begin() != "..") || !protected_paths.insert(p).second)
                throw std::invalid_argument("refinement outputs must not overlap inputs or the game");
        }
    }
    auto commands = load_commands_file(cmds_path);
    btk::core::JsonDoc saved;
    if (cmds_path.extension() == ".json") {
        saved = btk::core::JsonDoc::parse_file(cmds_path);
        if (by_file && !btk::core::json_bool(saved.root(), "replay_verified").value_or(false))
            throw std::invalid_argument("expected a verified route");
    }
    auto* input = yyjson_obj_get(saved.root(), "run_input");
    const int sector = args.get_int("--sector", static_cast<int>(btk::core::json_int(input, "sector").value_or(1)));
    std::string fallback = level.official_level ? btk::runtime::retail_start_ball(*level.official_level) : "Wood";
    if (std::filesystem::is_directory(level.path)) {
        fallback = btk::runtime::project_sector_ball(level.path, sector);
        auto packed = std::filesystem::absolute(work / "solver-input.nmo");
        btk::extract::pack_release(level.path, packed, nmo);
        level.path = packed;
    }
    const std::string ball = args.get_or("--ball", btk::core::json_str(input,"ball").value_or(fallback));
    const auto sha = btk::core::sha256_file(level.path);
    if (auto expected = btk::core::json_str(input,"nmo_sha256"); expected && *expected != sha)
        throw std::invalid_argument("route level digest does not match");
    const auto opening_sim = btk::autoplay::PoolSim::start(nmo,*game,level.path,work,sector,ball,1);
    const auto opening = opening_sim->opening();
    opening_sim->close();
    if (commands.size() >= opening.size() && std::equal(opening.begin(),opening.end(),commands.begin())) {
        commands.erase(commands.begin(), commands.begin() + static_cast<std::ptrdiff_t>(opening.size()));
        if (cmds_path.extension()==".ctl") {
            if (commands.empty() || commands.back()!="step 300 0") throw std::invalid_argument("bad route ending");
            commands.pop_back();
        }
    } else if (cmds_path.extension()==".ctl") throw std::invalid_argument("bad route opening");
    if (commands.empty()) throw std::invalid_argument("empty input route");
    btk::autoplay::RefinerConfig rcfg;
    rcfg.commands = std::move(commands);
    rcfg.work = work;
    rcfg.hold = args.get_int("--hold", btk::autoplay::kRefineHold);
    rcfg.beam = args.get_int("--beam", btk::autoplay::kRefineBeam);
    rcfg.diagonal = !args.has_flag("--no-diagonal");
    rcfg.multiscale = args.has_flag("--multiscale");
    if (!args.has_flag("--quiet") && !args.has_flag("--json")) {
        rcfg.log = [](const std::string& m) { std::cerr << m << "\n"; };
    }
    rcfg.start = [nmo, game = *game, lvl = level.path, work, sector, ball, workers](
                     const std::optional<std::filesystem::path>& trace) {
        return btk::autoplay::PoolSim::start(
            nmo, game, lvl, work, sector, ball, workers, std::nullopt, trace);
    };

    rcfg.record = [&](const auto& cmds, const auto& trace) {
        std::vector<btk::runtime::State> states;
        btk::autoplay::replay_route(nmo, *game, level.path, work, sector, ball, cmds, &states, trace);
        return states;
    };
    btk::autoplay::RefineResult res;
    int probes = 0;
    for (int i = 0; i < passes; ++i) {
        btk::autoplay::Refiner refiner(rcfg);
        res = refiner.run();
        probes += refiner.probes();
        if (!res.frame || res.commands == rcfg.commands) break;
        rcfg.commands = res.commands;
    }
    if (res.frame) {
        std::optional<std::filesystem::path> physics;
        if (args.has_value("--trace-csv")) physics = std::filesystem::absolute(work / "refined-physics.csv");
        auto replay = btk::autoplay::replay_route(nmo, *game, level.path, work, sector, ball, res.commands, nullptr, physics);
        if (!replay.finished || replay.deaths || replay.frame != *res.frame)
            throw std::runtime_error("refined route failed independent replay");
        if (physics) btk::verify::extract_ball_trace_csv(*physics, args.require_value("--trace-csv"),
                                                       btk::runtime::steer_from(sector));
    }
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_bool(doc.get(), root, "finished", res.frame.has_value());
    if (res.frame.has_value()) {
        yyjson_mut_obj_add_int(doc.get(), root, "frame", *res.frame);
    }
    yyjson_mut_obj_add_int(doc.get(), root, "probes", probes);
    yyjson_mut_val* arr = yyjson_mut_arr(doc.get());
    for (const auto& c : res.commands) {
        yyjson_mut_arr_add_strcpy(doc.get(), arr, c.c_str());
    }
    yyjson_mut_obj_add_val(doc.get(), root, "commands", arr);

    yyjson_mut_obj_add_str(doc.get(),root,"status",res.frame ? "passed":"failed");
    yyjson_mut_obj_add_bool(doc.get(),root,"replay_verified",res.frame.has_value());
    yyjson_mut_obj_add_int(doc.get(),root,"schema_version",2);
    auto* run = yyjson_mut_obj_add_obj(doc.get(),root,"run_input");
    yyjson_mut_obj_add_strcpy(doc.get(),run,"nmo_sha256",sha.c_str());
    yyjson_mut_obj_add_strcpy(doc.get(),run,"ball",ball.c_str());
    yyjson_mut_obj_add_int(doc.get(),run,"sector",sector);
    auto* intro = yyjson_mut_obj_add_arr(doc.get(), root, "opening");
    for (const auto& c : opening) yyjson_mut_arr_add_strcpy(doc.get(), intro, c.c_str());
    const std::string json_out = doc.dump(true);
    if (res.frame && args.has_value("--route-out")) write_text_file(args.require_value("--route-out"), json_out+"\n");
    if (auto out_path = args.get("--out"); out_path.has_value()) {
        write_text_file(*out_path, json_out + "\n");
    }
    if (args.has_flag("--json")) {
        std::cout << json_out << "\n";
    } else {
        std::cout << "refine: " << (res.frame.has_value() ? "FINISHED" : "NO_IMPROVEMENT")
                  << " frame=" << (res.frame.has_value() ? std::to_string(*res.frame) : "none")
                  << " commands=" << res.commands.size()
                  << " probes=" << probes << "\n";
    }
    return res.frame.has_value() ? 0 : 1;
}

int cmd_summary(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json"});
    const auto game = resolve_game(args);
    const auto level = resolve_level(args.require_positional(0, "level"), game);
    auto nmo = resolve_nmo(args);
    auto scene = btk::extract::load_scene(level.path, nmo, true);

    std::size_t visible = 0;
    std::size_t triangles = 0;
    std::map<std::string, int> group_counts;
    double min_x = std::numeric_limits<double>::infinity();
    double max_x = -std::numeric_limits<double>::infinity();
    double min_y = std::numeric_limits<double>::infinity();
    double max_y = -std::numeric_limits<double>::infinity();
    double min_z = std::numeric_limits<double>::infinity();
    double max_z = -std::numeric_limits<double>::infinity();

    for (const auto& obj : scene) {
        if (obj.visible) ++visible;
        triangles += obj.triangle_count();
        for (const auto& g : obj.groups) group_counts[g]++;
        const auto& p = obj.packed.positions;
        for (std::size_t i = 0; i + 2 < p.size(); i += 3) {
            min_x = std::min(min_x, static_cast<double>(p[i]));
            max_x = std::max(max_x, static_cast<double>(p[i]));
            min_y = std::min(min_y, static_cast<double>(p[i + 1]));
            max_y = std::max(max_y, static_cast<double>(p[i + 1]));
            min_z = std::min(min_z, static_cast<double>(p[i + 2]));
            max_z = std::max(max_z, static_cast<double>(p[i + 2]));
        }
    }

    if (args.has_flag("--json")) {
        btk::core::JsonMutDoc doc;
        yyjson_mut_val* root = yyjson_mut_obj(doc.get());
        yyjson_mut_doc_set_root(doc.get(), root);
        auto lp = level.path.string();
        yyjson_mut_obj_add_strcpy(doc.get(), root, "level", lp.c_str());
        yyjson_mut_obj_add_uint(doc.get(), root, "objects", scene.size());
        yyjson_mut_obj_add_uint(doc.get(), root, "visible_objects", visible);
        yyjson_mut_obj_add_uint(doc.get(), root, "triangles", triangles);
        yyjson_mut_val* grps = yyjson_mut_obj(doc.get());
        for (const auto& [k, v] : group_counts) {
            yyjson_mut_obj_add(grps, yyjson_mut_strcpy(doc.get(), k.c_str()), yyjson_mut_int(doc.get(), v));
        }
        yyjson_mut_obj_add_val(doc.get(), root, "groups", grps);
        if (std::isfinite(min_x)) {
            yyjson_mut_val* b = yyjson_mut_obj(doc.get());
            yyjson_mut_val* mn = yyjson_mut_arr(doc.get());
            yyjson_mut_arr_add_real(doc.get(), mn, min_x);
            yyjson_mut_arr_add_real(doc.get(), mn, min_y);
            yyjson_mut_arr_add_real(doc.get(), mn, min_z);
            yyjson_mut_val* mx = yyjson_mut_arr(doc.get());
            yyjson_mut_arr_add_real(doc.get(), mx, max_x);
            yyjson_mut_arr_add_real(doc.get(), mx, max_y);
            yyjson_mut_arr_add_real(doc.get(), mx, max_z);
            yyjson_mut_obj_add_val(doc.get(), b, "min", mn);
            yyjson_mut_obj_add_val(doc.get(), b, "max", mx);
            yyjson_mut_obj_add_val(doc.get(), root, "bounds", b);
        }
        std::cout << doc.dump(true) << "\n";
    } else {
        std::cout << level.path.filename().string()
                  << ": " << scene.size() << " objects (" << visible << " visible), "
                  << triangles << " triangles, " << group_counts.size() << " groups\n";
        if (std::isfinite(min_x)) {
            std::cout << "  bounds: [" << min_x << ", " << min_y << ", " << min_z << "] .. ["
                      << max_x << ", " << max_y << ", " << max_z << "]\n";
        }
    }
    return 0;
}

int cmd_info(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json"});
    const auto game = resolve_game(args);
    const auto level = resolve_level(args.require_positional(0, "level"), game);
    if (std::filesystem::is_directory(level.path)) {
        return cmd_summary(raw);
    }
    auto nmo = resolve_nmo(args);
    auto sum = btk::extract::summarize_level(level.path, nmo, game);
    if (args.has_flag("--json")) {
        std::cout << sum.to_json(true) << "\n";
    } else {
        for (const auto& line : sum.summary_lines(args.get("--ball"))) {
            std::cout << line << "\n";
        }
    }
    return 0;
}

int cmd_compare(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json", "--raw"});
    const auto game = resolve_game(args);
    const auto a = resolve_level(args.require_positional(0, "expected"), game);
    const auto b = resolve_level(args.require_positional(1, "actual"), game);
    const double tol = args.get_double("--tol", 1e-4);

    auto nmo = resolve_nmo(args);
    auto scene_a = btk::extract::load_scene(a.path, nmo, true);
    auto scene_b = btk::extract::load_scene(b.path, nmo, true);
    auto snap_a = btk::verify::snapshot_scene(scene_a, a.path.string());
    auto snap_b = btk::verify::snapshot_scene(scene_b, b.path.string());
    auto rep = btk::verify::compare_snapshots(snap_a, snap_b, tol);

    if (args.has_flag("--json")) {
        std::cout << rep.to_json(true) << "\n";
    } else if (rep.identical) {
        std::cout << "compare: MATCH (" << a.path.filename().string()
                  << " == " << b.path.filename().string() << ")\n";
    } else if (args.has_flag("--raw")) {
        std::cout << "compare: DIFF (only_in_a=" << rep.only_in_a.size()
                  << ", only_in_b=" << rep.only_in_b.size()
                  << ", modified=" << rep.modified.size() << ")\n";
        for (const auto& m : rep.modified) {
            std::cout << "  modified " << m.name
                      << " (pos_diff=" << m.position_diff
                      << ", geom=" << (m.geometry_changed ? "yes" : "no") << ")\n";
        }
    } else {
        auto changes = btk::verify::describe_changes(snap_a, snap_b, rep);
        for (const auto& line : btk::verify::format_change_lines(changes)) {
            std::cout << line << "\n";
        }
    }
    return rep.identical ? 0 : 1;
}

int cmd_shadow_check(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json","--disable-shadows"});
    const auto game = resolve_game(args);
    const auto level = resolve_level(args.require_positional(0, "level"), game);
    if (!args.has_value("--gap") && !args.has_value("--ball-height") && !std::filesystem::is_directory(level.path)) {
        if (!game) throw std::invalid_argument("shadow-check needs --game or BALLANCE");
        return shadow_check_render(args,level.path,*game);
    }
    if (args.has_value("--frame") || args.has_value("--upper-y") || args.has_value("--compare-old") ||
        args.has_value("--diff-out") || args.has_flag("--disable-shadows"))
        throw std::invalid_argument("shadow render verification requires a packed level without geometry options");
    const double gap = args.get_double("--gap", 2.5);
    const double ball_h = args.get_double("--ball-height", 4.0);

    auto nmo = resolve_nmo(args);
    auto scene = btk::extract::load_scene(level.path, nmo, true);
    auto rep = btk::verify::verify_shadow_geometry(scene, gap, ball_h);
    if (args.has_flag("--json")) {
        std::cout << rep.to_json(true) << "\n";
    } else {
        std::cout << "shadow-check: " << rep.status
                  << " (" << rep.shadow_objects << " shadow meshes, "
                  << rep.findings.size() << " findings)\n";
        for (const auto& f : rep.findings) {
            std::cout << "  [" << f.kind << "] " << f.object
                      << (f.other_object.empty() ? "" : (" vs " + f.other_object)) << "\n";
        }
    }
    return rep.status == "passed" ? 0 : 1;
}

int cmd_camera(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json", "--strict"});
    const auto game = resolve_game(args);
    const auto level = resolve_level(args.require_positional(0, "level"), game);

    auto nmo = resolve_nmo(args);
    auto scene = btk::extract::load_scene(level.path, nmo, true);

    if (auto trace_p = args.get("--trace"); trace_p.has_value()) {
        const double margin = args.get_double("--margin", 2.2);
        const double max_occ = args.get_double("--max-occluded", 0.05);
        std::vector<btk::verify::CameraSample> samples;
        auto places = btk::autoplay::parse_trace_places(*trace_p);
        for (const auto& [frame, pos] : places) {
            const btk::core::Vec3d cam{pos.x + 22.0, pos.y + 35.0, pos.z};
            samples.push_back(btk::verify::CameraSample{pos, cam, frame});
        }
        if (samples.empty()) {
            for (const auto& row : btk::verify::read_trace_csv(*trace_p))
                samples.push_back({row.pos, {row.pos.x + 22.0, row.pos.y + 35.0, row.pos.z}, row.frame});
        }
        if (samples.empty()) throw std::invalid_argument("empty camera trace");
        auto rep = btk::verify::analyze_camera_occlusion(scene, samples, margin, max_occ);
        if (args.has_flag("--json")) {
            std::cout << rep.to_json(true) << "\n";
        } else {
            std::cout << "camera: " << rep.status
                      << " (" << rep.occluded_samples << "/" << rep.total_samples
                      << " occluded, " << std::fixed << std::setprecision(1)
                      << (rep.occluded_fraction * 100.0) << "%)\n";
        }
        return rep.status == "passed" ? 0 : 1;
    }

    btk::verify::CameraOcclusion4WayOptions opts;
    opts.sample_step = args.get_double("--step", 2.5);
    opts.strict = args.has_flag("--strict");
    auto rep = btk::verify::analyze_camera_occlusion_4way(scene, {}, opts);
    auto hotspots = btk::verify::hotspot_points(rep, std::max(0, args.get_int("--pov-top", 3)));

    if (auto pov_dir = args.get("--pov-out"); pov_dir.has_value()) {
        std::filesystem::create_directories(*pov_dir);
        for (std::size_t i = 0; i < hotspots.size(); ++i) {
            const auto& h = hotspots[i];
            std::filesystem::path out_png =
                std::filesystem::path(*pov_dir) / ("hotspot_" + std::to_string(i + 1) + ".png");
            btk::view::render_camera_pov_sheet(scene, h.position, out_png, h.label, h.kind);
        }
    }

    if (args.has_flag("--json")) {
        std::cout << rep.to_json(true) << "\n";
    } else {
        std::cout << "camera: " << rep.status
                  << " (samples=" << rep.samples_tested
                  << ", occluded=" << rep.occluded_samples
                  << ", blind_spots=" << rep.blind_spots
                  << ", forced_switches=" << rep.forced_switches
                  << ", min_switches=" << rep.min_switches << ")\n";
        for (const auto& h : hotspots) {
            std::cout << "  [" << h.kind << "] (" << h.position.x << ", "
                      << h.position.y << ", " << h.position.z << ") "
                      << h.primary_occluder << "\n";
        }
    }
    return rep.status == "failed" ? 1 : 0;
}

int cmd_verify(const std::vector<std::string>& raw);

int cmd_check(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json", "--strict"});
    const auto game = resolve_game(args);
    const auto level = resolve_level(args.require_positional(0, "level"), game);
    if (std::filesystem::is_directory(level.path)) {
        return cmd_verify(raw);
    }
    auto nmo = resolve_nmo(args);
    auto rep = btk::extract::check_level(level.path, nmo);
    const int errs = rep.count("error");
    const int warns = rep.count("warning");
    const int infos = rep.count("info");
    if (args.has_flag("--json")) {
        std::cout << rep.to_json(level.path, true) << "\n";
    } else {
        std::cout << "check: " << level.path.filename().string()
                  << " (errors=" << errs << ", warnings=" << warns << ", info=" << infos << ")\n";
        for (const auto& item : rep.items) {
            std::cout << "  [" << item.severity << "] " << item.code << ": " << item.message << "\n";
        }
    }
    if (errs > 0 || (args.has_flag("--strict") && warns > 0)) return 1;
    return 0;
}

int cmd_verify(const std::vector<std::string>& raw) {
    auto tokens = raw;
    for (std::size_t i = 0; i < tokens.size(); ++i)
        if (tokens[i] == "--play" && (i+1 == tokens.size() || tokens[i+1].starts_with("-"))) tokens[i] = "--play=0";
    auto args = parse_args(tokens, {"--json", "--strict"}, {{"-o", "--out"}, {"-w", "--workers"}});
    const auto game = resolve_game(args);
    const auto level = resolve_level(args.require_positional(0, "level"), game);

    btk::verify::VerifyLevelOptions opts;
    opts.nmo = resolve_nmo(args);
    opts.game = game;
    opts.work_dir = resolve_work_dir(args, "verify");
    opts.run_play = args.has_value("--play");
    opts.strict = args.has_flag("--strict");
    opts.sector = args.get_int("--sector", 1);
    opts.play_frames = args.get_int("--play", 0);
    if (opts.sector < 1 || opts.play_frames < 0) throw std::invalid_argument("invalid play settings");
    opts.workers = args.get_int("--workers", 4);

    auto rep = btk::verify::verify_level(level.path, opts);
    if (auto out_path = args.get("--out"); out_path.has_value()) {
        write_text_file(*out_path, rep.to_json(true) + "\n");
    }
    if (args.has_flag("--json")) {
        std::cout << rep.to_json(true) << "\n";
    } else {
        std::cout << rep.to_text_summary();
    }
    return rep.status == "passed" ? 0 : 1;
}

int cmd_fuzz(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json"}, {{"-w", "--workers"}});
    const auto game = resolve_game(args);
    if (!game.has_value()) {
        throw std::runtime_error("fuzz requires --game or $BALLANCE");
    }
    auto level = resolve_level(args.require_positional(0, "level"), game);
    auto nmo = resolve_nmo(args);
    auto work = resolve_work_dir(args, "fuzz");

    btk::verify::FuzzOptions fopts;
    fopts.seed = 1;
    fopts.steps_per_trial = 6;
    fopts.workers = 1;
    fopts.hold_frames = 35;
    fopts.seed = args.get_u64("--seed", fopts.seed);
    fopts.trials = args.get_int("--episodes", args.get_int("--trials", fopts.trials));
    fopts.steps_per_trial = args.get_int("--steps", fopts.steps_per_trial);
    fopts.hold_frames = args.get_int("--step-frames", args.get_int("--hold", fopts.hold_frames));
    fopts.workers = args.get_int("--workers", fopts.workers);
    fopts.sector = args.get_int("--sector", fopts.sector);
    fopts.ball = args.get_or("--ball", fopts.ball);
    fopts.expected_checkpoints = args.get_int("--checkpoints", fopts.expected_checkpoints);

    if (fopts.trials < 1 || fopts.steps_per_trial < 1 || fopts.hold_frames < 1 ||
        fopts.workers < 1 || fopts.workers > 32 || fopts.sector < 1)
        throw std::invalid_argument("invalid fuzz settings");
    btk::autoplay::select_backend(nmo, args.get_or("--backend", "auto"), fopts.workers);
    if (std::filesystem::is_directory(level.path)) {
        if (!args.has_value("--ball")) fopts.ball = btk::runtime::project_sector_ball(level.path, fopts.sector);
        auto packed = std::filesystem::absolute(work / "fuzz-input.nmo");
        btk::extract::pack_release(level.path, packed, nmo);
        level.path = packed;
    }
    auto rep = btk::verify::fuzz_anti_cheese(nmo, *game, level.path, work, fopts);
    if (args.has_flag("--json")) {
        std::cout << rep.to_json(true) << "\n";
    } else {
        std::cout << "fuzz: " << rep.status
                  << " (trials=" << rep.trials_run
                  << ", cheese_witnesses=" << rep.cheese_witnesses.size() << ")\n";
    }
    return rep.status == "passed" ? 0 : 1;
}

int cmd_preview(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json", "--iso-4way", "--no-overview", "--camera-overlay", "--no-camera-overlay"}, {{"-o", "--out"}});
    const auto game = resolve_game(args);
    const auto level = resolve_level(args.require_positional(0, "level"), game);
    const std::filesystem::path out_dir = args.require_value("--out");

    btk::view::PreviewBundleOptions popts;
    popts.width = args.get_int("--width", args.get_int("--max-width", 1280));
    if (args.has_value("--scale")) {
        popts.scale = args.get_double("--scale", 1);
        if (*popts.scale <= 0) throw std::invalid_argument("--scale must be positive");
    }
    popts.height = args.get_int("--height", 720);
    popts.yaw = args.get_double("--yaw", 35.0);
    popts.pitch = args.get_double("--pitch", 38.0);
    popts.include_overview = !args.has_flag("--no-overview");
    popts.include_iso_4way = args.has_flag("--iso-4way");
    if (auto tr = args.get("--trace"); tr.has_value()) {
        popts.trace_csv = std::filesystem::path(*tr);
    }

    auto nmo = resolve_nmo(args);
    auto scene = btk::extract::load_scene(level.path, nmo, true);
    const int limit = args.get_int("--pov-top", 0);
    bool overlay = true;
    for (const auto& token : raw) {
        if (token == "--no-camera-overlay") overlay = false;
        if (token == "--camera-overlay") overlay = true;
    }
    std::optional<btk::verify::CameraOcclusion4WayReport> camera;
    if (overlay || limit > 0) {
        camera = btk::verify::analyze_camera_occlusion_4way(scene, {}, {});
        if (overlay) {
            popts.partial_occlusion_points = camera->partial_occlusion_positions;
            popts.blind_spot_points = camera->blind_spot_positions;
        }
    }
    auto manifest = btk::view::render_review_bundle(scene, out_dir, popts);
    if (limit > 0) {
        int index = 0;
        for (const auto& h : btk::verify::hotspot_points(*camera, limit)) {
            std::ostringstream name;
            name << "pov_" << std::setfill('0') << std::setw(2) << ++index;
            manifest.files[name.str()] = btk::view::render_camera_pov_sheet(
                scene, h.position, out_dir / (name.str() + "_" + h.kind + ".png"), h.label, h.kind);
        }
    }
    std::vector<int> frames;
    if (auto value = args.get("--headless-frames")) {
        if (!game) throw std::invalid_argument("--headless-frames requires --game or $BALLANCE");
        std::istringstream list(*value);
        std::string token;
        while (std::getline(list, token, ',')) {
            std::istringstream input(token);
            int f;
            char extra;
            if (!(input >> f) || f < 1 || (input >> extra)) throw std::invalid_argument("invalid frame: " + token);
            frames.push_back(f);
        }
        if (frames.empty()) throw std::invalid_argument("missing frames");
        auto packed = level.path;
        if (std::filesystem::is_directory(packed)) {
            packed = out_dir / "preview.nmo";
            if (std::filesystem::exists(packed)) throw std::runtime_error("preview.nmo already exists");
            pack_project_dir(nmo, level.path, packed);
        }
        try {
            for (int frame : frames) {
                const auto key = "headless_f" + std::to_string(frame);
                manifest.files[key] = btk::verify::render_headless_shot(
                    packed, nmo, *game, out_dir / (key + ".png"), frame);
            }
        } catch (...) {
            if (packed != level.path) std::filesystem::remove(packed);
            throw;
        }
        if (packed != level.path) std::filesystem::remove(packed);
    }
    auto initial = btk::core::JsonDoc::parse(manifest.to_json());
    btk::core::JsonMutDoc result;
    auto d = result.get();
    auto root = yyjson_val_mut_copy(d, initial.root());
    yyjson_mut_doc_set_root(d, root);
    yyjson_mut_obj_add_strcpy(d, root, "manifest", manifest.manifest_path.string().c_str());
    if (camera) {
        auto report = btk::core::JsonDoc::parse(camera->to_json());
        yyjson_mut_obj_add_val(d, root, "camera_occlusion", yyjson_val_mut_copy(d, report.root()));
    }
    if (!frames.empty()) {
        auto shots = yyjson_mut_obj_add_arr(d, root, "headless_shots");
        for (int frame : frames) {
            auto shot = yyjson_mut_arr_add_obj(d, shots);
            yyjson_mut_obj_add_int(d, shot, "frame", frame);
            const auto& png = manifest.files.at("headless_f" + std::to_string(frame));
            yyjson_mut_obj_add_strcpy(d, shot, "path", png.string().c_str());
            yyjson_mut_obj_add_strcpy(d, shot, "sha256", btk::core::sha256_file(png).c_str());
        }
    }
    auto text = result.dump(YYJSON_WRITE_PRETTY);
    btk::core::write_text_atomic(manifest.manifest_path, text + "\n");
    if (args.has_flag("--json")) std::cout << text << "\n";
    else std::cout << "rendered " << manifest.files.size() << " preview(s) -> " << out_dir.string() << "\n";
    return 0;
}

int cmd_export_scene(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json", "--no-layers"}, {{"-o", "--out"}});
    const auto game = resolve_game(args);
    const auto level = resolve_level(args.require_positional(0, "level"), game);
    const std::filesystem::path out_glb = args.require_value("--out");

    btk::view::DiagnosticExportOptions dopts;
    if (args.has_flag("--no-layers")) {
        dopts.layers.clear();
    } else if (auto lstr = args.get("--layers"); lstr.has_value()) {
        dopts.layers.clear();
        for (const auto& tok : split_csv_tokens(*lstr)) dopts.layers.insert(tok);
    }
    if (auto tr = args.get("--trace"); tr.has_value()) {
        dopts.trace_csv = std::filesystem::path(*tr);
    }

    auto nmo = resolve_nmo(args);
    auto scene = btk::extract::load_scene(level.path, nmo, true);
    auto rep = btk::view::export_diagnostic_glb(scene, out_glb, dopts);
    const auto sz = std::filesystem::file_size(rep.glb_path);

    if (args.has_flag("--json")) {
        btk::core::JsonMutDoc doc;
        yyjson_mut_val* root = yyjson_mut_obj(doc.get());
        yyjson_mut_doc_set_root(doc.get(), root);
        auto gs = rep.glb_path.string();
        yyjson_mut_obj_add_strcpy(doc.get(), root, "output", gs.c_str());
        yyjson_mut_obj_add_uint(doc.get(), root, "size_bytes", sz);
        yyjson_mut_obj_add_uint(doc.get(), root, "nodes", rep.node_count);
        yyjson_mut_obj_add_uint(doc.get(), root, "triangles", rep.triangle_count);
        yyjson_mut_obj_add_bool(doc.get(), root, "trace_included", dopts.trace_csv.has_value());
        yyjson_mut_val* arr = yyjson_mut_arr(doc.get());
        for (const auto& l : rep.emitted_layers) {
            yyjson_mut_arr_add_strcpy(doc.get(), arr, l.c_str());
        }
        yyjson_mut_obj_add_val(doc.get(), root, "layers", arr);
        std::cout << doc.dump(true) << "\n";
    } else {
        std::cout << "exported " << rep.glb_path.string() << " (" << sz << " B, "
                  << rep.node_count << " nodes, " << rep.triangle_count << " tris, trace="
                  << (dopts.trace_csv.has_value() ? "true" : "false") << ")\n";
    }
    return 0;
}

} // namespace

void register_play_verify_commands(std::vector<CommandSpec>& out) {
    out.push_back(CommandSpec{
        "solve",
        "Auto-solve a Ballance level with checkpoint-pooled parallel search and independent replay",
        "ballance solve <level|--level N> [--benchmark --bench-workers 1,4 --step-frames 20] [--quick] [--route-out route.json] [--trace-csv trace.csv] [--backend pool] [--game DIR] [--nmo PATH] [-w 4] [--tries 20000] [--sector 1] [--last N] [--ball Wood] [--no-race] [--no-shorten] [--no-sure] [--no-replay] [-o sol.json] [--json] [--budget] [--max-frames]",
        {"--budget", "--max-frames", "--benchmark", "--bench-workers", "--step-frames", "--route-out", "--trace-csv", "--level", "--quick", "--backend", "--game", "--nmo", "-w", "--workers", "--tries", "--sector", "--first", "--last", "--ball", "--on", "--no-race", "--no-shorten", "--no-sure", "--no-replay", "--again", "--seeds", "--sector-beam", "--work", "-o", "--out", "--json", "--quiet"},
        cmd_solve,
    });
    out.push_back(CommandSpec{
        "refine",
        "Refine a solution into pure arrow-key step sequences via beam search",
        "ballance refine <SOURCE|--level N> --route FILE [--passes N] [--route-out FILE] [--trace-csv FILE] [--game DIR] [--nmo PATH] [-w 4] [--beam 2] [--hold 8] [--multiscale] [--no-diagonal] [-o refined.json] [--json]",
        {"--level", "--route", "--route-out", "--trace-csv", "--passes", "--backend", "--diagonal", "--game", "--nmo", "-w", "--workers", "--beam", "--hold", "--sector", "--ball", "--multiscale", "--no-diagonal", "--work", "-o", "--out", "--json", "--quiet"},
        cmd_refine,
    });
    out.push_back(CommandSpec{
        "summary",
        "Inspect a level's object counts, triangle count, groups, and bounding box",
        "ballance summary <level|1..13> [--game DIR] [--nmo PATH] [--json]",
        {"--game", "--nmo", "--json"},
        cmd_summary,
    });
    out.push_back(CommandSpec{
        "info",
        "Summarize level sectors, markers, elements, physics, textures, and structural issues",
        "ballance info <level|1..13> [--ball Wood] [--game DIR] [--nmo PATH] [--json]",
        {"--ball", "--game", "--nmo", "--json"},
        cmd_info,
    });
    out.push_back(CommandSpec{
        "compare",
        "Compare two levels with human-friendly rename/move/reshape summaries or raw geometry diffs",
        "ballance compare <expected> <actual> [--raw] [--game DIR] [--nmo PATH] [--tol 1e-4] [--json]",
        {"--raw", "--game", "--nmo", "--tol", "--json"},
        cmd_compare,
    });
    out.push_back(CommandSpec{
        "shadow-check",
        "Compare headless shadow rendering with a shadow-off control, or audit geometry with --gap",
        "ballance shadow-check <level|1..13> [--game DIR] [--nmo PATH] [--gap 2.5] [--ball-height 4.0] [--json] [--compare-old] [--upper-y] [--frame] [--disable-shadows] [--diff-out]",
        {"--compare-old", "--upper-y", "--frame", "--disable-shadows", "--diff-out", "--game", "--nmo", "--gap", "--ball-height", "--json"},
        cmd_shadow_check,
    });
    out.push_back(CommandSpec{
        "camera",
        "Run 4-way overhead camera occlusion analysis or trace sightline checks with optional POV sheets",
        "ballance camera <level|1..13> [--trace trace.csv] [--step 2.5] [--strict] [--pov-out DIR] [--margin 2.2] [--max-occluded 0.05] [--game DIR] [--nmo PATH] [--json]",
        {"--pov-top", "--trace", "--step", "--strict", "--pov-out", "--margin", "--max-occluded", "--game", "--nmo", "--json"},
        cmd_camera,
    });
    out.push_back(CommandSpec{
        "verify",
        "Run verification gates (scene load, geometry, shadow audit, 4-way camera, optional live solve + replay)",
        "ballance verify <level|1..13> [--play FRAMES] [--sector N] [--strict] [-w 4] [--game DIR] [--nmo PATH] [-o report.json] [--json]",
        {"--play", "--strict", "--sector", "-w", "--workers", "--game", "--nmo", "--work", "-o", "--out", "--json"},
        cmd_verify,
    });
    out.push_back(CommandSpec{
        "check",
        "Run all 13 level integrity checks against a .nmo file",
        "ballance check <level|1..13> [--strict] [--game DIR] [--nmo PATH] [--json]",
        {"--strict", "--game", "--nmo", "--json"},
        cmd_check,
    });
    out.push_back(CommandSpec{
        "fuzz",
        "Run deterministic SplitMix64 anti-cheese fuzzer over SimPool",
        "ballance fuzz <level|1..13> [--seed 1] [--episodes 24] [--steps 6] [--step-frames 35] [-w 1] [--game DIR] [--nmo PATH] [--json]",
        {"--episodes", "--step-frames", "--backend", "--seed", "--trials", "--steps", "--hold", "-w", "--workers", "--sector", "--ball", "--checkpoints", "--game", "--nmo", "--work", "--json"},
        cmd_fuzz,
    });
    out.push_back(CommandSpec{
        "preview",
        "Render review previews (panorama, overview, optional 4-way isometric) and preview_manifest.json",
        "ballance preview <level|1..13> -o <out_dir> [--scale S] [--max-width W] [--camera-overlay|--no-camera-overlay] [--pov-top K] [--headless-frames LIST] [--width 1280] [--height 720] [--yaw 35] [--pitch 38] [--iso-4way] [--no-overview] [--trace trace.csv] [--game DIR] [--nmo PATH] [--json]",
        {"-o", "--out", "--scale", "--max-width", "--camera-overlay", "--no-camera-overlay", "--pov-top", "--headless-frames", "--width", "--height", "--yaw", "--pitch", "--iso-4way", "--no-overview", "--trace", "--game", "--nmo", "--json"},
        cmd_preview,
    });
    out.push_back(CommandSpec{
        "export-scene",
        "Export a level and optional diagnostic overlays to binary glTF 2.0 (.glb)",
        "ballance export-scene <level|1..13> -o <out.glb> [--layers death_zones,markers,shadow_chunks] [--no-layers] [--trace trace.csv] [--game DIR] [--nmo PATH] [--json]",
        {"-o", "--out", "--layers", "--no-layers", "--trace", "--game", "--nmo", "--json"},
        cmd_export_scene,
    });
}

} // namespace btk::cli
