#include "btk/extract/release.hpp"
#include "btk/core/project.hpp"
#include "btk/verify/traces.hpp"
#include "bounded.hpp"
#include "native_solve.hpp"
#include "btk/verify/constraints.hpp"
#include "btk/verify/movie.hpp"
#include "cli_common.hpp"

#include "btk/autoplay/level_analysis.hpp"
#include "btk/autoplay/pool.hpp"
#include "btk/autoplay/refine.hpp"
#include "btk/autoplay/regions.hpp"
#include "btk/autoplay/solve.hpp"
#include "btk/core/json_util.hpp"
#include "btk/extract/check.hpp"
#include "btk/extract/scene.hpp"
#include "btk/extract/summary.hpp"
#include "btk/verify/camera_occlusion.hpp"
#include "btk/verify/compare.hpp"
#include "btk/verify/geometry.hpp"
#include "btk/verify/report.hpp"
#include "btk/verify/shadow_render.hpp"
#include "btk/verify/suites.hpp"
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

std::map<std::string, btk::view::CameraPovDirDetail> pov_details_for(
    const btk::verify::CameraHotspot& h) {
    std::map<std::string, btk::view::CameraPovDirDetail> details;
    for (const auto& dir : h.blocked) {
        btk::view::CameraPovDirDetail d;
        d.occluded_fraction = h.occluded_fraction > 0.0 ? h.occluded_fraction : 1.0;
        d.primary_occluder = h.primary_occluder;
        d.blocked = true;
        details[dir] = std::move(d);
    }
    return details;
}

} // namespace

int cmd_solve(const std::vector<std::string>& raw) {
    auto args = parse_args(
        raw,
        {"--native-rerecord", "--benchmark", "--quick", "--json", "--quiet", "--on", "--no-race", "--no-shorten", "--no-sure", "--no-replay"},
        {{"-o", "--out"}, {"-w", "--workers"}, {"-q", "--quiet"}});
    const auto game = std::optional<std::filesystem::path>(require_game(args, "tas solve"));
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
    auto hunt = args.get("--hunt-skips");
    const bool audit_requested = args.has_value("--audit") || args.has_value("--forbid") || hunt;
    if (audit_requested && (args.has_flag("--benchmark") || args.has_flag("--no-replay") ||
                            args.get_int("--sector",1) != 1 || args.has_value("--last") || args.has_value("--ball")))
        throw std::invalid_argument("route audit needs a full independent replay from the original start");
    if (hunt && (!args.has_value("--constraints") || std::filesystem::exists(*hunt)))
        throw std::invalid_argument("--hunt-skips requires --constraints and a new output directory");
    if (audit_requested) physics = std::filesystem::absolute(cfg.work / "verified-physics.csv");
    auto movie = args.get("--movie-out");
    auto native = args.get("--native-capture");
    if (movie && (args.has_flag("--no-replay") || args.has_flag("--benchmark") ||
                  args.get_int("--sector",1)!=1 || args.has_value("--ball")))
        throw std::invalid_argument("TAS export needs independent replay from the original start");
    int launches = args.get_int("--native-runs", 1);
    if ((!native && args.has_value("--native-runs")) || launches < 1 || launches > 10)
        throw std::invalid_argument("--native-runs needs --native-capture and a count from 1 to 10");
    if (!native && args.has_flag("--native-rerecord")) throw std::invalid_argument("rerecord needs --native-capture");
    if (native && args.has_flag("--native-rerecord")) physics = std::filesystem::absolute(cfg.work / "verified-physics.csv");
    if (native && std::filesystem::exists(*native))
        throw std::invalid_argument("native evidence directory must be new");
    if (native.has_value() != args.has_value("--ballanced") ||
        (native && (!movie || args.has_value("--last"))))
        throw std::invalid_argument("use --native-capture with --movie-out, --ballanced and a full solve");
    for (auto key : {"--route-out", "--trace-csv", "--out", "--movie-out", "--native-capture", "--hunt-skips"}) {
        if (auto path = args.get(key)) {
            auto p = std::filesystem::weakly_canonical(std::filesystem::absolute(*path));
            auto rel = p.lexically_relative(std::filesystem::weakly_canonical(*game));
            if ((!rel.empty() && *rel.begin() != "..") || p == std::filesystem::weakly_canonical(level.path) ||
                (args.has_value("--constraints") && p == std::filesystem::weakly_canonical(args.require_value("--constraints"))) ||
                (args.has_value("--audit") && p == std::filesystem::weakly_canonical(args.require_value("--audit"))) ||
                (args.has_value("--forbid") && p == std::filesystem::weakly_canonical(args.require_value("--forbid"))) ||
                !outputs.insert(p).second) throw std::invalid_argument("output overlaps the game, source or another output");
        }
    }
    cfg.sector_beam = args.get_int("--sector-beam", 1);
    if (!args.has_flag("--quiet") && !args.has_flag("--json")) {
        cfg.log = [](const std::string& msg) { std::cerr << msg << "\n"; };
    }

    btk::autoplay::SolveOptions opts;
    opts.tries = args.get_int("--tries", 20000);
    opts.first = args.get_int("--sector", 1);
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
    if (args.has_flag("--benchmark") && args.has_value("--constraints"))
        throw std::invalid_argument("benchmark does not run constraints");
    if (args.has_flag("--benchmark")) return benchmark_solver(args, cfg, opts.first);
    if (args.has_value("--bench-workers")) throw std::invalid_argument("--bench-workers requires --benchmark");
    const auto constraints = args.get("--constraints");
    if (constraints && (args.has_flag("--no-replay") || cfg.nmo.fork_control))
        throw std::invalid_argument("constraints require pool and independent replay");
    const bool bounded = constraints || args.has_value("--budget") || args.has_value("--step-frames") ||
                         args.has_value("--max-frames") || (!audit_requested && !level.official_level && !args.has_value("--tries") &&
                         !args.has_value("--last") && !args.has_flag("--quick") && opts.seeds == 1 && cfg.sector_beam == 1);
    BoundedOptions limits{args.get_int("--budget", constraints ? 2400 : 240), args.get_int("--max-frames", 3600),
                          args.get_int("--step-frames", 20)};
    if (bounded && (opts.tries != 20000 || opts.seeds != 1 || cfg.sector_beam != 1))
        throw std::invalid_argument("choose a per-sector trial budget or a global node/frame budget");
    const auto t0 = std::chrono::steady_clock::now();
    btk::autoplay::Solver solver(cfg);
    if (constraints)
        limits.goals = verify::read_constraints(*constraints, core::sha256_file(solver.level_path()), solver.scene());
    auto requested = limits.goals;
    verify::RouteAudit audit;
    if (auto file = args.get("--audit"))
        audit.required = verify::read_constraints(*file, core::sha256_file(solver.level_path()), solver.scene());
    else if (hunt) audit.required = requested;
    if (auto file = args.get("--forbid")) {
        audit.forbidden = verify::read_constraints(*file, core::sha256_file(solver.level_path()), solver.scene());
        for (const auto& g : audit.forbidden)
            if (!g.label.empty()) throw std::invalid_argument("--forbid accepts individual targets only");
    }
    std::vector<int> checkpoint_ticks;
    auto sol = bounded ? solve_bounded(solver, cfg, opts, limits, level.path) : solver.solve(opts);
    const auto t1 = std::chrono::steady_clock::now();

    const bool completed = sol.finished || (opts.last && sol.missed.empty() && !sol.legs.empty() && sol.legs.back().sector == *opts.last);
    std::string movie_json;
    int opening = 0, checkpoint_count = 0;
    bool replay_ok = false;
    int replay_deaths = -1;
    int replay_frame = -1;
    double replay_ms = 0.0;
    if (!args.has_flag("--no-replay") && completed) {
        const auto r0 = std::chrono::steady_clock::now();
        std::vector<runtime::State> states;
        runtime::State rep;
        if (movie) {
            movie_json = verify::replay_movie(cfg, sol, solver.start_ball(), physics, states);
            rep = states.back();
            opening = states.front().frame;
            checkpoint_count = rep.checkpoints;
        } else {
            rep = solver.replay(sol, opts.first, constraints || audit_requested ? &states : nullptr, physics);
        }
        if (audit_requested) {
            opening = states.front().frame;
            for (const auto& state : states) {
                if (state.checkpoints == int(checkpoint_ticks.size())+1) checkpoint_ticks.push_back(state.frame);
                if (state.checkpoints != int(checkpoint_ticks.size()))
                    throw std::runtime_error("missing replay checkpoint boundary");
            }
        }
        const auto r1 = std::chrono::steady_clock::now();
        replay_ms = std::chrono::duration<double, std::milli>(r1 - r0).count();
        replay_ok = sol.matches_replay(rep) && rep.deaths == 0;
        if (constraints) {
            std::vector<size_t> ends;
            size_t count = 0;
            for (const auto& leg : sol.legs) ends.push_back(count += leg.commands.size());
            if (!verify::check_legs(limits.goals, ends, states, limits.witnesses)) replay_ok = false;
        }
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
    yyjson_mut_obj_add_str(doc.get(), root, "solver_runtime", "libnmo");
    yyjson_mut_obj_add_str(doc.get(), root, "original_client_alignment", "unverified");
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

    bool passed = completed && (args.has_flag("--no-replay") || replay_ok);
    if (movie && replay_ok) {
        write_text_file(*movie, movie_json);
        yyjson_mut_obj_add_strcpy(doc.get(), root, "movie", movie->c_str());
        yyjson_mut_obj_add_bool(doc.get(), root, "arrows_verified", true);
    }
    bool review = false;
    if (replay_ok && audit_requested) {
        auto report = yyjson_mut_obj_add_obj(doc.get(), root, "ivp_audit");
        review = verify::audit_visits(audit,*physics,opening,replay_frame,checkpoint_ticks,doc.get(),report) != "matched";
    }
    if (native && replay_ok) {
        passed = native_solve(args, cfg, sol, requested, opening, checkpoint_count, doc.get(), root, audit, review);
        yyjson_mut_obj_add_bool(doc.get(), root, "native_verified", passed);
    }
    if (hunt) {
        const auto input = args.get_or("--audit", *constraints);
        auto result = hunt_skips(args, cfg, sol.level_nmo, input, args.get("--forbid"), *hunt, doc.get(), root);
        yyjson_mut_obj_add_strcpy(doc.get(), root, "free_route_status", result.c_str());
        review = review || result != "matched";
    }
    yyjson_mut_obj_add_bool(doc.get(), root, "sector_completed", completed);
    yyjson_mut_obj_add_bool(doc.get(), root, "level_finished", sol.finished);
    yyjson_mut_obj_add_str(doc.get(), root, "status", !passed ? "failed" : review ? "review" : "passed");
    if (replay_ok && args.has_value("--trace-csv")) {
        auto csv = args.require_value("--trace-csv");
        auto count = btk::verify::extract_ball_trace_csv(*physics, csv, btk::runtime::steer_from(opts.first));
        yyjson_mut_obj_add_uint(doc.get(), root, "trace_rows", count);
        yyjson_mut_obj_add_strcpy(doc.get(), root, "trace_csv", csv.c_str());
    }
    auto witnesses = [&](auto* d, auto* obj) {
        auto* array = yyjson_mut_obj_add_arr(d, obj, "constraint_witnesses");
        for (size_t i = 0; i < limits.witnesses.size(); ++i) {
            auto* row = yyjson_mut_arr_add_obj(d, array);
            const auto& g = limits.goals[i];
            yyjson_mut_obj_add_strcpy(d, row, "id", g.subgoal_id.c_str());
            if (!g.label.empty()) yyjson_mut_obj_add_strcpy(d, row, "branch", g.label.c_str());
            yyjson_mut_obj_add_int(d, row, "frame", limits.witnesses[i]);
        }
    };
    if (constraints) witnesses(doc.get(), root);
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
        if (constraints) witnesses(d, objective);
        auto* replay = yyjson_mut_obj_add_obj(d, obj, "replay");
        // A native rerecording has its own tape. Its verdict cannot certify
        // the original solver commands against a different engine.
        yyjson_mut_obj_add_str(d, replay, "runtime", "libnmo");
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
        std::cout << "libnmo solve: " << (sol.finished ? "FINISHED" : completed ? "SECTOR COMPLETE" : "INCOMPLETE")
                  << " frame=" << sol.frame
                  << " legs=" << sol.legs.size()
                  << " commands=" << all_cmds.size()
                  << " time=" << std::fixed << std::setprecision(2) << (solve_ms / 1000.0) << "s";
        if (!args.has_flag("--no-replay") && completed) {
            std::cout << " replay=" << (replay_ok ? "OK" : "DIFF")
                      << " (deaths=" << replay_deaths << ", " << replay_ms << "ms)";
        }
        if (audit_requested) std::cout << " audit=" << (review ? "REVIEW" : replay_ok ? "MATCHED" : "UNVERIFIED");
        if (native) std::cout << " Ballanced+BML+=" << (passed ? "PASS" : "UNVERIFIED");
        std::cout << "\n";
    }
    return !passed ? 1 : review ? 3 : 0;
}

int cmd_refine(const std::vector<std::string>& raw) {
    auto args = parse_args(
        raw,
        {"--json", "--diagonal", "--no-diagonal", "--multiscale", "--quiet"},
        {{"-o", "--out"}, {"-w", "--workers"}, {"-q", "--quiet"}});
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
    if (btk::runtime::strip_route_opening(commands, opening)) {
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

int cmd_info(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json", "--geometry", "--regions", "--full"});
    const auto game = resolve_game(args);
    const auto level = resolve_level(args.require_positional(0, "level"), game);
    auto nmo = resolve_nmo(args);
    const bool is_dir = std::filesystem::is_directory(level.path);
    const bool want_geom = args.has_flag("--geometry") || args.has_flag("--full") || is_dir;
    const bool want_regions = args.has_flag("--regions") || args.has_flag("--full");

    if (!want_geom && !want_regions) {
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

    std::optional<btk::extract::LevelSummary> sum;
    if (!is_dir) sum = btk::extract::summarize_level(level.path, nmo, game);

    std::vector<btk::extract::SceneObject> scene;
    std::size_t visible = 0;
    std::size_t triangles = 0;
    std::map<std::string, int> group_counts;
    double min_x = std::numeric_limits<double>::infinity();
    double max_x = -std::numeric_limits<double>::infinity();
    double min_y = std::numeric_limits<double>::infinity();
    double max_y = -std::numeric_limits<double>::infinity();
    double min_z = std::numeric_limits<double>::infinity();
    double max_z = -std::numeric_limits<double>::infinity();
    std::optional<btk::verify::GeometryReport> geom;

    if (want_geom) {
        scene = btk::extract::load_scene(level.path, nmo, true);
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
        geom = btk::verify::check_geometry(scene, false);
    }

    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    auto lp = level.path.string();
    yyjson_mut_obj_add_strcpy(doc.get(), root, "level", lp.c_str());

    if (sum.has_value()) {
        auto sdoc = btk::core::JsonDoc::parse(sum->to_json(false));
        yyjson_mut_obj_add_val(doc.get(), root, "summary", yyjson_val_mut_copy(doc.get(), sdoc.root()));
    }
    if (want_geom) {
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
        auto gdoc = btk::core::JsonDoc::parse(geom->to_json(false));
        yyjson_mut_obj_add_val(doc.get(), root, "geometry", yyjson_val_mut_copy(doc.get(), gdoc.root()));
    }

    int region_total = 0;
    int sector_plans = 0;
    if (want_regions && game.has_value() && std::filesystem::is_regular_file(level.path)) {
        const auto work = std::filesystem::temp_directory_path() / "btk_info_regions_cache";
        btk::autoplay::LevelAnalysis analysis(nmo, *game, level.path, work);
        const auto& ways = *analysis.static_ways();
        const auto regions = btk::autoplay::compute_rolling_regions(ways);
        const auto plan = btk::autoplay::plan_level_balls(
            ways, analysis.ground().marks, analysis.goals());
        yyjson_mut_val* robj = yyjson_mut_obj_add_obj(doc.get(), root, "regions");
        static constexpr const char* kBallNames[3] = {"Paper", "Stone", "Wood"};
        for (int b = 0; b < 3; ++b) {
            region_total += static_cast<int>(regions.regions[static_cast<std::size_t>(b)].size());
            yyjson_mut_obj_add_uint(doc.get(), robj, kBallNames[b],
                                    regions.regions[static_cast<std::size_t>(b)].size());
        }
        yyjson_mut_val* pobj = yyjson_mut_obj_add_obj(doc.get(), root, "ball_plan");
        for (const auto& [sec, trans] : plan.transitions) {
            ++sector_plans;
            std::string sk = "sector_" + std::to_string(sec);
            yyjson_mut_obj_add(pobj, yyjson_mut_strcpy(doc.get(), sk.c_str()),
                               yyjson_mut_uint(doc.get(), trans.size()));
        }
    }

    if (args.has_flag("--json")) {
        std::cout << doc.dump(true) << "\n";
    } else {
        if (sum.has_value()) {
            for (const auto& line : sum->summary_lines(args.get("--ball"))) {
                std::cout << line << "\n";
            }
        }
        if (want_geom) {
            std::cout << "Mesh: " << scene.size() << " objects (" << visible << " visible), "
                      << triangles << " triangles, " << group_counts.size() << " groups\n";
            if (std::isfinite(min_x)) {
                std::cout << "Bounds: [" << min_x << ", " << min_y << ", " << min_z << "] .. ["
                          << max_x << ", " << max_y << ", " << max_z << "]\n";
            }
            std::cout << "Geometry: " << geom->status << " (" << geom->findings.size() << " findings)\n";
        }
        if (region_total > 0) {
            std::cout << "Regions: " << region_total << " across 3 balls, "
                      << sector_plans << " planned sector transitions\n";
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
    btk::verify::compare_script_files(rep, nmo, a.path, b.path);
    if (!args.has_flag("--json")) {
        std::cout << "Unchecked: runtime";
        if (!rep.arrays_unchecked.empty()) std::cout << ", data arrays (" << rep.arrays_unchecked << ")";
        if (!rep.scripts_unchecked.empty()) std::cout << ", scripts (" << rep.scripts_unchecked << ")";
        std::cout << "\n";
    }

    if (args.has_flag("--json")) {
        std::cout << rep.to_json(true) << "\n";
    } else if (!rep.identical && rep.objects_identical && rep.semantic_changes.empty()) {
        std::cout << "compare: INCOMPLETE\n";
    } else if (rep.identical) {
        std::cout << "compare: MATCH (" << a.path.filename().string()
                  << " == " << b.path.filename().string() << ")\n";
    } else if (args.has_flag("--raw")) {
        std::cout << "compare: DIFF (only_in_a=" << rep.only_in_a.size()
                  << ", only_in_b=" << rep.only_in_b.size()
                  << ", modified=" << rep.modified.size() << ")\n";
        for (const auto& c : rep.semantic_changes)
            std::cout << "  " << c.scope << " " << c.name << " " << c.field
                      << " " << c.before << " -> " << c.after << "\n";
        for (const auto& m : rep.modified) {
            std::cout << "  modified " << m.name
                      << " (pos_diff=" << m.position_diff
                      << ", geom=" << (m.geometry_changed ? "yes" : "no")
                      << ", surface=" << (m.surface_changed ? "yes" : "no") << ")\n";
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
    return rep.status == "passed" ? 0 : rep.status == "review" ? 3 : 1;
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
        rep.estimated_camera = true;
        if (!args.has_flag("--strict") && rep.status == "failed") rep.status = "review";
        if (args.has_flag("--json")) {
            std::cout << rep.to_json(true) << "\n";
        } else {
            std::cout << "camera: " << rep.status
                      << " (estimated offset, " << rep.occluded_samples << "/" << rep.total_samples
                      << " occluded, " << std::fixed << std::setprecision(1)
                      << (rep.occluded_fraction * 100.0) << "%)\n";
        }
        return rep.status == "passed" ? 0 : rep.status == "review" ? 3 : 1;
    }

    btk::verify::CameraOcclusion4WayOptions opts;
    opts.sample_step = args.get_double("--step", 2.5);
    opts.strict = args.has_flag("--strict");
    auto rep = btk::verify::analyze_camera_occlusion_4way(scene, {}, opts);
    auto hotspots = btk::verify::hotspot_points(rep, std::max(0, args.get_int("--pov-top", 3)));

    if (auto pov_dir = args.get("--pov-out"); pov_dir.has_value()) {
        std::filesystem::create_directories(*pov_dir);
        std::optional<std::filesystem::path> tex_dir;
        if (game.has_value() && std::filesystem::is_directory(*game / "Textures")) {
            tex_dir = *game / "Textures";
        }
        for (std::size_t i = 0; i < hotspots.size(); ++i) {
            const auto& h = hotspots[i];
            std::filesystem::path out_png =
                std::filesystem::path(*pov_dir) / ("hotspot_" + std::to_string(i + 1) + ".png");
            btk::view::render_camera_pov_sheet(
                scene, h.position, out_png, h.label, h.kind,
                pov_details_for(h), 320, 240, game, tex_dir);
        }
    }

    if (args.has_flag("--json")) {
        std::cout << rep.to_json(true) << "\n";
    } else {
        std::cout << "camera: " << rep.status
                  << " (samples=" << rep.samples_tested
                  << ", occluded=" << rep.occluded_samples
                  << ", blind_spots=" << rep.blind_spots
                  << ", switches=unchecked)\n";
        for (const auto& h : hotspots) {
            std::cout << "  [" << h.kind << "] (" << h.position.x << ", "
                      << h.position.y << ", " << h.position.z << ") "
                      << h.primary_occluder << "\n";
        }
    }
    return rep.status == "passed" ? 0 : rep.status == "review" ? 3 : 1;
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
    auto is_uint = [](std::string_view s) {
        return !s.empty() && std::all_of(s.begin(), s.end(), [](unsigned char c) {
            return c >= '0' && c <= '9';
        });
    };
    const std::set<std::string> value_opts = {
        "--sector", "--workers", "-w", "--out", "-o", "--work", "--nmo", "--game"};
    for (std::size_t i = 0; i < tokens.size(); ++i) {
        if (tokens[i] != "--play") continue;
        if (i + 1 >= tokens.size() || !is_uint(tokens[i + 1])) {
            tokens[i] = "--play=0";
            continue;
        }
        bool has_other_positional = false;
        bool after_dd = false;
        for (std::size_t j = 0; j < tokens.size(); ++j) {
            if (j == i || j == i + 1) continue;
            const auto& t = tokens[j];
            if (after_dd) {
                has_other_positional = true;
                break;
            }
            if (t == "--") {
                after_dd = true;
                continue;
            }
            const bool is_short_opt =
                t.size() >= 2 && t[0] == '-' &&
                ((t[1] >= 'a' && t[1] <= 'z') || (t[1] >= 'A' && t[1] <= 'Z')) &&
                (t.size() == 2 || t[2] == '=');
            if (t.starts_with("--") || is_short_opt) {
                const auto eq = t.find('=');
                const std::string k = (eq == std::string::npos) ? t : t.substr(0, eq);
                if (eq == std::string::npos && value_opts.count(k) > 0) {
                    ++j;
                }
                continue;
            }
            has_other_positional = true;
            break;
        }
        if (!has_other_positional) {
            tokens[i] = "--play=0";
        }
    }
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
    return rep.status == "passed" ? 0 : (rep.status == "review" && !opts.strict) ? 3 : 1;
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
    fopts.trials = args.get_int("--episodes", fopts.trials);
    fopts.steps_per_trial = args.get_int("--steps", fopts.steps_per_trial);
    fopts.hold_frames = args.get_int("--step-frames", fopts.hold_frames);
    fopts.workers = args.get_int("--workers", fopts.workers);
    fopts.sector = args.get_int("--sector", fopts.sector);
    fopts.ball = args.get_or("--ball", fopts.ball);
    fopts.expected_checkpoints = args.get_int("--checkpoints", fopts.expected_checkpoints);

    if (fopts.trials < 1 || fopts.steps_per_trial < 1 || fopts.hold_frames < 1 ||
        fopts.workers < 1 || fopts.workers > 32 || fopts.sector < 1)
        throw std::invalid_argument("invalid fuzz settings");
    btk::autoplay::select_backend(nmo, args.get_or("--backend", "auto"), fopts.workers);
    if (std::filesystem::is_directory(level.path)) {
        fopts.project_dir = level.path;
        if (!args.has_value("--ball")) fopts.ball = btk::runtime::project_sector_ball(level.path, fopts.sector);
        auto packed = std::filesystem::absolute(work / "fuzz-input.nmo");
        btk::extract::pack_release(level.path, packed, nmo);
        btk::verify::stage_native_dynamics(level.path, work);
        level.path = packed;
    } else if (!level.official_level.has_value() && level.path.has_parent_path()) {
        btk::verify::stage_native_dynamics(level.path.parent_path(), work);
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
    std::optional<std::filesystem::path> tex_dir;
    if (game.has_value()) {
        popts.game_dir = *game;
        if (std::filesystem::is_directory(*game / "Textures")) {
            tex_dir = *game / "Textures";
            popts.textures_dir = tex_dir;
        }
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
                scene, h.position, out_dir / (name.str() + "_" + h.kind + ".png"), h.label, h.kind,
                pov_details_for(h), 320, 240, game, tex_dir);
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
    if (std::filesystem::is_directory(level.path)) {
        dopts.project_dir = level.path;
    }
    if (game.has_value()) {
        dopts.game_dir = *game;
        if (std::filesystem::is_directory(*game / "Textures")) {
            dopts.game_textures_dir = *game / "Textures";
        }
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

} // namespace btk::cli
