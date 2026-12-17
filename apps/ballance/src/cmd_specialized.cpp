#include "btk/extract/release.hpp"
#include "cli_common.hpp"
#include "tas_records.hpp"

#include "btk/autoplay/learn.hpp"
#include "btk/autoplay/level.hpp"
#include "btk/autoplay/plan.hpp"
#include "btk/autoplay/pool.hpp"
#include "btk/autoplay/refine.hpp"
#include "btk/autoplay/rewards.hpp"
#include "btk/autoplay/solve.hpp"
#include "btk/autoplay/steer.hpp"
#include "btk/core/json_util.hpp"
#include "btk/core/libnmo_locator.hpp"
#include "btk/extract/scene.hpp"
#include "btk/runtime/control.hpp"
#include "btk/runtime/harness.hpp"
#include "btk/verify/specialized.hpp"
#include "btk/verify/traces.hpp"
#include "btk/view/sheet.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace btk::cli {

namespace {

std::vector<std::string> split_csv(std::string_view s) {
    std::vector<std::string> out;
    std::size_t pos = 0;
    while (pos <= s.size()) {
        auto comma = s.find(',', pos);
        auto part = (comma == std::string_view::npos) ? s.substr(pos) : s.substr(pos, comma - pos);
        while (!part.empty() && (part.front() == ' ' || part.front() == '\t')) part.remove_prefix(1);
        while (!part.empty() && (part.back() == ' ' || part.back() == '\t')) part.remove_suffix(1);
        if (!part.empty()) out.emplace_back(part);
        if (comma == std::string_view::npos) break;
        pos = comma + 1;
    }
    return out;
}

std::vector<int> split_int_csv(std::string_view s) {
    std::vector<int> out;
    for (const auto& tok : split_csv(s)) out.push_back(std::stoi(tok));
    return out;
}

std::vector<double> split_double_csv(std::string_view s) {
    std::vector<double> out;
    for (const auto& tok : split_csv(s)) out.push_back(std::stod(tok));
    return out;
}

int default_pool_workers() {
    const int hw = static_cast<int>(std::thread::hardware_concurrency());
    return std::max(1, std::min(16, (hw > 2 ? hw - 2 : 1)));
}

void write_route_ctl(
    const std::filesystem::path& path,
    const std::vector<std::string>& opening,
    const std::vector<std::string>& commands) {
    std::ostringstream oss;
    for (const auto& c : opening) oss << c << "\n";
    for (const auto& c : commands) oss << c << "\n";
    oss << "step 300 0\n";
    write_text_file(path, oss.str());
}

std::vector<std::string> read_route_ctl_body(
    const std::filesystem::path& path,
    const std::vector<std::string>& opening) {
    const auto opening_len = opening.size();
    std::vector<std::string> lines;
    std::istringstream iss(read_text_file(path));
    std::string line;
    while (std::getline(iss, line)) {
        while (!line.empty() && (line.back() == '\r' || line.back() == '\n')) line.pop_back();
        if (!line.empty()) lines.push_back(std::move(line));
    }
    if (lines.size() <= opening_len + 1 || lines.back() != "step 300 0" ||
        !btk::runtime::strip_route_opening(lines, opening)) {
        throw std::invalid_argument("saved route has an invalid opening or settling command");
    }
    lines.pop_back();
    return lines;
}

int cmd_seek(const std::vector<std::string>& raw) {
    auto args = parse_args(
        raw,
        {"--full-rewards", "--pipeline", "--no-pipeline", "--diagonal", "--on", "--quick", "--speedrun", "--multiscale", "--no-diagonal", "--best", "--route", "--json", "--quiet"},
        {{"-w", "--workers"}});
    const auto game = resolve_game(args);
    if (!game.has_value()) throw std::runtime_error("seek requires --game or $BALLANCE");
    auto level = resolve_level(args.require_positional(0, "level"), game);
    auto nmo = resolve_nmo(args);
    using btk::autoplay::TasMode;
    const std::string mode_name = args.get_or("--mode", "frames");
    const auto mode = mode_name == "sr" ? TasMode::sr : mode_name == "hr" ? TasMode::hr : TasMode::frames;
    const bool ranked = mode != TasMode::frames;
    if (!ranked && mode_name != "frames") throw std::invalid_argument("--mode must be sr, hr or frames");
    const bool full_rewards = args.has_flag("--full-rewards");
    if (full_rewards && mode != TasMode::hr)
        throw std::invalid_argument("--full-rewards requires --mode hr");
    const auto route_input = args.get("--route-in");
    if (route_input && (!ranked || args.has_flag("--route")))
        throw std::invalid_argument("use --route-in with --mode sr or hr, without --route");
    const bool replay_input = args.has_flag("--route") || route_input.has_value();
    if (ranked && (!level.official_level || args.get_int("--first", 1) != 1 ||
                   args.has_flag("--on") || (args.has_value("--ball") &&
                   *args.get("--ball") != btk::runtime::retail_start_ball(*level.official_level))))
        throw std::invalid_argument("SR/HR records require a retail level from sector 1 with its original start ball");
    if (mode == TasMode::hr && args.has_flag("--speedrun"))
        throw std::invalid_argument("--speedrun conflicts with --mode hr");
    const auto base_dir = resolve_work_dir(args, "seek");
    const auto work = ranked ? base_dir / mode_name / std::to_string(*level.official_level) : base_dir;
    const int level_bonus = ranked ? retail_level_bonus(nmo, *game, *level.official_level) : 0;
    nmo.observe_energy = ranked;
    std::filesystem::create_directories(work);

    const bool best_preset = args.has_flag("--best");
    int workers = args.get_int("--workers", default_pool_workers());
    if (workers < 1 || workers > 32) throw std::invalid_argument("--workers must be in 1..32");
    const int first = args.get_int("--first", 1);
    const int tries = args.get_int("--tries", 20000);
    const int again = args.get_int("--again", 1);
    btk::autoplay::select_backend(nmo, args.get_or("--backend", "auto"), workers);
    const int seeds = args.get_int("--seeds", 3);
    const int sector_beam = args.get_int("--sector-beam", 3);
    const int refine_rounds = args.get_int("--refine", best_preset ? 2 : 0);
    const int beam = args.get_int("--beam", full_rewards ? 28 : best_preset ? (workers >= 16 ? 8 : 6) : 2);
    if (tries < 1 || first < 1 || seeds < 1 || again < 1 || sector_beam < 1 || beam < 1 || refine_rounds < 0 ||
        args.get_int("--last", first) < first) throw std::invalid_argument("invalid seek settings");
    const bool multiscale = best_preset || args.has_flag("--multiscale");
    const bool diagonal = !args.has_flag("--no-diagonal");
    const bool optimize = (ranked || args.has_flag("--speedrun")) && !args.has_flag("--quick");

    const std::string ball = args.get_or(
        "--ball",
        level.official_level.has_value()
            ? btk::runtime::retail_start_ball(*level.official_level)
            : (std::filesystem::is_directory(level.path)
                   ? btk::runtime::project_sector_ball(level.path, first)
                   : std::string("Wood")));

    if (std::filesystem::is_directory(level.path)) {
        const auto packed = std::filesystem::absolute(work / "solver-input.nmo");
        btk::extract::pack_release(level.path, packed, nmo);
        level.path = packed;
    }
    const std::filesystem::path route_ctl = work / "route.ctl";
    const std::filesystem::path best_json = work / "best.json";
    const std::string level_key = level.official_level.has_value()
                                      ? std::to_string(*level.official_level)
                                      : level.path.string();

    if (!args.has_flag("--quiet") && !args.has_flag("--json")) {
        std::cout << (nmo.fork_control ? "fork" : "pool") << " backend, " << workers << " workers, sector beam " << sector_beam
                  << ", " << seeds << " seeds\n";
    }

    std::optional<btk::autoplay::RewardPlan> required;
    if (full_rewards) {
        required = btk::autoplay::RewardPlan::from_scene(btk::extract::load_scene(level.path, nmo, true));
        if (!required->complete || required->items.empty())
            throw std::runtime_error("cannot establish the full reward list for this level");
    }
    btk::runtime::State result;
    auto write_best = [&](int frame) {
        btk::core::JsonMutDoc d;
        yyjson_mut_val* r = yyjson_mut_obj(d.get());
        yyjson_mut_doc_set_root(d.get(), r);
        yyjson_mut_obj_add_strcpy(d.get(), r, "level", level_key.c_str());
        yyjson_mut_obj_add_int(d.get(), r, "frame", frame);
        if (ranked) {
            add_tas_result(d.get(), r, mode_name, result, level_bonus);
            yyjson_mut_obj_add_bool(d.get(), r, "replay_ok", true);
        }
        write_text_file(best_json, d.dump(false) + "\n");
    };

    const auto t0 = std::chrono::steady_clock::now();
    std::vector<std::string> opening;
    std::vector<std::string> commands;
    int final_frame = 0;
    bool finished = false;
    bool replay_ok = false;

    if (replay_input) {
        auto probe = btk::autoplay::PoolSim::start(nmo, *game, level.path, work / "refine", first, ball, 1);
        opening = probe->opening();
        probe->close();
        const auto input = route_input ? std::filesystem::path(*route_input) : route_ctl;
        commands = read_route_ctl_body(input, opening);
        if (commands.empty()) throw std::invalid_argument("empty saved route");
        const auto replay = btk::autoplay::replay_route(nmo, *game, level.path, work / "saved-replay", first, ball, commands);
        result = replay;
        final_frame = replay.frame;
        finished = replay.finished;
        replay_ok = replay.finished && replay.deaths == 0 && replay.frame > 0;
        if (!replay_ok && !args.has_flag("--json")) std::cerr << "saved route did not finish without deaths\n";
    } else {
        btk::autoplay::SolverConfig scfg;
        scfg.nmo = nmo;
        scfg.mode = mode;
        scfg.game = *game;
        scfg.level_nmo = level.path;
        scfg.official_level = level.official_level;
        scfg.start_ball = ball;
        scfg.work = work;
        if (auto bp = args.get("--book"); bp.has_value()) scfg.book_path = std::filesystem::path(*bp);
        scfg.workers = workers;
        if (args.has_flag("--pipeline") || args.has_flag("--no-pipeline")) scfg.pipeline = args.has_flag("--pipeline");
        scfg.sector_beam = sector_beam;
        if (args.has_value("--turn")) scfg.turn = args.get_int("--turn", 4);
        if (args.has_value("--at-once")) scfg.at_once = args.get_int("--at-once", 48);
        if (!args.has_flag("--quiet") && !args.has_flag("--json")) {
            scfg.log = [](const std::string& m) { std::cerr << m << "\n"; };
        }

        btk::autoplay::SolveOptions sopts;
        sopts.tries = tries;
        sopts.first = first;
        if (args.has_value("--last")) sopts.last = args.get_int("--last", first);
        sopts.on = args.has_flag("--on");
        // The shortening pass optimizes frames alone and may skip pickups.
        sopts.shorten = optimize && mode != TasMode::hr;
        sopts.sure = optimize;
        sopts.race = optimize;
        sopts.again_times = again;
        sopts.seeds = seeds;
        sopts.sector_beam = sector_beam;

        btk::autoplay::Solver solver(std::move(scfg));
        auto sol = solver.solve(sopts);
        opening = sol.opening;
        auto full = sol.commands();
        if (full.size() > opening.size()) {
            commands.assign(full.begin() + static_cast<std::ptrdiff_t>(opening.size()), full.end());
        }
        finished = sol.finished;
        final_frame = sol.frame;

        const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        if (!args.has_flag("--json")) {
            std::cout << "level " << level_key << ": " << sol.legs.size() << " of " << solver.goals().size()
                      << " sectors, " << (sol.finished ? "finished" : "not finished")
                      << " at frame " << sol.frame << ", " << static_cast<int>(secs) << " s\n";
        }
        if (sol.legs.empty() || !sol.missed.empty()) {
            if (args.has_flag("--json")) {
                btk::core::JsonMutDoc ed;
                auto* er = yyjson_mut_obj(ed.get());
                yyjson_mut_doc_set_root(ed.get(), er);
                yyjson_mut_obj_add_strcpy(ed.get(), er, "level", level_key.c_str());
                yyjson_mut_obj_add_bool(ed.get(), er, "finished", false);
                yyjson_mut_obj_add_bool(ed.get(), er, "replay_ok", false);
                yyjson_mut_obj_add_int(ed.get(), er, "frame", final_frame);
                std::cout << ed.dump(true) << "\n";
            }
            return 1;
        }

        auto rep_state = solver.replay(sol, first);
        result = rep_state;
        replay_ok = sol.matches_replay(rep_state) && rep_state.deaths == 0;
        if (!args.has_flag("--json")) {
            std::cout << "played again: frame " << rep_state.frame << ", " << rep_state.deaths
                      << " deaths, " << (replay_ok ? "the same" : "NOT the same") << "\n";
        }
        if (!replay_ok || (!sol.finished && !args.has_value("--last"))) {
            if (args.has_flag("--json")) {
                btk::core::JsonMutDoc ed;
                auto* er = yyjson_mut_obj(ed.get());
                yyjson_mut_doc_set_root(ed.get(), er);
                yyjson_mut_obj_add_strcpy(ed.get(), er, "level", level_key.c_str());
                yyjson_mut_obj_add_bool(ed.get(), er, "finished", sol.finished);
                yyjson_mut_obj_add_bool(ed.get(), er, "replay_ok", replay_ok);
                yyjson_mut_obj_add_int(ed.get(), er, "frame", rep_state.frame);
                std::cout << ed.dump(true) << "\n";
            }
            return 1;
        }

        bool kept_existing = false;
        if (!ranked && sol.finished && first == 1 && std::filesystem::is_regular_file(best_json) &&
            std::filesystem::is_regular_file(route_ctl)) {
            try {
                auto bd = btk::core::JsonDoc::parse_file(best_json);
                const std::string bl(btk::core::json_str(bd.root(), "level").value_or(""));
                const int bf = static_cast<int>(btk::core::json_int(bd.root(), "frame").value_or(1 << 30));
                if (bl == level_key && bf <= rep_state.frame) {
                    if (!args.has_flag("--json")) {
                        std::cout << "kept the route already here: it arrives at frame " << bf << "\n";
                    }
                    commands = read_route_ctl_body(route_ctl, opening);
                    final_frame = bf;
                    kept_existing = true;
                }
            } catch (...) {
            }
        }
        if (!ranked && !kept_existing) {
            write_route_ctl(route_ctl, opening, commands);
            if (sol.finished && first == 1) write_best(rep_state.frame);
        }
    }

    if (ranked) {
        btk::autoplay::require_energy(result);
        if (!replay_ok) return 1;
        if (!finished) {
            // A sector benchmark must never replace a verified full route.
            write_route_ctl(work / "partial.ctl", opening, commands);
        } else if (!args.has_flag("--route") && std::filesystem::is_regular_file(route_ctl)) {
            // Re-score the incumbent on this engine. Never trust a stale JSON score.
            auto prior = read_route_ctl_body(route_ctl, opening);
            auto incumbent = btk::autoplay::replay_route(
                nmo, *game, level.path, work / "incumbent-replay", first, ball, prior);
            if (incumbent.finished && !incumbent.deaths &&
                (!required || required->collected_all(incumbent)) &&
                !btk::autoplay::better_run(mode, result, incumbent)) {
                commands = std::move(prior);
                result = std::move(incumbent);
                final_frame = result.frame;
            }
        }
    }

    if (required && (!finished || !required->collected_all(result)))
        throw std::runtime_error("--full-rewards requires a finished route with all pickups and pieces");

    const std::vector<int> hold_schedule = multiscale ? std::vector<int>{8, 4, 2, 1} : std::vector<int>{8, 4};
    const std::vector<std::string> initial_guide_commands = commands;
    for (int r = 0; r < refine_rounds && (!ranked || finished); ++r) {
        const int hold = hold_schedule[std::min<std::size_t>(static_cast<std::size_t>(r), hold_schedule.size() - 1)];
        btk::autoplay::RefinerConfig rcfg;
        rcfg.commands = commands;
        rcfg.guide_commands = initial_guide_commands;
        rcfg.work = work;
        rcfg.hold = hold;
        rcfg.beam = beam;
        rcfg.diagonal = diagonal;
        rcfg.multiscale = multiscale;
        if (!args.has_flag("--quiet") && !args.has_flag("--json")) {
            rcfg.log = [](const std::string& m) { std::cerr << m << "\n"; };
        }
        rcfg.start = [nmo, game = *game, lvl = level.path, work, first, ball, workers](
                         const std::optional<std::filesystem::path>& trace) {
            return btk::autoplay::PoolSim::start(
                nmo, game, lvl, work / "refine", first, ball, trace.has_value() ? 1 : workers, std::nullopt, trace);
        };
        rcfg.record = [&](const auto& cmds, const auto& trace) {
            std::vector<btk::runtime::State> states;
            btk::autoplay::replay_route(nmo, *game, level.path, work / "refine-record", first, ball, cmds, &states, trace);
            return states;
        };
        btk::autoplay::RefineResult rres;
        if (required) {
            rres = btk::autoplay::refine_rewards(rcfg);
        } else {
            btk::autoplay::Refiner refiner(std::move(rcfg));
            rres = refiner.run();
            if (rres.frame.has_value() && rres.commands == commands && multiscale) {
                auto pol = refiner.polish(&rres.commands, rres.frame);
                if (pol.frame.has_value() && *pol.frame < *rres.frame) rres = std::move(pol);
            }
        }
        if (!rres.frame.has_value()) {
            if (args.has_value("--last")) break;
            std::cerr << "refinement input did not reach the finish\n";
            return 1;
        }
        auto rep = btk::autoplay::replay_route(nmo, *game, level.path, work / "refined-replay", first, ball, rres.commands);
        if (!rep.finished || rep.frame != *rres.frame || rep.deaths != 0) {
            std::cerr << "refined route failed independent replay at frame " << rep.frame << "\n";
            return 1;
        }
        // Refinement proposes faster inputs. Only promote an improvement
        // after checking the objective on a fresh, independent simulation.
        const bool has_finer_next = (r + 1 < refine_rounds) &&
            (hold_schedule[std::min<std::size_t>(static_cast<std::size_t>(r + 1), hold_schedule.size() - 1)] < hold);
        if (required && !required->collected_all(rep)) {
            if (has_finer_next) continue;
            break;
        }
        if (ranked && !btk::autoplay::better_run(mode, rep, result)) {
            if (has_finer_next) continue;
            break;
        }
        if (required && !args.has_flag("--quiet") && !args.has_flag("--json"))
            std::cerr << "Full collection round " << (r + 1) << " reached frame " << rep.frame
                      << ", score " << (btk::autoplay::require_energy(rep).score() + level_bonus) << "\n";
        result = rep;
        final_frame = rep.frame;
        replay_ok = finished = true;
        if (rres.commands == commands) {
            if (has_finer_next) continue;
            break;
        }
        commands = std::move(rres.commands);
        final_frame = *rres.frame;
        if (!ranked) {
            write_route_ctl(route_ctl, opening, commands);
            if (first == 1) write_best(final_frame);
        }
    }

    const auto output_route = ranked && !finished ? work / "partial.ctl" : route_ctl;
    if (ranked && finished) {
        write_route_ctl(route_ctl, opening, commands);
        write_best(final_frame);
        if (!args.has_flag("--json")) {
            const auto& e = btk::autoplay::require_energy(result);
            std::cout << mode_name << " time " << std::fixed << std::setprecision(3)
                      << e.elapsed_ms / 1000.0 << " s, score " << e.score() + level_bonus
                      << " (" << e.points << " + " << e.lives << " x " << e.life_bonus
                      << " + " << level_bonus << ")\n";
        }
    }
    if (args.has_flag("--json")) {
        btk::core::JsonMutDoc doc;
        yyjson_mut_val* root = yyjson_mut_obj(doc.get());
        yyjson_mut_doc_set_root(doc.get(), root);
        yyjson_mut_obj_add_strcpy(doc.get(), root, "level", level_key.c_str());
        yyjson_mut_obj_add_bool(doc.get(), root, "finished", finished);
        yyjson_mut_obj_add_bool(doc.get(), root, "replay_ok", replay_ok);
        yyjson_mut_obj_add_int(doc.get(), root, "frame", final_frame);
        if (ranked && finished) add_tas_result(doc.get(), root, mode_name, result, level_bonus);
        if (required) {
            int pieces = 0, lives = 0;
            for (const auto& hit : *result.pickups) {
                pieces += hit.pieces;
                if (hit.life) ++lives;
            }
            yyjson_mut_obj_add_bool(doc.get(), root, "full_rewards", true);
            yyjson_mut_obj_add_int(doc.get(), root, "masters", static_cast<int>(result.pickups->size()) - lives);
            yyjson_mut_obj_add_int(doc.get(), root, "pieces", pieces);
            yyjson_mut_obj_add_int(doc.get(), root, "life_pickups", lives);
        }
        auto rc = output_route.string();
        yyjson_mut_obj_add_strcpy(doc.get(), root, "route_ctl", rc.c_str());
        std::cout << doc.dump(true) << "\n";
    } else {
        const auto watch = std::filesystem::absolute(work / "watch");
        std::filesystem::create_directories(watch);
        const auto harness = watch / "control-harness.cmo";
        std::filesystem::copy_file(btk::runtime::ensure_harness(nmo, first, ball), harness,
                                   std::filesystem::copy_options::overwrite_existing);
        std::filesystem::copy_file(level.path, watch / "Level_01.NMO",
                                   std::filesystem::copy_options::overwrite_existing);
        auto quoted_path = [](const std::filesystem::path& path) {
            std::string result = "'";
            for (char c : std::filesystem::absolute(path).string()) {
                if (c == '\'') result += "'\\''";
                else result += c;
            }
            return result + "'";
        };
        auto tables = btk::core::data_dir(std::filesystem::path(nmo.executable()));
        std::cout << "watch: cd " << quoted_path(*game) << " && ";
        if (tables.has_value()) std::cout << "NMO_DATA_DIR=" << quoted_path(*tables) << " ";
        std::cout << quoted_path(nmo.executable()) << " behavior run --control --window --delta 16.666666 --physics ivp"
                  << " --write " << quoted_path(watch) << " --path " << quoted_path(*game) << " --observe Ball_" << ball
                  << " --steer-object Ball_Wood,Ball_Stone,Ball_Paper " << quoted_path(harness)
                  << " < " << quoted_path(output_route) << "\n";
    }
    return replay_ok ? 0 : 1;
}

int cmd_autopilot(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json"}, {{"-o", "--out"}});
    const auto game = resolve_game(args);
    const auto level = resolve_level(args.require_positional(0, "level"), game);
    auto nmo = resolve_nmo(args);

    auto scene = btk::extract::load_scene(level.path, nmo, true);
    btk::core::JsonDoc plan_doc;
    if (auto plan_opt = args.get("--plan"); plan_opt.has_value()) {
        plan_doc = btk::core::JsonDoc::parse_file(std::filesystem::path(*plan_opt));
    } else if (args.positionals.size() >= 2) {
        plan_doc = btk::core::JsonDoc::parse_file(std::filesystem::path(args.positionals[1]));
    } else {
        plan_doc = btk::core::JsonDoc::parse(btk::autoplay::default_autopilot_plan_json(scene));
    }

    auto points = btk::autoplay::play_autopilot_plan(
        scene, plan_doc.root(),
        [&](const std::string& line) {
            if (!args.has_flag("--json")) std::cerr << line << "\n";
        });
    const std::string text = btk::autoplay::format_steer_points(points) + "\n";

    if (auto out_p = args.get("--out"); out_p.has_value()) {
        write_text_file(*out_p, text);
    } else if (args.has_flag("--json")) {
        btk::core::JsonMutDoc doc;
        yyjson_mut_val* root = yyjson_mut_obj(doc.get());
        yyjson_mut_doc_set_root(doc.get(), root);
        yyjson_mut_obj_add_uint(doc.get(), root, "points", points.size());
        yyjson_mut_obj_add_strcpy(doc.get(), root, "steer", text.c_str());
        std::cout << doc.dump(true) << "\n";
    } else {
        std::cout << text;
    }
    return 0;
}

int cmd_explore(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json"}, {{"-w", "--workers"}});
    const auto game = resolve_game(args);
    if (!game.has_value()) throw std::runtime_error("explore requires --game or $BALLANCE");
    const auto level = resolve_level(args.require_positional(0, "level"), game);
    auto nmo = resolve_nmo(args);
    const auto work = resolve_work_dir(args, "explore");
    std::filesystem::create_directories(work);
    std::filesystem::path level_path = level.path;
    std::string default_ball = level.official_level.has_value()
                                   ? btk::runtime::retail_start_ball(*level.official_level)
                                   : std::string("Wood");
    if (std::filesystem::is_directory(level.path) && std::filesystem::is_regular_file(level.path / "manifest.json")) {
        if (std::filesystem::is_regular_file(level.path / "route_sectors.json")) {
            default_ball = btk::runtime::project_sector_ball(level.path, 1);
        }
        level_path = work / "packed_level.nmo";
        btk::extract::ReleasePackOptions popts;
        popts.check = false;
        btk::extract::pack_release(level.path, level_path, nmo, popts);
    }
    const int workers = args.get_int("--workers", 12);
    const std::string ball = args.get_or("--ball", default_ball);

    std::optional<std::vector<int>> sectors;
    if (auto s = args.get("--sectors"); s.has_value()) sectors = split_int_csv(*s);

    const auto t0 = std::chrono::steady_clock::now();
    btk::autoplay::LevelExplorer explorer(
        nmo, *game, level_path, work, ball, workers,
        [&](const std::string& line) {
            if (!args.has_flag("--json")) std::cout << line << "\n" << std::flush;
        });
    auto results = explorer.play(sectors);
    const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();

    std::vector<int> passed;
    for (const auto& r : results) if (r.passed()) passed.push_back(r.sector);

    if (args.has_flag("--json")) {
        btk::core::JsonMutDoc doc;
        yyjson_mut_val* root = yyjson_mut_obj(doc.get());
        yyjson_mut_doc_set_root(doc.get(), root);
        yyjson_mut_obj_add_uint(doc.get(), root, "passed_count", passed.size());
        yyjson_mut_obj_add_uint(doc.get(), root, "total_sectors", results.size());
        yyjson_mut_obj_add_real(doc.get(), root, "seconds", secs);
        yyjson_mut_val* pa = yyjson_mut_arr(doc.get());
        for (int s : passed) yyjson_mut_arr_add_int(doc.get(), pa, s);
        yyjson_mut_obj_add_val(doc.get(), root, "passed_sectors", pa);
        std::cout << doc.dump(true) << "\n";
    } else {
        std::cout << "level " << level.path.filename().string() << ": passed " << passed.size()
                  << " of " << results.size() << " sectors, " << static_cast<int>(secs) << " s\n";
    }
    return passed.size() == results.size() ? 0 : 1;
}

int cmd_learn(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json"}, {{"-w", "--workers"}});
    const auto game = resolve_game(args);
    if (const auto dest = args.get("--convert-model")) {
        const std::filesystem::path source = args.require_value("--model");
        if (std::filesystem::exists(*dest)) throw std::invalid_argument("model output already exists");
        btk::autoplay::PolicyNetwork net;
        net.load(source);
        net.save(*dest);
        return 0;
    }
    if (!game.has_value()) throw std::runtime_error("learn requires --game or $BALLANCE");
    const auto level = resolve_level(args.require_positional(0, "level"), game);

    btk::autoplay::LearnConfig cfg;
    cfg.nmo = resolve_nmo(args);
    cfg.game = *game;
    cfg.level_nmo = level.path;
    cfg.route_ctl = std::filesystem::path(args.require_value("--route"));
    cfg.work = resolve_work_dir(args, "learn");
    cfg.start_ball = args.get_or(
        "--ball",
        level.official_level.has_value()
            ? btk::runtime::retail_start_ball(*level.official_level)
            : std::string("Wood"));
    if (auto mp = args.get("--model"); mp.has_value()) cfg.model_path = std::filesystem::path(*mp);
    cfg.minutes = args.get_double("--minutes", 60.0);
    cfg.workers = args.get_int("--workers", 4);
    cfg.games = args.get_int("--games", 4);
    cfg.hidden = args.get_int("--hidden", 128);
    cfg.bc_epochs = args.get_int("--bc-epochs", 5);
    cfg.eval_episodes = args.get_int("--eval-episodes", 3);
    cfg.max_lessons = args.get_int("--max-lessons", 0);
    if (!args.has_flag("--json")) {
        cfg.log = [](const std::string& line) { std::cout << line << "\n" << std::flush; };
    }

    auto summary = btk::autoplay::run_learn_session(cfg);
    if (args.has_flag("--json")) {
        std::cout << summary.to_json(true) << "\n";
    } else {
        std::cout << "lessons=" << summary.lessons
                  << " best=" << (summary.best_frame.has_value() ? std::to_string(*summary.best_frame) : "none")
                  << " autonomous_best="
                  << (summary.best_autonomous_frame.has_value() ? std::to_string(*summary.best_autonomous_frame) : "none")
                  << " route=" << summary.route_frame
                  << " model=" << summary.model_out.string() << "\n";
    }
    return 0;
}

int cmd_view(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json"}, {{"-o", "--out"}});
    const auto game = resolve_game(args);
    const auto level = resolve_level(args.require_positional(0, "source"), game);
    const std::filesystem::path out_png = args.require_value("--out");
    auto nmo = resolve_nmo(args);

    auto scene = btk::extract::load_scene(level.path, nmo, true);

    btk::view::MapViewOptions opts;
    if (auto vs = args.get("--views"); vs.has_value()) opts.views = split_csv(*vs);
    opts.yaw = args.get_double("--yaw", 30.0);
    opts.pitch = args.get_double("--pitch", 40.0);
    opts.scale = args.get_double("--scale", 8.0);

    if (auto bx = args.get("--box"); bx.has_value()) {
        auto vals = split_double_csv(*bx);
        if (vals.size() != 4) throw std::invalid_argument("--box requires X0,X1,Z0,Z1");
        opts.box = std::array<double, 4>{vals[0], vals[1], vals[2], vals[3]};
    }
    if (auto hs = args.get("--heights"); hs.has_value()) {
        auto vals = split_double_csv(*hs);
        if (vals.size() != 2) throw std::invalid_argument("--heights requires Y0,Y1");
        opts.heights = std::array<double, 2>{vals[0], vals[1]};
    }
    if (auto ar = args.get("--around"); ar.has_value()) {
        auto colon = ar->find(':');
        if (colon != std::string::npos) {
            opts.around_name = ar->substr(0, colon);
            opts.around_reach = std::stod(ar->substr(colon + 1));
        } else {
            opts.around_name = *ar;
            opts.around_reach = args.get_double("--reach", 30.0);
        }
    }

    std::optional<std::filesystem::path> route_path;
    if (auto rp = args.get("--route"); rp.has_value()) {
        route_path = std::filesystem::path(*rp);
    } else if (std::filesystem::is_directory(level.path) &&
               std::filesystem::is_regular_file(level.path / "route_points.json")) {
        route_path = level.path / "route_points.json";
    }
    if (route_path.has_value()) {
        auto rdoc = btk::core::JsonDoc::parse_file(*route_path);
        if (yyjson_is_arr(rdoc.root())) {
            std::size_t idx = 0, max = 0;
            yyjson_val* item = nullptr;
            yyjson_arr_foreach(rdoc.root(), idx, max, item) {
                if (!yyjson_is_arr(item) || yyjson_arr_size(item) < 2) continue;
                btk::view::RoutePointEntry e;
                e.x = yyjson_get_num(yyjson_arr_get(item, 0));
                e.z = yyjson_get_num(yyjson_arr_get(item, 1));
                if (yyjson_arr_size(item) >= 3 && yyjson_is_num(yyjson_arr_get(item, 2))) {
                    e.lift_y = yyjson_get_num(yyjson_arr_get(item, 2));
                }
                if (yyjson_arr_size(item) >= 4) {
                    yyjson_val* mode_v = yyjson_arr_get(item, 3);
                    if (yyjson_is_int(mode_v)) {
                        e.hold_frames = static_cast<int>(yyjson_get_sint(mode_v));
                    } else if (yyjson_is_str(mode_v)) {
                        const std::string_view ms(yyjson_get_str(mode_v), yyjson_get_len(mode_v));
                        if (ms == "rush") e.hold_frames = -1;
                        else if (ms == "precision") e.hold_frames = -2;
                        else if (ms.rfind("push:", 0) == 0) {
                            try { e.hold_frames = std::stoi(std::string(ms.substr(5))); } catch (...) { e.hold_frames = 180; }
                        } else if (ms.rfind("wait:", 0) == 0) {
                            e.hold_frames = -3;
                        }
                    }
                }
                opts.route_points.push_back(e);
            }
        }
    }

    if (auto tr = args.get("--trace"); tr.has_value()) {
        const auto rows = btk::verify::read_trace_csv(std::filesystem::path(*tr));
        for (std::size_t i = 0; i < rows.size(); ++i) {
            double spd = 0.0;
            if (i > 0) spd = btk::core::v_len(btk::core::v_sub(rows[i].pos, rows[i - 1].pos));
            opts.trace_samples.push_back(btk::view::TraceSample{rows[i].frame, rows[i].pos, spd});
        }
    }

    auto res = btk::view::render_map_view_sheet(scene, opts);
    res.image.write_png(out_png);

    if (args.has_flag("--json")) {
        btk::core::JsonMutDoc doc;
        yyjson_mut_val* root = yyjson_mut_obj(doc.get());
        yyjson_mut_doc_set_root(doc.get(), root);
        auto os = out_png.string();
        yyjson_mut_obj_add_strcpy(doc.get(), root, "output", os.c_str());
        yyjson_mut_obj_add_int(doc.get(), root, "width", res.image.width());
        yyjson_mut_obj_add_int(doc.get(), root, "height", res.image.height());
        yyjson_mut_obj_add_uint(doc.get(), root, "panels", res.panel_count);
        std::cout << doc.dump(true) << "\n";
    } else {
        std::cout << out_png.string() << "\n";
    }
    return 0;
}

int cmd_verify_scenarios(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json"}, {{"-o", "--out"}});
    const std::filesystem::path source_dir = args.require_positional(0, "source_dir");
    const std::filesystem::path suite_json = args.require_positional(1, "suite.json");
    const auto out_dir = std::filesystem::absolute(args.require_value("--out"));
    const auto game = resolve_game(args);
    if (!game.has_value()) throw std::runtime_error("verify-scenarios requires --game or $BALLANCE");
    auto nmo = resolve_nmo(args);

    auto rep = btk::verify::run_scenario_suite(
        source_dir, suite_json, out_dir, nmo, *game, args.get("--scenario"));
    if (args.has_flag("--json")) {
        std::cout << rep.to_json(true) << "\n";
    } else {
        for (const auto& c : rep.scenarios) {
            std::cout << c.id << ": " << c.status << " (expected " << c.expected << ")\n";
        }
        std::cout << "report: " << rep.report_path.string() << "\n";
    }
    return rep.status == "passed" ? 0 : 1;
}

int cmd_verify_shortcuts(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json"}, {{"-o", "--out"}});
    const std::filesystem::path source_dir = args.require_positional(0, "source_dir");
    const std::filesystem::path sc_json = args.require_positional(1, "shortcuts.json");
    const auto out_dir = std::filesystem::absolute(args.require_value("--out"));
    const auto game = resolve_game(args);
    if (!game.has_value()) throw std::runtime_error("verify-shortcuts requires --game or $BALLANCE");
    auto nmo = resolve_nmo(args);

    auto rep = btk::verify::run_shortcut_suite(source_dir, sc_json, out_dir, nmo, *game);
    if (args.has_flag("--json")) {
        std::cout << rep.to_json(true) << "\n";
    } else {
        for (const auto& p : rep.profiles) {
            std::cout << p.id << ": " << p.status << ", saved " << p.saved_frames << " frames\n";
        }
        std::cout << "report: " << rep.report_path.string() << "\n";
    }
    return rep.status == "passed" ? 0 : 1;
}

int cmd_verify_native_motion(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--recovery", "--json"}, {{"-o", "--out"}});
    const auto game = resolve_game(args);
    if (!game.has_value()) throw std::runtime_error("verify-native-motion requires --game or $BALLANCE");
    const auto out_dir = std::filesystem::absolute(args.require_value("--out"));
    const int frames = args.get_int("--frames", 1600);
    if (frames < 1) throw std::invalid_argument("--frames must be positive");
    const bool recovery = args.has_flag("--recovery");

    std::vector<std::string> resources;
    if (auto rs = args.get("--resources"); rs.has_value()) resources = split_csv(*rs);
    if (recovery && (resources.size() != 1 || resources[0] != "Plates")) {
        throw std::invalid_argument("--recovery requires --resources Plates");
    }

    auto nmo = resolve_nmo(args);
    auto rep = btk::verify::run_native_motion_probes(*game, out_dir, nmo, resources, frames, recovery);
    if (args.has_flag("--json")) {
        std::cout << rep.to_json(true) << "\n";
    } else {
        for (const auto& p : rep.probes) {
            std::cout << p.resource << " " << p.status << " (" << p.displaced_bodies.size()
                      << " displaced bodies)" << (p.error.empty() ? "" : (" error=" + p.error)) << "\n";
        }
        std::cout << "report: " << rep.report_path.string() << "\n";
    }
    return rep.status == "passed" ? 0 : 1;
}

int cmd_verify_pool_search(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json"}, {{"-o", "--out"}, {"--output", "--out"}});
    const auto game = resolve_game(args);
    if (!game.has_value()) throw std::runtime_error("verify-pool-search requires --game or $BALLANCE");
    const std::filesystem::path out_json = args.require_value("--out");
    const auto level = resolve_level(args.get_or("--level", "1"), game);
    auto nmo = resolve_nmo(args);

    btk::verify::PoolSearchVerifyOptions opts;
    opts.sector = args.get_int("--sector", 1);
    opts.seed = args.get_int("--seed", 1);
    opts.tries = args.get_int("--tries", 3000);
    opts.cache = args.get_int("--cache", 2);
    if (auto ws = args.get("--workers"); ws.has_value()) {
        opts.workers = split_int_csv(*ws);
        for (const auto& w : args.positionals) {
            if (w.empty() || w.find_first_not_of("0123456789") != std::string::npos) throw std::invalid_argument("invalid worker count");
            opts.workers.push_back(std::stoi(w));
        }
    } else if (!args.positionals.empty()) throw std::invalid_argument("unexpected positional arguments");
    if (args.has_value("--turn")) opts.turn = args.get_int("--turn", 3);
    opts.start_ball = args.get_or(
        "--ball",
        level.official_level.has_value()
            ? btk::runtime::retail_start_ball(*level.official_level)
            : std::string("Wood"));
    if (opts.sector < 1 || opts.seed < 1 || opts.tries < 1 || opts.cache < 1) {
        throw std::invalid_argument("sector, seed, tries and cache must be positive");
    }
    for (int w : opts.workers) {
        if (w < 1 || w > 32) throw std::invalid_argument("--workers entries must be in 1..32");
    }
    if (!args.has_flag("--json")) {
        opts.log = [](const std::string& line) { std::cout << line << "\n" << std::flush; };
    }

    auto rep = btk::verify::run_pool_search_verification(nmo, *game, level.path, out_json, opts);
    if (args.has_flag("--json")) {
        std::cout << rep.to_json(true) << "\n";
    } else {
        std::cout << "pool-search: " << (rep.passed ? "PASSED" : "FAILED")
                  << " (reversals=" << rep.completion_reversals.size() << ", out=" << out_json.string() << ")\n";
        if (!rep.error.empty()) std::cerr << "error: " << rep.error << "\n";
    }
    return rep.passed ? 0 : 1;
}

} // namespace

void register_specialized_commands(std::vector<CommandSpec>& out) {
    out.push_back(CommandSpec{
        "records",
        "Display replayed SR times and HR scores for all 13 retail levels",
        "ballance records --work DIR [--json]",
        {"--work", "--json"},
        cmd_records,
    });
    out.push_back(CommandSpec{
        "seek",
        "Seek a route. --mode sr minimizes active time, hr maximizes score. Use --full-rewards with hr to require all pickups and refine a complete route. Records go to WORK/MODE/LEVEL.",
        "ballance seek <level|1..13> --game DIR --work DIR [--mode sr|hr|frames] [--full-rewards] [--route-in FILE] [--ball Wood] [--tries 20000] [--first 1] [--last N] [--book PATH] [--on] [--quick] [--speedrun] [--again 1] [--seeds 3] [--refine N] [--beam N] [--multiscale] [--no-diagonal] [--sector-beam 3] [--best] [--route] [-w N] [--turn N] [--at-once N] [--nmo PATH] [--json]",
        {"--mode", "--full-rewards", "--route-in", "--pipeline", "--no-pipeline", "--backend", "--diagonal", "--game", "--work", "--ball", "--tries", "--first", "--last", "--book", "--on", "--quick", "--speedrun", "--again", "--seeds", "--refine", "--beam", "--multiscale", "--no-diagonal", "--sector-beam", "--best", "--route", "-w", "--workers", "--turn", "--at-once", "--nmo", "--json", "--quiet"},
        cmd_seek,
    });
    out.push_back(CommandSpec{
        "autopilot",
        "Compute --steer waypoints from a JSON plan or default checkpoint-to-balloon route",
        "ballance autopilot <level|1..13> [plan.json] [--plan FILE] [-o route.txt] [--game DIR] [--nmo PATH] [--json]",
        {"--plan", "-o", "--out", "--game", "--nmo", "--json"},
        cmd_autopilot,
    });
    out.push_back(CommandSpec{
        "explore",
        "Explore a level sector-by-sector via terrain patches, gap links, and headless trials",
        "ballance explore <level|1..13> --game DIR --work DIR [--sectors 1,3] [--workers 12] [--ball Wood] [--nmo PATH] [--json]",
        {"--game", "--work", "--sectors", "-w", "--workers", "--ball", "--nmo", "--json"},
        cmd_explore,
    });
    out.push_back(CommandSpec{
        "learn",
        "Train a camera-local Actor-Critic policy along route.ctl via behavior cloning and PPO",
        "ballance learn --model player.pt --convert-model player.btknet\n  ballance learn <level|1..13> --game DIR --route WORK/route.ctl --work DIR [--minutes 60] [--workers 4] [--games 4] [--hidden 128] [--model PATH] [--bc-epochs 5] [--eval-episodes 3] [--max-lessons N] [--nmo PATH] [--json]",
        {"--game", "--route", "--work", "--ball", "--minutes", "-w", "--workers", "--games", "--hidden", "--model", "--convert-model", "--bc-epochs", "--eval-episodes", "--max-lessons", "--nmo", "--json"},
        cmd_learn,
    });
    out.push_back(CommandSpec{
        "view",
        "Render a multi-panel orthographic level contact sheet (top, front, side, iso, custom view) with overlays and legend",
        "ballance view <source> -o view.png [--box X0,X1,Z0,Z1] [--around NAME[:R]] [--heights Y0,Y1] [--views top,front,side,iso] [--yaw 30] [--pitch 40] [--scale 8] [--route route_points.json] [--trace steer.csv] [--game DIR] [--nmo PATH] [--json]",
        {"-o", "--out", "--box", "--around", "--reach", "--heights", "--views", "--yaw", "--pitch", "--scale", "--route", "--trace", "--game", "--nmo", "--json"},
        cmd_view,
    });
    out.push_back(CommandSpec{
        "verify-scenarios",
        "Replay an authored local gameplay scenario suite against a built level project",
        "ballance verify-scenarios <source_dir> <suite.json> -o <out_dir> [--scenario ID] --game DIR [--nmo PATH] [--json]",
        {"-o", "--out", "--scenario", "--game", "--nmo", "--json"},
        cmd_verify_scenarios,
    });
    out.push_back(CommandSpec{
        "verify-shortcuts",
        "Verify same-sector speedrun cuts and measure frame savings against the normal route",
        "ballance verify-shortcuts <source_dir> <shortcuts.json> -o <out_dir> --game DIR [--nmo PATH] [--json]",
        {"-o", "--out", "--game", "--nmo", "--json"},
        cmd_verify_shortcuts,
    });
    out.push_back(CommandSpec{
        "verify-native-motion",
        "Probe the 7 native mechanisms (Pusher, Lift, Swing, Flaps, Plates, Seesaw, StoneBox) in byte-identical retail copies",
        "ballance verify-native-motion -o <out_dir> [--resources Pusher,Lift,...] [--frames 1600] [--recovery] --game DIR [--nmo PATH] [--json]",
        {"-o", "--out", "--resources", "--frames", "--recovery", "--game", "--nmo", "--json"},
        cmd_verify_native_motion,
    });
    out.push_back(CommandSpec{
        "verify-pool-search",
        "Verify checkpoint-pool search determinism across worker widths (1, 4, 8) with completion-order reversals and replay",
        "ballance verify-pool-search -o <report.json> [--level 1] [--sector 1] [--seed 1] [--tries 3000] [--cache 2] [--workers 1,4,8] [--turn N] --game DIR [--nmo PATH] [--json]",
        {"-o", "--out", "--output", "--level", "--sector", "--seed", "--tries", "--cache", "--workers", "--turn", "--ball", "--game", "--nmo", "--json"},
        cmd_verify_pool_search,
    });
}

} // namespace btk::cli
