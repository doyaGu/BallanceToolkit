#include "btk/verify/suites.hpp"
#include "btk/extract/release.hpp"
#include "btk/verify/report.hpp"

#include "btk/autoplay/actions.hpp"
#include "btk/autoplay/pool.hpp"
#include "btk/autoplay/solve.hpp"
#include "btk/core/json_util.hpp"
#include "btk/core/project.hpp"
#include "btk/extract/check.hpp"
#include "btk/extract/scene.hpp"
#include "btk/runtime/control.hpp"
#include "btk/verify/camera_occlusion.hpp"
#include "btk/verify/geometry.hpp"
#include "btk/verify/shadow_render.hpp"

#include <sstream>

namespace btk::verify {

namespace {

// Deterministic SplitMix64 PRNG for reproducible anti-cheese fuzzing.
struct SplitMix64 {
    uint64_t state = 0;
    explicit SplitMix64(uint64_t seed) noexcept : state(seed) {}
    uint64_t next() noexcept {
        uint64_t z = (state += 0x9e3779b97f4a7c15ull);
        z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ull;
        z = (z ^ (z >> 27)) * 0x94d049bb133111ebull;
        return z ^ (z >> 31);
    }
};

} // namespace

FuzzReport fuzz_anti_cheese(
    const btk::core::Nmo& nmo,
    const std::filesystem::path& game,
    const std::filesystem::path& level_nmo,
    const std::filesystem::path& work_dir,
    const FuzzOptions& opts) {
    FuzzReport rep;
    rep.seed = opts.seed;
    SplitMix64 rng(opts.seed);

    std::filesystem::create_directories(work_dir);
    auto root = btk::autoplay::PoolSim::start(
        nmo, game, level_nmo, work_dir / "fuzz_pool", opts.sector, opts.ball, opts.workers);
    try {
        root->rebase();
        std::vector<std::vector<std::string>> seqs;
        seqs.reserve(static_cast<std::size_t>(opts.trials));
        for (int t = 0; t < opts.trials; ++t) {
            std::vector<std::string> cmds;
            cmds.reserve(static_cast<std::size_t>(opts.steps_per_trial + 1));
            if (!opts.route_points.empty() && (t % 2 == 1)) {
                // Perturb from a point along the nominal route before random exploration
                const std::size_t prefix_len = std::max<std::size_t>(
                    1, static_cast<std::size_t>(rng.next() % opts.route_points.size()));
                std::ostringstream steer;
                for (std::size_t p = 0; p < prefix_len; ++p) {
                    if (p > 0) steer << ";";
                    steer << opts.route_points[p].x << "," << opts.route_points[p].z;
                }
                cmds.push_back("steer " + std::to_string(opts.hold_frames * 6) + " " + steer.str());
            }
            for (int s = 0; s < opts.steps_per_trial; ++s) {
                const int key = btk::autoplay::kActionKeys[rng.next() % btk::autoplay::kActionKeys.size()];
                cmds.push_back("step " + std::to_string(opts.hold_frames) + " " + std::to_string(key));
            }
            seqs.push_back(std::move(cmds));
        }

        std::vector<btk::autoplay::SimPool::ProbeCommandsRequest> reqs;
        reqs.reserve(seqs.size());
        for (const auto& seq : seqs) {
            reqs.push_back(btk::autoplay::SimPool::ProbeCommandsRequest{root, seq});
        }
        const auto states = root->pool()->probe_commands_many(reqs, false);
        rep.trials_run = static_cast<int>(states.size());

        for (std::size_t i = 0; i < states.size(); ++i) {
            const auto& st = states[i];
            if (st.finished && st.deaths == 0 && st.checkpoints < opts.expected_checkpoints) {
                const auto replay = btk::runtime::replay_control_commands(
                    nmo, game, level_nmo, seqs[i], opts.sector, opts.ball, false);
                const bool confirmed = replay.final_state.finished &&
                                       replay.final_state.deaths == 0 &&
                                       replay.final_state.checkpoints < opts.expected_checkpoints;
                rep.cheese_witnesses.push_back(FuzzWitness{
                    static_cast<int>(i), st.frame, st.checkpoints, confirmed, seqs[i]});
            }
        }
        root->close();
    } catch (...) {
        root->close();
        throw;
    }

    bool any_confirmed = false;
    for (const auto& w : rep.cheese_witnesses) {
        if (w.replay_confirmed) { any_confirmed = true; break; }
    }
    rep.status = any_confirmed ? "failed" : "passed";
    return rep;
}

std::string FuzzReport::to_json(bool pretty) const {
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_strcpy(doc.get(), root, "status", status.c_str());
    yyjson_mut_obj_add_uint(doc.get(), root, "seed", seed);
    yyjson_mut_obj_add_int(doc.get(), root, "trials_run", trials_run);
    yyjson_mut_obj_add_uint(doc.get(), root, "witness_count", cheese_witnesses.size());
    return doc.dump(pretty);
}

SemanticSolveReport solve_semantic_plan(
    const btk::core::Nmo& nmo,
    const std::filesystem::path& game,
    const std::filesystem::path& level_nmo,
    const std::filesystem::path& work_dir,
    const btk::autoplay::GoalPlan& plan,
    int sector,
    std::string_view ball,
    int workers) {
    plan.validate();
    SemanticSolveReport rep;
    std::filesystem::create_directories(work_dir);
    auto cur_sim = btk::autoplay::PoolSim::start(
        nmo, game, level_nmo, work_dir / "semantic_pool", sector, ball, workers);
    try {
        auto goals = plan.goals;
        btk::autoplay::bind_checkpoints(goals, cur_sim->state(), sector);
        (void)btk::autoplay::bind_goals(goals, cur_sim->state(), sector);
        btk::autoplay::TerrainPlanner planner(
            [&]() { return btk::extract::load_scene(level_nmo, nmo, true); });

        for (const auto& sg : goals) {
            const int max_frames = plan.max_frames.value_or(cur_sim->state().frame + 3600);
            auto res = btk::autoplay::search_goal(
                cur_sim, sg, workers, plan.node_budget, max_frames,
                plan.step_frames, &planner, plan.beam_width);
            rep.total_nodes += res.nodes_used;
            if (!res.win_sim) {
                rep.failed_subgoal_id = sg.subgoal_id;
                cur_sim->close();
                return rep;
            }
            rep.commands.insert(rep.commands.end(), res.win_commands.begin(), res.win_commands.end());
            if (res.win_sim != cur_sim) {
                cur_sim->close();
                cur_sim = std::move(res.win_sim);
            }
            rep.final_frame = cur_sim->state().frame;
            (void)btk::autoplay::bind_goals(goals, cur_sim->state(), sg.sector);
        }
        cur_sim->close();
        rep.passed = true;

        const auto replay = btk::runtime::replay_control_commands(
            nmo, game, level_nmo, rep.commands, sector, ball, true);
        rep.replay_confirmed = (replay.final_state.deaths == 0 &&
                                replay.final_state.frame == rep.final_frame);
        return rep;
    } catch (...) {
        if (cur_sim && !cur_sim->closed()) cur_sim->close();
        throw;
    }
}

std::string SemanticSolveReport::to_json(bool pretty) const {
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_bool(doc.get(), root, "passed", passed);
    yyjson_mut_obj_add_bool(doc.get(), root, "replay_confirmed", replay_confirmed);
    yyjson_mut_obj_add_int(doc.get(), root, "total_nodes", total_nodes);
    yyjson_mut_obj_add_int(doc.get(), root, "final_frame", final_frame);
    yyjson_mut_obj_add_uint(doc.get(), root, "commands", commands.size());
    if (!failed_subgoal_id.empty()) {
        yyjson_mut_obj_add_strcpy(doc.get(), root, "failed_subgoal_id", failed_subgoal_id.c_str());
    }
    return doc.dump(pretty);
}

VerificationReport verify_level(
    const std::filesystem::path& level_nmo,
    const VerifyLevelOptions& opts) {
    VerificationReport rep;
    rep.source = level_nmo.string();

    if (std::filesystem::is_directory(level_nmo)) {
        const auto insp = btk::core::inspect_project(level_nmo);
        rep.gates.push_back(VerifyGateResult{
            "build",
            insp.status,
            insp.status == "passed" ? "project build record verified" : insp.reason,
        });
        const auto res = check_resources(level_nmo, opts.game);
        rep.gates.push_back(VerifyGateResult{
            "resources",
            res.status,
            std::to_string(res.instance_count) + " instances, " + std::to_string(res.findings.size()) + " findings",
        });
    } else if (std::filesystem::is_regular_file(level_nmo)) {
        const auto chk = btk::extract::check_level(level_nmo, opts.nmo);
        const auto sum = chk.to_summary();
        rep.gates.push_back(VerifyGateResult{
            "level",
            sum.errors == 0 && (!opts.strict || sum.warnings == 0) ? "passed" : "failed",
            std::to_string(sum.errors) + " errors, " + std::to_string(sum.warnings) + " warnings",
        });
    }

    auto scene = btk::extract::load_scene(level_nmo, opts.nmo, true);
    rep.gates.push_back(VerifyGateResult{
        "scene_load",
        scene.empty() ? "failed" : "passed",
        std::to_string(scene.size()) + " objects extracted",
    });

    const auto geom_rep = check_geometry(scene, opts.strict);
    rep.gates.push_back(VerifyGateResult{
        "geometry",
        geom_rep.status,
        std::to_string(geom_rep.findings.size()) + " geometry finding(s)",
    });

    const auto shadow_rep = verify_shadow_geometry(scene);
    rep.gates.push_back(VerifyGateResult{
        "shadow_geometry",
        shadow_rep.status,
        std::to_string(shadow_rep.shadow_objects) + " shadow receivers, " +
        std::to_string(shadow_rep.findings.size()) + " findings",
    });

    CameraOcclusion4WayOptions cam_opts;
    cam_opts.strict = opts.strict;
    const auto cam_rep = analyze_camera_occlusion_4way(scene, sample_camera_path(opts.route_points, 2.5), cam_opts);
    rep.gates.push_back(VerifyGateResult{
        "camera_occlusion",
        cam_rep.status,
        std::to_string(cam_rep.samples_tested) + " samples, " +
        std::to_string(cam_rep.blind_spots) + " blind spots, " +
        std::to_string(cam_rep.forced_switches) + " forced switches",
    });

    if (opts.run_play && !opts.game) throw std::invalid_argument("--play requires --game");
    const bool has_waypoints = !opts.route_points.empty() ||
        (std::filesystem::is_directory(level_nmo) &&
         std::filesystem::is_regular_file(level_nmo / "route_points.json"));
    if (opts.run_play && opts.game && opts.play_frames > 0 && has_waypoints) {
        const auto dir = std::filesystem::absolute(opts.work_dir / "play");
        std::filesystem::create_directories(dir);
        if (std::filesystem::is_directory(level_nmo)) {
            btk::extract::pack_release(level_nmo, dir / "Level_01.NMO", opts.nmo);
            for (const auto* f : {"route_points.json", "route_sectors.json"}) {
                if (std::filesystem::is_regular_file(level_nmo / f))
                    std::filesystem::copy_file(level_nmo / f, dir / f, std::filesystem::copy_options::overwrite_existing);
            }
        } else {
            std::filesystem::copy_file(level_nmo, dir / "Level_01.NMO", std::filesystem::copy_options::overwrite_existing);
        }
        if (!opts.route_points.empty()) {
            std::ostringstream points;
            points << "[";
            for (std::size_t i = 0; i < opts.route_points.size(); ++i) {
                const auto& p = opts.route_points[i];
                points << (i ? ",[" : "[") << p.x << "," << p.z << "]";
            }
            points << "]";
            btk::core::write_text_atomic(dir / "route_points.json", points.str());
        }
        auto play = run_headless_play(dir, opts.play_frames, opts.nmo, *opts.game, opts.sector);
        const bool ok = play.finished_frame.has_value() && play.falls.empty();
        rep.gates.push_back({"play", ok ? "passed" : "failed", play.to_json(false)});
    } else if (opts.run_play && opts.game.has_value()) {
        btk::autoplay::SolverConfig scfg;
        scfg.nmo = opts.nmo;
        scfg.game = *opts.game;
        scfg.level_nmo = level_nmo;
        scfg.work = opts.work_dir / "verify_solve";
        std::filesystem::create_directories(scfg.work);
        scfg.workers = opts.workers;
        btk::autoplay::Solver solver(std::move(scfg));
        btk::autoplay::SolveOptions options;
        options.first = opts.sector;
        const auto sol = solver.solve(options);
        auto replay_st = solver.replay(sol, opts.sector);
        const bool ok = sol.finished && sol.matches_replay(replay_st);
        rep.gates.push_back(VerifyGateResult{
            "autoplay_solve",
            ok ? "passed" : "failed",
            "finished=" + std::string(sol.finished ? "true" : "false") +
            ", frame=" + std::to_string(sol.frame) +
            ", replay_deaths=" + std::to_string(replay_st.deaths),
        });
    } else {
        rep.gates.push_back(VerifyGateResult{"autoplay_solve", "skipped", "live play not requested"});
    }

    bool any_review = false;
    for (const auto& g : rep.gates) {
        if (g.status == "failed") { rep.status = "failed"; break; }
        if (g.status == "review" || g.status == "unavailable") any_review = true;
    }
    if (rep.status != "failed" && any_review) rep.status = "review";
    return rep;
}

std::string VerificationReport::to_json(bool pretty) const {
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_strcpy(doc.get(), root, "status", status.c_str());
    yyjson_mut_obj_add_strcpy(doc.get(), root, "source", source.c_str());
    yyjson_mut_val* ga = yyjson_mut_arr(doc.get());
    for (const auto& g : gates) {
        yyjson_mut_val* go = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_strcpy(doc.get(), go, "gate_id", g.gate_id.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), go, "status", g.status.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), go, "summary", g.summary.c_str());
        yyjson_mut_arr_append(ga, go);
    }
    yyjson_mut_obj_add_val(doc.get(), root, "gates", ga);
    return doc.dump(pretty);
}

std::string VerificationReport::to_text_summary() const {
    std::ostringstream os;
    os << "Verification [" << status << "] " << source << "\n";
    for (const auto& g : gates) {
        os << "  [" << g.status << "] " << g.gate_id << ": " << g.summary << "\n";
    }
    return os.str();
}

} // namespace btk::verify
