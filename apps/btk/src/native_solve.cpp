#include "native_solve.hpp"
#include "btk/verify/movie.hpp"
#include "btk/verify/native_evidence.hpp"
#include "btk/core/process.hpp"
#include "btk/core/project.hpp"
#include <set>
#include <algorithm>

namespace btk::cli {
namespace fs = std::filesystem;
namespace {
void targets(const fs::path& folder, const fs::path& physics, const verify::ClientPlayback& tape,
             int opening) {
    auto trace = folder / "player.csv";
    verify::extract_ball_trace_csv(physics, trace, opening);
    auto poses = verify::read_trace_csv(trace);
    if (poses.empty() || poses.front().frame != opening || poses.back().frame != opening + tape.last - 1)
        throw std::runtime_error("incomplete autoplay trajectory");
    core::JsonMutDoc target;
    auto d = target.get();
    auto root = yyjson_mut_obj(d);
    yyjson_mut_doc_set_root(d, root);
    yyjson_mut_obj_add_str(d, root, "format", "btk.tas.targets.v1");
    yyjson_mut_obj_add_strcpy(d, root, "map_sha256", tape.map_digest.c_str());
    yyjson_mut_obj_add_int(d, root, "first", 1);
    auto points = yyjson_mut_obj_add_arr(d, root, "xz");
    // Hold the previous centre while no player body exists during a transformation.
    size_t idx = 0;
    auto end = tape.last + 30;
    for (int f = 0; f < end; ++f) {
        while (idx + 1 < poses.size() && poses[idx + 1].frame <= f + opening)
            ++idx;
        auto p = yyjson_mut_arr_add_arr(d, points);
        yyjson_mut_arr_add_real(d, p, poses[idx].pos.x);
        yyjson_mut_arr_add_real(d, p, poses[idx].pos.z);
    }
    core::write_text_atomic(folder / "targets.json", target.dump());
    auto padded = tape;
    padded.last = end;
    core::write_text_atomic(folder / "seed.json",
                            verify::input_movie(padded, tape.tape.substr(9) + std::string(30, 0)));
}
} // namespace
bool native_solve(const ParsedArgs& args, const autoplay::SolverConfig& cfg, const autoplay::Solution& sol,
                  const verify::Objectives& goals, int opening, int checkpoints, yyjson_mut_doc* doc,
                  yyjson_mut_val* root, const verify::RouteAudit& audit, bool& review) {
    auto folder = fs::absolute(args.require_value("--native-capture"));
    auto movie = fs::absolute(args.require_value("--movie-out"));
    auto level = fs::absolute(sol.level_nmo);
    auto digest = core::sha256_file(level);
    auto tape = verify::prepare_playback(movie, digest);
    if (!fs::create_directories(folder))
        throw std::invalid_argument("native evidence directory must be new");
    auto report = yyjson_mut_obj_add_obj(doc, root, "native");
    yyjson_mut_obj_add_strcpy(doc, report, "capture", folder.string().c_str());
    yyjson_mut_obj_add_str(doc, report, "runtime", "Ballanced + BML+");
    yyjson_mut_obj_add_bool(doc, report, "rerecorded", args.has_flag("--native-rerecord"));
    yyjson_mut_obj_add_strcpy(doc, report, "map_sha256", digest.c_str());
    const int launches = args.get_int("--native-runs", 1);
    yyjson_mut_obj_add_int(doc, report, "requested", launches);
    auto run = [&](const fs::path& input, int index, yyjson_mut_val* attempt) {
        bool assisted = index == 0;
        auto dir = folder / (assisted ? "record" : "keys");
        if (!assisted && launches > 1) dir /= std::to_string(index);
        std::vector<std::string> call{cli_executable, "verify",
                                      "client",       level.string(),
                                      "--nmo",        cfg.nmo.executable(),
                                      "--game",       cfg.game.string(),
                                      "--ballanced",  args.require_value("--ballanced"),
                                      "--capture",    dir.string(),
                                      "--replay",     input.string(),
                                      "--json"};
        if (assisted)
            call.insert(call.end(), {"--guide", (folder / "targets.json").string(), "--rerecord-from", "2",
                                     "--frames", "1"});
        std::set<std::string> watch;
        for (auto* group : {&goals, &audit.required, &audit.forbidden})
            for (const auto& g : *group)
                if (g.box_name) watch.insert(*g.box_name);
        for (auto& name : watch)
            call.insert(call.end(), {"--watch", name});
        auto res = core::run_process(call);
        if (res.stdout_text.empty()) throw std::runtime_error("native player: " + res.stderr_text);
        auto result = core::JsonDoc::parse(res.stdout_text);
        auto r = result.root();
        auto summary = yyjson_mut_obj_add_obj(doc, attempt, assisted ? "record" : "keys");
        for (auto key : {"last", "status", "inputs_match", "observed", "checkpoints", "native_finish",
                         "fell", "playback", "tape_sha256"}) {
            if (auto v = yyjson_obj_get(r, key))
                yyjson_mut_obj_add_val(doc, summary, key, yyjson_val_mut_copy(doc, v));
        }
        auto expected = verify::prepare_playback(input, digest);
        if (index > 1 && fs::exists(folder / "keys/1/motion.csv") && fs::exists(dir / "motion.csv")) {
            int drift =
                verify::compare_motion(folder / "keys/1/motion.csv", dir / "motion.csv", 1, expected.last);
            yyjson_mut_obj_add_int(doc, attempt, "first_motion_difference", drift);
            if (drift) review = true;
        }
        if (core::json_str(r, "map_sha256") != digest ||
            core::json_str(r, "platform") != "Ballanced + BML+" ||
            core::json_str(r, "playback") != (assisted ? "assisted" : "keys") ||
            core::json_bool(r, "fell") != false || core::json_int(r, "last") != expected.last ||
            core::json_int(r, "observed") != expected.last ||
            core::json_int(r, "checkpoints") != checkpoints || core::json_bool(r, "native_finish") != true)
            return false;
        if (assisted) return res.exit_code == 3 && fs::exists(dir / "movie.json");
        if (res.exit_code != 0 || core::json_bool(r, "inputs_match") != true ||
            core::json_str(r, "tape_sha256") != core::sha256_text(expected.tape))
            return false;
        auto ticks = verify::native_checkpoints(dir / "replay.log", checkpoints);
        auto visits = verify::scan_visits(goals, dir / "motion.csv", 1, expected.last, ticks);
        auto times = yyjson_mut_obj_add_arr(doc, attempt, "visits");
        for (size_t i = 0; i < goals.size(); ++i) {
            auto entry = yyjson_mut_arr_add_obj(doc, times);
            yyjson_mut_obj_add_strcpy(doc, entry, "id", goals[i].subgoal_id.c_str());
            yyjson_mut_obj_add_int(doc, entry, "frame", visits.frames[i]);
        }
        if (!audit.empty()) {
            auto checks = yyjson_mut_obj_add_obj(doc, attempt, "audit");
            if (verify::audit_visits(audit, dir / "motion.csv", 1, expected.last, ticks, doc, checks) !=
                "matched")
                review = true;
        }
        return visits.complete();
    };
    if (args.has_flag("--native-rerecord")) {
        targets(folder, cfg.work / "verified-physics.csv", tape, opening);
        if (!run(folder / "seed.json", 0, report)) return false;
        movie = folder / "record/movie.json";
    }
    auto runs = yyjson_mut_obj_add_arr(doc, report, "runs");
    yyjson_mut_obj_add_strcpy(doc, report, "replayed_movie", movie.string().c_str());
    int passed = 0;
    for (int i = 1; i <= launches; ++i) {
        auto attempt = yyjson_mut_arr_add_obj(doc, runs);
        yyjson_mut_obj_add_int(doc, attempt, "launch", i);
        bool ok = run(movie, i, attempt);
        yyjson_mut_obj_add_bool(doc, attempt, "verified", ok);
        if (ok) ++passed;
    }
    yyjson_mut_obj_add_int(doc, report, "passed", passed);
    if (launches == 10) {
        auto stability = verify::verify_stability(folder / "keys");
        core::write_text_atomic(folder / "stability.json", stability.json);
        yyjson_mut_obj_add_strcpy(doc, report, "stability", stability.status.c_str());
        if (stability.status != "passed") review = true;
    }
    return passed == launches;
}
} // namespace btk::cli

namespace btk::cli {
std::string hunt_skips(const ParsedArgs& args, const autoplay::SolverConfig& cfg, const fs::path& level,
                       const std::string& required, const std::optional<std::string>& forbidden,
                       const fs::path& folder, yyjson_mut_doc* doc, yyjson_mut_val* root) {
    if (!fs::create_directories(folder)) throw std::invalid_argument("free solve directory must be new");
    // Start a separate sector search without forcing the required route. Keep its
    // own map-bound, independently verified inputs even if a policy check fails.
    std::vector<std::string> call{cli_executable,
                                  "tas",
                                  "solve",
                                  fs::absolute(level).string(),
                                  "--quick",
                                  "--workers",
                                  std::to_string(cfg.workers),
                                  "--nmo",
                                  cfg.nmo.executable(),
                                  "--game",
                                  cfg.game.string(),
                                  "--work",
                                  (folder / "work").string(),
                                  "--audit",
                                  required,
                                  "--route-out",
                                  (folder / "route.json").string(),
                                  "--movie-out",
                                  (folder / "movie.json").string(),
                                  "--trace-csv",
                                  (folder / "trace.csv").string(),
                                  "--json"};
    if (forbidden) call.insert(call.end(), {"--forbid", *forbidden});
    // Test the free tape itself. Guidance would generate new inputs and
    // could erase the bypass we are trying to reproduce.
    const bool native = args.has_value("--native-capture");
    if (native) {
        call.insert(call.end(), {"--native-capture", (folder / "native").string(),
                                 "--ballanced", args.require_value("--ballanced"),
                                 "--native-runs", args.get_or("--native-runs", "1")});
    }
    auto res = core::run_process(call);
    if (res.stdout_text.empty()) throw std::runtime_error("free solve: " + res.stderr_text);
    auto json = core::JsonDoc::parse(res.stdout_text);
    core::write_text_atomic(folder / "summary.json", res.stdout_text);
    auto out = yyjson_mut_obj_add_obj(doc, root, "free_route");
    yyjson_mut_obj_add_strcpy(doc, out, "directory", folder.string().c_str());
    yyjson_mut_obj_add_str(doc, out, "runtime", "libnmo");
    auto r = json.root();
    const char* verdict = native ? "inconclusive" : "not_tested";
    if (auto evidence = yyjson_obj_get(r, "native"); native && evidence) {
        yyjson_mut_obj_add_val(doc, out, "native", yyjson_val_mut_copy(doc, evidence));
        auto runs = yyjson_obj_get(evidence, "runs");
        bool matched = core::json_bool(r, "native_verified") == true && yyjson_arr_size(runs) > 0;
        size_t i, count;
        yyjson_val* run;
        yyjson_arr_foreach(runs, i, count, run) {
            auto check = yyjson_obj_get(run, "audit");
            auto status = check ? core::json_str(check, "status").value_or("inconclusive") : "inconclusive";
            if (core::json_bool(run, "verified") == true && status == "counterexample")
                verdict = "counterexample";
            if (status != "matched" || core::json_int(run, "first_motion_difference").value_or(0) != 0)
                matched = false;
        }
        if (matched) verdict = "matched";
    }
    yyjson_mut_obj_add_str(doc, out, "native_status", verdict);
    // A native failure must not discard a separately verified simulation.
    if ((res.exit_code != 0 && res.exit_code != 3 && !(native && res.exit_code == 1)) || core::json_bool(r, "level_finished") != true ||
        core::json_bool(r, "arrows_verified") != true || core::json_bool(r, "replay_ok") != true ||
        core::json_int(r, "replay_deaths") != 0)
        return "inconclusive";
    auto tape = verify::prepare_playback(folder / "movie.json", core::sha256_file(level));
    yyjson_mut_obj_add_int(doc, out, "ticks", tape.last);
    yyjson_mut_obj_add_strcpy(doc, out, "tape_sha256", core::sha256_text(tape.tape).c_str());
    auto audit = yyjson_obj_get(r, "ivp_audit");
    if (!audit) return "inconclusive";
    yyjson_mut_obj_add_val(doc, out, "ivp_audit", yyjson_val_mut_copy(doc, audit));
    if (native && std::string_view(verdict) != "matched") return verdict;
    return std::string(core::json_str(audit, "status").value_or("inconclusive"));
}
} // namespace btk::cli
