#include "btk/verify/specialized.hpp"
#include "scenario_actions.hpp"

#include "btk/core/process.hpp"
#include "btk/core/project.hpp"
#include "btk/extract/release.hpp"
#include "btk/runtime/harness.hpp"
#include "btk/verify/geometry.hpp"
#include "btk/verify/suites.hpp"
#include "btk/verify/traces.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <regex>
#include <set>
#include <sstream>

namespace btk::verify {
namespace {
namespace fs = std::filesystem;
using namespace btk::core;
using Sample = std::array<double, 4>;
constexpr std::array names{"entry_speed", "lateral_offset", "timing_frames", "phase_frames"};

double parameter(yyjson_val *v, int i) {
    constexpr Sample low{0, -10, -120, 0}, high{60, 10, 120, 1200};
    const double n = yyjson_get_num(v);
    if (!yyjson_is_num(v) || n < low[i] || n > high[i] || (i >= 2 && n != std::floor(n)))
        throw std::invalid_argument(std::string("invalid ") + names[i]);
    return n;
}

std::vector<Sample> grid(yyjson_val *spec) {
    auto *axes = yyjson_obj_get(spec, "axes");
    const auto mode = json_str(spec, "sampling").value_or("axes");
    if (yyjson_obj_size(axes) != 4 || (mode != "axes" && mode != "product"))
        throw std::invalid_argument("expected four axes and axes or product sampling");
    std::vector<Sample> result(1);
    for (int i = 0; i < 4; ++i) {
        auto *axis = yyjson_obj_get(axes, names[i]);
        if (!yyjson_arr_size(axis) || yyjson_arr_size(axis) > 16)
            throw std::invalid_argument("expected 1..16 values per axis");
        std::set<double> found;
        const auto before = mode == "product" ? result.size() : 1;
        if (before * yyjson_arr_size(axis) > 256) throw std::invalid_argument("grid exceeds 256 samples");
        for (std::size_t j = 0; j < yyjson_arr_size(axis); ++j) {
            const double n = parameter(yyjson_arr_get(axis, j), i);
            if (!found.insert(n).second) throw std::invalid_argument("duplicate axis value");
            if (n == 0) continue;
            for (std::size_t k = 0; k < before; ++k) {
                auto p = result[k];
                p[i] = n;
                result.push_back(p);
            }
        }
        if (!found.contains(0)) throw std::invalid_argument("each axis needs a zero control");
    }
    auto *combos = yyjson_obj_get(spec, "combinations");
    if (combos && (!yyjson_is_arr(combos) || yyjson_arr_size(combos) > 32))
        throw std::invalid_argument("expected at most 32 explicit combinations");
    for (std::size_t j = 0; j < yyjson_arr_size(combos); ++j) {
        auto *item = yyjson_arr_get(combos, j);
        Sample p{};
        std::size_t count = 0;
        for (int i = 0; i < 4; ++i)
            if (auto *v = yyjson_obj_get(item, names[i])) {
                p[i] = parameter(v, i);
                ++count;
            }
        if (!yyjson_is_obj(item) || count != yyjson_obj_size(item))
            throw std::invalid_argument("unknown perturbation");
        if (std::find(result.begin(), result.end(), p) == result.end()) result.push_back(p);
    }
    return result;
}

// Convert post-step physics poses to pre-input frame numbers.
void ball_trace(const fs::path &folder) {
    std::ifstream in(folder / "physics.csv");
    std::ofstream out(folder / "steer.csv");
    out << "frame,x,y,z,object_id,object_name\n";
    std::string line;
    int previous = -1;
    while (std::getline(in, line)) {
        if (line.find("\"Ball_") == std::string::npos) continue;
        std::istringstream row(line);
        std::array<std::string, 19> fields;
        for (auto &f : fields)
            if (!std::getline(row, f, ',')) throw std::runtime_error("short physics row");
        if (fields[2] != "\"Ball_Wood\"" && fields[2] != "\"Ball_Stone\"" && fields[2] != "\"Ball_Paper\"")
            continue;
        const int frame = std::stoi(fields[0]) + 1;
        if (frame <= previous) throw std::runtime_error("ambiguous active balls");
        previous = frame;
        out << frame << ',' << fields[15] << ',' << fields[16] << ',' << fields[17] << ',' << fields[1] << ','
            << fields[2] << '\n';
    }
    if (previous < 0 || !out) throw std::runtime_error("missing replay trace");
}

CompiledScenario landing_case(yyjson_val* route, yyjson_val* exp, const btk::route::RouteLayout& layout) {
    auto name = json_str(exp,"landing");
    yyjson_val* passage = nullptr;
    std::size_t i,n;
    yyjson_val* p;
    yyjson_arr_foreach(yyjson_obj_get(route,"passages"),i,n,p) {
        if (json_str(p,"id")!=name) continue;
        if (passage || json_str(p,"kind")!="landing") throw std::invalid_argument("invalid landing passage");
        passage=p;
    }
    if (!passage) throw std::invalid_argument("unknown landing passage");
    auto owner = std::string(json_str(passage,"owner").value_or(""));
    auto it=layout.entry_poses.find(owner);
    if (it==layout.entry_poses.end()) throw std::invalid_argument("unknown landing owner: "+owner);
    const auto& pose=it->second;
    CompiledScenario c;
    c.id=std::string(json_str(exp,"id").value());
    c.sector=pose.sector;
    c.origin=pose.position;
    c.ball=std::string(json_str(exp,"ball").value_or("Wood"));
    if (c.ball!="Wood" && c.ball!="Stone" && c.ball!="Paper") throw std::invalid_argument("invalid landing ball");
    c.start="probe";c.expect="complete";c.resolved=true;c.mechanism=owner;
    c.frames=2170+static_cast<int>(std::ceil(btk::runtime::harness_setup_ms(c.sector)/16.667));
    auto [dx,dz]=pose.heading;
    auto at=[&](double f,double right,double up){
        return Vec3d{c.origin.x+dx*f+dz*right,c.origin.y+up,c.origin.z+dz*f-dx*right};
    };
    c.spawn_world=at(-8,0,2);
    std::vector<Vec3d> path;
    yyjson_arr_foreach(yyjson_obj_get(passage,"points"),i,n,p) {
        if (yyjson_arr_size(p)!=3) throw std::invalid_argument("invalid passage point");
        auto value=[&](int k){
            auto v=yyjson_arr_get(p,k);
            if (!yyjson_is_num(v)) throw std::invalid_argument("invalid passage coordinate");
            return yyjson_get_num(v);
        };
        path.push_back(at(value(0),value(1),value(2)));
    }
    auto radius=json_num(passage,"landing_radius").value_or(0);
    auto width = json_num(passage, "half_width").value_or(0);
    if (path.size() < 2 || path.size() > 512 || radius < 0 || radius > 20 || width < 0 || width > 20 ||
        (yyjson_obj_get(passage, "landing_radius") && !json_num(passage, "landing_radius")) ||
        (yyjson_obj_get(passage, "half_width") && !json_num(passage, "half_width")))
        throw std::invalid_argument("invalid landing passage");
    if (path.back().y >= path.front().y ||
        !std::is_sorted(path.begin(), path.end(), [](auto a, auto b) { return a.y > b.y; }))
        throw std::invalid_argument("landing path must descend to a lower layer");
    c.landing=CompiledScenario::Landing{path.front(),path.back(),radius};
    auto sector=static_cast<size_t>(pose.sector);
    auto start=layout.sector_starts.at(sector-1).point_index;
    auto end=sector<layout.sector_starts.size()?layout.sector_starts.at(sector).point_index:layout.points.size();
    auto nearest=start;
    double best=1e30;
    for (size_t j=start;j<end;++j) {
        auto pt=layout.points.at(j);
        auto dist=std::hypot(pt[0]-path.back().x,pt[1]-path.back().z);
        if (dist<best) {best=dist;nearest=j;}
    }
    for (size_t j=start;j<std::min(nearest+2,end);++j)c.steering_xz.push_back(layout.points.at(j));
    if (c.steering_xz.empty())throw std::invalid_argument("empty landing route");
    return c;
}
} // namespace

bool verify_tolerance(const fs::path &source, const fs::path &spec, const fs::path &out, const Nmo &nmo,
                      const fs::path &game, const std::optional<std::string> &selected) {
    fs::create_directories(out);
    const auto report = out / "tolerance.json";
    write_text_atomic(report, "{\"status\":\"failed\",\"reason\":\"incomplete\"}\n");
    if (inspect_project(source).status != "passed" || check_resources(source, game).status == "failed")
        throw std::invalid_argument("invalid tolerance source or stale resources");
    auto config = JsonDoc::parse_file(spec);
    auto *exps = yyjson_obj_get(config.root(), "experiments");
    const auto suite = json_str(config.root(), "suite");
    if (!suite || json_int(config.root(), "version") != 1 || !yyjson_arr_size(exps) || yyjson_arr_size(exps) > 32)
        throw std::invalid_argument("expected a v1 tolerance suite with 1..32 experiments");
    auto cases = JsonDoc::parse_file(spec.parent_path() / std::string(*suite));
    auto route = JsonDoc::parse_file(source / "route.json");
    auto layout = btk::route::layout_route(route.root());
    const auto scenarios = compile_scenarios(cases.root(), layout);
    JsonMutDoc doc;
    auto *root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    auto *results = yyjson_mut_arr(doc.get());
    yyjson_mut_obj_add_val(doc.get(), root, "experiments", results);
    std::set<std::string> ids;
    std::ostringstream csv;
    csv << "experiment,index,entry_speed,lateral_offset,timing_frames,phase_frames,outcome\n";
    bool failure = false, review = false;
    for (std::size_t e = 0; e < yyjson_arr_size(exps); ++e) {
        auto *exp = yyjson_arr_get(exps, e);
        const std::string id(json_str(exp, "id").value_or(""));
        if (!std::regex_match(id, std::regex("[A-Za-z][A-Za-z0-9_.-]*")) || !ids.insert(id).second)
            throw std::invalid_argument("invalid or duplicate experiment id");
        if (selected && *selected != id) continue;
        const auto scenario = json_str(exp, "scenario");
        auto it = std::find_if(scenarios.begin(), scenarios.end(), [&](auto &c) { return c.id == scenario; });
        if (scenario.has_value()==bool(yyjson_obj_get(exp,"landing")))
            throw std::invalid_argument("choose one scenario or landing");
        if (scenario && (it == scenarios.end() || !it->resolved || it->start != "probe" || it->expect != "complete"))
            throw std::invalid_argument("expected a resolved positive probe scenario");
        const auto c = scenario ? *it : landing_case(route.root(), exp, layout);
        auto *heading = yyjson_obj_get(exp, "heading");
        if (yyjson_arr_size(heading) != 2 || !yyjson_is_num(yyjson_arr_get(heading, 0)) ||
            !yyjson_is_num(yyjson_arr_get(heading, 1)))
            throw std::invalid_argument("heading must be an XZ vector");
        double dx = yyjson_get_num(yyjson_arr_get(heading, 0)), dz = yyjson_get_num(yyjson_arr_get(heading, 1));
        const auto length = std::hypot(dx, dz);
        if (length < 1e-6) throw std::invalid_argument("zero heading");
        dx /= length;
        dz /= length;
        auto samples = grid(exp);
        const auto base = out / (id + "-reference");
        if (c.landing && std::any_of(samples.begin(),samples.end(),[](auto& s){return s[3]!=0;}))
            throw std::invalid_argument("a static landing has no mechanism phase");
        const auto reference = run_compiled_scenarios(source,base,nmo,game,layout,{c});
        if (reference.status != "passed") throw std::runtime_error("reference run failed: " + id);
        const int first = reference.scenarios.front().first_frame;
        const auto trace = read_trace_csv(base / c.id / "steer.csv");
        if (trace.empty()) throw std::runtime_error("no reference keys");
        std::map<int, int> keys;
        for (const auto &row : trace)
            if (!keys.emplace(row.frame, row.keymask).second) throw std::runtime_error("duplicate input frame");
        const auto physics = sha256_file(base / c.id / "physics.csv");
        auto *result = yyjson_mut_obj(doc.get());
        yyjson_mut_arr_append(results, result);
        yyjson_mut_obj_add_strcpy(doc.get(), result, "id", id.c_str());
        auto *measurements = yyjson_mut_arr(doc.get());
        yyjson_mut_obj_add_val(doc.get(), result, "samples", measurements);
        int wins = 0, valid = 0;
        bool baseline = false;
        for (std::size_t i = 0; i < samples.size(); ++i) {
            const auto p = samples[i];
            const int timing = static_cast<int>(p[2]), phase = static_cast<int>(p[3]);
            const int frames = c.frames + phase, release = first + phase;
            std::ostringstream label;
            label << id << "-" << std::setw(3) << std::setfill('0') << i;
            const auto dir = out / label.str();
            fs::create_directories(dir);
            fs::copy_file(base / "_packed_level.nmo", dir / "Level_01.NMO", fs::copy_options::overwrite_existing);
            btk::runtime::ProbePlacement probe{
                game, c.spawn_world, {dx * p[0], 0, dz * p[0]}, phase, std::nullopt};
            probe.position.x += dz * p[1];
            probe.position.z -= dx * p[1];
            if (phase) probe.rehearsal = c.spawn_world;
            btk::runtime::write_harness(dir / "probe.cmo", nmo, c.sector, c.ball, std::nullopt, probe);
            ProcessOptions opts;
            opts.cwd = game;
            opts.env_overrides = btk::runtime::harness_run_env(nmo);
            for (int f = 0; f < frames; ++f) {
                const int mask = f >= release - 10 ? keys[f - phase - timing] : (f >= first ? keys[f] : 0);
                opts.stdin_data += "step 1 " + std::to_string(mask) + "\n";
            }
            opts.stdin_data += "quit\n";
            write_text_atomic(dir / "keys.ctl", opts.stdin_data);
            const auto run = run_process({nmo.executable(),
                                          "behavior",
                                          "run",
                                          "--physics",
                                          "ivp",
                                          "--delta",
                                          "16.667",
                                          "--seed",
                                          "1",
                                          "--write",
                                          dir.string(),
                                          "--path",
                                          game.string(),
                                          "-n",
                                          std::to_string(frames),
                                          "--control",
                                          "--observe",
                                          "Ball_Wood,Ball_Stone,Ball_Paper",
                                          "--physics-log",
                                          (dir / "physics.csv").string(),
                                          (dir / "probe.cmo").string()},
                                         opts);
            write_text_atomic(dir / "runtime.log", run.stderr_text);
            if (run.exit_code) throw std::runtime_error("native replay failed: " + label.str());
            ball_trace(dir);
            const auto replay = read_play_run(dir, frames, c.sector);
            const bool arrived = scenario_actions(c, replay.trace, dir, release,
                replay.falls.empty() ? frames - 1 : replay.falls.front() - 1, false);
            const bool identical = i == 0 && physics == sha256_file(dir / "physics.csv");
            const bool observed = std::any_of(replay.trace.begin(), replay.trace.end(), [&](auto &r) {
                return r.frame >= release - 9 && r.frame <= release && r.object_name == "Ball_" + c.ball &&
                       std::hypot(r.pos.x - probe.position.x, r.pos.z - probe.position.z) < 3;
            });
            const bool usable = observed && (i || identical);
            const bool won = arrived && usable && replay.falls.empty();
            const char *outcome = !usable                 ? "invalid"
                                  : won                   ? "success"
                                  : !replay.falls.empty() ? "death"
                                                          : "missed";
            if (!i) baseline = won;
            wins += won;
            valid += usable;
            auto *entry = yyjson_mut_obj(doc.get());
            yyjson_mut_arr_append(measurements, entry);
            yyjson_mut_obj_add_strcpy(doc.get(), entry, "id", label.str().c_str());
            yyjson_mut_obj_add_str(doc.get(), entry, "outcome", outcome);
            yyjson_mut_obj_add_bool(doc.get(), entry, "goal_completed", arrived);
            if (!i) yyjson_mut_obj_add_bool(doc.get(), entry, "reference_physics_identical", identical);
            auto *params = yyjson_mut_obj(doc.get());
            yyjson_mut_obj_add_val(doc.get(), entry, "parameters", params);
            csv << id << ',' << i;
            for (int j = 0; j < 4; ++j) {
                yyjson_mut_obj_add_real(doc.get(), params, names[j], p[j]);
                csv << ',' << p[j];
            }
            csv << ',' << outcome << '\n';
        }
        const int count = static_cast<int>(samples.size());
        const bool failed = !baseline || valid != count;
        yyjson_mut_obj_add_str(doc.get(), result, "status",
                               failed          ? "failed"
                               : wins == count ? "passed"
                                               : "review");
        yyjson_mut_obj_add_int(doc.get(), result, "sample_count", count);
        yyjson_mut_obj_add_int(doc.get(), result, "valid_samples", valid);
        yyjson_mut_obj_add_int(doc.get(), result, "successful_samples", wins);
        failure |= failed;
        review |= wins != count;
    }
    if (!yyjson_mut_arr_size(results)) throw std::invalid_argument("unknown experiment");
    yyjson_mut_obj_add_str(doc.get(), root, "status", failure ? "failed" : review ? "review" : "passed");
    write_text_atomic(out / "tolerance.csv", csv.str());
    write_text_atomic(report, doc.dump(true) + "\n");
    return !failure && !review;
}
} // namespace btk::verify
