#include "btk/verify/specialized.hpp"
#include "scenario_actions.hpp"

#include "btk/core/process.hpp"
#include "btk/core/project.hpp"
#include "btk/extract/release.hpp"
#include "btk/extract/scene.hpp"
#include "btk/runtime/harness.hpp"
#include "btk/verify/gaps.hpp"
#include "btk/verify/geometry.hpp"
#include "btk/verify/suites.hpp"
#include "btk/verify/traces.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <regex>
#include <set>
#include <sstream>

namespace btk::verify {
namespace {
namespace fs = std::filesystem;
using namespace btk::core;
using Sample = std::array<double, 4>;
constexpr std::array names{"entry_speed", "lateral_offset", "timing_frames", "phase_frames"};

double parameter(yyjson_val *v, int i, double base_speed = 0.0) {
    Sample low{0, -10, -120, 0}, high{60, 10, 120, 1200};
    if (i == 0 && base_speed > 0.0) {
        low[0] = -base_speed;
        high[0] = 60.0 - base_speed;
    }
    const double n = yyjson_get_num(v);
    if (!yyjson_is_num(v) || !std::isfinite(n) || n < low[i] || n > high[i] || (i >= 2 && n != std::floor(n)))
        throw std::invalid_argument(std::string("invalid ") + names[i]);
    return n;
}

std::vector<Sample> grid(yyjson_val *spec, double base_speed = 0.0) {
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
            const double n = parameter(yyjson_arr_get(axis, j), i, base_speed);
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
                p[i] = parameter(v, i, base_speed);
                ++count;
            }
        if (!yyjson_is_obj(item) || count != yyjson_obj_size(item))
            throw std::invalid_argument("unknown perturbation");
        if (std::find(result.begin(), result.end(), p) == result.end()) result.push_back(p);
    }
    return result;
}

Vec3d read_vec3(yyjson_val *arr, const char *label) {
    if (!arr || !yyjson_is_arr(arr) || yyjson_arr_size(arr) != 3)
        throw std::invalid_argument(std::string(label) + " must be a 3-number array");
    Vec3d v{};
    for (int i = 0; i < 3; ++i) {
        auto *item = yyjson_arr_get(arr, i);
        if (!yyjson_is_num(item) || !std::isfinite(yyjson_get_num(item)))
            throw std::invalid_argument(std::string(label) + " coordinates must be finite");
        v[i] = yyjson_get_num(item);
    }
    return v;
}

std::vector<DeclaredGap> read_declared_gaps(const fs::path &source) {
    std::vector<DeclaredGap> out;
    const auto checks_path = fs::is_directory(source) ? (source / "scene_checks.json")
                                                      : (source.parent_path() / "scene_checks.json");
    if (!fs::is_regular_file(checks_path)) return out;
    auto doc = JsonDoc::parse_file(checks_path);
    auto *sc = yyjson_obj_get(doc.root(), "surface_checks");
    auto *gaps = sc ? yyjson_obj_get(sc, "gaps") : nullptr;
    if (!gaps || !yyjson_is_arr(gaps)) return out;
    std::size_t i = 0, n = 0;
    yyjson_val *gv = nullptr;
    yyjson_arr_foreach(gaps, i, n, gv) {
        auto id = json_str(gv, "id");
        auto *st = yyjson_obj_get(gv, "start");
        auto *en = yyjson_obj_get(gv, "end");
        const double w = json_num(gv, "width").value_or(5.0);
        if (!id || !st || !en || yyjson_arr_size(st) != 3 || yyjson_arr_size(en) != 3 || w <= 0.0) continue;
        DeclaredGap g;
        g.id = std::string(*id);
        g.object = std::string(json_str(gv, "object").value_or(""));
        g.start = read_vec3(st, "gap.start");
        g.end = read_vec3(en, "gap.end");
        g.width = w;
        out.push_back(std::move(g));
    }
    return out;
}

std::map<int, int> parse_scene_keys(yyjson_val *exp, const fs::path &spec_dir, int duration) {
    std::map<int, int> rel;
    auto *keys = yyjson_obj_get(exp, "keys");
    if (!keys) return rel;
    if (!yyjson_is_obj(keys)) throw std::invalid_argument("experiment keys must be an object");
    const bool has_hold = yyjson_obj_get(keys, "hold") != nullptr;
    const bool has_segs = yyjson_obj_get(keys, "segments") != nullptr;
    const bool has_movie = yyjson_obj_get(keys, "movie") != nullptr;
    const int modes = int(has_hold) + int(has_segs) + int(has_movie);
    if (modes != 1) throw std::invalid_argument("keys requires exactly one of hold, segments or movie");
    if (has_hold) {
        const auto mask = json_int(keys, "hold");
        if (!mask || *mask < 0 || *mask > 15) throw std::invalid_argument("keys.hold must be an integer in 0..15");
        for (int f = 0; f <= duration; ++f) rel[f] = static_cast<int>(*mask);
        return rel;
    }
    if (has_segs) {
        auto *segs = yyjson_obj_get(keys, "segments");
        if (!yyjson_is_arr(segs)) throw std::invalid_argument("keys.segments must be an array");
        std::size_t i = 0, n = 0;
        yyjson_val *seg = nullptr;
        yyjson_arr_foreach(segs, i, n, seg) {
            if (!yyjson_is_arr(seg) || yyjson_arr_size(seg) != 3)
                throw std::invalid_argument("each keys.segments entry must be [from, to, mask]");
            auto *a = yyjson_arr_get(seg, 0);
            auto *b = yyjson_arr_get(seg, 1);
            auto *m = yyjson_arr_get(seg, 2);
            if (!yyjson_is_int(a) || !yyjson_is_int(b) || !yyjson_is_int(m))
                throw std::invalid_argument("keys.segments values must be integers");
            const int from = static_cast<int>(yyjson_get_int(a));
            const int to = static_cast<int>(yyjson_get_int(b));
            const int mask = static_cast<int>(yyjson_get_int(m));
            if (to < from || mask < 0 || mask > 15)
                throw std::invalid_argument("invalid keys.segments range or mask");
            for (int f = from; f <= to; ++f) rel[f] = mask;
        }
        return rel;
    }
    const auto movie_rel = json_str(keys, "movie");
    if (!movie_rel || movie_rel->empty()) throw std::invalid_argument("keys.movie must be a path");
    auto doc = JsonDoc::parse_file(spec_dir / std::string(*movie_rel));
    auto *root = doc.root();
    if (auto *masks = yyjson_obj_get(root, "masks"); masks && yyjson_is_str(masks)) {
        const std::string_view s(yyjson_get_str(masks), yyjson_get_len(masks));
        for (std::size_t idx = 0; idx < s.size(); ++idx) {
            const char c = s[idx];
            int mask = 0;
            if (c >= '0' && c <= '9') mask = c - '0';
            else if (c >= 'a' && c <= 'f') mask = 10 + (c - 'a');
            else if (c >= 'A' && c <= 'F') mask = 10 + (c - 'A');
            else throw std::invalid_argument("invalid hex keymask in movie");
            rel[static_cast<int>(idx)] = mask;
        }
        return rel;
    }
    if (auto *inputs = yyjson_obj_get(root, "inputs"); inputs && yyjson_is_arr(inputs)) {
        std::size_t i = 0, n = 0;
        yyjson_val *item = nullptr;
        auto *first_item = yyjson_arr_get_first(inputs);
        if (first_item && yyjson_is_arr(first_item)) {
            yyjson_arr_foreach(inputs, i, n, item) {
                if (!yyjson_is_arr(item) || yyjson_arr_size(item) != 3)
                    throw std::invalid_argument("invalid movie interval entry");
                auto *a = yyjson_arr_get(item, 0);
                auto *b = yyjson_arr_get(item, 1);
                auto *m = yyjson_arr_get(item, 2);
                if (!yyjson_is_int(a) || !yyjson_is_int(b) || !yyjson_is_int(m))
                    throw std::invalid_argument("movie interval values must be integers");
                const int from = static_cast<int>(yyjson_get_int(a));
                const int to = static_cast<int>(yyjson_get_int(b));
                const int mask = static_cast<int>(yyjson_get_int(m));
                if (to < from || mask < 0 || mask > 15)
                    throw std::invalid_argument("invalid movie interval range or mask");
                for (int f = from; f <= to; ++f) rel[f] = mask;
            }
            return rel;
        }
        int origin = std::numeric_limits<int>::max();
        yyjson_arr_foreach(inputs, i, n, item) {
            if (auto f = json_int(item, "frame")) origin = std::min(origin, static_cast<int>(*f));
        }
        if (origin == std::numeric_limits<int>::max()) origin = 0;
        yyjson_arr_foreach(inputs, i, n, item) {
            auto f = json_int(item, "frame");
            auto m = json_int(item, "mask");
            if (!f || !m || *m < 0 || *m > 15) throw std::invalid_argument("invalid movie input entry");
            rel[static_cast<int>(*f) - origin] = static_cast<int>(*m);
        }
        return rel;
    }
    throw std::invalid_argument("unsupported movie format in keys.movie");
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

bool verify_scene_tolerance(const fs::path &source, const fs::path &spec, yyjson_val *config_root,
                            const fs::path &out, const Nmo &nmo, const fs::path &game,
                            const std::optional<std::string> &selected) {
    const auto report = out / "tolerance.json";
    auto *exps = yyjson_obj_get(config_root, "experiments");
    if (json_int(config_root, "version") != 1 || !yyjson_arr_size(exps) || yyjson_arr_size(exps) > 32)
        throw std::invalid_argument("expected a v1 tolerance spec with 1..32 experiments");

    fs::path packed_nmo;
    if (fs::is_regular_file(source)) {
        packed_nmo = source;
    } else {
        if (inspect_project(source).status != "passed" || check_resources(source, game).status == "failed")
            throw std::invalid_argument("invalid tolerance source or stale resources");
        packed_nmo = out / "_packed_level.nmo";
        btk::extract::ReleasePackOptions popts;
        popts.check = false;
        btk::extract::pack_release(source, packed_nmo, nmo, popts);
    }

    const auto declared_gaps = read_declared_gaps(source);
    std::vector<btk::extract::SceneObject> scene_objs;
    bool scene_loaded = false;
    auto ensure_scene = [&]() -> const std::vector<btk::extract::SceneObject> & {
        if (!scene_loaded) {
            scene_objs = btk::extract::load_scene(source, nmo, fs::is_directory(source));
            scene_loaded = true;
        }
        return scene_objs;
    };

    JsonMutDoc doc;
    auto *root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    auto *results = yyjson_mut_arr(doc.get());
    yyjson_mut_obj_add_val(doc.get(), root, "experiments", results);
    std::set<std::string> ids;
    std::ostringstream csv;
    csv << "experiment,index,entry_speed,lateral_offset,timing_frames,phase_frames,outcome,min_goal_distance,gap_crossings\n";
    bool failure = false, review = false;

    for (std::size_t e = 0; e < yyjson_arr_size(exps); ++e) {
        auto *exp = yyjson_arr_get(exps, e);
        const std::string id(json_str(exp, "id").value_or(""));
        if (!std::regex_match(id, std::regex("[A-Za-z][A-Za-z0-9_.-]*")) || !ids.insert(id).second)
            throw std::invalid_argument("invalid or duplicate experiment id");
        if (selected && *selected != id) continue;

        const std::string ball(json_str(exp, "ball").value_or("Wood"));
        if (ball != "Wood" && ball != "Stone" && ball != "Paper")
            throw std::invalid_argument("invalid ball in experiment " + id);
        const int sector = static_cast<int>(json_int(exp, "sector").value_or(1));
        if (sector < 1 || sector > 64) throw std::invalid_argument("invalid sector in experiment " + id);
        const int duration = static_cast<int>(json_int(exp, "duration").value_or(300));
        if (duration < 30 || duration > 12000) throw std::invalid_argument("duration must be in 30..12000");

        const Vec3d spawn = read_vec3(yyjson_obj_get(exp, "spawn"), "spawn");
        auto *heading = yyjson_obj_get(exp, "heading");
        if (yyjson_arr_size(heading) != 2 || !yyjson_is_num(yyjson_arr_get(heading, 0)) ||
            !yyjson_is_num(yyjson_arr_get(heading, 1)))
            throw std::invalid_argument("heading must be an XZ vector");
        double dx = yyjson_get_num(yyjson_arr_get(heading, 0)), dz = yyjson_get_num(yyjson_arr_get(heading, 1));
        const double length = std::hypot(dx, dz);
        if (length < 1e-6) throw std::invalid_argument("zero heading");
        dx /= length;
        dz /= length;

        const double base_speed = json_num(exp, "base_speed").value_or(0.0);
        if (!std::isfinite(base_speed) || base_speed < 0.0 || base_speed > 60.0)
            throw std::invalid_argument("base_speed must be in [0, 60]");
        const double min_pass_rate = json_num(exp, "min_pass_rate").value_or(1.0);
        if (!std::isfinite(min_pass_rate) || min_pass_rate < 0.0 || min_pass_rate > 1.0)
            throw std::invalid_argument("min_pass_rate must be in [0, 1]");

        struct GoalSpec {
            bool enabled = false;
            Vec3d point{};
            double radius = 3.0;
            double height_tol = 2.0;
            int hold = 1;
            int min_frame = 0;
        } goal;
        if (auto *gv = yyjson_obj_get(exp, "goal")) {
            if (!yyjson_is_obj(gv)) throw std::invalid_argument("goal must be an object");
            goal.enabled = true;
            goal.point = read_vec3(yyjson_obj_get(gv, "point"), "goal.point");
            goal.radius = json_num(gv, "radius").value_or(3.0);
            goal.height_tol = json_num(gv, "height_tolerance").value_or(2.0);
            goal.hold = static_cast<int>(json_int(gv, "hold").value_or(1));
            goal.min_frame = static_cast<int>(json_int(gv, "min_frame").value_or(0));
            if (goal.radius <= 0.0 || goal.height_tol <= 0.0 || goal.hold < 1 || goal.min_frame < 0)
                throw std::invalid_argument("invalid goal parameters");
        }

        std::vector<DeclaredGap> exp_gaps;
        if (auto *rg = yyjson_obj_get(exp, "require_gaps")) {
            if (!yyjson_is_arr(rg)) throw std::invalid_argument("require_gaps must be an array of gap IDs");
            std::size_t gi = 0, gn = 0;
            yyjson_val *gv = nullptr;
            yyjson_arr_foreach(rg, gi, gn, gv) {
                if (!yyjson_is_str(gv)) throw std::invalid_argument("require_gaps entries must be strings");
                const std::string_view gid(yyjson_get_str(gv), yyjson_get_len(gv));
                auto it = std::find_if(declared_gaps.begin(), declared_gaps.end(),
                                       [&](const DeclaredGap &g) { return g.id == gid; });
                if (it == declared_gaps.end())
                    throw std::invalid_argument("unknown declared gap in require_gaps: " + std::string(gid));
                exp_gaps.push_back(*it);
            }
        }
        const int min_crossings = static_cast<int>(json_int(exp, "min_crossings").value_or(0));
        if (min_crossings < 0) throw std::invalid_argument("min_crossings must be >= 0");
        if (!goal.enabled && exp_gaps.empty() && min_crossings == 0)
            throw std::invalid_argument("experiment " + id + " requires goal, require_gaps, or min_crossings");

        const bool need_gap_check = !exp_gaps.empty() || min_crossings > 0;
        const auto &gaps_to_check = exp_gaps.empty() ? declared_gaps : exp_gaps;
        const auto rel_keys = parse_scene_keys(exp, spec.parent_path(), duration);
        auto samples = grid(exp, base_speed);

        const int first = 370 + static_cast<int>(std::ceil(btk::runtime::harness_setup_ms(sector) / 16.667));
        auto *result = yyjson_mut_obj(doc.get());
        yyjson_mut_arr_append(results, result);
        yyjson_mut_obj_add_strcpy(doc.get(), result, "id", id.c_str());
        auto *measurements = yyjson_mut_arr(doc.get());
        yyjson_mut_obj_add_val(doc.get(), result, "samples", measurements);

        int wins = 0, valid = 0;
        bool baseline = false;
        std::string baseline_outcome = "invalid";
        double max_goal_dist_passed = 0.0;

        for (std::size_t i = 0; i < samples.size(); ++i) {
            const auto p = samples[i];
            const int timing = static_cast<int>(p[2]), phase = static_cast<int>(p[3]);
            const int release = first + phase;
            const int launch_frame = release - 10;
            const int frames = release + duration;
            std::ostringstream label;
            label << id << "-" << std::setw(3) << std::setfill('0') << i;
            const auto dir = out / label.str();
            fs::create_directories(dir);
            fs::copy_file(packed_nmo, dir / "Level_01.NMO", fs::copy_options::overwrite_existing);

            const double speed = base_speed + p[0];
            btk::runtime::ProbePlacement probe{
                game, spawn, {dx * speed, 0.0, dz * speed}, phase, std::nullopt};
            probe.position.x += dz * p[1];
            probe.position.z -= dx * p[1];
            if (phase) probe.rehearsal = spawn;
            btk::runtime::write_harness(dir / "probe.cmo", nmo, sector, ball, std::nullopt, probe);

            ProcessOptions opts;
            opts.cwd = game;
            opts.env_overrides = btk::runtime::harness_run_env(nmo);
            for (int f = 0; f < frames; ++f) {
                int mask = 0;
                if (f >= launch_frame) {
                    const int rel_f = (f - launch_frame) - timing;
                    if (auto it = rel_keys.find(rel_f); it != rel_keys.end()) mask = it->second;
                }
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
            const auto replay = read_play_run(dir, frames, sector);
            const int end_frame = replay.falls.empty() ? (frames - 1) : (replay.falls.front() - 1);

            const bool observed = std::any_of(replay.trace.begin(), replay.trace.end(), [&](const TraceRow &r) {
                return r.frame >= launch_frame && r.frame <= release + 5 && r.object_name == "Ball_" + ball &&
                       std::hypot(r.pos.x - probe.position.x, r.pos.z - probe.position.z) < 4.0;
            });

            // Evaluate goal arrival and landing precision.
            bool goal_hit = !goal.enabled;
            double min_goal_dist = std::numeric_limits<double>::infinity();
            Vec3d closest_pos{};
            if (goal.enabled) {
                int streak = 0;
                for (const auto &r : replay.trace) {
                    if (r.frame < launch_frame + goal.min_frame || r.frame > end_frame) continue;
                    const double xz = std::hypot(r.pos.x - goal.point.x, r.pos.z - goal.point.z);
                    const double dy = std::abs(r.pos.y - goal.point.y);
                    const double d3 = std::hypot(xz, std::max(0.0, dy - goal.height_tol));
                    if (d3 < min_goal_dist) {
                        min_goal_dist = d3;
                        closest_pos = r.pos;
                    }
                    if (xz <= goal.radius && dy <= goal.height_tol) {
                        if (++streak >= goal.hold) goal_hit = true;
                    } else {
                        streak = 0;
                    }
                }
            }
            if (!std::isfinite(min_goal_dist)) min_goal_dist = -1.0;

            // Evaluate floor gap crossings if requested.
            bool gaps_ok = true;
            int gap_crossings = 0;
            std::vector<std::string> missed_gaps;
            if (need_gap_check) {
                std::vector<TraceRow> active_rows;
                for (const auto &r : replay.trace) {
                    if (r.frame >= launch_frame && r.frame <= end_frame) active_rows.push_back(r);
                }
                const auto greport = inspect_floor_gaps(ensure_scene(), active_rows, min_crossings, gaps_to_check);
                gap_crossings = static_cast<int>(greport.crossings.size());
                missed_gaps = greport.missed_gaps;
                gaps_ok = (greport.status == "passed");
            }

            const bool arrived = goal_hit && gaps_ok;
            const bool won = arrived && observed && replay.falls.empty();
            const char *outcome = !observed             ? "invalid"
                                  : won                 ? "success"
                                  : !replay.falls.empty() ? "death"
                                                          : "missed";
            if (!i) {
                baseline = won;
                baseline_outcome = outcome;
            }
            if (won && min_goal_dist >= 0.0) max_goal_dist_passed = std::max(max_goal_dist_passed, min_goal_dist);
            wins += won;
            valid += observed;

            auto *entry = yyjson_mut_obj(doc.get());
            yyjson_mut_arr_append(measurements, entry);
            yyjson_mut_obj_add_strcpy(doc.get(), entry, "id", label.str().c_str());
            yyjson_mut_obj_add_str(doc.get(), entry, "outcome", outcome);
            yyjson_mut_obj_add_bool(doc.get(), entry, "goal_completed", arrived);
            if (goal.enabled && min_goal_dist >= 0.0) {
                yyjson_mut_obj_add_real(doc.get(), entry, "min_goal_distance", min_goal_dist);
                auto *cp = yyjson_mut_obj_add_arr(doc.get(), entry, "closest_pos");
                for (double v : {closest_pos.x, closest_pos.y, closest_pos.z}) yyjson_mut_arr_add_real(doc.get(), cp, v);
            }
            if (need_gap_check) {
                yyjson_mut_obj_add_int(doc.get(), entry, "gap_crossings", gap_crossings);
                auto *mg = yyjson_mut_obj_add_arr(doc.get(), entry, "missed_gaps");
                for (const auto &g : missed_gaps) yyjson_mut_arr_add_strcpy(doc.get(), mg, g.c_str());
            }
            auto *params = yyjson_mut_obj(doc.get());
            yyjson_mut_obj_add_val(doc.get(), entry, "parameters", params);
            csv << id << ',' << i;
            for (int j = 0; j < 4; ++j) {
                yyjson_mut_obj_add_real(doc.get(), params, names[j], p[j]);
                csv << ',' << p[j];
            }
            csv << ',' << outcome << ',' << min_goal_dist << ',' << gap_crossings << '\n';
        }

        const int count = static_cast<int>(samples.size());
        const double pass_rate = count > 0 ? static_cast<double>(wins) / static_cast<double>(count) : 0.0;
        const bool failed = !baseline || valid != count;
        const bool passed_exp = !failed && (pass_rate + 1e-12 >= min_pass_rate);
        yyjson_mut_obj_add_str(doc.get(), result, "status",
                               failed ? "failed" : passed_exp ? "passed" : "review");
        yyjson_mut_obj_add_strcpy(doc.get(), result, "baseline_outcome", baseline_outcome.c_str());
        yyjson_mut_obj_add_int(doc.get(), result, "sample_count", count);
        yyjson_mut_obj_add_int(doc.get(), result, "valid_samples", valid);
        yyjson_mut_obj_add_int(doc.get(), result, "successful_samples", wins);
        yyjson_mut_obj_add_real(doc.get(), result, "pass_rate", pass_rate);
        yyjson_mut_obj_add_real(doc.get(), result, "min_pass_rate", min_pass_rate);
        if (goal.enabled) yyjson_mut_obj_add_real(doc.get(), result, "max_goal_distance_passed", max_goal_dist_passed);
        failure |= failed;
        review |= !passed_exp && !failed;
    }

    if (!yyjson_mut_arr_size(results)) throw std::invalid_argument("unknown experiment");
    yyjson_mut_obj_add_str(doc.get(), root, "status", failure ? "failed" : review ? "review" : "passed");
    write_text_atomic(out / "tolerance.csv", csv.str());
    write_text_atomic(report, doc.dump(true) + "\n");
    return !failure && !review;
}
} // namespace

bool verify_tolerance(const fs::path &source, const fs::path &spec, const fs::path &out, const Nmo &nmo,
                      const fs::path &game, const std::optional<std::string> &selected) {
    fs::create_directories(out);
    const auto report = out / "tolerance.json";
    write_text_atomic(report, "{\"status\":\"failed\",\"reason\":\"incomplete\"}\n");
    auto config = JsonDoc::parse_file(spec);
    if (!json_str(config.root(), "suite")) {
        return verify_scene_tolerance(source, spec, config.root(), out, nmo, game, selected);
    }
    if (inspect_project(source).status != "passed" || check_resources(source, game).status == "failed")
        throw std::invalid_argument("invalid tolerance source or stale resources");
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
