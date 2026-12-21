#include <thread>
#include <chrono>
#include "btk/verify/specialized.hpp"
#include "scenario_actions.hpp"

#include "btk/autoplay/pool.hpp"
#include "btk/autoplay/solve.hpp"
#include "btk/core/embedded_assets.hpp"
#include "btk/core/geometry.hpp"
#include "btk/core/process.hpp"
#include "btk/core/project.hpp"
#include "btk/extract/release.hpp"
#include "btk/runtime/control.hpp"
#include "btk/runtime/harness.hpp"
#include "btk/verify/geometry.hpp"
#include "btk/verify/suites.hpp"
#include "btk/verify/traces.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <limits>
#include <regex>
#include <set>
#include <sstream>
#include <stdexcept>

namespace btk::verify {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr const char* kFrameMsStr = "16.667";
constexpr const char* kBallsCsv = "Ball_Wood,Ball_Stone,Ball_Paper";

bool valid_stable_id(std::string_view s) {
    static const std::regex kIdRe("^[A-Za-z][A-Za-z0-9_.-]*$");
    return std::regex_match(s.begin(), s.end(), kIdRe);
}

btk::core::Vec3d place_local(btk::core::Vec3d local, btk::core::Vec3d origin, double yaw_deg) {
    const double rad = yaw_deg * kPi / 180.0;
    const double c = std::cos(rad), s = std::sin(rad);
    return {
        origin.x + local.x * c + local.z * s,
        origin.y + local.y,
        origin.z - local.x * s + local.z * c,
    };
}

std::string format_steer_xz(const std::vector<std::array<double, 2>>& pts) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(4);
    for (std::size_t i = 0; i < pts.size(); ++i) {
        if (i > 0) oss << ";";
        oss << pts[i][0] << "," << pts[i][1];
    }
    return oss.str();
}

std::string format_shortcut_steer(
    const std::vector<btk::core::Vec3d>& base_points,
    const std::vector<CompiledShortcut>& cuts) {
    struct Entry {
        double x = 0.0;
        double z = 0.0;
        bool is_drive = false;
        int frames = 0;
    };
    std::vector<Entry> seq;
    std::vector<CompiledShortcut> sorted = cuts;
    std::sort(sorted.begin(), sorted.end(), [](const auto& a, const auto& b) {
        return a.start_idx < b.start_idx;
    });
    std::size_t offset = 0;
    for (const auto& cut : sorted) {
        for (std::size_t i = offset; i <= cut.start_idx && i < base_points.size(); ++i) {
            seq.push_back({base_points[i].x, base_points[i].z, false, 0});
        }
        for (const auto& wp : cut.waypoints) {
            seq.push_back({wp.x, wp.z, wp.is_drive, wp.frames});
        }
        offset = cut.end_idx;
    }
    for (std::size_t i = offset; i < base_points.size(); ++i) {
        seq.push_back({base_points[i].x, base_points[i].z, false, 0});
    }
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(4);
    for (std::size_t i = 0; i < seq.size(); ++i) {
        if (i > 0) oss << ";";
        oss << seq[i].x << "," << seq[i].z;
        if (seq[i].is_drive) {
            oss << ",1000000,push:" << seq[i].frames;
        } else if (seq[i].frames > 0) {
            oss << ",," << seq[i].frames;
        }
    }
    return oss.str();
}

void pack_u32_le(std::vector<uint8_t>& buf, uint32_t v) {
    buf.push_back(static_cast<uint8_t>(v & 0xFFu));
    buf.push_back(static_cast<uint8_t>((v >> 8) & 0xFFu));
    buf.push_back(static_cast<uint8_t>((v >> 16) & 0xFFu));
    buf.push_back(static_cast<uint8_t>((v >> 24) & 0xFFu));
}

void pack_u64_le(std::vector<uint8_t>& buf, uint64_t v) {
    for (int i = 0; i < 8; ++i) {
        buf.push_back(static_cast<uint8_t>((v >> (i * 8)) & 0xFFu));
    }
}

void pack_f64_le(std::vector<uint8_t>& buf, double d) {
    uint64_t bits = 0;
    std::memcpy(&bits, &d, sizeof(double));
    pack_u64_le(buf, bits);
}

} // namespace

// ============================================================================
// 1. Scenarios
// ============================================================================
std::vector<CompiledScenario> compile_scenarios(
    yyjson_val* spec_root,
    const btk::route::RouteLayout& layout) {
    if (!spec_root || !yyjson_is_obj(spec_root)) {
        throw std::invalid_argument("scenario suite needs version 1 and scenarios");
    }
    if (btk::core::json_int(spec_root, "version").value_or(0) != 1) {
        throw std::invalid_argument("scenario suite needs version 1");
    }
    yyjson_val* arr = yyjson_obj_get(spec_root, "scenarios");
    if (!arr || !yyjson_is_arr(arr) || yyjson_arr_size(arr) == 0) {
        throw std::invalid_argument("scenario suite must not be empty");
    }

    // Index placed modules by synthetic id (kind:sector:index) and by exact name
    struct MechLoc {
        int sector = 1;
        btk::core::Vec3d pos{};
        double yaw = 0.0;
    };
    std::map<std::string, MechLoc> mechs;
    for (std::size_t i = 0; i < layout.modules.size(); ++i) {
        const auto& m = layout.modules[i];
        MechLoc loc{m.sector, m.position, m.turn};
        mechs[m.kind] = loc;
        mechs[m.kind + "_" + std::to_string(i + 1)] = loc;
        mechs["s" + std::to_string(m.sector) + "_" + m.kind + "_" + std::to_string(i + 1)] = loc;
    }

    for (const auto& [id, index] : layout.mechanism_ids) {
        const auto& m = layout.modules.at(index);
        mechs[id] = {m.sector, m.position, m.turn};
    }
    std::set<std::string> seen_ids;
    std::vector<CompiledScenario> out;
    std::size_t idx = 0, max = 0;
    yyjson_val* item = nullptr;
    yyjson_arr_foreach(arr, idx, max, item) {
        if (!yyjson_is_obj(item)) throw std::invalid_argument("scenario entry must be object");
        const std::string id(btk::core::json_str(item, "id").value_or(""));
        if (id.empty() || !valid_stable_id(id) || !seen_ids.insert(id).second) {
            throw std::invalid_argument("scenario needs a unique stable id");
        }
        const std::string mech(btk::core::json_str(item, "mechanism").value_or(""));
        if (mech.empty()) throw std::invalid_argument(id + ": mechanism needs a stable instance ID");
        const std::string ball(btk::core::json_str(item, "ball").value_or(""));
        const std::string expect(btk::core::json_str(item, "expect").value_or(""));
        if ((ball != "Wood" && ball != "Stone" && ball != "Paper") ||
            (expect != "complete" && expect != "blocked" && expect != "recover")) {
            throw std::invalid_argument(id + ": invalid ball or expected outcome");
        }
        const int frames = static_cast<int>(btk::core::json_int(item, "frames").value_or(0));
        if (frames < 600 || frames > 24000) {
            throw std::invalid_argument(id + ": frames must be 600..24000");
        }
        const bool has_route_to = yyjson_obj_get(item, "route_to") != nullptr;
        const bool has_points = yyjson_obj_get(item, "points") != nullptr;
        if (has_route_to == has_points) {
            throw std::invalid_argument(id + ": choose route_to or local points");
        }
        yyjson_val* conds = yyjson_obj_get(item, "conditions");
        if (!conds || !yyjson_is_arr(conds) || yyjson_arr_size(conds) == 0) {
            throw std::invalid_argument(id + ": conditions must not be empty");
        }
        const std::string start_mode(btk::core::json_str(item, "start").value_or("probe"));
        if (start_mode != "probe" && start_mode != "checkpoint") {
            throw std::invalid_argument(id + ": start must be probe or checkpoint");
        }

        MechLoc loc{1, {layout.start.first, layout.marker_y, layout.start.second}, 0.0};
        if (auto mit = mechs.find(mech); mit != mechs.end()) {
            loc = mit->second;
        } else if (auto nit = layout.named.find(mech); nit != layout.named.end()) {
            loc = MechLoc{nit->second.sector, nit->second.position, btk::core::turn_of(nit->second.heading)};
        }

        CompiledScenario cs;
        cs.id = id;
        cs.mechanism = mech;
        if (auto m = layout.mechanism_ids.find(mech); m != layout.mechanism_ids.end())
            cs.kind = layout.modules.at(m->second).kind;
        else cs.kind = mech;
        for (const auto& [key,frame] : mechs) {
            auto pos = layout.mechanism_ids.find(key);
            auto kind = pos == layout.mechanism_ids.end() ? key : layout.modules.at(pos->second).kind;
            cs.mechanisms.emplace(key, CompiledScenario::Frame{frame.pos,frame.yaw,kind});
        }
        for (const auto& [key, pose] : layout.named)
            cs.mechanisms.emplace(key, CompiledScenario::Frame{
                pose.position, btk::core::turn_of(pose.heading), key});
        cs.mechanisms.emplace("start", CompiledScenario::Frame{{layout.start.first,layout.marker_y,layout.start.second},0,"start"});
        cs.origin = loc.pos;
        cs.yaw = loc.yaw;
        cs.resolved = mechs.contains(mech) || layout.named.contains(mech) || mech == "start";
        cs.ball = ball;
        cs.expect = expect;
        cs.start = start_mode;
        cs.sector = loc.sector;
        cs.frames = frames;

        if (start_mode == "checkpoint") {
            if (yyjson_obj_get(item, "spawn") != nullptr) {
                throw std::invalid_argument(id + ": checkpoint start must not specify spawn");
            }
            if (loc.sector == 1) {
                cs.spawn_world = {layout.start.first, layout.marker_y + btk::route::kFirstResetAbove, layout.start.second};
            } else if (static_cast<std::size_t>(loc.sector - 2) < layout.checkpoints.size()) {
                const auto cp = layout.checkpoints[static_cast<std::size_t>(loc.sector - 2)].position;
                cs.spawn_world = {cp.x, cp.y + btk::route::kResetAbove, cp.z};
            }
        } else {
            yyjson_val* sp = yyjson_obj_get(item, "spawn");
            if (!sp || !yyjson_is_arr(sp) || yyjson_arr_size(sp) < 3) {
                throw std::invalid_argument(id + ": probe start requires [x, y, z] spawn");
            }
            const btk::core::Vec3d lpos{
                yyjson_get_num(yyjson_arr_get(sp, 0)),
                yyjson_get_num(yyjson_arr_get(sp, 1)),
                yyjson_get_num(yyjson_arr_get(sp, 2)),
            };
            cs.spawn_world = place_local(lpos, loc.pos, loc.yaw);
        }

        if (expect == "recover" && (!has_route_to || !yyjson_obj_get(item,"exit")))
            throw std::invalid_argument(id + ": recovery needs route_to and an exit");
        auto validate_target = [&](yyjson_val* action) {
            const auto key = std::string(btk::core::json_str(action,"mechanism").value_or(mech));
            if (key == mech) return;
            if (auto it = mechs.find(key); it != mechs.end() && it->second.sector == cs.sector) return;
            if (auto it = layout.named.find(key); it != layout.named.end() && it->second.sector == cs.sector) return;
            if (key == "start" && cs.sector == 1) return;
            throw std::invalid_argument(id + ": unknown mechanism or target outside the starting sector: " + key);
        };
        validate_target(yyjson_obj_get(item,"guard"));
        size_t ai, an;
        yyjson_val* action;
        yyjson_arr_foreach(conds, ai, an, action) validate_target(action);
        if (has_points) {
            yyjson_val* pts = yyjson_obj_get(item, "points");
            if (!pts || !yyjson_is_arr(pts) || yyjson_arr_size(pts) == 0) {
                throw std::invalid_argument(id + ": points must not be empty");
            }
            std::size_t pi = 0, pm = 0;
            yyjson_val* pv = nullptr;
            yyjson_arr_foreach(pts, pi, pm, pv) {
                if (!yyjson_is_arr(pv) || yyjson_arr_size(pv) < 3) continue;
                const auto w = place_local(
                    {yyjson_get_num(yyjson_arr_get(pv, 0)),
                     yyjson_get_num(yyjson_arr_get(pv, 1)),
                     yyjson_get_num(yyjson_arr_get(pv, 2))},
                    loc.pos, loc.yaw);
                cs.steering_xz.push_back({w.x, w.z});
            }
        } else {
            const auto target = std::string(btk::core::json_str(item, "route_to").value_or(""));
            auto endpoint = layout.exit_poses.find(target);
            if (endpoint == layout.exit_poses.end() || endpoint->second.sector != cs.sector)
                throw std::invalid_argument(id + ": route_to must resolve in the starting sector");
            const auto& pos = endpoint->second.position;
            const auto sector = static_cast<size_t>(cs.sector);
            const size_t begin = layout.sector_starts.at(sector - 1).point_index;
            const size_t end = sector < layout.sector_starts.size() ?
                layout.sector_starts.at(sector).point_index : layout.points.size();
            std::optional<size_t> match;
            for (size_t i = begin; i < end; ++i) {
                auto [x,z] = layout.points[i];
                if (std::hypot(x-pos.x, z-pos.z) >= 1e-6) continue;
                if (match) throw std::invalid_argument(id + ": ambiguous route endpoint");
                match = i;
            }
            if (!match) throw std::invalid_argument(id + ": missing route endpoint");
            cs.steering_xz.assign(layout.points.begin() + begin, layout.points.begin() + *match + 1);
        }
        if (yyjson_val* ex = yyjson_obj_get(item, "exit"); ex && yyjson_is_arr(ex) && yyjson_arr_size(ex) >= 3) {
            const auto w = place_local(
                {yyjson_get_num(yyjson_arr_get(ex, 0)),
                 yyjson_get_num(yyjson_arr_get(ex, 1)),
                 yyjson_get_num(yyjson_arr_get(ex, 2))},
                loc.pos, loc.yaw);
            cs.steering_xz.push_back({w.x, w.z});
        }

        std::size_t ci = 0, cm = 0;
        yyjson_val* cv = nullptr;
        yyjson_arr_foreach(conds, ci, cm, cv) {
            char* raw = yyjson_val_write(cv, 0, nullptr);
            if (raw) { cs.condition_descriptions.emplace_back(raw); std::free(raw); }
        }
        if (yyjson_val* gv = yyjson_obj_get(item, "guard")) {
            char* raw = yyjson_val_write(gv, 0, nullptr);
            if (raw) { cs.guard_description = raw; std::free(raw); }
        }
        out.push_back(std::move(cs));
    }
    return out;
}

std::string ScenarioSuiteReport::to_json(bool pretty) const {
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_strcpy(doc.get(), root, "status", status.c_str());
    yyjson_mut_val* arr = yyjson_mut_arr(doc.get());
    for (const auto& c : scenarios) {
        yyjson_mut_val* o = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_strcpy(doc.get(), o, "id", c.id.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), o, "expected", c.expected.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), o, "status", c.status.c_str());
        yyjson_mut_obj_add_bool(doc.get(), o, "spawn_observed", c.spawn_observed);
        yyjson_mut_obj_add_int(doc.get(), o, "first_frame", c.first_frame);
        yyjson_mut_obj_add_int(doc.get(), o, "last_frame", c.last_frame);
        yyjson_mut_val* da = yyjson_mut_arr(doc.get());
        for (int df : c.death_frames) yyjson_mut_arr_add_int(doc.get(), da, df);
        yyjson_mut_obj_add_val(doc.get(), o, "death_frames", da);
        if (!c.detail.empty()) yyjson_mut_obj_add_strcpy(doc.get(), o, "detail", c.detail.c_str());
        yyjson_mut_arr_append(arr, o);
    }
    yyjson_mut_obj_add_val(doc.get(), root, "scenarios", arr);
    return doc.dump(pretty ? YYJSON_WRITE_PRETTY : 0);
}

ScenarioSuiteReport run_scenario_suite(
    const std::filesystem::path& source_dir,
    const std::filesystem::path& suite_json,
    const std::filesystem::path& out_dir,
    const btk::core::Nmo& nmo,
    const std::filesystem::path& game_dir,
    const std::optional<std::string>& selected_id) {
    std::filesystem::create_directories(out_dir);
    ScenarioSuiteReport report;
    report.report_path = out_dir / "scenarios.json";
    btk::core::write_text_atomic(report.report_path, "{\"status\":\"failed\",\"reason\":\"incomplete\"}\n");

    if (btk::core::inspect_project(source_dir).status != "passed" ||
        check_resources(source_dir, game_dir).status == "failed") {
        throw std::runtime_error("scenario source or native resources are stale; rebuild first");
    }

    auto route_doc = btk::core::JsonDoc::parse_file(source_dir / "route.json");
    const auto layout = btk::route::layout_route(route_doc.root());
    auto suite_doc = btk::core::JsonDoc::parse_file(suite_json);
    auto cases = compile_scenarios(suite_doc.root(), layout);
    if (selected_id.has_value()) {
        cases.erase(
            std::remove_if(cases.begin(), cases.end(),
                           [&](const auto& c) { return c.id != *selected_id; }),
            cases.end());
        if (cases.empty()) throw std::invalid_argument("unknown scenario: " + *selected_id);
    }

    return run_compiled_scenarios(source_dir,out_dir,nmo,game_dir,layout,cases);
}

ScenarioSuiteReport run_compiled_scenarios(const std::filesystem::path& source_dir,
    const std::filesystem::path& out_dir, const btk::core::Nmo& nmo, const std::filesystem::path& game_dir,
    const btk::route::RouteLayout& layout, const std::vector<CompiledScenario>& cases) {
    if (cases.empty()) throw std::invalid_argument("empty scenario run");
    std::filesystem::create_directories(out_dir);
    ScenarioSuiteReport report;
    report.report_path = out_dir / "scenarios.json";
    const auto packed_nmo = out_dir / "_packed_level.nmo";
    btk::extract::ReleasePackOptions popts;
    popts.check = false;
    btk::extract::pack_release(source_dir, packed_nmo, nmo, popts);

    bool all_passed = true;
    for (const auto& cs : cases) {
        if (!cs.resolved || (!cs.landing && cs.guard_description.empty()))
            throw std::invalid_argument(cs.id + ": scenario requires a resolved mechanism and guard");
        const auto folder = out_dir / cs.id;
        std::filesystem::create_directories(folder);
        {
            std::error_code ec;
            std::filesystem::remove(folder / "steer.csv", ec);
            std::filesystem::remove(folder / "physics.csv", ec);
            std::filesystem::remove_all(folder / "3D Entities", ec);
        }
        std::filesystem::copy_file(packed_nmo, folder / "Level_01.NMO",
                                   std::filesystem::copy_options::overwrite_existing);
        const auto base = folder / "probe.cmo";
        std::optional<btk::runtime::ProbePlacement> probe;
        if (cs.start == "probe") probe = btk::runtime::ProbePlacement{game_dir, cs.spawn_world, {}, 0, std::nullopt};
        btk::runtime::write_harness(base, nmo, cs.sector, cs.ball, std::nullopt, probe);

        const int first = 370 + static_cast<int>(std::ceil(btk::runtime::harness_setup_ms(cs.sector) / 16.667));
        const std::vector<std::string> cmd = {
            nmo.executable(), "behavior", "run",
            "--physics", "ivp", "--delta", kFrameMsStr, "--seed", "1",
            "--write", folder.string(), "--path", game_dir.string(),
            "-n", std::to_string(cs.frames),
            "--steer", format_steer_xz(cs.steering_xz) + "@" + std::to_string(first),
            "--steer-object", kBallsCsv,
            "--steer-log", (folder / "steer.csv").string(),
            "--physics-log", (folder / "physics.csv").string(),
            base.string(),
        };
        btk::core::ProcessOptions proc_opts;
        proc_opts.cwd = game_dir;
        proc_opts.env_overrides = btk::runtime::harness_run_env(nmo);
        auto res = btk::core::run_process(cmd, proc_opts);
        {
            std::ofstream lf(folder / "runtime.log");
            lf << res.stdout_text << res.stderr_text;
        }

        if (res.exit_code != 0) throw std::runtime_error("scenario simulation failed: " + res.stderr_text);
        const auto play = read_play_run(folder, cs.frames, cs.sector);
        ScenarioCaseReport cr;
        cr.id = cs.id;
        cr.expected = cs.expect;
        cr.first_frame = first;
        cr.last_frame = cs.frames - 1;
        cr.death_frames = play.falls;

        for (const auto& row : play.trace) {
            if (row.frame < first) continue;
            cr.spawn_observed = row.object_name == "Ball_" + cs.ball &&
                std::hypot(row.pos.x - cs.spawn_world.x, row.pos.y - cs.spawn_world.y,
                           row.pos.z - cs.spawn_world.z) < 3;
            break;
        }
        int end = play.falls.empty() ? cr.last_frame : play.falls.front() - 1;
        bool ok = res.exit_code == 0 && cr.spawn_observed &&
                  scenario_actions(cs, play.trace, folder, first, end, cs.expect == "blocked");
        if (cs.expect == "recover") {
            ok = ok && !play.falls.empty();
            if (ok) {
                btk::core::Vec3d checkpoint{};
                if (cs.sector == 1) {
                    checkpoint = {layout.start.first, layout.marker_y + btk::route::kFirstResetAbove, layout.start.second};
                } else {
                    const auto& cp_pos = layout.checkpoints.at(cs.sector - 2).position;
                    checkpoint = {cp_pos.x, cp_pos.y + btk::route::kResetAbove, cp_pos.z};
                }
                const int next = play.falls.size() > 1 ? play.falls[1] : cs.frames;
                auto respawn = std::find_if(play.trace.begin(), play.trace.end(), [&](const auto& row) {
                    return row.frame > play.falls[0] && row.frame < std::min(next, play.falls[0] + 900) &&
                           row.object_name == "Ball_" + cs.ball &&
                           std::hypot(row.pos.x - checkpoint.x, row.pos.y - checkpoint.y, row.pos.z - checkpoint.z) < 3;
                });
                ok = respawn != play.trace.end() &&
                     scenario_actions(cs, play.trace, folder, respawn->frame + 1, next - 1, false, true);
            }
        }
        if (!ok) cr.detail = "Missing spawn, guard, action or recovery evidence";
        cr.status = ok ? "passed" : "failed";
        if (!ok) all_passed = false;
        report.scenarios.push_back(std::move(cr));
    }

    report.status = all_passed ? "passed" : "failed";
    btk::core::write_text_atomic(report.report_path, report.to_json(true) + "\n");
    return report;
}

// ============================================================================
// 2. Shortcuts
// ============================================================================
std::vector<CompiledShortcut> compile_shortcuts(
    yyjson_val* spec_root,
    const btk::route::RouteLayout& layout) {
    if (!spec_root || !yyjson_is_obj(spec_root) ||
        btk::core::json_int(spec_root, "version").value_or(0) != 1) {
        throw std::invalid_argument("shortcut specification needs version 1 and shortcuts");
    }
    yyjson_val* arr = yyjson_obj_get(spec_root, "shortcuts");
    if (!arr || !yyjson_is_arr(arr) || yyjson_arr_size(arr) < 1 || yyjson_arr_size(arr) > 8) {
        throw std::invalid_argument("provide 1..8 authored shortcuts");
    }

    auto resolve_pos = [&](yyjson_val* ref, int dims) -> btk::core::Vec3d {
        if (!ref || !yyjson_is_obj(ref)) throw std::invalid_argument("shortcut position needs owner and at");
        const std::string owner(btk::core::json_str(ref, "owner").value_or(""));
        yyjson_val* atv = yyjson_obj_get(ref, "at");
        if (owner.empty() || !atv || !yyjson_is_arr(atv) || static_cast<int>(yyjson_arr_size(atv)) != dims) {
            throw std::invalid_argument("shortcut position needs valid owner and coordinates");
        }
        btk::core::Vec3d origin{};
        btk::core::Heading2 heading{};
        if (auto it = layout.named.find(owner); it != layout.named.end()) {
            origin = it->second.position;
            heading = it->second.heading;
        } else {
            throw std::invalid_argument("unknown shortcut owner: " + owner);
        }
        const double along = yyjson_get_num(yyjson_arr_get(atv, 0));
        const double aside = yyjson_get_num(yyjson_arr_get(atv, 1));
        const double dy = (dims == 3) ? yyjson_get_num(yyjson_arr_get(atv, 2)) : 0.0;
        const auto r = btk::core::right_of(heading);
        return {
            origin.x + heading.x * along + r.x * aside,
            origin.y + dy,
            origin.z + heading.y * along + r.y * aside,
        };
    };

    auto resolve_anchor = [&](yyjson_val* anc) -> std::pair<std::size_t, int> {
        const auto pt = resolve_pos(anc, 2);
        const std::string owner(btk::core::json_str(anc, "owner").value_or(""));
        int sector = 1;
        if (auto it = layout.named.find(owner); it != layout.named.end()) sector = it->second.sector;
        std::vector<std::size_t> matches;
        for (std::size_t i = 0; i < layout.points3d.size(); ++i) {
            if (std::hypot(layout.points3d[i].x - pt.x, layout.points3d[i].z - pt.z) < 1e-3) {
                matches.push_back(i);
            }
        }
        std::size_t best_idx = 0;
        if (matches.empty()) {
            throw std::invalid_argument("shortcut anchor does not match any route point for owner " + owner);
        }
        const int occ = static_cast<int>(btk::core::json_int(anc, "occurrence").value_or(0));
        if (occ < 0 || static_cast<std::size_t>(occ) >= matches.size()) {
            throw std::invalid_argument("shortcut anchor occurrence out of range");
        }
        best_idx = matches[static_cast<std::size_t>(occ)];
        const int adv = static_cast<int>(btk::core::json_int(anc, "advance").value_or(0));
        if (adv < 0 || adv > 8) throw std::invalid_argument("shortcut anchor advance must be 0..8");
        return {std::min(layout.points3d.empty() ? 0 : layout.points3d.size() - 1,
                         best_idx + static_cast<std::size_t>(adv)),
                sector};
    };

    std::set<std::string> seen_ids;
    std::vector<CompiledShortcut> out;
    std::size_t idx = 0, max = 0;
    yyjson_val* item = nullptr;
    yyjson_arr_foreach(arr, idx, max, item) {
        if (!yyjson_is_obj(item)) throw std::invalid_argument("shortcut must be JSON object");
        const std::string id(btk::core::json_str(item, "id").value_or(""));
        if (id.empty() || !valid_stable_id(id) || id == "normal" || id == "combined" ||
            !seen_ids.insert(id).second) {
            throw std::invalid_argument("shortcuts need unique stable IDs");
        }
        const auto [start_i, sec_a] = resolve_anchor(yyjson_obj_get(item, "leave_after"));
        const auto [end_i, sec_b] = resolve_anchor(yyjson_obj_get(item, "resume_before"));
        if (start_i >= end_i || sec_a != sec_b) {
            throw std::invalid_argument("shortcut must advance within one sector, retaining checkpoints");
        }
        yyjson_val* wps = yyjson_obj_get(item, "waypoints");
        if (!wps || !yyjson_is_arr(wps) || yyjson_arr_size(wps) < 1 || yyjson_arr_size(wps) > 16) {
            throw std::invalid_argument("shortcut needs 1..16 steering waypoints");
        }
        CompiledShortcut cs;
        cs.id = id;
        cs.sector = sec_a;
        cs.start_idx = start_i;
        cs.end_idx = end_i;
        std::size_t wi = 0, wm = 0;
        yyjson_val* wv = nullptr;
        yyjson_arr_foreach(wps, wi, wm, wv) {
            const auto wp_pos = resolve_pos(wv, 2);
            const bool has_hold = yyjson_obj_get(wv, "hold") != nullptr;
            const bool has_drive = yyjson_obj_get(wv, "drive") != nullptr;
            if (has_hold && has_drive) throw std::invalid_argument("waypoint cannot set both hold and drive");
            const int frames = has_drive
                                   ? static_cast<int>(btk::core::json_int(wv, "drive").value_or(0))
                                   : static_cast<int>(btk::core::json_int(wv, "hold").value_or(0));
            if (frames < (has_drive ? 1 : 0) || frames > 600) {
                throw std::invalid_argument("hold needs 0..600 frames; drive needs 1..600");
            }
            cs.waypoints.push_back({wp_pos.x, wp_pos.z, has_drive, frames});
        }
        cs.departure = resolve_pos(yyjson_obj_get(item, "departure"), 3);
        cs.landing = resolve_pos(yyjson_obj_get(item, "landing"), 3);
        if (cs.landing.y >= cs.departure.y - 1.0) {
            throw std::invalid_argument("shortcut landing must descend within its starting sector");
        }
        cs.landing_radius = btk::core::json_num(item, "landing_radius").value_or(0.0);
        cs.minimum_saved_frames = static_cast<int>(btk::core::json_int(item, "minimum_saved_frames").value_or(0));
        if (cs.landing_radius < 0.5 || cs.landing_radius > 4.0 ||
            cs.minimum_saved_frames < 1 || cs.minimum_saved_frames > 12000) {
            throw std::invalid_argument("invalid landing radius or minimum time saving");
        }
        cs.ball = std::string(btk::core::json_str(item, "ball").value_or(""));
        cs.tradeoff = std::string(btk::core::json_str(item, "tradeoff").value_or(""));
        if ((cs.ball != "Wood" && cs.ball != "Stone" && cs.ball != "Paper") || cs.tradeoff.empty()) {
            throw std::invalid_argument("shortcut needs its ball and a tradeoff description");
        }
        out.push_back(std::move(cs));
    }

    std::sort(out.begin(), out.end(), [](const auto& a, const auto& b) {
        return a.start_idx < b.start_idx;
    });
    for (std::size_t i = 1; i < out.size(); ++i) {
        if (out[i - 1].end_idx > out[i].start_idx) {
            throw std::invalid_argument("shortcut ranges overlap");
        }
    }
    return out;
}

std::vector<std::array<double, 2>> splice_shortcut_points(
    const std::vector<btk::core::Vec3d>& base_points,
    const std::vector<CompiledShortcut>& cuts) {
    std::vector<CompiledShortcut> sorted = cuts;
    std::sort(sorted.begin(), sorted.end(), [](const auto& a, const auto& b) {
        return a.start_idx < b.start_idx;
    });
    std::vector<std::array<double, 2>> out;
    std::size_t offset = 0;
    for (const auto& cut : sorted) {
        for (std::size_t i = offset; i <= cut.start_idx && i < base_points.size(); ++i) {
            out.push_back({base_points[i].x, base_points[i].z});
        }
        for (const auto& wp : cut.waypoints) {
            out.push_back({wp.x, wp.z});
        }
        offset = cut.end_idx;
    }
    for (std::size_t i = offset; i < base_points.size(); ++i) {
        out.push_back({base_points[i].x, base_points[i].z});
    }
    return out;
}

std::string ShortcutSuiteReport::to_json(bool pretty) const {
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_strcpy(doc.get(), root, "status", status.c_str());
    yyjson_mut_val* arr = yyjson_mut_arr(doc.get());
    for (const auto& p : profiles) {
        yyjson_mut_val* o = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_strcpy(doc.get(), o, "id", p.id.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), o, "status", p.status.c_str());
        if (p.finish_frame.has_value()) yyjson_mut_obj_add_int(doc.get(), o, "finish_frame", *p.finish_frame);
        yyjson_mut_obj_add_int(doc.get(), o, "saved_frames", p.saved_frames);
        yyjson_mut_obj_add_real(doc.get(), o, "saved_seconds", p.saved_seconds);
        yyjson_mut_val* cps = yyjson_mut_arr(doc.get());
        for (int f : p.checkpoints) yyjson_mut_arr_add_int(doc.get(), cps, f);
        yyjson_mut_obj_add_val(doc.get(), o, "checkpoints", cps);
        yyjson_mut_val* fls = yyjson_mut_arr(doc.get());
        for (int f : p.falls) yyjson_mut_arr_add_int(doc.get(), fls, f);
        yyjson_mut_obj_add_val(doc.get(), o, "falls", fls);
        yyjson_mut_val* mr = yyjson_mut_arr(doc.get());
        for (const auto& s : p.missed_optional_rewards) yyjson_mut_arr_add_strcpy(doc.get(), mr, s.c_str());
        yyjson_mut_obj_add_val(doc.get(), o, "missed_optional_rewards", mr);
        yyjson_mut_val* trs = yyjson_mut_arr(doc.get());
        for (const auto& s : p.tradeoffs) yyjson_mut_arr_add_strcpy(doc.get(), trs, s.c_str());
        yyjson_mut_obj_add_val(doc.get(), o, "tradeoffs", trs);
        yyjson_mut_arr_append(arr, o);
    }
    yyjson_mut_obj_add_val(doc.get(), root, "profiles", arr);
    return doc.dump(pretty ? YYJSON_WRITE_PRETTY : 0);
}

namespace {

btk::core::Vec3d parse_scene_vec3(yyjson_val* arr, const char* label) {
    if (!arr || !yyjson_is_arr(arr) || yyjson_arr_size(arr) != 3) {
        throw std::invalid_argument(std::string(label) + " must be a 3-number array");
    }
    btk::core::Vec3d v{};
    for (int i = 0; i < 3; ++i) {
        yyjson_val* item = yyjson_arr_get(arr, i);
        if (!yyjson_is_num(item) || !std::isfinite(yyjson_get_num(item))) {
            throw std::invalid_argument(std::string(label) + " coordinates must be finite");
        }
        v[i] = yyjson_get_num(item);
    }
    return v;
}

std::optional<SceneShortcutProfileSpec::GoalCheck> parse_scene_goal(yyjson_val* obj) {
    if (!obj) return std::nullopt;
    if (!yyjson_is_obj(obj)) throw std::invalid_argument("goal must be an object");
    SceneShortcutProfileSpec::GoalCheck g;
    g.point = parse_scene_vec3(yyjson_obj_get(obj, "point"), "goal.point");
    g.radius = btk::core::json_num(obj, "radius").value_or(3.0);
    g.height_tolerance = btk::core::json_num(obj, "height_tolerance").value_or(2.0);
    if (!std::isfinite(g.radius) || g.radius <= 0.0 ||
        !std::isfinite(g.height_tolerance) || g.height_tolerance <= 0.0) {
        throw std::invalid_argument("goal radius and height_tolerance must be positive");
    }
    return g;
}

std::vector<ShortcutWaypoint> parse_scene_steer(yyjson_val* arr) {
    if (!arr || !yyjson_is_arr(arr) || yyjson_arr_size(arr) == 0 || yyjson_arr_size(arr) > 512) {
        throw std::invalid_argument("steer must be a non-empty array of 1..512 waypoints");
    }
    std::vector<ShortcutWaypoint> out;
    out.reserve(yyjson_arr_size(arr));
    std::size_t i = 0, n = 0;
    yyjson_val* wv = nullptr;
    yyjson_arr_foreach(arr, i, n, wv) {
        ShortcutWaypoint wp;
        if (yyjson_is_arr(wv)) {
            if (yyjson_arr_size(wv) != 2 || !yyjson_is_num(yyjson_arr_get(wv, 0)) ||
                !yyjson_is_num(yyjson_arr_get(wv, 1))) {
                throw std::invalid_argument("steer array waypoint must be [x, z]");
            }
            wp.x = yyjson_get_num(yyjson_arr_get(wv, 0));
            wp.z = yyjson_get_num(yyjson_arr_get(wv, 1));
        } else if (yyjson_is_obj(wv)) {
            yyjson_val* pt = yyjson_obj_get(wv, "point");
            if (!pt || !yyjson_is_arr(pt) || yyjson_arr_size(pt) != 2 ||
                !yyjson_is_num(yyjson_arr_get(pt, 0)) || !yyjson_is_num(yyjson_arr_get(pt, 1))) {
                throw std::invalid_argument("steer object waypoint requires point: [x, z]");
            }
            wp.x = yyjson_get_num(yyjson_arr_get(pt, 0));
            wp.z = yyjson_get_num(yyjson_arr_get(pt, 1));
            const bool has_hold = yyjson_obj_get(wv, "hold") != nullptr;
            const bool has_drive = yyjson_obj_get(wv, "drive") != nullptr;
            if (has_hold && has_drive) {
                throw std::invalid_argument("steer waypoint cannot set both hold and drive");
            }
            wp.is_drive = has_drive;
            wp.frames = has_drive
                            ? static_cast<int>(btk::core::json_int(wv, "drive").value_or(0))
                            : static_cast<int>(btk::core::json_int(wv, "hold").value_or(0));
            if (wp.frames < (has_drive ? 1 : 0) || wp.frames > 600) {
                throw std::invalid_argument("steer hold needs 0..600 frames; drive needs 1..600");
            }
        } else {
            throw std::invalid_argument("steer waypoint must be [x, z] or an object");
        }
        if (!std::isfinite(wp.x) || !std::isfinite(wp.z)) {
            throw std::invalid_argument("steer waypoint coordinates must be finite");
        }
        out.push_back(wp);
    }
    return out;
}

std::string format_scene_steer_waypoints(const std::vector<ShortcutWaypoint>& wps) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(4);
    for (std::size_t i = 0; i < wps.size(); ++i) {
        if (i > 0) oss << ";";
        oss << wps[i].x << "," << wps[i].z;
        if (wps[i].is_drive) {
            oss << ",1000000,push:" << wps[i].frames;
        } else if (wps[i].frames > 0) {
            oss << ",," << wps[i].frames;
        }
    }
    return oss.str();
}

std::vector<std::string> load_movie_step_commands(const std::filesystem::path& movie_path, int max_frames) {
    auto doc = btk::core::JsonDoc::parse_file(movie_path);
    yyjson_val* root = doc.root();
    if (!root || !yyjson_is_obj(root)) {
        throw std::invalid_argument("movie file must be a JSON object: " + movie_path.string());
    }

    std::vector<int> masks;
    if (yyjson_val* mv = yyjson_obj_get(root, "masks"); mv && yyjson_is_str(mv)) {
        const std::string_view s(yyjson_get_str(mv), yyjson_get_len(mv));
        masks.reserve(s.size());
        for (char c : s) {
            int m = -1;
            if (c >= '0' && c <= '9') m = c - '0';
            else if (c >= 'a' && c <= 'f') m = 10 + (c - 'a');
            else if (c >= 'A' && c <= 'F') m = 10 + (c - 'A');
            if (m < 0 || m > 15) throw std::invalid_argument("invalid hex mask in movie");
            masks.push_back(m);
        }
    } else if (yyjson_val* ins = yyjson_obj_get(root, "inputs"); ins && yyjson_is_arr(ins)) {
        yyjson_val* first_item = yyjson_arr_get_first(ins);
        const auto first_opt = btk::core::json_int(root, "first");
        const auto last_opt = btk::core::json_int(root, "last");
        if ((first_opt && last_opt) || (first_item && yyjson_is_arr(first_item))) {
            const int first = static_cast<int>(first_opt.value_or(1));
            int last = static_cast<int>(last_opt.value_or(first));
            std::size_t i = 0, n = 0;
            yyjson_val* item = nullptr;
            if (!last_opt) {
                yyjson_arr_foreach(ins, i, n, item) {
                    if (yyjson_is_arr(item) && yyjson_arr_size(item) == 3 && yyjson_is_int(yyjson_arr_get(item, 1))) {
                        last = std::max(last, static_cast<int>(yyjson_get_sint(yyjson_arr_get(item, 1))));
                    }
                }
            }
            if (first < 1 || last < first || last - first > 2000000) {
                throw std::invalid_argument("invalid movie first/last range");
            }
            std::vector<int> full(static_cast<std::size_t>(last - first + 1), 0);
            yyjson_arr_foreach(ins, i, n, item) {
                if (!yyjson_is_arr(item) || yyjson_arr_size(item) != 3) {
                    throw std::invalid_argument("movie interval entry must be [from, to, mask]");
                }
                yyjson_val* va = yyjson_arr_get(item, 0);
                yyjson_val* vb = yyjson_arr_get(item, 1);
                yyjson_val* vm = yyjson_arr_get(item, 2);
                if (!yyjson_is_int(va) || !yyjson_is_int(vb) || !yyjson_is_int(vm)) {
                    throw std::invalid_argument("movie interval values must be integers");
                }
                const int a = static_cast<int>(yyjson_get_sint(va));
                const int b = static_cast<int>(yyjson_get_sint(vb));
                const int m = static_cast<int>(yyjson_get_sint(vm));
                if (a < first || b < a || b > last || m < 0 || m > 15) {
                    throw std::invalid_argument("movie interval out of bounds");
                }
                std::fill(full.begin() + (a - first), full.begin() + (b - first + 1), m);
            }
            // In btk.tas.v1, tick `first` is the neutral activation observation before stepping.
            if (full.size() > 1) {
                masks.assign(full.begin() + 1, full.end());
            }
        } else {
            int min_f = std::numeric_limits<int>::max();
            int max_f = -1;
            std::size_t i = 0, n = 0;
            yyjson_val* item = nullptr;
            yyjson_arr_foreach(ins, i, n, item) {
                auto f = btk::core::json_int(item, "frame");
                auto m = btk::core::json_int(item, "mask");
                if (!f || !m || *m < 0 || *m > 15) throw std::invalid_argument("invalid movie input object");
                min_f = std::min(min_f, static_cast<int>(*f));
                max_f = std::max(max_f, static_cast<int>(*f));
            }
            if (max_f >= min_f) {
                masks.assign(static_cast<std::size_t>(max_f - min_f + 1), 0);
                yyjson_arr_foreach(ins, i, n, item) {
                    const int f = static_cast<int>(*btk::core::json_int(item, "frame"));
                    const int m = static_cast<int>(*btk::core::json_int(item, "mask"));
                    masks[static_cast<std::size_t>(f - min_f)] = m;
                }
            }
        }
    } else {
        throw std::invalid_argument("unsupported movie format: " + movie_path.string());
    }

    if (masks.empty()) {
        throw std::invalid_argument("movie has no stepped input frames: " + movie_path.string());
    }
    if (max_frames > 0 && static_cast<int>(masks.size()) > max_frames) {
        masks.resize(static_cast<std::size_t>(max_frames));
    }

    std::vector<std::string> cmds;
    for (std::size_t i = 0; i < masks.size();) {
        std::size_t j = i + 1;
        while (j < masks.size() && masks[j] == masks[i]) ++j;
        cmds.push_back("step " + std::to_string(j - i) + " " + std::to_string(masks[i]));
        i = j;
    }
    return cmds;
}

std::vector<TraceRow> read_ball_rows_from_physics_csv(const std::filesystem::path& csv_path) {
    std::vector<TraceRow> rows;
    std::ifstream in(csv_path);
    std::string line;
    while (std::getline(in, line)) {
        if (line.find("\"Ball_") == std::string::npos) continue;
        std::istringstream ss(line);
        std::array<std::string, 19> fields;
        bool ok = true;
        for (auto& f : fields) {
            if (!std::getline(ss, f, ',')) {
                ok = false;
                break;
            }
        }
        if (!ok) continue;
        if (fields[2] != "\"Ball_Wood\"" && fields[2] != "\"Ball_Stone\"" && fields[2] != "\"Ball_Paper\"") {
            continue;
        }
        TraceRow r;
        r.frame = std::stoi(fields[0]) + 1;
        r.object_id = std::stoi(fields[1]);
        r.object_name = fields[2].substr(1, fields[2].size() - 2);
        r.pos = {std::stod(fields[15]), std::stod(fields[16]), std::stod(fields[17])};
        rows.push_back(std::move(r));
    }
    return rows;
}

ShortcutSuiteReport run_scene_shortcut_suite(
    const std::filesystem::path& source_path,
    const std::filesystem::path& shortcuts_json,
    const std::filesystem::path& out_dir,
    const btk::core::Nmo& nmo,
    const std::filesystem::path& game_dir) {
    ShortcutSuiteReport report;
    report.report_path = out_dir / "shortcuts.json";

    auto sc_doc = btk::core::JsonDoc::parse_file(shortcuts_json);
    const auto spec = compile_scene_shortcuts(sc_doc.root(), shortcuts_json.parent_path());

    std::filesystem::path packed_nmo;
    if (std::filesystem::is_regular_file(source_path)) {
        packed_nmo = source_path;
    } else {
        if (btk::core::inspect_project(source_path).status != "passed" ||
            check_resources(source_path, game_dir).status == "failed") {
            throw std::runtime_error("shortcut source or native resources are stale; rebuild first");
        }
        packed_nmo = out_dir / "_packed_level.nmo";
        btk::extract::ReleasePackOptions popts;
        popts.check = false;
        btk::extract::pack_release(source_path, packed_nmo, nmo, popts);
    }

    std::vector<SceneShortcutProfileSpec> profiles;
    profiles.push_back(spec.baseline);
    for (const auto& s : spec.shortcuts) profiles.push_back(s);

    std::optional<int> baseline_finish;
    bool all_passed = true;

    for (std::size_t idx = 0; idx < profiles.size(); ++idx) {
        const auto& prof = profiles[idx];
        const bool is_baseline = (idx == 0);
        const auto folder = out_dir / prof.id;
        std::filesystem::create_directories(folder);

        bool run_ok = false;
        std::optional<int> finished_frame;
        std::vector<int> checkpoints;
        std::vector<int> falls;
        std::vector<TraceRow> trace_rows;

        if (prof.movie.has_value()) {
            const auto steps = load_movie_step_commands(*prof.movie, prof.frames);
            const auto phys_log = folder / "physics.csv";
            std::vector<btk::runtime::State> states;
            const auto res = btk::runtime::replay_control_commands(
                nmo, game_dir, packed_nmo, steps, prof.sector, prof.ball, true, phys_log, &states);
            run_ok = (res.exit_code == 0 && states.size() >= 1);
            int prev_cp = states.empty() ? 0 : states.front().checkpoints;
            int prev_deaths = states.empty() ? 0 : states.front().deaths;
            for (std::size_t si = 1; si < states.size(); ++si) {
                const auto& st = states[si];
                while (prev_cp < st.checkpoints) {
                    checkpoints.push_back(st.frame);
                    ++prev_cp;
                }
                while (prev_deaths < st.deaths) {
                    falls.push_back(st.frame);
                    ++prev_deaths;
                }
                if (st.finished && !finished_frame.has_value()) {
                    finished_frame = st.frame;
                }
            }
            if (std::filesystem::is_regular_file(phys_log)) {
                trace_rows = read_ball_rows_from_physics_csv(phys_log);
            }
        } else {
            const auto base = btk::runtime::ensure_harness(nmo, prof.sector, prof.ball);
            std::filesystem::copy_file(packed_nmo, folder / "Level_01.NMO",
                                       std::filesystem::copy_options::overwrite_existing);
            if (std::filesystem::is_directory(source_path) &&
                std::filesystem::is_regular_file(source_path / "manifest.json")) {
                std::filesystem::copy_file(source_path / "manifest.json", folder / "manifest.json",
                                           std::filesystem::copy_options::overwrite_existing);
            }
            const std::vector<std::string> cmd = {
                nmo.executable(), "behavior", "run",
                "--physics", "ivp", "--delta", kFrameMsStr, "--seed", "1",
                "--write", folder.string(), "--path", game_dir.string(),
                "-n", std::to_string(prof.frames),
                "--steer", format_scene_steer_waypoints(prof.steer) + "@" + std::to_string(btk::runtime::kSteerFrom),
                "--steer-object", kBallsCsv,
                "--steer-log", (folder / "steer.csv").string(),
                "--physics-log", (folder / "physics.csv").string(),
                base.string(),
            };
            btk::core::ProcessOptions proc_opts;
            proc_opts.cwd = game_dir;
            proc_opts.env_overrides = btk::runtime::harness_run_env(nmo);
            const auto res = btk::core::run_process(cmd, proc_opts);
            {
                std::ofstream lf(folder / "run.log");
                lf << res.stdout_text << res.stderr_text;
            }
            run_ok = (res.exit_code == 0);
            const auto play = read_play_run(folder, prof.frames, prof.sector);
            finished_frame = play.finished_frame;
            checkpoints = play.checkpoint_frames;
            falls = play.falls;
            trace_rows = play.trace;
        }

        if (prof.goal.has_value()) {
            finished_frame.reset();
            const int cutoff = falls.empty() ? std::numeric_limits<int>::max() : falls.front();
            for (const auto& r : trace_rows) {
                if (r.frame >= cutoff) break;
                const double xz = std::hypot(r.pos.x - prof.goal->point.x, r.pos.z - prof.goal->point.z);
                const double dy = std::abs(r.pos.y - prof.goal->point.y);
                if (xz <= prof.goal->radius && dy <= prof.goal->height_tolerance) {
                    finished_frame = r.frame;
                    break;
                }
            }
        }

        bool landing_ok = true;
        if (prof.landing.has_value()) {
            std::vector<TraceRow> ball_rows;
            for (const auto& r : trace_rows) {
                if (r.object_name == "Ball_" + prof.ball &&
                    (!finished_frame.has_value() || r.frame <= *finished_frame)) {
                    ball_rows.push_back(r);
                }
            }
            landing_ok = observe_landing(prof.id, prof.landing->departure, prof.landing->landing,
                                         prof.landing->radius, ball_rows).status == "passed";
        }

        if (is_baseline) baseline_finish = finished_frame;
        const int saving = (!is_baseline && baseline_finish.has_value() && finished_frame.has_value())
                               ? (*baseline_finish - *finished_frame)
                               : 0;

        const bool completed_clean =
            run_ok &&
            finished_frame.has_value() &&
            falls.empty() &&
            static_cast<int>(checkpoints.size()) >= prof.require_checkpoints &&
            landing_ok;

        bool passed = false;
        if (is_baseline) {
            passed = completed_clean;
        } else if (prof.expect == "blocked") {
            passed = run_ok && !completed_clean;
        } else {
            passed = completed_clean && baseline_finish.has_value() && saving >= prof.min_saved_frames;
        }
        if (!passed) all_passed = false;

        ShortcutProfileReport pr;
        pr.id = prof.id;
        pr.status = passed ? "passed" : "failed";
        pr.finish_frame = finished_frame;
        pr.saved_frames = saving;
        pr.saved_seconds = saving * 16.667 / 1000.0;
        pr.checkpoints = std::move(checkpoints);
        pr.falls = std::move(falls);
        if (!prof.tradeoff.empty()) pr.tradeoffs.push_back(prof.tradeoff);
        report.profiles.push_back(std::move(pr));
    }

    report.status = all_passed ? "passed" : "failed";
    btk::core::write_text_atomic(report.report_path, report.to_json(true) + "\n");
    return report;
}

} // namespace

CompiledSceneShortcuts compile_scene_shortcuts(
    yyjson_val* spec_root,
    const std::filesystem::path& spec_dir) {
    if (!spec_root || !yyjson_is_obj(spec_root) || btk::core::json_int(spec_root, "version") != 1) {
        throw std::invalid_argument("expected a v1 scene shortcuts specification");
    }
    const int default_cps = static_cast<int>(btk::core::json_int(spec_root, "require_checkpoints").value_or(0));
    if (default_cps < 0 || default_cps > 64) {
        throw std::invalid_argument("require_checkpoints must be in 0..64");
    }
    const auto default_goal = parse_scene_goal(yyjson_obj_get(spec_root, "goal"));

    auto parse_profile = [&](yyjson_val* obj, bool is_baseline,
                             const SceneShortcutProfileSpec* fallback) -> SceneShortcutProfileSpec {
        if (!obj || !yyjson_is_obj(obj)) {
            throw std::invalid_argument(is_baseline ? "baseline must be an object" : "shortcut entry must be an object");
        }
        SceneShortcutProfileSpec p;
        p.id = std::string(btk::core::json_str(obj, "id").value_or(is_baseline ? "normal" : ""));
        if (!valid_stable_id(p.id)) {
            throw std::invalid_argument("invalid shortcut profile id: " + p.id);
        }
        p.ball = std::string(btk::core::json_str(obj, "ball").value_or(fallback ? fallback->ball : "Wood"));
        if (p.ball != "Wood" && p.ball != "Stone" && p.ball != "Paper") {
            throw std::invalid_argument("invalid ball in profile " + p.id);
        }
        p.sector = static_cast<int>(btk::core::json_int(obj, "sector").value_or(fallback ? fallback->sector : 1));
        if (p.sector < 1 || p.sector > 64) {
            throw std::invalid_argument("invalid sector in profile " + p.id);
        }
        p.frames = static_cast<int>(btk::core::json_int(obj, "frames").value_or(fallback ? fallback->frames : 6000));
        if (p.frames < 60 || p.frames > 24000) {
            throw std::invalid_argument("frames must be in 60..24000 for profile " + p.id);
        }
        p.require_checkpoints = static_cast<int>(
            btk::core::json_int(obj, "require_checkpoints").value_or(default_cps));
        if (p.require_checkpoints < 0 || p.require_checkpoints > 64) {
            throw std::invalid_argument("require_checkpoints out of range for profile " + p.id);
        }
        p.goal = yyjson_obj_get(obj, "goal") ? parse_scene_goal(yyjson_obj_get(obj, "goal")) : default_goal;
        p.tradeoff = std::string(btk::core::json_str(obj, "tradeoff").value_or(""));

        if (is_baseline) {
            p.expect = "baseline";
            p.min_saved_frames = 0;
        } else {
            p.expect = std::string(btk::core::json_str(obj, "expect").value_or("faster"));
            if (p.expect != "faster" && p.expect != "blocked") {
                throw std::invalid_argument("expect must be faster or blocked for profile " + p.id);
            }
            const auto min_opt = btk::core::json_int(obj, "min_saved_frames")
                                     ? btk::core::json_int(obj, "min_saved_frames")
                                     : btk::core::json_int(obj, "minimum_saved_frames");
            p.min_saved_frames = static_cast<int>(min_opt.value_or(p.expect == "faster" ? 1 : 0));
            if (p.expect == "faster" && (p.min_saved_frames < 1 || p.min_saved_frames > 24000)) {
                throw std::invalid_argument("faster shortcut requires min_saved_frames in 1..24000");
            }
            if (p.expect == "blocked" && (p.min_saved_frames < 0 || p.min_saved_frames > 24000)) {
                throw std::invalid_argument("blocked shortcut min_saved_frames out of range");
            }
        }

        const bool has_movie = yyjson_obj_get(obj, "movie") != nullptr;
        const bool has_steer = yyjson_obj_get(obj, "steer") != nullptr;
        if (int(has_movie) + int(has_steer) != 1) {
            throw std::invalid_argument("profile " + p.id + " requires exactly one of movie or steer");
        }
        if (has_movie) {
            auto mp = btk::core::json_str(obj, "movie");
            if (!mp || mp->empty()) {
                throw std::invalid_argument("profile " + p.id + " movie path must be non-empty");
            }
            std::filesystem::path resolved(*mp);
            if (resolved.is_relative() && !spec_dir.empty()) {
                resolved = spec_dir / resolved;
            }
            p.movie = std::move(resolved);
        } else {
            p.steer = parse_scene_steer(yyjson_obj_get(obj, "steer"));
        }

        yyjson_val* dep = yyjson_obj_get(obj, "departure");
        yyjson_val* land = yyjson_obj_get(obj, "landing");
        if (dep || land) {
            if (!dep || !land) {
                throw std::invalid_argument("profile " + p.id + " must set both departure and landing");
            }
            SceneShortcutProfileSpec::LandingCheck lc;
            lc.departure = parse_scene_vec3(dep, "departure");
            lc.landing = parse_scene_vec3(land, "landing");
            if (lc.landing.y >= lc.departure.y - 1.0) {
                throw std::invalid_argument("shortcut landing must descend below departure");
            }
            lc.radius = btk::core::json_num(obj, "landing_radius").value_or(3.0);
            if (!std::isfinite(lc.radius) || lc.radius < 0.5 || lc.radius > 8.0) {
                throw std::invalid_argument("landing_radius must be in [0.5, 8.0]");
            }
            p.landing = lc;
        }
        return p;
    };

    CompiledSceneShortcuts out;
    out.baseline = parse_profile(yyjson_obj_get(spec_root, "baseline"), true, nullptr);

    yyjson_val* arr = yyjson_obj_get(spec_root, "shortcuts");
    if (!arr || !yyjson_is_arr(arr) || yyjson_arr_size(arr) < 1 || yyjson_arr_size(arr) > 16) {
        throw std::invalid_argument("expected 1..16 shortcuts");
    }
    std::set<std::string> seen{out.baseline.id};
    std::size_t i = 0, n = 0;
    yyjson_val* item = nullptr;
    yyjson_arr_foreach(arr, i, n, item) {
        auto sc = parse_profile(item, false, &out.baseline);
        if (!seen.insert(sc.id).second) {
            throw std::invalid_argument("duplicate shortcut id: " + sc.id);
        }
        out.shortcuts.push_back(std::move(sc));
    }
    return out;
}

ShortcutSuiteReport run_shortcut_suite(
    const std::filesystem::path& source_dir,
    const std::filesystem::path& shortcuts_json,
    const std::filesystem::path& out_dir,
    const btk::core::Nmo& nmo,
    const std::filesystem::path& game_dir) {
    std::filesystem::create_directories(out_dir);
    const bool is_route_project =
        std::filesystem::is_directory(source_dir) &&
        std::filesystem::is_regular_file(source_dir / "route.json");
    if (!is_route_project) {
        return run_scene_shortcut_suite(source_dir, shortcuts_json, out_dir, nmo, game_dir);
    }

    ShortcutSuiteReport report;
    report.report_path = out_dir / "shortcuts.json";

    if (btk::core::inspect_project(source_dir).status != "passed" ||
        check_resources(source_dir, game_dir).status == "failed") {
        throw std::runtime_error("shortcut source or native resources are stale; rebuild first");
    }

    auto route_doc = btk::core::JsonDoc::parse_file(source_dir / "route.json");
    const auto layout = btk::route::layout_route(route_doc.root());
    auto sc_doc = btk::core::JsonDoc::parse_file(shortcuts_json);
    const auto cuts = compile_shortcuts(sc_doc.root(), layout);

    const auto packed_nmo = out_dir / "_packed_level.nmo";
    btk::extract::ReleasePackOptions popts;
    popts.check = false;
    btk::extract::pack_release(source_dir, packed_nmo, nmo, popts);
    const auto base = btk::runtime::ensure_harness(nmo, 1, btk::runtime::project_sector_ball(source_dir, 1));

    std::vector<std::pair<std::string, std::vector<CompiledShortcut>>> profiles;
    profiles.emplace_back("normal", std::vector<CompiledShortcut>{});
    for (const auto& c : cuts) profiles.emplace_back(c.id, std::vector<CompiledShortcut>{c});
    profiles.emplace_back("combined", cuts);

    std::optional<int> normal_finish;
    bool all_passed = true;
    for (const auto& [pid, selected] : profiles) {
        const auto folder = out_dir / pid;
        std::filesystem::create_directories(folder);
        std::filesystem::copy_file(packed_nmo, folder / "Level_01.NMO",
                                   std::filesystem::copy_options::overwrite_existing);
        if (std::filesystem::is_regular_file(source_dir / "manifest.json")) {
            std::filesystem::copy_file(source_dir / "manifest.json", folder / "manifest.json",
                                       std::filesystem::copy_options::overwrite_existing);
        }

        const std::vector<std::string> cmd = {
            nmo.executable(), "behavior", "run",
            "--physics", "ivp", "--delta", kFrameMsStr, "--seed", "1",
            "--write", folder.string(), "--path", game_dir.string(),
            "-n", "24000",
            "--steer", format_shortcut_steer(layout.points3d, selected) + "@" + std::to_string(btk::runtime::kSteerFrom),
            "--steer-object", kBallsCsv,
            "--steer-log", (folder / "steer.csv").string(),
            "--physics-log", (folder / "physics.csv").string(),
            base.string(),
        };
        btk::core::ProcessOptions proc_opts;
        proc_opts.cwd = game_dir;
        proc_opts.env_overrides = btk::runtime::harness_run_env(nmo);
        auto res = btk::core::run_process(cmd, proc_opts);
        {
            std::ofstream lf(folder / "run.log");
            lf << res.stdout_text << res.stderr_text;
        }
        const auto play = read_play_run(folder, 24000, 1);
        if (pid == "normal") normal_finish = play.finished_frame;

        const int saving = (normal_finish.has_value() && play.finished_frame.has_value())
                               ? (*normal_finish - *play.finished_frame)
                               : 0;
        bool landings_ok = true;
        for (const auto& cut : selected) {
            std::vector<TraceRow> ball_rows;
            for (const auto& r : play.trace) {
                if (r.object_name == "Ball_" + cut.ball &&
                    (!play.finished_frame.has_value() || r.frame <= *play.finished_frame)) {
                    ball_rows.push_back(r);
                }
            }
            if (observe_landing(cut.id, cut.departure, cut.landing, cut.landing_radius, ball_rows).status != "passed") {
                landings_ok = false;
            }
        }
        bool contracts_ok = true;
        if (std::filesystem::is_regular_file(source_dir / "gameplay_contracts.json")) {
            try {
                auto cdoc = btk::core::JsonDoc::parse_file(source_dir / "gameplay_contracts.json");
                if (yyjson_val* req = yyjson_obj_get(cdoc.root(), "required_checkpoints"); req && yyjson_is_int(req)) {
                    if (static_cast<int>(play.checkpoint_frames.size()) < yyjson_get_sint(req)) contracts_ok = false;
                }
            } catch (...) {
            }
        }
        int min_save = 0;
        for (const auto& c : selected) min_save += c.minimum_saved_frames;
        bool passed = (res.exit_code == 0) &&
                      play.finished_frame.has_value() &&
                      play.falls.empty() &&
                      play.checkpoint_frames.size() + 1 == layout.sectors.size() &&
                      landings_ok &&
                      contracts_ok &&
                      (selected.empty() ? play.missed_rewards.empty() : saving >= min_save);
        if (!passed) all_passed = false;

        ShortcutProfileReport pr;
        pr.id = pid;
        pr.status = passed ? "passed" : "failed";
        pr.finish_frame = play.finished_frame;
        pr.saved_frames = saving;
        pr.saved_seconds = saving * 16.667 / 1000.0;
        pr.checkpoints = play.checkpoint_frames;
        pr.falls = play.falls;
        pr.missed_optional_rewards = play.missed_rewards;
        for (const auto& c : selected) pr.tradeoffs.push_back(c.tradeoff);
        report.profiles.push_back(std::move(pr));
    }

    report.status = all_passed ? "passed" : "failed";
    btk::core::write_text_atomic(report.report_path, report.to_json(true) + "\n");
    return report;
}

// ============================================================================
// 3. Native Mechanism Motion Probes
// ============================================================================
const std::vector<NativeMotionProbeSpec>& native_motion_probe_specs() {
    static const std::vector<NativeMotionProbeSpec> kSpecs = {
        {"Pusher",   {-12.0, -1.0,  0.65}, {  0.0, -1.0,   0.65}, "Stone"},
        {"Lift",     {  3.0, -6.0,  0.0 }, {  0.0, -6.0,   0.0 }, "Wood"},
        {"Swing",    {  3.0,  2.0,  0.0 }, { -3.0,  2.0,   0.0 }, "Wood"},
        {"Flaps",    { -0.5,  3.0, -3.0 }, { -4.0,  3.0,  -3.0 }, "Stone"},
        {"Plates",   {  1.0,  3.0,  0.0 }, { -4.0,  3.0,   0.0 }, "Stone"},
        {"Seesaw",   {  5.0,  7.0,  0.0 }, { -5.0,  7.0,   0.0 }, "Stone"},
        {"StoneBox", { -7.7, -4.0, 15.0 }, { -7.7, -4.0, -15.0 }, "Stone"},
    };
    return kSpecs;
}

std::string NativeMotionProbeReport::to_json(bool pretty) const {
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_strcpy(doc.get(), root, "resource", resource.c_str());
    yyjson_mut_obj_add_strcpy(doc.get(), root, "kind", kind.c_str());
    yyjson_mut_obj_add_strcpy(doc.get(), root, "status", status.c_str());
    yyjson_mut_obj_add_strcpy(doc.get(), root, "source_sha256", source_sha256.c_str());
    yyjson_mut_obj_add_bool(doc.get(), root, "original_unchanged", original_unchanged);
    yyjson_mut_obj_add_bool(doc.get(), root, "level_copy_identical", level_copy_identical);
    yyjson_mut_obj_add_bool(doc.get(), root, "spawn_observed", spawn_observed);
    yyjson_mut_val* da = yyjson_mut_arr(doc.get());
    for (const auto& b : displaced_bodies) yyjson_mut_arr_add_strcpy(doc.get(), da, b.c_str());
    yyjson_mut_obj_add_val(doc.get(), root, "displaced_bodies", da);
    if (!error.empty()) yyjson_mut_obj_add_strcpy(doc.get(), root, "error", error.c_str());
    return doc.dump(pretty ? YYJSON_WRITE_PRETTY : 0);
}

std::string NativeMotionSuiteReport::to_json(bool pretty) const {
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_strcpy(doc.get(), root, "status", status.c_str());
    yyjson_mut_obj_add_bool(doc.get(), root, "complete", complete);
    yyjson_mut_val* arr = yyjson_mut_arr(doc.get());
    for (const auto& p : probes) {
        auto pd = btk::core::JsonDoc::parse(p.to_json(false));
        yyjson_mut_arr_append(arr, yyjson_val_mut_copy(doc.get(), pd.root()));
    }
    yyjson_mut_obj_add_val(doc.get(), root, "probes", arr);
    return doc.dump(pretty ? YYJSON_WRITE_PRETTY : 0);
}

NativeMotionProbeReport probe_native_motion(
    std::string_view resource_name,
    const std::filesystem::path& game_dir,
    const std::filesystem::path& out_dir,
    const btk::core::Nmo& nmo,
    int frames,
    bool recovery) {
    if (recovery && resource_name != "Plates") {
        throw std::invalid_argument("The recovery scenario currently covers Plates only");
    }
    const NativeMotionProbeSpec* pspec = nullptr;
    for (const auto& s : native_motion_probe_specs()) {
        if (s.resource == resource_name) { pspec = &s; break; }
    }
    if (!pspec) throw std::invalid_argument("unknown native motion probe: " + std::string(resource_name));

    NativeMotionProbeReport rep;
    rep.resource = pspec->resource;

    auto cat_txt = btk::core::load_asset_text("data/resource_catalog.json");
    if (!cat_txt.has_value()) throw std::runtime_error("missing embedded data/resource_catalog.json");
    auto cat_doc = btk::core::JsonDoc::parse(*cat_txt);
    yyjson_val* res_entry = nullptr;
    if (yyjson_val* items = yyjson_obj_get(cat_doc.root(), "resources"); items && yyjson_is_obj(items)) {
        res_entry = yyjson_obj_get(items, pspec->resource.c_str());
    } else if (yyjson_is_obj(cat_doc.root())) {
        res_entry = yyjson_obj_get(cat_doc.root(), pspec->resource.c_str());
    }
    if (!res_entry || !yyjson_is_obj(res_entry)) {
        throw std::runtime_error("resource catalog entry missing for " + pspec->resource);
    }

    yyjson_val* parts = yyjson_obj_get(res_entry, "parts");
    yyjson_val* p0 = (parts && yyjson_is_arr(parts)) ? yyjson_arr_get(parts, 0) : nullptr;
    yyjson_val* ext = p0 ? yyjson_obj_get(p0, "extract") : nullptr;
    yyjson_val* pl = yyjson_obj_get(res_entry, "placement");
    const std::string file_rel(btk::core::json_str(ext, "file").value_or(""));
    const std::string obj_name(btk::core::json_str(ext, "object").value_or(""));
    rep.kind = std::string(btk::core::json_str(pl, "module").value_or(""));

    const std::filesystem::path source = game_dir / file_rel;
    if (!std::filesystem::is_regular_file(source)) {
        throw std::runtime_error("retail level not found for probe: " + source.string());
    }

    const auto groups = nmo.groups(source);
    const auto lobjs = btk::extract::level_objects(source, nmo);
    btk::core::Vec3d marker_pos{};
    double marker_yaw = 0.0;
    int sector = 1;
    bool found_marker = false;
    for (const auto& obj : lobjs) {
        if (obj.name == obj_name) {
            marker_pos = {obj.matrix[12], obj.matrix[13], obj.matrix[14]};
            marker_yaw = std::atan2(obj.matrix[8], obj.matrix[0]) * 180.0 / kPi;
            for (const auto& g : obj.groups) {
                if (g.rfind("Sector_", 0) == 0 && g.size() > 7) {
                    try { sector = std::stoi(g.substr(7)); } catch (...) {}
                }
            }
            found_marker = true;
            break;
        }
    }
    if (!found_marker) throw std::runtime_error("native marker not found: " + obj_name);

    const auto start = place_local(pspec->local_start, marker_pos, marker_yaw);
    const auto target = place_local(pspec->local_target, marker_pos, marker_yaw);

    std::filesystem::create_directories(out_dir);
    {
        std::error_code ec;
        std::filesystem::remove(out_dir / "steer.csv", ec);
        std::filesystem::remove(out_dir / "physics.csv", ec);
    }
    const std::filesystem::path level_copy = out_dir / "Level_01.NMO";
    rep.source_sha256 = btk::core::sha256_file(source);
    std::filesystem::copy_file(source, level_copy, std::filesystem::copy_options::overwrite_existing);

    const std::filesystem::path base = out_dir / "probe_base.cmo";
    btk::runtime::ProbePlacement probe_place;
    probe_place.game = game_dir;
    probe_place.position = start;
    probe_place.delay_frames = 0;
    btk::runtime::write_harness(base, nmo, sector, pspec->ball, std::nullopt, probe_place);

    const int first = 370 + static_cast<int>(std::ceil(btk::runtime::harness_setup_ms(sector) / 16.667));
    std::ostringstream steer;
    steer << std::fixed << std::setprecision(4)
          << start.x << "," << start.z << ";" << target.x << "," << target.z
          << ",,push:500@" << first;

    const std::vector<std::string> cmd = {
        nmo.executable(), "behavior", "run",
        "--physics", "ivp", "--delta", kFrameMsStr, "--seed", "1",
        "--write", out_dir.string(), "--path", game_dir.string(),
        "-n", std::to_string(frames),
        "--steer", steer.str(),
        "--steer-object", kBallsCsv,
        "--steer-log", (out_dir / "steer.csv").string(),
        "--physics-log", (out_dir / "physics.csv").string(),
        base.string(),
    };
    btk::core::ProcessOptions proc_opts;
    proc_opts.cwd = game_dir;
    proc_opts.env_overrides = btk::runtime::harness_run_env(nmo);
    auto proc = btk::core::run_process(cmd, proc_opts);
    {
        std::ofstream lf(out_dir / "runtime.log");
        lf << proc.stdout_text << proc.stderr_text;
    }

    const auto rows = read_trace_csv(out_dir / "steer.csv");
    rep.spawn_observed = !rows.empty() && rows.front().object_name == "Ball_" + pspec->ball &&
                         std::hypot(rows.front().pos.x - start.x, rows.front().pos.y - start.y,
                                    rows.front().pos.z - start.z) < 3.0;

    // Inspect physics.csv translation columns (cols[15..17] = m12, m13, m14) for displaced non-ball bodies
    // and optional Plates recovery (displaced -> death -> rest pose -> respawn).
    std::map<std::string, btk::core::Vec3d> first_body_pos;
    std::set<std::string> moved_bodies;
    std::map<std::string, int> first_displaced_frame;
    std::map<std::string, int> rest_streak;
    bool recovered_rest = !recovery;
    if (std::ifstream pf(out_dir / "physics.csv"); pf) {
        std::string line;
        std::getline(pf, line); // header
        while (std::getline(pf, line)) {
            std::vector<std::string> cols;
            std::size_t p = 0;
            while (p <= line.size()) {
                auto c = line.find(',', p);
                cols.push_back(c == std::string::npos ? line.substr(p) : line.substr(p, c - p));
                if (c == std::string::npos) break;
                p = c + 1;
            }
            if (cols.size() < 18) continue;
            std::string bname = cols[2];
            if (bname.size() >= 2 && bname.front() == '"' && bname.back() == '"') {
                bname = bname.substr(1, bname.size() - 2);
            }
            if (bname.rfind("Ball_", 0) == 0) continue;
            try {
                const int frame = std::stoi(cols[0]);
                const btk::core::Vec3d pos{std::stod(cols[15]), std::stod(cols[16]), std::stod(cols[17])};
                auto it = first_body_pos.find(bname);
                if (it == first_body_pos.end()) {
                    first_body_pos.emplace(bname, pos);
                } else {
                    const double disp = btk::core::v_len(btk::core::v_sub(pos, it->second));
                    if (disp > 0.05) {
                        moved_bodies.insert(bname);
                        first_displaced_frame.emplace(bname, frame);
                        rest_streak[bname] = 0;
                    } else if (recovery && first_displaced_frame.count(bname) > 0 && disp < 0.15) {
                        if (++rest_streak[bname] >= 30) recovered_rest = true;
                    }
                }
            } catch (...) {
            }
        }
    }
    bool recovery_ok = true;
    if (recovery) {
        const auto play = read_play_run(out_dir, frames, sector);
        const bool had_death = !play.falls.empty();
        bool respawned = false;
        if (had_death) {
            const int d0 = play.falls.front();
            for (const auto& r : rows) {
                if (r.frame > d0 + 10 && r.object_name == "Ball_" + pspec->ball) {
                    respawned = true;
                    break;
                }
            }
        }
        recovery_ok = had_death && respawned && recovered_rest;
    }
    rep.displaced_bodies.assign(moved_bodies.begin(), moved_bodies.end());
    rep.original_unchanged = (btk::core::sha256_file(source) == rep.source_sha256);
    rep.level_copy_identical = (btk::core::sha256_file(level_copy) == rep.source_sha256);
    rep.status = (proc.exit_code == 0 && rep.original_unchanged && rep.level_copy_identical &&
                  rep.spawn_observed && !rep.displaced_bodies.empty() && recovery_ok)
                     ? "passed"
                     : "failed";
    btk::core::write_text_atomic(out_dir / "validation.json", rep.to_json(true) + "\n");
    return rep;
}

NativeMotionSuiteReport run_native_motion_probes(
    const std::filesystem::path& game_dir,
    const std::filesystem::path& out_dir,
    const btk::core::Nmo& nmo,
    const std::vector<std::string>& resources,
    int frames,
    bool recovery) {
    std::vector<std::string> targets = resources;
    if (targets.empty()) {
        for (const auto& s : native_motion_probe_specs()) targets.push_back(s.resource);
    }
    std::filesystem::create_directories(out_dir);
    NativeMotionSuiteReport suite;
    suite.report_path = out_dir / "validation.json";
    for (const auto& name : targets) {
        try {
            suite.probes.push_back(probe_native_motion(name, game_dir, out_dir / name, nmo, frames, recovery));
        } catch (const std::exception& e) {
            NativeMotionProbeReport failed;
            failed.resource = name;
            failed.status = "failed";
            failed.error = e.what();
            std::filesystem::create_directories(out_dir / name);
            btk::core::write_text_atomic(out_dir / name / "validation.json", failed.to_json(true) + "\n");
            suite.probes.push_back(std::move(failed));
        }
    }
    suite.complete = (suite.probes.size() == targets.size());
    bool all_ok = !suite.probes.empty();
    for (const auto& p : suite.probes) if (p.status != "passed") all_ok = false;
    suite.status = all_ok ? "passed" : "failed";
    btk::core::write_text_atomic(suite.report_path, suite.to_json(true) + "\n");
    return suite;
}

// ============================================================================
// 4. Deterministic Pool Search Verification
// ============================================================================
std::string pool_observation_digest(yyjson_val* snapshot_obj) {
    if (!snapshot_obj || !yyjson_is_obj(snapshot_obj)) {
        throw std::invalid_argument("snapshot must be a JSON object");
    }
    yyjson_val* play = yyjson_obj_get(snapshot_obj, "gameplay");
    yyjson_val* ball = yyjson_obj_get(snapshot_obj, "ball");
    yyjson_val* ivp_bits = yyjson_obj_get(snapshot_obj, "ivp_bits");
    yyjson_val* ivp = ivp_bits ? ivp_bits : yyjson_obj_get(snapshot_obj, "ivp");
    const bool use_bits = (ivp_bits != nullptr);

    std::map<uint32_t, std::vector<uint8_t>> rows;
    if (ivp && yyjson_is_arr(ivp)) {
        std::size_t idx = 0, max = 0;
        yyjson_val* row = nullptr;
        yyjson_arr_foreach(ivp, idx, max, row) {
            if (!yyjson_is_arr(row) || yyjson_arr_size(row) < 17) continue;
            const uint32_t eid = static_cast<uint32_t>(yyjson_get_uint(yyjson_arr_get(row, 0)));
            std::vector<uint8_t> packed;
            packed.reserve(16 + 13 * 8);
            for (int k = 0; k < 4; ++k) {
                pack_u32_le(packed, static_cast<uint32_t>(yyjson_get_uint(yyjson_arr_get(row, static_cast<std::size_t>(k)))));
            }
            for (int k = 4; k < 17; ++k) {
                yyjson_val* elem = yyjson_arr_get(row, static_cast<std::size_t>(k));
                if (use_bits) pack_u64_le(packed, yyjson_get_uint(elem));
                else pack_f64_le(packed, yyjson_get_num(elem));
            }
            if (!rows.emplace(eid, std::move(packed)).second) {
                throw std::runtime_error("duplicate live entity in observation snapshot");
            }
        }
    }

    std::vector<uint8_t> buf;
    buf.reserve(28 + rows.size() * (16 + 13 * 8));
    pack_u32_le(buf, static_cast<uint32_t>(btk::core::json_int(snapshot_obj, "frame").value_or(0)));
    pack_u32_le(buf, static_cast<uint32_t>(btk::core::json_int(snapshot_obj, "keys").value_or(0)));
    pack_u32_le(buf, static_cast<uint32_t>(ball ? btk::core::json_int(ball, "id").value_or(0) : 0));
    pack_u32_le(buf, static_cast<uint32_t>(play ? btk::core::json_int(play, "deaths").value_or(0) : 0));
    pack_u32_le(buf, static_cast<uint32_t>(play ? btk::core::json_int(play, "checkpoints").value_or(0) : 0));
    pack_u32_le(buf, (play && btk::core::json_bool(play, "finished").value_or(false)) ? 1u : 0u);
    pack_u32_le(buf, static_cast<uint32_t>(rows.size()));
    for (const auto& [_, packed] : rows) {
        buf.insert(buf.end(), packed.begin(), packed.end());
    }
    return btk::core::sha256_bytes(buf.data(), buf.size());
}

std::array<int, 2> find_completion_reversal(
    const std::vector<std::vector<int>>& first_waves,
    const std::vector<std::vector<int>>& second_waves) {
    std::map<int, int> first_order, second_order;
    for (std::size_t wi = 0; wi < first_waves.size(); ++wi) {
        for (int c : first_waves[wi]) first_order[c] = static_cast<int>(wi);
    }
    for (std::size_t wi = 0; wi < second_waves.size(); ++wi) {
        for (int c : second_waves[wi]) second_order[c] = static_cast<int>(wi);
    }
    if (first_order.size() != second_order.size()) {
        throw std::runtime_error("different commands were submitted");
    }
    for (const auto& [k, _] : first_order) {
        if (!second_order.count(k)) throw std::runtime_error("different commands were submitted");
    }
    std::optional<int> latest;
    for (const auto& wave : first_waves) {
        for (int cand : wave) {
            if (latest.has_value() && second_order[*latest] > second_order[cand]) {
                return {*latest, cand};
            }
        }
        int last_in_second = wave.front();
        for (int cand : wave) {
            if (second_order[cand] > second_order[last_in_second]) last_in_second = cand;
        }
        if (!latest.has_value() || second_order[last_in_second] > second_order[*latest]) {
            latest = last_in_second;
        }
    }
    throw std::runtime_error("no change in guaranteed job completion order");
}

void compare_pool_search_outcomes(
    const PoolSearchOutcome& reference,
    const PoolSearchOutcome& other) {
    if (reference == other) return;
    const std::size_t n = std::min(reference.rounds.size(), other.rounds.size());
    for (std::size_t i = 0; i < n; ++i) {
        const auto& l = reference.rounds[i];
        const auto& r = other.rounds[i];
        if (l.candidates != r.candidates) {
            throw std::runtime_error("search diverged at round " + std::to_string(i + 1) + ", candidates");
        }
        if (l.retained != r.retained) {
            throw std::runtime_error("search diverged at round " + std::to_string(i + 1) + ", retained");
        }
        if (l.pruned != r.pruned) {
            throw std::runtime_error("search diverged at round " + std::to_string(i + 1) + ", pruned");
        }
        if (l.frontier != r.frontier) {
            throw std::runtime_error("search diverged at round " + std::to_string(i + 1) + ", frontier");
        }
        if (l.replaced != r.replaced) {
            throw std::runtime_error("search diverged at round " + std::to_string(i + 1) + ", replaced");
        }
    }
    throw std::runtime_error("searches differed in round count, initial world or selected route");
}

std::string PoolSearchVerifyReport::to_json(bool pretty) const {
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_bool(doc.get(), root, "passed", passed);
    yyjson_mut_obj_add_bool(doc.get(), root, "force_terrain", force_terrain);
    yyjson_mut_obj_add_strcpy(doc.get(), root, "executable", executable.c_str());
    yyjson_mut_obj_add_strcpy(doc.get(), root, "executable_sha256", executable_sha256.c_str());
    yyjson_mut_obj_add_strcpy(doc.get(), root, "level_nmo", level_nmo.c_str());
    yyjson_mut_obj_add_strcpy(doc.get(), root, "level_sha256", level_sha256.c_str());
    yyjson_mut_obj_add_strcpy(doc.get(), root, "ball", ball.c_str());

    yyjson_mut_val* wobj = yyjson_mut_obj(doc.get());
    for (const auto& [w, run] : runs) {
        yyjson_mut_val* ro = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_int(doc.get(), ro, "workers", run.workers);
        yyjson_mut_obj_add_uint(doc.get(), ro, "rounds", run.outcome.rounds.size());
        std::size_t candidates = 0;
        for (const auto& round : run.outcome.rounds) candidates += round.candidates.size();
        yyjson_mut_obj_add_uint(doc.get(), ro, "candidates", candidates);
        auto* commands = yyjson_mut_arr(doc.get());
        for (const auto& cmd : run.outcome.route) yyjson_mut_arr_add_strcpy(doc.get(), commands, cmd.c_str());
        yyjson_mut_obj_add_val(doc.get(), ro, "route", commands);
        yyjson_mut_obj_add_uint(doc.get(), ro, "edges", run.outcome.edges.size());
        yyjson_mut_obj_add_int(doc.get(), ro, "frame", run.outcome.frame);
        yyjson_mut_obj_add_int(doc.get(), ro, "replay_frame", run.replay_frame);
        yyjson_mut_obj_add_strcpy(doc.get(), ro, "replay_digest", run.replay_digest.c_str());
        auto add_stats = [&](const char* key, const std::string& json) {
            auto parsed = btk::core::JsonDoc::parse(json.empty() ? "{}" : json);
            yyjson_mut_obj_add_val(doc.get(), ro, key, yyjson_val_mut_copy(doc.get(), parsed.root()));
        };
        add_stats("before", run.before);
        add_stats("after", run.after);
        yyjson_mut_obj_add_int(doc.get(), ro, "migrations_requested", run.migrations_requested);
        yyjson_mut_obj_add_uint(doc.get(), ro, "peak_process_bytes", run.peak_process_bytes);
        yyjson_mut_val* cbar = yyjson_mut_arr(doc.get());
        for (const auto& wave : run.completion_barriers) {
            yyjson_mut_val* wa = yyjson_mut_arr(doc.get());
            for (int cid : wave) yyjson_mut_arr_add_int(doc.get(), wa, cid);
            yyjson_mut_arr_append(cbar, wa);
        }
        yyjson_mut_obj_add_val(doc.get(), ro, "completion_barriers", cbar);
        yyjson_mut_val* rep_obj = yyjson_mut_obj_add_obj(doc.get(), ro, "replay");
        yyjson_mut_obj_add_int(doc.get(), rep_obj, "frame", run.replay_frame);
        yyjson_mut_obj_add_strcpy(doc.get(), rep_obj, "digest", run.replay_digest.c_str());
        const std::string wk = std::to_string(w);
        yyjson_mut_obj_add(wobj, yyjson_mut_strcpy(doc.get(), wk.c_str()), ro);
    }
    yyjson_mut_obj_add_val(doc.get(), root, "workers", wobj);

    yyjson_mut_val* rev = yyjson_mut_obj(doc.get());
    for (const auto& [k, pair] : completion_reversals) {
        yyjson_mut_val* arr = yyjson_mut_arr(doc.get());
        yyjson_mut_arr_add_int(doc.get(), arr, pair[0]);
        yyjson_mut_arr_add_int(doc.get(), arr, pair[1]);
        yyjson_mut_obj_add(rev, yyjson_mut_strcpy(doc.get(), k.c_str()), arr);
    }
    yyjson_mut_obj_add_val(doc.get(), root, "completion_reversals", rev);
    if (!error.empty()) yyjson_mut_obj_add_strcpy(doc.get(), root, "error", error.c_str());
    return doc.dump(pretty ? YYJSON_WRITE_PRETTY : 0);
}

PoolSearchVerifyReport run_pool_search_verification(
    const btk::core::Nmo& nmo,
    const std::filesystem::path& game_dir,
    const std::filesystem::path& level_nmo,
    const std::filesystem::path& out_json,
    const PoolSearchVerifyOptions& opts) {
    PoolSearchVerifyReport report;
    report.executable = nmo.executable();
    if (!report.executable.empty() && std::filesystem::exists(report.executable)) {
        report.executable_sha256 = btk::core::sha256_file(report.executable);
    }
    report.level_nmo = level_nmo.string();
    if (std::filesystem::is_regular_file(level_nmo)) {
        report.level_sha256 = btk::core::sha256_file(level_nmo);
    }
    report.ball = opts.start_ball;
    report.force_terrain = opts.force_terrain;

    const auto work_root = out_json.parent_path().empty()
                               ? (std::filesystem::temp_directory_path() / "btk_pool_verify")
                               : (out_json.parent_path() / "_pool_verify_work");
    std::filesystem::create_directories(work_root);

    using btk::autoplay::SeekNode;
    using btk::autoplay::PoolSim;
    auto digest = [](const btk::runtime::State& st) {
        std::ostringstream os;
        os << std::hexfloat << st.frame << ' ' << st.deaths << ' ' << st.checkpoints << ' '
           << st.finished << ' ' << st.ball << ' ' << st.next.value_or(-1) << ' ' << st.keys;
        auto vec = [&](auto v) { os << ' ' << v.x << ' ' << v.y << ' ' << v.z; };
        vec(st.at);
        vec(st.velocity);
        if (st.grounded) vec(*st.grounded);
        if (st.camera) for (double v : *st.camera) os << ' ' << v;
        if (st.raw_bodies) os << ' ' << *st.raw_bodies;
        return btk::core::sha256_text(os.str());
    };
    try {
        if (report.executable.empty() || !std::filesystem::exists(report.executable)) {
            throw std::runtime_error("missing nmo executable: " + report.executable);
        }
        if (!std::filesystem::is_regular_file(level_nmo)) {
            throw std::runtime_error("missing level file: " + level_nmo.string());
        }
        std::set<int> widths(opts.workers.begin(), opts.workers.end());
        if (widths.empty() || widths.size() != opts.workers.size() || *widths.begin() < 1 || *widths.rbegin() > 32 ||
            opts.seed <= 0 || opts.tries <= 0 || opts.cache <= 0 || opts.sector <= 0 || opts.turn.value_or(1) <= 0)
            throw std::invalid_argument("invalid search options or duplicate widths");
        for (const int width : widths) {
            auto dir = work_root / std::to_string(width);
            btk::autoplay::SolverConfig cfg;
            cfg.nmo = nmo;
            cfg.game = game_dir;
            cfg.level_nmo = level_nmo;
            cfg.work = dir;
            cfg.start_ball = opts.start_ball;
            cfg.workers = width;
            cfg.turn = opts.turn.value_or(btk::autoplay::kDefaultTurn);
            cfg.pipeline = false;
            btk::autoplay::Solver solver(std::move(cfg));
            auto root = PoolSim::start(nmo, game_dir, level_nmo, dir / "search", opts.sector,
                                       opts.start_ball, width, width == 1 ? std::nullopt : std::optional<int>(opts.cache));
            auto seeker = solver.prepare_sector_seeker(opts.sector, root, opts.seed, opts.force_terrain);
            PoolWidthRun run;
            run.workers = width;
            auto pool = root->pool();
            auto stats = [&] {
                auto reply = pool->request_simple("stats");
                char* raw = yyjson_val_write(reply.root(), 0, nullptr);
                if (!raw) throw std::runtime_error("invalid stats reply");
                std::string data(raw);
                std::free(raw);
                return data;
            };
            if (width > 1) {
                pool->retain_for_stats();
                run.before = stats();
            }
            auto& result = run.outcome;
            result.root_digest = digest(root->state());
            std::map<const SeekNode*, int> ids{{seeker->root(), 0}};
            std::map<int, std::string> hashes;
            std::vector<int> previous{0};
            int seq = 0;
            btk::autoplay::Seeker::Observer journal;
            journal.rotation = static_cast<int>(report.runs.size());
            journal.wave = [&](std::vector<int> wave) { run.completion_barriers.push_back(std::move(wave)); };
            journal.begin_round = [&] { result.rounds.emplace_back(); };
            journal.candidate = [&](SeekNode* parent, const auto& label, const auto& cmds, const auto& state) {
                hashes[++seq] = digest(state);
                result.rounds.back().candidates.push_back({seq, ids.at(parent), label, cmds, state.frame, hashes.at(seq)});
            };
            journal.merged = [&](SeekNode* node) {
                if (node) ids[node] = seq;
                auto& round = result.rounds.back();
                (node ? round.retained : round.pruned).push_back(seq);
            };
            journal.end_round = [&] {
                auto& round = result.rounds.back();
                for (const auto& [key, node] : seeker->nodes()) round.frontier.push_back(ids.at(node));
                std::sort(round.frontier.begin(), round.frontier.end());
                std::set_difference(previous.begin(), previous.end(), round.frontier.begin(), round.frontier.end(),
                                    std::back_inserter(round.replaced));
                previous = round.frontier;
            };
            auto* goal = seeker->seek(opts.tries, &journal);
            if (!goal) throw std::runtime_error("sector goal not reached within " + std::to_string(opts.tries) + " tries");
            result.frame = goal->state.frame;
            std::vector<SeekNode*> path;
            for (auto* node = goal; node->parent; node = node->parent) path.push_back(node);
            std::reverse(path.begin(), path.end());
            auto replay = PoolSim::start(nmo, game_dir, level_nmo, dir / "replay", opts.sector, opts.start_ball, 1);
            if (digest(replay->state()) != result.root_digest) throw std::runtime_error("independent replay root diverged");
            for (const auto* node : path) {
                const int id = ids.at(node);
                result.edges.push_back(id);
                for (const auto& cmd : node->commands) {
                    result.route.push_back(cmd);
                    replay->run(cmd);
                }
                run.replay_digest = digest(replay->state());
                if (run.replay_digest != hashes.at(id)) throw std::runtime_error("independent replay diverged at candidate " + std::to_string(id));
            }
            run.replay_frame = replay->state().frame;
            if (path.empty() || run.replay_frame != result.frame || replay->state().deaths != 0)
                throw std::runtime_error("sector replay failed");
            replay->close();
            seeker->close();
            root->close();
            if (result.rounds.size() < 2 || std::none_of(result.rounds.begin(), result.rounds.end(),
                [](const auto& r) { return !r.pruned.empty(); }))
                throw std::runtime_error("search did not exercise multiple rounds and pruning");
            run.migrations_requested = journal.migrations;
            if (width > 1) {
                const auto before = btk::core::JsonDoc::parse(run.before);
                for (int attempt = 0; ; ++attempt) {
                    run.after = stats();
                    const auto after = btk::core::JsonDoc::parse(run.after);
                    auto metric = [&](const char* key) { return btk::core::json_int(after.root(), key).value_or(-1); };
                    if (metric("pending_reclaims") > 0 && attempt < 1000) {
                        std::this_thread::sleep_for(std::chrono::milliseconds(1));
                        continue;
                    }
                    if (metric("pending_reclaims") || metric("handles") || metric("logical_nodes") != 1 || metric("cache_bytes"))
                        throw std::runtime_error("search did not reclaim pool branches");
                    auto delta = [&](const char* key) {
                        return metric(key) - btk::core::json_int(before.root(), key).value_or(0);
                    };
                    if (delta("evictions") <= 0)
                        throw std::runtime_error("search did not exercise evictions");
                    // A cold branch may be restored entirely by snapshot import.
                    // Require actual work on the receiver even with zero replay.
                    auto imports = [](yyjson_val* root) {
                        return btk::core::json_int(yyjson_obj_get(root, "simulation"), "imports").value_or(0);
                    };
                    auto edges = delta("replayed_edges"), frames = delta("replayed_frames");
                    if (edges < 0 || frames < 0 || (edges == 0) != (frames == 0))
                        throw std::runtime_error("inconsistent replay counters");
                    if (!edges && imports(after.root()) <= imports(before.root()))
                        throw std::runtime_error("search did not exercise a cold import or replay");
                    auto jobs = [](yyjson_val* root, int i) {
                        return btk::core::json_int(yyjson_arr_get(yyjson_obj_get(root,"workers"),i),"jobs_executed").value_or(0);
                    };
                    for (int i=0; i<width; ++i)
                        if (!journal.migrations || jobs(after.root(), i) <= jobs(before.root(), i))
                            throw std::runtime_error("missing worker activity or branch migration");
                    break;
                }
            }
            pool->close();
            run.peak_process_bytes = pool->peak_rss_bytes().value_or(0);
            for (const auto& [w, earlier] : report.runs) {
                compare_pool_search_outcomes(earlier.outcome, result);
                report.completion_reversals[std::to_string(w) + "-" + std::to_string(width)] =
                    find_completion_reversal(earlier.completion_barriers, run.completion_barriers);
            }
            if (opts.log) opts.log(std::to_string(width) + " workers: " + std::to_string(result.rounds.size()) +
                " rounds, " + std::to_string(seq) + " candidates, " + std::to_string(result.edges.size()) +
                " edges, replay through frame " + std::to_string(run.replay_frame));
            report.runs.emplace(width, std::move(run));
        }

        if (!report.executable.empty() && std::filesystem::exists(report.executable) &&
            btk::core::sha256_file(report.executable) != report.executable_sha256) {
            throw std::runtime_error("CLI executable changed during the search comparison");
        }
        report.passed = true;
    } catch (const std::exception& e) {
        report.error = e.what();
        report.passed = false;
    }

    if (out_json.has_parent_path()) std::filesystem::create_directories(out_json.parent_path());
    btk::core::write_text_atomic(out_json, report.to_json(true) + "\n");
    return report;
}

} // namespace btk::verify
