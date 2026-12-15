#include "btk/verify/specialized.hpp"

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

std::string json_escape_str(std::string_view s) {
    std::string out;
    out.reserve(s.size() + 2);
    out.push_back('"');
    for (char c : s) {
        if (c == '"' || c == '\\') { out.push_back('\\'); out.push_back(c); }
        else if (c == '\n') out += "\\n";
        else if (c == '\r') out += "\\r";
        else if (c == '\t') out += "\\t";
        else out.push_back(c);
    }
    out.push_back('"');
    return out;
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
                cs.spawn_world = {layout.start.first, layout.marker_y + 3.0, layout.start.second};
            } else if (static_cast<std::size_t>(loc.sector - 2) < layout.checkpoints.size()) {
                const auto cp = layout.checkpoints[static_cast<std::size_t>(loc.sector - 2)].position;
                cs.spawn_world = {cp.x, cp.y + 3.0, cp.z};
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
            for (const auto& rp : layout.points3d) {
                cs.steering_xz.push_back({rp.x, rp.z});
            }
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

    const auto packed_nmo = out_dir / "_packed_level.nmo";
    btk::extract::ReleasePackOptions popts;
    popts.check = false;
    btk::extract::pack_release(source_dir, packed_nmo, nmo, popts);

    bool all_passed = true;
    for (const auto& cs : cases) {
        const auto folder = out_dir / cs.id;
        std::filesystem::create_directories(folder);
        std::filesystem::copy_file(packed_nmo, folder / "Level_01.NMO",
                                   std::filesystem::copy_options::overwrite_existing);
        const auto base = folder / "probe.cmo";
        btk::runtime::write_harness(base, nmo, cs.sector, cs.ball);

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

        const auto play = read_play_run(folder, cs.frames, cs.sector);
        ScenarioCaseReport cr;
        cr.id = cs.id;
        cr.expected = cs.expect;
        cr.first_frame = first;
        cr.last_frame = cs.frames - 1;
        cr.death_frames = play.falls;

        for (const auto& row : play.trace) {
            if (row.frame >= first) {
                cr.spawn_observed = (row.object_name == "Ball_" + cs.ball);
                break;
            }
        }
        bool ok = (res.exit_code == 0) && cr.spawn_observed;
        if (cs.expect == "complete") {
            ok = ok && play.falls.empty();
        } else if (cs.expect == "recover") {
            ok = ok && !play.falls.empty();
        }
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
        btk::core::Vec3d origin{layout.start.first, layout.marker_y, layout.start.second};
        btk::core::Heading2 heading = layout.heading;
        if (auto it = layout.named.find(owner); it != layout.named.end()) {
            origin = it->second.position;
            heading = it->second.heading;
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
        if (!matches.empty()) {
            const int occ = static_cast<int>(btk::core::json_int(anc, "occurrence").value_or(0));
            if (occ < 0 || static_cast<std::size_t>(occ) >= matches.size()) {
                throw std::invalid_argument("shortcut anchor occurrence out of range");
            }
            best_idx = matches[static_cast<std::size_t>(occ)];
        } else if (!layout.points3d.empty()) {
            double best_d = 1e30;
            for (std::size_t i = 0; i < layout.points3d.size(); ++i) {
                const double d = std::hypot(layout.points3d[i].x - pt.x, layout.points3d[i].z - pt.z);
                if (d < best_d) { best_d = d; best_idx = i; }
            }
        }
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
        yyjson_mut_arr_append(arr, o);
    }
    yyjson_mut_obj_add_val(doc.get(), root, "profiles", arr);
    return doc.dump(pretty ? YYJSON_WRITE_PRETTY : 0);
}

ShortcutSuiteReport run_shortcut_suite(
    const std::filesystem::path& source_dir,
    const std::filesystem::path& shortcuts_json,
    const std::filesystem::path& out_dir,
    const btk::core::Nmo& nmo,
    const std::filesystem::path& game_dir) {
    std::filesystem::create_directories(out_dir);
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
        int min_save = 0;
        for (const auto& c : selected) min_save += c.minimum_saved_frames;
        bool passed = (res.exit_code == 0) &&
                      play.finished_frame.has_value() &&
                      play.falls.empty() &&
                      play.checkpoint_frames.size() + 1 == layout.sectors.size() &&
                      landings_ok &&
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
    const std::filesystem::path level_copy = out_dir / "Level_01.NMO";
    rep.source_sha256 = btk::core::sha256_file(source);
    std::filesystem::copy_file(source, level_copy, std::filesystem::copy_options::overwrite_existing);

    const std::filesystem::path base = out_dir / "probe_base.cmo";
    btk::runtime::write_harness(base, nmo, sector, pspec->ball);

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
    rep.spawn_observed = !rows.empty() && rows.front().object_name == "Ball_" + pspec->ball;

    // Inspect physics.csv for displaced non-ball bodies
    std::map<std::string, btk::core::Vec3d> first_body_pos;
    std::set<std::string> moved_bodies;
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
            if (cols.size() < 6) continue;
            const std::string& bname = cols[2];
            if (bname.rfind("Ball_", 0) == 0) continue;
            try {
                const btk::core::Vec3d pos{std::stod(cols[3]), std::stod(cols[4]), std::stod(cols[5])};
                auto it = first_body_pos.find(bname);
                if (it == first_body_pos.end()) {
                    first_body_pos.emplace(bname, pos);
                } else if (btk::core::v_len(btk::core::v_sub(pos, it->second)) > 0.05) {
                    moved_bodies.insert(bname);
                }
            } catch (...) {
            }
        }
    }
    rep.displaced_bodies.assign(moved_bodies.begin(), moved_bodies.end());
    rep.original_unchanged = (btk::core::sha256_file(source) == rep.source_sha256);
    rep.level_copy_identical = (btk::core::sha256_file(level_copy) == rep.source_sha256);
    rep.status = (proc.exit_code == 0 && rep.original_unchanged && rep.level_copy_identical &&
                  rep.spawn_observed && !rep.displaced_bodies.empty())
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
        yyjson_mut_obj_add_uint(doc.get(), ro, "edges", run.outcome.edges.size());
        yyjson_mut_obj_add_int(doc.get(), ro, "frame", run.outcome.frame);
        yyjson_mut_obj_add_int(doc.get(), ro, "replay_frame", run.replay_frame);
        yyjson_mut_obj_add_strcpy(doc.get(), ro, "replay_digest", run.replay_digest.c_str());
        yyjson_mut_obj_add_int(doc.get(), ro, "migrations_requested", run.migrations_requested);
        yyjson_mut_obj_add_uint(doc.get(), ro, "peak_process_bytes", run.peak_process_bytes);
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
    report.executable_sha256 = btk::core::sha256_file(nmo.executable());
    report.level_nmo = level_nmo.string();
    report.level_sha256 = btk::core::sha256_file(level_nmo);
    report.ball = opts.start_ball;

    const auto work_root = out_json.parent_path().empty()
                               ? (std::filesystem::temp_directory_path() / "btk_pool_verify")
                               : (out_json.parent_path() / "_pool_verify_work");
    std::filesystem::create_directories(work_root);

    // Fixed multi-round branching probe schedule with forced distinct completion-order waves
    // across worker widths (matching ballance.verify.pool_search's wave-reversal discipline).
    const std::vector<std::vector<std::string>> kBranchCmds = {
        {"step 40 1"},
        {"step 40 5"},
        {"step 40 9"},
        {"step 40 0"},
        {"step 40 4"},
        {"step 40 8"},
    };
    const int rounds_to_run = std::clamp(opts.turn.value_or(3), 2, 6);

    try {
        for (int width : opts.workers) {
            const auto run_dir = work_root / ("search-" + std::to_string(width));
            std::filesystem::create_directories(run_dir);
            auto sim = btk::autoplay::PoolSim::start(
                nmo, game_dir, level_nmo, run_dir, opts.sector, opts.start_ball, width,
                width > 1 ? std::optional<int>(opts.cache) : std::nullopt);
            auto pool = sim->pool();
            pool->request_setup("ivp-state 1");
            auto root_rep = pool->request_root();
            const int64_t root_node = btk::core::json_int(root_rep.root(), "node").value_or(0);
            yyjson_val* root_state = yyjson_obj_get(root_rep.root(), "state");

            PoolWidthRun wrun;
            wrun.workers = width;
            wrun.outcome.root_digest = pool_observation_digest(root_state);

            int64_t frontier_node = root_node;
            int frontier_id = 0;
            int seq_id = 0;
            int submission_seq = 0;
            std::map<int, std::vector<std::string>> node_route;
            std::map<int, std::vector<int>> node_edges;
            std::map<int, int> node_frame;
            node_frame[0] = static_cast<int>(btk::core::json_int(root_state, "frame").value_or(0));

            for (int rd = 0; rd < rounds_to_run; ++rd) {
                PoolSearchRound round;
                struct PendingJob {
                    int sub_seq = 0;
                    int64_t job_id = -1;
                    int target_worker = 0;
                    std::size_t branch_idx = 0;
                };
                std::vector<PendingJob> pending;
                struct BranchResult {
                    int64_t node = -1;
                    int frame = 0;
                    std::string digest;
                    double progress = 0.0;
                };
                std::vector<BranchResult> results(kBranchCmds.size());

                if (width == 1) {
                    for (std::size_t bi = 0; bi < kBranchCmds.size(); ++bi) {
                        ++submission_seq;
                        auto rep = pool->request_advance(frontier_node, kBranchCmds[bi], true);
                        yyjson_val* st = yyjson_obj_get(rep.root(), "state");
                        results[bi].node = btk::core::json_int(rep.root(), "node").value_or(-1);
                        results[bi].frame = static_cast<int>(btk::core::json_int(st, "frame").value_or(0));
                        results[bi].digest = pool_observation_digest(st);
                        yyjson_val* ball_o = yyjson_obj_get(st, "ball");
                        yyjson_val* pos_a = ball_o ? yyjson_obj_get(ball_o, "position") : nullptr;
                        results[bi].progress = (pos_a && yyjson_is_arr(pos_a) && yyjson_arr_size(pos_a) >= 3)
                                                   ? yyjson_get_num(yyjson_arr_get(pos_a, 0))
                                                   : 0.0;
                        wrun.completion_barriers.push_back({submission_seq});
                    }
                } else {
                    for (std::size_t bi = 0; bi < kBranchCmds.size(); ++bi) {
                        ++submission_seq;
                        const int worker = (submission_seq - 1) % width;
                        if (worker != 0) ++wrun.migrations_requested;
                        std::ostringstream js;
                        js << "{\"op\":\"submit\",\"id\":" << (10000 + submission_seq)
                           << ",\"action\":\"advance\",\"worker\":" << worker
                           << ",\"held\":true,\"node\":" << frontier_node
                           << ",\"commands\":[" << json_escape_str(kBranchCmds[bi][0]) << "]}";
                        auto rep = pool->exchange(js.str(), "submit", 10000 + submission_seq);
                        const int64_t job_id = btk::core::json_int(rep.root(), "job").value_or(-1);
                        pending.push_back({submission_seq, job_id, worker, bi});
                    }

                    // Force reversed guaranteed completion waves per width (exact match to pool_search.py)
                    std::vector<PendingJob> ordered;
                    if (width == 4) {
                        ordered.assign(pending.rbegin(), pending.rend());
                    } else if (width == 8) {
                        for (std::size_t i = 1; i < pending.size(); i += 2) ordered.push_back(pending[i]);
                        for (std::size_t i = 0; i < pending.size(); i += 2) ordered.push_back(pending[i]);
                    } else {
                        const std::size_t shift = (pending.size() > 1) ? 1 : 0;
                        for (std::size_t i = shift; i < pending.size(); ++i) ordered.push_back(pending[i]);
                        for (std::size_t i = 0; i < shift; ++i) ordered.push_back(pending[i]);
                    }

                    auto run_wave = [&](std::size_t a, std::size_t b) {
                        std::vector<int> wave_seqs;
                        for (std::size_t k = a; k < b; ++k) {
                            std::ostringstream js;
                            js << "{\"op\":\"start\",\"id\":" << (20000 + ordered[k].sub_seq)
                               << ",\"job\":" << ordered[k].job_id << "}";
                            pool->exchange(js.str(), "start", 20000 + ordered[k].sub_seq);
                        }
                        for (std::size_t k = a; k < b; ++k) {
                            auto rep = pool->request_wait(ordered[k].job_id);
                            yyjson_val* st = yyjson_obj_get(rep.root(), "state");
                            const std::size_t bi = ordered[k].branch_idx;
                            results[bi].node = btk::core::json_int(rep.root(), "node").value_or(-1);
                            results[bi].frame = static_cast<int>(btk::core::json_int(st, "frame").value_or(0));
                            results[bi].digest = pool_observation_digest(st);
                            yyjson_val* ball_o = yyjson_obj_get(st, "ball");
                            yyjson_val* pos_a = ball_o ? yyjson_obj_get(ball_o, "position") : nullptr;
                            results[bi].progress = (pos_a && yyjson_is_arr(pos_a) && yyjson_arr_size(pos_a) >= 3)
                                                       ? yyjson_get_num(yyjson_arr_get(pos_a, 0))
                                                       : 0.0;
                            wave_seqs.push_back(ordered[k].sub_seq);
                        }
                        wrun.completion_barriers.push_back(std::move(wave_seqs));
                    };
                    if (!ordered.empty()) {
                        run_wave(0, 1);
                        for (std::size_t i = 1; i < ordered.size(); i += static_cast<std::size_t>(width)) {
                            run_wave(i, std::min(ordered.size(), i + static_cast<std::size_t>(width)));
                        }
                    }
                }

                // Deterministic candidate merge in submission order: retain best single frontier, prune rest
                std::size_t best_bi = 0;
                for (std::size_t bi = 1; bi < results.size(); ++bi) {
                    if (results[bi].progress > results[best_bi].progress) best_bi = bi;
                }
                const int prev_frontier_id = frontier_id;
                int64_t next_frontier_node = -1;
                int next_frontier_id = -1;
                std::vector<int64_t> to_release;
                if (frontier_node != root_node) to_release.push_back(frontier_node);

                for (std::size_t bi = 0; bi < results.size(); ++bi) {
                    const int cid = ++seq_id;
                    round.candidates.push_back(PoolSearchCandidate{
                        cid, prev_frontier_id, "branch_" + std::to_string(bi),
                        kBranchCmds[bi], results[bi].frame, results[bi].digest});
                    if (bi == best_bi) {
                        round.retained.push_back(cid);
                        next_frontier_node = results[bi].node;
                        next_frontier_id = cid;
                        auto rcmds = node_route[prev_frontier_id];
                        rcmds.insert(rcmds.end(), kBranchCmds[bi].begin(), kBranchCmds[bi].end());
                        node_route[cid] = std::move(rcmds);
                        auto redges = node_edges[prev_frontier_id];
                        redges.push_back(cid);
                        node_edges[cid] = std::move(redges);
                        node_frame[cid] = results[bi].frame;
                    } else {
                        round.pruned.push_back(cid);
                        if (results[bi].node >= 0) to_release.push_back(results[bi].node);
                    }
                }
                pool->flush_releases(to_release);
                round.frontier = {next_frontier_id};
                round.replaced = {prev_frontier_id};
                wrun.outcome.rounds.push_back(std::move(round));
                frontier_node = next_frontier_node;
                frontier_id = next_frontier_id;
            }

            wrun.outcome.route = node_route[frontier_id];
            wrun.outcome.edges = node_edges[frontier_id];
            wrun.outcome.frame = node_frame[frontier_id];
            if (frontier_node != root_node && frontier_node >= 0) {
                pool->flush_releases({frontier_node});
            }
            if (auto peak = pool->peak_rss_bytes(); peak.has_value()) wrun.peak_process_bytes = *peak;
            sim->close();

            // Compare against first width
            if (!report.runs.empty()) {
                compare_pool_search_outcomes(report.runs.at(opts.workers.front()).outcome, wrun.outcome);
            }

            // Independent single-stream replay verifying every edge digest
            const auto rep_dir = work_root / ("replay-" + std::to_string(width));
            std::filesystem::create_directories(rep_dir);
            auto rsim = btk::autoplay::PoolSim::start(
                nmo, game_dir, level_nmo, rep_dir, opts.sector, opts.start_ball, 1);
            auto rpool = rsim->pool();
            rpool->request_setup("ivp-state 1");
            auto rroot = rpool->request_root();
            int64_t rnode = btk::core::json_int(rroot.root(), "node").value_or(0);
            if (pool_observation_digest(yyjson_obj_get(rroot.root(), "state")) != wrun.outcome.root_digest) {
                rsim->close();
                throw std::runtime_error("independent replay root diverged");
            }
            std::map<int, PoolSearchCandidate> by_id;
            for (const auto& rd : wrun.outcome.rounds) {
                for (const auto& c : rd.candidates) by_id[c.id] = c;
            }
            std::string last_digest = wrun.outcome.root_digest;
            int last_frame = 0;
            for (int eid : wrun.outcome.edges) {
                const auto& cand = by_id.at(eid);
                auto adv = rpool->request_advance(rnode, cand.commands, true);
                const int64_t next_n = btk::core::json_int(adv.root(), "node").value_or(0);
                yyjson_val* st = yyjson_obj_get(adv.root(), "state");
                last_digest = pool_observation_digest(st);
                last_frame = static_cast<int>(btk::core::json_int(st, "frame").value_or(0));
                if (last_digest != cand.digest) {
                    rsim->close();
                    throw std::runtime_error("independent replay diverged at candidate " + std::to_string(eid));
                }
                rpool->flush_releases({rnode});
                rnode = next_n;
            }
            if (last_frame != wrun.outcome.frame) {
                rsim->close();
                throw std::runtime_error("independent replay did not reach selected frame");
            }
            rsim->close();
            wrun.replay_frame = last_frame;
            wrun.replay_digest = last_digest;

            if (opts.log) {
                opts.log(std::to_string(width) + " workers: " +
                         std::to_string(wrun.outcome.rounds.size()) + " rounds, " +
                         std::to_string(wrun.outcome.edges.size()) + " edges, replay through frame " +
                         std::to_string(wrun.replay_frame));
            }

            // Record completion-order reversals against all smaller widths
            if (width > 1) {
                for (const auto& [prev_w, prev_run] : report.runs) {
                    if (prev_w < width) {
                        const std::string key = std::to_string(prev_w) + "-" + std::to_string(width);
                        report.completion_reversals[key] =
                            find_completion_reversal(prev_run.completion_barriers, wrun.completion_barriers);
                    }
                }
            }
            report.runs.emplace(width, std::move(wrun));
        }

        if (btk::core::sha256_file(nmo.executable()) != report.executable_sha256) {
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
