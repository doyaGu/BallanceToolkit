#include "btk/runtime/harness.hpp"
#include "btk/runtime/control.hpp"
#include "btk/verify/suites.hpp"

#include "btk/core/process.hpp"
#include "btk/core/project.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <regex>
#include <sstream>
#include <stdexcept>

namespace btk::verify {

namespace {

std::string normalize_ball_name(std::string_view s) {
    if (s.rfind("Ball_", 0) == 0) return std::string(s.substr(5));
    return std::string(s);
}

} // namespace

std::string PlayRunResult::to_json(bool pretty) const {
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    if (finished_frame) yyjson_mut_obj_add_int(doc.get(), root, "finished", *finished_frame);
    else yyjson_mut_obj_add_null(doc.get(), root, "finished");
    yyjson_mut_obj_add_strcpy(doc.get(), root, "finish_ball", finish_ball.c_str());
    yyjson_mut_obj_add_int(doc.get(), root, "frames", total_frames);
    auto add_ints = [&](const char* k, const std::vector<int>& vs) {
        yyjson_mut_val* a = yyjson_mut_arr(doc.get());
        for (int v : vs) yyjson_mut_arr_add_int(doc.get(), a, v);
        yyjson_mut_obj_add_val(doc.get(), root, k, a);
    };
    add_ints("checkpoints", checkpoint_frames);
    add_ints("falls", falls);
    add_ints("departure_falls", departure_falls);
    yyjson_mut_val* sarr = yyjson_mut_arr(doc.get());
    for (const auto& st : stalls) {
        yyjson_mut_val* o = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_int(doc.get(), o, "start", st.start_frame);
        yyjson_mut_obj_add_int(doc.get(), o, "end", st.end_frame);
        yyjson_mut_arr_append(sarr, o);
    }
    yyjson_mut_obj_add_val(doc.get(), root, "stalls", sarr);
    yyjson_mut_val* marr = yyjson_mut_arr(doc.get());
    for (const auto& r : missed_rewards) yyjson_mut_arr_add_strcpy(doc.get(), marr, r.c_str());
    yyjson_mut_obj_add_val(doc.get(), root, "missed_rewards", marr);
    return doc.dump(pretty ? YYJSON_WRITE_PRETTY : 0);
}

PlayRunResult read_play_run(
    const std::filesystem::path& folder,
    int frames,
    int) {
    PlayRunResult res;
    res.total_frames = frames;

    std::vector<int> all_falls;
    const auto log = folder / (std::filesystem::is_regular_file(folder / "run.log") ? "run.log" : "runtime.log");
    if (std::filesystem::is_regular_file(log)) {
        std::ifstream in(log);
        std::string line;
        std::regex ev_re(R"(^\[(\d+)\]\s+.+?#\d+\s+sends\s+\"([^\"]+)\"\s+to\s+All_Gameplay)");
        std::smatch m;
        while (std::getline(in, line)) {
            if (std::regex_search(line, m, ev_re)) {
                const int f = std::stoi(m[1].str());
                const std::string ev = m[2].str();
                if (ev == "Checkpoint reached") res.checkpoint_frames.push_back(f);
                else if (ev == "Level_Finish" && !res.finished_frame.has_value()) res.finished_frame = f;
                else if (ev == "Ball Off") all_falls.push_back(f);
            }
        }
    }
    for (int f : all_falls) {
        if (!res.finished_frame.has_value() || f < *res.finished_frame) res.falls.push_back(f);
        else if (f <= *res.finished_frame + 600) res.departure_falls.push_back(f);
    }

    if (std::filesystem::is_regular_file(folder / "steer.csv")) {
        res.trace = read_trace_csv(folder / "steer.csv");
        int stall_start = -1;
        btk::core::Vec3d stall_where{};
        for (std::size_t i = 1; i < res.trace.size(); ++i) {
            const auto& prev = res.trace[i - 1];
            const auto& cur = res.trace[i];
            if (res.finished_frame.has_value() && cur.frame > *res.finished_frame) break;
            const double d = std::hypot(cur.pos.x - prev.pos.x, cur.pos.y - prev.pos.y, cur.pos.z - prev.pos.z);
            if (d < 0.02) {
                if (stall_start < 0) { stall_start = prev.frame; stall_where = prev.pos; }
            } else {
                if (stall_start >= 0 && (prev.frame - stall_start) >= 60) {
                    res.stalls.push_back(PlayStall{stall_start, prev.frame, stall_where});
                }
                stall_start = -1;
            }
            if (res.finished_frame.has_value() && cur.frame == *res.finished_frame) {
                res.finish_ball = normalize_ball_name(cur.object_name);
            }
        }
        if (stall_start >= 0 && !res.trace.empty() && (res.trace.back().frame - stall_start) >= 60) {
            res.stalls.push_back(PlayStall{stall_start, res.trace.back().frame, stall_where});
        }
        if (res.finish_ball.empty() && !res.trace.empty()) {
            res.finish_ball = normalize_ball_name(res.trace.back().object_name);
        }
    }
    return res;
}

std::string format_steer_points_json(yyjson_val* points_arr) {
    if (!points_arr || !yyjson_is_arr(points_arr)) return {};
    std::ostringstream os;
    bool first_pt = true;
    std::size_t i = 0, m = 0;
    yyjson_val* pt = nullptr;
    yyjson_arr_foreach(points_arr, i, m, pt) {
        if (!yyjson_is_arr(pt) || yyjson_arr_size(pt) < 2) continue;
        if (!first_pt) os << ";";
        first_pt = false;
        const std::size_t ncols = yyjson_arr_size(pt);
        for (std::size_t c = 0; c < ncols; ++c) {
            if (c > 0) os << ",";
            yyjson_val* v = yyjson_arr_get(pt, c);
            if (!v || yyjson_is_null(v)) {
                continue;
            } else if (yyjson_is_str(v)) {
                os.write(yyjson_get_str(v), static_cast<std::streamsize>(yyjson_get_len(v)));
            } else if (yyjson_is_sint(v)) {
                os << yyjson_get_sint(v);
            } else if (yyjson_is_uint(v)) {
                os << yyjson_get_uint(v);
            } else if (yyjson_is_real(v)) {
                char buf[64];
                std::snprintf(buf, sizeof(buf), "%g", yyjson_get_num(v));
                os << buf;
            } else if (yyjson_is_bool(v)) {
                os << (yyjson_get_bool(v) ? "true" : "false");
            }
        }
    }
    return os.str();
}

void stage_native_dynamics(
    const std::filesystem::path& src_dir,
    const std::filesystem::path& dst_dir) {
    const auto nd_src = src_dir / "native_dynamics.json";
    if (!std::filesystem::is_regular_file(nd_src)) return;
    std::error_code ec;
    const bool same_dir = std::filesystem::equivalent(src_dir, dst_dir, ec);
    if (!same_dir) {
        std::filesystem::create_directories(dst_dir);
        std::filesystem::copy_file(
            nd_src, dst_dir / "native_dynamics.json",
            std::filesystem::copy_options::overwrite_existing);
    }
    auto nd = btk::core::JsonDoc::parse_file(nd_src);
    yyjson_val* files = yyjson_obj_get(nd.root(), "files");
    if (!files) return;
    auto handle_rel = [&](const std::string& rel) {
        if (rel.empty()) return;
        const auto s = src_dir / rel;
        if (!std::filesystem::is_regular_file(s)) {
            throw std::invalid_argument("missing native dynamics dependency: " + rel);
        }
        if (!same_dir) {
            const auto d = dst_dir / rel;
            std::filesystem::create_directories(d.parent_path());
            std::filesystem::copy_file(s, d, std::filesystem::copy_options::overwrite_existing);
        }
    };
    if (yyjson_is_obj(files)) {
        std::size_t i = 0, m = 0;
        yyjson_val *k = nullptr, *v = nullptr;
        yyjson_obj_foreach(files, i, m, k, v) {
            if (yyjson_is_str(k)) handle_rel(std::string(yyjson_get_str(k), yyjson_get_len(k)));
        }
    } else if (yyjson_is_arr(files)) {
        std::size_t i = 0, m = 0;
        yyjson_val* v = nullptr;
        yyjson_arr_foreach(files, i, m, v) {
            if (yyjson_is_str(v)) handle_rel(std::string(yyjson_get_str(v), yyjson_get_len(v)));
        }
    }
}

PlayRunResult run_headless_play(
    const std::filesystem::path& folder,
    int frames,
    const btk::core::Nmo& nmo,
    const std::filesystem::path& game_dir,
    int sector) {
    // Pack manifest.json -> level.nmo if needed
    std::filesystem::path level_nmo = folder / "Level_01.NMO";
    if (std::filesystem::is_regular_file(folder / "manifest.json")) {
        btk::core::pack_project_release(folder, level_nmo, nmo);
    }
    stage_native_dynamics(folder, folder);
    // Build steer string from route_points.json if available (preserving all columns)
    std::string steer_arg;
    if (std::filesystem::is_regular_file(folder / "route_points.json")) {
        auto pdoc = btk::core::JsonDoc::parse_file(folder / "route_points.json");
        const std::string pts_text = format_steer_points_json(pdoc.root());
        if (!pts_text.empty()) {
            steer_arg = pts_text + "@" + std::to_string(10 + btk::runtime::steer_from(sector));
        }
    }

    std::error_code ec;
    std::filesystem::remove(folder / "steer.csv", ec);
    std::filesystem::remove(folder / "physics.csv", ec);

    std::vector<std::string> args = {
        nmo.executable(), "behavior", "run",
        "--physics", "ivp",
        "--delta", "16.667",
        "--seed", "1",
        "--write", folder.string(),
        "--path", game_dir.string(),
        "-n", std::to_string(frames),
        "--physics-log", (folder / "physics.csv").string(),
    };
    if (!steer_arg.empty()) {
        args.push_back("--steer-object");
        args.push_back("Ball_Wood,Ball_Stone,Ball_Paper");
        args.push_back("--steer-log");
        args.push_back((folder / "steer.csv").string());
        args.push_back("--steer");
        args.push_back(steer_arg);
    }
    if (!std::filesystem::is_regular_file(level_nmo)) throw std::invalid_argument("missing staged level");
    std::string ball = "Wood";
    if (std::filesystem::is_regular_file(folder / "route_sectors.json")) {
        ball = btk::runtime::project_sector_ball(folder, sector);
    }
    args.push_back(btk::runtime::ensure_harness(nmo, sector, ball).string());

    btk::core::ProcessOptions popts;
    popts.cwd = game_dir;
    popts.env_overrides = btk::runtime::harness_run_env(nmo);
    const auto proc = btk::core::run_process(args, popts);
    {
        std::ofstream lf(folder / "run.log");
        lf << proc.stdout_text << "\n" << proc.stderr_text;
    }
    if (proc.exit_code != 0) throw std::runtime_error("headless play failed: " + proc.stderr_text);
    return read_play_run(folder, frames, sector);
}

std::map<int, int> read_steer_inputs(const std::filesystem::path& steer_csv) {
    std::map<int, int> out;
    for (const auto& r : read_trace_csv(steer_csv)) {
        out[r.frame] = r.keymask;
    }
    return out;
}

std::map<int, int> shift_inputs(
    const std::map<int, int>& inputs,
    int first,
    int frames,
    int timing,
    int phase) {
    std::map<int, int> out;
    const int cutoff = first + phase - 10;
    for (int f = first; f < first + frames; ++f) {
        const int src = (f < cutoff) ? f : (f - phase - timing);
        auto it = inputs.find(src);
        out[f] = (it != inputs.end()) ? it->second : 0;
    }
    return out;
}

std::vector<InputRange> input_ranges(const std::map<int, int>& inputs) {
    std::vector<InputRange> out;
    for (const auto& [f, m] : inputs) {
        if (!out.empty() && out.back().mask == m && out.back().last + 1 == f) {
            out.back().last = f;
        } else {
            out.push_back(InputRange{f, f, m});
        }
    }
    return out;
}

std::vector<SectionCrossing> detect_section_crossings(
    const std::vector<TraceRow>& ball_trace,
    const std::vector<SectionPlane>& sections) {
    std::vector<SectionCrossing> out;
    if (ball_trace.size() < 2) return out;
    for (std::size_t i = 0; i + 1 < ball_trace.size(); ++i) {
        const auto& a = ball_trace[i];
        const auto& b = ball_trace[i + 1];
        for (const auto& sec : sections) {
            const double nlen = std::hypot(sec.normal_xz.x, sec.normal_xz.y);
            if (nlen <= 1e-9) continue;
            const double nx = sec.normal_xz.x / nlen;
            const double nz = sec.normal_xz.y / nlen;
            const double d0 = (a.pos.x - sec.center.x) * nx + (a.pos.z - sec.center.z) * nz;
            const double d1 = (b.pos.x - sec.center.x) * nx + (b.pos.z - sec.center.z) * nz;
            int dir = 0;
            if (d0 <= 0.0 && d1 > 0.0) dir = 1;
            else if (d0 >= 0.0 && d1 < 0.0) dir = -1;
            else continue;

            const double denom = d1 - d0;
            const double t = (std::abs(denom) > 1e-12) ? std::clamp(-d0 / denom, 0.0, 1.0) : 0.5;
            const double ix = a.pos.x + (b.pos.x - a.pos.x) * t;
            const double iy = a.pos.y + (b.pos.y - a.pos.y) * t;
            const double iz = a.pos.z + (b.pos.z - a.pos.z) * t;
            // Lateral vector perpendicular to normal
            const double lat = (ix - sec.center.x) * (-nz) + (iz - sec.center.z) * nx;
            if (std::abs(lat) <= sec.half_width &&
                iy >= sec.center.y + sec.y_min && iy <= sec.center.y + sec.y_max) {
                out.push_back(SectionCrossing{
                    sec.id, b.frame, dir, {ix, iy, iz}, normalize_ball_name(b.object_name)});
            }
        }
    }
    return out;
}

RouteVerdict evaluate_winning_route(
    std::string_view probe_id,
    const std::vector<SectionPlane>& required_sections,
    const std::vector<SectionPlane>& forbidden_sections,
    int expected_checkpoints,
    int max_frames,
    const RouteTrace& trace,
    const std::optional<std::string>& expected_nmo_sha256) {
    RouteVerdict v{std::string(probe_id), "main", "PASS", "", {}};
    if (expected_nmo_sha256.has_value() && trace.nmo_sha256 != *expected_nmo_sha256) {
        v.verdict = "FAIL"; v.reason = "nmo SHA-256 mismatch"; return v;
    }
    if (!trace.falls.empty()) {
        v.verdict = "FAIL"; v.reason = "ball fell during winning route"; return v;
    }
    if (!trace.finished_frame.has_value() || *trace.finished_frame > max_frames) {
        v.verdict = "FAIL"; v.reason = "level did not finish within max_frames"; return v;
    }
    if (static_cast<int>(trace.checkpoints.size()) != expected_checkpoints) {
        v.verdict = "FAIL"; v.reason = "checkpoint count mismatch"; return v;
    }
    if (!detect_section_crossings(trace.ball_trace, forbidden_sections).empty()) {
        v.verdict = "FAIL"; v.reason = "crossed forbidden section"; return v;
    }
    v.crossings = detect_section_crossings(trace.ball_trace, required_sections);
    std::size_t req_i = 0;
    for (const auto& c : v.crossings) {
        if (req_i >= required_sections.size()) break;
        if (c.section_id == required_sections[req_i].id && c.direction == 1) {
            if (!required_sections[req_i].expected_ball.has_value() ||
                c.ball == *required_sections[req_i].expected_ball) {
                ++req_i;
            }
        }
    }
    if (req_i < required_sections.size()) {
        v.verdict = "FAIL";
        v.reason = "missed required section '" + required_sections[req_i].id + "'";
    }
    return v;
}

RouteVerdict evaluate_decoy_deadend(
    std::string_view probe_id,
    const SectionPlane& entry_section,
    const SectionPlane& end_wall_section,
    const SectionPlane& return_section,
    btk::core::Vec3d terminal_center,
    double terminal_radius,
    const RouteTrace& trace,
    const std::optional<std::string>& expected_nmo_sha256) {
    RouteVerdict v{std::string(probe_id), "decoy_deadend", "PASS", "", {}};
    if (expected_nmo_sha256.has_value() && trace.nmo_sha256 != *expected_nmo_sha256) {
        v.verdict = "FAIL"; v.reason = "nmo SHA-256 mismatch"; return v;
    }
    if (!trace.falls.empty()) {
        v.verdict = "FAIL"; v.reason = "ball fell inside deadend"; return v;
    }
    v.crossings = detect_section_crossings(trace.ball_trace, {entry_section, end_wall_section, return_section});
    for (const auto& c : v.crossings) {
        if (c.section_id == end_wall_section.id && c.direction == 1) {
            v.verdict = "BREACHED"; v.reason = "crossed end-wall out-of-bounds plane"; return v;
        }
    }
    int entry_f = -1, term_f = -1, ret_f = -1;
    for (const auto& c : v.crossings) {
        if (c.section_id == entry_section.id && c.direction == 1 && entry_f < 0) entry_f = c.frame;
    }
    for (const auto& r : trace.ball_trace) {
        if (entry_f >= 0 && r.frame >= entry_f) {
            if (std::hypot(r.pos.x - terminal_center.x, r.pos.z - terminal_center.z) <= terminal_radius) {
                term_f = r.frame; break;
            }
        }
    }
    for (const auto& c : v.crossings) {
        if (term_f >= 0 && c.frame >= term_f && c.section_id == return_section.id && c.direction == 1) {
            ret_f = c.frame; break;
        }
    }
    if (entry_f < 0 || term_f < 0 || ret_f < 0) {
        v.verdict = "INCONCLUSIVE";
        v.reason = "deadend probe did not complete entry -> terminal -> return";
    }
    return v;
}

RouteVerdict evaluate_decoy_trap(
    std::string_view probe_id,
    std::string_view trap_mode,
    const SectionPlane& entry_section,
    std::optional<btk::core::Vec3d> expected_resetpoint,
    const RouteTrace& trace,
    const std::optional<std::string>& expected_nmo_sha256) {
    RouteVerdict v{std::string(probe_id), "decoy_trap", "PASS", "", {}};
    if (expected_nmo_sha256.has_value() && trace.nmo_sha256 != *expected_nmo_sha256) {
        v.verdict = "FAIL"; v.reason = "nmo SHA-256 mismatch"; return v;
    }
    v.crossings = detect_section_crossings(trace.ball_trace, {entry_section});
    int entry_f = -1;
    for (const auto& c : v.crossings) {
        if (c.direction == 1) { entry_f = c.frame; break; }
    }
    if (entry_f < 0) {
        v.verdict = "INCONCLUSIVE"; v.reason = "trap entry never crossed"; return v;
    }
    if (trap_mode == "death") {
        int fall_f = -1;
        for (int f : trace.falls) { if (f >= entry_f) { fall_f = f; break; } }
        if (fall_f < 0) { v.verdict = "FAIL"; v.reason = "expected death after entering trap"; return v; }
        if (expected_resetpoint.has_value()) {
            bool recovered = false;
            for (const auto& r : trace.ball_trace) {
                if (r.frame > fall_f &&
                    std::hypot(r.pos.x - expected_resetpoint->x, r.pos.z - expected_resetpoint->z) <= 3.5 &&
                    std::abs(r.pos.y - expected_resetpoint->y) <= 4.0) {
                    recovered = true; break;
                }
            }
            if (!recovered) { v.verdict = "FAIL"; v.reason = "ball did not recover near resetpoint"; }
        }
    } else {
        // stuck mode: ensure no reverse (-1) escape crossing
        for (const auto& c : v.crossings) {
            if (c.frame > entry_f && c.direction == -1) {
                v.verdict = "BREACHED"; v.reason = "escaped stuck trap in reverse"; return v;
            }
        }
    }
    return v;
}

RouteVerdict evaluate_decoy_loopback(
    std::string_view probe_id,
    btk::core::Vec3d landing_center,
    double landing_radius,
    int min_stable_frames,
    const SectionPlane& post_landing_section,
    const SectionPlane& reverse_forbidden_section,
    const RouteTrace& forward_trace,
    const RouteTrace& reverse_trace,
    const std::optional<std::string>& expected_nmo_sha256) {
    RouteVerdict v{std::string(probe_id), "decoy_loopback", "PASS", "", {}};
    if (expected_nmo_sha256.has_value() &&
        (forward_trace.nmo_sha256 != *expected_nmo_sha256 || reverse_trace.nmo_sha256 != *expected_nmo_sha256)) {
        v.verdict = "FAIL"; v.reason = "nmo SHA-256 mismatch"; return v;
    }
    if (!detect_section_crossings(reverse_trace.ball_trace, {reverse_forbidden_section}).empty()) {
        v.verdict = "BREACHED"; v.reason = "reverse climb crossed forbidden section"; return v;
    }
    if (!forward_trace.falls.empty()) {
        v.verdict = "FAIL"; v.reason = "ball fell during forward loopback drop"; return v;
    }
    int streak = 0, stable_f = -1;
    for (std::size_t i = 1; i < forward_trace.ball_trace.size(); ++i) {
        const auto& prev = forward_trace.ball_trace[i - 1];
        const auto& cur = forward_trace.ball_trace[i];
        const double xz = std::hypot(cur.pos.x - landing_center.x, cur.pos.z - landing_center.z);
        const double vy = std::abs(cur.pos.y - prev.pos.y);
        if (xz <= landing_radius && std::abs(cur.pos.y - (landing_center.y + 2.0)) <= 0.85 && vy <= 0.08) {
            if (++streak >= min_stable_frames) { stable_f = cur.frame; break; }
        } else {
            streak = 0;
        }
    }
    if (stable_f < 0) {
        v.verdict = "FAIL"; v.reason = "did not achieve stable landing on lower surface"; return v;
    }
    const auto post = detect_section_crossings(forward_trace.ball_trace, {post_landing_section});
    bool crossed = false;
    for (const auto& c : post) { if (c.frame >= stable_f && c.direction == 1) { crossed = true; break; } }
    if (!crossed) {
        v.verdict = "INCONCLUSIVE"; v.reason = "did not cross post-landing continuation section";
    }
    return v;
}

RouteVerdict evaluate_decoy_gate(
    std::string_view probe_id,
    const SectionPlane& near_section,
    const SectionPlane& far_section,
    std::string_view blocked_ball,
    std::string_view allowed_ball,
    const RouteTrace& locked_trace,
    const RouteTrace& unlocked_trace,
    const std::optional<std::string>& expected_nmo_sha256) {
    RouteVerdict v{std::string(probe_id), "decoy_gate", "PASS", "", {}};
    if (expected_nmo_sha256.has_value() &&
        (locked_trace.nmo_sha256 != *expected_nmo_sha256 || unlocked_trace.nmo_sha256 != *expected_nmo_sha256)) {
        v.verdict = "FAIL"; v.reason = "nmo SHA-256 mismatch"; return v;
    }
    const auto lock_c = detect_section_crossings(locked_trace.ball_trace, {near_section, far_section});
    bool saw_locked_near = false;
    for (const auto& c : lock_c) {
        if (c.section_id == far_section.id && c.direction == 1) {
            v.verdict = "BREACHED"; v.reason = "locked gate allowed far_section crossing"; return v;
        }
        if (c.section_id == near_section.id && c.direction == 1 && c.ball == blocked_ball) {
            saw_locked_near = true;
        }
    }
    if (!saw_locked_near) {
        v.verdict = "INCONCLUSIVE"; v.reason = "locked probe never reached near_section as blocked_ball"; return v;
    }
    if (!unlocked_trace.falls.empty()) {
        v.verdict = "FAIL"; v.reason = "unlocked gate probe fell"; return v;
    }
    const auto unl_c = detect_section_crossings(unlocked_trace.ball_trace, {near_section, far_section});
    int near_f = -1, far_f = -1;
    for (const auto& c : unl_c) {
        if (c.section_id == near_section.id && c.direction == 1 && c.ball == allowed_ball && near_f < 0) near_f = c.frame;
        if (near_f >= 0 && c.frame >= near_f && c.section_id == far_section.id && c.direction == 1 && c.ball == allowed_ball) {
            far_f = c.frame; break;
        }
    }
    if (near_f < 0 || far_f < 0) {
        v.verdict = "FAIL"; v.reason = "unlocked gate probe did not cross near -> far as allowed_ball";
    }
    return v;
}

int routes_exit_code(const std::vector<RouteVerdict>& results) {
    for (const auto& r : results) {
        if (r.verdict != "PASS") return 1;
    }
    return 0;
}

std::vector<ToleranceSample> sample_tolerance_grid(
    const std::vector<double>& speeds,
    const std::vector<double>& laterals,
    const std::vector<int>& timings,
    const std::vector<int>& phases,
    bool product) {
    std::vector<ToleranceSample> out;
    out.push_back(ToleranceSample{0.0, 0.0, 0, 0}); // sample 0 is always baseline
    if (product) {
        const auto ss = speeds.empty() ? std::vector<double>{0.0} : speeds;
        const auto ls = laterals.empty() ? std::vector<double>{0.0} : laterals;
        const auto ts = timings.empty() ? std::vector<int>{0} : timings;
        const auto ps = phases.empty() ? std::vector<int>{0} : phases;
        for (double s : ss) {
            for (double l : ls) {
                for (int t : ts) {
                    for (int p : ps) {
                        if (s == 0.0 && l == 0.0 && t == 0 && p == 0) continue;
                        if (out.size() >= 256) return out;
                        out.push_back(ToleranceSample{s, l, t, p});
                    }
                }
            }
        }
    } else {
        for (double s : speeds) if (s != 0.0) out.push_back(ToleranceSample{s, 0.0, 0, 0});
        for (double l : laterals) if (l != 0.0) out.push_back(ToleranceSample{0.0, l, 0, 0});
        for (int t : timings) if (t != 0) out.push_back(ToleranceSample{0.0, 0.0, t, 0});
        for (int p : phases) if (p != 0) out.push_back(ToleranceSample{0.0, 0.0, 0, p});
    }
    return out;
}

BallancedSmokeClassification classify_ballanced_log(std::string_view log_text, int exit_code) {
    BallancedSmokeClassification out;
    static constexpr std::array<const char*, 8> kMilestones = {
        "probe_ready", "level_menu", "map_requested", "map_loaded",
        "level_started", "control_enabled", "menus_closed", "ball_active",
    };
    static const std::array<std::regex, 8> patterns = {
        std::regex(R"(\[ToolkitProbe\] probe-ready$)"),
        std::regex(R"(\[ToolkitProbe\] activated Menu_Main Start$)"),
        std::regex(R"(\[ToolkitProbe\] map-command 0 0$)"),
        std::regex(R"(Custom map load #\d+ completed: .*[\\/]Toolkit\.nmo \(level 2\)$)"),
        std::regex("On Message StartLevel$"),
        std::regex("On Message BallNavActive$"),
        std::regex(R"(\[ToolkitProbe\] menus-closed$)"),
        std::regex(R"(\[ToolkitProbe\] active-ball (Ball_(Wood|Paper|Stone))$)"),
    };
    std::istringstream iss{std::string(log_text)};
    std::string line;
    while (std::getline(iss, line)) {
        line.erase(line.find_last_not_of(" \r\t") + 1);
        if (out.engine_errors.size() < 8 &&
            (line.find("/ERROR]") != std::string::npos || line.find("/FATAL]") != std::string::npos)) {
            out.engine_errors.push_back(line.size() > 500 ? line.substr(line.size() - 500) : line);
        }
        const auto i = out.milestones.size();
        std::smatch match;
        if (i < patterns.size() && std::regex_search(line, match, patterns[i])) {
            out.stage = kMilestones[i];
            out.milestones.push_back(out.stage);
            if (i + 1 == patterns.size()) out.active_ball = match[1].str();
        }
    }
    if (exit_code) out.diagnostics += "Player exited with code " + std::to_string(exit_code) + "\n";
    if (!out.engine_errors.empty()) out.diagnostics += "BML+ reported errors\n";
    if (out.active_ball.empty())
        out.diagnostics += std::string("Missing BML+ evidence: ") + kMilestones[out.milestones.size()];
    out.status = out.diagnostics.empty() ? "review" : "failed";
    return out;
}

} // namespace btk::verify
