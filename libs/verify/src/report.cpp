#include "btk/verify/report.hpp"
#include "btk/verify/suites.hpp"

#include "btk/autoplay/actions.hpp"
#include "btk/autoplay/pool.hpp"
#include "btk/autoplay/solve.hpp"
#include "btk/core/embedded_assets.hpp"
#include "btk/core/json_util.hpp"
#include "btk/core/project.hpp"
#include "btk/extract/check.hpp"
#include "btk/extract/release.hpp"
#include "btk/extract/scene.hpp"
#include "btk/extract/surfaces.hpp"
#include "btk/game/catalog.hpp"
#include "btk/route/analysis.hpp"
#include "btk/route/layout.hpp"
#include "btk/route/progression.hpp"
#include "btk/runtime/bodies.hpp"
#include "btk/runtime/control.hpp"
#include "btk/verify/camera_occlusion.hpp"
#include "btk/verify/geometry.hpp"
#include "btk/verify/shadow_render.hpp"
#include "btk/verify/topology.hpp"
#include "btk/verify/traces.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>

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
    double uniform(double lo, double hi) noexcept {
        const double u = static_cast<double>(next() >> 11) * (1.0 / 9007199254740992.0);
        return lo + u * (hi - lo);
    }
};

btk::core::Vec3d parse_vec3_json(yyjson_val* arr) {
    return {
        yyjson_get_num(yyjson_arr_get(arr, 0)),
        yyjson_get_num(yyjson_arr_get(arr, 1)),
        yyjson_get_num(yyjson_arr_get(arr, 2)),
    };
}

btk::core::Vec3d box_center(const std::array<double, 6>& b) noexcept {
    return {0.5 * (b[0] + b[1]), 0.5 * (b[2] + b[3]), 0.5 * (b[4] + b[5])};
}

bool is_ball_entity_name(std::string_view name) noexcept {
    return name == "Ball_Wood" || name == "Ball_Stone" || name == "Ball_Paper";
}

std::string strip_ball_prefix(std::string_view name) {
    if (name.starts_with("Ball_")) return std::string(name.substr(5));
    return std::string(name);
}

std::vector<std::string> split_csv_row(const std::string& line) {
    std::vector<std::string> cols;
    std::size_t s = 0;
    while (s <= line.size()) {
        const std::size_t c = line.find(',', s);
        if (c == std::string::npos) {
            cols.push_back(line.substr(s));
            break;
        }
        cols.push_back(line.substr(s, c - s));
        s = c + 1;
    }
    for (auto& col : cols) {
        while (!col.empty() && (col.back() == '\r' || col.back() == ' ')) col.pop_back();
        while (!col.empty() && col.front() == ' ') col.erase(col.begin());
        if (col.size() >= 2 && col.front() == '"' && col.back() == '"') {
            col = col.substr(1, col.size() - 2);
        }
    }
    return cols;
}

using FrameBodies = std::map<int, btk::runtime::BodyState>;

std::map<int, FrameBodies> parse_physics_frames(
    const std::filesystem::path& csv_path,
    const std::set<std::string>& wanted_names,
    bool match_generic_boxes,
    int min_frame) {
    std::map<int, FrameBodies> out;
    std::ifstream in(csv_path);
    if (!in) return out;
    std::string line;
    if (!std::getline(in, line)) return out;
    auto hdr = split_csv_row(line);
    int idx_frame = -1, idx_id = -1, idx_name = -1, idx_m12 = -1, idx_m13 = -1, idx_m14 = -1;
    for (std::size_t i = 0; i < hdr.size(); ++i) {
        if (hdr[i] == "frame") idx_frame = static_cast<int>(i);
        else if (hdr[i] == "id") idx_id = static_cast<int>(i);
        else if (hdr[i] == "name") idx_name = static_cast<int>(i);
        else if (hdr[i] == "m12") idx_m12 = static_cast<int>(i);
        else if (hdr[i] == "m13") idx_m13 = static_cast<int>(i);
        else if (hdr[i] == "m14") idx_m14 = static_cast<int>(i);
    }
    if (idx_frame < 0 || idx_id < 0 || idx_name < 0 || idx_m12 < 0 || idx_m13 < 0 || idx_m14 < 0) {
        return out;
    }
    const std::size_t need = static_cast<std::size_t>(
        std::max({idx_frame, idx_id, idx_name, idx_m12, idx_m13, idx_m14})) + 1;

    while (std::getline(in, line)) {
        if (line.empty()) continue;
        auto cols = split_csv_row(line);
        if (cols.size() < need) continue;
        int frame = 0;
        int bid = 0;
        try {
            frame = std::stoi(cols[static_cast<std::size_t>(idx_frame)]);
            if (frame < min_frame) continue;
            const std::string& bname = cols[static_cast<std::size_t>(idx_name)];
            if (!wanted_names.empty() && !wanted_names.contains(bname)) {
                if (!(match_generic_boxes && bname.starts_with("P_Box_MF"))) continue;
            }
            bid = std::stoi(cols[static_cast<std::size_t>(idx_id)]);
            btk::core::Vec3d pos{
                std::stod(cols[static_cast<std::size_t>(idx_m12)]),
                std::stod(cols[static_cast<std::size_t>(idx_m13)]),
                std::stod(cols[static_cast<std::size_t>(idx_m14)]),
            };
            out[frame][bid] = btk::runtime::BodyState{bname, pos};
        } catch (...) {
        }
    }
    return out;
}

btk::runtime::State make_frame_state(
    const btk::runtime::State& base,
    int frame,
    std::string ball,
    btk::core::Vec3d pos,
    const FrameBodies& bodies) {
    btk::runtime::State st = base;
    st.frame = frame;
    st.ball = std::move(ball);
    st.at = pos;
    st.raw_bodies.reset();
    st.non_ball_raw_cache.reset();
    st.bodies_decoded = true;
    st.turns_decoded = true;
    st.bodies_cache = bodies;
    st.turns_cache.reset();
    return st;
}

std::vector<std::string> generate_adversarial_episode(
    SplitMix64& rng,
    const btk::runtime::State& start_state,
    const std::vector<AntiCheeseInvariant>& invariants,
    const std::vector<btk::core::Vec3d>& route_points,
    int episode_idx,
    int steps_per_episode,
    int step_frames) {
    std::vector<btk::core::Vec3d> targets;
    for (const auto& inv : invariants) {
        if (inv.attract_point.has_value()) targets.push_back(*inv.attract_point);
        else if (inv.box.has_value()) targets.push_back(box_center(*inv.box));
        else if (inv.target.has_value()) targets.push_back(*inv.target);
    }

    std::vector<std::string> cmds;
    if (!targets.empty()) {
        const auto tgt = targets[static_cast<std::size_t>(episode_idx) % targets.size()];
        const int mode = episode_idx % 4;
        if (mode == 0) {
            const int total_f = std::min(btk::runtime::kMostFrames, std::max(60, steps_per_episode * step_frames));
            const double jx = rng.uniform(-1.5, 1.5);
            const double jz = rng.uniform(-1.5, 1.5);
            std::ostringstream os;
            os << "steer " << total_f << " 0 " << (tgt.x + jx) << "," << (tgt.z + jz);
            cmds.push_back(os.str());
            return cmds;
        }
        if (mode == 1) {
            const double dx = tgt.x - start_state.at.x;
            const double dz = tgt.z - start_state.at.z;
            const double ln = std::max(1e-9, std::hypot(dx, dz));
            int key = btk::runtime::world_dir_to_key(dx / ln, dz / ln, start_state.camera);
            if (key == 0) key = btk::autoplay::kActionKeys[1 + (rng.next() % (btk::autoplay::kActionKeys.size() - 1))];
            for (int s = 0; s < steps_per_episode; ++s) {
                int k_use = (s < steps_per_episode - 1 || (rng.next() % 10) < 7)
                    ? key
                    : btk::autoplay::kActionKeys[1 + (rng.next() % (btk::autoplay::kActionKeys.size() - 1))];
                cmds.push_back("step " + std::to_string(step_frames) + " " + std::to_string(k_use));
            }
            return cmds;
        }
        if (mode == 2) {
            const double dx = tgt.x - start_state.at.x;
            const double dz = tgt.z - start_state.at.z;
            const double ln = std::max(1e-9, std::hypot(dx, dz));
            int back_key = btk::runtime::world_dir_to_key(-dx / ln, -dz / ln, start_state.camera);
            int fwd_key = btk::runtime::world_dir_to_key(dx / ln, dz / ln, start_state.camera);
            if (back_key == 0) back_key = btk::runtime::kKeyDown;
            if (fwd_key == 0) fwd_key = btk::runtime::kKeyUp;
            cmds.push_back("step " + std::to_string(step_frames) + " " + std::to_string(back_key));
            for (int s = 1; s < steps_per_episode; ++s) {
                cmds.push_back("step " + std::to_string(step_frames) + " " + std::to_string(fwd_key));
            }
            return cmds;
        }
    }

    if (!route_points.empty() && (episode_idx % 2 == 1)) {
        const std::size_t prefix_len = std::max<std::size_t>(
            1, static_cast<std::size_t>(rng.next() % route_points.size()));
        std::ostringstream steer;
        for (std::size_t p = 0; p < prefix_len; ++p) {
            if (p > 0) steer << ";";
            steer << route_points[p].x << "," << route_points[p].z;
        }
        cmds.push_back("steer " + std::to_string(std::min(btk::runtime::kMostFrames, step_frames * 6)) +
                       " 0 " + steer.str());
    }
    for (int s = 0; s < steps_per_episode; ++s) {
        const int key = btk::autoplay::kActionKeys[1 + (rng.next() % (btk::autoplay::kActionKeys.size() - 1))];
        const std::array<int, 3> durs = {
            std::max(10, step_frames / 2),
            step_frames,
            std::min(btk::runtime::kMostFrames, (step_frames * 3) / 2),
        };
        const int dur = durs[rng.next() % durs.size()];
        cmds.push_back("step " + std::to_string(dur) + " " + std::to_string(key));
    }
    return cmds;
}

struct EpisodeScanResult {
    btk::runtime::State final_state;
    std::optional<InvariantBreach> breach;
};

EpisodeScanResult scan_episode_for_breaches(
    const btk::core::Nmo& nmo,
    const std::filesystem::path& game,
    const std::filesystem::path& level_nmo,
    const std::vector<std::string>& commands,
    const std::vector<std::string>& setup_commands,
    int sector,
    const std::string& ball,
    const std::vector<AntiCheeseInvariant>& rules,
    const std::filesystem::path& scratch_dir) {
    std::vector<std::string> all_cmds = setup_commands;
    all_cmds.insert(all_cmds.end(), commands.begin(), commands.end());

    const auto trace_path = scratch_dir / "physics.csv";
    std::error_code ec;
    std::filesystem::remove(trace_path, ec);

    std::vector<btk::runtime::State> states_out;
    const auto res = btk::runtime::replay_control_commands(
        nmo, game, level_nmo, all_cmds, sector, ball, true, trace_path, &states_out);
    if (res.exit_code != 0 || states_out.size() != all_cmds.size() + 1) {
        throw std::runtime_error("incomplete continuous replay");
    }

    const std::size_t setup_n = setup_commands.size();
    btk::runtime::State prev = states_out[setup_n];
    if (prev.deaths > 0 || prev.finished) {
        throw std::runtime_error("setup ended in a terminal state");
    }

    bool has_body_rules = false;
    bool watch_generic_boxes = false;
    bool needs_ball_frames = false;
    std::set<std::string> wanted_names{"Ball_Wood", "Ball_Stone", "Ball_Paper"};
    for (const auto& r : rules) {
        if (r.body_name.has_value() && !r.body_name->empty()) {
            has_body_rules = true;
            wanted_names.insert(*r.body_name);
            if (r.body_spawn.has_value() && r.body_name->starts_with("P_Box_")) {
                watch_generic_boxes = true;
            }
        }
        if (r.kind == "forbidden_zone" || r.kind == "forbidden_section") {
            needs_ball_frames = true;
        }
    }

    auto frames_map = parse_physics_frames(
        trace_path, wanted_names, watch_generic_boxes,
        has_body_rules ? 0 : (prev.frame + 1));

    std::map<std::string, int> bindings;
    auto bind_from_bodies = [&](const btk::runtime::State& st) {
        for (const auto& r : rules) {
            if (r.body_name.has_value() && !r.body_name->empty() && !bindings.contains(*r.body_name)) {
                if (auto bid = btk::runtime::bind_box(st, *r.body_name, r.body_spawn); bid.has_value()) {
                    bindings[*r.body_name] = *bid;
                }
            }
        }
    };

    if (has_body_rules) {
        for (const auto& [fr, bm] : frames_map) {
            if (fr > prev.frame) break;
            bind_from_bodies(make_frame_state(prev, fr, prev.ball, prev.at, bm));
        }
    }

    std::set<std::string> occupied;
    if (!setup_commands.empty()) {
        for (const auto& r : rules) {
            if (r.kind == "forbidden_zone" && evaluate_invariant_breach(r, prev).has_value()) {
                occupied.insert(r.invariant_id);
            }
        }
    }

    for (std::size_t idx = 0; idx < commands.size(); ++idx) {
        const auto& end = states_out[setup_n + 1 + idx];
        for (int frame = prev.frame + 1; frame <= end.frame; ++frame) {
            if (frame == end.frame && end.deaths > 0) {
                return {res.final_state, std::nullopt};
            }
            FrameBodies bodies;
            if (auto fit = frames_map.find(frame); fit != frames_map.end()) {
                bodies = fit->second;
            }
            std::vector<std::pair<std::string, btk::core::Vec3d>> balls;
            for (const auto& [bid, entry] : bodies) {
                (void)bid;
                if (is_ball_entity_name(entry.name)) {
                    balls.emplace_back(entry.name, entry.position);
                }
            }
            if (balls.size() != 1 && needs_ball_frames) {
                throw std::runtime_error("cannot identify a unique player at frame " + std::to_string(frame));
            }
            const std::string bname = (balls.size() == 1) ? strip_ball_prefix(balls[0].first) : prev.ball;
            const btk::core::Vec3d bpos = (balls.size() == 1) ? balls[0].second : prev.at;
            const btk::runtime::State& base_ref = (frame == end.frame) ? end : prev;
            btk::runtime::State state = make_frame_state(base_ref, frame, bname, bpos, bodies);
            bind_from_bodies(state);

            for (const auto& rule : rules) {
                std::optional<int> body_id;
                if (rule.body_name.has_value()) {
                    if (auto bit = bindings.find(*rule.body_name); bit != bindings.end()) {
                        body_id = bit->second;
                    }
                }
                if (rule.kind == "blocked_push" && (!body_id.has_value() || !bodies.contains(*body_id))) {
                    throw std::runtime_error(rule.invariant_id + ": unbound body at frame " + std::to_string(frame));
                }
                btk::runtime::State observed = state;
                if (rule.kind == "early_finish") {
                    observed.checkpoints = state.checkpoints - res.opening_state.checkpoints;
                }
                auto hit = evaluate_invariant_breach(rule, observed, &prev, rule.grounded_only, body_id);
                if (occupied.contains(rule.invariant_id)) {
                    if (!hit.has_value()) occupied.erase(rule.invariant_id);
                    continue;
                }
                if (hit.has_value()) {
                    hit->command_index = static_cast<int>(idx);
                    return {res.final_state, hit};
                }
            }
            prev = std::move(state);
        }
        if (end.finished) break;
    }

    return {res.final_state, std::nullopt};
}

} // namespace

std::vector<AntiCheeseInvariant> derive_anti_cheese_invariants(
    yyjson_val* semantics_obj,
    yyjson_val* witness_obj,
    int start_sector) {
    std::vector<AntiCheeseInvariant> out;

    // 1. Blocked box pushes in room puzzles
    if (semantics_obj && yyjson_is_obj(semantics_obj)) {
        if (yyjson_val* rooms = yyjson_obj_get(semantics_obj, "rooms"); rooms && yyjson_is_arr(rooms)) {
            std::size_t ri = 0, rm = 0;
            yyjson_val* room = nullptr;
            yyjson_arr_foreach(rooms, ri, rm, room) {
                const int sec = static_cast<int>(btk::core::json_int(room, "sector").value_or(1));
                if (sec < start_sector) continue;
                const std::string rid(btk::core::json_str(room, "entity_id").value_or("room"));
                std::map<std::string, btk::core::Vec3d> tile_centers;
                if (yyjson_val* tiles = yyjson_obj_get(room, "tiles"); tiles && yyjson_is_arr(tiles)) {
                    std::size_t ti = 0, tm = 0;
                    yyjson_val* tv = nullptr;
                    yyjson_arr_foreach(tiles, ti, tm, tv) {
                        auto tid = btk::core::json_str(tv, "local_id");
                        if (!tid) tid = btk::core::json_str(tv, "id");
                        yyjson_val* ctr = yyjson_obj_get(tv, "center");
                        if (tid && ctr && yyjson_is_arr(ctr) && yyjson_arr_size(ctr) >= 3) {
                            tile_centers[std::string(*tid)] = parse_vec3_json(ctr);
                        }
                    }
                }

                struct BoxInfo {
                    std::string name;
                    std::optional<btk::core::Vec3d> spawn;
                };
                std::vector<BoxInfo> boxes;
                if (yyjson_val* barr = yyjson_obj_get(room, "boxes"); barr && yyjson_is_arr(barr)) {
                    std::size_t bi = 0, bm = 0;
                    yyjson_val* bv = nullptr;
                    yyjson_arr_foreach(barr, bi, bm, bv) {
                        auto bn = btk::core::json_str(bv, "native_name");
                        if (!bn || bn->empty()) bn = btk::core::json_str(bv, "native_object");
                        if (!bn || bn->empty()) bn = btk::core::json_str(bv, "entity_id");
                        if (!bn || bn->empty()) continue;
                        BoxInfo info;
                        info.name = std::string(*bn);
                        if (yyjson_val* sp = yyjson_obj_get(bv, "spawn_position");
                            sp && yyjson_is_arr(sp) && yyjson_arr_size(sp) >= 3) {
                            info.spawn = parse_vec3_json(sp);
                        }
                        boxes.push_back(std::move(info));
                    }
                }

                if (yyjson_val* pushes = yyjson_obj_get(room, "blocked_box_pushes");
                    pushes && yyjson_is_arr(pushes)) {
                    std::size_t pi = 0, pm = 0;
                    yyjson_val* pv = nullptr;
                    yyjson_arr_foreach(pushes, pi, pm, pv) {
                        const std::string from_tile(btk::core::json_str(pv, "from_tile").value_or(""));
                        const std::string to_tile(btk::core::json_str(pv, "to_tile").value_or(""));
                        if (!tile_centers.contains(from_tile) || !tile_centers.contains(to_tile) ||
                            from_tile == to_tile) {
                            throw std::invalid_argument(
                                rid + ": invalid blocked push " + from_tile + " -> " + to_tile);
                        }
                        const auto from_pos = tile_centers.at(from_tile);
                        const auto target = tile_centers.at(to_tile);
                        for (const auto& b : boxes) {
                            AntiCheeseInvariant inv;
                            inv.invariant_id = rid + "/blocked_push/" + std::to_string(pi + 1) + "/" + b.name;
                            inv.kind = "blocked_push";
                            inv.description = "Box " + b.name + " must not bypass stopper from " +
                                              from_tile + " into " + to_tile;
                            inv.body_name = b.name;
                            inv.body_spawn = b.spawn;
                            inv.from_target = from_pos;
                            inv.target = target;
                            inv.radius = 2.5;
                            inv.attract_point = from_pos;
                            out.push_back(std::move(inv));
                        }
                    }
                }
            }
        }

        // 2. Multi-sector checkpoint sequence guard
        if (yyjson_val* cps = yyjson_obj_get(semantics_obj, "checkpoints"); cps && yyjson_is_arr(cps)) {
            int count = 0;
            std::size_t ci = 0, cm = 0;
            yyjson_val* cv = nullptr;
            yyjson_arr_foreach(cps, ci, cm, cv) {
                const int sec_before = static_cast<int>(btk::core::json_int(cv, "sector_before").value_or(1));
                if (sec_before >= start_sector) ++count;
            }
            if (count > 0) {
                AntiCheeseInvariant inv;
                inv.invariant_id = "level/no_checkpoint_skip_finish";
                inv.kind = "early_finish";
                inv.description = "Level finish requires all " + std::to_string(count) + " checkpoint(s) first";
                inv.min_checkpoints = count;
                out.push_back(std::move(inv));
            }
        }
    }

    // 3. Decoy forbidden sections / zones from `routes_witness.json`
    if (witness_obj && yyjson_is_obj(witness_obj)) {
        if (yyjson_val* probes = yyjson_obj_get(witness_obj, "probes"); probes && yyjson_is_arr(probes)) {
            std::size_t pi = 0, pm = 0;
            yyjson_val* probe = nullptr;
            yyjson_arr_foreach(probes, pi, pm, probe) {
                const std::string role(btk::core::json_str(probe, "role").value_or(""));
                if (!role.starts_with("decoy_")) continue;
                auto pid = btk::core::json_str(probe, "probe_id");
                if (!pid) pid = btk::core::json_str(probe, "id");
                const std::string probe_id(pid.value_or(role));

                if (yyjson_val* fsecs = yyjson_obj_get(probe, "forbidden_sections");
                    fsecs && yyjson_is_arr(fsecs)) {
                    std::size_t fi = 0, fm = 0;
                    yyjson_val* sec = nullptr;
                    yyjson_arr_foreach(fsecs, fi, fm, sec) {
                        yyjson_val* ctr = yyjson_obj_get(sec, "center");
                        if (!ctr || !yyjson_is_arr(ctr) || yyjson_arr_size(ctr) < 3) continue;
                        const auto c = parse_vec3_json(ctr);
                        yyjson_val* norm = yyjson_obj_get(sec, "normal");
                        if (norm && yyjson_is_arr(norm) && yyjson_arr_size(norm) >= 3) {
                            SectionPlane sp;
                            sp.id = std::string(btk::core::json_str(sec, "section_id")
                                                    .value_or(probe_id + "/forbidden_" + std::to_string(fi + 1)));
                            sp.center = c;
                            sp.normal_xz = {
                                yyjson_get_num(yyjson_arr_get(norm, 0)),
                                yyjson_get_num(yyjson_arr_get(norm, 2)),
                            };
                            sp.half_width = btk::core::json_num(sec, "half_width").value_or(3.5);
                            sp.y_min = btk::core::json_num(sec, "y_min").value_or(c.y - 1.5);
                            sp.y_max = btk::core::json_num(sec, "y_max").value_or(c.y + 5.5);

                            AntiCheeseInvariant inv;
                            inv.invariant_id = "witness/" + probe_id + "/forbidden_" + std::to_string(fi + 1);
                            inv.kind = "forbidden_section";
                            inv.description = "Decoy " + probe_id + " (" + role +
                                              ") must not cross forbidden section #" + std::to_string(fi + 1);
                            inv.section = sp;
                            inv.attract_point = c;
                            out.push_back(std::move(inv));
                        } else {
                            const double half_w = btk::core::json_num(sec, "half_width").value_or(3.0);
                            const double half_h = btk::core::json_num(sec, "half_height").value_or(2.5);
                            AntiCheeseInvariant inv;
                            inv.invariant_id = "witness/" + probe_id + "/forbidden_" + std::to_string(fi + 1);
                            inv.kind = "forbidden_zone";
                            inv.description = "Decoy " + probe_id + " (" + role +
                                              ") must not breach forbidden zone #" + std::to_string(fi + 1);
                            inv.box = std::array<double, 6>{
                                c.x - half_w, c.x + half_w,
                                c.y - half_h, c.y + half_h,
                                c.z - half_w, c.z + half_w};
                            inv.attract_point = c;
                            out.push_back(std::move(inv));
                        }
                    }
                }
            }
        }
    }

    return out;
}

std::optional<InvariantBreach> evaluate_invariant_breach(
    const AntiCheeseInvariant& invariant,
    const btk::runtime::State& state,
    const btk::runtime::State* prev_state,
    bool grounded_only,
    std::optional<int> body_id) {
    if (state.deaths > 0) return std::nullopt;

    if (invariant.kind == "forbidden_zone" && invariant.box.has_value()) {
        const auto& b = *invariant.box;
        if (b[0] <= state.at.x && state.at.x <= b[1] &&
            b[2] <= state.at.y && state.at.y <= b[3] &&
            b[4] <= state.at.z && state.at.z <= b[5]) {
            if ((grounded_only || invariant.grounded_only) && !state.grounded.has_value()) {
                return std::nullopt;
            }
            InvariantBreach br;
            br.invariant_id = invariant.invariant_id;
            br.kind = invariant.kind;
            br.frame = state.frame;
            br.position = state.at;
            br.ball = state.ball;
            return br;
        }
        return std::nullopt;
    }

    if (invariant.kind == "forbidden_section" && invariant.section.has_value()) {
        if (!prev_state || prev_state->deaths > 0) return std::nullopt;
        const std::vector<TraceRow> seg = {
            TraceRow{prev_state->frame, prev_state->at, 0, prev_state->ball, "", 0},
            TraceRow{state.frame, state.at, 0, state.ball, "", 0},
        };
        const auto crossings = detect_section_crossings(seg, {*invariant.section});
        if (crossings.empty()) return std::nullopt;
        const auto& ev = crossings[0];
        InvariantBreach br;
        br.invariant_id = invariant.invariant_id;
        br.kind = invariant.kind;
        br.frame = ev.frame;
        br.direction = ev.direction;
        br.section_id = ev.section_id;
        br.position = ev.point;
        br.ball = state.ball;
        return br;
    }

    if (invariant.kind == "blocked_push" && invariant.body_name.has_value() &&
        invariant.from_target.has_value() && invariant.target.has_value()) {
        if (!prev_state || prev_state->deaths > 0) return std::nullopt;
        const auto bpos = btk::runtime::box_position(state, *invariant.body_name, body_id);
        if (!bpos.has_value()) return std::nullopt;
        if (std::abs(bpos->y - invariant.target->y) > 3.0) return std::nullopt;
        const auto prev_bpos = btk::runtime::box_position(*prev_state, *invariant.body_name, body_id);
        if (!prev_bpos.has_value()) return std::nullopt;

        const double ex = invariant.target->x - invariant.from_target->x;
        const double ez = invariant.target->z - invariant.from_target->z;
        const double elen = std::hypot(ex, ez);
        if (elen <= 1e-6) return std::nullopt;
        const double ux = ex / elen;
        const double uz = ez / elen;
        const double px = -uz;
        const double pz = ux;
        const double mx = 0.5 * (invariant.from_target->x + invariant.target->x);
        const double mz = 0.5 * (invariant.from_target->z + invariant.target->z);

        const double prev_along = (prev_bpos->x - mx) * ux + (prev_bpos->z - mz) * uz;
        const double prev_lat = std::abs((prev_bpos->x - mx) * px + (prev_bpos->z - mz) * pz);
        const double cur_along = (bpos->x - mx) * ux + (bpos->z - mz) * uz;
        const double cur_lat = std::abs((bpos->x - mx) * px + (bpos->z - mz) * pz);
        const double corridor_hw = elen * 0.5;
        if (!(-elen <= prev_along && prev_along < 0.0 &&
              0.0 <= cur_along && cur_along < elen &&
              prev_lat <= corridor_hw && cur_lat <= corridor_hw)) {
            return std::nullopt;
        }
        InvariantBreach br;
        br.invariant_id = invariant.invariant_id;
        br.kind = invariant.kind;
        br.frame = state.frame;
        br.body = *invariant.body_name;
        br.position = *bpos;
        br.ball = state.ball;
        return br;
    }

    if (invariant.kind == "early_finish") {
        if (state.finished && state.checkpoints < invariant.min_checkpoints) {
            InvariantBreach br;
            br.invariant_id = invariant.invariant_id;
            br.kind = invariant.kind;
            br.frame = state.frame;
            br.checkpoints = state.checkpoints;
            br.required_checkpoints = invariant.min_checkpoints;
            br.position = state.at;
            br.ball = state.ball;
            return br;
        }
        return std::nullopt;
    }

    return std::nullopt;
}

FuzzReport fuzz_anti_cheese(
    const btk::core::Nmo& nmo,
    const std::filesystem::path& game,
    const std::filesystem::path& level_nmo,
    const std::filesystem::path& work_dir,
    const FuzzOptions& opts) {
    FuzzReport rep;
    rep.seed = opts.seed;
    SplitMix64 rng(opts.seed);

    std::filesystem::path proj_dir;
    if (opts.project_dir.has_value()) {
        proj_dir = *opts.project_dir;
    } else if (std::filesystem::is_directory(level_nmo)) {
        proj_dir = level_nmo;
    } else {
        const auto parent = level_nmo.parent_path();
        if (!parent.empty() &&
            (std::filesystem::is_regular_file(parent / "gameplay_semantics.json") ||
             std::filesystem::is_regular_file(parent / "routes_witness.json") ||
             std::filesystem::is_regular_file(parent / "manifest.json"))) {
            proj_dir = parent;
        }
    }

    std::optional<btk::core::JsonDoc> sem_doc;
    std::optional<btk::core::JsonDoc> wit_doc;
    if (!proj_dir.empty()) {
        if (std::filesystem::is_regular_file(proj_dir / "gameplay_semantics.json")) {
            sem_doc.emplace(btk::core::JsonDoc::parse_file(proj_dir / "gameplay_semantics.json"));
        }
        if (std::filesystem::is_regular_file(proj_dir / "routes_witness.json")) {
            wit_doc.emplace(btk::core::JsonDoc::parse_file(proj_dir / "routes_witness.json"));
        }
    }

    std::vector<AntiCheeseInvariant> inv_list = opts.invariants;
    if (inv_list.empty()) {
        inv_list = derive_anti_cheese_invariants(
            sem_doc ? sem_doc->root() : nullptr,
            wit_doc ? wit_doc->root() : nullptr,
            opts.sector);
    }
    const bool has_early_finish = std::any_of(inv_list.begin(), inv_list.end(), [](const auto& r) {
        return r.kind == "early_finish";
    });
    if (!has_early_finish && opts.expected_checkpoints > 0) {
        AntiCheeseInvariant ef;
        ef.invariant_id = "level/no_checkpoint_skip_finish";
        ef.kind = "early_finish";
        ef.description = "Level finish requires all " + std::to_string(opts.expected_checkpoints) + " checkpoint(s) first";
        ef.min_checkpoints = opts.expected_checkpoints;
        inv_list.push_back(std::move(ef));
    }
    rep.invariants = inv_list;
    if (inv_list.empty()) {
        rep.status = "skipped";
        rep.verdict = "NO_INVARIANTS";
        return rep;
    }

    bool has_spatial_or_body = false;
    bool has_body_rules = false;
    for (const auto& r : inv_list) {
        if (r.kind != "early_finish") has_spatial_or_body = true;
        if (r.body_name.has_value() && !r.body_name->empty()) has_body_rules = true;
    }

    std::filesystem::create_directories(work_dir);
    auto root = btk::autoplay::PoolSim::start(
        nmo, game, level_nmo, work_dir / "fuzz_pool", opts.sector, opts.ball, opts.workers);
    try {
        if (!opts.setup_commands.empty()) {
            root->run_many(opts.setup_commands);
        }
        root->rebase();

        const btk::runtime::State base_state = root->state();
        std::vector<std::vector<std::string>> seqs;
        seqs.reserve(static_cast<std::size_t>(opts.trials));
        for (int t = 0; t < opts.trials; ++t) {
            seqs.push_back(generate_adversarial_episode(
                rng, base_state, inv_list, opts.route_points,
                t, opts.steps_per_trial, opts.hold_frames));
        }

        std::vector<btk::autoplay::SimPool::ProbeCommandsRequest> reqs;
        reqs.reserve(seqs.size());
        for (const auto& seq : seqs) {
            reqs.push_back(btk::autoplay::SimPool::ProbeCommandsRequest{root, seq});
        }
        const auto states = root->pool()->probe_commands_many(reqs, has_body_rules);
        rep.trials_run = static_cast<int>(states.size());

        const auto scan_dir = work_dir / "fuzz_scan";
        std::filesystem::create_directories(scan_dir);

        for (std::size_t i = 0; i < states.size(); ++i) {
            const auto& st = states[i];
            if (!has_spatial_or_body) {
                bool candidate = false;
                for (const auto& r : inv_list) {
                    if (r.kind == "early_finish" && st.finished && st.deaths == 0 &&
                        st.checkpoints < r.min_checkpoints) {
                        candidate = true;
                        break;
                    }
                }
                if (!candidate) {
                    ++rep.episodes_completed;
                    continue;
                }
                std::vector<std::string> all_cmds = opts.setup_commands;
                all_cmds.insert(all_cmds.end(), seqs[i].begin(), seqs[i].end());
                const auto replay = btk::runtime::replay_control_commands(
                    nmo, game, level_nmo, all_cmds, opts.sector, opts.ball, false);
                ++rep.episodes_completed;
                for (const auto& r : inv_list) {
                    if (auto hit = evaluate_invariant_breach(r, replay.final_state); hit.has_value()) {
                        FuzzWitness w;
                        w.trial_index = static_cast<int>(i);
                        w.finish_frame = st.frame;
                        w.checkpoints_hit = st.checkpoints;
                        w.replay_confirmed = true;
                        w.commands = all_cmds;
                        w.invariant_id = hit->invariant_id;
                        w.kind = hit->kind;
                        w.frame = hit->frame;
                        w.position = hit->position;
                        w.ball = hit->ball;
                        w.description = r.description;
                        rep.cheese_witnesses.push_back(std::move(w));
                        break;
                    }
                }
                if (!rep.cheese_witnesses.empty() && opts.stop_on_first_breach) break;
                continue;
            }

            try {
                const auto scanned = scan_episode_for_breaches(
                    nmo, game, level_nmo, seqs[i], opts.setup_commands,
                    opts.sector, opts.ball, inv_list, scan_dir);
                const auto& obs = scanned.final_state;
                const double dist = std::hypot(
                    st.at.x - obs.at.x,
                    std::hypot(st.at.y - obs.at.y, st.at.z - obs.at.z));
                if (st.frame != obs.frame || st.deaths != obs.deaths ||
                    st.finished != obs.finished || st.checkpoints != obs.checkpoints ||
                    st.ball != obs.ball || dist > 0.001) {
                    ++rep.replay_mismatches;
                    continue;
                }
                ++rep.episodes_completed;
                if (!scanned.breach.has_value()) continue;
                const auto& hit = *scanned.breach;
                auto rule_it = std::find_if(inv_list.begin(), inv_list.end(), [&](const auto& r) {
                    return r.invariant_id == hit.invariant_id;
                });
                if (rule_it == inv_list.end()) continue;

                const std::size_t prefix_len = static_cast<std::size_t>(hit.command_index + 1);
                std::vector<std::string> prefix(seqs[i].begin(), seqs[i].begin() + static_cast<std::ptrdiff_t>(prefix_len));
                const auto confirm_scan = scan_episode_for_breaches(
                    nmo, game, level_nmo, prefix, opts.setup_commands,
                    opts.sector, opts.ball, {*rule_it}, scan_dir);
                if (!confirm_scan.breach.has_value() ||
                    confirm_scan.breach->invariant_id != hit.invariant_id ||
                    confirm_scan.breach->frame != hit.frame) {
                    ++rep.replay_mismatches;
                    continue;
                }

                std::vector<std::string> full_cmds = opts.setup_commands;
                full_cmds.insert(full_cmds.end(), prefix.begin(), prefix.end());
                FuzzWitness w;
                w.trial_index = static_cast<int>(i);
                w.finish_frame = hit.frame;
                w.checkpoints_hit = obs.checkpoints;
                w.replay_confirmed = true;
                w.commands = std::move(full_cmds);
                w.invariant_id = hit.invariant_id;
                w.kind = hit.kind;
                w.frame = hit.frame;
                w.position = hit.position;
                w.ball = hit.ball;
                w.description = rule_it->description;
                rep.cheese_witnesses.push_back(std::move(w));
                if (opts.stop_on_first_breach) break;
            } catch (...) {
                ++rep.replay_mismatches;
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
    if (any_confirmed) {
        rep.status = "failed";
        rep.verdict = "BREACHED";
    } else if (rep.replay_mismatches > 0 || rep.episodes_completed < rep.trials_run) {
        rep.status = "inconclusive";
        rep.verdict = "INCONCLUSIVE";
    } else {
        rep.status = "passed";
        rep.verdict = "CLEAN_UNDER_BUDGET";
    }
    return rep;
}

std::string FuzzReport::to_json(bool pretty) const {
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_strcpy(doc.get(), root, "status", status.c_str());
    yyjson_mut_obj_add_strcpy(doc.get(), root, "verdict", verdict.c_str());
    yyjson_mut_obj_add_uint(doc.get(), root, "seed", seed);
    yyjson_mut_obj_add_int(doc.get(), root, "trials_run", trials_run);
    yyjson_mut_obj_add_int(doc.get(), root, "episodes_completed", episodes_completed);
    yyjson_mut_obj_add_int(doc.get(), root, "replay_mismatches", replay_mismatches);
    yyjson_mut_obj_add_uint(doc.get(), root, "witness_count", cheese_witnesses.size());

    yyjson_mut_val* warr = yyjson_mut_arr(doc.get());
    for (const auto& w : cheese_witnesses) {
        yyjson_mut_val* wo = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_int(doc.get(), wo, "trial_index", w.trial_index);
        yyjson_mut_obj_add_strcpy(doc.get(), wo, "invariant_id", w.invariant_id.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), wo, "kind", w.kind.c_str());
        const int eff_frame = (w.frame != 0) ? w.frame : w.finish_frame;
        yyjson_mut_obj_add_int(doc.get(), wo, "frame", eff_frame);
        yyjson_mut_obj_add_int(doc.get(), wo, "finish_frame", w.finish_frame);
        yyjson_mut_obj_add_int(doc.get(), wo, "checkpoints_hit", w.checkpoints_hit);
        yyjson_mut_obj_add_bool(doc.get(), wo, "replay_confirmed", w.replay_confirmed);
        yyjson_mut_val* pos = yyjson_mut_arr(doc.get());
        yyjson_mut_arr_add_real(doc.get(), pos, w.position.x);
        yyjson_mut_arr_add_real(doc.get(), pos, w.position.y);
        yyjson_mut_arr_add_real(doc.get(), pos, w.position.z);
        yyjson_mut_obj_add_val(doc.get(), wo, "position", pos);
        yyjson_mut_obj_add_strcpy(doc.get(), wo, "ball", w.ball.c_str());
        if (!w.description.empty()) {
            yyjson_mut_obj_add_strcpy(doc.get(), wo, "description", w.description.c_str());
        }
        yyjson_mut_val* cmds = yyjson_mut_arr(doc.get());
        for (const auto& cmd : w.commands) {
            yyjson_mut_arr_add_strcpy(doc.get(), cmds, cmd.c_str());
        }
        yyjson_mut_obj_add_val(doc.get(), wo, "commands", cmds);
        yyjson_mut_arr_append(warr, wo);
    }
    yyjson_mut_obj_add_val(doc.get(), root, "cheese_witnesses", warr);
    return doc.dump(pretty ? YYJSON_WRITE_PRETTY : 0);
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
    const bool is_dir = std::filesystem::is_directory(level_nmo);

    std::optional<btk::core::ProjectInspection> build_insp;
    if (is_dir) {
        build_insp = btk::core::inspect_project(level_nmo);
        rep.gates.push_back(VerifyGateResult{
            "build",
            build_insp->status,
            build_insp->status == "passed" ? "project build record verified" : build_insp->reason,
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
        const std::string lvl_status =
            (sum.errors > 0 || (opts.strict && sum.warnings > 0)) ? "failed"
            : (sum.warnings > 0 ? "review" : "passed");
        rep.gates.push_back(VerifyGateResult{
            "level",
            lvl_status,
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
        shadow_rep.shadow_objects == 0 ? "unavailable" :
            (!opts.strict && !shadow_rep.findings.empty() ? "review" : shadow_rep.status),
        "Static overlap estimate: " + std::to_string(shadow_rep.shadow_objects) + " shadow receivers, " +
        std::to_string(shadow_rep.findings.size()) + " findings",
    });

    std::optional<btk::core::JsonDoc> route_doc;
    std::optional<btk::route::RouteLayout> layout;
    if (is_dir && std::filesystem::is_regular_file(level_nmo / "route.json")) {
        route_doc.emplace(btk::core::JsonDoc::parse_file(level_nmo / "route.json"));
        layout.emplace(btk::route::layout_route(route_doc->root()));
    }

    const auto scene_checks = level_nmo / "scene_checks.json";
    if (is_dir && !route_doc && std::filesystem::is_regular_file(scene_checks))
        route_doc.emplace(btk::core::JsonDoc::parse_file(scene_checks));
    yyjson_val* surface_checks_val = route_doc ? yyjson_obj_get(route_doc->root(), "surface_checks") : nullptr;
    yyjson_val* props_val = route_doc ? yyjson_obj_get(route_doc->root(), "props") : nullptr;
    const auto surf_rep = btk::extract::inspect_surfaces(scene, surface_checks_val, props_val);
    {
        std::string surf_status = surf_rep.status;
        if (opts.strict && surf_status == "review") surf_status = "failed";
        rep.gates.push_back(VerifyGateResult{
            "surfaces",
            surf_status,
            std::to_string(surf_rep.receivers) + " receivers, " +
            std::to_string(surf_rep.layered_objects) + " layered, " +
            std::to_string(surf_rep.findings.size()) + " findings",
        });
    }

    auto coverage_gate = [&](const char* id, std::size_t declared, std::size_t checked) {
        rep.gates.push_back({id, !declared ? "skipped" : checked < declared ? "failed" : "passed",
            !declared ? "Unchecked: no constraints supplied" :
            std::to_string(checked) + "/" + std::to_string(declared) + " declared constraints checked"});
    };
    coverage_gate("joint_coverage", surf_rep.declared_joints, surf_rep.joints);
    coverage_gate("sweep_coverage", surf_rep.declared_sweeps, surf_rep.sweeps);

    bool design_failed = false;
    bool mech_template_mismatch = false;

    if (layout.has_value()) {
        // design: clashes + proximity + progression + layered/deck surfaces
        const auto clashes = btk::route::detect_clashes(*layout);
        const auto prox = btk::route::scan_proximity_hazards(*layout, false);
        std::optional<btk::route::ProgressionReport> prog;
        if (yyjson_val* pv = yyjson_obj_get(route_doc->root(), "progression"); pv && yyjson_is_obj(pv)) {
            prog = btk::route::analyze_progression(pv, static_cast<int>(layout->sectors.size()));
        }
        bool has_surface_design = (surface_checks_val != nullptr);
        if (!has_surface_design && props_val && yyjson_is_arr(props_val)) {
            std::size_t pi = 0, pm = 0;
            yyjson_val* pv = nullptr;
            yyjson_arr_foreach(props_val, pi, pm, pv) {
                auto sh = btk::core::json_str(pv, "shadow").value_or("");
                if (sh == "deck" || sh == "layered") { has_surface_design = true; break; }
            }
        }
        const bool surf_design_fail = has_surface_design && surf_rep.status == "failed";
        const bool surf_design_rev = has_surface_design && surf_rep.status == "review";
        const bool prog_fail = prog.has_value() && prog->status != "passed";
        const bool any_design_fail = !clashes.empty() || prog_fail || surf_design_fail ||
            (opts.strict && (!prox.hazards.empty() || surf_design_rev));
        const bool any_design_rev = !prox.hazards.empty() || surf_design_rev;
        const std::string design_status = any_design_fail ? "failed" : (any_design_rev ? "review" : "passed");
        design_failed = (design_status == "failed");
        rep.gates.push_back(VerifyGateResult{
            "design",
            design_status,
            std::to_string(clashes.size()) + " clashes, " +
            std::to_string(prox.hazards.size()) + " proximity hazards" +
            (prog ? (", progression=" + prog->status) : ""),
        });

        // connections
        rep.gates.push_back(VerifyGateResult{
            "connections",
            layout->open_connections.empty() ? "passed" : "failed",
            std::to_string(layout->open_connections.size()) + " open connection(s)",
        });

        // finish_balloon
        std::vector<std::string> balloon_errors;
        if (auto err = btk::game::finish_balloon_ball_error(layout->last_ball)) {
            balloon_errors.push_back(*err);
        }
        for (const auto& br : layout->branch_records) {
            if (br.role != "alt_main") continue;
            if (auto err = btk::game::finish_balloon_ball_error(br.exit_ball)) {
                balloon_errors.push_back(*err);
            }
        }
        rep.gates.push_back(VerifyGateResult{
            "finish_balloon",
            balloon_errors.empty() ? "passed" : "failed",
            "arrival ball " + layout->last_ball +
            (balloon_errors.empty() ? "" : (": " + balloon_errors.front())),
        });

        // scenery
        std::size_t omitted_scenery = 0;
        for (const auto& si : layout->scenery_items) {
            if (si.omitted) ++omitted_scenery;
        }
        if (std::filesystem::is_regular_file(level_nmo / "scenery_placement.json")) {
            try {
                auto spdoc = btk::core::JsonDoc::parse_file(level_nmo / "scenery_placement.json");
                if (yyjson_is_arr(spdoc.root())) {
                    std::size_t si = 0, sm = 0;
                    yyjson_val* sv = nullptr;
                    yyjson_arr_foreach(spdoc.root(), si, sm, sv) {
                        if (btk::core::json_str(sv, "action") == "omitted") ++omitted_scenery;
                    }
                }
            } catch (...) {
            }
        }
        std::size_t attach_errors = 0;
        std::size_t attach_checks = 0;
        if (std::filesystem::is_regular_file(level_nmo / "spatial_constraints.json")) {
            try {
                auto scdoc = btk::core::JsonDoc::parse_file(level_nmo / "spatial_constraints.json");
                const bool nat = btk::core::json_bool(scdoc.root(), "native_assets").value_or(false);
                yyjson_val* att = yyjson_obj_get(scdoc.root(), "attachments");
                if (nat && att && yyjson_is_arr(att)) {
                    attach_checks = yyjson_arr_size(att);
                    std::set<std::string> scene_names;
                    for (const auto& obj : scene) {
                        if (!obj.packed.empty()) scene_names.insert(obj.name);
                    }
                    std::size_t ai = 0, am = 0;
                    yyjson_val* av = nullptr;
                    yyjson_arr_foreach(att, ai, am, av) {
                        yyjson_val* pos = yyjson_obj_get(av, "position");
                        if (!pos || yyjson_is_null(pos)) {
                            yyjson_val* rule = yyjson_obj_get(av, "rule");
                            if (!btk::core::json_bool(rule, "allow_omit").value_or(false)) ++attach_errors;
                            continue;
                        }
                        yyjson_val* objs = yyjson_obj_get(av, "objects");
                        if (!objs || !yyjson_is_arr(objs) || yyjson_arr_size(objs) == 0) {
                            ++attach_errors;
                        } else {
                            std::size_t oi = 0, om = 0;
                            yyjson_val* ov = nullptr;
                            yyjson_arr_foreach(objs, oi, om, ov) {
                                if (!yyjson_is_str(ov) ||
                                    !scene_names.contains(std::string(yyjson_get_str(ov), yyjson_get_len(ov)))) {
                                    ++attach_errors;
                                    break;
                                }
                            }
                        }
                    }
                }
            } catch (...) {
            }
        }
        const std::string scenery_status = attach_errors > 0
            ? "failed"
            : (omitted_scenery > 0 ? "review" : "passed");
        rep.gates.push_back(VerifyGateResult{
            "scenery",
            scenery_status,
            std::to_string(attach_errors) + " attachment findings, " +
            std::to_string(omitted_scenery) + " omitted placements" +
            (attach_checks > 0 ? (", " + std::to_string(attach_checks) + " assemblies") : ""),
        });

        // mechanisms
        std::size_t modeled = 0;
        std::size_t unsupported = 0;
        std::size_t template_mismatches = 0;
        if (auto mc_txt = btk::core::load_asset_text("data/motion_catalog.json"); mc_txt.has_value()) {
            try {
                auto mdoc = btk::core::JsonDoc::parse(*mc_txt);
                yyjson_val* recipes = yyjson_obj_get(mdoc.root(), "recipes");
                for (const auto& mod : layout->modules) {
                    if (recipes && yyjson_obj_getn(recipes, mod.kind.data(), mod.kind.size())) ++modeled;
                    else ++unsupported;
                }
                for (const auto& dm : layout->detached_mechanisms) {
                    if (recipes && yyjson_obj_getn(recipes, dm.kind.data(), dm.kind.size())) ++modeled;
                    else ++unsupported;
                }
                if (opts.game.has_value() && recipes && yyjson_is_obj(recipes)) {
                    std::set<std::string> used_kinds;
                    for (const auto& mod : layout->modules) used_kinds.insert(mod.kind);
                    for (const auto& dm : layout->detached_mechanisms) used_kinds.insert(dm.kind);
                    for (const auto& kind : used_kinds) {
                        yyjson_val* tinfo = yyjson_obj_getn(recipes, kind.data(), kind.size());
                        if (!tinfo) continue;
                        auto rel = btk::core::json_str(tinfo, "template");
                        auto want = btk::core::json_str(tinfo, "sha256");
                        if (rel && want) {
                            const auto tp = *opts.game / std::string(*rel);
                            if (!std::filesystem::is_regular_file(tp) || btk::core::sha256_file(tp) != *want) {
                                ++template_mismatches;
                            }
                        }
                    }
                }
            } catch (...) {
            }
        }
        mech_template_mismatch = (template_mismatches > 0);
        const std::string mech_status = mech_template_mismatch
            ? "failed"
            : (unsupported > 0 ? "review" : "passed");
        rep.gates.push_back(VerifyGateResult{
            "mechanisms",
            mech_status,
            std::to_string(modeled) + " modeled, " +
            std::to_string(unsupported) + " unsupported, " +
            std::to_string(template_mismatches) + " template mismatches",
        });

        // clearance
        const auto clr_rep = check_clearance(scene, *layout);
        rep.gates.push_back(VerifyGateResult{
            "clearance",
            clr_rep.status,
            std::to_string(clr_rep.rail_segments) + " rail segments, " +
            std::to_string(clr_rep.floor_passages) + " floor passages, " +
            std::to_string(clr_rep.findings.size()) + " findings",
        });
    } else {
        rep.gates.push_back(VerifyGateResult{"design", "skipped", "No builder route snapshot."});
        rep.gates.push_back(VerifyGateResult{"connections", "skipped", "No builder route snapshot."});
        rep.gates.push_back(VerifyGateResult{"finish_balloon", "skipped", "No builder route snapshot."});
        rep.gates.push_back(VerifyGateResult{"scenery", "skipped", "No builder route snapshot."});
        rep.gates.push_back(VerifyGateResult{"mechanisms", "skipped", "No builder route snapshot."});
        rep.gates.push_back(VerifyGateResult{"clearance", "skipped", "No builder route snapshot."});
    }

    CameraOcclusion4WayOptions cam_opts;
    cam_opts.strict = opts.strict;
    const auto cam_rep = analyze_camera_occlusion_4way(scene, sample_camera_path(opts.route_points, 2.5), cam_opts);
    rep.gates.push_back(VerifyGateResult{
        "camera_occlusion",
        cam_rep.status,
        "Static four-way estimate: " + std::to_string(cam_rep.samples_tested) + " samples, " +
        std::to_string(cam_rep.blind_spots) + " blind spots, " +
        (cam_rep.transitions_tested ? std::to_string(cam_rep.forced_switches) + " forced switches"
                              : "switches unchecked (no contiguous path)"),
    });

    if (!scene.empty() && !layout.has_value()) {
        try {
            const auto topo = analyze_topology(scene);
            const bool missing_markers = std::any_of(
                topo.findings.begin(), topo.findings.end(),
                [](const std::string& f) { return f.find("missing start or finish marker") != std::string::npos; });
            if (missing_markers) {
                rep.gates.push_back(VerifyGateResult{"topology", "skipped", "Start or finish marker absent."});
            } else {
                rep.gates.push_back(VerifyGateResult{
                    "topology",
                    topo.status,
                    std::to_string(topo.nodes) + " nodes, max_layers=" + std::to_string(topo.max_layers) +
                    ", traps=" + std::to_string(topo.traps.size()) +
                    ", drop_shortcuts=" + std::to_string(topo.drop_shortcuts.size()),
                });
            }
        } catch (const std::exception& ex) {
            rep.gates.push_back(VerifyGateResult{"topology", "skipped", ex.what()});
        }
    }

    auto gate_status = [&](std::string_view id) -> std::string_view {
        for (const auto& g : rep.gates) {
            if (g.gate_id == id) return g.status;
        }
        return "";
    };

    if (opts.run_play && !opts.game) throw std::invalid_argument("--play requires --game");
    const bool has_waypoints = !opts.route_points.empty() ||
        (is_dir && std::filesystem::is_regular_file(level_nmo / "route_points.json"));
    const bool upstream_blocked = design_failed ||
        gate_status("connections") == "failed" ||
        gate_status("build") == "failed" ||
        gate_status("resources") == "failed" ||
        mech_template_mismatch;

    bool play_succeeded = false;
    std::filesystem::path play_dir;
    std::optional<int> play_finish_frame;
    bool death_zone_review = false;
    std::size_t missed_rewards_count = 0;

    if (opts.run_play && upstream_blocked) {
        rep.gates.push_back(VerifyGateResult{
            (opts.play_frames > 0 && has_waypoints) ? "play" : "autoplay_solve",
            "skipped",
            "Build inputs or native resources changed; refresh and rebuild first.",
        });
    } else if (opts.run_play && opts.game && opts.play_frames > 0 && has_waypoints) {
        play_dir = std::filesystem::absolute(opts.work_dir / "play");
        std::filesystem::create_directories(play_dir);
        {
            std::error_code ec;
            for (const auto* f : {"route_points.json", "route_sectors.json", "native_dynamics.json"}) {
                std::filesystem::remove(play_dir / f, ec);
            }
        }
        if (is_dir) {
            btk::extract::pack_release(level_nmo, play_dir / "Level_01.NMO", opts.nmo);
            for (const auto* f : {"route_points.json", "route_sectors.json"}) {
                if (std::filesystem::is_regular_file(level_nmo / f)) {
                    std::filesystem::copy_file(
                        level_nmo / f, play_dir / f, std::filesystem::copy_options::overwrite_existing);
                }
            }
            stage_native_dynamics(level_nmo, play_dir);
        } else {
            std::filesystem::copy_file(
                level_nmo, play_dir / "Level_01.NMO", std::filesystem::copy_options::overwrite_existing);
        }
        // Preserve authored route_points.json (3rd/4th/5th columns) when present; only synthesize from
        // opts.route_points if no route_points.json was staged from the project folder.
        if (!std::filesystem::is_regular_file(play_dir / "route_points.json") && !opts.route_points.empty()) {
            std::ostringstream points;
            points << "[";
            for (std::size_t i = 0; i < opts.route_points.size(); ++i) {
                const auto& p = opts.route_points[i];
                points << (i ? ",[" : "[") << p.x << "," << p.z << "]";
            }
            points << "]";
            btk::core::write_text_atomic(play_dir / "route_points.json", points.str());
        }
        auto play = run_headless_play(play_dir, opts.play_frames, opts.nmo, *opts.game, opts.sector);
        play_succeeded = true;
        play_finish_frame = play.finished_frame;
        missed_rewards_count = play.missed_rewards.size();

        std::optional<std::size_t> expected_cps;
        if (std::filesystem::is_regular_file(play_dir / "route_sectors.json")) {
            try {
                auto sdoc = btk::core::JsonDoc::parse_file(play_dir / "route_sectors.json");
                if (yyjson_is_arr(sdoc.root())) {
                    const std::size_t nsec = yyjson_arr_size(sdoc.root());
                    if (nsec >= static_cast<std::size_t>(opts.sector)) {
                        expected_cps = nsec - static_cast<std::size_t>(opts.sector);
                    }
                }
            } catch (...) {
            }
        }
        if (is_dir && std::filesystem::is_regular_file(level_nmo / "death_zones.json")) {
            try {
                auto dzdoc = btk::core::JsonDoc::parse_file(level_nmo / "death_zones.json");
                if (yyjson_val* boxes = yyjson_obj_get(dzdoc.root(), "boxes"); boxes && yyjson_is_arr(boxes)) {
                    for (const auto& tr : play.trace) {
                        std::size_t bi = 0, bm = 0;
                        yyjson_val* bv = nullptr;
                        yyjson_arr_foreach(boxes, bi, bm, bv) {
                            if (!yyjson_is_arr(bv) || yyjson_arr_size(bv) < 6) continue;
                            const double x0 = yyjson_get_num(yyjson_arr_get(bv, 0)) - 4.0;
                            const double x1 = yyjson_get_num(yyjson_arr_get(bv, 1)) + 4.0;
                            const double y0 = yyjson_get_num(yyjson_arr_get(bv, 2)) - 4.0;
                            const double y1 = yyjson_get_num(yyjson_arr_get(bv, 3)) + 4.0;
                            const double z0 = yyjson_get_num(yyjson_arr_get(bv, 4)) - 4.0;
                            const double z1 = yyjson_get_num(yyjson_arr_get(bv, 5)) + 4.0;
                            if (x0 <= tr.pos.x && tr.pos.x <= x1 &&
                                y0 <= tr.pos.y && tr.pos.y <= y1 &&
                                z0 <= tr.pos.z && tr.pos.z <= z1) {
                                death_zone_review = true;
                                break;
                            }
                        }
                        if (death_zone_review) break;
                    }
                }
            } catch (...) {
            }
        }
        const auto ball_err = btk::game::finish_balloon_ball_error(play.finish_ball);
        const bool ok = play.finished_frame.has_value() &&
                        play.falls.empty() &&
                        play.departure_falls.empty() &&
                        !ball_err.has_value() &&
                        (!expected_cps.has_value() || play.checkpoint_frames.size() == *expected_cps);
        rep.gates.push_back(VerifyGateResult{"play", ok ? "passed" : "failed", play.to_json(false)});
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
        play_succeeded = ok;
        if (sol.finished) play_finish_frame = sol.frame;
        rep.gates.push_back(VerifyGateResult{
            "autoplay_solve",
            ok ? "passed" : "failed",
            "finished=" + std::string(sol.finished ? "true" : "false") +
            ", frame=" + std::to_string(sol.frame) +
            ", replay_deaths=" + std::to_string(replay_st.deaths),
        });
    } else {
        rep.gates.push_back(VerifyGateResult{"play", "skipped", "live play not requested"});
    }

    // post_play: gameplay, mechanism_motion, landings
    if (play_succeeded && is_dir && !play_dir.empty() &&
        std::filesystem::is_regular_file(level_nmo / "gameplay_contracts.json")) {
        try {
            auto cdoc = btk::core::JsonDoc::parse_file(level_nmo / "gameplay_contracts.json");
            const auto gprep = inspect_gameplay_contracts(play_dir, cdoc.root(), opts.sector, play_finish_frame);
            rep.gates.push_back(VerifyGateResult{
                "gameplay",
                gprep.status,
                std::to_string(gprep.contracts.size()) + " contract(s)",
            });
        } catch (const std::exception& ex) {
            rep.gates.push_back(VerifyGateResult{"gameplay", "failed", ex.what()});
        }
    } else {
        rep.gates.push_back(VerifyGateResult{"gameplay", "skipped", "No new gameplay trace requested."});
    }

    if (play_succeeded && layout.has_value() && !play_dir.empty() &&
        std::filesystem::is_regular_file(play_dir / "physics.csv")) {
        bool elev_ok = true;
        for (const auto& el : layout->elevators) {
            const auto esum = summarize_elevator_trace(
                play_dir / "physics.csv", el.platform_name, el.rest_position, el.rise);
            if (esum.samples == 0) elev_ok = false;
        }
        rep.gates.push_back(VerifyGateResult{
            "mechanism_motion",
            elev_ok ? "passed" : "review",
            std::to_string(layout->elevators.size()) + " elevator(s) observed",
        });
    } else {
        rep.gates.push_back(VerifyGateResult{"mechanism_motion", "skipped", "No new gameplay trace requested."});
    }

    if (play_succeeded && layout.has_value() && !play_dir.empty() &&
        std::filesystem::is_regular_file(play_dir / "steer.csv") &&
        is_dir && std::filesystem::is_regular_file(level_nmo / "spatial_constraints.json")) {
        try {
            auto scdoc = btk::core::JsonDoc::parse_file(level_nmo / "spatial_constraints.json");
            const auto all_rows = read_trace_csv(play_dir / "steer.csv");
            const int first_f = btk::runtime::steer_from(opts.sector);
            std::vector<TraceRow> rows;
            for (const auto& r : all_rows) {
                if (r.frame >= first_f && (!play_finish_frame.has_value() || r.frame <= *play_finish_frame)) {
                    rows.push_back(r);
                }
            }
            std::size_t landing_count = 0;
            bool landings_ok = true;
            if (yyjson_val* passages = yyjson_obj_get(scdoc.root(), "passages"); passages && yyjson_is_arr(passages)) {
                std::size_t pi = 0, pm = 0;
                yyjson_val* pv = nullptr;
                yyjson_arr_foreach(passages, pi, pm, pv) {
                    if (btk::core::json_str(pv, "kind") != "landing") continue;
                    const int psec = static_cast<int>(btk::core::json_int(pv, "sector").value_or(1));
                    if (psec < opts.sector) continue;
                    yyjson_val* pts = yyjson_obj_get(pv, "points");
                    if (!pts || !yyjson_is_arr(pts) || yyjson_arr_size(pts) < 2) continue;
                    const auto dep = parse_vec3_json(yyjson_arr_get(pts, 0));
                    const auto land = parse_vec3_json(yyjson_arr_get(pts, yyjson_arr_size(pts) - 1));
                    const double rad = btk::core::json_num(pv, "landing_radius").value_or(2.0);
                    const std::string lid(btk::core::json_str(pv, "id").value_or("landing"));
                    ++landing_count;
                    if (observe_landing(lid, dep, land, rad, rows).status != "passed") {
                        landings_ok = false;
                    }
                }
            }
            rep.gates.push_back(VerifyGateResult{
                "landings",
                landings_ok ? "passed" : "failed",
                std::to_string(landing_count) + " landing(s) checked",
            });
        } catch (const std::exception& ex) {
            rep.gates.push_back(VerifyGateResult{"landings", "failed", ex.what()});
        }
    } else {
        rep.gates.push_back(VerifyGateResult{"landings", "skipped", "No new gameplay trace requested."});
    }

    for (const auto& g : rep.gates) {
        if (g.status == "failed") {
            rep.status = "failed";
        } else if (g.status == "review" || g.status == "unavailable") {
            rep.review_reasons.push_back(g.gate_id + " needs a look (" + g.status + ")");
        }
    }
    if (build_insp.has_value()) {
        if (!build_insp->warnings.empty()) {
            rep.review_reasons.push_back("the build warned");
        }
        if (!build_insp->native_assets) {
            rep.review_reasons.push_back("built without native game meshes");
        }
    }
    if (missed_rewards_count > 0) {
        rep.review_reasons.push_back("the play missed " + std::to_string(missed_rewards_count) + " rewards");
    }
    if (death_zone_review) {
        rep.review_reasons.push_back("a death zone needs a look");
    }
    if (rep.status != "failed" && !rep.review_reasons.empty()) {
        rep.status = "review";
    }
    return rep;
}

std::string VerificationReport::to_json(bool pretty) const {
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_strcpy(doc.get(), root, "status", status.c_str());
    yyjson_mut_obj_add_strcpy(doc.get(), root, "source", source.c_str());
    yyjson_mut_val* ra = yyjson_mut_arr(doc.get());
    for (const auto& r : review_reasons) yyjson_mut_arr_add_strcpy(doc.get(), ra, r.c_str());
    yyjson_mut_obj_add_val(doc.get(), root, "review_reasons", ra);
    yyjson_mut_val* ga = yyjson_mut_arr(doc.get());
    for (const auto& g : gates) {
        yyjson_mut_val* go = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_strcpy(doc.get(), go, "gate_id", g.gate_id.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), go, "status", g.status.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), go, "summary", g.summary.c_str());
        if (g.gate_id == "camera_occlusion" || g.gate_id == "shadow_geometry")
            yyjson_mut_obj_add_str(doc.get(), go, "evidence", "static_estimate");
        yyjson_mut_arr_append(ga, go);
    }
    yyjson_mut_obj_add_val(doc.get(), root, "gates", ga);
    return doc.dump(pretty ? YYJSON_WRITE_PRETTY : 0);
}

std::string VerificationReport::to_text_summary() const {
    std::ostringstream os;
    os << "Verification [" << status << "] " << source << "\n";
    for (const auto& g : gates) {
        os << "  [" << g.status << "] " << g.gate_id << ": " << g.summary << "\n";
    }
    for (const auto& r : review_reasons) {
        os << "  review: " << r << "\n";
    }
    return os.str();
}

} // namespace btk::verify
