#include "btk/verify/playtest.hpp"

#include "btk/core/json_util.hpp"
#include "btk/core/shadow.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>

namespace btk::verify {
namespace {

constexpr double kPi = 3.14159265358979323846;

bool has_any_group(const extract::SceneObject& obj, std::initializer_list<const char*> groups) {
    for (const char* g : groups) {
        if (obj.has_group(g)) return true;
    }
    return false;
}

bool point_in_tri_xz(double px, double pz, const core::ShadowTri3& tri, double& out_y) {
    const double x0 = tri[0].x, z0 = tri[0].z;
    const double x1 = tri[1].x, z1 = tri[1].z;
    const double x2 = tri[2].x, z2 = tri[2].z;
    const double denom = (z1 - z2) * (x0 - x2) + (x2 - x1) * (z0 - z2);
    if (std::abs(denom) < 1e-10) return false;
    const double u = ((z1 - z2) * (px - x2) + (x2 - x1) * (pz - z2)) / denom;
    const double v = ((z2 - z0) * (px - x2) + (x0 - x2) * (pz - z2)) / denom;
    const double w = 1.0 - u - v;
    if (u < -1e-6 || v < -1e-6 || w < -1e-6) return false;
    out_y = u * tri[0].y + v * tri[1].y + w * tri[2].y;
    return true;
}

struct FloorQuery {
    core::UpwardTriIndex floors;
    core::UpwardTriIndex rails;

    static FloorQuery build(const std::vector<extract::SceneObject>& scene) {
        FloorQuery q;
        std::vector<core::ShadowTri3> ftris, rtris;
        for (const auto& obj : scene) {
            if (obj.packed.empty()) continue;
            const bool is_floor = has_any_group(obj, {"Phys_Floors"});
            const bool is_rail = has_any_group(obj, {"Phys_FloorRails"});
            if (!is_floor && !is_rail) continue;
            auto& dst = is_floor ? ftris : rtris;
            const auto& pos = obj.packed.positions;
            for (std::size_t i = 0; i + 8 < pos.size(); i += 9) {
                dst.push_back({
                    core::Vec3d{pos[i + 0], pos[i + 1], pos[i + 2]},
                    core::Vec3d{pos[i + 3], pos[i + 4], pos[i + 5]},
                    core::Vec3d{pos[i + 6], pos[i + 7], pos[i + 8]},
                });
            }
        }
        q.floors = core::index_upward_triangles(ftris);
        q.rails = core::index_upward_triangles(rtris);
        return q;
    }

    // Highest upward triangle surface directly beneath (x, z) with y <= max_y.
    std::optional<double> surface_below(const core::UpwardTriIndex& idx, double x, double z,
                                        double max_y, double min_y) const {
        if (idx.up_tris.empty()) return std::nullopt;
        std::optional<double> best;
        auto check = [&](std::size_t id) {
            const auto& e = idx.up_tris[id];
            if (x < e.bbox[0] - 1e-4 || x > e.bbox[1] + 1e-4 ||
                z < e.bbox[4] - 1e-4 || z > e.bbox[5] + 1e-4 ||
                e.bbox[2] > max_y + 0.1 || e.bbox[3] < min_y - 0.1) {
                return;
            }
            double ty = 0.0;
            if (!point_in_tri_xz(x, z, e.tri, ty)) return;
            if (ty <= max_y && ty >= min_y && (!best || ty > *best)) {
                best = ty;
            }
        };
        const int cx = static_cast<int>(std::floor(x / core::kShadowDefaultCellSize));
        const int cz = static_cast<int>(std::floor(z / core::kShadowDefaultCellSize));
        if (auto it = idx.tri_grid.find({cx, cz}); it != idx.tri_grid.end()) {
            for (auto id : it->second) check(id);
        }
        for (auto id : idx.oversized) check(id);
        return best;
    }

    // Returns (grounded, on_rail, edge_clearance).
    std::tuple<bool, bool, double> inspect_support(core::Vec3d ball, double radius) const {
        const double max_y = ball.y - radius + 0.65;
        const double min_y = ball.y - radius - 0.65;
        auto fy = surface_below(floors, ball.x, ball.z, max_y, min_y);
        if (!fy) {
            // Check rail support within lateral reach of 0.9u around ball center.
            if (auto ry = surface_below(rails, ball.x, ball.z, max_y + 0.2, min_y - 0.5)) {
                (void)ry;
                return {true, true, 0.3};
            }
            // Check slightly offset floor rim (rolling on a narrow edge or sloped lip).
            static constexpr std::array<std::pair<double, double>, 4> kRim = {
                {{0.75, 0.0}, {-0.75, 0.0}, {0.0, 0.75}, {0.0, -0.75}}};
            for (auto [ox, oz] : kRim) {
                if (surface_below(floors, ball.x + ox, ball.z + oz, max_y + 0.15, min_y - 0.35)) {
                    return {true, false, 0.25};
                }
                if (surface_below(rails, ball.x + ox, ball.z + oz, max_y + 0.2, min_y - 0.5)) {
                    return {true, true, 0.3};
                }
            }
            return {false, false, 4.0};
        }

        // Probe 8 radial directions to estimate lateral clearance to nearest drop-off edge.
        static constexpr std::array<double, 5> kRadii = {0.4, 0.8, 1.3, 2.0, 3.0};
        double min_clear = 3.5;
        const double probe_top = *fy + 1.1;
        const double probe_bot = *fy - 1.1;
        for (int k = 0; k < 8; ++k) {
            const double ang = k * (kPi * 0.25);
            const double dx = std::cos(ang);
            const double dz = std::sin(ang);
            double dir_clear = 3.5;
            for (double r : kRadii) {
                const double px = ball.x + dx * r;
                const double pz = ball.z + dz * r;
                if (!surface_below(floors, px, pz, probe_top, probe_bot)) {
                    dir_clear = r - 0.2;
                    break;
                }
            }
            min_clear = std::min(min_clear, std::max(0.0, dir_clear));
        }
        return {true, false, min_clear};
    }
};

std::string normalize_ball_name(std::string_view name) {
    if (name.starts_with("Ball_")) name.remove_prefix(5);
    return std::string(name);
}

} // namespace

std::string PlaytestProfileReport::to_json(bool pretty) const {
    core::JsonMutDoc doc;
    auto* d = doc.get();
    auto* root = yyjson_mut_obj(d);
    yyjson_mut_doc_set_root(d, root);

    yyjson_mut_obj_add_strcpy(d, root, "status", status.c_str());
    yyjson_mut_obj_add_real(d, root, "observed_seconds", observed_seconds);
    yyjson_mut_obj_add_real(d, root, "total_distance", total_distance);
    yyjson_mut_obj_add_real(d, root, "mean_speed", mean_speed);
    yyjson_mut_obj_add_real(d, root, "p95_speed", p95_speed);
    yyjson_mut_obj_add_real(d, root, "max_speed", max_speed);
    yyjson_mut_obj_add_int(d, root, "grounded_frames", grounded_frames);
    yyjson_mut_obj_add_int(d, root, "airborne_frames", airborne_frames);
    yyjson_mut_obj_add_real(d, root, "airborne_fraction", airborne_fraction);
    yyjson_mut_obj_add_int(d, root, "jump_count", jump_count);
    yyjson_mut_obj_add_real(d, root, "narrow_fraction", narrow_fraction);
    yyjson_mut_obj_add_real(d, root, "edge_risk_fraction", edge_risk_fraction);
    yyjson_mut_obj_add_real(d, root, "min_edge_clearance", min_edge_clearance);
    yyjson_mut_obj_add_real(d, root, "steep_fraction", steep_fraction);
    yyjson_mut_obj_add_int(d, root, "turns", turns);
    yyjson_mut_obj_add_real(d, root, "turns_per_min", turns_per_min);
    yyjson_mut_obj_add_int(d, root, "input_changes", input_changes);
    yyjson_mut_obj_add_real(d, root, "input_changes_per_min", input_changes_per_min);
    yyjson_mut_obj_add_real(d, root, "mean_intensity", mean_intensity);
    yyjson_mut_obj_add_real(d, root, "peak_intensity", peak_intensity);
    yyjson_mut_obj_add_real(d, root, "difficulty_stddev", difficulty_stddev);

    auto* barr = yyjson_mut_obj_add_arr(d, root, "balls_used");
    for (const auto& b : balls_used) yyjson_mut_arr_add_strcpy(d, barr, b.c_str());

    auto* warr = yyjson_mut_obj_add_arr(d, root, "windows");
    for (const auto& w : windows) {
        auto* o = yyjson_mut_arr_add_obj(d, warr);
        yyjson_mut_obj_add_int(d, o, "index", w.index);
        yyjson_mut_obj_add_int(d, o, "start_frame", w.start_frame);
        yyjson_mut_obj_add_int(d, o, "end_frame", w.end_frame);
        yyjson_mut_obj_add_real(d, o, "seconds", w.seconds);
        yyjson_mut_obj_add_real(d, o, "distance", w.distance);
        yyjson_mut_obj_add_real(d, o, "mean_speed", w.mean_speed);
        yyjson_mut_obj_add_real(d, o, "max_speed", w.max_speed);
        yyjson_mut_obj_add_int(d, o, "turns", w.turns);
        yyjson_mut_obj_add_int(d, o, "input_changes", w.input_changes);
        yyjson_mut_obj_add_int(d, o, "airborne_frames", w.airborne_frames);
        yyjson_mut_obj_add_int(d, o, "steep_frames", w.steep_frames);
        yyjson_mut_obj_add_int(d, o, "narrow_frames", w.narrow_frames);
        yyjson_mut_obj_add_int(d, o, "edge_risk_frames", w.edge_risk_frames);
        yyjson_mut_obj_add_real(d, o, "intensity", w.intensity);
        auto* wb = yyjson_mut_obj_add_arr(d, o, "balls");
        for (const auto& b : w.balls) yyjson_mut_arr_add_strcpy(d, wb, b.c_str());
    }

    auto* farr = yyjson_mut_obj_add_arr(d, root, "flat_stretches");
    for (const auto& fs : flat_stretches) {
        auto* o = yyjson_mut_arr_add_obj(d, farr);
        yyjson_mut_obj_add_int(d, o, "start_frame", fs.start_frame);
        yyjson_mut_obj_add_int(d, o, "end_frame", fs.end_frame);
        yyjson_mut_obj_add_real(d, o, "seconds", fs.seconds);
        yyjson_mut_obj_add_real(d, o, "mean_intensity", fs.mean_intensity);
    }

    auto* sarr = yyjson_mut_obj_add_arr(d, root, "difficulty_spikes");
    for (const auto& sp : difficulty_spikes) {
        auto* o = yyjson_mut_arr_add_obj(d, sarr);
        yyjson_mut_obj_add_int(d, o, "from_window", sp.from_window);
        yyjson_mut_obj_add_int(d, o, "to_window", sp.to_window);
        yyjson_mut_obj_add_int(d, o, "frame", sp.frame);
        yyjson_mut_obj_add_real(d, o, "delta_intensity", sp.delta_intensity);
    }

    auto* rep = yyjson_mut_obj_add_obj(d, root, "repetition");
    yyjson_mut_obj_add_real(d, rep, "longest_straight_s", repetition.longest_straight_s);
    yyjson_mut_obj_add_real(d, rep, "no_input_s", repetition.no_input_s);
    yyjson_mut_obj_add_int(d, rep, "input_repeat_count", repetition.input_repeat_count);
    auto* ir = yyjson_mut_obj_add_arr(d, rep, "input_repeats");
    for (const auto& s : repetition.input_repeats) yyjson_mut_arr_add_strcpy(d, ir, s.c_str());
    yyjson_mut_obj_add_real(d, rep, "motif_repetition_ratio", repetition.motif_repetition_ratio);
    yyjson_mut_obj_add_int(d, rep, "max_motif_run", repetition.max_motif_run);
    auto* rm = yyjson_mut_obj_add_arr(d, rep, "repeated_motifs");
    for (const auto& m : repetition.repeated_motifs) {
        auto* o = yyjson_mut_arr_add_obj(d, rm);
        yyjson_mut_obj_add_int(d, o, "start_frame", m.start_frame);
        yyjson_mut_obj_add_int(d, o, "end_frame", m.end_frame);
        yyjson_mut_obj_add_strcpy(d, o, "pattern", m.pattern.c_str());
        yyjson_mut_obj_add_int(d, o, "repetitions", m.repetitions);
    }
    yyjson_mut_obj_add_int(d, rep, "same_layer_revisit_cells", repetition.same_layer_revisit_cells);
    yyjson_mut_obj_add_int(d, rep, "vertical_revisit_cells", repetition.vertical_revisit_cells);

    auto* find = yyjson_mut_obj_add_arr(d, root, "findings");
    for (const auto& f : findings) yyjson_mut_arr_add_strcpy(d, find, f.c_str());
    return doc.dump(pretty ? YYJSON_WRITE_PRETTY : 0);
}

PlaytestProfileReport analyze_playtest_profile(
    const std::vector<extract::SceneObject>& scene,
    const std::vector<TraceRow>& rows,
    const PlaytestOptions& opts) {
    if (rows.size() < 2) throw std::invalid_argument("playtest profile requires at least 2 trace samples");
    if (!(opts.frame_ms > 0.0) || !(opts.window_seconds > 0.0) || !(opts.motif_step > 0.0)) {
        throw std::invalid_argument("invalid playtest options");
    }

    const double dt = opts.frame_ms / 1000.0;
    const int win_frames = std::max(1, static_cast<int>(std::round(opts.window_seconds / dt)));
    const auto floor_q = FloorQuery::build(scene);

    PlaytestProfileReport out;
    out.min_edge_clearance = 3.5;

    std::vector<double> speeds;
    speeds.reserve(rows.size());
    std::set<std::string> all_balls;

    struct WinAccum {
        int start_frame = 0;
        int end_frame = 0;
        int frames = 0;
        double distance = 0.0;
        double speed_sum = 0.0;
        double max_speed = 0.0;
        int turns = 0;
        int input_changes = 0;
        int airborne = 0;
        int steep = 0;
        int narrow = 0;
        int edge_risk = 0;
        std::set<std::string> balls;
    };
    std::map<int, WinAccum> bins;

    // Resampled trajectory tokens for structural motif repetition.
    struct MotifSample {
        int frame = 0;
        core::Vec3d pos{};
        bool airborne = false;
    };
    std::vector<MotifSample> resampled;
    double accum_arc = 0.0;

    // 2D cell visit tracking (flat backtracking vs vertical layered revisits).
    struct CellVisit {
        double mean_y = 0.0;
        int last_frame = 0;
    };
    std::map<std::pair<int, int>, std::vector<CellVisit>> cell_visits;
    std::pair<int, int> active_cell{std::numeric_limits<int>::min(), std::numeric_limits<int>::min()};

    // Turn detection state (matching tempo.cpp 1u chord, 15 deg threshold).
    std::size_t anchor = 0;
    core::Vec3d heading{};
    int air_streak = 0;
    int narrow_total = 0;
    int edge_risk_total = 0;
    int steep_total = 0;
    int sampled_transitions = 0;

    const int first_frame = rows.front().frame;

    for (std::size_t i = 0; i < rows.size(); ++i) {
        const auto& r = rows[i];
        const std::string bname = normalize_ball_name(r.object_name);
        if (!bname.empty()) all_balls.insert(bname);

        const int widx = std::max(0, (r.frame - first_frame) / win_frames);
        auto& wa = bins[widx];
        if (wa.frames == 0) wa.start_frame = r.frame;
        wa.end_frame = r.frame;
        if (!bname.empty()) wa.balls.insert(bname);

        const auto [grounded, on_rail, clearance] = floor_q.inspect_support(r.pos, opts.ball_radius);
        if (grounded) {
            ++out.grounded_frames;
            out.min_edge_clearance = std::min(out.min_edge_clearance, clearance);
            if (clearance < opts.narrow_clearance) {
                ++narrow_total;
                ++wa.narrow;
            }
            if (clearance < opts.edge_risk_clearance) {
                ++edge_risk_total;
                ++wa.edge_risk;
            }
            if (air_streak >= 3) ++out.jump_count;
            air_streak = 0;
        } else {
            ++out.airborne_frames;
            ++wa.airborne;
            ++air_streak;
        }

        // Spatial cell tracking.
        const int cx = static_cast<int>(std::floor(r.pos.x / opts.cell_size));
        const int cz = static_cast<int>(std::floor(r.pos.z / opts.cell_size));
        const std::pair<int, int> cell{cx, cz};
        if (cell != active_cell) {
            auto& visits = cell_visits[cell];
            if (visits.empty() || r.frame - visits.back().last_frame > 10) {
                visits.push_back({r.pos.y, r.frame});
            } else {
                visits.back().last_frame = r.frame;
            }
            active_cell = cell;
        } else if (!cell_visits[cell].empty()) {
            cell_visits[cell].back().last_frame = r.frame;
        }

        if (i == 0) {
            resampled.push_back({r.frame, r.pos, !grounded});
            continue;
        }

        const auto& prev = rows[i - 1];
        const double step = v_dist(r.pos, prev.pos);
        if (r.frame != prev.frame + 1 || step > 10.0 || r.object_name != prev.object_name) {
            heading = {};
            anchor = i;
            accum_arc = 0.0;
            continue;
        }

        ++sampled_transitions;
        ++wa.frames;
        out.total_distance += step;
        wa.distance += step;

        const double spd = step / dt;
        speeds.push_back(spd);
        wa.speed_sum += spd;
        wa.max_speed = std::max(wa.max_speed, spd);
        out.max_speed = std::max(out.max_speed, spd);

        const double hstep = std::hypot(r.pos.x - prev.pos.x, r.pos.z - prev.pos.z);
        if (grounded && hstep > 1e-4 && std::abs(r.pos.y - prev.pos.y) / hstep >= opts.steep_slope) {
            ++steep_total;
            ++wa.steep;
        }

        if (r.has_input && prev.has_input && (r.keys != prev.keys || r.keymask != prev.keymask)) {
            ++out.input_changes;
            ++wa.input_changes;
        }

        accum_arc += step;
        if (accum_arc >= opts.motif_step) {
            resampled.push_back({r.frame, r.pos, !grounded});
            accum_arc = 0.0;
        }

        if (step >= 0.5 * dt) {
            const auto chord = v_sub(r.pos, rows[anchor].pos);
            if (v_len(chord) >= 1.0) {
                const auto dir = v_unit(chord);
                if (v_len(heading) == 0.0) {
                    heading = dir;
                } else if (v_dot(heading, dir) < 0.965925826) {
                    ++out.turns;
                    ++wa.turns;
                    heading = dir;
                }
                anchor = i;
            }
        } else {
            heading = {};
            anchor = i;
        }
    }
    if (air_streak >= 3) ++out.jump_count;

    out.balls_used.assign(all_balls.begin(), all_balls.end());
    out.observed_seconds = sampled_transitions * dt;
    if (!speeds.empty()) {
        double sum = 0.0;
        for (double s : speeds) sum += s;
        out.mean_speed = sum / static_cast<double>(speeds.size());
        std::sort(speeds.begin(), speeds.end());
        const std::size_t p95_idx = std::min(
            speeds.size() - 1,
            static_cast<std::size_t>(std::ceil(0.95 * static_cast<double>(speeds.size()))) - 1);
        out.p95_speed = speeds[p95_idx];
    }
    const int total_frames = out.grounded_frames + out.airborne_frames;
    if (total_frames > 0) {
        out.airborne_fraction = static_cast<double>(out.airborne_frames) / static_cast<double>(total_frames);
    }
    if (out.grounded_frames > 0) {
        out.narrow_fraction = static_cast<double>(narrow_total) / static_cast<double>(out.grounded_frames);
        out.edge_risk_fraction = static_cast<double>(edge_risk_total) / static_cast<double>(out.grounded_frames);
        out.steep_fraction = static_cast<double>(steep_total) / static_cast<double>(out.grounded_frames);
    } else {
        out.min_edge_clearance = 0.0;
    }
    if (out.observed_seconds > 0.0) {
        out.turns_per_min = 60.0 * static_cast<double>(out.turns) / out.observed_seconds;
        out.input_changes_per_min = 60.0 * static_cast<double>(out.input_changes) / out.observed_seconds;
    }

    // Build window difficulty curve.
    std::vector<double> intensities;
    for (const auto& [widx, wa] : bins) {
        PlaytestWindow pw;
        pw.index = widx;
        pw.start_frame = wa.start_frame;
        pw.end_frame = wa.end_frame;
        pw.seconds = wa.frames * dt;
        pw.distance = wa.distance;
        pw.mean_speed = wa.frames > 0 ? (wa.speed_sum / static_cast<double>(wa.frames)) : 0.0;
        pw.max_speed = wa.max_speed;
        pw.turns = wa.turns;
        pw.input_changes = wa.input_changes;
        pw.airborne_frames = wa.airborne;
        pw.steep_frames = wa.steep;
        pw.narrow_frames = wa.narrow;
        pw.edge_risk_frames = wa.edge_risk;
        pw.balls.assign(wa.balls.begin(), wa.balls.end());

        const double denom_f = std::max(1.0, static_cast<double>(wa.frames));
        const double speed_n = std::clamp(pw.mean_speed / 25.0, 0.0, 1.0);
        const double turn_rate = pw.seconds > 0.0 ? (60.0 * static_cast<double>(pw.turns) / pw.seconds) : 0.0;
        const double turn_n = std::clamp(turn_rate / 24.0, 0.0, 1.0);
        const double narrow_n = std::clamp(
            0.5 * (static_cast<double>(pw.narrow_frames) / denom_f) +
            0.5 * (static_cast<double>(pw.edge_risk_frames) / denom_f),
            0.0, 1.0);
        const double air_n = std::clamp(4.0 * (static_cast<double>(pw.airborne_frames) / denom_f), 0.0, 1.0);
        const double steep_n = std::clamp(static_cast<double>(pw.steep_frames) / denom_f, 0.0, 1.0);
        pw.intensity = std::clamp(
            0.25 * speed_n + 0.25 * turn_n + 0.25 * narrow_n + 0.15 * air_n + 0.10 * steep_n,
            0.0, 1.0);

        out.peak_intensity = std::max(out.peak_intensity, pw.intensity);
        intensities.push_back(pw.intensity);
        out.windows.push_back(std::move(pw));
    }

    if (!intensities.empty()) {
        double sum = 0.0;
        for (double v : intensities) sum += v;
        out.mean_intensity = sum / static_cast<double>(intensities.size());
        double var = 0.0;
        for (double v : intensities) var += (v - out.mean_intensity) * (v - out.mean_intensity);
        out.difficulty_stddev = std::sqrt(var / static_cast<double>(intensities.size()));
    }

    // Detect flat stretches and sharp difficulty spikes across windows.
    for (std::size_t i = 0; i < out.windows.size();) {
        if (out.windows[i].intensity > opts.flat_intensity_max) {
            ++i;
            continue;
        }
        std::size_t j = i;
        double secs = 0.0;
        double int_sum = 0.0;
        while (j < out.windows.size() && out.windows[j].intensity <= opts.flat_intensity_max) {
            secs += out.windows[j].seconds;
            int_sum += out.windows[j].intensity * out.windows[j].seconds;
            ++j;
        }
        if (secs >= opts.flat_min_seconds) {
            out.flat_stretches.push_back(FlatStretch{
                out.windows[i].start_frame,
                out.windows[j - 1].end_frame,
                secs,
                secs > 0.0 ? (int_sum / secs) : 0.0,
            });
        }
        i = j;
    }

    for (std::size_t i = 1; i < out.windows.size(); ++i) {
        if (out.windows[i].seconds < 0.35 * opts.window_seconds) continue;
        const double delta = out.windows[i].intensity - out.windows[i - 1].intensity;
        if (delta >= opts.spike_delta) {
            out.difficulty_spikes.push_back(DifficultySpike{
                out.windows[i - 1].index,
                out.windows[i].index,
                out.windows[i].start_frame,
                delta,
            });
        }
    }

    // Input/tempo repetition via analyze_tempo.
    try {
        PacingOptions popts;
        popts.frame_ms = opts.frame_ms;
        const auto tjson = analyze_tempo(rows, popts);
        auto tdoc = core::JsonDoc::parse(tjson);
        out.repetition.longest_straight_s = core::json_num(tdoc.root(), "longest_straight_s").value_or(0.0);
        out.repetition.no_input_s = core::json_num(tdoc.root(), "no_input_s").value_or(0.0);
        if (auto* marks = yyjson_obj_get(tdoc.root(), "markers"); marks && yyjson_is_arr(marks)) {
            std::size_t mi = 0, mn = 0;
            yyjson_val* mv = nullptr;
            yyjson_arr_foreach(marks, mi, mn, mv) {
                if (core::json_str(mv, "kind") == "repeat") {
                    ++out.repetition.input_repeat_count;
                    if (auto lbl = core::json_str(mv, "label")) {
                        out.repetition.input_repeats.emplace_back(*lbl);
                    }
                }
            }
        }
    } catch (...) {
    }

    // Structural maneuver motif repetition over uniform-arc resampled points.
    struct Token {
        int frame = 0;
        std::string code;
    };
    std::vector<Token> tokens;
    if (resampled.size() >= 3) {
        for (std::size_t i = 1; i + 1 < resampled.size(); ++i) {
            const auto v0 = v_sub(resampled[i].pos, resampled[i - 1].pos);
            const auto v1 = v_sub(resampled[i + 1].pos, resampled[i].pos);
            const double h0 = std::hypot(v0.x, v0.z);
            const double h1 = std::hypot(v1.x, v1.z);
            if (h0 < 1e-4 || h1 < 1e-4) continue;
            const double dot = (v0.x * v1.x + v0.z * v1.z) / (h0 * h1);
            const double cross_y = (v0.x * v1.z - v0.z * v1.x) / (h0 * h1);
            const double ang_deg = std::atan2(cross_y, std::clamp(dot, -1.0, 1.0)) * 180.0 / kPi;
            char turn_c = 'S';
            if (ang_deg > 18.0) turn_c = 'R';
            else if (ang_deg < -18.0) turn_c = 'L';

            const double slope = v1.y / h1;
            char grade_c = 'F';
            if (slope > 0.12) grade_c = 'U';
            else if (slope < -0.12) grade_c = 'D';

            std::string code;
            code.push_back(turn_c);
            code.push_back(grade_c);
            code.push_back(resampled[i].airborne ? 'A' : 'G');
            tokens.push_back({resampled[i].frame, std::move(code)});
        }
    }

    std::size_t repeated_tokens = 0;
    for (std::size_t i = 0; i + 3 <= tokens.size();) {
        std::size_t best_len = 0;
        std::size_t best_k = 0;
        for (std::size_t k = 1; k <= 8 && i + 3 * k <= tokens.size(); ++k) {
            // Skip trivial all-straight-flat tokens of period 1 unless long (>= 6 steps = 24u).
            std::size_t j = i + k;
            while (j < tokens.size() && tokens[j].code == tokens[i + (j - i) % k].code) ++j;
            const std::size_t reps = (j - i) / k;
            const std::size_t min_reps = (k == 1 && tokens[i].code == "SFG") ? 6 : 3;
            if (reps >= min_reps && reps * k > best_len) {
                best_len = reps * k;
                best_k = k;
            }
        }
        if (best_len == 0) {
            ++i;
            continue;
        }
        std::string pat;
        for (std::size_t p = 0; p < best_k; ++p) {
            if (p > 0) pat += '-';
            pat += tokens[i + p].code;
        }
        const int reps = static_cast<int>(best_len / best_k);
        out.repetition.max_motif_run = std::max(out.repetition.max_motif_run, reps);
        out.repetition.repeated_motifs.push_back(RepeatedMotif{
            tokens[i].frame,
            tokens[i + best_len - 1].frame,
            std::move(pat),
            reps,
        });
        repeated_tokens += best_len;
        i += best_len;
    }
    if (!tokens.empty()) {
        out.repetition.motif_repetition_ratio =
            static_cast<double>(repeated_tokens) / static_cast<double>(tokens.size());
    }

    // Spatial cell revisit classification: same-layer backtracking vs vertical layered revisit.
    for (const auto& [_, visits] : cell_visits) {
        if (visits.size() < 2) continue;
        bool has_same = false;
        bool has_vert = false;
        for (std::size_t a = 0; a < visits.size(); ++a) {
            for (std::size_t b = a + 1; b < visits.size(); ++b) {
                if (std::abs(visits[a].mean_y - visits[b].mean_y) >= opts.layer_separation) {
                    has_vert = true;
                } else {
                    has_same = true;
                }
            }
        }
        if (has_same) ++out.repetition.same_layer_revisit_cells;
        if (has_vert) ++out.repetition.vertical_revisit_cells;
    }

    // Advisory findings for pacing & repetition review.
    if (!out.flat_stretches.empty()) {
        out.status = "review";
        out.findings.push_back(
            std::to_string(out.flat_stretches.size()) + " prolonged low-intensity stretch(es)");
    }
    if (!out.difficulty_spikes.empty()) {
        out.status = "review";
        out.findings.push_back(
            std::to_string(out.difficulty_spikes.size()) + " sharp difficulty spike(s) between windows");
    }
    if (out.total_distance > 120.0 && out.repetition.motif_repetition_ratio > 0.65) {
        out.status = "review";
        out.findings.push_back("high structural maneuver repetition ratio");
    }
    return out;
}

} // namespace btk::verify
