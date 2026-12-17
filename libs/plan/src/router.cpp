#include "btk/plan/router.hpp"

#include "btk/core/geometry.hpp"
#include "btk/core/json_util.hpp"
#include "btk/core/path.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <queue>
#include <sstream>
#include <tuple>

namespace btk::plan {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kWall = 5.0;
constexpr double kRise = 0.7;
constexpr double kHeadroom = 4.5;
constexpr double kBallRadius = 2.0;

constexpr double kDirs[4][2] = {
    {1.0, 0.0},   // 0: +X
    {0.0, -1.0},  // 1: -Z
    {-1.0, 0.0},  // 2: -X
    {0.0, 1.0},   // 3: +Z
};

constexpr std::array<btk::core::Vec3d, 4> kCameraOffsets = {{
    {22.0, 35.0, 0.0},
    {0.0, 35.0, 22.0},
    {-22.0, 35.0, 0.0},
    {0.0, 35.0, -22.0},
}};

bool boxes_overlap(const btk::route::Box6& a, const btk::route::Box6& b) noexcept {
    return a[0] < b[1] && a[1] > b[0] &&
           a[2] < b[3] && a[3] > b[2] &&
           a[4] < b[5] && a[5] > b[4];
}

btk::route::Box6 segment_box(btk::core::Vec3d a, btk::core::Vec3d b, double width, double margin) noexcept {
    const double hw = width * 0.5 + margin;
    return {
        std::min(a.x, b.x) - hw, std::max(a.x, b.x) + hw,
        std::min(a.y, b.y) - kWall, std::max(a.y, b.y) + kRise + kHeadroom,
        std::min(a.z, b.z) - hw, std::max(a.z, b.z) + hw,
    };
}

bool collides_any(
    const btk::route::Box6& box,
    const std::vector<SpaceVolume>& space,
    const std::set<std::string>& ignore_owners,
    std::map<std::string, int>* blocking_counts = nullptr) noexcept {
    bool hit = false;
    for (const auto& v : space) {
        if (ignore_owners.contains(v.owner)) continue;
        if (boxes_overlap(box, v.box)) {
            hit = true;
            if (blocking_counts) {
                ++(*blocking_counts)[v.owner];
            } else {
                return true;
            }
        }
    }
    return hit;
}

bool ray_hits_box(btk::core::Vec3d orig, btk::core::Vec3d dir, const btk::route::Box6& box, double t_min, double t_max) noexcept {
    const double o[3] = {orig.x, orig.y, orig.z};
    const double d[3] = {dir.x, dir.y, dir.z};
    const double bmin[3] = {box[0], box[2], box[4]};
    const double bmax[3] = {box[1], box[3], box[5]};
    double t0 = t_min, t1 = t_max;
    for (int k = 0; k < 3; ++k) {
        if (std::abs(d[k]) < 1e-12) {
            if (o[k] < bmin[k] || o[k] > bmax[k]) return false;
        } else {
            double inv = 1.0 / d[k];
            double tn = (bmin[k] - o[k]) * inv;
            double tf = (bmax[k] - o[k]) * inv;
            if (tn > tf) std::swap(tn, tf);
            t0 = std::max(t0, tn);
            t1 = std::min(t1, tf);
            if (t1 < t0) return false;
        }
    }
    return t1 >= t0;
}

struct SurfaceLimit {
    double max_climb = 0.32;
    double max_descend = 0.40;
    double min_radius = 8.0;
};

SurfaceLimit surface_limits(std::string_view ball, std::string_view surface) noexcept {
    const bool stone = (ball == "Stone" || ball == "stone");
    if (surface == "rail" || surface == "rail_path") {
        return stone ? SurfaceLimit{0.22, 0.30, 10.0} : SurfaceLimit{0.25, 0.35, 8.0};
    }
    if (surface == "wide_road") {
        return stone ? SurfaceLimit{0.30, 0.40, 12.0} : SurfaceLimit{0.35, 0.45, 10.0};
    }
    if (surface == "narrow_v_road") {
        return stone ? SurfaceLimit{0.30, 0.40, 10.0} : SurfaceLimit{0.35, 0.45, 8.0};
    }
    return stone ? SurfaceLimit{0.28, 0.35, 10.0} : SurfaceLimit{0.32, 0.40, 8.0};
}

std::pair<int, bool> eval_sightlines(
    const std::vector<btk::core::Vec3d>& pts,
    double width,
    const std::vector<btk::core::Vec3d>& targets,
    const std::vector<uint8_t>& base_masks) {
    if (targets.empty() || pts.size() < 2) return {0, false};
    std::vector<btk::route::Box6> deck_boxes;
    deck_boxes.reserve(pts.size() - 1);
    const double hw = 0.5 * width + kBallRadius;
    double min_y = 1e30, max_y = -1e30;
    for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
        const auto& a = pts[i];
        const auto& b = pts[i + 1];
        const double y0 = std::min(a.y, b.y) - kWall;
        const double y1 = std::max(a.y, b.y) + 0.5;
        min_y = std::min(min_y, y0);
        max_y = std::max(max_y, y1);
        deck_boxes.push_back({
            std::min(a.x, b.x) - hw, std::max(a.x, b.x) + hw,
            y0, y1,
            std::min(a.z, b.z) - hw, std::max(a.z, b.z) + hw,
        });
    }

    int hits = 0;
    bool creates_blind = false;
    for (std::size_t ti = 0; ti < targets.size(); ++ti) {
        const auto& t = targets[ti];
        if (max_y <= t.y + 2.0 || min_y >= t.y + 37.0) continue;
        const btk::core::Vec3d orig{t.x, t.y + 2.0, t.z};
        uint8_t add_mask = 0;
        for (int dir_i = 0; dir_i < 4; ++dir_i) {
            for (const auto& db : deck_boxes) {
                if (ray_hits_box(orig, kCameraOffsets[dir_i], db, 0.05, 0.95)) {
                    add_mask |= static_cast<uint8_t>(1u << dir_i);
                    break;
                }
            }
        }
        const uint8_t newly = static_cast<uint8_t>(add_mask & ~base_masks[ti]);
        for (int b = 0; b < 4; ++b) {
            if (newly & (1u << b)) ++hits;
        }
        if (add_mask != 0 && (base_masks[ti] | add_mask) == 0x0Fu) {
            creates_blind = true;
        }
    }
    return {hits, creates_blind};
}

double round6(double v) noexcept { return std::round(v * 1e6) / 1e6; }

struct LocalSeg {
    std::string kind; // "line", "arc", "bezier"
    std::array<double, 3> p1{};
    std::array<double, 3> p2{};
    std::array<double, 3> end{};
    double radius = 0.0;
    double angle = 0.0;
    double rise = 0.0;
};

std::string serialize_segments(const std::vector<LocalSeg>& segs) {
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* arr = yyjson_mut_arr(doc.get());
    yyjson_mut_doc_set_root(doc.get(), arr);
    for (const auto& s : segs) {
        yyjson_mut_val* o = yyjson_mut_obj(doc.get());
        if (s.kind == "line") {
            yyjson_mut_val* ln = yyjson_mut_arr(doc.get());
            yyjson_mut_arr_add_real(doc.get(), ln, round6(s.end[0]));
            yyjson_mut_arr_add_real(doc.get(), ln, round6(s.end[1]));
            yyjson_mut_arr_add_real(doc.get(), ln, round6(s.end[2]));
            yyjson_mut_obj_add_val(doc.get(), o, "line", ln);
        } else if (s.kind == "arc") {
            yyjson_mut_val* a = yyjson_mut_obj(doc.get());
            yyjson_mut_obj_add_real(doc.get(), a, "radius", round6(s.radius));
            yyjson_mut_obj_add_real(doc.get(), a, "angle", round6(s.angle));
            yyjson_mut_obj_add_real(doc.get(), a, "rise", round6(s.rise));
            yyjson_mut_obj_add_val(doc.get(), o, "arc", a);
        } else if (s.kind == "bezier") {
            yyjson_mut_val* bz = yyjson_mut_arr(doc.get());
            for (const auto& pt : {s.p1, s.p2, s.end}) {
                yyjson_mut_val* pa = yyjson_mut_arr(doc.get());
                yyjson_mut_arr_add_real(doc.get(), pa, round6(pt[0]));
                yyjson_mut_arr_add_real(doc.get(), pa, round6(pt[1]));
                yyjson_mut_arr_add_real(doc.get(), pa, round6(pt[2]));
                yyjson_mut_arr_append(bz, pa);
            }
            yyjson_mut_obj_add_val(doc.get(), o, "bezier", bz);
        }
        yyjson_mut_arr_append(arr, o);
    }
    return doc.dump(0);
}

std::vector<LocalSeg> coalesce_lines(const std::vector<LocalSeg>& in) {
    std::vector<LocalSeg> out;
    std::array<double, 3> prev_start{0, 0, 0};
    std::array<double, 3> cur{0, 0, 0};
    for (const auto& s : in) {
        if (s.kind == "line" && !out.empty() && out.back().kind == "line") {
            const double dx0 = cur[0] - prev_start[0], dy0 = cur[1] - prev_start[1], dz0 = cur[2] - prev_start[2];
            const double dx1 = s.end[0] - cur[0], dy1 = s.end[1] - cur[1], dz1 = s.end[2] - cur[2];
            const double l0 = std::hypot(dx0, dy0, dz0);
            const double l1 = std::hypot(dx1, dy1, dz1);
            if (l0 > 1e-6 && l1 > 1e-6) {
                const double dot = (dx0 * dx1 + dy0 * dy1 + dz0 * dz1) / (l0 * l1);
                if (dot > 1.0 - 1e-6) {
                    out.back().end = s.end;
                    cur = s.end;
                    continue;
                }
            }
        }
        prev_start = cur;
        out.push_back(s);
        cur = s.end;
    }
    return out;
}

} // namespace

std::optional<RoutedCorridor> route_corridor_3d(
    btk::core::Vec3d start_pos,
    int start_heading_idx,
    btk::core::Vec3d goal_pos,
    int goal_heading_idx,
    const std::vector<btk::route::Box6>& occupied,
    const RouterProfile& profile,
    int max_expansions_override) {
    const double step = std::max(1.0, profile.grid_step);
    const double vstep = std::max(0.5, profile.vertical_step);
    const int max_exp = max_expansions_override > 0 ? max_expansions_override : profile.max_expansions;
    const double hw = 3.0;

    auto to_grid = [&](btk::core::Vec3d p) -> std::tuple<int, int, int> {
        return {
            static_cast<int>(std::llround((p.x - start_pos.x) / step)),
            static_cast<int>(std::llround((p.y - start_pos.y) / vstep)),
            static_cast<int>(std::llround((p.z - start_pos.z) / step)),
        };
    };
    auto to_world = [&](int ix, int iy, int iz) -> btk::core::Vec3d {
        return {start_pos.x + ix * step, start_pos.y + iy * vstep, start_pos.z + iz * step};
    };

    const auto [gx, gy, gz] = to_grid(goal_pos);
    using State = std::tuple<int, int, int, int>; // ix, iy, iz, h
    const State start_state{0, 0, 0, ((start_heading_idx % 4) + 4) % 4};
    const int goal_h = ((goal_heading_idx % 4) + 4) % 4;

    auto heur = [&](int ix, int iy, int iz) -> double {
        const double dx = std::abs(gx - ix) * step;
        const double dz = std::abs(gz - iz) * step;
        const double dy = std::abs(gy - iy) * vstep;
        return dx + dz + profile.vertical_heuristic_weight * dy;
    };

    struct OpenItem {
        double f = 0.0;
        double g = 0.0;
        State s;
        bool operator>(const OpenItem& o) const noexcept { return f > o.f; }
    };
    std::priority_queue<OpenItem, std::vector<OpenItem>, std::greater<OpenItem>> open;
    std::map<State, double> best_g;
    std::map<State, State> parent;

    best_g[start_state] = 0.0;
    open.push({heur(0, 0, 0), 0.0, start_state});

    int expansions = 0;
    std::optional<State> found;
    while (!open.empty() && expansions < max_exp) {
        const auto cur = open.top();
        open.pop();
        auto bit = best_g.find(cur.s);
        if (bit != best_g.end() && cur.g > bit->second + 1e-9) continue;

        const auto [ix, iy, iz, h] = cur.s;
        if (ix == gx && iy == gy && iz == gz && (goal_h < 0 || h == goal_h)) {
            found = cur.s;
            break;
        }
        ++expansions;

        for (int turn : {0, -1, 1}) {
            const int nh = (h + turn + 4) % 4;
            const int dx = static_cast<int>(kDirs[nh][0]);
            const int dz = static_cast<int>(kDirs[nh][1]);
            for (int dy : {0, -1, 1}) {
                if (turn != 0 && dy != 0) continue;
                const int nix = ix + dx;
                const int niy = iy + dy;
                const int niz = iz + dz;
                const auto p0 = to_world(ix, iy, iz);
                const auto p1 = to_world(nix, niy, niz);
                const btk::route::Box6 seg{
                    std::min(p0.x, p1.x) - hw, std::max(p0.x, p1.x) + hw,
                    std::min(p0.y, p1.y) - 2.0, std::max(p0.y, p1.y) + 4.5,
                    std::min(p0.z, p1.z) - hw, std::max(p0.z, p1.z) + hw,
                };
                bool blocked = false;
                for (const auto& ob : occupied) {
                    if (boxes_overlap(seg, ob)) { blocked = true; break; }
                }
                if (blocked) continue;
                const double move_cost = step + (turn != 0 ? profile.turn_penalty : 0.0) +
                                         (dy != 0 ? vstep * 1.2 : 0.0);
                const double ng = cur.g + move_cost;
                const State ns{nix, niy, niz, nh};
                auto it = best_g.find(ns);
                if (it == best_g.end() || ng < it->second - 1e-9) {
                    best_g[ns] = ng;
                    parent[ns] = cur.s;
                    open.push({ng + heur(nix, niy, niz), ng, ns});
                }
            }
        }
    }

    if (!found.has_value()) return std::nullopt;
    RoutedCorridor out;
    out.expansions = expansions;
    out.cost = best_g[*found];
    State cur = *found;
    while (true) {
        const auto [ix, iy, iz, h] = cur;
        out.steps.push_back(CorridorStep{to_world(ix, iy, iz), h});
        if (cur == start_state) break;
        cur = parent[cur];
    }
    std::reverse(out.steps.begin(), out.steps.end());
    return out;
}

FreeCorridor route_free_segment_impl(
    const CorridorRequest& req,
    const std::vector<SpaceVolume>& space,
    int max_expansions,
    std::map<std::string, int>* blocking_counts_out) {
    const auto lim = surface_limits(req.ball_kind, req.surface);
    const double max_grade_sym = std::min(lim.max_climb, lim.max_descend);
    auto eff_max_grade = [&](double s0, double s1) noexcept {
        if (s0 >= -1e-9 && s1 >= -1e-9) return lim.max_climb;
        if (s0 <= 1e-9 && s1 <= 1e-9) return lim.max_descend;
        return max_grade_sym;
    };
    if (req.start.slope > lim.max_climb + 1e-6 || req.start.slope < -lim.max_descend - 1e-6 ||
        req.goal.slope > lim.max_climb + 1e-6 || req.goal.slope < -lim.max_descend - 1e-6) {
        throw PlanFailure("invalid_constraint", "start or goal slope exceeds surface limits for " + req.edge_id);
    }

    const btk::core::Vec3d origin{req.start.x, req.start.y, req.start.z};
    const auto ref_h = req.start.heading;
    const auto ref_r = btk::core::right_of(ref_h);
    auto local_to_world = [&](double f, double r, double u) -> btk::core::Vec3d {
        return {origin.x + ref_h.x * f + ref_r.x * r, origin.y + u, origin.z + ref_h.y * f + ref_r.y * r};
    };
    auto world_to_local = [&](btk::core::Vec3d p) -> std::array<double, 3> {
        const double dx = p.x - origin.x, dz = p.z - origin.z;
        return {dx * ref_h.x + dz * ref_h.y, dx * ref_r.x + dz * ref_r.y, p.y - origin.y};
    };

    const auto goal_loc = world_to_local({req.goal.x, req.goal.y, req.goal.z});
    const std::pair<double, double> goal_dir_loc{
        req.goal.heading.x * ref_h.x + req.goal.heading.y * ref_h.y,
        req.goal.heading.x * ref_r.x + req.goal.heading.y * ref_r.y,
    };

    // Precompute base sightline occlusion masks
    const bool sight_active = !req.sightline_targets.empty() && (req.sightline_penalty > 0.0 || req.forbid_blind_spots);
    std::vector<uint8_t> base_masks(req.sightline_targets.size(), 0);
    if (sight_active) {
        for (std::size_t ti = 0; ti < req.sightline_targets.size(); ++ti) {
            const btk::core::Vec3d orig{req.sightline_targets[ti].x, req.sightline_targets[ti].y + 2.0, req.sightline_targets[ti].z};
            uint8_t mask = 0;
            for (int d = 0; d < 4; ++d) {
                for (const auto& v : space) {
                    if (req.ignore_owners.contains(v.owner)) continue;
                    if (ray_hits_box(orig, kCameraOffsets[d], v.box, 0.05, 0.95)) {
                        mask |= static_cast<uint8_t>(1u << d);
                        break;
                    }
                }
            }
            base_masks[ti] = mask;
        }
    }

    auto build_corridor = [&](const std::vector<LocalSeg>& raw_segs, int exp_used, int s_hits) -> FreeCorridor {
        const auto merged = coalesce_lines(raw_segs);
        FreeCorridor fc;
        fc.edge_id = req.edge_id;
        fc.segments_json = serialize_segments(merged);
        fc.expansions_used = exp_used;
        fc.width = req.start.width;
        fc.end_pose = req.goal;
        fc.sightline_hits = s_hits;

        auto jdoc = btk::core::JsonDoc::parse(fc.segments_json);
        const auto samples = btk::core::sample_path(jdoc.root(), 2.0, 0.025);
        fc.world_points.reserve(samples.size());
        for (const auto& s : samples) {
            fc.world_points.push_back(local_to_world(s.fwd, s.right, s.up));
        }
        for (std::size_t i = 0; i + 1 < fc.world_points.size(); ++i) {
            fc.volumes.push_back(SpaceVolume{
                "edge:" + req.edge_id, "road",
                segment_box(fc.world_points[i], fc.world_points[i + 1], req.start.width, 0.25)});
        }
        return fc;
    };

    const double S = std::max(1.0, req.grid_step);
    const double V = std::max(0.5, req.vert_step);
    const double R = std::ceil(std::max(lim.min_radius, S) / S) * S;
    std::map<std::string, int> blocking_counts;

    auto polyline_collides = [&](const std::vector<btk::core::Vec3d>& pts) -> bool {
        bool hit = false;
        for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
            if (collides_any(segment_box(pts[i], pts[i + 1], req.start.width, req.clearance_margin),
                             space, req.ignore_owners, &blocking_counts)) {
                hit = true;
            }
        }
        return hit;
    };

    // Fast direct cubic Bezier shortcut
    if (std::hypot(goal_loc[0], goal_loc[1]) <= std::max(45.0, 4.0 * R)) {
        try {
            const auto bez = btk::core::solve_connector_bezier(
                goal_loc, goal_dir_loc, req.start.slope, req.goal.slope,
                lim.min_radius, eff_max_grade(req.start.slope, req.goal.slope));
            LocalSeg seg{"bezier", bez.p1, bez.p2, bez.end, 0, 0, 0};
            auto cand = build_corridor({seg}, 1, 0);
            if (!polyline_collides(cand.world_points)) {
                const auto [hits, blind] = sight_active
                    ? eval_sightlines(cand.world_points, req.start.width, req.sightline_targets, base_masks)
                    : std::pair<int, bool>{0, false};
                if (!(req.forbid_blind_spots && blind) && (!sight_active || hits == 0)) {
                    cand.sightline_hits = hits;
                    return cand;
                }
            }
        } catch (...) {
        }
    }

    // Full A* over local (f, r, u, h_idx, slope)
    static constexpr double kLocDirs[4][2] = {{1, 0}, {0, 1}, {-1, 0}, {0, -1}};
    const double detour_pad = std::max(60.0, 4.0 * R);
    const double f_min = std::min(0.0, goal_loc[0]) - detour_pad;
    const double f_max = std::max(0.0, goal_loc[0]) + detour_pad;
    const double r_min = std::min(0.0, goal_loc[1]) - detour_pad;
    const double r_max = std::max(0.0, goal_loc[1]) + detour_pad;
    const double u_min = std::min(0.0, goal_loc[2]) - std::max(25.0, 2.0 * V);
    const double u_max = std::max(0.0, goal_loc[2]) + std::max(25.0, 2.0 * V);

    const double straight_dv = std::min(V, std::round(S * max_grade_sym * 0.8 * 1e4) / 1e4);
    std::vector<double> straight_dus{0.0};
    if (straight_dv >= 0.25 && straight_dv / S <= lim.max_climb + 1e-6) straight_dus.push_back(straight_dv);
    if (straight_dv >= 0.25 && straight_dv / S <= lim.max_descend + 1e-6) straight_dus.push_back(-straight_dv);

    const double arc_len = 0.5 * kPi * R;
    const double arc_dv = std::min(V, std::round(arc_len * max_grade_sym * 0.8 * 1e4) / 1e4);
    std::vector<double> arc_dus{0.0};
    if (arc_dv >= 0.25 && arc_dv / arc_len <= lim.max_climb + 1e-6) arc_dus.push_back(arc_dv);
    if (arc_dv >= 0.25 && arc_dv / arc_len <= lim.max_descend + 1e-6) arc_dus.push_back(-arc_dv);

    const double state_v = std::max(0.5, std::min(V, straight_dv >= 0.25 ? straight_dv : V));
    using StateKey = std::tuple<int, int, int, int, int>; // ix, iu, ir, h_idx (-1 for goal), slope_q

    auto make_key = [&](const std::array<double, 3>& pt, int h_idx, double slope) -> StateKey {
        return {
            static_cast<int>(std::llround(pt[0] / S)),
            static_cast<int>(std::llround(pt[2] / state_v)),
            static_cast<int>(std::llround(pt[1] / S)),
            h_idx,
            static_cast<int>(std::llround(slope * 20.0)),
        };
    };

    struct Node {
        double f_cost = 0.0;
        double g_cost = 0.0;
        StateKey key{};
        std::array<double, 3> pt{0, 0, 0};
        int h_idx = 0;
        double slope = 0.0;
        int hits = 0;
        std::vector<LocalSeg> segs;
        bool operator>(const Node& o) const noexcept { return f_cost > o.f_cost; }
    };

    auto heur = [&](const std::array<double, 3>& p) {
        return std::hypot(goal_loc[0] - p[0], goal_loc[1] - p[1]) + 2.0 * std::abs(goal_loc[2] - p[2]);
    };

    struct InitEntry {
        std::array<double, 3> pt{};
        int h_idx = 0;
        double slope = 0.0;
        std::vector<LocalSeg> segs;
        double g_cost = 0.0;
    };
    std::vector<InitEntry> init_entries;
    if (std::abs(req.start.slope) > 1e-6) {
        struct LaunchCand {
            std::array<double, 3> end_pt;
            int end_h_idx;
            double cost_est;
        };
        const std::array<LaunchCand, 4> launch_candidates{{
            {{S, 0.0, 0.5 * req.start.slope * S}, 0, S},
            {{2.0 * S, 0.0, 0.5 * req.start.slope * (2.0 * S)}, 0, 2.0 * S},
            {{R, R, 0.5 * req.start.slope * (0.5 * kPi * R)}, 1, 0.5 * kPi * R},
            {{R, -R, 0.5 * req.start.slope * (0.5 * kPi * R)}, 3, 0.5 * kPi * R},
        }};
        for (const auto& lc : launch_candidates) {
            try {
                const auto bez = btk::core::solve_connector_bezier(
                    lc.end_pt,
                    {kLocDirs[lc.end_h_idx][0], kLocDirs[lc.end_h_idx][1]},
                    req.start.slope, 0.0,
                    lim.min_radius, eff_max_grade(req.start.slope, 0.0));
                LocalSeg seg{"bezier", bez.p1, bez.p2, bez.end, 0, 0, 0};
                auto cand = build_corridor({seg}, 0, 0);
                if (!polyline_collides(cand.world_points)) {
                    init_entries.push_back({lc.end_pt, lc.end_h_idx, 0.0, {seg}, lc.cost_est});
                }
            } catch (...) {
            }
        }
        if (init_entries.empty()) {
            if (blocking_counts_out) *blocking_counts_out = blocking_counts;
            throw PlanFailure(
                "invalid_constraint",
                req.edge_id + ": cannot launch obstacle-free from start_slope=" + std::to_string(req.start.slope));
        }
    } else {
        init_entries.push_back({{0.0, 0.0, 0.0}, 0, req.start.slope, {}, 0.0});
    }

    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> pq;
    std::map<StateKey, double> best_g;
    for (const auto& ie : init_entries) {
        const StateKey sk0 = make_key(ie.pt, ie.h_idx, ie.slope);
        if (auto it = best_g.find(sk0); it == best_g.end() || ie.g_cost < it->second - 1e-6) {
            best_g[sk0] = ie.g_cost;
            pq.push(Node{ie.g_cost + heur(ie.pt), ie.g_cost, sk0, ie.pt, ie.h_idx, ie.slope, 0, ie.segs});
        }
    }

    int expansions = 0;
    const double close_win = std::max(35.0, 3.0 * R);
    const StateKey goal_sk{0, 0, 0, -1, 0};

    while (!pq.empty() && expansions < max_expansions) {
        Node cur = pq.top();
        pq.pop();
        if (auto it = best_g.find(cur.key); it != best_g.end() && cur.g_cost > it->second + 1e-6) continue;
        if (cur.key == goal_sk) {
            return build_corridor(cur.segs, expansions, cur.hits);
        }
        ++expansions;

        const double horiz = std::hypot(goal_loc[0] - cur.pt[0], goal_loc[1] - cur.pt[1]);
        const double hdx = kLocDirs[cur.h_idx][0], hdr = kLocDirs[cur.h_idx][1];
        const double cur_slope = cur.segs.empty() ? req.start.slope : cur.slope;

        // Exact goal check
        if (horiz < 1e-4 && std::abs(goal_loc[2] - cur.pt[2]) < 1e-4 &&
            (hdx * goal_dir_loc.first + hdr * goal_dir_loc.second) > 1.0 - 1e-5 &&
            std::abs(cur_slope - req.goal.slope) < 1e-5 && !cur.segs.empty()) {
            return build_corridor(cur.segs, expansions, cur.hits);
        }

        // Closure attempt within close_win
        if (horiz >= 2.0 && horiz <= close_win) {
            const double rel_f = (goal_loc[0] - cur.pt[0]) * hdx + (goal_loc[1] - cur.pt[1]) * hdr;
            const double rel_r = (goal_loc[0] - cur.pt[0]) * (-hdr) + (goal_loc[1] - cur.pt[1]) * hdx;
            const double rel_u = goal_loc[2] - cur.pt[2];
            const double end_f = goal_dir_loc.first * hdx + goal_dir_loc.second * hdr;
            const double end_r = goal_dir_loc.first * (-hdr) + goal_dir_loc.second * hdx;
            try {
                // A collinear finish is one straight road. Sampling a degenerate
                // Bezier here would split the road and change steering points.
                LocalSeg cl;
                bool is_straight_close = false;
                if (end_f > 1.0 - 1e-5 && rel_f > 1.0 && std::abs(rel_r) < 1e-4 &&
                    std::abs(cur_slope) < 1e-5 && std::abs(req.goal.slope) < 1e-5 &&
                    rel_u / rel_f <= lim.max_climb + 1e-6 &&
                    rel_u / rel_f >= -lim.max_descend - 1e-6) {
                    cl.kind = "line";
                    cl.end = goal_loc;
                    is_straight_close = true;
                } else {
                    const auto bez = btk::core::solve_connector_bezier(
                        {rel_f, rel_r, rel_u}, {end_f, end_r},
                        cur_slope, req.goal.slope,
                        lim.min_radius, eff_max_grade(cur_slope, req.goal.slope));
                    auto to_piece_local = [&](const std::array<double, 3>& p) -> std::array<double, 3> {
                        return {
                            cur.pt[0] + p[0] * hdx - p[1] * hdr,
                            cur.pt[1] + p[0] * hdr + p[1] * hdx,
                            cur.pt[2] + p[2],
                        };
                    };
                    cl = LocalSeg{"bezier", to_piece_local(bez.p1), to_piece_local(bez.p2), goal_loc, 0, 0, 0};
                }
                auto segs = cur.segs;
                segs.push_back(cl);
                auto cand = build_corridor(segs, expansions, cur.hits);
                if (!polyline_collides(cand.world_points)) {
                    const auto [hits, blind] = sight_active
                        ? eval_sightlines(cand.world_points, req.start.width, req.sightline_targets, base_masks)
                        : std::pair<int, bool>{0, false};
                    if (!(req.forbid_blind_spots && blind)) {
                        if (!sight_active || hits == 0) {
                            cand.sightline_hits = hits;
                            return cand;
                        }
                        const double step_dist = is_straight_close
                            ? std::hypot(rel_f, rel_u)
                            : std::hypot(horiz, std::abs(rel_u));
                        const double goal_g = cur.g_cost + step_dist + hits * req.sightline_penalty;
                        if (auto git = best_g.find(goal_sk); git == best_g.end() || goal_g < git->second - 1e-6) {
                            best_g[goal_sk] = goal_g;
                            pq.push(Node{goal_g, goal_g, goal_sk, goal_loc, cur.h_idx, req.goal.slope, hits, std::move(segs)});
                        }
                    }
                }
            } catch (...) {
            }
        }

        // Straight steps (allow vertical hops on flat levels within [u_min, u_max])
        for (double du : straight_dus) {
            const std::array<double, 3> nxt{cur.pt[0] + hdx * S, cur.pt[1] + hdr * S, cur.pt[2] + du};
            if (nxt[0] < f_min || nxt[0] > f_max || nxt[1] < r_min || nxt[1] > r_max || nxt[2] < u_min || nxt[2] > u_max) continue;
            const auto wa = local_to_world(cur.pt[0], cur.pt[1], cur.pt[2]);
            const auto wb = local_to_world(nxt[0], nxt[1], nxt[2]);
            if (collides_any(segment_box(wa, wb, req.start.width, req.clearance_margin),
                             space, req.ignore_owners, &blocking_counts)) {
                continue;
            }
            const auto [sh, blind] = sight_active
                ? eval_sightlines({wa, wb}, req.start.width, req.sightline_targets, base_masks)
                : std::pair<int, bool>{0, false};
            if (req.forbid_blind_spots && blind) continue;

            const double nxt_slope = std::abs(du) < 1e-6 ? 0.0 : (du / S);
            const double vert_away_pen = (std::abs(nxt[2] - goal_loc[2]) > std::abs(cur.pt[2] - goal_loc[2]) + 1e-6) ? 4.0 : 0.0;
            const double ng = cur.g_cost + std::hypot(S, du) + (std::abs(du) > 1e-6 ? 0.25 : 0.0) + vert_away_pen + sh * req.sightline_penalty;
            const StateKey nk = make_key(nxt, cur.h_idx, nxt_slope);
            if (auto it = best_g.find(nk); it == best_g.end() || ng < it->second - 1e-6) {
                best_g[nk] = ng;
                auto nsegs = cur.segs;
                nsegs.push_back(LocalSeg{"line", {}, {}, nxt, 0, 0, 0});
                pq.push(Node{ng + heur(nxt), ng, nk, nxt, cur.h_idx, nxt_slope, cur.hits + sh, std::move(nsegs)});
            }
        }

        // 90-degree arc steps (right=+1, left=-1)
        for (int ts : {1, -1}) {
            const int nh = (cur.h_idx + ts + 4) % 4;
            const double ndx = kLocDirs[nh][0], ndr = kLocDirs[nh][1];
            for (double du : arc_dus) {
                const std::array<double, 3> nxt{
                    cur.pt[0] + hdx * R + ndx * R,
                    cur.pt[1] + hdr * R + ndr * R,
                    cur.pt[2] + du};
                if (nxt[0] < f_min || nxt[0] > f_max || nxt[1] < r_min || nxt[1] > r_max || nxt[2] < u_min || nxt[2] > u_max) continue;

                // Sample 6 steps along quarter circle for collision & sightlines
                std::vector<btk::core::Vec3d> arc_pts;
                arc_pts.reserve(7);
                const double cx = cur.pt[0] + ndx * R;
                const double cr = cur.pt[1] + ndr * R;
                bool ok = true;
                for (int k = 0; k <= 6; ++k) {
                    const double frac = static_cast<double>(k) / 6.0;
                    const double th = frac * (kPi * 0.5);
                    const double af = cx - ndx * R * std::cos(th) + hdx * R * std::sin(th);
                    const double ar = cr - ndr * R * std::cos(th) + hdr * R * std::sin(th);
                    arc_pts.push_back(local_to_world(af, ar, cur.pt[2] + du * frac));
                    if (k > 0 && collides_any(segment_box(arc_pts[k - 1], arc_pts[k], req.start.width, req.clearance_margin),
                                              space, req.ignore_owners, &blocking_counts)) {
                        ok = false; break;
                    }
                }
                if (!ok) continue;
                const auto [sh, blind] = sight_active
                    ? eval_sightlines(arc_pts, req.start.width, req.sightline_targets, base_masks)
                    : std::pair<int, bool>{0, false};
                if (req.forbid_blind_spots && blind) continue;

                const double nxt_slope = std::abs(du) < 1e-6 ? 0.0 : (du / arc_len);
                const double vert_away_pen = (std::abs(nxt[2] - goal_loc[2]) > std::abs(cur.pt[2] - goal_loc[2]) + 1e-6) ? 4.0 : 0.0;
                const double ng = cur.g_cost + std::hypot(arc_len, du) + 1.5 + vert_away_pen + sh * req.sightline_penalty;
                const StateKey nk = make_key(nxt, nh, nxt_slope);
                if (auto it = best_g.find(nk); it == best_g.end() || ng < it->second - 1e-6) {
                    best_g[nk] = ng;
                    auto nsegs = cur.segs;
                    nsegs.push_back(LocalSeg{"arc", {}, {}, nxt, R, 90.0 * ts, du});
                    pq.push(Node{ng + heur(nxt), ng, nk, nxt, nh, nxt_slope, cur.hits + sh, std::move(nsegs)});
                }
            }
        }
    }

    if (blocking_counts_out) *blocking_counts_out = blocking_counts;
    if (expansions >= max_expansions) {
        throw PlanFailure("budget_exhausted", "corridor router exhausted expansion budget (" + std::to_string(max_expansions) + ") for " + req.edge_id);
    }
    throw PlanFailure("invalid_constraint", "no feasible 3D corridor found for " + req.edge_id);
}

FreeCorridor route_free_segment(
    const CorridorRequest& req,
    const std::vector<SpaceVolume>& space,
    int max_expansions) {
    return route_free_segment_impl(req, space, max_expansions, nullptr);
}

std::pair<std::vector<FreeCorridor>, std::vector<RerouteEntry>> plan_corridor_set(
    const std::vector<CorridorRequest>& requests,
    const std::vector<SpaceVolume>& obstacles,
    int max_expansions) {
    auto ordered = requests;
    std::sort(ordered.begin(), ordered.end(), [](const CorridorRequest& a, const CorridorRequest& b) {
        if (a.priority != b.priority) return a.priority < b.priority;
        return a.edge_id < b.edge_id;
    });

    auto try_sequence = [&](
        const std::vector<CorridorRequest>& seq,
        std::size_t& fail_idx,
        std::string& fail_cls,
        std::string& fail_msg,
        std::map<std::string, int>& fail_bcounts) -> std::optional<std::vector<FreeCorridor>> {
        std::vector<SpaceVolume> space = obstacles;
        std::vector<FreeCorridor> routed;
        std::vector<btk::core::Vec3d> accum_targets;
        for (std::size_t i = 0; i < seq.size(); ++i) {
            CorridorRequest r = seq[i];
            if ((r.sightline_penalty > 0.0 || r.forbid_blind_spots) && !accum_targets.empty()) {
                r.sightline_targets.insert(r.sightline_targets.end(), accum_targets.begin(), accum_targets.end());
            }
            std::map<std::string, int> bcounts;
            try {
                auto fc = route_free_segment_impl(r, space, max_expansions, &bcounts);
                for (const auto& v : fc.volumes) space.push_back(v);
                for (std::size_t k = 0; k < fc.world_points.size(); k += 2) {
                    accum_targets.push_back(fc.world_points[k]);
                }
                routed.push_back(std::move(fc));
            } catch (const PlanFailure& ex) {
                fail_idx = i;
                fail_cls = ex.error_class();
                fail_msg = ex.what();
                fail_bcounts = std::move(bcounts);
                return std::nullopt;
            }
        }
        return routed;
    };

    std::size_t fail_idx = 0;
    std::string fail_cls, fail_msg;
    std::map<std::string, int> fail_bcounts;
    if (auto ok = try_sequence(ordered, fail_idx, fail_cls, fail_msg, fail_bcounts); ok.has_value()) {
        return {std::move(*ok), {}};
    }

    // Re-run failed request solo against static obstacles (propagates solo PlanFailure if infeasible)
    const auto& initial_failed = ordered[fail_idx];
    (void)route_free_segment(initial_failed, obstacles, max_expansions);

    if (fail_idx == 0) {
        throw PlanFailure(fail_cls, fail_msg);
    }

    auto order_key = [](const std::vector<CorridorRequest>& seq) {
        std::vector<std::string> ids;
        ids.reserve(seq.size());
        for (const auto& r : seq) ids.push_back(r.edge_id);
        return ids;
    };

    struct BacktrackState {
        std::vector<CorridorRequest> seq;
        std::vector<RerouteEntry> log;
        std::size_t fail_idx = 0;
        std::string fail_cls;
        std::map<std::string, int> bcounts;
        std::size_t depth = 0;
    };

    const std::size_t max_depth = std::min<std::size_t>(ordered.size(), 6);
    constexpr std::size_t kMaxBacktrackStates = 48;

    std::set<std::vector<std::string>> visited;
    visited.insert(order_key(ordered));

    std::vector<BacktrackState> queue;
    queue.push_back({ordered, {}, fail_idx, fail_cls, fail_bcounts, 0});

    std::set<std::string> conflict_edges{initial_failed.edge_id};
    bool saw_edge_blocker = false;
    for (const auto& [ow, cnt] : fail_bcounts) {
        if (ow.rfind("edge:", 0) == 0 && cnt > 0) {
            saw_edge_blocker = true;
            conflict_edges.insert(ow.substr(5));
        }
    }

    for (std::size_t qi = 0; qi < queue.size(); ++qi) {
        const auto cur = queue[qi]; // copy because queue may reallocate
        if (cur.depth >= max_depth || cur.fail_idx == 0) continue;

        // Rank preceding edges: direct edge blockers by hit count descending, then remaining predecessors closest-first
        std::vector<std::pair<int, std::size_t>> ranked;
        ranked.reserve(cur.fail_idx);
        for (std::size_t j = 0; j < cur.fail_idx; ++j) {
            int hits = 0;
            if (auto bit = cur.bcounts.find("edge:" + cur.seq[j].edge_id); bit != cur.bcounts.end()) {
                hits = bit->second;
            }
            ranked.emplace_back(hits, j);
        }
        std::sort(ranked.begin(), ranked.end(), [](const auto& a, const auto& b) {
            if (a.first != b.first) return a.first > b.first;
            return a.second > b.second;
        });

        const std::string failed_id = cur.seq[cur.fail_idx].edge_id;
        for (const auto& [hits, j] : ranked) {
            (void)hits;
            const std::string blocker_id = cur.seq[j].edge_id;

            // Candidate A: promote blocked edge ahead of preceding edge `j`
            std::vector<std::vector<CorridorRequest>> candidates;
            {
                auto cand = cur.seq;
                auto item = std::move(cand[cur.fail_idx]);
                cand.erase(cand.begin() + static_cast<std::ptrdiff_t>(cur.fail_idx));
                cand.insert(cand.begin() + static_cast<std::ptrdiff_t>(j), std::move(item));
                candidates.push_back(std::move(cand));
            }
            // Candidate B: demote blocker `j` behind `fail_idx` (differs when `j + 1 < fail_idx`)
            if (j + 1 < cur.fail_idx) {
                auto cand = cur.seq;
                auto item = std::move(cand[j]);
                cand.erase(cand.begin() + static_cast<std::ptrdiff_t>(j));
                cand.insert(cand.begin() + static_cast<std::ptrdiff_t>(cur.fail_idx), std::move(item));
                candidates.push_back(std::move(cand));
            }

            for (auto& cand_seq : candidates) {
                const auto key = order_key(cand_seq);
                if (!visited.insert(key).second) continue;

                auto cand_log = cur.log;
                cand_log.push_back(RerouteEntry{
                    "local_undo_swap_priority",
                    failed_id,
                    blocker_id,
                    "promoted blocked corridor ahead of conflicting earlier corridor"});

                std::size_t nfail = 0;
                std::string ncls, nmsg;
                std::map<std::string, int> nbcounts;
                if (auto ok = try_sequence(cand_seq, nfail, ncls, nmsg, nbcounts); ok.has_value()) {
                    return {std::move(*ok), std::move(cand_log)};
                }

                // Ensure the newly failed edge is still solo-feasible against static obstacles
                (void)route_free_segment(cand_seq[nfail], obstacles, max_expansions);

                conflict_edges.insert(cand_seq[nfail].edge_id);
                conflict_edges.insert(blocker_id);
                for (const auto& [ow, cnt] : nbcounts) {
                    if (ow.rfind("edge:", 0) == 0 && cnt > 0) {
                        saw_edge_blocker = true;
                        conflict_edges.insert(ow.substr(5));
                    }
                }

                if (cur.depth + 1 < max_depth && visited.size() < kMaxBacktrackStates) {
                    queue.push_back({
                        std::move(cand_seq),
                        std::move(cand_log),
                        nfail,
                        std::move(ncls),
                        std::move(nbcounts),
                        cur.depth + 1});
                }
            }
        }
    }

    if (fail_cls == "budget_exhausted" && !saw_edge_blocker) {
        throw PlanFailure(fail_cls, fail_msg);
    }
    std::vector<std::string> conflicting(conflict_edges.begin(), conflict_edges.end());
    throw PlanFailure(
        "priority_conflict",
        "corridor priority conflict involving " + initial_failed.edge_id,
        std::move(conflicting));
}

} // namespace btk::plan
