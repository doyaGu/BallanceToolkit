#include "solve_detail.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace btk::autoplay {

using solve_detail::fmt_2f;
using solve_detail::has_rail;
using solve_detail::probe_key_axes;

// ---------------------------------------------------------------------------
// 1. SurfBall (Level 10 double-deck twin rail paper-ball surfing)
// ---------------------------------------------------------------------------

std::vector<SurfBall> Solver::surf_balls(
    const btk::runtime::State& there,
    const std::map<int, btk::extract::SceneObject>& loose_map,
    const Ways& ways) {
    const auto& bodies = there.bodies();
    const auto& fvec = fans();
    if (!bodies.has_value() || fvec.empty()) return {};
    const auto& g = ways.ground;
    std::vector<SurfBall> found;

    for (const auto& [body, part] : loose_map) {
        auto bit = bodies->find(body);
        if (bit == bodies->end() || !part_kind(part.name).starts_with("P_Ball_Paper")) continue;
        const auto bp = bit->second.position;
        const int32_t pb_ci = static_cast<int32_t>(std::floor(bp.x / kCellSize));
        const int32_t pb_cj = static_cast<int32_t>(std::floor(bp.z / kCellSize));
        std::optional<double> base_h;
        for (int32_t di = -1; di <= 1; ++di) {
            for (int32_t dj = -1; dj <= 1; ++dj) {
                for (double h : g.layers_at(pb_ci + di, pb_cj + dj)) {
                    if (std::abs(h - (bp.y - kBallUp)) <= 2.5) {
                        if (!base_h.has_value() || std::abs(h - (bp.y - kBallUp)) < std::abs(*base_h - (bp.y - kBallUp))) {
                            base_h = h;
                        }
                    }
                }
            }
        }
        if (!base_h.has_value()) continue;

        std::optional<SurfBall> matched;
        constexpr double dirs[4][2] = {{1.0, 0.0}, {-1.0, 0.0}, {0.0, 1.0}, {0.0, -1.0}};
        for (const auto& ff : fvec) {
            const double fx = 0.5 * (ff.low.x + ff.high.x);
            const double fz = 0.5 * (ff.low.z + ff.high.z);
            if (ff.high.y <= bp.y + 8.0 || ff.low.y > bp.y + 4.0) continue;
            for (const auto& d : dirs) {
                const double dx = d[0], dz = d[1];
                const double dist = (bp.x - fx) * dx + (bp.z - fz) * dz;
                const double perp = -(bp.x - fx) * dz + (bp.z - fz) * dx;
                if (dist < 8.0 || dist > 28.0 || std::abs(perp) > 3.5) continue;

                double prev_h = *base_h, end_h = *base_h;
                int end_s = 0, narrow_steps = 0, gap = 0;
                std::map<int, double> rail_trace{{0, *base_h}};
                for (int s = 2; s < 142; ++s) {
                    std::optional<double> best_h;
                    for (int lat : {-1, 0, 1}) {
                        const int32_t ci = static_cast<int32_t>(std::floor((bp.x + s * dx - lat * dz) / kCellSize));
                        const int32_t cj = static_cast<int32_t>(std::floor((bp.z + s * dz + lat * dx) / kCellSize));
                        for (double h : g.layers_at(ci, cj)) {
                            if (h >= prev_h - 1.2 && h <= prev_h + 0.5) {
                                if (!best_h.has_value() || std::abs(h - prev_h) < std::abs(*best_h - prev_h)) {
                                    best_h = h;
                                }
                            }
                        }
                    }
                    if (!best_h.has_value()) {
                        if (++gap > 2) break;
                        continue;
                    }
                    int width_cnt = 0;
                    for (int lat = -3; lat <= 3; ++lat) {
                        const int32_t ci = static_cast<int32_t>(std::floor((bp.x + s * dx - lat * dz) / kCellSize));
                        const int32_t cj = static_cast<int32_t>(std::floor((bp.z + s * dz + lat * dx) / kCellSize));
                        for (double h : g.layers_at(ci, cj)) {
                            if (std::abs(h - *best_h) <= 1.0) { ++width_cnt; break; }
                        }
                    }
                    if (s >= 6 && width_cnt <= 3) ++narrow_steps;
                    gap = 0; prev_h = *best_h; end_s = s; end_h = *best_h;
                    rail_trace[s] = *best_h;
                }
                if (end_s < 25 || narrow_steps < static_cast<int>(0.6 * (end_s - 4))) continue;

                bool left_ok = false, right_ok = false;
                for (int s = 6; s < std::min(end_s - 4, 48); s += 4) {
                    auto rit = rail_trace.find(s);
                    if (rit == rail_trace.end()) continue;
                    const double rh = rit->second;
                    for (int sgn : {-1, 1}) {
                        for (int lat : {2, 3, 4}) {
                            const int32_t ci = static_cast<int32_t>(std::floor((bp.x + s * dx - sgn * lat * dz) / kCellSize));
                            const int32_t cj = static_cast<int32_t>(std::floor((bp.z + s * dz + sgn * lat * dx) / kCellSize));
                            for (const auto& sp : g.spans_at(ci, cj)) {
                                if (sp.top > rh + 2.0 && sp.under < rh + 8.5) {
                                    if (sgn < 0) left_ok = true; else right_ok = true;
                                }
                            }
                        }
                    }
                }
                if (!left_ok || !right_ok) continue;

                std::optional<int> land_s;
                std::optional<double> land_h;
                for (int s = end_s; s < end_s + 22 && !land_s.has_value(); ++s) {
                    const int32_t ci = static_cast<int32_t>(std::floor((bp.x + s * dx) / kCellSize));
                    const int32_t cj = static_cast<int32_t>(std::floor((bp.z + s * dz) / kCellSize));
                    for (double h : g.layers_at(ci, cj)) {
                        if (!has_rail(g, ci, cj, h) && h > end_h + 1.5 && h <= end_h + 7.0) {
                            int w_land = 0;
                            for (int lat = -3; lat <= 3; ++lat) {
                                const int32_t lci = static_cast<int32_t>(std::floor((bp.x + s * dx - lat * dz) / kCellSize));
                                const int32_t lcj = static_cast<int32_t>(std::floor((bp.z + s * dz + lat * dx) / kCellSize));
                                for (double hh : g.layers_at(lci, lcj)) {
                                    if (std::abs(hh - h) <= 1.2) { ++w_land; break; }
                                }
                            }
                            if (w_land >= 4) { land_s = s; land_h = h; break; }
                        }
                    }
                }
                if (!land_s.has_value()) continue;
                int roll_s = *land_s;
                for (int s = *land_s + 1; s < *land_s + 26; ++s) {
                    const int32_t ci = static_cast<int32_t>(std::floor((bp.x + s * dx) / kCellSize));
                    const int32_t cj = static_cast<int32_t>(std::floor((bp.z + s * dz) / kCellSize));
                    bool any = false;
                    for (double h : g.layers_at(ci, cj)) if (std::abs(h - *land_h) <= 2.5) { any = true; break; }
                    if (any) roll_s = s; else break;
                }
                double fan_y = ff.low.y;
                double best_fd = 1e30;
                for (double h : g.layers_at(static_cast<int32_t>(std::floor(fx / kCellSize)),
                                            static_cast<int32_t>(std::floor(fz / kCellSize)))) {
                    if (h >= ff.low.y - 4.0 && h <= ff.low.y + 4.0 && std::abs(h - ff.low.y) < best_fd) {
                        best_fd = std::abs(h - ff.low.y);
                        fan_y = h;
                    }
                }
                matched = SurfBall{
                    part.name, body, {fx, fan_y, fz}, bp, {dx, dz},
                    static_cast<double>(end_s), {bp.x + roll_s * dx, *land_h, bp.z + roll_s * dz}, "Paper"};
                break;
            }
            if (matched.has_value()) break;
        }
        if (matched.has_value()) found.push_back(std::move(*matched));
    }
    return found;
}

std::optional<std::pair<std::vector<std::string>, std::shared_ptr<PoolSim>>> Solver::run_surf(
    const SurfBall& obj, const std::shared_ptr<PoolSim>& entry) {
    const double fx = obj.fan_at.x, fz = obj.fan_at.z;
    const double dx = obj.axis.first, dz = obj.axis.second;
    const int adx = static_cast<int>(std::nearbyint(dx));
    const int adz = static_cast<int>(std::nearbyint(dz));
    const std::pair<int, int> px_dir{-adz, adx};
    const int base_deaths = entry->state().deaths;

    std::vector<std::string> prep_cmds;
    auto hover = entry->fork();
    auto close_hover = [&]() { if (hover) hover->close(); };
    try {
        btk::runtime::State st = hover->state();
        if (std::hypot(st.at.x - fx, st.at.z - fz) > 1.2) {
            std::string cmd = "steer 160 0 " + fmt_2f(fx) + "," + fmt_2f(fz) + ",,precision";
            st = hover->run(cmd);
            prep_cmds.push_back(std::move(cmd));
            if (st.deaths > base_deaths || st.ball != obj.material_kind) { close_hover(); return std::nullopt; }
        }
        for (int i = 0; i < 20; ++i) {
            if (st.at.y >= obj.pb_start.y + 10.0 && std::abs(st.velocity.y) < 0.08) break;
            st = hover->run("step 10 0");
            prep_cmds.push_back("step 10 0");
            if (st.deaths > base_deaths || st.ball != obj.material_kind) { close_hover(); return std::nullopt; }
        }
        if (std::hypot(st.at.x - fx, st.at.z - fz) > 0.8) {
            std::string cmd = "steer 80 0 " + fmt_2f(fx) + "," + fmt_2f(fz) + ",,precision";
            st = hover->run(cmd);
            prep_cmds.push_back(std::move(cmd));
            if (st.deaths > base_deaths) { close_hover(); return std::nullopt; }
        }
        if (st.at.y < obj.pb_start.y + 6.0 || !st.bodies().has_value() || !st.bodies()->count(obj.body)) {
            close_hover(); return std::nullopt;
        }
        const auto pb0 = st.bodies()->at(obj.body).position;
        const auto km = probe_key_axes(hover);
        const int k_fwd = km.at({adx, adz});
        const int k_bwd = km.at({-adx, -adz});
        const int k_pos_p = km.at(px_dir);
        const int k_neg_p = km.at({-px_dir.first, -px_dir.second});
        const double dist_a = (pb0.x - st.at.x) * dx + (pb0.z - st.at.z) * dz;
        const int t0 = std::max(12, static_cast<int>(std::nearbyint(dist_a / 0.41)));

        for (int dt : {0, -2, 2, -4, 4, -6, 6}) {
            const int t_push = std::max(8, t0 + dt);
            auto land_sim = hover->fork();
            btk::runtime::State sd = land_sim->run("step " + std::to_string(t_push) + " " + std::to_string(k_fwd));
            int coast = 0;
            auto get_pb = [&](const btk::runtime::State& s) -> std::optional<btk::core::Vec3d> {
                if (!s.bodies().has_value()) return std::nullopt;
                auto it = s.bodies()->find(obj.body);
                return it == s.bodies()->end() ? std::nullopt : std::optional<btk::core::Vec3d>(it->second.position);
            };
            auto pb_now = get_pb(sd);
            while (coast < 60 && sd.deaths == base_deaths && pb_now.has_value() && sd.at.y > pb_now->y + 4.25) {
                sd = land_sim->run("step 1 0");
                ++coast;
                pb_now = get_pb(sd);
            }
            if (sd.deaths > base_deaths || !pb_now.has_value() || sd.at.y < pb_now->y + 2.8 ||
                std::hypot(sd.at.x - pb_now->x, sd.at.z - pb_now->z) > 2.2) {
                land_sim->close();
                continue;
            }
            constexpr std::array<std::pair<double, double>, 7> gains{{
                {1.3, 14.0}, {1.4, 14.0}, {1.2, 14.0}, {1.5, 14.0}, {1.3, 12.0}, {1.0, 14.0}, {0.7, 12.0},
            }};
            for (const auto& [lag, kd] : gains) {
                auto br = land_sim->fork();
                btk::runtime::State cur = br->state();
                auto pbp = get_pb(cur);
                if (!pbp.has_value()) { br->close(); continue; }
                double prev_px = pbp->x, prev_pz = pbp->z;
                std::vector<int> keys;
                bool arrived = false;
                for (int step = 0; step < 1400; ++step) {
                    pbp = get_pb(cur);
                    const double along_prog = (cur.at.x - obj.pb_start.x) * dx + (cur.at.z - obj.pb_start.z) * dz;
                    if (!pbp.has_value() || along_prog >= obj.drop_s - 0.8) { arrived = true; break; }
                    if (cur.deaths > base_deaths || cur.at.y < pbp->y + 2.3) break;
                    const double vpx = pbp->x - prev_px, vpz = pbp->z - prev_pz;
                    prev_px = pbp->x; prev_pz = pbp->z;
                    const double err_a = ((cur.at.x - pbp->x) * (-dx) + (cur.at.z - pbp->z) * (-dz)) - lag;
                    const double vel_a = (cur.velocity.x - vpx) * (-dx) + (cur.velocity.z - vpz) * (-dz);
                    const double ua = err_a + kd * vel_a;
                    const double err_p = (cur.at.x - pbp->x) * px_dir.first + (cur.at.z - pbp->z) * px_dir.second;
                    const double vel_p = (cur.velocity.x - vpx) * px_dir.first + (cur.velocity.z - vpz) * px_dir.second;
                    const double up = err_p + 8.0 * vel_p;
                    int kmask = 0;
                    if (ua > 0.04) kmask |= k_fwd;
                    else if (ua < -0.04) kmask |= k_bwd;
                    if (up > 0.05) kmask |= k_neg_p;
                    else if (up < -0.05) kmask |= k_pos_p;
                    cur = br->run("step 1 " + std::to_string(kmask));
                    keys.push_back(kmask);
                }
                if (!arrived) { br->close(); continue; }
                const std::string exit_cmd = "steer 250 0 " + fmt_2f(obj.land_at.x) + "," + fmt_2f(obj.land_at.z) + ",,precision";
                cur = br->run(exit_cmd);
                if (cur.deaths == base_deaths && obj.reached(cur)) {
                    std::vector<std::string> cmds = prep_cmds;
                    cmds.push_back("step " + std::to_string(t_push) + " " + std::to_string(k_fwd));
                    for (int c = 0; c < coast; ++c) cmds.push_back("step 1 0");
                    for (int k : keys) cmds.push_back("step 1 " + std::to_string(k));
                    cmds.push_back(exit_cmd);
                    land_sim->close();
                    close_hover();
                    return std::make_pair(std::move(cmds), std::move(br));
                }
                br->close();
            }
            land_sim->close();
        }
    } catch (...) {
        close_hover();
        throw;
    }
    close_hover();
    return std::nullopt;
}

} // namespace btk::autoplay
