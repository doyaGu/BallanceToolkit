#include "btk/autoplay/solve.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <unordered_set>
#include <utility>
#include <vector>

namespace btk::autoplay {
namespace {

std::string fmt_2f(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.2f", v == 0.0 ? 0.0 : v);
    return std::string(buf);
}

bool has_rail(const Terrain& g, int32_t ci, int32_t cj, double h) noexcept {
    const RailNode rn{ci, cj, h};
    return std::find(g.rails.begin(), g.rails.end(), rn) != g.rails.end();
}

std::map<std::pair<int, int>, int> probe_key_axes(const std::shared_ptr<PoolSim>& sim) {
    using btk::runtime::kKeyDown;
    using btk::runtime::kKeyLeft;
    using btk::runtime::kKeyRight;
    using btk::runtime::kKeyUp;
    const std::map<std::pair<int, int>, int> def_map{
        {{0, -1}, kKeyUp}, {{0, 1}, kKeyDown}, {{1, 0}, kKeyLeft}, {{-1, 0}, kKeyRight},
    };
    const auto base_v = sim->state().velocity;
    btk::runtime::State st;
    {
        auto br = sim->fork();
        st = br->run("step 6 " + std::to_string(kKeyUp));
        br->close();
    }
    const double dvx = st.velocity.x - base_v.x;
    const double dvz = st.velocity.z - base_v.z;
    if (std::hypot(dvx, dvz) < 1e-3) return def_map;
    std::pair<int, int> u = (std::abs(dvz) >= std::abs(dvx))
        ? std::make_pair(0, dvz < 0.0 ? -1 : 1)
        : std::make_pair(dvx < 0.0 ? -1 : 1, 0);
    std::pair<int, int> d{-u.first, -u.second};

    btk::runtime::State st2;
    {
        auto br2 = sim->fork();
        st2 = br2->run("step 6 " + std::to_string(kKeyLeft));
        br2->close();
    }
    const double lvx = st2.velocity.x - base_v.x;
    const double lvz = st2.velocity.z - base_v.z;
    std::pair<int, int> l_dir = (std::abs(lvx) >= std::abs(lvz))
        ? std::make_pair(lvx > 0.0 ? 1 : -1, 0)
        : std::make_pair(0, lvz > 0.0 ? 1 : -1);
    if (l_dir == u || l_dir == d) return def_map;
    std::pair<int, int> r_dir{-l_dir.first, -l_dir.second};
    return {{u, kKeyUp}, {d, kKeyDown}, {l_dir, kKeyLeft}, {r_dir, kKeyRight}};
}

double det3(const double m[3][3]) noexcept {
    return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
           m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
           m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
}

double helix_runway_offset(
    const Terrain& ground,
    double ex, double ey, double ez,
    double tdx, double tdz, double tpx, double tpz) {
    if (ground.layers.cell_count() == 0) return 0.0;
    std::vector<double> mids;
    for (int s = 32; s < 368; s += 32) {
        const double bx = ex - s * tdx, bz = ez - s * tdz;
        std::vector<int> hit;
        for (int off = -14; off <= 14; ++off) {
            const int32_t ci = static_cast<int32_t>(std::floor((bx + off * tpx) / kCellSize));
            const int32_t cj = static_cast<int32_t>(std::floor((bz + off * tpz) / kCellSize));
            for (double h : ground.layers_at(ci, cj)) {
                if (h >= ey - 2.0) { hit.push_back(off); break; }
            }
        }
        if (hit.empty()) continue;
        std::vector<std::pair<int, int>> runs;
        int lo = hit[0], hi = hit[0];
        for (std::size_t i = 1; i < hit.size(); ++i) {
            if (hit[i] <= hi + 1) hi = hit[i];
            else { runs.emplace_back(lo, hi); lo = hi = hit[i]; }
        }
        runs.emplace_back(lo, hi);
        auto best = *std::min_element(runs.begin(), runs.end(), [](const auto& a, const auto& b) {
            auto score = [](const std::pair<int, int>& r) {
                return (r.first <= 0 && r.second >= 0) ? 0 : std::min(std::abs(r.first), std::abs(r.second));
            };
            return score(a) < score(b);
        });
        if (best.second - best.first <= 16) mids.push_back(0.5 * (best.first + best.second));
    }
    if (mids.empty()) return 0.0;
    std::sort(mids.begin(), mids.end());
    return mids[mids.size() / 2];
}

std::vector<std::tuple<double, double, double>> convoy_pockets(
    const Terrain& ground,
    double dx, double dz, double px, double pz,
    double track_lat, double lon_start, double lon_end,
    double enter_pad = 1.0, double exit_pad = 6.0, double qoff = 0.0) {
    const int i0 = static_cast<int>(std::floor(lon_start));
    const int i1 = static_cast<int>(std::ceil(lon_end));
    if (i1 <= i0) return {};
    const int c_lat = static_cast<int>(std::nearbyint(track_lat));
    std::vector<std::tuple<double, double, double>> out;
    for (int side : {-1, 1}) {
        const int q_lat = static_cast<int>(std::nearbyint(track_lat + side * 7.0));
        const double p_lat = track_lat + side * (6.65 + qoff);
        std::vector<int> run;
        for (int ilon = i0; ilon <= i1; ++ilon) {
            const int32_t cic = static_cast<int32_t>(std::nearbyint((ilon * dx + c_lat * px) / kCellSize));
            const int32_t cjc = static_cast<int32_t>(std::nearbyint((ilon * dz + c_lat * pz) / kCellSize));
            const int32_t cis = static_cast<int32_t>(std::nearbyint((ilon * dx + q_lat * px) / kCellSize));
            const int32_t cjs = static_cast<int32_t>(std::nearbyint((ilon * dz + q_lat * pz) / kCellSize));
            const auto hc = ground.layers_at(cic, cjc);
            const auto hs = ground.layers_at(cis, cjs);
            bool ok = false;
            if (!hc.empty() && !hs.empty()) {
                const double mc = *std::max_element(hc.begin(), hc.end());
                const double ms = *std::max_element(hs.begin(), hs.end());
                ok = std::abs(ms - mc) <= 3.5;
            }
            if (ok) {
                run.push_back(ilon);
            } else {
                if (run.size() >= 22) {
                    out.emplace_back(static_cast<double>(run.front()) - enter_pad,
                                     static_cast<double>(run.back()) - exit_pad, p_lat);
                }
                run.clear();
            }
        }
        if (run.size() >= 22) {
            out.emplace_back(static_cast<double>(run.front()) - enter_pad,
                             static_cast<double>(run.back()) - exit_pad, p_lat);
        }
    }
    std::sort(out.begin(), out.end());
    return out;
}

} // namespace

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

// ---------------------------------------------------------------------------
// 2. ClimbHelix (Level 13 vertical spiral rail tower)
// ---------------------------------------------------------------------------

std::vector<ClimbHelix> Solver::helices(int sector, const btk::runtime::State& start, const Ways& ways) {
    const auto& g = ways.ground;
    std::vector<Cell> deep;
    for (std::size_t col = 0; col < g.layers.cell_count(); ++col) {
        if (g.layers.offsets[col + 1] - g.layers.offsets[col] >= 6) {
            deep.push_back(unpack_cell(g.layers.cell_keys[col]));
        }
    }
    if (deep.size() < 12) return {};
    const auto goal = ground().marks.at(goals()[static_cast<std::size_t>(sector - 1)]);
    std::set<Cell> seen;
    std::vector<ClimbHelix> found;

    for (const auto& seed : deep) {
        if (seen.count(seed)) continue;
        std::vector<Cell> comp;
        std::vector<Cell> st{seed};
        seen.insert(seed);
        while (!st.empty()) {
            const Cell u = st.back(); st.pop_back();
            comp.push_back(u);
            for (const auto& v : deep) {
                if (!seen.count(v) && std::abs(u.i - v.i) <= 10 && std::abs(u.j - v.j) <= 10) {
                    seen.insert(v);
                    st.push_back(v);
                }
            }
        }
        if (comp.size() < 12) continue;

        std::vector<double> dhs;
        std::size_t max_n = 0;
        std::vector<double> all_y;
        for (const auto& c : comp) {
            const auto hs = g.layers_at(c.i, c.j);
            max_n = std::max(max_n, hs.size());
            for (double h : hs) all_y.push_back(h);
            for (std::size_t k = 0; k + 1 < hs.size(); ++k) {
                const double d = hs[k + 1] - hs[k];
                if (d >= 1.5 && d <= 12.0) dhs.push_back(d);
            }
        }
        if (dhs.size() < 20) continue;
        std::sort(dhs.begin(), dhs.end());
        const double pitch = dhs[dhs.size() / 2];
        if (pitch < 2.0 || pitch > 10.0) continue;
        std::size_t near_pitch = 0;
        for (double d : dhs) if (std::abs(d - pitch) <= 0.75) ++near_pitch;
        if (static_cast<double>(near_pitch) < 0.6 * static_cast<double>(dhs.size())) continue;

        std::vector<Cell> core;
        const std::size_t thresh = std::max<std::size_t>(6, max_n > 3 ? max_n - 3 : 0);
        for (const auto& c : comp) if (g.layers_at(c.i, c.j).size() >= thresh) core.push_back(c);
        if (core.empty()) core = comp;

        double cx = 0.0, cz = 0.0;
        for (const auto& c : core) { cx += c.i + 0.5; cz += c.j + 0.5; }
        cx /= static_cast<double>(core.size());
        cz /= static_cast<double>(core.size());

        if (core.size() >= 6) {
            double ata[3][3] = {};
            double atb[3] = {};
            for (const auto& c : core) {
                const double x = (c.i + 0.5) - cx, z = (c.j + 0.5) - cz;
                const double row[3] = {2.0 * x, 2.0 * z, 1.0};
                const double bv = x * x + z * z;
                for (int r = 0; r < 3; ++r) {
                    atb[r] += row[r] * bv;
                    for (int k = 0; k < 3; ++k) ata[r][k] += row[r] * row[k];
                }
            }
            const double d = det3(ata);
            if (std::abs(d) > 1e-6) {
                double m0[3][3], m1[3][3];
                for (int r = 0; r < 3; ++r) {
                    for (int k = 0; k < 3; ++k) {
                        m0[r][k] = (k == 0) ? atb[r] : ata[r][k];
                        m1[r][k] = (k == 1) ? atb[r] : ata[r][k];
                    }
                }
                const double dxc = det3(m0) / d, dzc = det3(m1) / d;
                if (std::hypot(dxc, dzc) <= 3.0) { cx += dxc; cz += dzc; }
            }
        }

        std::vector<double> radii;
        radii.reserve(comp.size());
        for (const auto& c : comp) radii.push_back(std::hypot(c.i + 0.5 - cx, c.j + 0.5 - cz));
        std::sort(radii.begin(), radii.end());
        const double radius = radii[radii.size() / 2];
        if (radius < 2.5 || radius > 12.0) continue;
        std::size_t near_r = 0;
        for (double r : radii) if (std::abs(r - radius) <= 2.2) ++near_r;
        if (static_cast<double>(near_r) < 0.75 * static_cast<double>(radii.size())) continue;

        std::sort(all_y.begin(), all_y.end());
        const double y_bot = all_y.front(), y_top = all_y.back();
        if (y_top - y_bot < 4.0 * pitch) continue;
        if (goal.y < y_top - 3.0 * pitch || std::hypot(goal.x - cx, goal.z - cz) > 120.0) continue;

        const double y_mid = 0.5 * (y_bot + y_top);
        std::vector<std::pair<double, std::vector<double>>> ring_pts;
        for (const auto& c : comp) {
            std::vector<double> hs;
            for (double h : g.layers_at(c.i, c.j)) if (std::abs(h - y_mid) <= 1.2 * pitch) hs.push_back(h);
            if (!hs.empty()) ring_pts.emplace_back(std::atan2(c.j + 0.5 - cz, c.i + 0.5 - cx), std::move(hs));
        }
        double votes = 0.0;
        constexpr double kPi = 3.14159265358979323846;
        for (std::size_t ia = 0; ia < ring_pts.size(); ++ia) {
            for (std::size_t ib = ia + 1; ib < ring_pts.size(); ++ib) {
                double da = std::fmod(ring_pts[ib].first - ring_pts[ia].first + kPi, 2.0 * kPi);
                if (da < 0.0) da += 2.0 * kPi;
                da -= kPi;
                if (std::abs(da) < 0.15 || std::abs(da) > 0.85) continue;
                std::optional<double> best_dh;
                for (double h1 : ring_pts[ia].second) {
                    for (double h2 : ring_pts[ib].second) {
                        const double dh = h2 - h1;
                        if (std::abs(dh) < 0.45 * pitch && (!best_dh.has_value() || std::abs(dh) < std::abs(*best_dh))) {
                            best_dh = dh;
                        }
                    }
                }
                if (best_dh.has_value() && std::abs(*best_dh) > 0.05) {
                    votes += (*best_dh * da > 0.0) ? 1.0 : -1.0;
                }
            }
        }
        if (std::abs(votes) < 5.0) continue;
        const double winding = (votes > 0.0) ? 1.0 : -1.0;

        struct BestEntry { double score; btk::core::Vec3d entry; std::pair<double, double> ring; };
        std::optional<BestEntry> best_entry;
        const int32_t ci0 = static_cast<int32_t>(std::floor(cx / kCellSize));
        const int32_t cj0 = static_cast<int32_t>(std::floor(cz / kCellSize));
        const int32_t span = static_cast<int32_t>(radius) + 22;
        for (int32_t ci = ci0 - span; ci <= ci0 + span; ++ci) {
            for (int32_t cj = cj0 - span; cj <= cj0 + span; ++cj) {
                const double px = (ci + 0.5) * kCellSize, pz = (cj + 0.5) * kCellSize;
                const double dist = std::hypot(px - cx, pz - cz);
                if (dist < radius + 6.0 || dist > radius + 22.0) continue;
                for (double h : g.layers_at(ci, cj)) {
                    if (has_rail(g, ci, cj, h) || h < y_bot - 4.0 || h > y_bot + 6.0) continue;
                    int open_cnt = 0;
                    for (int32_t di = -1; di <= 1; ++di) {
                        for (int32_t dj = -1; dj <= 1; ++dj) {
                            for (double hh : g.layers_at(ci + di, cj + dj)) {
                                if (!has_rail(g, ci + di, cj + dj, hh) && std::abs(hh - h) <= 1.0) { ++open_cnt; break; }
                            }
                        }
                    }
                    if (open_cnt < 5) continue;
                    const double base_ang = std::atan2(pz - cz, px - cx);
                    const double alpha = std::acos(std::clamp(radius / dist, -1.0, 1.0));
                    const double tang_ang = base_ang + winding * alpha;
                    const double rx = cx + radius * std::cos(tang_ang);
                    const double rz = cz + radius * std::sin(tang_ang);
                    const double seg_len = std::hypot(rx - px, rz - pz);
                    if (seg_len < 4.0) continue;
                    int rail_hits = 0;
                    const int steps_n = std::max(4, static_cast<int>(seg_len));
                    for (int k = 1; k < steps_n; ++k) {
                        const double t = static_cast<double>(k) / static_cast<double>(steps_n);
                        const int32_t si = static_cast<int32_t>(std::floor((px + t * (rx - px)) / kCellSize));
                        const int32_t sj = static_cast<int32_t>(std::floor((pz + t * (rz - pz)) / kCellSize));
                        bool hit_r = false;
                        for (int32_t di = -1; di <= 1 && !hit_r; ++di) {
                            for (int32_t dj = -1; dj <= 1 && !hit_r; ++dj) {
                                for (double hh : g.layers_at(si + di, sj + dj)) {
                                    if (has_rail(g, si + di, sj + dj, hh) && hh >= y_bot - 4.0 && hh <= y_bot + 6.0) {
                                        hit_r = true; break;
                                    }
                                }
                            }
                        }
                        if (hit_r) ++rail_hits;
                    }
                    const double sc = static_cast<double>(rail_hits) / static_cast<double>(steps_n);
                    if (sc < 0.35) continue;
                    const double key = sc * 100.0 - std::abs(dist - (radius + 11.0)) + 0.5 * open_cnt;
                    if (!best_entry.has_value() || key > best_entry->score) {
                        best_entry = BestEntry{key, {px, h, pz}, {rx, rz}};
                    }
                }
            }
        }
        if (!best_entry.has_value()) continue;
        btk::core::Vec3d entry_at = best_entry->entry;
        std::pair<double, double> ring_at = best_entry->ring;
        const double edx = ring_at.first - entry_at.x, edz = ring_at.second - entry_at.z;
        double elen = std::hypot(edx, edz); if (elen == 0.0) elen = 1.0;
        const double epx = -edz / elen, epz = edx / elen;
        std::vector<double> trough_offs;
        for (double frac : {0.25, 0.4, 0.55, 0.7, 0.85, 1.0}) {
            const double bx = entry_at.x + frac * edx, bz = entry_at.z + frac * edz;
            std::optional<std::pair<double, double>> low_pt;
            for (double off : {-3.0, -2.0, -1.0, 0.0, 1.0, 2.0, 3.0}) {
                const int32_t si = static_cast<int32_t>(std::floor((bx + off * epx) / kCellSize));
                const int32_t sj = static_cast<int32_t>(std::floor((bz + off * epz) / kCellSize));
                for (double h : g.layers_at(si, sj)) {
                    if (h >= y_bot - 4.0 && h <= y_bot + 4.0 && (!low_pt.has_value() || h < low_pt->first)) {
                        low_pt = {h, off};
                    }
                }
            }
            if (low_pt.has_value()) trough_offs.push_back(low_pt->second);
        }
        if (!trough_offs.empty()) {
            std::sort(trough_offs.begin(), trough_offs.end());
            const double med = trough_offs[trough_offs.size() / 2];
            entry_at.x += med * epx; entry_at.z += med * epz;
            ring_at.first += med * epx; ring_at.second += med * epz;
        }

        auto ways_sp = std::make_shared<Ways>(ways);
        Guide g_chk(ways_sp, goal);
        g_chk.start_from(entry_at, "Wood");
        bool has_unk = false;
        for (const auto& s : g_chk.steps(entry_at, "Wood", std::numeric_limits<double>::infinity())) {
            if (ways_sp->kinds[s.kind_id].tag == StepTag::Unknown) { has_unk = true; break; }
        }
        if (!has_unk) continue;
        const std::string mat = pick_heavy_ball(ways_sp, start, entry_at, -40.0).value_or("Wood");
        double ex_dx = goal.x - cx, ex_dz = goal.z - cz;
        double ex_len = std::hypot(ex_dx, ex_dz); if (ex_len == 0.0) ex_len = 1.0;
        const double ex_ux = ex_dx / ex_len, ex_uz = ex_dz / ex_len;
        const double tang_ex = std::atan2(ex_uz, ex_ux) - winding * (0.5 * kPi);
        const double sxe = cx + radius * std::cos(tang_ex), sze = cz + radius * std::sin(tang_ex);
        const double m1x = sxe + ex_ux * std::max(10.0, ex_len * 0.45);
        const double m1z = sze + ex_uz * std::max(10.0, ex_len * 0.45);
        ClimbHelix hx;
        hx.part = "Helix_" + std::to_string(static_cast<int>(std::nearbyint(cx))) + "_" +
                  std::to_string(static_cast<int>(std::nearbyint(cz)));
        hx.center = {cx, cz};
        hx.radius = radius;
        hx.pitch = pitch;
        hx.winding = winding;
        hx.entry_at = entry_at;
        hx.ring_at = ring_at;
        hx.exit_y = std::min(y_top, goal.y + 0.5);
        hx.exit_path = {
            {std::nearbyint(m1x * 100.0) / 100.0, std::nearbyint(m1z * 100.0) / 100.0},
            {std::nearbyint(goal.x * 100.0) / 100.0, std::nearbyint(goal.z * 100.0) / 100.0},
        };
        hx.material_kind = mat;
        found.push_back(std::move(hx));
    }
    return found;
}

std::optional<std::pair<std::vector<std::string>, std::shared_ptr<PoolSim>>> Solver::run_helix(
    const ClimbHelix& obj, const std::shared_ptr<PoolSim>& entry) {
    if (obj.exit_path.empty()) return std::nullopt;
    const double cx = obj.center.first, cz = obj.center.second;
    const double rx = obj.ring_at.first, rz = obj.ring_at.second;
    const double ex = obj.entry_at.x, ey = obj.entry_at.y, ez = obj.entry_at.z;
    const int base_deaths = entry->state().deaths;
    const double y_floor = std::min(ey, entry->state().at.y) - 10.0;
    std::string exit_pts;
    for (std::size_t i = 0; i < obj.exit_path.size(); ++i) {
        if (i > 0) exit_pts += ";";
        exit_pts += fmt_2f(obj.exit_path[i].first) + "," + fmt_2f(obj.exit_path[i].second);
    }
    const double gx = obj.exit_path.back().first, gz = obj.exit_path.back().second;
    const double mid_x = 0.25 * ex + 0.75 * rx, mid_z = 0.25 * ez + 0.75 * rz;
    double elen = std::hypot(rx - ex, rz - ez); if (elen == 0.0) elen = 1.0;
    const double epx = -(rz - ez) / elen, epz = (rx - ex) / elen;
    const int max_frames = std::max(600, static_cast<int>(100.0 * std::max(1.0, obj.exit_y - ey) / std::max(1.0, obj.pitch)) + 400);

    constexpr std::array<std::pair<double, double>, 5> tries_cfg{{
        {0.9, 0.0}, {0.9, -0.6}, {0.9, 0.6}, {1.05, 0.0}, {0.75, 0.0},
    }};
    for (const auto& [lead, in_off] : tries_cfg) {
        auto br = entry->fork();
        bool keep_br = false;
        try {
            std::vector<std::string> cmds;
            if (std::hypot(br->state().at.x - ex, br->state().at.z - ez) > 5.0) {
                std::string pre = "steer 240 0 " + fmt_2f(ex) + "," + fmt_2f(ez) + ",,precision";
                const auto& pst = br->run(pre);
                if (pst.deaths > base_deaths || pst.at.y < y_floor) { br->close(); continue; }
                cmds.push_back(std::move(pre));
            }
            std::string in_cmd = "steer 220 1 " + fmt_2f(mid_x + in_off * epx) + "," +
                fmt_2f(mid_z + in_off * epz) + ";" + fmt_2f(rx + in_off * epx) + "," +
                fmt_2f(rz + in_off * epz) + ",,precision";
            btk::runtime::State st = br->run(in_cmd);
            if (st.deaths > base_deaths || st.at.y < y_floor) { br->close(); continue; }
            cmds.push_back(std::move(in_cmd));
            const double out_r = obj.radius + 5.0;

            for (int step_i = 0; step_i < max_frames; ++step_i) {
                const double ang = std::atan2(st.at.z - cz, st.at.x - cx) + obj.winding * lead;
                const double tx = cx + out_r * std::cos(ang), tz = cz + out_r * std::sin(ang);
                std::string cmd = "steer 12 1 " + fmt_2f(tx) + "," + fmt_2f(tz) + ",,rush";
                st = br->run(cmd);
                cmds.push_back(std::move(cmd));
                if (st.deaths > base_deaths || st.at.y < y_floor) break;
                if (st.finished) { keep_br = true; return std::make_pair(std::move(cmds), std::move(br)); }
                if (step_i > 200 && st.at.y < ey - 2.0) break;
                if (st.at.y >= obj.exit_y - 2.5 && step_i % 6 == 0) {
                    const double cur_a = std::atan2(st.at.z - cz, st.at.x - cx);
                    const double tan_x = -obj.winding * std::sin(cur_a);
                    const double tan_z = obj.winding * std::cos(cur_a);
                    const double to_x = gx - st.at.x, to_z = gz - st.at.z;
                    double to_n = std::hypot(to_x, to_z); if (to_n == 0.0) to_n = 1.0;
                    if ((tan_x * to_x + tan_z * to_z) / to_n > 0.65) {
                        const double mx = 0.5 * (st.at.x + gx), mz = 0.5 * (st.at.z + gz);
                        const std::array<std::string, 2> ec_list = {
                            "steer 500 0 " + fmt_2f(st.at.x + 12.0 * tan_x) + "," + fmt_2f(st.at.z + 12.0 * tan_z) +
                                ";" + fmt_2f(mx) + "," + fmt_2f(mz) + ";" + fmt_2f(gx) + "," + fmt_2f(gz) + ",,precision",
                            "steer 500 0 " + exit_pts + ",,precision",
                        };
                        for (const auto& e_cmd : ec_list) {
                            auto probe = br->fork();
                            const auto& res = probe->run(e_cmd);
                            if (res.deaths == base_deaths && obj.reached(res)) {
                                cmds.push_back(e_cmd);
                                br->close();
                                return std::make_pair(std::move(cmds), std::move(probe));
                            }
                            probe->close();
                        }
                    }
                }
            }
            if (!keep_br) br->close();
        } catch (...) {
            if (!keep_br) br->close();
            throw;
        }
    }
    return std::nullopt;
}

std::unique_ptr<Attempt> Solver::finish_via_helix(
    int sector,
    const btk::runtime::State& there,
    const std::shared_ptr<PoolSim>& sim,
    std::vector<std::unique_ptr<Seeker>>& seekers,
    const std::vector<ClimbHelix>& helices_list,
    int tries,
    std::unordered_set<SeekNode*>& tried) {
    int spent = 0;
    for (const auto& sk : seekers) spent += sk->tries;
    const auto& trs = trafos();
    for (const auto& hx : helices_list) {
        const double ex = hx.entry_at.x, ey = hx.entry_at.y, ez = hx.entry_at.z;
        const double tvx = hx.ring_at.first - ex, tvz = hx.ring_at.second - ez;
        double tdx = 0.0, tdz = 0.0;
        if (std::abs(tvx) >= std::abs(tvz)) tdx = (tvx >= 0.0) ? 1.0 : -1.0;
        else tdz = (tvz >= 0.0) ? 1.0 : -1.0;
        const double tpx = -tdz, tpz = tdx;
        const std::string prefix = "P_Trafo_" + hx.material_kind;
        std::optional<btk::core::Vec3d> entry_trafo;
        double best_td = 24.01;
        for (const auto& [name, at] : trs) {
            if (name.starts_with(prefix) && std::abs(at.y - ey) <= 6.0) {
                const double d = std::hypot(at.x - ex, at.z - ez);
                if (d < best_td) { best_td = d; entry_trafo = at; }
            }
        }
        const bool allow_any = entry_trafo.has_value();
        const double mid_off = helix_runway_offset(ground(), ex, ey, ez, tdx, tdz, tpx, tpz);
        const double mid_x = ex + mid_off * tpx, mid_z = ez + mid_off * tpz;
        auto across = [&](btk::core::Vec3d p) { return (p.x - mid_x) * tpx + (p.z - mid_z) * tpz; };
        auto along = [&](btk::core::Vec3d p) { return (p.x - ex) * tdx + (p.z - ez) * tdz; };

        std::vector<SeekNode*> near_cands, runway_pool;
        for (const auto& sk : seekers) {
            for (const auto& [_, node] : sk->nodes()) {
                if (tried.count(node)) continue;
                if (!allow_any && node->state.ball != hx.material_kind) continue;
                if (std::abs(node->state.at.y - ey) <= 8.0 &&
                    std::hypot(node->state.at.x - ex, node->state.at.z - ez) <= 28.0) {
                    near_cands.push_back(node);
                }
                const double al = -along(node->state.at);
                if (node->state.at.y >= ey + 15.0 && std::abs(across(node->state.at)) <= 14.0 &&
                    al > 24.0 && al <= 480.0) {
                    runway_pool.push_back(node);
                }
            }
        }
        std::sort(near_cands.begin(), near_cands.end(), [&](const SeekNode* a, const SeekNode* b) {
            return std::make_tuple(a->sim == nullptr, a->state.ball != hx.material_kind,
                                   std::hypot(a->state.at.x - ex, a->state.at.z - ez), a->state.frame) <
                   std::make_tuple(b->sim == nullptr, b->state.ball != hx.material_kind,
                                   std::hypot(b->state.at.x - ex, b->state.at.z - ez), b->state.frame);
        });
        auto by_high = runway_pool;
        std::sort(by_high.begin(), by_high.end(), [&](const SeekNode* a, const SeekNode* b) {
            return std::make_tuple(a->sim == nullptr, -a->state.at.y, std::abs(across(a->state.at))) <
                   std::make_tuple(b->sim == nullptr, -b->state.at.y, std::abs(across(b->state.at)));
        });
        auto by_near = runway_pool;
        std::sort(by_near.begin(), by_near.end(), [&](const SeekNode* a, const SeekNode* b) {
            return std::make_tuple(a->sim == nullptr, -along(a->state.at), std::abs(across(a->state.at))) <
                   std::make_tuple(b->sim == nullptr, -along(b->state.at), std::abs(across(b->state.at)));
        });

        std::vector<std::pair<SeekNode*, bool>> cands;
        for (std::size_t i = 0; i < std::min<std::size_t>(6, near_cands.size()); ++i) cands.emplace_back(near_cands[i], false);
        std::unordered_set<SeekNode*> seen_rw;
        for (std::size_t i = 0; i < std::min<std::size_t>(4, by_high.size()); ++i) {
            if (seen_rw.insert(by_high[i]).second) cands.emplace_back(by_high[i], true);
        }
        for (std::size_t i = 0; i < std::min<std::size_t>(4, by_near.size()); ++i) {
            if (seen_rw.insert(by_near[i]).second) cands.emplace_back(by_near[i], true);
        }

        for (const auto& [node, is_runway] : cands) {
            tried.insert(node);
            auto ncmds = node_commands(node);
            auto nlbls = node_labels(node);
            auto hsim = node->sim ? node->sim->fork() : sim->fork();
            bool keep_h = false;
            try {
                if (!node->sim) {
                    for (const auto& c : ncmds) {
                        if (hsim->run(c).deaths > sim->state().deaths) break;
                    }
                    if (hsim->state().deaths > sim->state().deaths ||
                        (!allow_any && hsim->state().ball != hx.material_kind)) {
                        hsim->close(); continue;
                    }
                }
                std::vector<std::string> extra_pre;
                if (is_runway) {
                    const double dist_along = -along(hsim->state().at);
                    const double off_now = across(hsim->state().at);
                    std::string rush;
                    if (std::abs(off_now) > 2.5) {
                        const double ahead = std::min(40.0, 0.35 * dist_along);
                        rush = "steer 990 0 " + fmt_2f(mid_x - (dist_along - ahead) * tdx) + "," +
                            fmt_2f(mid_z - (dist_along - ahead) * tdz) + ",,rush;" +
                            fmt_2f(mid_x) + "," + fmt_2f(mid_z) + ",,rush";
                    } else {
                        rush = "steer 990 0 " + fmt_2f(mid_x) + "," + fmt_2f(mid_z) + ",,rush";
                    }
                    btk::runtime::State ps = hsim->run(rush);
                    extra_pre.push_back(std::move(rush));
                    if (ps.deaths == sim->state().deaths && ps.speed() > 0.2 && ps.at.y >= ey - 8.0 &&
                        std::abs(across(ps.at)) <= 12.0 && -along(ps.at) > 28.0 && -along(ps.at) <= 180.0) {
                        std::string rush2 = "steer 600 0 " + fmt_2f(mid_x) + "," + fmt_2f(mid_z) + ",,rush";
                        ps = hsim->run(rush2);
                        extra_pre.push_back(std::move(rush2));
                    }
                    if (ps.deaths > sim->state().deaths || (!allow_any && ps.ball != hx.material_kind) ||
                        std::abs(ps.at.y - ey) > 10.0 || std::hypot(ps.at.x - ex, ps.at.z - ez) > 32.0) {
                        hsim->close(); continue;
                    }
                    for (int w = 0; w < 8; ++w) {
                        const bool in_tr = entry_trafo.has_value() && ps.ball != hx.material_kind &&
                            std::hypot(ps.at.x - entry_trafo->x, ps.at.z - entry_trafo->z) <= 4.0;
                        if ((ps.speed() <= 0.25 && !in_tr) || ps.deaths > sim->state().deaths) break;
                        ps = hsim->run("step 30 0");
                        extra_pre.push_back("step 30 0");
                    }
                }
                btk::runtime::State ps = hsim->state();
                if (ps.deaths > sim->state().deaths) { hsim->close(); continue; }
                if (ps.ball != hx.material_kind && entry_trafo.has_value()) {
                    if (std::hypot(ps.at.x - entry_trafo->x, ps.at.z - entry_trafo->z) > 2.5) {
                        std::string tcmd = "steer 240 0 " + fmt_2f(entry_trafo->x) + "," + fmt_2f(entry_trafo->z) + ",,precision";
                        ps = hsim->run(tcmd);
                        extra_pre.push_back(std::move(tcmd));
                    }
                    for (int w = 0; w < 8; ++w) {
                        if (ps.ball == hx.material_kind || ps.deaths > sim->state().deaths) break;
                        ps = hsim->run("step 30 0");
                        extra_pre.push_back("step 30 0");
                    }
                }
                if (ps.deaths > sim->state().deaths || ps.ball != hx.material_kind) { hsim->close(); continue; }
                if (std::hypot(ps.at.x - ex, ps.at.z - ez) > 5.0) {
                    std::string pre = "steer 240 0 " + fmt_2f(ex) + "," + fmt_2f(ez) + ",,precision";
                    ps = hsim->run(pre);
                    if (ps.deaths > sim->state().deaths || ps.ball != hx.material_kind) { hsim->close(); continue; }
                    extra_pre.push_back(std::move(pre));
                }
                auto res = run_helix(hx, hsim);
                if (!res.has_value()) { hsim->close(); continue; }
                hsim->close();
                hsim = std::move(res->second);
                auto all_cmds = std::move(ncmds);
                all_cmds.insert(all_cmds.end(), extra_pre.begin(), extra_pre.end());
                all_cmds.insert(all_cmds.end(), res->first.begin(), res->first.end());
                auto all_lbls = std::move(nlbls);
                all_lbls.push_back("helix " + hx.part);
                log_msg("  " + hx.part + " climbed from frame " + std::to_string(node->state.frame) +
                        " to " + std::to_string(hsim->state().frame) + "; " +
                        std::to_string(res->first.size()) + " steps");
                auto att = std::make_unique<Attempt>();
                att->seeker = make_seeker(sector, there, hsim, 0);
                att->approach = std::move(all_cmds);
                att->approach_labels = std::move(all_lbls);
                att->entry = hsim;
                att->prior_tries = spent;
                keep_h = true;
                auto* rn = att->seeker->root();
                if (rn->state.checkpoints > sim->state().checkpoints || rn->state.finished) {
                    att->goal = rn;
                } else {
                    att->goal = att->seeker->seek(std::max(1, std::min(tries, kRetryTries)));
                }
                if (att->goal != nullptr) return att;
                att->close();
            } catch (...) {
                if (!keep_h) hsim->close();
                throw;
            }
        }
    }
    return nullptr;
}

// ---------------------------------------------------------------------------
// 3. RideRaft (Level 11/12 4-ball convoy saddle)
// ---------------------------------------------------------------------------

std::vector<RideRaft> Solver::rafts(
    int sector, const btk::runtime::State& there, const btk::runtime::State& start, const Ways& ways) {
    const auto& bodies = there.bodies();
    if (!bodies.has_value()) return {};
    std::vector<std::pair<int, btk::core::Vec3d>> balls;
    for (const auto& [b, bs] : *bodies) {
        if (bs.name.starts_with("P_Ball_")) balls.emplace_back(b, bs.position);
    }
    if (balls.size() < 4) return {};
    const auto goal = ground().marks.at(goals()[static_cast<std::size_t>(sector - 1)]);
    const double gdx = goal.x - start.at.x, gdz = goal.z - start.at.z;
    const double gnorm = std::hypot(gdx, gdz);
    if (gnorm < 40.0) return {};
    const double ugx = gdx / gnorm, ugz = gdz / gnorm;

    double ax_sum = 0.0, az_sum = 0.0;
    int pair_hits = 0;
    for (std::size_t i = 0; i < balls.size(); ++i) {
        for (std::size_t j = i + 1; j < balls.size(); ++j) {
            const auto& pa = balls[i].second;
            const auto& pb = balls[j].second;
            if (std::abs(pa.y - pb.y) > 0.8) continue;
            const double vx = pb.x - pa.x, vz = pb.z - pa.z;
            const double dist = std::hypot(vx, vz);
            if (dist < 3.4 || dist > 4.6) continue;
            const double ux = vx / dist, uz = vz / dist;
            const double dot = ux * ugx + uz * ugz;
            if (std::abs(dot) >= 0.8) {
                const double s = (dot > 0.0) ? 1.0 : -1.0;
                ax_sum += s * ux; az_sum += s * uz; ++pair_hits;
            }
        }
    }
    if (pair_hits < 2) return {};
    const double anorm = std::hypot(ax_sum, az_sum);
    if (anorm < 1e-6) return {};
    const double dx = ax_sum / anorm, dz = az_sum / anorm;
    const double px = -dz, pz = dx;

    struct LaneItem { double lon; double lat; int body; btk::core::Vec3d pos; };
    std::vector<std::pair<double, std::vector<LaneItem>>> lanes;
    for (const auto& [b, pos] : balls) {
        const double lon = pos.x * dx + pos.z * dz, lat = pos.x * px + pos.z * pz;
        bool placed = false;
        for (auto& [llat, items] : lanes) {
            if (std::abs(lat - llat) <= 0.65) {
                items.push_back({lon, lat, b, pos});
                double s = 0.0; for (const auto& it : items) s += it.lat;
                llat = s / static_cast<double>(items.size());
                placed = true; break;
            }
        }
        if (!placed) lanes.push_back({lat, {{lon, lat, b, pos}}});
    }

    struct TrainItem { double lon; int body; btk::core::Vec3d pos; };
    std::vector<std::pair<double, std::vector<TrainItem>>> trains;
    for (auto& [llat, items] : lanes) {
        std::sort(items.begin(), items.end(), [](const LaneItem& a, const LaneItem& b) { return a.lon < b.lon; });
        std::vector<TrainItem> run;
        for (const auto& it : items) {
            if (!run.empty() && ((it.lon - run.back().lon < 3.4 || it.lon - run.back().lon > 4.6) ||
                                 std::abs(it.pos.y - run.back().pos.y) > 0.8)) {
                if (run.size() >= 2) trains.emplace_back(llat, run);
                run.clear();
            }
            run.push_back({it.lon, it.body, it.pos});
        }
        if (run.size() >= 2) trains.emplace_back(llat, std::move(run));
    }
    if (trains.size() < 2) return {};

    struct CandPair { double sep; std::size_t i; std::size_t j; std::array<int, 4> quad; double mlon; double mlat; double my; };
    std::vector<CandPair> cand_pairs;
    for (std::size_t i = 0; i < trains.size(); ++i) {
        for (std::size_t j = i + 1; j < trains.size(); ++j) {
            const double sep = std::abs(trains[i].first - trains[j].first);
            if (sep < 3.6 || sep > 5.0) continue;
            bool matched_pair = false;
            const auto& ta = trains[i].second;
            const auto& tb = trains[j].second;
            for (std::size_t ia = 0; ia + 1 < ta.size() && !matched_pair; ++ia) {
                for (std::size_t ib = 0; ib + 1 < tb.size(); ++ib) {
                    if (std::abs(ta[ia].lon - tb[ib].lon) <= 0.9 &&
                        std::abs(ta[ia + 1].lon - tb[ib + 1].lon) <= 0.9 &&
                        std::abs(ta[ia].pos.y - tb[ib].pos.y) <= 0.8) {
                        cand_pairs.push_back({
                            sep, i, j, {ta[ia].body, tb[ib].body, ta[ia + 1].body, tb[ib + 1].body},
                            0.5 * (ta[ia].lon + tb[ib].lon), 0.5 * (trains[i].first + trains[j].first),
                            0.5 * (ta[ia].pos.y + tb[ib].pos.y)});
                        matched_pair = true; break;
                    }
                }
            }
        }
    }
    std::sort(cand_pairs.begin(), cand_pairs.end(), [](const CandPair& a, const CandPair& b) { return a.sep < b.sep; });

    const double lon_start = start.at.x * dx + start.at.z * dz;
    const double lat_start = start.at.x * px + start.at.z * pz;
    const double lon_goal = goal.x * dx + goal.z * dz;
    const double goal_lat = goal.x * px + goal.z * pz;
    std::set<std::size_t> used;
    struct ConvoyRec { double mlon; double mlat; double my; std::array<int, 4> quad; };
    std::vector<ConvoyRec> convoys;
    for (const auto& cp : cand_pairs) {
        if (used.count(cp.i) || used.count(cp.j)) continue;
        if (cp.mlon >= lon_start - 10.0 && cp.mlon <= lon_goal - 20.0 && std::abs(cp.mlat - lat_start) <= 24.0) {
            used.insert(cp.i); used.insert(cp.j);
            convoys.push_back({cp.mlon, cp.mlat, cp.my, cp.quad});
        }
    }
    if (convoys.empty()) return {};
    std::sort(convoys.begin(), convoys.end(), [](const ConvoyRec& a, const ConvoyRec& b) { return a.mlon < b.mlon; });
    const double lon0 = convoys[0].mlon, lat0 = convoys[0].mlat, y0 = convoys[0].my;
    if (!(lon0 - lon_start > 0.0 && lon0 - lon_start <= 120.0 && std::abs(lat0 - lat_start) <= 12.0 && start.at.y >= y0 - 2.0)) {
        return {};
    }

    const auto& g = ways.ground;
    const double last_lon = convoys.back().mlon, last_lat = convoys.back().mlat;
    double cur_y = convoys.back().my;

    auto flat_spans = [&](double lon_s, double ref_y, int r_min, int r_max) {
        std::vector<std::tuple<double, double, int>> spans;
        std::vector<double> rlats, rys;
        for (int loff = r_min; loff <= r_max; ++loff) {
            const double lq = last_lat + loff;
            const int32_t ci = static_cast<int32_t>(std::floor((lon_s * dx + lq * px) / kCellSize));
            const int32_t cj = static_cast<int32_t>(std::floor((lon_s * dz + lq * pz) / kCellSize));
            const auto hs = g.layers_at(ci, cj);
            std::optional<double> h;
            if (!hs.empty()) {
                h = *std::min_element(hs.begin(), hs.end(), [&](double a, double b) {
                    return std::abs(a - ref_y) < std::abs(b - ref_y);
                });
            }
            const bool ok = h.has_value() && std::abs(*h - ref_y) <= 4.0 && !has_rail(g, ci, cj, *h) &&
                            (rys.empty() || std::abs(*h - rys.back()) <= 0.12);
            if (ok) { rlats.push_back(lq); rys.push_back(*h); }
            else {
                if (rlats.size() >= 5) {
                    double sy = 0.0; for (double y : rys) sy += y;
                    spans.emplace_back(0.5 * (rlats.front() + rlats.back()), sy / rys.size(), static_cast<int>(rlats.size()));
                }
                rlats.clear(); rys.clear();
            }
        }
        if (rlats.size() >= 5) {
            double sy = 0.0; for (double y : rys) sy += y;
            spans.emplace_back(0.5 * (rlats.front() + rlats.back()), sy / rys.size(), static_cast<int>(rlats.size()));
        }
        return spans;
    };

    std::optional<std::tuple<double, double, double>> full_deck;
    for (double step_lon = std::floor(last_lon) + 4.0; step_lon <= lon_goal; step_lon += 1.0) {
        const auto hs = g.layers_at(
            static_cast<int32_t>(std::floor((step_lon * dx + last_lat * px) / kCellSize)),
            static_cast<int32_t>(std::floor((step_lon * dz + last_lat * pz) / kCellSize)));
        if (!hs.empty()) {
            const double nh = *std::min_element(hs.begin(), hs.end(), [&](double a, double b) {
                return std::abs(a - cur_y) < std::abs(b - cur_y);
            });
            if (std::abs(nh - cur_y) <= 4.5) cur_y = nh;
        }
        if (step_lon > last_lon + 40.0) {
            auto sp_all = flat_spans(step_lon, cur_y, -8, 12);
            std::vector<std::tuple<double, double, int>> sp_ok;
            for (const auto& sp : sp_all) {
                if (std::get<2>(sp) >= 7 && std::abs(std::get<0>(sp) - last_lat) <= 5.5) sp_ok.push_back(sp);
            }
            if (!sp_ok.empty()) {
                auto best = *std::max_element(sp_ok.begin(), sp_ok.end(), [&](const auto& a, const auto& b) {
                    if (std::get<2>(a) != std::get<2>(b)) return std::get<2>(a) < std::get<2>(b);
                    return std::abs(std::get<0>(a) - goal_lat) > std::abs(std::get<0>(b) - goal_lat);
                });
                full_deck = {step_lon, std::get<0>(best), std::get<1>(best)};
                break;
            }
        }
    }
    if (!full_deck.has_value()) return {};
    auto [f_lon, f_lat, f_y] = *full_deck;
    auto beyond = flat_spans(f_lon + 6.0, f_y, -10, 14);
    if (!beyond.empty()) {
        auto best = *std::max_element(beyond.begin(), beyond.end(), [&](const auto& a, const auto& b) {
            if (std::get<2>(a) != std::get<2>(b)) return std::get<2>(a) < std::get<2>(b);
            return std::abs(std::get<0>(a) - goal_lat) > std::abs(std::get<0>(b) - goal_lat);
        });
        f_lat = std::get<0>(best); f_y = std::get<1>(best);
    }

    std::vector<std::pair<btk::core::Vec3d, double>> hurdle_fans;
    const auto& fvec = fans();
    if (!fvec.empty()) {
        struct OvRun { double s; double e; double lo; };
        std::vector<OvRun> ov_runs;
        for (int ilon = static_cast<int>(std::ceil(last_lon + 20.0)); ilon < static_cast<int>(std::floor(f_lon - 6.0)); ++ilon) {
            std::vector<double> col_h;
            for (int loff : {-2, 0, 2}) {
                const double lq = last_lat + loff;
                for (double h : g.layers_at(
                    static_cast<int32_t>(std::floor((ilon * dx + lq * px) / kCellSize)),
                    static_cast<int32_t>(std::floor((ilon * dz + lq * pz) / kCellSize)))) {
                    col_h.push_back(h);
                }
            }
            if (col_h.size() >= 2) {
                const double lo_h = *std::min_element(col_h.begin(), col_h.end());
                const double hi_h = *std::max_element(col_h.begin(), col_h.end());
                if (hi_h - lo_h >= 4.5 && hi_h - lo_h <= 10.0) {
                    if (!ov_runs.empty() && ilon - ov_runs.back().e <= 2.0) {
                        ov_runs.back().e = static_cast<double>(ilon);
                        ov_runs.back().lo = std::min(ov_runs.back().lo, lo_h);
                    } else {
                        ov_runs.push_back({static_cast<double>(ilon), static_cast<double>(ilon), lo_h});
                    }
                }
            }
        }
        std::set<std::size_t> used_fans;
        for (const auto& ov : ov_runs) {
            std::optional<std::tuple<double, std::size_t, btk::core::Vec3d>> best_f;
            for (std::size_t fi = 0; fi < fvec.size(); ++fi) {
                if (used_fans.count(fi)) continue;
                const auto& ff = fvec[fi];
                const double fx = 0.5 * (ff.low.x + ff.high.x), fz = 0.5 * (ff.low.z + ff.high.z);
                const double flon = fx * dx + fz * dz, flat = fx * px + fz * pz;
                const double gap = ov.s - flon;
                if (gap >= 10.0 && gap <= 32.0 && std::abs(flat - last_lat) >= 3.0 &&
                    std::abs(flat - last_lat) <= 12.0 && std::abs(ff.low.y - ov.lo) <= 8.0) {
                    if (!best_f.has_value() || gap < std::get<0>(*best_f)) {
                        best_f = {gap, fi, {fx, ff.low.y, fz}};
                    }
                }
            }
            if (best_f.has_value()) {
                used_fans.insert(std::get<1>(*best_f));
                hurdle_fans.emplace_back(std::get<2>(*best_f), ov.e);
            }
        }
    }

    double dock_lon = f_lon + 6.0, dock_lat = f_lat, dock_y = f_y;
    double exit_lon = f_lon - 10.0;
    if (hurdle_fans.empty()) {
        dock_lon = f_lon + 2.0;
        for (int pl = static_cast<int>(f_lon) - 16; pl < static_cast<int>(f_lon) - 4; pl += 2) {
            auto side = flat_spans(static_cast<double>(pl), f_y, -10, 12);
            std::vector<std::tuple<double, double, int>> near_s;
            for (const auto& sp : side) {
                const double d = std::abs(std::get<0>(sp) - last_lat);
                if (d >= 3.0 && d <= 10.0) near_s.push_back(sp);
            }
            if (!near_s.empty()) {
                auto best = *std::min_element(near_s.begin(), near_s.end(), [&](const auto& a, const auto& b) {
                    return std::abs(std::get<0>(a) - last_lat) < std::abs(std::get<0>(b) - last_lat);
                });
                dock_lon = static_cast<double>(pl) + 4.0;
                dock_lat = std::get<0>(best);
                dock_y = std::get<1>(best);
                break;
            }
        }
        exit_lon = std::min(dock_lon - 14.0, f_lon - 24.0);
    }

    RideRaft rr;
    rr.part = "Raft_" + std::to_string(static_cast<int>(std::nearbyint(lon0))) + "_" +
              std::to_string(static_cast<int>(std::nearbyint(lat0)));
    rr.axis = {dx, dz};
    rr.entry_at = start.at;
    for (const auto& c : convoys) rr.rafts.push_back(c.quad);
    rr.exit_lon = exit_lon;
    rr.dock_at = {dock_lon * dx + dock_lat * px, dock_y, dock_lon * dz + dock_lat * pz};
    rr.hurdle_fans = std::move(hurdle_fans);
    return {std::move(rr)};
}

std::optional<std::pair<std::vector<std::string>, std::shared_ptr<PoolSim>>> Solver::run_raft(
    const RideRaft& obj, const std::shared_ptr<PoolSim>& entry) {
    if (obj.rafts.empty()) return std::nullopt;
    const double dx = obj.axis.first, dz = obj.axis.second;
    const double px = -dz, pz = dx;
    const int base_deaths = entry->state().deaths;
    const double dock_lon = obj.dock_at.x * dx + obj.dock_at.z * dz;
    const double dock_lat = obj.dock_at.x * px + obj.dock_at.z * pz;
    const double beyond_x = (dock_lon + 16.0) * dx + dock_lat * px;
    const double beyond_z = (dock_lon + 16.0) * dz + dock_lat * pz;

    struct Cfg { int step_f; double lead; int launch_f; int boost_f; };
    const std::array<Cfg, 3> cfgs = obj.hurdle_fans.empty()
        ? std::array<Cfg, 3>{{{30, 0.0, 250, 0}, {20, 0.4, 250, 0}, {12, 0.6, 250, 110}}}
        : std::array<Cfg, 3>{{{10, 0.5, 250, 0}, {15, 0.4, 250, 0}, {20, 0.4, 250, 0}}};

    for (const auto& c : cfgs) {
        auto br = entry->fork();
        auto has_all = [&](const btk::runtime::State& s, const std::array<int, 4>& q) {
            if (!s.bodies().has_value()) return false;
            const auto& bm = *s.bodies();
            for (int b : q) if (!bm.count(b)) return false;
            return true;
        };
        if (!has_all(br->state(), obj.rafts[0])) { br->close(); continue; }
        const auto& bm0 = *br->state().bodies();
        const auto pra0 = bm0.at(obj.rafts[0][0]).position;
        const auto prb0 = bm0.at(obj.rafts[0][1]).position;
        const double lon0 = 0.5 * (pra0.x + prb0.x) * dx + 0.5 * (pra0.z + prb0.z) * dz;
        const double lat0 = 0.5 * (pra0.x + prb0.x) * px + 0.5 * (pra0.z + prb0.z) * pz;
        const double s1 = lon0 - 17.0, s2 = lon0 + 22.0;
        std::vector<std::string> cmds{
            "steer " + std::to_string(c.launch_f) + " 0 " +
            fmt_2f(s1 * dx + lat0 * px) + "," + fmt_2f(s1 * dz + lat0 * pz) + ";" +
            fmt_2f(s2 * dx + lat0 * px) + "," + fmt_2f(s2 * dz + lat0 * pz) + ",,rush"
        };
        btk::runtime::State st = br->run(cmds.back());
        if (st.deaths > base_deaths) { br->close(); continue; }
        if (c.boost_f > 0) {
            const double s3 = lon0 + 28.0;
            cmds.push_back("steer " + std::to_string(c.boost_f) + " 0 " +
                           fmt_2f(s3 * dx + lat0 * px) + "," + fmt_2f(s3 * dz + lat0 * pz) + ",,rush");
            st = br->run(cmds.back());
            if (st.deaths > base_deaths) { br->close(); continue; }
        }
        std::size_t r_idx = 0, hf_idx = 0;
        const int max_iters = std::max(200, 10500 / c.step_f);
        for (int it = 0; it < max_iters; ++it) {
            if (st.deaths > base_deaths) break;
            const double b_lon = st.at.x * dx + st.at.z * dz;
            const auto& cur = obj.rafts[r_idx];
            bool ready_exit = false;
            if (r_idx == obj.rafts.size() - 1) {
                if (b_lon >= obj.exit_lon || !has_all(st, cur)) ready_exit = true;
                else {
                    const auto& bm = *st.bodies();
                    const double rl = 0.5 * (bm.at(cur[0]).position.x + bm.at(cur[1]).position.x) * dx +
                                      0.5 * (bm.at(cur[0]).position.z + bm.at(cur[1]).position.z) * dz;
                    if (rl >= obj.exit_lon) ready_exit = true;
                }
            }
            if (ready_exit) {
                const std::array<std::array<std::string, 2>, 2> exit_opts{{
                    {"steer 220 0 " + fmt_2f(obj.dock_at.x) + "," + fmt_2f(obj.dock_at.z) + ",,rush",
                     "steer 220 0 " + fmt_2f(beyond_x) + "," + fmt_2f(beyond_z) + ",,precision"},
                    {"steer 260 0 " + fmt_2f(obj.dock_at.x) + "," + fmt_2f(obj.dock_at.z),
                     "steer 240 0 " + fmt_2f(beyond_x) + "," + fmt_2f(beyond_z)},
                }};
                for (const auto& ec : exit_opts) {
                    auto pr = br->fork();
                    btk::runtime::State ps = pr->state();
                    for (const auto& cmd_e : ec) {
                        ps = pr->run(cmd_e);
                        if (ps.deaths > base_deaths) break;
                    }
                    if (ps.deaths == base_deaths && obj.reached(ps)) {
                        cmds.push_back(ec[0]); cmds.push_back(ec[1]);
                        br->close();
                        return std::make_pair(std::move(cmds), std::move(pr));
                    }
                    pr->close();
                }
                break;
            }
            if (!has_all(st, cur)) break;
            const auto& bm = *st.bodies();
            const auto cra = bm.at(cur[0]).position, crb = bm.at(cur[1]).position, cfa = bm.at(cur[2]).position;
            const double c_lon = 0.5 * (cra.x + crb.x) * dx + 0.5 * (cra.z + crb.z) * dz;
            const double c_lat = 0.5 * (cra.x + crb.x) * px + 0.5 * (cra.z + crb.z) * pz;
            const double c_y = 0.5 * (cra.y + crb.y);

            if (r_idx == obj.rafts.size() - 1 && hf_idx < obj.hurdle_fans.size() && st.ball == "Paper") {
                const auto& [fan_pt, h_end] = obj.hurdle_fans[hf_idx];
                const double f_lon = fan_pt.x * dx + fan_pt.z * dz;
                if (c_lon >= f_lon - 2.0) {
                    ++hf_idx;
                    for (const char* suf : {",,rush", ",,precision"}) {
                        cmds.push_back("steer 65 0 " + fmt_2f(fan_pt.x) + "," + fmt_2f(fan_pt.z) + suf);
                        st = br->run(cmds.back());
                        if (st.deaths > base_deaths) break;
                    }
                    for (int h = 0; h < 40; ++h) {
                        if (st.deaths > base_deaths || !has_all(st, cur)) break;
                        const auto& ra = st.bodies()->at(cur[0]).position;
                        const auto& rb = st.bodies()->at(cur[1]).position;
                        if (0.5 * (ra.x + rb.x) * dx + 0.5 * (ra.z + rb.z) * dz >= h_end + 1.0) break;
                        cmds.push_back("steer 15 0 " + fmt_2f(fan_pt.x) + "," + fmt_2f(fan_pt.z));
                        st = br->run(cmds.back());
                    }
                    for (int h = 0; h < 30; ++h) {
                        if (st.deaths > base_deaths || !has_all(st, cur)) break;
                        const auto& ra = st.bodies()->at(cur[0]).position;
                        const auto& fa = st.bodies()->at(cur[2]).position;
                        const double fl = fa.x * dx + fa.z * dz + 0.8;
                        cmds.push_back("steer 15 0 " + fmt_2f(fl * dx + c_lat * px) + "," +
                                       fmt_2f(fl * dz + c_lat * pz) + ",,rush");
                        st = br->run(cmds.back());
                        const double bl = st.at.x * px + st.at.z * pz;
                        if (std::abs(bl - c_lat) < 1.2 && st.at.y - ra.y < 4.2) break;
                    }
                    continue;
                }
            }
            if (r_idx + 1 < obj.rafts.size()) {
                const auto& nxt = obj.rafts[r_idx + 1];
                if (has_all(st, nxt)) {
                    const auto nra = bm.at(nxt[0]).position, nrb = bm.at(nxt[1]).position, nfa = bm.at(nxt[2]).position;
                    const double n_lon = 0.5 * (nra.x + nrb.x) * dx + 0.5 * (nra.z + nrb.z) * dz;
                    const double n_y = 0.5 * (nra.y + nrb.y);
                    if (n_lon >= c_lon - 5.0 && std::abs(n_y - c_y) <= 1.8 && b_lon >= c_lon - 4.0) {
                        ++r_idx;
                        const double n_lat = 0.5 * (nra.x + nrb.x) * px + 0.5 * (nra.z + nrb.z) * pz;
                        const double nfl = nfa.x * dx + nfa.z * dz + 1.0;
                        cmds.push_back("steer 45 0 " + fmt_2f(nfl * dx + n_lat * px) + "," +
                                       fmt_2f(nfl * dz + n_lat * pz) + ",,rush");
                        st = br->run(cmds.back());
                        continue;
                    }
                }
            }
            const double t_lon = 0.5 * (cra.x + cfa.x) * dx + 0.5 * (cra.z + cfa.z) * dz + c.lead;
            cmds.push_back("steer " + std::to_string(c.step_f) + " 0 " +
                           fmt_2f(t_lon * dx + c_lat * px) + "," + fmt_2f(t_lon * dz + c_lat * pz));
            st = br->run(cmds.back());
        }
        br->close();
    }
    return std::nullopt;
}

// ---------------------------------------------------------------------------
// 4. EscortChute (Level 12 enclosed downward fan-chute piston puzzle)
// ---------------------------------------------------------------------------

std::vector<EscortChute> Solver::escort_chutes(
    int sector, const btk::runtime::State& there, const btk::runtime::State& start, const Ways& ways) {
    const auto& bodies = there.bodies();
    const auto& fvec = fans();
    if (!bodies.has_value() || fvec.empty()) return {};
    const auto& g = ways.ground;
    const auto goal = ground().marks.at(goals()[static_cast<std::size_t>(sector - 1)]);

    std::vector<std::tuple<int, std::string, btk::core::Vec3d>> all_balls;
    for (const auto& [b, bs] : *bodies) {
        if (bs.name.starts_with("P_Ball_")) all_balls.emplace_back(b, bs.name, bs.position);
    }
    std::vector<std::pair<int, btk::core::Vec3d>> stone_balls;
    for (const auto& [b, nm, pos] : all_balls) {
        if (nm.find("Stone") == std::string::npos) continue;
        bool isolated = true;
        for (const auto& [ob, _, op] : all_balls) {
            if (ob != b && std::hypot(op.x - pos.x, op.z - pos.z) <= 6.0) { isolated = false; break; }
        }
        if (isolated) stone_balls.emplace_back(b, pos);
    }
    if (stone_balls.empty()) return {};

    std::vector<btk::core::Vec3d> paper_trafos;
    for (const auto& [nm, pos] : ground().marks) {
        if (nm.starts_with("P_Trafo_Paper")) paper_trafos.push_back(pos);
    }
    if (paper_trafos.empty()) return {};

    auto is_down_chute = [&](const FanField& ff) {
        const double fx = 0.5 * (ff.low.x + ff.high.x), fz = 0.5 * (ff.low.z + ff.high.z);
        const int32_t ci = static_cast<int32_t>(std::floor(fx / kCellSize));
        const int32_t cj = static_cast<int32_t>(std::floor(fz / kCellSize));
        const auto hs = g.layers_at(ci, cj);
        if (hs.size() < 3) return false;
        bool mid = false;
        for (double h : hs) if (h > ff.low.y + 2.0 && h < ff.high.y - 2.0) { mid = true; break; }
        if (!mid) return false;
        for (int32_t di = -2; di <= 2; ++di) {
            for (int32_t dj = -2; dj <= 2; ++dj) {
                for (double h : g.layers_at(ci + di, cj + dj)) {
                    if (has_rail(g, ci + di, cj + dj, h) && h >= ff.low.y + 12.0) return true;
                }
            }
        }
        return false;
    };

    struct FanPt { double fx, fy, fz; bool is_chute; };
    std::vector<FanPt> fan_pts;
    for (const auto& ff : fvec) {
        fan_pts.push_back({0.5 * (ff.low.x + ff.high.x), ff.low.y, 0.5 * (ff.low.z + ff.high.z), is_down_chute(ff)});
    }
    bool any_chute = false;
    for (const auto& fp : fan_pts) if (fp.is_chute) { any_chute = true; break; }
    if (!any_chute) return {};

    std::vector<EscortChute> found;
    for (const auto& [pb, ppos] : stone_balls) {
        if (std::hypot(ppos.x - start.at.x, ppos.z - start.at.z) > 60.0 || std::abs(ppos.y - start.at.y) > 8.0) continue;
        std::optional<std::tuple<double, double, double, double, double, double>> best_first;
        for (const auto& fp : fan_pts) {
            if (!fp.is_chute || fp.fy >= ppos.y - 8.0) continue;
            const double vx = fp.fx - ppos.x, vz = fp.fz - ppos.z;
            double dx = 0.0, dz = 0.0;
            if (std::abs(vx) >= std::abs(vz)) dx = (vx > 0.0) ? 1.0 : -1.0;
            else dz = (vz > 0.0) ? 1.0 : -1.0;
            const double px = -dz, pz = dx;
            const double dlon = vx * dx + vz * dz, dlat = std::abs(vx * px + vz * pz);
            if (dlon >= 20.0 && dlon <= 130.0 && dlat <= 10.0) {
                if (!best_first.has_value() || dlon < std::get<0>(*best_first)) {
                    best_first = {dlon, fp.fx, fp.fy, fp.fz, dx, dz};
                }
            }
        }
        if (!best_first.has_value()) continue;
        const auto [_, f1x, f1y, f1z, dx, dz] = *best_first;
        const double px = -dz, pz = dx;
        const double lat_rail = f1x * px + f1z * pz;
        const double lon_f1 = f1x * dx + f1z * dz;
        const double lon_pb = ppos.x * dx + ppos.z * dz;

        std::optional<btk::core::Vec3d> trafo_at;
        double best_td = 60.01;
        for (const auto& tp : paper_trafos) {
            const double tlon = tp.x * dx + tp.z * dz;
            const double td = std::hypot(tp.x - f1x, tp.z - f1z);
            if (tlon >= lon_pb - 10.0 && tlon <= lon_f1 + 5.0 && td <= 60.0 &&
                tp.y >= ppos.y - 14.0 && tp.y <= start.at.y + 2.0 && td < best_td) {
                best_td = td; trafo_at = tp;
            }
        }
        if (!trafo_at.has_value()) continue;

        std::vector<std::pair<double, btk::core::Vec3d>> corr;
        for (const auto& fp : fan_pts) {
            if (!fp.is_chute) continue;
            const double flon = fp.fx * dx + fp.fz * dz, flat = fp.fx * px + fp.fz * pz;
            if (flon >= lon_f1 - 1.0 && std::abs(flat - lat_rail) <= 2.5 && fp.fy <= f1y + 1.0) {
                corr.emplace_back(flon, btk::core::Vec3d{fp.fx, fp.fy, fp.fz});
            }
        }
        std::sort(corr.begin(), corr.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
        std::vector<btk::core::Vec3d> chutes;
        for (const auto& [__, pt] : corr) chutes.push_back(pt);
        const double last_chute_lon = corr.back().first;
        const double last_chute_y = chutes.back().y;

        std::optional<EscortChuteRelay> relay_info;
        double cutout_end_lon = last_chute_lon + 220.0;
        std::vector<std::tuple<double, int, btk::core::Vec3d>> rcands;
        for (const auto& [rb, rp] : stone_balls) {
            if (rb == pb) continue;
            const double rlon = rp.x * dx + rp.z * dz;
            if (rlon > last_chute_lon + 40.0 && std::abs(rp.x * px + rp.z * pz - lat_rail) <= 2.5 &&
                rp.y <= last_chute_y + 4.0) {
                rcands.emplace_back(rlon, rb, rp);
            }
        }
        std::sort(rcands.begin(), rcands.end(), [](const auto& a, const auto& b) { return std::get<0>(a) < std::get<0>(b); });
        for (const auto& [rlon, rb, rpos] : rcands) {
            std::optional<btk::core::Vec3d> cradle_fan;
            double best_cd = 1e30;
            for (const auto& fp : fan_pts) {
                if (fp.is_chute) continue;
                const double flon = fp.fx * dx + fp.fz * dz;
                if (rlon - flon >= 1.5 && rlon - flon <= 12.0 &&
                    std::abs(fp.fx * px + fp.fz * pz - lat_rail) <= 2.5 && fp.fy < rpos.y - 2.0) {
                    const double cd = std::abs(flon - (rlon - 4.0));
                    if (cd < best_cd) { best_cd = cd; cradle_fan = {fp.fx, fp.fy, fp.fz}; }
                }
            }
            if (!cradle_fan.has_value()) continue;
            std::optional<btk::core::Vec3d> corner_fan;
            double best_cor = 1e30;
            for (const auto& fp : fan_pts) {
                if (fp.is_chute) continue;
                const double flon = fp.fx * dx + fp.fz * dz;
                if (flon - rlon >= 5.0 && flon - rlon <= 28.0 &&
                    std::abs(fp.fx * px + fp.fz * pz - lat_rail) <= 10.0 &&
                    std::abs(fp.fy - cradle_fan->y) <= 8.0) {
                    const double d = std::hypot(fp.fx - rpos.x, fp.fz - rpos.z);
                    if (d < best_cor) { best_cor = d; corner_fan = {fp.fx, fp.fy, fp.fz}; }
                }
            }
            if (!corner_fan.has_value()) continue;
            for (double sgn : {1.0, -1.0}) {
                const double rdx = sgn * px, rdz = sgn * pz;
                const double rpx = -rdz, rpz = rdx;
                const double c_rlon = corner_fan->x * rdx + corner_fan->z * rdz;
                const double c_rlat = corner_fan->x * rpx + corner_fan->z * rpz;
                std::optional<std::pair<double, btk::core::Vec3d>> rchute;
                for (const auto& fp : fan_pts) {
                    if (!fp.is_chute) continue;
                    const double flon = fp.fx * rdx + fp.fz * rdz;
                    if (flon > c_rlon + 20.0 && std::abs(fp.fx * rpx + fp.fz * rpz - c_rlat) <= 4.0 &&
                        fp.fy < corner_fan->y - 4.0) {
                        if (!rchute.has_value() || flon < rchute->first) {
                            rchute = {flon, {fp.fx, fp.fy, fp.fz}};
                        }
                    }
                }
                if (!rchute.has_value()) continue;
                const double rc_lon = rchute->first;
                const double rc_lat = rchute->second.x * rpx + rchute->second.z * rpz;
                std::optional<btk::core::Vec3d> exit_fan;
                double best_ef = 1e30;
                for (const auto& fp : fan_pts) {
                    if (fp.is_chute) continue;
                    const double flon = fp.fx * rdx + fp.fz * rdz;
                    if (flon - rc_lon >= 10.0 && flon - rc_lon <= 40.0 &&
                        std::abs(fp.fx * rpx + fp.fz * rpz - rc_lat) <= 3.0 &&
                        std::abs(fp.fy - rchute->second.y) <= 6.0 && flon - rc_lon < best_ef) {
                        best_ef = flon - rc_lon; exit_fan = {fp.fx, fp.fy, fp.fz};
                    }
                }
                relay_info = EscortChuteRelay{*cradle_fan, rb, *corner_fan, {rdx, rdz}, rchute->second, exit_fan};
                cutout_end_lon = rlon - 14.0;
                break;
            }
            if (relay_info.has_value()) break;
        }

        auto rail_ys = [&](double lq, int side_s, std::optional<double> ref_y) {
            std::vector<double> out;
            for (double d : {1.0, 1.5, 2.0, 2.5}) {
                const double lat_q = lat_rail + side_s * d;
                const int32_t ci = static_cast<int32_t>(std::floor((lq * dx + lat_q * px) / kCellSize));
                const int32_t cj = static_cast<int32_t>(std::floor((lq * dz + lat_q * pz) / kCellSize));
                for (double h : g.layers_at(ci, cj)) {
                    if (has_rail(g, ci, cj, h) && (!ref_y.has_value() || std::abs(h - *ref_y) <= 2.5)) {
                        out.push_back(h);
                    }
                }
            }
            return out;
        };
        auto has_floor_below = [&](double lq, double ry, int side_s) {
            for (double off : {1.0, 2.0, 3.0}) {
                const double lat_q = lat_rail + side_s * off;
                const int32_t ci = static_cast<int32_t>(std::floor((lq * dx + lat_q * px) / kCellSize));
                const int32_t cj = static_cast<int32_t>(std::floor((lq * dz + lat_q * pz) / kCellSize));
                for (double h : g.layers_at(ci, cj)) {
                    if (!has_rail(g, ci, cj, h) && ry - h >= 2.0 && ry - h <= 7.0) return true;
                }
            }
            return false;
        };

        std::vector<std::pair<int, int>> raw_cuts;
        std::optional<double> cur_ry;
        for (int ilon = static_cast<int>(std::ceil(last_chute_lon + 16.0)); ilon < static_cast<int>(std::floor(cutout_end_lon)); ++ilon) {
            auto yp = rail_ys(ilon, 1, cur_ry), ym = rail_ys(ilon, -1, cur_ry);
            if (!cur_ry.has_value()) {
                yp.erase(std::remove_if(yp.begin(), yp.end(), [&](double h) { return h > last_chute_y + 8.0; }), yp.end());
                ym.erase(std::remove_if(ym.begin(), ym.end(), [&](double h) { return h > last_chute_y + 8.0; }), ym.end());
            }
            if (!yp.empty() && !ym.empty()) {
                cur_ry = 0.5 * (*std::max_element(yp.begin(), yp.end()) + *std::max_element(ym.begin(), ym.end()));
                continue;
            }
            if (yp.empty() == ym.empty()) continue;
            const double ry = !yp.empty() ? *std::max_element(yp.begin(), yp.end()) : *std::max_element(ym.begin(), ym.end());
            const int missing = !yp.empty() ? -1 : 1;
            if (has_floor_below(ilon, ry, missing) &&
                !rail_ys(ilon - 3, 1, ry).empty() && !rail_ys(ilon - 3, -1, ry).empty() &&
                !rail_ys(ilon + 3, 1, ry).empty() && !rail_ys(ilon + 3, -1, ry).empty()) {
                raw_cuts.emplace_back(ilon, missing);
                cur_ry = ry;
            }
        }
        std::vector<std::tuple<double, double, int>> cutouts;
        std::vector<int> run_lons;
        int run_side = 0;
        for (const auto& [ilon, ss] : raw_cuts) {
            if (!run_lons.empty() && (ss != run_side || ilon - run_lons.back() > 2)) {
                cutouts.emplace_back(0.5 * (run_lons.front() + run_lons.back()), lat_rail, run_side);
                run_lons.clear();
            }
            run_lons.push_back(ilon); run_side = ss;
        }
        if (!run_lons.empty()) cutouts.emplace_back(0.5 * (run_lons.front() + run_lons.back()), lat_rail, run_side);

        const btk::core::Vec3d exit_at = relay_info.has_value()
            ? goal
            : btk::core::Vec3d{(last_chute_lon + 18.0) * dx + lat_rail * px, last_chute_y + 2.0,
                               (last_chute_lon + 18.0) * dz + lat_rail * pz};
        found.push_back(EscortChute{
            "Escort_" + std::to_string(static_cast<int>(std::nearbyint(f1x))) + "_" +
                std::to_string(static_cast<int>(std::nearbyint(f1z))),
            start.at, pb, {dx, dz}, *trafo_at, std::move(chutes), std::move(cutouts),
            std::move(relay_info), exit_at, std::string("Stone"),
        });
    }
    return found;
}

std::optional<std::pair<std::vector<std::string>, std::shared_ptr<PoolSim>>> Solver::run_escort(
    const EscortChute& obj, const std::shared_ptr<PoolSim>& entry) {
    if (obj.chutes.empty()) return std::nullopt;
    const double dx = obj.axis.first, dz = obj.axis.second;
    const double px = -dz, pz = dx;
    const int adx = static_cast<int>(std::nearbyint(dx)), adz = static_cast<int>(std::nearbyint(dz));
    const int apx = static_cast<int>(std::nearbyint(px)), apz = static_cast<int>(std::nearbyint(pz));
    const auto km = probe_key_axes(entry);
    auto fit = km.find({adx, adz});
    if (fit == km.end()) return std::nullopt;
    const int fwd_k = fit->second;
    const int base_deaths = entry->state().deaths, base_ck = entry->state().checkpoints;
    if (!entry->state().bodies().has_value() || !entry->state().bodies()->count(obj.piston)) return std::nullopt;
    const auto p0 = entry->state().bodies()->at(obj.piston).position;
    const double lon_p = p0.x * dx + p0.z * dz, lat_p = p0.x * px + p0.z * pz;
    const auto f1 = obj.chutes[0];
    const double lon_f1 = f1.x * dx + f1.z * dz, lat_rail = f1.x * px + f1.z * pz;
    const double lon_t = obj.trafo_at.x * dx + obj.trafo_at.z * dz, lat_t = obj.trafo_at.x * px + obj.trafo_at.z * pz;
    auto xy = [&](double lon_v, double lat_v) {
        return fmt_2f(lon_v * dx + lat_v * px) + "," + fmt_2f(lon_v * dz + lat_v * pz);
    };
    const double lat_diff = lat_p - lat_rail;
    const double sign_p = (lat_diff >= 0.0) ? 1.0 : -1.0;
    const std::vector<double> aims = (std::abs(lat_diff) > 1.0)
        ? std::vector<double>{1.9, 1.5, 2.3, 1.1}
        : std::vector<double>{0.0, 0.5, -0.5};

    for (double aim_off : aims) {
        auto br = entry->fork();
        std::vector<std::string> cmds;
        auto exec = [&](const std::string& cmd) -> const btk::runtime::State& {
            cmds.push_back(cmd);
            return br->run(cmd);
        };
        const double back_lat = lat_p + sign_p * (std::abs(lat_diff) > 1.0 ? 2.1 : 0.0);
        const double tgt_lat = lat_p - sign_p * aim_off;
        btk::runtime::State st = exec("steer 180 0 " + xy(lon_p - 5.5, back_lat) + ";" + xy(lon_p + 3.5, tgt_lat) + ",,precision");
        if (st.deaths > base_deaths || !st.bodies().has_value() || !st.bodies()->count(obj.piston)) { br->close(); continue; }
        st = exec("steer 160 0 " + fmt_2f(obj.trafo_at.x) + "," + fmt_2f(obj.trafo_at.z) + ",,rush");
        if (st.deaths > base_deaths) { br->close(); continue; }
        if (st.ball != "Paper") st = exec("step 90 0");
        if (st.deaths > base_deaths) { br->close(); continue; }
        st = exec("steer 240 0 " + xy(lon_t, 0.5 * (lat_t + lat_rail)) + ";" +
                  xy(lon_f1 - 11.5, lat_rail) + ";" + xy(lon_f1 - 1.5, lat_rail) + ",,rush");
        if (st.deaths > base_deaths || st.ball != "Paper") { br->close(); continue; }

        bool ok = true;
        for (std::size_t ci = 0; ci < obj.chutes.size(); ++ci) {
            const double c_lon = obj.chutes[ci].x * dx + obj.chutes[ci].z * dz;
            const double c_lat = obj.chutes[ci].x * px + obj.chutes[ci].z * pz;
            if (ci > 0) {
                st = exec("steer 320 0 " + xy(c_lon - 1.5, c_lat) + ",,rush");
                if (st.deaths > base_deaths) { ok = false; break; }
            }
            for (int w = 0; w < 30; ++w) {
                if (st.deaths > base_deaths) { ok = false; break; }
                if (st.at.x * dx + st.at.z * dz > c_lon + 12.0) break;
                st = exec("step 40 " + std::to_string(fwd_k));
            }
            if (!ok || st.at.x * dx + st.at.z * dz <= c_lon + 12.0) { ok = false; break; }
        }
        if (!ok) { br->close(); continue; }

        double prev_lon = obj.chutes.back().x * dx + obj.chutes.back().z * dz;
        int prev_side = 0;
        for (std::size_t ci = 0; ci < obj.cutouts.size(); ++ci) {
            const auto [cut_lon, c_lat_r, side_s] = obj.cutouts[ci];
            auto pkit = km.find({-side_s * apx, -side_s * apz});
            if (pkit == km.end()) { ok = false; break; }
            const int push_k = pkit->second;
            if (ci == 0) {
                st = exec("steer 160 0 " + xy(cut_lon, c_lat_r + side_s * 0.9) + ",,precision");
            } else {
                auto poit = km.find({prev_side * apx, prev_side * apz});
                if (poit == km.end()) { ok = false; break; }
                st = exec("step 16 " + std::to_string(poit->second));
                const double lane_lat = c_lat_r + side_s * 3.2;
                st = exec("steer 110 0 " + xy(prev_lon + 10.5, lane_lat) + ";" + xy(cut_lon, lane_lat) + ",,rush");
                st = exec("steer 70 0 " + xy(cut_lon, c_lat_r + side_s * 0.9) + ",,precision");
            }
            if (st.deaths > base_deaths || !st.bodies().has_value() || !st.bodies()->count(obj.piston)) { ok = false; break; }
            const double ref_py = st.bodies()->at(obj.piston).position.y;
            for (int w = 0; w < 90; ++w) {
                if (st.deaths > base_deaths || !st.bodies().has_value() || !st.bodies()->count(obj.piston)) { ok = false; break; }
                const auto pp = st.bodies()->at(obj.piston).position;
                if (pp.y < ref_py - 6.0) { ok = false; break; }
                if (pp.x * dx + pp.z * dz >= cut_lon + 3.5) break;
                st = exec("step 6 " + std::to_string(push_k));
            }
            if (!ok || !st.bodies().has_value() || !st.bodies()->count(obj.piston) ||
                st.bodies()->at(obj.piston).position.x * dx + st.bodies()->at(obj.piston).position.z * dz < cut_lon + 3.0) {
                ok = false; break;
            }
            prev_lon = cut_lon; prev_side = side_s;
        }
        if (!ok) { br->close(); continue; }
        if (!obj.relay.has_value()) {
            if (obj.reached(st)) return std::make_pair(std::move(cmds), std::move(br));
            br->close(); continue;
        }

        const auto& rel = *obj.relay;
        const double rdx = rel.relay_axis.first, rdz = rel.relay_axis.second;
        auto rfit = km.find({static_cast<int>(std::nearbyint(rdx)), static_cast<int>(std::nearbyint(rdz))});
        if (rfit == km.end()) { br->close(); continue; }
        const int rfwd_k = rfit->second;
        if (prev_side != 0) {
            if (auto loit = km.find({prev_side * apx, prev_side * apz}); loit != km.end()) {
                st = exec("step 16 " + std::to_string(loit->second));
            }
        }
        const double cr_lon = rel.cradle_fan.x * dx + rel.cradle_fan.z * dz;
        const double cr_lat = rel.cradle_fan.x * px + rel.cradle_fan.z * pz;
        const int app_side = (prev_side != 0) ? prev_side : 1;
        st = exec("steer 240 0 " + xy(cr_lon - 12.5, lat_rail + app_side * 2.8) + ";" +
                  fmt_2f(rel.cradle_fan.x) + "," + fmt_2f(rel.cradle_fan.z) + ",,precision");
        if (st.deaths > base_deaths || !st.bodies().has_value() || !st.bodies()->count(rel.relay_body)) { br->close(); continue; }
        const double r_start_lon = st.bodies()->at(rel.relay_body).position.x * dx +
                                   st.bodies()->at(rel.relay_body).position.z * dz;
        for (int w = 0; w < 120; ++w) {
            if (st.deaths > base_deaths || !st.bodies().has_value() || !st.bodies()->count(rel.relay_body)) { ok = false; break; }
            const auto& rp = st.bodies()->at(rel.relay_body).position;
            if (rp.x * dx + rp.z * dz >= r_start_lon + 2.2) break;
            st = exec("step 4 0");
        }
        if (!ok || !st.bodies().has_value() || !st.bodies()->count(rel.relay_body) ||
            st.bodies()->at(rel.relay_body).position.x * dx + st.bodies()->at(rel.relay_body).position.z * dz < r_start_lon + 2.0) {
            br->close(); continue;
        }
        const double c_lat = rel.corner_fan.x * px + rel.corner_fan.z * pz;
        const int c_side = (c_lat >= cr_lat) ? 1 : -1;
        auto ekit = km.find({c_side * apx, c_side * apz});
        if (ekit == km.end()) { br->close(); continue; }
        const int esc_k = ekit->second;
        const double rc_lon = rel.relay_chute.x * rdx + rel.relay_chute.z * rdz;

        for (int out_f : {16, 22, 12, 28}) {
            for (int lift_f : {45, 70}) {
                auto pr = br->fork();
                std::vector<std::string> tail;
                auto texec = [&](const std::string& cmd) -> const btk::runtime::State& {
                    tail.push_back(cmd);
                    return pr->run(cmd);
                };
                btk::runtime::State ps = texec("step " + std::to_string(out_f) + " " + std::to_string(esc_k));
                ps = texec("steer 140 0 " + fmt_2f(rel.corner_fan.x) + "," + fmt_2f(rel.corner_fan.z) + ",,rush");
                if (ps.deaths > base_deaths) { pr->close(); continue; }
                ps = texec("steer " + std::to_string(lift_f) + " 0 " + fmt_2f(rel.corner_fan.x) + "," + fmt_2f(rel.corner_fan.z));
                ps = texec("steer 180 0 " + fmt_2f(rel.relay_chute.x - 3.6 * rdx) + "," + fmt_2f(rel.relay_chute.z - 3.6 * rdz) + ",,rush");
                for (int w = 0; w < 20; ++w) {
                    if (ps.deaths > base_deaths || ps.at.x * rdx + ps.at.z * rdz > rc_lon + 8.0) break;
                    ps = texec("step 40 " + std::to_string(rfwd_k));
                }
                if (ps.deaths > base_deaths || ps.at.x * rdx + ps.at.z * rdz <= rc_lon + 8.0) { pr->close(); continue; }
                if (rel.exit_fan.has_value()) {
                    ps = texec("steer 250 0 " + fmt_2f(rel.exit_fan->x) + "," + fmt_2f(rel.exit_fan->z) + "," + fmt_2f(rel.exit_fan->y + 14.5));
                }
                ps = texec("steer 250 0 " + fmt_2f(obj.exit_at.x) + "," + fmt_2f(obj.exit_at.z));
                if (ps.deaths == base_deaths && (ps.checkpoints > base_ck || ps.finished || obj.reached(ps))) {
                    cmds.insert(cmds.end(), tail.begin(), tail.end());
                    br->close();
                    return std::make_pair(std::move(cmds), std::move(pr));
                }
                pr->close();
            }
        }
        br->close();
    }
    return std::nullopt;
}

// ---------------------------------------------------------------------------
// 5. EscortConvoy (Level 13 downhill Stone convoy + stack bay + sack bay + trough)
// ---------------------------------------------------------------------------

std::vector<EscortConvoy> Solver::escort_convoys(
    int sector, const btk::runtime::State& there, const btk::runtime::State& start, const Ways& ways) {
    const auto& bodies = there.bodies();
    const auto& fvec = fans();
    if (!bodies.has_value() || fvec.empty()) return {};
    std::vector<std::pair<int, btk::core::Vec3d>> stone_balls, kiste_bodies, schiebe_bodies, sack_bodies;
    for (const auto& [b, bs] : *bodies) {
        if (bs.name.starts_with("P_Ball_Stone_")) stone_balls.emplace_back(b, bs.position);
        else if (bs.name.find("34_Kiste") != std::string::npos) kiste_bodies.emplace_back(b, bs.position);
        else if (bs.name.find("34_Schiebestein") != std::string::npos) schiebe_bodies.emplace_back(b, bs.position);
        else if (bs.name.find("26_Sack") != std::string::npos) sack_bodies.emplace_back(b, bs.position);
    }
    if (stone_balls.size() < 6) return {};
    const auto& marks = ground().marks;
    const auto goal = marks.at(goals()[static_cast<std::size_t>(sector - 1)]);
    std::vector<btk::core::Vec3d> stone_trafos, paper_trafos;
    for (const auto& [nm, pos] : marks) {
        if (nm.starts_with("P_Trafo_Stone")) stone_trafos.push_back(pos);
        else if (nm.starts_with("P_Trafo_Paper")) paper_trafos.push_back(pos);
    }
    if (stone_trafos.empty() || paper_trafos.empty()) return {};
    const auto& g = ways.ground;
    struct FanPt { double fx, fy, fz, fhi; };
    std::vector<FanPt> fan_pts;
    for (const auto& ff : fvec) {
        fan_pts.push_back({0.5 * (ff.low.x + ff.high.x), ff.low.y, 0.5 * (ff.low.z + ff.high.z), ff.high.y});
    }

    constexpr double dirs[4][2] = {{1.0, 0.0}, {-1.0, 0.0}, {0.0, 1.0}, {0.0, -1.0}};
    for (const auto& d : dirs) {
        const double dx = d[0], dz = d[1], px = -dz, pz = dx;
        const double start_lon = start.at.x * dx + start.at.z * dz;
        const double start_lat = start.at.x * px + start.at.z * pz;
        const double goal_lon = goal.x * dx + goal.z * dz;
        const double goal_lat = goal.x * px + goal.z * pz;

        struct StoneRec { double lon, lat, y; int body; };
        std::vector<StoneRec> cand;
        for (const auto& [b, pos] : stone_balls) {
            const double lon = pos.x * dx + pos.z * dz, lat = pos.x * px + pos.z * pz;
            if (lon > start_lon + 20.0 && pos.y < start.at.y - 2.0 && std::abs(lat - start_lat) <= 6.0) {
                cand.push_back({lon, lat, pos.y, b});
            }
        }
        if (cand.size() < 6) continue;
        std::sort(cand.begin(), cand.end(), [](const StoneRec& a, const StoneRec& b) { return a.lon < b.lon; });
        std::vector<double> lats;
        for (const auto& c : cand) lats.push_back(c.lat);
        std::sort(lats.begin(), lats.end());
        double track_lat = lats[lats.size() / 2];
        std::vector<StoneRec> line;
        for (const auto& c : cand) if (std::abs(c.lat - track_lat) <= 1.5) line.push_back(c);
        if (line.size() < 6) continue;
        bool gaps_ok = true;
        for (std::size_t i = 0; i + 1 < line.size(); ++i) {
            const double gap = line[i + 1].lon - line[i].lon;
            if (gap < 8.0 || gap > 25.0) { gaps_ok = false; break; }
        }
        if (!gaps_ok) continue;
        lats.clear();
        for (const auto& c : line) lats.push_back(c.lat);
        std::sort(lats.begin(), lats.end());
        track_lat = lats[lats.size() / 2];
        const double max_stone_lon = line.back().lon;
        if (goal_lon <= max_stone_lon + 200.0 || std::abs(goal_lat - track_lat) < 40.0) continue;

        const int rail_sgn = (goal_lat > track_lat) ? 1 : -1;
        double last_bay_lon = max_stone_lon;

        // Optional stack bay
        std::optional<ConvoyStackBay> stack_bay;
        std::vector<std::tuple<double, int, btk::core::Vec3d>> line_k;
        for (const auto& [kb, kp] : kiste_bodies) {
            const double kl = kp.x * dx + kp.z * dz;
            if (kl > max_stone_lon && std::abs(kp.x * px + kp.z * pz - track_lat) <= 2.5) {
                line_k.emplace_back(kl, kb, kp);
            }
        }
        std::sort(line_k.begin(), line_k.end(), [](const auto& a, const auto& b) { return std::get<0>(a) < std::get<0>(b); });
        std::vector<std::tuple<double, int, int, double>> paired_m34;
        for (const auto& [klon, kb, _] : line_k) {
            std::optional<std::tuple<double, int, double>> best_s;
            for (const auto& [sb, sp] : schiebe_bodies) {
                if (std::abs(sp.x * px + sp.z * pz - track_lat) <= 2.5) {
                    const double dl = std::abs(sp.x * dx + sp.z * dz - klon);
                    if (!best_s.has_value() || dl < std::get<0>(*best_s)) best_s = {dl, sb, sp.y};
                }
            }
            if (best_s.has_value() && std::get<0>(*best_s) <= 2.5) {
                paired_m34.emplace_back(klon, kb, std::get<1>(*best_s), std::get<2>(*best_s));
            }
        }
        if (!paired_m34.empty()) {
            const double f_klon = std::get<0>(paired_m34.front()), first_sy = std::get<3>(paired_m34.front());
            const double l_klon = std::get<0>(paired_m34.back());
            auto pick_tr = [&](const std::vector<btk::core::Vec3d>& trs, double lo, double hi, double target_lon) -> std::optional<btk::core::Vec3d> {
                std::optional<std::pair<double, btk::core::Vec3d>> best;
                for (const auto& tp : trs) {
                    const double tl = tp.x * dx + tp.z * dz, dlat = std::abs(tp.x * px + tp.z * pz - track_lat);
                    if (tl >= lo && tl <= hi && dlat >= 4.0 && dlat <= 18.0) {
                        const double sc = std::abs(tl - target_lon);
                        if (!best.has_value() || sc < best->first) best = {sc, tp};
                    }
                }
                return best ? std::optional<btk::core::Vec3d>(best->second) : std::nullopt;
            };
            auto st_tr = pick_tr(stone_trafos, f_klon - 30.0, f_klon - 5.0, f_klon - 16.0);
            auto pa_tr = pick_tr(paper_trafos, l_klon + 5.0, l_klon + 30.0, l_klon + 16.0);
            if (st_tr.has_value() && pa_tr.has_value()) {
                const int p_side = ((pa_tr->x * px + pa_tr->z * pz) > track_lat) ? 1 : -1;
                std::optional<std::pair<double, btk::core::Vec3d>> ret_fan;
                for (const auto& fp : fan_pts) {
                    const double fl = fp.fx * dx + fp.fz * dz;
                    const double s_lat = (fp.fx * px + fp.fz * pz - track_lat) * p_side;
                    if (std::abs(fl - f_klon) <= 25.0 && s_lat >= 4.0 && s_lat <= 16.0 && fp.fhi >= first_sy - 1.0) {
                        const double sc = std::abs(fl - f_klon);
                        if (!ret_fan.has_value() || sc < ret_fan->first) ret_fan = {sc, {fp.fx, fp.fy, fp.fz}};
                    }
                }
                if (ret_fan.has_value()) {
                    const int mid_klon = static_cast<int>(std::nearbyint(0.5 * (f_klon + l_klon)));
                    double far_lat = track_lat + p_side * 15.0;
                    for (int off = 10; off < 26; ++off) {
                        const int ql = static_cast<int>(std::nearbyint(track_lat + p_side * off));
                        if (!g.layers_at(static_cast<int32_t>(std::nearbyint((mid_klon * dx + ql * px) / kCellSize)),
                                         static_cast<int32_t>(std::nearbyint((mid_klon * dz + ql * pz) / kCellSize))).empty()) {
                            far_lat = static_cast<double>(ql);
                        }
                    }
                    track_lat = std::get<2>(line_k[0]).x * px + std::get<2>(line_k[0]).z * pz;
                    ConvoyStackBay bay;
                    bay.stone_trafo = *st_tr;
                    bay.paper_trafo = *pa_tr;
                    bay.return_fan = ret_fan->second;
                    bay.outer_lat = far_lat - p_side * 4.5;
                    bay.beam_y = first_sy;
                    for (const auto& [kl, kb, sb, __] : paired_m34) bay.stacks.emplace_back(kl, kb, sb);
                    stack_bay = std::move(bay);
                    last_bay_lon = l_klon;
                }
            }
        }

        // Optional pendulum sack bay
        std::optional<ConvoySackBay> sack_bay;
        std::vector<std::pair<double, int>> line_sk;
        for (const auto& [sb, sp] : sack_bodies) {
            const double sl = sp.x * dx + sp.z * dz;
            if (sl > last_bay_lon + 20.0 && std::abs(sp.x * px + sp.z * pz - track_lat) <= 12.0) {
                line_sk.emplace_back(sl, sb);
            }
        }
        std::sort(line_sk.begin(), line_sk.end());
        if (!line_sk.empty()) {
            const double f_slon = line_sk.front().first, l_slon = line_sk.back().first;
            auto pick_sk = [&](const std::vector<btk::core::Vec3d>& trs, double lo, double hi, double tgt) -> std::optional<btk::core::Vec3d> {
                std::optional<std::pair<double, btk::core::Vec3d>> best;
                for (const auto& tp : trs) {
                    const double tl = tp.x * dx + tp.z * dz, dlat = std::abs(tp.x * px + tp.z * pz - track_lat);
                    if (tl >= lo && tl <= hi && dlat >= 8.0 && dlat <= 22.0) {
                        const double sc = std::abs(tl - tgt);
                        if (!best.has_value() || sc < best->first) best = {sc, tp};
                    }
                }
                return best ? std::optional<btk::core::Vec3d>(best->second) : std::nullopt;
            };
            auto sk_st = pick_sk(stone_trafos, f_slon - 28.0, f_slon - 5.0, f_slon - 15.0);
            auto sk_pa = pick_sk(paper_trafos, l_slon + 5.0, l_slon + 28.0, l_slon + 15.0);
            if (sk_st.has_value() && sk_pa.has_value()) {
                const int ds_s = ((sk_st->x * px + sk_st->z * pz) > track_lat) ? 1 : -1;
                const int ds_p = ((sk_pa->x * px + sk_pa->z * pz) > track_lat) ? 1 : -1;
                if (ds_s == ds_p) {
                    const int mid_slon = static_cast<int>(std::nearbyint(0.5 * (f_slon + l_slon)));
                    double outer_d = track_lat + ds_s * 16.0;
                    for (int off = 6; off < 24; ++off) {
                        const int ql = static_cast<int>(std::nearbyint(track_lat + ds_s * off));
                        if (!g.layers_at(static_cast<int32_t>(std::nearbyint((mid_slon * dx + ql * px) / kCellSize)),
                                         static_cast<int32_t>(std::nearbyint((mid_slon * dz + ql * pz) / kCellSize))).empty()) {
                            outer_d = static_cast<double>(ql);
                        }
                    }
                    sack_bay = ConvoySackBay{*sk_st, *sk_pa, ds_s, outer_d - ds_s * 4.0, line_sk};
                    last_bay_lon = l_slon;
                }
            }
        }

        auto pick_term = [&](const std::vector<btk::core::Vec3d>& trs) -> std::optional<btk::core::Vec3d> {
            std::optional<std::pair<double, btk::core::Vec3d>> best;
            for (const auto& tp : trs) {
                const double tl = tp.x * dx + tp.z * dz, sl = (tp.x * px + tp.z * pz - track_lat) * rail_sgn;
                if (tl > last_bay_lon + 100.0 && sl <= -6.0 && std::abs(sl) <= 22.0 && std::abs(tl - goal_lon) <= 35.0) {
                    const double sc = std::abs(tl - goal_lon);
                    if (!best.has_value() || sc < best->first) best = {sc, tp};
                }
            }
            return best ? std::optional<btk::core::Vec3d>(best->second) : std::nullopt;
        };
        auto term_st = pick_term(stone_trafos);
        auto term_pa = pick_term(paper_trafos);
        if (!term_st.has_value() || !term_pa.has_value()) continue;
        const double ts_lon = term_st->x * dx + term_st->z * dz, tp_lon = term_pa->x * dx + term_pa->z * dz;
        std::optional<double> min_rail_lon;
        for (int ilon = static_cast<int>(std::floor(std::min(ts_lon, tp_lon) - 6.0));
             ilon <= static_cast<int>(std::ceil(std::max(ts_lon, tp_lon) + 12.0)) && !min_rail_lon.has_value(); ++ilon) {
            for (int off = 4; off < 13 && !min_rail_lon.has_value(); ++off) {
                const int ql = static_cast<int>(std::nearbyint(track_lat + rail_sgn * off));
                const int32_t ci = static_cast<int32_t>(std::nearbyint((ilon * dx + ql * px) / kCellSize));
                const int32_t cj = static_cast<int32_t>(std::nearbyint((ilon * dz + ql * pz) / kCellSize));
                for (double h : g.layers_at(ci, cj)) {
                    if (has_rail(g, ci, cj, h) && h >= term_pa->y - 12.0 && h <= term_pa->y + 0.5) {
                        min_rail_lon = static_cast<double>(ilon); break;
                    }
                }
            }
        }
        if (!min_rail_lon.has_value()) continue;

        std::optional<std::pair<double, btk::core::Vec3d>> exit_fan;
        for (const auto& fp : fan_pts) {
            const double sl = (fp.fx * px + fp.fz * pz - track_lat) * rail_sgn;
            if (fp.fy <= term_pa->y - 6.0 && fp.fhi >= goal.y + 4.0 && sl > 0.0 && sl < 25.0 &&
                std::abs(fp.fx * dx + fp.fz * dz - goal_lon) <= 12.0) {
                const double sc = std::abs(sl);
                if (!exit_fan.has_value() || sc < exit_fan->first) exit_fan = {sc, {fp.fx, fp.fy, fp.fz}};
            }
        }
        if (!exit_fan.has_value()) continue;

        EscortConvoy cv;
        cv.part = "Convoy_" + std::to_string(static_cast<int>(std::nearbyint(start.at.x))) + "_" +
                  std::to_string(static_cast<int>(std::nearbyint(start.at.z)));
        cv.entry_at = start.at;
        cv.axis = {dx, dz};
        cv.track_lat = track_lat;
        for (const auto& s : line) cv.stones.push_back(s.body);
        cv.stack_bay = std::move(stack_bay);
        cv.sack_bay = std::move(sack_bay);
        cv.term_stone = *term_st;
        cv.term_paper = *term_pa;
        cv.rail_sgn = rail_sgn;
        cv.defl_lon = *min_rail_lon + 5.0;
        cv.exit_fan = exit_fan->second;
        cv.exit_at = goal;
        cv.material_kind = std::string("Paper");
        return {std::move(cv)};
    }
    return {};
}

std::optional<std::pair<std::vector<std::string>, std::shared_ptr<PoolSim>>> Solver::run_convoy(
    const EscortConvoy& obj, const std::shared_ptr<PoolSim>& entry) {
    const double dx = obj.axis.first, dz = obj.axis.second;
    const double px = -dz, pz = dx;
    const int adx = static_cast<int>(std::nearbyint(dx)), adz = static_cast<int>(std::nearbyint(dz));
    const int apx = static_cast<int>(std::nearbyint(px)), apz = static_cast<int>(std::nearbyint(pz));
    const auto km = probe_key_axes(entry);
    if (!km.count({adx, adz}) || !km.count({-adx, -adz}) || !km.count({apx, apz}) || !km.count({-apx, -apz})) {
        return std::nullopt;
    }
    const int fwd_k = km.at({adx, adz}), back_k = km.at({-adx, -adz});
    const int pos_lat_k = km.at({apx, apz}), neg_lat_k = km.at({-apx, -apz});
    const int base_deaths = entry->state().deaths, base_ck = entry->state().checkpoints;
    const auto& stones = obj.stones;
    const int n_stones = static_cast<int>(stones.size());
    const double track_lat = obj.track_lat;
    const int rail_sgn = obj.rail_sgn;
    const double trough_y = obj.exit_fan.y, y_floor = trough_y - 9.0;
    const auto& g = ground();

    auto lon_of = [&](btk::core::Vec3d p) { return p.x * dx + p.z * dz; };
    auto lat_of = [&](btk::core::Vec3d p) { return p.x * px + p.z * pz; };
    auto xy = [&](double lon_v, double lat_v) {
        return fmt_2f(lon_v * dx + lat_v * px) + "," + fmt_2f(lon_v * dz + lat_v * pz);
    };
    auto exec = [&](const std::shared_ptr<PoolSim>& s, std::vector<std::string>& log_c, const std::string& cmd) -> const btk::runtime::State& {
        log_c.push_back(cmd);
        return s->run(cmd);
    };

    auto sprint = [&](const std::shared_ptr<PoolSim>& s, std::vector<std::string>& log_c,
                      const std::vector<std::tuple<double, double, double>>& pockets,
                      double stop_lon, double look = 35.0, int max_steps = 320) -> btk::runtime::State {
        btk::runtime::State st = s->state();
        double ref_lon = lon_of(st.at);
        for (int si = 0; si < max_steps; ++si) {
            if (st.deaths > base_deaths || lon_of(st.at) > stop_lon) break;
            const double blon = lon_of(st.at);
            if (si > 0 && si % 20 == 0) {
                if (blon - ref_lon < 8.0) break;
                ref_lon = blon;
            }
            double tlat = track_lat;
            const auto& bd = st.bodies();
            for (const auto& [llo, lhi, plat] : pockets) {
                if (blon >= llo && blon <= lhi) {
                    if (bd.has_value()) {
                        for (int b : stones) {
                            auto it = bd->find(b);
                            if (it != bd->end()) {
                                const double sl = lon_of(it->second.position);
                                if (sl >= blon - 5.0 && sl <= lhi + look) { tlat = plat; break; }
                            }
                        }
                    }
                    break;
                }
            }
            const double vlat = st.velocity.x * px + st.velocity.z * pz;
            const double err = tlat - (lat_of(st.at) + vlat * 18.0);
            const int k = fwd_k | (err > 0.25 ? pos_lat_k : (err < -0.25 ? neg_lat_k : 0));
            st = exec(s, log_c, "step 8 " + std::to_string(k));
        }
        return st;
    };

    auto best_sprint = [&](const std::shared_ptr<PoolSim>& base_s, const std::vector<std::string>& base_c,
                           double scan_lo, double scan_hi, double stop_lon,
                           const std::vector<int>& holds,
                           const std::vector<double>& looks) -> std::optional<std::pair<std::shared_ptr<PoolSim>, std::vector<std::string>>> {
        using KeyT = std::tuple<int, bool, int, double>;
        std::optional<KeyT> best_key;
        std::shared_ptr<PoolSim> best_sim;
        std::vector<std::string> best_cmds;
        for (int hold_f : holds) {
            for (double look : looks) {
                for (double qoff : {0.0, -0.5}) {
                    for (const auto& [en, ex] : std::array<std::pair<double, double>, 3>{{{1.0, 9.0}, {2.0, 8.0}, {4.0, 6.0}}}) {
                        auto pf = base_s->fork();
                        auto pc = base_c;
                        if (hold_f) exec(pf, pc, "step " + std::to_string(hold_f) + " 0");
                        auto pk = convoy_pockets(g, dx, dz, px, pz, track_lat, scan_lo, scan_hi, en, ex, qoff);
                        auto ps = sprint(pf, pc, pk, stop_lon, look);
                        int alive = 0, ah = 0;
                        double mdx = 0.0;
                        bool any_bd = false;
                        if (ps.bodies().has_value()) {
                            const auto& bd = *ps.bodies();
                            for (int b : stones) {
                                auto it = bd.find(b);
                                if (it == bd.end()) continue;
                                any_bd = true;
                                mdx = std::max(mdx, std::abs(lat_of(it->second.position) - track_lat));
                                if (it->second.position.y > y_floor) {
                                    ++alive;
                                    if (lon_of(it->second.position) < lon_of(ps.at)) ++ah;
                                }
                            }
                        }
                        if (!any_bd) mdx = 99.0;
                        if (ps.deaths == base_deaths && lon_of(ps.at) > stop_lon - 2.0 && alive == n_stones) {
                            KeyT key{ah, mdx < 0.8, -ps.frame, -mdx};
                            if (!best_key.has_value() || key > *best_key) {
                                if (best_sim) best_sim->close();
                                best_key = key; best_sim = pf; best_cmds = std::move(pc);
                                if (ah == n_stones && mdx < 0.25) return std::make_pair(std::move(best_sim), std::move(best_cmds));
                                continue;
                            }
                        }
                        pf->close();
                    }
                }
            }
            if (best_key.has_value() && std::get<0>(*best_key) == n_stones && std::get<1>(*best_key)) break;
        }
        if (best_sim) return std::make_pair(std::move(best_sim), std::move(best_cmds));
        return std::nullopt;
    };

    auto cur = entry->fork();
    std::vector<std::string> cmds;
    auto close_cur = [&]() { if (cur) cur->close(); };
    try {
        if (!cur->state().bodies().has_value()) { close_cur(); return std::nullopt; }
        double min_s_lon = 1e30;
        for (int b : stones) {
            auto it = cur->state().bodies()->find(b);
            if (it == cur->state().bodies()->end()) { close_cur(); return std::nullopt; }
            min_s_lon = std::min(min_s_lon, lon_of(it->second.position));
        }

        // Stage 1: overtake convoy before first bay
        double stop1 = obj.defl_lon - 6.0, scan1_hi = obj.defl_lon - 14.0;
        if (obj.stack_bay.has_value()) {
            stop1 = lon_of(obj.stack_bay->stone_trafo) - 11.8;
            scan1_hi = std::get<0>(obj.stack_bay->stacks[0]) - 38.0;
        } else if (obj.sack_bay.has_value()) {
            stop1 = lon_of(obj.sack_bay->stone_trafo) - 5.0;
            scan1_hi = obj.sack_bay->sacks[0].first - 25.0;
        }
        auto got1 = best_sprint(cur, cmds, min_s_lon - 12.0, scan1_hi, stop1, {0, 10, 20, 30}, {35.0, 80.0, 260.0});
        if (!got1.has_value()) { close_cur(); return std::nullopt; }
        cur->close();
        cur = std::move(got1->first); cmds = std::move(got1->second);

        // Stage 2: zig-zag stack bay
        double prev_bay_end = min_s_lon;
        if (obj.stack_bay.has_value()) {
            const auto& sb = *obj.stack_bay;
            btk::runtime::State st = exec(cur, cmds, "steer 140 0 " + fmt_2f(sb.stone_trafo.x) + "," + fmt_2f(sb.stone_trafo.z) + ",,precision");
            for (int w = 0; w < 12 && st.ball != "Stone" && st.deaths == base_deaths; ++w) st = exec(cur, cmds, "step 25 0");
            if (st.deaths > base_deaths || st.ball != "Stone") { close_cur(); return std::nullopt; }
            std::map<int, double> orig_ys;
            if (st.bodies().has_value()) {
                for (const auto& [_, __, sid] : sb.stacks) {
                    if (auto it = st.bodies()->find(sid); it != st.bodies()->end()) orig_ys[sid] = it->second.position.y;
                }
            }
            const int side_first = (lat_of(sb.stone_trafo) > track_lat) ? 1 : -1;
            const double pa_lon = lon_of(sb.paper_trafo), fan_lon = lon_of(sb.return_fan), fan_lat = lat_of(sb.return_fan);
            std::optional<std::pair<std::shared_ptr<PoolSim>, std::vector<std::string>>> stage2_ok;
            struct S2Cfg { int t_pre; int t_push; double st_ext; double sf_bias; };
            for (const auto& sc : std::array<S2Cfg, 4>{{{120, 150, 10.9, 0.0}, {120, 165, 11.6, 0.3}, {130, 175, 11.8, -0.3}, {115, 160, 12.2, 0.6}}}) {
                auto s2f = cur->fork();
                auto s2c = cmds;
                btk::runtime::State s2s = s2f->state();
                bool dead = false;
                for (std::size_t im = 0; im < sb.stacks.size(); ++im) {
                    const auto [klon0, kid, _] = sb.stacks[im];
                    double klon = klon0;
                    if (s2s.bodies().has_value() && s2s.bodies()->count(kid)) klon = lon_of(s2s.bodies()->at(kid).position);
                    const int sgn_m = (im % 2 == 0) ? side_first : -side_first;
                    const double base_sf = (im == 0) ? 9.2 : (im == 1 ? 9.9 : 10.2);
                    const double sf_lat = track_lat + sgn_m * (base_sf + sc.sf_bias);
                    const double st_lat = track_lat - sgn_m * sc.st_ext;
                    s2s = exec(s2f, s2c, "steer " + std::to_string(sc.t_pre) + " 0 " + xy(klon, sf_lat) + ",,precision");
                    s2s = exec(s2f, s2c, "steer " + std::to_string(sc.t_push) + " 0 " + xy(klon, track_lat) + ";" + xy(klon, st_lat) + ",,rush");
                    if (s2s.deaths > base_deaths) { dead = true; break; }
                }
                if (dead) { s2f->close(); continue; }
                s2s = exec(s2f, s2c, "steer 100 0 " + fmt_2f(sb.paper_trafo.x) + "," + fmt_2f(sb.paper_trafo.z) + ",,rush");
                for (int w = 0; w < 20 && s2s.ball != "Paper" && s2s.deaths == base_deaths; ++w) s2s = exec(s2f, s2c, "step 10 0");
                bool all_dropped = true;
                if (s2s.bodies().has_value()) {
                    for (const auto& [sid, oy] : orig_ys) {
                        if (auto it = s2s.bodies()->find(sid); it != s2s.bodies()->end() && it->second.position.y > oy - 2.0) {
                            all_dropped = false; break;
                        }
                    }
                }
                if (s2s.deaths > base_deaths || s2s.ball != "Paper" || !all_dropped) { s2f->close(); continue; }
                s2s = exec(s2f, s2c, "steer 240 0 " + xy(pa_lon - 3.6, sb.outer_lat) + ";" +
                           xy(fan_lon, sb.outer_lat) + ";" + xy(fan_lon, fan_lat) + ",,rush");
                if (std::hypot(s2s.at.x - sb.return_fan.x, s2s.at.z - sb.return_fan.z) > 3.5) {
                    s2s = exec(s2f, s2c, "steer 90 0 " + xy(fan_lon, fan_lat) + ",,rush");
                }
                for (int w = 0; w < 14 && s2s.at.y < sb.beam_y + 1.35 && s2s.deaths == base_deaths; ++w) {
                    s2s = exec(s2f, s2c, "step 8 0");
                }
                for (int re : {0, 12, 24, 36}) {
                    for (int tf : {42, 54}) {
                        auto rf = s2f->fork();
                        auto rc = s2c;
                        if (re) exec(rf, rc, "steer " + std::to_string(re) + " 0 " + xy(fan_lon, fan_lat) + ",,precision");
                        auto rs = exec(rf, rc, "steer " + std::to_string(tf) + " 0 " + xy(std::get<0>(sb.stacks[0]) + 3.7, track_lat) + ",,rush");
                        if (rs.deaths == base_deaths && rs.at.y >= sb.beam_y + 1.5 && std::abs(lat_of(rs.at) - track_lat) <= 2.4) {
                            stage2_ok = {std::move(rf), std::move(rc)}; break;
                        }
                        rf->close();
                    }
                    if (stage2_ok.has_value()) break;
                }
                s2f->close();
                if (stage2_ok.has_value()) break;
            }
            if (!stage2_ok.has_value()) { close_cur(); return std::nullopt; }
            cur->close();
            cur = std::move(stage2_ok->first); cmds = std::move(stage2_ok->second);
            prev_bay_end = std::get<0>(sb.stacks.back());
        }

        // Stage 3: sack bay or direct sprint to terminal
        if (obj.sack_bay.has_value()) {
            const auto& sk = *obj.sack_bay;
            const double f_slon = sk.sacks.front().first, l_slon = sk.sacks.back().first;
            const double stop2 = lon_of(sk.stone_trafo) - 5.0;
            const double scan2_lo = prev_bay_end + 35.0, scan2_hi = f_slon - 25.0;

            auto check_coast = [&](const std::shared_ptr<PoolSim>& hf, double tr_off, const char* tr_mode) {
                auto wf = hf->fork();
                btk::runtime::State ws = wf->run("steer 100 0 " + xy(lon_of(sk.stone_trafo), lat_of(sk.stone_trafo) + tr_off) + ",," + tr_mode);
                std::set<int> seen_ok;
                for (int w_step = 0; w_step < 48; ++w_step) {
                    ws = wf->run("step 35 0");
                    if (ws.deaths > base_deaths || !ws.bodies().has_value()) { wf->close(); return false; }
                    const auto& wbd = *ws.bodies();
                    if (w_step == 5) {
                        for (const auto& [_, bs] : wbd) {
                            if (bs.name.find("piece") != std::string::npos &&
                                std::abs(lat_of(bs.position) - track_lat) < 1.8 &&
                                bs.position.y > sk.stone_trafo.y - 4.0 &&
                                lon_of(bs.position) >= f_slon - 60.0 && lon_of(bs.position) <= f_slon + 5.0) {
                                wf->close(); return false;
                            }
                        }
                    }
                    for (int b : stones) {
                        auto it = wbd.find(b);
                        if (it != wbd.end()) {
                            const auto& bp = it->second.position;
                            const double bl = lon_of(bp);
                            if (bl >= f_slon - 30.0 && bl <= f_slon - 4.0 &&
                                bp.y > sk.stone_trafo.y - 10.0 && std::abs(lat_of(bp) - track_lat) < 0.8) {
                                seen_ok.insert(b);
                            } else if (!seen_ok.count(b) && (bp.y <= sk.stone_trafo.y - 12.0 || bl > f_slon)) {
                                wf->close(); return false;
                            }
                        } else if (!seen_ok.count(b)) {
                            wf->close(); return false;
                        }
                    }
                    if (static_cast<int>(seen_ok.size()) == n_stones) { wf->close(); return true; }
                }
                wf->close();
                return false;
            };

            auto hook_order = [&](const std::shared_ptr<PoolSim>& base_s, const std::vector<std::string>& base_c,
                                  const std::vector<std::pair<double, int>>& order, bool fast)
                -> std::tuple<std::shared_ptr<PoolSim>, std::vector<std::string>, std::size_t> {
                auto hs = base_s->fork();
                auto hc = base_c;
                std::vector<int> hooked_ids;
                std::vector<double> hooked_lons;
                const std::vector<double> sgns = fast ? std::vector<double>{1.0} : std::vector<double>{1.0, -1.0};
                const std::vector<double> zoffs = fast ? std::vector<double>{6.0} : std::vector<double>{6.0, 4.8};
                for (std::size_t is = 0; is < order.size(); ++is) {
                    const auto [slon, sid] = order[is];
                    std::shared_ptr<PoolSim> win_s;
                    std::vector<std::string> win_c;
                    double win_lon = 0.0;
                    for (double sgn : sgns) {
                        bool too_close = false;
                        for (double hl : hooked_lons) if (std::abs((slon + sgn * 4.2) - hl) < 2.2) { too_close = true; break; }
                        if (too_close) continue;
                        for (double zoff : zoffs) {
                            const double lon_st = slon - sgn * zoff;
                            auto pre_f = hs->fork();
                            auto pre_c = hc;
                            if (std::abs(lon_of(hs->state().at) - lon_st) > 10.0 ||
                                std::abs(lat_of(hs->state().at) - sk.deck_lane) > 2.2) {
                                exec(pre_f, pre_c, "steer 90 0 " + xy(lon_st, sk.deck_lane) + ",,precision");
                            }
                            for (const auto& [pdx, zend] : std::array<std::pair<double, double>, 2>{{{1.0, 5.5}, {1.2, 5.8}}}) {
                                for (double loff : {8.36, 7.56, 6.76}) {
                                    const double lx = track_lat + sk.deck_sgn * loff;
                                    auto fw = pre_f->fork();
                                    auto fc = pre_c;
                                    btk::runtime::State sw = exec(fw, fc, "steer 70 0 " + xy(lon_st, lx) + ",,precision");
                                    if (sw.deaths > base_deaths || !sw.bodies().has_value() || !sw.bodies()->count(sid)) {
                                        fw->close(); continue;
                                    }
                                    double sp_prev = (lat_of(sw.bodies()->at(sid).position) - track_lat) * sk.deck_sgn;
                                    const int wf0 = sw.frame;
                                    std::set<double> tried_tx;
                                    while (sw.frame - wf0 < 230 && sw.deaths == base_deaths && !win_s) {
                                        const int pfw = sw.frame;
                                        if (std::abs(lat_of(sw.at) - lx) > 0.45 || std::abs(lon_of(sw.at) - lon_st) > 0.45) {
                                            sw = exec(fw, fc, "steer 4 0 " + xy(lon_st, lx) + ",,precision");
                                        }
                                        if (sw.frame == pfw) sw = exec(fw, fc, "step 4 0");
                                        if (!sw.bodies().has_value() || !sw.bodies()->count(sid)) break;
                                        const double sp_cur = (lat_of(sw.bodies()->at(sid).position) - track_lat) * sk.deck_sgn;
                                        for (double toff : {1.66, 3.66, 0.16, 5.16, -1.5, -3.0}) {
                                            if (tried_tx.count(toff)) continue;
                                            if (!((sp_prev < toff && toff <= sp_cur) ||
                                                  (sw.frame - wf0 <= 4 && toff <= sp_cur && sp_cur <= toff + 0.9 && sp_cur >= sp_prev))) {
                                                continue;
                                            }
                                            tried_tx.insert(toff);
                                            auto fb = fw->fork();
                                            auto fbc = fc;
                                            const double push_lat = lx - sk.deck_sgn * pdx;
                                            const double push_lon = slon + sgn * zend;
                                            exec(fb, fbc, "steer 65 0 " + xy(push_lon, push_lat) + ",,rush");
                                            if (is + 1 < order.size()) {
                                                exec(fb, fbc, "steer 30 0 " + xy(push_lon, sk.deck_lane - sk.deck_sgn * 0.5) + ",,precision");
                                            }
                                            auto vf = fb->fork();
                                            auto vs1 = vf->run("step 35 0");
                                            auto vs2 = vf->run("step 55 0");
                                            vf->close();
                                            bool all_h = vs2.deaths == base_deaths && vs1.bodies().has_value() && vs2.bodies().has_value() &&
                                                         vs1.bodies()->count(sid) && vs2.bodies()->count(sid);
                                            if (all_h) {
                                                for (int ob : hooked_ids) {
                                                    auto oit = vs2.bodies()->find(ob);
                                                    if (oit == vs2.bodies()->end() ||
                                                        (lat_of(oit->second.position) - track_lat) * sk.deck_sgn <= 1.96) {
                                                        all_h = false; break;
                                                    }
                                                }
                                            }
                                            if (all_h) {
                                                const double s1 = (lat_of(vs1.bodies()->at(sid).position) - track_lat) * sk.deck_sgn;
                                                const double s2 = (lat_of(vs2.bodies()->at(sid).position) - track_lat) * sk.deck_sgn;
                                                const double lon2 = lon_of(vs2.bodies()->at(sid).position);
                                                if (std::abs(s1 - s2) < 1.0 && s2 > 1.96 && std::abs(lon2 - slon) > 2.2) {
                                                    win_s = std::move(fb); win_c = std::move(fbc); win_lon = lon2;
                                                    break;
                                                }
                                            }
                                            fb->close();
                                        }
                                        sp_prev = sp_cur;
                                    }
                                    fw->close();
                                    if (win_s) break;
                                }
                                if (win_s) break;
                            }
                            pre_f->close();
                            if (win_s) break;
                        }
                        if (win_s) break;
                    }
                    if (!win_s) { hs->close(); return {nullptr, {}, is}; }
                    hs->close();
                    hs = std::move(win_s); hc = std::move(win_c);
                    hooked_ids.push_back(sid); hooked_lons.push_back(win_lon);
                }
                return {std::move(hs), std::move(hc), order.size()};
            };

            auto try_hook_all = [&](const std::shared_ptr<PoolSim>& base_s, const std::vector<std::string>& base_c, bool fast)
                -> std::optional<std::pair<std::shared_ptr<PoolSim>, std::vector<std::string>>> {
                std::vector<std::vector<std::pair<double, int>>> orders{sk.sacks};
                if (sk.sacks.size() >= 2) {
                    auto alt = sk.sacks;
                    std::swap(alt[alt.size() - 2], alt[alt.size() - 1]);
                    orders.push_back(std::move(alt));
                }
                for (std::size_t oi = 0; oi < orders.size(); ++oi) {
                    auto [hs_out, hc_out, miss_i] = hook_order(base_s, base_c, orders[oi], fast);
                    if (hs_out) return std::make_pair(std::move(hs_out), std::move(hc_out));
                    if (oi == 0 && miss_i + 2 < sk.sacks.size()) break;
                }
                return std::nullopt;
            };

            std::optional<std::pair<std::shared_ptr<PoolSim>, std::vector<std::string>>> hooked_res, fallback_stone;
            int shard_tries = 0;
            struct Sp2 { double en, ex, qo, lk; };
            for (int hold_f : {0, 8, 4, 12, 16}) {
                for (const auto& sp2 : std::array<Sp2, 5>{{{4.0, 6.0, -0.5, 35.0}, {2.0, 8.0, 0.0, 35.0}, {1.0, 9.0, 0.0, 35.0}, {3.0, 7.0, 0.0, 35.0}, {2.0, 8.0, 0.0, 260.0}}}) {
                    auto pf = cur->fork();
                    auto pc = cmds;
                    if (hold_f) exec(pf, pc, "step " + std::to_string(hold_f) + " 0");
                    auto pk = convoy_pockets(g, dx, dz, px, pz, track_lat, scan2_lo, scan2_hi, sp2.en, sp2.ex, sp2.qo);
                    auto ps = sprint(pf, pc, pk, stop2, sp2.lk);
                    int alive = 0, ah = 0;
                    if (ps.bodies().has_value()) {
                        for (int b : stones) {
                            auto it = ps.bodies()->find(b);
                            if (it != ps.bodies()->end() && it->second.position.y > y_floor) {
                                ++alive;
                                if (lon_of(it->second.position) < lon_of(ps.at)) ++ah;
                            }
                        }
                    }
                    if (ps.deaths == base_deaths && lon_of(ps.at) > stop2 - 2.0 && alive == n_stones && ah == n_stones) {
                        for (const auto& [tr_off, tr_mode] : std::array<std::pair<double, const char*>, 6>{{
                            {0.0, "precision"}, {-0.6, "precision"}, {0.6, "precision"},
                            {-1.2, "precision"}, {1.2, "precision"}, {0.0, "rush"}}}) {
                            if (!check_coast(pf, tr_off, tr_mode)) continue;
                            auto sft = pf->fork();
                            auto sct = pc;
                            btk::runtime::State sst = exec(sft, sct, "steer 100 0 " + xy(lon_of(sk.stone_trafo), lat_of(sk.stone_trafo) + tr_off) + ",," + tr_mode);
                            for (int w = 0; w < 25 && sst.ball != "Stone" && sst.deaths == base_deaths; ++w) sst = exec(sft, sct, "step 10 0");
                            if (sst.deaths > base_deaths || sst.ball != "Stone") { sft->close(); continue; }
                            ++shard_tries;
                            hooked_res = try_hook_all(sft, sct, true);
                            if (hooked_res.has_value()) {
                                bool all_al = hooked_res->first->state().bodies().has_value();
                                if (all_al) {
                                    for (int b : stones) {
                                        auto it = hooked_res->first->state().bodies()->find(b);
                                        if (it == hooked_res->first->state().bodies()->end() || it->second.position.y <= y_floor) {
                                            all_al = false; break;
                                        }
                                    }
                                }
                                if (all_al) { sft->close(); break; }
                                hooked_res->first->close();
                                hooked_res.reset();
                            }
                            if (!fallback_stone.has_value()) fallback_stone = {std::move(sft), std::move(sct)};
                            else sft->close();
                            if (shard_tries >= 4) break;
                        }
                    }
                    pf->close();
                    if (hooked_res.has_value() || shard_tries >= 4) break;
                }
                if (hooked_res.has_value() || shard_tries >= 4) break;
            }
            if (!hooked_res.has_value() && fallback_stone.has_value()) {
                hooked_res = try_hook_all(fallback_stone->first, fallback_stone->second, false);
            }
            if (fallback_stone.has_value()) fallback_stone->first->close();
            if (!hooked_res.has_value()) { close_cur(); return std::nullopt; }
            cur->close();
            cur = std::move(hooked_res->first); cmds = std::move(hooked_res->second);

            btk::runtime::State st = exec(cur, cmds, "steer 160 0 " + fmt_2f(sk.paper_trafo.x) + "," + fmt_2f(sk.paper_trafo.z) + ",,rush");
            for (int w = 0; w < 30 && st.ball != "Paper" && st.deaths == base_deaths; ++w) st = exec(cur, cmds, "step 6 0");
            if (st.deaths > base_deaths || st.ball != "Paper") { close_cur(); return std::nullopt; }

            const double merge_lon = lon_of(sk.paper_trafo) + 5.2;
            const double scan3_lo = l_slon + 25.0, scan3_hi = obj.defl_lon - 14.0, stop3 = obj.defl_lon - 6.0;
            std::optional<std::pair<int, int>> best_m_key;
            std::shared_ptr<PoolSim> best_m_sim;
            std::vector<std::string> best_m_cmds;
            for (int hm = 0; hm < 96; hm += 6) {
                auto mf = cur->fork();
                auto mc = cmds;
                if (hm) exec(mf, mc, "step " + std::to_string(hm) + " 0");
                auto ms = exec(mf, mc, "steer 85 0 " + xy(merge_lon, track_lat) + ",,rush");
                if (ms.deaths == base_deaths && ms.at.y > sk.paper_trafo.y - 2.0 && std::abs(lat_of(ms.at) - track_lat) < 2.2) {
                    struct Sp3 { double en, ex, qo; };
                    for (const auto& sp3 : std::array<Sp3, 6>{{{4.0, 6.0, 0.0}, {2.0, 7.0, 0.0}, {3.0, 6.0, 0.0}, {1.0, 9.0, 0.0}, {4.0, 6.0, -0.5}, {2.0, 8.0, 0.0}}}) {
                        auto sf = mf->fork();
                        auto sc = mc;
                        auto pk3 = convoy_pockets(g, dx, dz, px, pz, track_lat, scan3_lo, scan3_hi, sp3.en, sp3.ex, sp3.qo);
                        auto ss = sprint(sf, sc, pk3, stop3, 35.0);
                        int alive3 = 0, ah3 = 0;
                        if (ss.bodies().has_value()) {
                            for (int b : stones) {
                                auto it = ss.bodies()->find(b);
                                if (it != ss.bodies()->end() && it->second.position.y > y_floor) {
                                    ++alive3;
                                    if (lon_of(it->second.position) < lon_of(ss.at)) ++ah3;
                                }
                            }
                        }
                        if (ss.deaths == base_deaths && lon_of(ss.at) > stop3 - 2.0 && alive3 == n_stones) {
                            std::pair<int, int> key{ah3, -ss.frame};
                            if (!best_m_key.has_value() || key > *best_m_key) {
                                if (best_m_sim) best_m_sim->close();
                                best_m_key = key; best_m_sim = std::move(sf); best_m_cmds = std::move(sc);
                                continue;
                            }
                        }
                        sf->close();
                    }
                }
                mf->close();
                if (best_m_key.has_value() && best_m_key->first == n_stones) break;
            }
            if (!best_m_sim) { close_cur(); return std::nullopt; }
            cur->close();
            cur = std::move(best_m_sim); cmds = std::move(best_m_cmds);
        } else if (obj.stack_bay.has_value()) {
            auto got_end = best_sprint(cur, cmds, prev_bay_end + 35.0, obj.defl_lon - 14.0, obj.defl_lon - 6.0, {0}, {35.0, 80.0, 260.0});
            if (!got_end.has_value()) { close_cur(); return std::nullopt; }
            cur->close();
            cur = std::move(got_end->first); cmds = std::move(got_end->second);
        }

        // Stage 4: deflect stones onto spiral rail
        btk::runtime::State st = exec(cur, cmds, "steer 150 0 " + fmt_2f(obj.term_stone.x) + "," + fmt_2f(obj.term_stone.z) + ",,rush");
        for (int w = 0; w < 30 && st.ball != "Stone" && st.deaths == base_deaths; ++w) st = exec(cur, cmds, "step 6 0");
        if (st.deaths > base_deaths || st.ball != "Stone") { close_cur(); return std::nullopt; }
        const double park_lat = track_lat - rail_sgn * 2.34;
        const std::string park_xy = xy(obj.defl_lon, park_lat);
        st = exec(cur, cmds, "steer 140 0 " + park_xy + ",,precision");
        if (st.deaths > base_deaths) { close_cur(); return std::nullopt; }
        const int rail_k = (rail_sgn > 0) ? pos_lat_k : neg_lat_k;
        std::set<int> deflected;
        int last_def_f = st.frame;
        for (int iter = 0; iter < 1800; ++iter) {
            if (st.deaths > base_deaths || st.frame - last_def_f > 2200 || !st.bodies().has_value()) break;
            std::optional<std::pair<double, int>> near_st;
            for (int b : stones) {
                if (deflected.count(b)) continue;
                auto it = st.bodies()->find(b);
                if (it == st.bodies()->end()) continue;
                const auto& bp = it->second.position;
                const double bl = lon_of(bp);
                if ((lat_of(bp) - track_lat) * rail_sgn < 2.16 && bl < obj.defl_lon + 5.0 && bp.y > trough_y - 3.0) {
                    if (!near_st.has_value() || bl > near_st->first) near_st = {bl, b};
                }
            }
            if (!near_st.has_value()) break;
            const auto [near_lon, near_b] = *near_st;
            if (near_lon >= obj.defl_lon - 7.5) {
                std::shared_ptr<PoolSim> picked_s;
                std::vector<std::string> picked_c;
                constexpr std::array<std::pair<int, int>, 13> kicks{{
                    {4, 18}, {8, 18}, {0, 18}, {12, 18}, {6, 16}, {6, 20},
                    {14, 16}, {10, 20}, {2, 14}, {8, 14}, {16, 18}, {16, 22}, {4, 22},
                }};
                for (const auto& [delay, kick] : kicks) {
                    auto df = cur->fork();
                    auto dc = cmds;
                    if (delay) exec(df, dc, "step " + std::to_string(delay) + " 0");
                    exec(df, dc, "step " + std::to_string(kick) + " " + std::to_string(rail_k));
                    auto ds = exec(df, dc, "steer 32 0 " + park_xy + ",,precision");
                    auto vf = df->fork();
                    auto vs = vf->run("step 280 0");
                    vf->close();
                    if (ds.deaths == base_deaths && vs.bodies().has_value() && vs.bodies()->count(near_b)) {
                        const auto& bp = vs.bodies()->at(near_b).position;
                        if ((lat_of(bp) - track_lat) * rail_sgn > 2.66 && bp.y > trough_y - 6.0) {
                            picked_s = std::move(df); picked_c = std::move(dc); break;
                        }
                    }
                    df->close();
                }
                if (picked_s) { cur->close(); cur = std::move(picked_s); cmds = std::move(picked_c); st = cur->state(); }
                else {
                    exec(cur, cmds, "step 18 " + std::to_string(rail_k));
                    st = exec(cur, cmds, "steer 32 0 " + park_xy + ",,precision");
                }
                deflected.insert(near_b);
                last_def_f = st.frame;
            } else if (near_lon < obj.defl_lon - 39.0) {
                exec(cur, cmds, "step 40 0");
                st = exec(cur, cmds, "steer 18 0 " + park_xy + ",,precision");
            } else if (near_lon < obj.defl_lon - 11.0) {
                const int pfs = st.frame;
                if (std::abs(lat_of(st.at) - park_lat) > 0.35 || std::abs(lon_of(st.at) - obj.defl_lon) > 0.35) {
                    st = exec(cur, cmds, "steer 6 0 " + park_xy + ",,precision");
                }
                if (st.frame == pfs) st = exec(cur, cmds, "step 6 0");
            } else {
                st = exec(cur, cmds, "step 2 0");
            }
        }
        if (st.deaths > base_deaths) { close_cur(); return std::nullopt; }
        const std::string wait_xy = xy(obj.defl_lon + 6.0, track_lat - rail_sgn * 6.84);
        for (int w = 0; w < 16; ++w) {
            if (st.deaths > base_deaths) { close_cur(); return std::nullopt; }
            int packed = 0;
            if (st.bodies().has_value()) {
                for (int b : stones) {
                    auto it = st.bodies()->find(b);
                    if (it != st.bodies()->end() &&
                        (lat_of(it->second.position) - track_lat) * rail_sgn > 34.0 &&
                        it->second.position.y > y_floor) ++packed;
                }
            }
            if (packed >= n_stones) break;
            exec(cur, cmds, "step 60 0");
            st = exec(cur, cmds, "steer 18 0 " + wait_xy + ",,precision");
        }
        int in_trough = 0;
        if (st.bodies().has_value()) {
            for (int b : stones) {
                auto it = st.bodies()->find(b);
                if (it != st.bodies()->end() &&
                    (lat_of(it->second.position) - track_lat) * rail_sgn > 9.0 &&
                    it->second.position.y > y_floor) ++in_trough;
            }
        }
        if (in_trough < n_stones || st.deaths > base_deaths) { close_cur(); return std::nullopt; }

        // Stage 5: transform to Paper and glide across stone bridge
        st = exec(cur, cmds, "steer 160 0 " + fmt_2f(obj.term_paper.x) + "," + fmt_2f(obj.term_paper.z) + ",,precision");
        for (int w = 0; w < 30 && st.ball != "Paper" && st.deaths == base_deaths; ++w) st = exec(cur, cmds, "step 10 0");
        if (st.deaths > base_deaths || st.ball != "Paper") { close_cur(); return std::nullopt; }
        const std::string ef_xy = fmt_2f(obj.exit_fan.x) + "," + fmt_2f(obj.exit_fan.z);
        const std::string drop_xy = xy(lon_of(obj.term_stone), track_lat - rail_sgn * 0.84);
        exec(cur, cmds, "steer 220 0 " + drop_xy + ";" + ef_xy + ",,precision");
        exec(cur, cmds, "steer 40 0 " + ef_xy + ",,precision");
        st = exec(cur, cmds, "step 110 0");
        if (st.deaths > base_deaths) { close_cur(); return std::nullopt; }
        const double goal_lon = lon_of(obj.exit_at), ef_lon = lon_of(obj.exit_fan);
        const int align_k = (goal_lon > ef_lon + 0.5) ? fwd_k : (goal_lon < ef_lon - 0.5 ? back_k : 0);
        for (int diag : {12, 10, 14, 8, 16, 6, 18, 0}) {
            auto gf = cur->fork();
            auto gc = cmds;
            btk::runtime::State gs = gf->state();
            if (diag && align_k) gs = exec(gf, gc, "step " + std::to_string(diag) + " " + std::to_string(rail_k | align_k));
            for (int w = 0; w < 11; ++w) {
                if (gs.deaths > base_deaths || gs.checkpoints > base_ck || gs.finished) break;
                gs = exec(gf, gc, "step 40 " + std::to_string(rail_k));
            }
            if (gs.deaths == base_deaths && (gs.checkpoints > base_ck || gs.finished || obj.reached(gs))) {
                close_cur();
                return std::make_pair(std::move(gc), std::move(gf));
            }
            gf->close();
        }
    } catch (...) {
        close_cur();
        throw;
    }
    close_cur();
    return std::nullopt;
}

} // namespace btk::autoplay
