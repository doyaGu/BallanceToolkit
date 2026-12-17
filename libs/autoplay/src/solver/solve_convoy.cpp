#include "solve_detail.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace btk::autoplay {

using solve_detail::fmt_2f;
using solve_detail::has_rail;
using solve_detail::probe_key_axes;

namespace {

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
