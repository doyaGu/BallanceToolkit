#include "solve_detail.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace btk::autoplay {

using solve_detail::fmt_2f;
using solve_detail::has_rail;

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

} // namespace btk::autoplay
