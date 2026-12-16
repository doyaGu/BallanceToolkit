#include "solve_detail.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace btk::autoplay {

using solve_detail::fmt_2f;
using solve_detail::has_rail;
using solve_detail::probe_key_axes;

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

} // namespace btk::autoplay
