#include "solve_detail.hpp"
#include "btk/autoplay/goal_policy.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <unordered_set>
#include <utility>
#include <vector>

namespace btk::autoplay {

using solve_detail::fmt_2f;
using solve_detail::has_rail;

namespace {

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

} // namespace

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

} // namespace btk::autoplay
