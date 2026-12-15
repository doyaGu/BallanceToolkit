#include "btk/plan/router.hpp"

#include "btk/core/flat_map.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <queue>

namespace btk::plan {

namespace {

// 0:+X, 1:-Z, 2:-X, 3:+Z (90-deg right turns in left-handed Y-up)
constexpr std::array<std::pair<int, int>, 4> kDirs = {{{1, 0}, {0, -1}, {-1, 0}, {0, 1}}};

uint64_t pack_state(int32_t ix, int32_t iy, int32_t iz, int h) noexcept {
    const uint64_t ux = static_cast<uint64_t>(static_cast<uint32_t>(ix) & 0xFFFFFu);
    const uint64_t uy = static_cast<uint64_t>(static_cast<uint32_t>(iy) & 0xFFFFFu);
    const uint64_t uz = static_cast<uint64_t>(static_cast<uint32_t>(iz) & 0xFFFFFu);
    const uint64_t uh = static_cast<uint64_t>(h & 3);
    return (ux << 44) | (uy << 24) | (uz << 4) | uh;
}

bool point_blocked(btk::core::Vec3d p, const std::vector<btk::route::Box6>& occupied) noexcept {
    for (const auto& b : occupied) {
        if (p.x >= b[0] && p.x <= b[1] &&
            p.y >= b[2] && p.y <= b[3] &&
            p.z >= b[4] && p.z <= b[5]) {
            return true;
        }
    }
    return false;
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
    const double gs = std::max(0.5, profile.grid_step);
    const double vs = std::max(0.5, profile.vertical_step);
    const int max_exp = (max_expansions_override > 0) ? max_expansions_override : profile.max_expansions;

    const int32_t sx = static_cast<int32_t>(std::llround(start_pos.x / gs));
    const int32_t sy = static_cast<int32_t>(std::llround(start_pos.y / vs));
    const int32_t sz = static_cast<int32_t>(std::llround(start_pos.z / gs));
    const int sh = ((start_heading_idx % 4) + 4) % 4;

    const int32_t gx = static_cast<int32_t>(std::llround(goal_pos.x / gs));
    const int32_t gy = static_cast<int32_t>(std::llround(goal_pos.y / vs));
    const int32_t gz = static_cast<int32_t>(std::llround(goal_pos.z / gs));
    const int gh = ((goal_heading_idx % 4) + 4) % 4;

    auto heuristic = [&](int32_t ix, int32_t iy, int32_t iz) noexcept {
        return (std::abs(ix - gx) + std::abs(iz - gz)) * gs +
               std::abs(iy - gy) * vs * profile.vertical_heuristic_weight;
    };

    struct NodeRec {
        int32_t ix = 0, iy = 0, iz = 0;
        int h = 0;
        double g = 0.0;
        int parent = -1;
    };
    struct OpenItem {
        double f = 0.0;
        double g = 0.0;
        int id = 0;
        bool operator>(const OpenItem& o) const noexcept {
            if (f != o.f) return f > o.f;
            return g > o.g;
        }
    };

    std::vector<NodeRec> pool;
    pool.reserve(static_cast<std::size_t>(std::min(max_exp, 4096)));
    btk::core::FlatU64Map<double> best_g;
    std::priority_queue<OpenItem, std::vector<OpenItem>, std::greater<OpenItem>> pq;

    pool.push_back(NodeRec{sx, sy, sz, sh, 0.0, -1});
    best_g.insert_or_assign(pack_state(sx, sy, sz, sh), 0.0);
    pq.push(OpenItem{heuristic(sx, sy, sz), 0.0, 0});

    int expansions = 0;
    while (!pq.empty() && expansions < max_exp) {
        const auto cur_item = pq.top();
        pq.pop();
        const NodeRec cur = pool[static_cast<std::size_t>(cur_item.id)];
        const uint64_t ckey = pack_state(cur.ix, cur.iy, cur.iz, cur.h);
        if (const double* bg = best_g.find(ckey); bg && cur.g > *bg + 1e-9) continue;
        ++expansions;

        if (cur.ix == gx && cur.iy == gy && cur.iz == gz && (goal_heading_idx < 0 || cur.h == gh)) {
            RoutedCorridor res;
            res.expansions = expansions;
            res.cost = cur.g;
            for (int walk = cur_item.id; walk >= 0; walk = pool[static_cast<std::size_t>(walk)].parent) {
                const auto& r = pool[static_cast<std::size_t>(walk)];
                res.steps.push_back(CorridorStep{{r.ix * gs, r.iy * vs, r.iz * gs}, r.h});
            }
            std::reverse(res.steps.begin(), res.steps.end());
            return res;
        }

        // Transitions: forward (level/up/down), turn left, turn right
        for (int dh : {0, -1, 1}) {
            const int nh = (cur.h + dh + 4) % 4;
            const auto [dx, dz] = kDirs[static_cast<std::size_t>(nh)];
            const double turn_c = (dh == 0) ? 0.0 : profile.turn_penalty;
            for (int dy : {0, -1, 1}) {
                if (dh != 0 && dy != 0) continue; // no sloped sharp turns
                const int32_t nix = cur.ix + dx;
                const int32_t niy = cur.iy + dy;
                const int32_t niz = cur.iz + dz;
                const btk::core::Vec3d wpos{nix * gs, niy * vs, niz * gs};
                if ((nix != gx || niy != gy || niz != gz) && point_blocked(wpos, occupied)) continue;
                const double ng = cur.g + gs + std::abs(dy) * vs * 1.5 + turn_c;
                const uint64_t nkey = pack_state(nix, niy, niz, nh);
                const double* prev = best_g.find(nkey);
                if (!prev || ng < *prev - 1e-9) {
                    best_g.insert_or_assign(nkey, ng);
                    const int nid = static_cast<int>(pool.size());
                    pool.push_back(NodeRec{nix, niy, niz, nh, ng, cur_item.id});
                    pq.push(OpenItem{ng + heuristic(nix, niy, niz), ng, nid});
                }
            }
        }
    }
    return std::nullopt;
}

} // namespace btk::plan
