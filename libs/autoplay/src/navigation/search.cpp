#include "btk/autoplay/search.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>

namespace btk::autoplay {

std::vector<std::pair<Node, double>> terrain_neighbours(
    const Terrain& ground,
    Node node) {
    std::vector<std::pair<Node, double>> out;
    const auto cur_hs = ground.layers_at(node.i, node.j);
    if (node.k < 0 || static_cast<std::size_t>(node.k) >= cur_hs.size()) {
        return out;
    }
    const double h = cur_hs[static_cast<std::size_t>(node.k)];

    for (int di = -1; di <= 1; ++di) {
        for (int dj = -1; dj <= 1; ++dj) {
            if (di == 0 && dj == 0) continue;
            const auto adj = ground.layers_at(node.i + di, node.j + dj);
            const int carry = adj.empty() ? kSearchCarry : 1;
            const double step_diag = std::hypot(static_cast<double>(di), static_cast<double>(dj));
            for (int n = 1; n <= carry; ++n) {
                const int32_t ni = node.i + n * di;
                const int32_t nj = node.j + n * dj;
                const auto there = ground.layers_at(ni, nj);
                if (there.empty()) continue;

                bool level = false;
                for (double hh : there) {
                    if (std::abs(hh - h) <= kSearchClimb) {
                        level = true;
                        break;
                    }
                }
                const auto cell_spans = ground.spans_at(ni, nj);
                for (std::size_t kk = 0; kk < there.size(); ++kk) {
                    const double hh = there[kk];
                    const double dh = hh - h;
                    const double max_rise = (n > 1) ? kSearchClimb : kSearchSteep;
                    if (dh < -kSearchDrop || dh > max_rise) continue;
                    const double climb = std::max(0.0, dh - kSearchClimb);
                    const double fall = std::max(0.0, -dh - kSearchClimb);
                    if (n > 1 && fall <= 0.0) continue;
                    if (fall > 0.0 && level) continue;
                    if (fall > 0.0) {
                        bool blocked = false;
                        if (!cell_spans.empty()) {
                            for (const auto& sp : cell_spans) {
                                if (sp.under < h + 0.2 && hh + 0.5 < sp.top) {
                                    blocked = true;
                                    break;
                                }
                            }
                        } else {
                            for (double other : there) {
                                if (hh + 0.5 < other && other < h + 6.0) {
                                    blocked = true;
                                    break;
                                }
                            }
                        }
                        if (blocked) continue;
                    }
                    const double cost =
                        static_cast<double>(n) * step_diag * kCellSize
                        + kSearchFallCost * fall
                        + (fall > kSearchLongFall ? kSearchLongFallCost : 0.0)
                        + kSearchSteepCost * climb;
                    out.emplace_back(Node{ni, nj, static_cast<int32_t>(kk)}, cost);
                }
                break; // stop carrying past first populated cell
            }
        }
    }
    return out;
}

ClearanceMap terrain_clearance(const Terrain& ground) {
    ClearanceMap clear;
    clear.reserve(ground.total_nodes());
    const int r = static_cast<int>(std::ceil(kSearchClear / kCellSize));
    std::vector<std::pair<int, int>> disc;
    for (int di = -r; di <= r; ++di) {
        for (int dj = -r; dj <= r; ++dj) {
            if (di * di + dj * dj <= r * r) {
                disc.emplace_back(di, dj);
            }
        }
    }
    const double inv_disc = disc.empty() ? 1.0 : (1.0 / static_cast<double>(disc.size()));
    for (std::size_t col = 0; col < ground.layers.cell_count(); ++col) {
        const Cell c = unpack_cell(ground.layers.cell_keys[col]);
        const auto hs = ground.layers.col_values(col);
        for (std::size_t k = 0; k < hs.size(); ++k) {
            const double h = hs[k];
            int near_cnt = 0;
            for (const auto& [di, dj] : disc) {
                const auto nhs = ground.layers_at(c.i + di, c.j + dj);
                for (double hh : nhs) {
                    if (std::abs(hh - h) < kSearchLevel) {
                        ++near_cnt;
                        break;
                    }
                }
            }
            clear.insert_or_assign(
                pack_node(Node{c.i, c.j, static_cast<int32_t>(k)}),
                static_cast<double>(near_cnt) * inv_disc);
        }
    }
    return clear;
}

std::optional<Node> terrain_nearest(
    const Terrain& ground,
    btk::core::Vec3d p,
    int reach) noexcept {
    const int32_t i = static_cast<int32_t>(std::floor(p.x / kCellSize));
    const int32_t j = static_cast<int32_t>(std::floor(p.z / kCellSize));
    double best_d = std::numeric_limits<double>::infinity();
    std::optional<Node> best_node;

    const auto here = ground.layers_at(i, j);
    if (!here.empty()) {
        for (std::size_t k = 0; k < here.size(); ++k) {
            const double d = std::abs(here[k] - p.y) * 0.5;
            if (d < best_d) {
                best_d = d;
                best_node = Node{i, j, static_cast<int32_t>(k)};
            }
        }
        if (best_d < 1.0) return best_node;
    }

    const int max_r = (best_d >= static_cast<double>(reach))
        ? reach
        : std::min(reach, static_cast<int>(std::ceil(best_d)));
    best_d = std::numeric_limits<double>::infinity();
    best_node.reset();
    for (int di = -max_r; di <= max_r; ++di) {
        const int32_t ci = i + di;
        for (int dj = -max_r; dj <= max_r; ++dj) {
            const int32_t cj = j + dj;
            const auto hs = ground.layers_at(ci, cj);
            if (hs.empty()) continue;
            const double hd = std::hypot(static_cast<double>(di), static_cast<double>(dj));
            if (hd >= best_d) continue;
            for (std::size_t k = 0; k < hs.size(); ++k) {
                const double d = hd + std::abs(hs[k] - p.y) * 0.5;
                if (d < best_d) {
                    best_d = d;
                    best_node = Node{ci, cj, static_cast<int32_t>(k)};
                }
            }
        }
    }
    return best_node;
}

std::optional<std::vector<btk::core::Vec3d>> terrain_find_path(
    const Terrain& ground,
    const ClearanceMap& clear,
    Node start,
    Node goal) {
    auto estimate = [&](Node n) noexcept {
        return std::hypot(
            static_cast<double>(n.i - goal.i),
            static_cast<double>(n.j - goal.j)) * kCellSize;
    };

    struct OpenItem {
        double f = 0.0;
        double g = 0.0;
        Node node{};
        bool operator>(const OpenItem& o) const noexcept {
            if (f != o.f) return f > o.f;
            if (g != o.g) return g > o.g;
            return o.node < node;
        }
    };

    std::priority_queue<OpenItem, std::vector<OpenItem>, std::greater<OpenItem>> pq;
    btk::core::FlatU64Map<double> best_g;
    btk::core::FlatU64Map<Node> came;
    const uint64_t start_key = pack_node(start);
    best_g.insert_or_assign(start_key, 0.0);
    pq.push(OpenItem{estimate(start), 0.0, start});

    while (!pq.empty()) {
        const OpenItem cur = pq.top();
        pq.pop();
        const uint64_t cur_key = pack_node(cur.node);
        if (cur.node == goal) {
            std::vector<btk::core::Vec3d> rev;
            Node walk = cur.node;
            while (true) {
                const auto hs = ground.layers_at(walk.i, walk.j);
                const double y = (walk.k >= 0 && static_cast<std::size_t>(walk.k) < hs.size())
                    ? hs[static_cast<std::size_t>(walk.k)]
                    : 0.0;
                rev.push_back(btk::core::Vec3d{cell_centre(walk.i), y, cell_centre(walk.j)});
                const uint64_t wk = pack_node(walk);
                if (wk == start_key) break;
                const Node* prev = came.find(wk);
                if (!prev) break;
                walk = *prev;
            }
            std::reverse(rev.begin(), rev.end());
            return rev;
        }
        const double* g_ptr = best_g.find(cur_key);
        if (g_ptr && cur.g > *g_ptr) continue;

        for (const auto& [step, length] : terrain_neighbours(ground, cur.node)) {
            const uint64_t sk = pack_node(step);
            const double* cl_ptr = clear.find(sk);
            const double cl = cl_ptr ? *cl_ptr : 0.0;
            const double weight = 1.0 + kSearchNarrowCost * std::max(0.0, 1.0 - cl);
            const double total = cur.g + length * weight;
            const double* prev_g = best_g.find(sk);
            if (!prev_g || total < *prev_g) {
                best_g.insert_or_assign(sk, total);
                came.insert_or_assign(sk, cur.node);
                pq.push(OpenItem{total + estimate(step), total, step});
            }
        }
    }
    return std::nullopt;
}

} // namespace btk::autoplay
