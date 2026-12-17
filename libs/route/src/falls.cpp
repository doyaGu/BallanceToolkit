#include "btk/route/falls.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>
#include <tuple>

namespace btk::route {

namespace {

std::vector<Box6> merge_tiles(
    const std::map<std::pair<int, int>, double>& tops,
    double tile_size,
    double depth,
    bool swap_axes) {
    std::map<std::pair<int, int>, double> ordered;
    std::set<int> b_vals;
    for (const auto& [ij, top] : tops) {
        const auto key = swap_axes ? std::make_pair(ij.second, ij.first) : ij;
        ordered[key] = top;
        b_vals.insert(key.second);
    }

    std::map<std::tuple<int, int, double>, std::vector<int>> runs;
    for (int b : b_vals) {
        std::vector<int> row;
        for (const auto& [k, _] : ordered) {
            if (k.second == b) row.push_back(k.first);
        }
        std::sort(row.begin(), row.end());
        int start = 0;
        bool in_run = false;
        for (std::size_t k = 0; k < row.size(); ++k) {
            const int a = row[k];
            if (!in_run) { start = a; in_run = true; }
            const bool ends = (k + 1 == row.size()) ||
                              (row[k + 1] != a + 1) ||
                              (ordered[{row[k + 1], b}] != ordered[{a, b}]);
            if (ends) {
                runs[{start, a, ordered[{a, b}]}].push_back(b);
                in_run = false;
            }
        }
    }

    std::vector<Box6> boxes;
    for (auto& [key, rows] : runs) {
        const auto [a0, a1, top] = key;
        std::sort(rows.begin(), rows.end());
        int first = rows[0];
        for (std::size_t k = 0; k < rows.size(); ++k) {
            const int b = rows[k];
            if (k + 1 == rows.size() || rows[k + 1] != b + 1) {
                if (swap_axes) {
                    boxes.push_back({
                        first * tile_size,
                        (b + 1) * tile_size,
                        top - depth,
                        top,
                        a0 * tile_size,
                        (a1 + 1) * tile_size,
                    });
                } else {
                    boxes.push_back({
                        a0 * tile_size,
                        (a1 + 1) * tile_size,
                        top - depth,
                        top,
                        first * tile_size,
                        (b + 1) * tile_size,
                    });
                }
                if (k + 1 < rows.size()) first = rows[k + 1];
            }
        }
    }
    return boxes;
}

} // namespace

std::vector<Box6> subtract_box(const Box6& a, const Box6& b) {
    if (a[1] <= b[0] || b[1] <= a[0] ||
        a[3] <= b[2] || b[3] <= a[2] ||
        a[5] <= b[4] || b[5] <= a[4]) {
        return {a};
    }
    std::vector<Box6> parts;
    Box6 rem = a;
    for (int axis = 0; axis < 3; ++axis) {
        const int lo = axis * 2;
        const int hi = lo + 1;
        if (b[lo] > rem[lo]) {
            Box6 piece = rem;
            piece[hi] = b[lo];
            parts.push_back(piece);
            rem[lo] = b[lo];
        }
        if (b[hi] < rem[hi]) {
            Box6 piece = rem;
            piece[lo] = b[hi];
            parts.push_back(piece);
            rem[hi] = b[hi];
        }
    }
    return parts;
}

std::vector<Box6> subtract_boxes(const std::vector<Box6>& boxes, const std::vector<Box6>& keepouts) {
    std::vector<Box6> cur = boxes;
    for (const auto& keep : keepouts) {
        std::vector<Box6> next;
        for (const auto& box : cur) {
            auto parts = subtract_box(box, keep);
            next.insert(next.end(), parts.begin(), parts.end());
        }
        cur = std::move(next);
    }
    return cur;
}

std::vector<Box6> compute_fall_boxes(
    const std::vector<btk::core::Vec3d>& points,
    double tile_size,
    double clearance,
    double depth,
    double quantum,
    double margin) {
    if (points.empty()) {
        throw std::invalid_argument("no physical floor surfaces found for death zones");
    }
    std::map<std::pair<int, int>, double> lows;
    for (const auto& p : points) {
        const std::pair<int, int> tile{
            static_cast<int>(std::floor(p.x / tile_size)),
            static_cast<int>(std::floor(p.z / tile_size)),
        };
        auto it = lows.find(tile);
        if (it == lows.end() || p.y < it->second) lows[tile] = p.y;
    }

    std::map<std::pair<int, int>, double> tops;
    for (const auto& [tile, low] : lows) {
        tops[tile] = std::floor((low - clearance) / quantum) * quantum;
    }
    const auto base_tops = tops;
    for (const auto& [tile, top] : base_tops) {
        for (int di = -1; di <= 1; ++di) {
            for (int dj = -1; dj <= 1; ++dj) {
                const std::pair<int, int> near{tile.first + di, tile.second + dj};
                if (!lows.contains(near)) {
                    auto it = tops.find(near);
                    if (it == tops.end() || top < it->second) tops[near] = top;
                }
            }
        }
    }

    auto boxes_x = merge_tiles(tops, tile_size, depth, false);
    auto boxes_z = merge_tiles(tops, tile_size, depth, true);
    auto boxes = (boxes_z.size() < boxes_x.size()) ? std::move(boxes_z) : std::move(boxes_x);

    double x0 = boxes[0][0], x1 = boxes[0][1];
    double low = boxes[0][2];
    double z0 = boxes[0][4], z1 = boxes[0][5];
    for (const auto& b : boxes) {
        x0 = std::min(x0, b[0]);
        x1 = std::max(x1, b[1]);
        low = std::min(low, b[2]);
        z0 = std::min(z0, b[4]);
        z1 = std::max(z1, b[5]);
    }
    boxes.push_back({x0 - margin, x1 + margin, low - depth, low, z0 - margin, z1 + margin});
    return boxes;
}

void write_box_obj(const std::filesystem::path& path, const Box6& b) {
    btk::core::MeshBuilder mesh;
    const std::array<btk::core::Vec3d, 8> p = {{
        {b[0], b[2], b[4]},
        {b[1], b[2], b[4]},
        {b[1], b[2], b[5]},
        {b[0], b[2], b[5]},
        {b[0], b[3], b[4]},
        {b[1], b[3], b[4]},
        {b[1], b[3], b[5]},
        {b[0], b[3], b[5]},
    }};
    auto quad = [&](int i0, int i1, int i2, int i3, btk::core::Vec3d n) {
        mesh.add_quad(
            "Default",
            n,
            {p[static_cast<std::size_t>(i0)], {0.0, 0.0}, n},
            {p[static_cast<std::size_t>(i1)], {1.0, 0.0}, n},
            {p[static_cast<std::size_t>(i2)], {1.0, 1.0}, n},
            {p[static_cast<std::size_t>(i3)], {0.0, 1.0}, n});
    };
    quad(0, 3, 2, 1, {0.0, -1.0, 0.0});
    quad(4, 5, 6, 7, {0.0, 1.0, 0.0});
    quad(0, 1, 5, 4, {0.0, 0.0, -1.0});
    quad(2, 3, 7, 6, {0.0, 0.0, 1.0});
    quad(1, 2, 6, 5, {1.0, 0.0, 0.0});
    quad(3, 0, 4, 7, {-1.0, 0.0, 0.0});
    mesh.write_obj(path);
}

} // namespace btk::route
