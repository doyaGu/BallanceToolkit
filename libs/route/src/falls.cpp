#include "btk/route/falls.hpp"

#include "btk/core/embedded_assets.hpp"
#include "btk/core/gltf.hpp"
#include "btk/core/json_util.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <regex>
#include <set>
#include <stdexcept>
#include <tuple>

namespace btk::route {

namespace {

bool is_decorative_tower_name(std::string_view name) {
    static const std::regex kDecorativeRe(R"((?:^|_)(?:Tower|Floor_Columns_Top)(?:_?\d+)?$)");
    return std::regex_search(name.begin(), name.end(), kDecorativeRe);
}

void rasterize_triangle_cells(
    const btk::core::Triangle& tri,
    double tile_size,
    std::map<std::pair<int, int>, double>& lows) {
    constexpr double kBallPad = 4.0;
    const double x0 = std::min({tri.points[0].x, tri.points[1].x, tri.points[2].x}) - kBallPad;
    const double x1 = std::max({tri.points[0].x, tri.points[1].x, tri.points[2].x}) + kBallPad;
    const double z0 = std::min({tri.points[0].z, tri.points[1].z, tri.points[2].z}) - kBallPad;
    const double z1 = std::max({tri.points[0].z, tri.points[1].z, tri.points[2].z}) + kBallPad;
    const double low = std::min({tri.points[0].y, tri.points[1].y, tri.points[2].y});

    const int ix0 = static_cast<int>(std::floor(x0 / tile_size));
    const int ix1 = static_cast<int>(std::floor(x1 / tile_size));
    const int iz0 = static_cast<int>(std::floor(z0 / tile_size));
    const int iz1 = static_cast<int>(std::floor(z1 / tile_size));
    const int64_t nx = static_cast<int64_t>(ix1) - ix0 + 1;
    const int64_t nz = static_cast<int64_t>(iz1) - iz0 + 1;
    if (nx <= 0 || nz <= 0 || nx > 200000 || nz > 200000 || nx * nz > 200000) {
        throw std::invalid_argument("death-zone footprint exceeds 200000 cells");
    }
    for (int i = ix0; i <= ix1; ++i) {
        for (int j = iz0; j <= iz1; ++j) {
            const std::pair<int, int> key{i, j};
            auto it = lows.find(key);
            if (it == lows.end()) {
                if (lows.size() >= 200000) {
                    throw std::invalid_argument("death-zone footprint exceeds 200000 cells");
                }
                lows.emplace(key, low);
            } else if (low < it->second) {
                it->second = low;
            }
        }
    }
}

std::array<double, 6> balloon_departure_bounds() {
    std::array<double, 6> bounds{-22.0, 150.0, -5.0, 22.0, -20.0, 20.0};
    if (auto txt = btk::core::load_asset_text("data/resource_catalog.json"); txt.has_value()) {
        try {
            auto doc = btk::core::JsonDoc::parse(*txt);
            yyjson_val* res = yyjson_obj_get(doc.root(), "resources");
            yyjson_val* bal = res ? yyjson_obj_get(res, "Balloon") : nullptr;
            yyjson_val* rt = bal ? yyjson_obj_get(bal, "runtime") : nullptr;
            yyjson_val* dep = rt ? yyjson_obj_get(rt, "departure") : nullptr;
            yyjson_val* bv = dep ? yyjson_obj_get(dep, "bounds") : nullptr;
            if (bv && yyjson_is_arr(bv) && yyjson_arr_size(bv) >= 6) {
                for (std::size_t i = 0; i < 6; ++i) {
                    bounds[i] = yyjson_get_num(yyjson_arr_get(bv, i));
                }
            }
        } catch (...) {
        }
    }
    return bounds;
}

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

std::vector<btk::core::Triangle> transform_triangles(
    const std::vector<btk::core::Triangle>& tris,
    btk::core::Vec3d position,
    double turn_deg) {
    if (std::abs(turn_deg) <= 1e-12 &&
        position.x == 0.0 && position.y == 0.0 && position.z == 0.0) {
        return tris;
    }
    std::vector<btk::core::Triangle> out;
    out.reserve(tris.size());
    for (const auto& t : tris) {
        btk::core::Triangle wt = t;
        for (std::size_t i = 0; i < 3; ++i) {
            wt.points[i] = btk::core::transform_point_vt(t.points[i], 1.0, turn_deg, position);
            if (wt.normals.has_value()) {
                (*wt.normals)[i] = btk::core::transform_dir_vt((*t.normals)[i], turn_deg);
            }
        }
        out.push_back(std::move(wt));
    }
    return out;
}

std::vector<btk::core::Vec3d> surface_cells(
    const std::vector<btk::core::Triangle>& tris,
    double tile_size) {
    if (tile_size <= 0.0) {
        throw std::invalid_argument("surface_cells tile_size must be > 0");
    }
    std::map<std::pair<int, int>, double> lows;
    for (const auto& tri : tris) {
        rasterize_triangle_cells(tri, tile_size, lows);
    }
    std::vector<btk::core::Vec3d> cells;
    cells.reserve(lows.size());
    for (const auto& [ij, y] : lows) {
        cells.push_back({(ij.first + 0.5) * tile_size, y, (ij.second + 0.5) * tile_size});
    }
    return cells;
}

std::vector<btk::core::Vec3d> surface_cells(
    const std::vector<FallSurfaceObject>& objects,
    double tile_size) {
    if (tile_size <= 0.0) {
        throw std::invalid_argument("surface_cells tile_size must be > 0");
    }
    std::map<std::pair<int, int>, double> lows;
    for (const auto& obj : objects) {
        bool is_phys = false;
        for (const auto& g : obj.groups) {
            if (g == "Phys_Floors" || g == "Phys_FloorRails" || g == "Phys_FloorStopper") {
                is_phys = true;
                break;
            }
        }
        if (!is_phys) continue;
        if (!obj.name.empty() && is_decorative_tower_name(obj.name)) continue;
        for (const auto& tri : obj.triangles) {
            rasterize_triangle_cells(tri, tile_size, lows);
        }
    }
    std::vector<btk::core::Vec3d> cells;
    cells.reserve(lows.size());
    for (const auto& [ij, y] : lows) {
        cells.push_back({(ij.first + 0.5) * tile_size, y, (ij.second + 0.5) * tile_size});
    }
    return cells;
}

std::vector<Box6> compute_fall_boxes_from_triangles(
    const std::vector<btk::core::Triangle>& tris,
    double tile_size,
    double clearance,
    double depth,
    double quantum,
    double margin) {
    auto cells = surface_cells(tris, tile_size);
    if (!cells.empty()) {
        return compute_fall_boxes(cells, tile_size, clearance, depth, quantum, margin);
    }
    std::vector<btk::core::Vec3d> raw_pts;
    raw_pts.reserve(tris.size() * 3);
    for (const auto& t : tris) {
        for (const auto& p : t.points) raw_pts.push_back(p);
    }
    return compute_fall_boxes(raw_pts, tile_size, clearance, depth, quantum, margin);
}

std::vector<Box6> ball_keepout_boxes(
    btk::core::Vec3d balloon_pos,
    btk::core::Heading2 balloon_heading) {
    const auto bounds = balloon_departure_bounds();
    const double back = bounds[0];
    const double forward = bounds[1];
    const double low = bounds[2];
    const double high = bounds[3];
    const double left = bounds[4];
    const double right = bounds[5];

    const double along_min = std::max(back, -12.0);
    const double along_max = forward;
    const double side_min = std::max(left, -12.0);
    const double side_max = std::min(right, 12.0);
    const bool cardinal = std::abs(balloon_heading.x) < 1e-6 || std::abs(balloon_heading.y) < 1e-6;
    const double step = cardinal ? (along_max - along_min) : 25.0;

    std::vector<Box6> result;
    double a = along_min;
    while (a < along_max - 1e-6) {
        const double b = std::min(a + step, along_max);
        double x0 = std::numeric_limits<double>::infinity();
        double x1 = -std::numeric_limits<double>::infinity();
        double z0 = std::numeric_limits<double>::infinity();
        double z1 = -std::numeric_limits<double>::infinity();
        for (double along : {a, b}) {
            for (double side : {side_min, side_max}) {
                // Virtools LH Y-up: right(d) = (d.y, -d.x)
                const double wx = balloon_pos.x + balloon_heading.x * along + balloon_heading.y * side;
                const double wz = balloon_pos.z + balloon_heading.y * along - balloon_heading.x * side;
                x0 = std::min(x0, wx);
                x1 = std::max(x1, wx);
                z0 = std::min(z0, wz);
                z1 = std::max(z1, wz);
            }
        }
        result.push_back({x0, x1, balloon_pos.y + low, balloon_pos.y + high, z0, z1});
        a = b;
    }
    return result;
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
