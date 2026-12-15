#include "btk/kit/floors.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace btk::kit {

int Floors::grid_index(double value, double offset) const {
    const double cells = (value - offset) / kFloorCell;
    const int idx = static_cast<int>(std::llround(cells));
    if (std::abs(cells - static_cast<double>(idx)) > 1e-6) {
        throw std::invalid_argument(std::to_string(value) + " is not on the 2.5-unit grid");
    }
    return idx;
}

std::array<int, 4> Floors::make_rect(double x0, double z0, double x1, double z1) const {
    int i0 = grid_index(x0, ox_);
    int i1 = grid_index(x1, ox_);
    int j0 = grid_index(z0, oz_);
    int j1 = grid_index(z1, oz_);
    if (i0 > i1) std::swap(i0, i1);
    if (j0 > j1) std::swap(j0, j1);
    if (i0 == i1 || j0 == j1) {
        throw std::invalid_argument("a floor needs at least one cell");
    }
    return {i0, j0, i1, j1};
}

std::size_t Floors::add_piece(FloorPiece piece) {
    const std::size_t idx = pieces_.size();
    for (int i = piece.rect[0]; i < piece.rect[2]; ++i) {
        for (int j = piece.rect[1]; j < piece.rect[3]; ++j) {
            if (cells_.contains({i, j})) {
                throw std::invalid_argument(
                    "floors overlap at cell (" + std::to_string(i) + ", " + std::to_string(j) + ")");
            }
            cells_[{i, j}] = idx;
        }
    }
    pieces_.push_back(std::move(piece));
    return idx;
}

std::size_t Floors::area(double x0, double z0, double x1, double z1, double y) {
    return add_piece(FloorPiece{"area", make_rect(x0, z0, x1, z1), y, y, 0, false});
}

std::size_t Floors::road(
    double x0,
    double z0,
    double x1,
    double z1,
    double y0,
    std::optional<double> y1,
    std::optional<char> along) {
    const auto rect = make_rect(x0, z0, x1, z1);
    int axis = 0;
    if (!along.has_value()) {
        axis = ((rect[2] - rect[0]) >= (rect[3] - rect[1])) ? 0 : 1;
    } else if (*along == 'x' || *along == 'X') {
        axis = 0;
    } else if (*along == 'z' || *along == 'Z') {
        axis = 1;
    } else {
        throw std::invalid_argument("along must be 'x' or 'z'");
    }
    const bool reverse = (axis == 0) ? (x0 > x1) : (z0 > z1);
    return add_piece(FloorPiece{"road", rect, y0, y1.value_or(y0), axis, reverse});
}

void Floors::open_edge(double x0, double z0, double x1, double z1) {
    int i0 = grid_index(x0, ox_);
    int i1 = grid_index(x1, ox_);
    int j0 = grid_index(z0, oz_);
    int j1 = grid_index(z1, oz_);
    if (i0 > i1) std::swap(i0, i1);
    if (j0 > j1) std::swap(j0, j1);
    if (i0 == i1) {
        for (int j = j0; j < j1; ++j) open_.insert({0, i0, j});
    } else if (j0 == j1) {
        for (int i = i0; i < i1; ++i) open_.insert({1, i, j0});
    } else {
        throw std::invalid_argument("an open edge runs along X or Z");
    }
}

void Floors::dock(double x0, double z0, double x1, double z1) {
    int i0 = grid_index(x0, ox_);
    int i1 = grid_index(x1, ox_);
    int j0 = grid_index(z0, oz_);
    int j1 = grid_index(z1, oz_);
    if (i0 > i1) std::swap(i0, i1);
    if (j0 > j1) std::swap(j0, j1);
    if (i0 == i1 && j1 - j0 == 2) {
        FloorPiece road{"road", {i0, j0, i0 + 1, j1}, 0.0, 0.0, 0, false};
        for (int j = j0; j < j1; ++j) docks_[{0, i0, j}] = road;
    } else if (j0 == j1 && i1 - i0 == 2) {
        FloorPiece road{"road", {i0, j0, i1, j0 + 1}, 0.0, 0.0, 1, false};
        for (int i = i0; i < i1; ++i) docks_[{1, i, j0}] = road;
    } else {
        throw std::invalid_argument("a rail meets a floor across two cells, along X or Z");
    }
}

void Floors::hole(double x0, double z0, double x1, double z1) {
    const auto rect = make_rect(x0, z0, x1, z1);
    for (int i = rect[0]; i < rect[2]; ++i) {
        for (int j = rect[1]; j < rect[3]; ++j) {
            bool bad = !cells_.contains({i, j});
            if (!bad) {
                for (int ci : {i, i + 1}) {
                    for (int cj : {j, j + 1}) {
                        if (is_raised(ci, cj)) bad = true;
                    }
                }
            }
            if (bad) {
                throw std::invalid_argument(
                    "a hole goes in a floor's flat inside, not at (" +
                    std::to_string(i) + ", " + std::to_string(j) + ")");
            }
            holes_.insert({i, j});
        }
    }
}

std::pair<GridCell, GridCell> Floors::edge_sides(GridEdge edge) noexcept {
    const auto [kind, i, j] = edge;
    return (kind == 0) ? std::make_pair(GridCell{i - 1, j}, GridCell{i, j})
                       : std::make_pair(GridCell{i, j - 1}, GridCell{i, j});
}

std::pair<Floors::EdgeKind, const FloorPiece*> Floors::join_edge(GridEdge edge) const {
    const auto [ca, cb] = edge_sides(edge);
    const auto ita = cells_.find(ca);
    const auto itb = cells_.find(cb);
    const bool has_a = (ita != cells_.end());
    const bool has_b = (itb != cells_.end());
    if (!has_a && !has_b) return {EdgeKind::None, nullptr};
    if (!has_a || !has_b) {
        if (open_.contains(edge)) return {EdgeKind::Open, nullptr};
        const auto dit = docks_.find(edge);
        if (dit == docks_.end()) return {EdgeKind::Outline, nullptr};
        const FloorPiece& piece = pieces_[has_a ? ita->second : itb->second];
        const FloorPiece& rail = dit->second;
        if (piece.kind == "road" && piece.axis == std::get<0>(edge) && piece.width() == rail.width()) {
            return {EdgeKind::Dock, nullptr};
        }
        return {EdgeKind::Gap, &rail};
    }
    if (ita->second == itb->second) return {EdgeKind::Inside, nullptr};
    const FloorPiece& pa = pieces_[ita->second];
    const FloorPiece& pb = pieces_[itb->second];
    const auto [kind, i, j] = edge;
    if (pa.kind == "area" && pb.kind == "area") return {EdgeKind::Inside, nullptr};
    const FloorPiece* road = nullptr;
    if (pa.kind == "road" && pb.kind == "road") {
        if (kind != pa.axis || kind != pb.axis || pa.width() == pb.width()) {
            return {EdgeKind::Inside, nullptr};
        }
        road = (pa.width() < pb.width()) ? &pa : &pb;
    } else {
        road = (pa.kind == "road") ? &pa : &pb;
        if (kind != road->axis) return {EdgeKind::Seam, road};
    }
    const double across = (kind == 0) ? static_cast<double>(2 * j + 1)
                                      : static_cast<double>(2 * i + 1);
    if (std::abs(across - road->middle()) < kFloorNarrow / kFloorCell) {
        return {EdgeKind::Gap, road};
    }
    return {EdgeKind::Seam, road};
}

Floors::EdgeKind Floors::edge_kind(GridEdge edge) const {
    return join_edge(edge).first;
}

std::array<GridEdge, 4> Floors::vertex_edges(int i, int j) noexcept {
    return {
        GridEdge{0, i, j - 1},
        GridEdge{0, i, j},
        GridEdge{1, i - 1, j},
        GridEdge{1, i, j},
    };
}

bool Floors::is_raised(int i, int j) const {
    for (const auto& e : vertex_edges(i, j)) {
        const auto k = edge_kind(e);
        if (k == EdgeKind::Outline || k == EdgeKind::Seam) return true;
    }
    return false;
}

double Floors::vertex_height(int i, int j) const {
    std::vector<double> heights;
    for (const auto& p : pieces_) {
        if (p.contains_vertex(i, j)) heights.push_back(p.height(i, j));
    }
    if (heights.empty()) return 0.0;
    const auto [mn, mx] = std::minmax_element(heights.begin(), heights.end());
    if (*mx - *mn > 1e-4) {
        const auto [px, pz] = grid_point(i, j);
        throw std::invalid_argument(
            "floors meet at different heights at (" + std::to_string(px) + ", " + std::to_string(pz) + ")");
    }
    return heights[0] + (is_raised(i, j) ? kFloorRise : 0.0);
}

std::pair<double, double> Floors::grid_point(int i, int j) const noexcept {
    return {ox_ + i * kFloorCell, oz_ + j * kFloorCell};
}

void Floors::build(
    btk::core::MeshBuilder& mesh,
    const std::set<std::size_t>* piece_indices) const {
    for (const auto& [cell, index] : cells_) {
        if ((piece_indices == nullptr || piece_indices->contains(index)) && !holes_.contains(cell)) {
            emit_cell(mesh, cell.first, cell.second, pieces_[index]);
        }
    }
    for (const auto& [cell, index] : cells_) {
        if (piece_indices != nullptr && !piece_indices->contains(index)) continue;
        const int i = cell.first;
        const int j = cell.second;
        const std::array<std::pair<GridEdge, std::pair<int, int>>, 4> sides = {{
            {{0, i, j}, {-1, 0}},
            {{0, i + 1, j}, {1, 0}},
            {{1, i, j}, {0, -1}},
            {{1, i, j + 1}, {0, 1}},
        }};
        for (const auto& [edge, outward] : sides) {
            if (edge_kind(edge) == EdgeKind::Outline) {
                emit_wall(mesh, edge, outward, false);
            } else if (docks_.contains(edge)) {
                emit_wall(mesh, edge, outward, true);
            }
        }
    }
}

void Floors::emit_cell(
    btk::core::MeshBuilder& mesh, int i, int j, const FloorPiece& piece) const {
    const std::array<GridCell, 4> corners = {{{i, j}, {i + 1, j}, {i + 1, j + 1}, {i, j + 1}}};
    std::array<bool, 4> raised{};
    int count = 0;
    for (std::size_t k = 0; k < 4; ++k) {
        raised[k] = is_raised(corners[k].first, corners[k].second);
        if (raised[k]) ++count;
    }
    const std::array<GridEdge, 4> edges = {
        GridEdge{1, i, j},
        GridEdge{0, i + 1, j},
        GridEdge{1, i, j + 1},
        GridEdge{0, i, j},
    };
    std::array<std::pair<EdgeKind, const FloorPiece*>, 4> joins;
    std::optional<int> gap;
    for (int k = 0; k < 4; ++k) {
        joins[static_cast<std::size_t>(k)] = join_edge(edges[static_cast<std::size_t>(k)]);
        if (!gap.has_value() && joins[static_cast<std::size_t>(k)].first == EdgeKind::Gap) {
            gap = k;
        }
    }
    std::optional<int> side;
    if (count == 2) {
        for (int k = 0; k < 4; ++k) {
            if (raised[static_cast<std::size_t>(k)] && raised[static_cast<std::size_t>((k + 1) % 4)]) {
                side = k;
                break;
            }
        }
    }
    if (gap.has_value() &&
        (raised[static_cast<std::size_t>((*gap + 2) % 4)] ||
         raised[static_cast<std::size_t>((*gap + 3) % 4)])) {
        gap.reset();
    }

    std::string_view material;
    if (count == 0) material = "Floor_Top_Boderless";
    else if (gap.has_value()) material = "Floor_Top_ProfileFlat";
    else if (piece.kind == "area") material = "Floor_Top_Flat";
    else if (count == 3) material = "Floor_Top_ProfileFlat";
    else material = "Floor_Top_Profile";

    const double across = (material == "Floor_Top_Flat") ? 1.0 : 0.5;
    std::array<btk::core::Vec3d, 4> xyz{};
    for (std::size_t k = 0; k < 4; ++k) {
        const auto [x, z] = grid_point(corners[k].first, corners[k].second);
        xyz[k] = {x, vertex_height(corners[k].first, corners[k].second), z};
    }

    auto axis_of = [&](int k0, int k1) noexcept {
        return (corners[static_cast<std::size_t>(k0)].second == corners[static_cast<std::size_t>(k1)].second) ? 0 : 1;
    };
    auto side_uv = [&](int k, int along, bool far) noexcept -> btk::core::Vec2d {
        const auto& p = xyz[static_cast<std::size_t>(k)];
        const double u = raised[static_cast<std::size_t>(k)]
            ? (far ? 1.0 : 0.0)
            : (far ? (1.0 - across) : across);
        return {u, ((along == 0) ? p.x : p.z) / kFloorRepeat};
    };

    struct TriEntry {
        std::array<int, 3> idx;
        std::array<btk::core::Vec2d, 4> uv;
    };
    std::vector<TriEntry> triangles;

    if (count == 0) {
        std::array<btk::core::Vec2d, 4> uv{};
        for (int k = 0; k < 4; ++k) {
            uv[static_cast<std::size_t>(k)] = {
                xyz[static_cast<std::size_t>(k)].x / kFloorRepeat,
                xyz[static_cast<std::size_t>(k)].z / kFloorRepeat,
            };
        }
        triangles.push_back({{0, 1, 2}, uv});
        triangles.push_back({{0, 2, 3}, uv});
    } else if (gap.has_value()) {
        const FloorPiece* road = joins[static_cast<std::size_t>(*gap)].second;
        const int k0 = *gap;
        const int k1 = (*gap + 1) % 4;
        const int line = axis_of(k0, k1);
        const double offset = (line == 0) ? ox_ : oz_;
        const double start = offset + road->middle() * kFloorCell / 2.0 - kFloorNarrow / 2.0;
        std::array<btk::core::Vec2d, 4> uv{};
        for (int k = 0; k < 4; ++k) {
            const bool on_line = (k == k0 || k == k1);
            const double at = (line == 0) ? xyz[static_cast<std::size_t>(k)].x
                                          : xyz[static_cast<std::size_t>(k)].z;
            uv[static_cast<std::size_t>(k)] = {(at - start) / kFloorNarrow, on_line ? 0.0 : 1.0};
        }
        const int middle = (std::abs(uv[static_cast<std::size_t>(k0)].x - 0.5) < 1e-6) ? k0 : k1;
        const int edge_end = (middle == k0) ? k1 : k0;
        int far = 0;
        for (int k = 0; k < 4; ++k) {
            if (k != k0 && k != k1 &&
                std::abs(uv[static_cast<std::size_t>(k)].x - uv[static_cast<std::size_t>(edge_end)].x) < 1e-6) {
                far = k;
                break;
            }
        }
        int rest[2];
        int ri = 0;
        for (int k = 0; k < 4; ++k) {
            if (k != middle && k != far) rest[ri++] = k;
        }
        triangles.push_back({{middle, far, rest[0]}, uv});
        triangles.push_back({{middle, far, rest[1]}, uv});
    } else if (side.has_value()) {
        const int along = axis_of(*side, (*side + 1) % 4);
        const bool far = (*side == 1 || *side == 2);
        std::array<btk::core::Vec2d, 4> uv{};
        for (int k = 0; k < 4; ++k) uv[static_cast<std::size_t>(k)] = side_uv(k, along, far);
        triangles.push_back({{0, 1, 2}, uv});
        triangles.push_back({{0, 2, 3}, uv});
    } else if (count == 3 && material == "Floor_Top_ProfileFlat") {
        int odd = 0;
        for (int k = 0; k < 4; ++k) {
            if (!raised[static_cast<std::size_t>(k)]) { odd = k; break; }
        }
        const int far = (odd + 2) % 4;
        std::array<btk::core::Vec2d, 4> uv{};
        for (int k = 0; k < 4; ++k) {
            uv[static_cast<std::size_t>(k)] = {(k == odd) ? 0.5 : 0.0, (k == far) ? 0.76 : 0.0};
        }
        const int a = odd, b = (odd + 1) % 4, c = (odd + 2) % 4, d = (odd + 3) % 4;
        triangles.push_back({{a, b, c}, uv});
        triangles.push_back({{a, c, d}, uv});
    } else if (count == 1 || count == 3) {
        const bool want = (count == 1);
        int odd = 0;
        for (int k = 0; k < 4; ++k) {
            if (raised[static_cast<std::size_t>(k)] == want) { odd = k; break; }
        }
        const int a = odd, b = (odd + 1) % 4, c = (odd + 2) % 4, d = (odd + 3) % 4;
        for (const auto& tri : {std::array<int, 3>{a, b, c}, std::array<int, 3>{a, c, d}}) {
            const int along = axis_of(tri[1], tri[2]);
            std::array<btk::core::Vec2d, 4> uv{};
            for (int k = 0; k < 4; ++k) uv[static_cast<std::size_t>(k)] = side_uv(k, along, false);
            triangles.push_back({tri, uv});
        }
    } else {
        std::array<btk::core::Vec2d, 4> uv{};
        for (int k = 0; k < 4; ++k) {
            uv[static_cast<std::size_t>(k)] = {
                raised[static_cast<std::size_t>(k)] ? 0.0 : across,
                xyz[static_cast<std::size_t>(k)].x / kFloorRepeat,
            };
        }
        triangles.push_back({{0, 1, 2}, uv});
        triangles.push_back({{0, 2, 3}, uv});
    }

    for (const auto& te : triangles) {
        mesh.add_triangle(
            material,
            kFloorUp,
            btk::core::MeshCorner{xyz[static_cast<std::size_t>(te.idx[0])], te.uv[static_cast<std::size_t>(te.idx[0])], std::nullopt},
            btk::core::MeshCorner{xyz[static_cast<std::size_t>(te.idx[1])], te.uv[static_cast<std::size_t>(te.idx[1])], std::nullopt},
            btk::core::MeshCorner{xyz[static_cast<std::size_t>(te.idx[2])], te.uv[static_cast<std::size_t>(te.idx[2])], std::nullopt});
    }
    for (const auto& te : triangles) {
        auto under = [&](int k) {
            const auto& p = xyz[static_cast<std::size_t>(k)];
            return btk::core::MeshCorner{{p.x, p.y - kFloorWall, p.z}, {p.x / kFloorRepeat, p.z / kFloorRepeat}, std::nullopt};
        };
        mesh.add_triangle("Floor_Side", kFloorDown, under(te.idx[0]), under(te.idx[1]), under(te.idx[2]));
    }
}

void Floors::emit_wall(
    btk::core::MeshBuilder& mesh,
    GridEdge edge,
    std::pair<int, int> outward,
    bool level) const {
    const auto [kind, i, j] = edge;
    const std::array<GridCell, 2> ends = (kind == 0)
        ? std::array<GridCell, 2>{{{i, j}, {i, j + 1}}}
        : std::array<GridCell, 2>{{{i, j}, {i + 1, j}}};
    const std::array<double, 2> top = {
        vertex_height(ends[0].first, ends[0].second),
        vertex_height(ends[1].first, ends[1].second),
    };
    const double max_top = std::max(top[0], top[1]);
    const std::array<double, 2> bottom = level
        ? std::array<double, 2>{max_top - kFloorWall, max_top - kFloorWall}
        : std::array<double, 2>{top[0] - kFloorWall, top[1] - kFloorWall};

    std::array<btk::core::MeshCorner, 4> corners{};
    for (std::size_t k = 0; k < 2; ++k) {
        const auto [x, z] = grid_point(ends[k].first, ends[k].second);
        const double along = ((kind == 0) ? z : x) / kFloorRepeat;
        corners[k] = {{x, top[k], z}, {0.0, along}, std::nullopt};
    }
    for (std::size_t k = 0; k < 2; ++k) {
        const std::size_t r = 1 - k;
        const auto [x, z] = grid_point(ends[r].first, ends[r].second);
        const double along = ((kind == 0) ? z : x) / kFloorRepeat;
        corners[2 + k] = {{x, bottom[r], z}, {(top[r] - bottom[r]) / kFloorRepeat, along}, std::nullopt};
    }
    mesh.add_quad(
        "Floor_Side",
        {static_cast<double>(outward.first), 0.0, static_cast<double>(outward.second)},
        corners[0], corners[1], corners[2], corners[3]);
}

} // namespace btk::kit
