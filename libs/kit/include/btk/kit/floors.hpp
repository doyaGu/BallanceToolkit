#pragma once

#include "btk/core/obj.hpp"
#include "btk/core/types.hpp"

#include <array>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace btk::kit {

inline constexpr double kFloorCell = 2.5;
inline constexpr double kFloorRise = 0.7;
inline constexpr double kFloorWall = 5.0;
inline constexpr double kFloorRepeat = 5.0;
inline constexpr double kFloorNarrow = 2.0 * kFloorCell;

inline constexpr btk::core::Vec3d kFloorUp{0.0, 1.0, 0.0};
inline constexpr btk::core::Vec3d kFloorDown{0.0, -1.0, 0.0};

struct FloorPiece {
    std::string kind; // "area" or "road"
    std::array<int, 4> rect{}; // i0, j0, i1, j1
    double y0 = 0.0;
    double y1 = 0.0;
    int axis = 0; // 0: X, 1: Z
    bool reverse = false;

    bool contains_vertex(int i, int j) const noexcept {
        return rect[0] <= i && i <= rect[2] && rect[1] <= j && j <= rect[3];
    }

    double height(int i, int j) const noexcept {
        if (y0 == y1) return y0;
        const int lo = (axis == 0) ? rect[0] : rect[1];
        const int hi = (axis == 0) ? rect[2] : rect[3];
        const int at = (axis == 0) ? i : j;
        double t = static_cast<double>(at - lo) / static_cast<double>(hi - lo);
        if (reverse) t = 1.0 - t;
        return y0 + (y1 - y0) * t;
    }

    int width() const noexcept {
        return (axis == 0) ? (rect[3] - rect[1]) : (rect[2] - rect[0]);
    }

    double middle() const noexcept {
        return (axis == 0) ? static_cast<double>(rect[1] + rect[3])
                           : static_cast<double>(rect[0] + rect[2]);
    }
};

using GridCell = std::pair<int, int>;
using GridEdge = std::tuple<int, int, int>; // (kind: 0=const-i, 1=const-j; i; j)

/// Grid-aligned floor builder matching `ballance.kit.floors.Floors`.
class Floors {
public:
    explicit Floors(std::pair<double, double> origin = {0.0, 0.0}) noexcept
        : ox_(origin.first), oz_(origin.second) {}

    /// Adds a flat area rectangle and returns its piece index.
    std::size_t area(double x0, double z0, double x1, double z1, double y);

    /// Adds a straight road rectangle and returns its piece index.
    std::size_t road(
        double x0,
        double z0,
        double x1,
        double z1,
        double y0,
        std::optional<double> y1 = std::nullopt,
        std::optional<char> along = std::nullopt);

    void open_edge(double x0, double z0, double x1, double z1);
    void dock(double x0, double z0, double x1, double z1);
    void hole(double x0, double z0, double x1, double z1);

    /// Writes cells and walls into `mesh` (all pieces if `piece_indices` is null).
    void build(
        btk::core::MeshBuilder& mesh,
        const std::set<std::size_t>* piece_indices = nullptr) const;

    const std::vector<FloorPiece>& pieces() const noexcept { return pieces_; }
    const std::map<GridCell, std::size_t>& cells() const noexcept { return cells_; }

private:
    enum class EdgeKind { None, Outline, Open, Dock, Inside, Gap, Seam };

    int grid_index(double value, double offset) const;
    std::array<int, 4> make_rect(double x0, double z0, double x1, double z1) const;
    std::size_t add_piece(FloorPiece piece);

    static std::pair<GridCell, GridCell> edge_sides(GridEdge edge) noexcept;
    std::pair<EdgeKind, const FloorPiece*> join_edge(GridEdge edge) const;
    EdgeKind edge_kind(GridEdge edge) const;
    static std::array<GridEdge, 4> vertex_edges(int i, int j) noexcept;
    bool is_raised(int i, int j) const;
    double vertex_height(int i, int j) const;
    std::pair<double, double> grid_point(int i, int j) const noexcept;

    void emit_cell(btk::core::MeshBuilder& mesh, int i, int j, const FloorPiece& piece) const;
    void emit_wall(
        btk::core::MeshBuilder& mesh,
        GridEdge edge,
        std::pair<int, int> outward,
        bool level = false) const;

    double ox_ = 0.0;
    double oz_ = 0.0;
    std::vector<FloorPiece> pieces_;
    std::map<GridCell, std::size_t> cells_;
    std::set<GridEdge> open_;
    std::map<GridEdge, FloorPiece> docks_;
    std::set<GridCell> holes_;
};

} // namespace btk::kit
