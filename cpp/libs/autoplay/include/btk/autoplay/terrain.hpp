#pragma once

#include "btk/core/flat_map.hpp"
#include "btk/core/types.hpp"

#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace btk::autoplay {

inline constexpr double kCellSize = 1.0;

struct Cell {
    int32_t i = 0;
    int32_t j = 0;
    constexpr bool operator==(const Cell&) const noexcept = default;
    constexpr bool operator<(const Cell& o) const noexcept {
        return i != o.i ? i < o.i : j < o.j;
    }
};

struct Node {
    int32_t i = 0;
    int32_t j = 0;
    int32_t k = 0;
    constexpr bool operator==(const Node&) const noexcept = default;
    constexpr bool operator<(const Node& o) const noexcept {
        if (i != o.i) return i < o.i;
        if (j != o.j) return j < o.j;
        return k < o.k;
    }
};

struct RailNode {
    int32_t i = 0;
    int32_t j = 0;
    double h = 0.0;
    bool operator==(const RailNode& o) const noexcept {
        return i == o.i && j == o.j && h == o.h;
    }
    bool operator<(const RailNode& o) const noexcept {
        if (i != o.i) return i < o.i;
        if (j != o.j) return j < o.j;
        return h < o.h;
    }
};

inline constexpr uint64_t pack_cell(int32_t i, int32_t j) noexcept {
    return (static_cast<uint64_t>(static_cast<uint32_t>(i)) << 32) |
           static_cast<uint64_t>(static_cast<uint32_t>(j));
}

inline constexpr Cell unpack_cell(uint64_t key) noexcept {
    return Cell{
        static_cast<int32_t>(key >> 32),
        static_cast<int32_t>(key & 0xFFFFFFFFu),
    };
}

inline constexpr double cell_centre(int32_t index) noexcept {
    return (static_cast<double>(index) + 0.5) * kCellSize;
}

struct SpanRange {
    double under = 0.0;
    double top = 0.0;
    constexpr bool operator==(const SpanRange&) const noexcept = default;
};

/// Flat CSR cell table: zero per-cell heap allocations, L2-cache-friendly O(1) lookup.
template <typename T>
struct CellTable {
    std::vector<uint64_t> cell_keys;
    std::vector<uint32_t> offsets{0};
    std::vector<T> values;
    btk::core::FlatU64Map<uint32_t> index;

    void clear() {
        cell_keys.clear();
        offsets.assign(1, 0);
        values.clear();
        index.clear();
    }

    void reserve(std::size_t expected_cells, std::size_t expected_values) {
        cell_keys.reserve(expected_cells);
        offsets.reserve(expected_cells + 1);
        values.reserve(expected_values);
        index.reserve(expected_cells);
    }

    /// Appends a new unique cell and its values in contiguous order.
    void push_cell(uint64_t key, std::span<const T> vals) {
        if (vals.empty()) return;
        const uint32_t col = static_cast<uint32_t>(cell_keys.size());
        cell_keys.push_back(key);
        values.insert(values.end(), vals.begin(), vals.end());
        offsets.push_back(static_cast<uint32_t>(values.size()));
        index.insert_or_assign(key, col);
    }

    /// Appends a new unique cell with a single value.
    void push_cell_one(uint64_t key, const T& val) {
        const uint32_t col = static_cast<uint32_t>(cell_keys.size());
        cell_keys.push_back(key);
        values.push_back(val);
        offsets.push_back(static_cast<uint32_t>(values.size()));
        index.insert_or_assign(key, col);
    }

    std::size_t cell_count() const noexcept { return cell_keys.size(); }
    std::size_t value_count() const noexcept { return values.size(); }
    bool empty() const noexcept { return cell_keys.empty(); }

    bool contains(uint64_t key) const noexcept { return index.contains(key); }

    std::span<const T> at_key(uint64_t key) const noexcept {
        const uint32_t* col = index.find(key);
        if (!col) return {};
        const uint32_t a = offsets[*col];
        const uint32_t b = offsets[*col + 1];
        return std::span<const T>(values.data() + a, b - a);
    }

    std::span<const T> at(int32_t i, int32_t j) const noexcept {
        return at_key(pack_cell(i, j));
    }

    std::span<const T> col_values(std::size_t col) const noexcept {
        const uint32_t a = offsets[col];
        const uint32_t b = offsets[col + 1];
        return std::span<const T>(values.data() + a, b - a);
    }
};

struct GroundCache;

struct Terrain {
    CellTable<double> layers;
    std::vector<RailNode> rails; // sorted unique
    CellTable<SpanRange> spans;
    std::map<std::string, btk::core::Vec3d> marks;
    std::shared_ptr<GroundCache> cache;

    std::span<const double> layers_at(int32_t i, int32_t j) const noexcept {
        return layers.at(i, j);
    }

    std::span<const SpanRange> spans_at(int32_t i, int32_t j) const noexcept {
        return spans.at(i, j);
    }

    std::size_t cell_count() const noexcept { return layers.cell_count(); }
    std::size_t total_nodes() const noexcept { return layers.value_count(); }
};

/// Returns the height nearest `y` in the cell of `(x, z)` (matching space.at_rest).
inline std::optional<double> at_rest(
    const Terrain& ground, double x, double z, double y) noexcept {
    const int32_t ci = static_cast<int32_t>(std::floor(x / kCellSize));
    const int32_t cj = static_cast<int32_t>(std::floor(z / kCellSize));
    const auto hs = ground.layers_at(ci, cj);
    if (hs.empty()) return std::nullopt;
    double best = hs[0];
    double best_d = std::abs(best - y);
    for (std::size_t k = 1; k < hs.size(); ++k) {
        const double d = std::abs(hs[k] - y);
        if (d < best_d) {
            best_d = d;
            best = hs[k];
        }
    }
    return best;
}

/// Returns the node nearest `p` within `reach` cells (matching ballance.autoplay.search.nearest).
inline std::optional<Node> nearest_node(
    const Terrain& ground, btk::core::Vec3d p, int reach = 4) noexcept {
    const int32_t ci0 = static_cast<int32_t>(std::floor(p.x / kCellSize));
    const int32_t cj0 = static_cast<int32_t>(std::floor(p.z / kCellSize));

    double best_d = std::numeric_limits<double>::infinity();
    std::optional<Node> best_node;
    if (const auto here = ground.layers_at(ci0, cj0); !here.empty()) {
        for (std::size_t k = 0; k < here.size(); ++k) {
            double d = std::abs(here[k] - p.y) * 0.5;
            if (d < best_d) {
                best_d = d;
                best_node = Node{ci0, cj0, static_cast<int32_t>(k)};
            }
        }
        if (best_d < 1.0) {
            return best_node;
        }
    }

    const int max_r = (best_d >= static_cast<double>(reach))
        ? reach
        : std::min(reach, static_cast<int>(std::ceil(best_d)));
    best_d = std::numeric_limits<double>::infinity();
    best_node = std::nullopt;
    for (int di = -max_r; di <= max_r; ++di) {
        const int32_t ci = ci0 + di;
        const double dx = cell_centre(ci) - p.x;
        for (int dj = -max_r; dj <= max_r; ++dj) {
            const int32_t cj = cj0 + dj;
            const auto hs = ground.layers_at(ci, cj);
            if (hs.empty()) continue;
            const double dz = cell_centre(cj) - p.z;
            const double horiz2 = dx * dx + dz * dz;
            for (std::size_t k = 0; k < hs.size(); ++k) {
                const double dy = (hs[k] - p.y) * 0.5;
                const double d = std::sqrt(horiz2 + dy * dy);
                if (d < best_d) {
                    best_d = d;
                    best_node = Node{ci, cj, static_cast<int32_t>(k)};
                }
            }
        }
    }
    return best_node;
}

} // namespace btk::autoplay
