#pragma once

#include "btk/autoplay/terrain.hpp"
#include "btk/core/flat_map.hpp"
#include "btk/core/types.hpp"

#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

namespace btk::autoplay {

inline constexpr double kSearchClimb = 0.6;
inline constexpr double kSearchSteep = 1.6;
inline constexpr double kSearchDrop = 16.0;
inline constexpr int kSearchCarry = 5;
inline constexpr double kSearchFallCost = 4.0;
inline constexpr double kSearchLongFall = 3.0;
inline constexpr double kSearchLongFallCost = 20.0;
inline constexpr double kSearchSteepCost = 150.0;
inline constexpr double kSearchClear = 2.2;
inline constexpr double kSearchNarrowCost = 3.0;
inline constexpr double kSearchLevel = 1.2;
inline constexpr double kSearchBoxCost = 30.0;

/// Packs a terrain Node `(i, j, k)` into 64 bits (24-bit signed i, 24-bit signed j, 16-bit k).
inline constexpr uint64_t pack_node(Node n) noexcept {
    const uint64_t ui = static_cast<uint64_t>(static_cast<uint32_t>(n.i) & 0xFFFFFFu);
    const uint64_t uj = static_cast<uint64_t>(static_cast<uint32_t>(n.j) & 0xFFFFFFu);
    const uint64_t uk = static_cast<uint64_t>(static_cast<uint32_t>(n.k) & 0xFFFFu);
    return (ui << 40) | (uj << 16) | uk;
}

using ClearanceMap = btk::core::FlatU64Map<double>;

/// Computes the outgoing terrain step neighbours `(node, cost)` from `node`.
std::vector<std::pair<Node, double>> terrain_neighbours(
    const Terrain& ground,
    Node node);

/// Computes `[0..1]` level-ground clearance fraction within `kSearchClear` around every node.
ClearanceMap terrain_clearance(const Terrain& ground);

/// Finds the node nearest `p` within `reach` cells (matching `ballance.autoplay.search.nearest`).
std::optional<Node> terrain_nearest(
    const Terrain& ground,
    btk::core::Vec3d p,
    int reach = 4) noexcept;

/// A* path over `ground` weighted by `clear`, returning 3D cell centers or `nullopt`.
std::optional<std::vector<btk::core::Vec3d>> terrain_find_path(
    const Terrain& ground,
    const ClearanceMap& clear,
    Node start,
    Node goal);

} // namespace btk::autoplay
