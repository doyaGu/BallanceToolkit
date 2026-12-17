#pragma once

#include "btk/core/obj.hpp"
#include "btk/core/shadow.hpp"
#include "btk/route/falls.hpp"

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace btk::route {

struct RouteLayout;

inline constexpr double kShadowPad = 2.5;
inline constexpr double kShadowVerticalGap = 2.5;
inline constexpr double kShadowHeightBand = 8.0;
inline constexpr double kShadowBallHeight = 4.0;
inline constexpr double kShadowTallSlabHeight = 6.5;
inline constexpr double kShadowClipEps = 0.05;

struct ShadowRules {
    double pad = kShadowPad;
    double vertical_gap = kShadowVerticalGap;
    double height_band = kShadowHeightBand;
    double ball_height = kShadowBallHeight;
    double tall_slab_height = kShadowTallSlabHeight;
    double clip_eps = kShadowClipEps;
};

/// Loads shadow partitioning rules from embedded `specs/game_rules.json` (`shadow`).
const ShadowRules& shadow_rules();

bool aabb_shadow_hazard(const Box6& a, const Box6& b) noexcept;

/// Checks whether a list of triangles contains intra-mesh upward vertical overlap.
bool triangles_have_vertical_overlap(
    const std::vector<btk::core::Triangle>& tris,
    double gap = kShadowVerticalGap);

/// Splits a triangle soup into shadow-safe (no intra-mesh vertical overlap) meshes.
std::vector<btk::core::MeshBuilder> split_overlapping_triangles(
    const std::vector<btk::core::Triangle>& tris,
    double gap = kShadowVerticalGap);

/// Splits a single shadow-receiving triangle soup against external receivers and height bands,
/// subdividing sloped or oversized (> cell_size) hazardous triangles.
std::vector<btk::core::MeshBuilder> split_shadow_triangles(
    const std::vector<btk::core::Triangle>& tris,
    const std::vector<Box6>& external_receivers = {},
    uint32_t max_vertices = btk::core::kMaxMeshVertices);

/// Splits sector/multi-fragment geometry into shadow-safe, height-banded, vertex-bounded chunks.
std::vector<btk::core::MeshBuilder> split_shadow_fragments(
    const std::vector<std::vector<btk::core::Triangle>>& raw_fragments,
    const std::vector<Box6>& external_receivers = {},
    uint32_t max_vertices = btk::core::kMaxMeshVertices);

struct ShadowReceiverSet {
    std::vector<std::vector<Box6>> external_per_sector;
    std::vector<Box6> all_receivers;
};

/// Collects all shadow receiver AABBs across sectors, module_floors, start/checkpoint pads, and props.
ShadowReceiverSet collect_level_shadow_receivers(
    const RouteLayout& layout,
    const std::filesystem::path& out_dir,
    const std::optional<std::filesystem::path>& elements_dir = std::nullopt,
    const std::vector<Box6>& extra_shadow_boxes = {});

/// Writes `meshes` to `<out>/<stem><index:02d>[_<chunk>].obj`, splitting any mesh exceeding `max_vertices`.
std::vector<std::string> write_chunked_meshes(
    const std::vector<btk::core::MeshBuilder>& meshes,
    std::string_view stem,
    int sector_index,
    const std::filesystem::path& out_dir,
    uint32_t max_vertices = btk::core::kMaxMeshVertices);

} // namespace btk::route
