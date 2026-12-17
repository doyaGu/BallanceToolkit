#pragma once

#include "btk/core/obj.hpp"
#include "btk/core/shadow.hpp"
#include "btk/route/falls.hpp"

#include <filesystem>
#include <string>
#include <vector>

namespace btk::route {

inline constexpr double kShadowPad = 0.5;
inline constexpr double kShadowVerticalGap = 2.5;
inline constexpr double kShadowHeightBand = 10.0;
inline constexpr double kShadowBallHeight = 4.0;

bool aabb_shadow_hazard(const Box6& a, const Box6& b) noexcept;

/// Checks whether a list of triangles contains intra-mesh upward vertical overlap.
bool triangles_have_vertical_overlap(
    const std::vector<btk::core::Triangle>& tris,
    double gap = kShadowVerticalGap);

/// Splits a triangle soup into shadow-safe (no intra-mesh vertical overlap) meshes.
std::vector<btk::core::MeshBuilder> split_overlapping_triangles(
    const std::vector<btk::core::Triangle>& tris,
    double gap = kShadowVerticalGap);

/// Writes `meshes` to `<out>/<stem><index:02d>[_<chunk>].obj`, splitting any mesh exceeding `max_vertices`.
std::vector<std::string> write_chunked_meshes(
    const std::vector<btk::core::MeshBuilder>& meshes,
    std::string_view stem,
    int sector_index,
    const std::filesystem::path& out_dir,
    uint32_t max_vertices = btk::core::kMaxMeshVertices);

} // namespace btk::route
