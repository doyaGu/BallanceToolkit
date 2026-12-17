#pragma once

#include "btk/core/types.hpp"
#include "btk/extract/scene.hpp"

#include <array>
#include <filesystem>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace btk::view {

struct DiagnosticExportOptions {
    std::set<std::string> layers{"death_zones", "markers", "shadow_chunks", "passages", "anchors"};
    std::optional<std::filesystem::path> trace_csv;     // Hard invariant: zero trace nodes if nullopt!
    std::optional<std::filesystem::path> passages_json; // Optional route passages / route_points JSON
    std::optional<std::filesystem::path> anchors_json;  // Optional gltf_anchors.json
};

struct DiagnosticExportReport {
    std::filesystem::path glb_path;
    std::size_t node_count = 0;
    std::size_t triangle_count = 0;
    std::vector<std::string> emitted_layers;
};

/// Exports `scene` and selected diagnostic overlays directly to a self-contained binary glTF 2.0 (.glb).
DiagnosticExportReport export_diagnostic_glb(
    const std::vector<btk::extract::SceneObject>& scene,
    const std::filesystem::path& out_glb,
    const DiagnosticExportOptions& opts = {});

} // namespace btk::view
