#pragma once

#include "btk/core/types.hpp"
#include "btk/extract/scene.hpp"
#include "btk/route/layout.hpp"

#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace btk::verify {

// --- Geometry checks (open walls, holes, overlaps on Phys_Floors) ---
struct GeometryFinding {
    std::string kind; // "open wall" | "hole" | "overlap"
    btk::core::Vec3d where{};
    std::string what;
};

struct GeometryReport {
    std::string status = "passed"; // "passed" | "review" | "failed"
    std::vector<GeometryFinding> findings;
    std::string to_json(bool pretty = true) const;
};

GeometryReport check_geometry(
    const std::vector<btk::extract::SceneObject>& scene,
    bool strict = false);

// --- Static sphere-sweep clearance & floor support ---
struct ClearanceFinding {
    std::string owner;
    std::string rule;
    std::string obstacle;
    double penetration = 0.0;
    std::string severity = "error"; // "error" | "review"
    btk::core::Vec3d position{};
};

struct ClearanceReport {
    std::string status = "passed"; // "passed" | "review" | "failed"
    std::vector<ClearanceFinding> findings;
    std::size_t rail_segments = 0;
    std::size_t floor_passages = 0;
    std::string to_json(bool pretty = true) const;
};

ClearanceReport check_clearance(
    const std::vector<btk::extract::SceneObject>& scene,
    const btk::route::RouteLayout& layout);

// --- Resource & native dynamics provenance check ---
struct ResourceFinding {
    std::string kind;
    std::string file;
    std::string reason;
    std::string resource{};
    std::string object{};
    std::string instance{};
    std::string part{};
};

struct ResourceReport {
    std::string status = "passed"; // "unavailable" | "passed" | "review" | "failed"
    std::size_t instance_count = 0;
    bool native_sources_checked = false;
    std::vector<ResourceFinding> findings;
    std::size_t resource_count = 0;
    std::string scope{};
    std::string to_json(bool pretty = true) const;
};

ResourceReport check_resources(
    const std::filesystem::path& project_dir,
    const std::optional<std::filesystem::path>& game_dir = std::nullopt);

} // namespace btk::verify
