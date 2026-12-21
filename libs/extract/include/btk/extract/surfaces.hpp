#pragma once

#include "btk/core/json_util.hpp"
#include "btk/core/types.hpp"
#include "btk/extract/scene.hpp"

#include <string>
#include <vector>

namespace btk::extract {

struct SurfaceFinding {
    std::string kind;
    std::string severity = "error"; // "error" | "warning"
    std::string object;
    std::string detail;
};

struct SplicePair {
    std::string left;
    std::string right;
};

struct OpenShell {
    std::string object;
    std::size_t open_edges = 0;
};

struct SurfaceReport {
    std::string status = "passed"; // "passed" | "review" | "failed"
    std::size_t declared_joints = 0;
    std::size_t declared_sweeps = 0;
    std::size_t declared_gaps = 0;
    std::size_t joints = 0;
    std::size_t sweeps = 0;
    std::size_t gaps = 0;
    std::size_t detected_splices = 0;
    std::size_t declared_splices = 0;
    std::size_t checked_splices = 0;
    std::vector<SplicePair> uncovered_splices;
    std::size_t shell_objects = 0;
    std::size_t closed_shells = 0;
    std::vector<OpenShell> open_shells;
    std::size_t receivers = 0;
    std::size_t roles = 0;
    std::size_t script_targets = 0;
    std::size_t unresolved_physics = 0;
    bool script_inventory = false;
    bool has_dynamic_roles = false;
    std::size_t solids = 0;
    double tolerance = 1e-4;
    std::size_t layered_objects = 0;
    std::size_t triangles_matched = 0;
    std::vector<SurfaceFinding> findings;

    std::string to_json(bool pretty = true) const;
};

/// Inspects visible walking surfaces, declared joints, swept AABBs, layered shadow views, and
/// solid manifoldness matching `ballance.extract.surfaces.inspect_surfaces`.
SurfaceReport inspect_surfaces(
    const std::vector<SceneObject>& scene,
    yyjson_val* spec_obj = nullptr,
    yyjson_val* props_arr = nullptr);

} // namespace btk::extract
