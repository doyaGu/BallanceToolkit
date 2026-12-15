#pragma once

#include "btk/extract/scene.hpp"

#include <string>
#include <vector>

namespace btk::verify {

struct ShadowFinding {
    std::string kind; // "intra_vertical_overlap" | "cross_mesh_bleed"
    std::string object;
    std::string other_object;
};

struct ShadowVerifyReport {
    std::string status = "passed";
    std::size_t shadow_objects = 0;
    std::vector<ShadowFinding> findings;

    std::string to_json(bool pretty = true) const;
};

/// Audits all `Shadow`-group meshes in `scene` for Virtools planar shadow bleed hazards.
ShadowVerifyReport verify_shadow_geometry(
    const std::vector<btk::extract::SceneObject>& scene,
    double vertical_gap = 2.5,
    double ball_height = 4.0);

} // namespace btk::verify
