#pragma once

#include "btk/core/json_util.hpp"
#include "btk/core/obj.hpp"
#include "btk/core/types.hpp"

#include <array>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace btk::core {

struct GltfMaterialInfo {
    std::string name;
    std::array<double, 4> base_color{1.0, 1.0, 1.0, 1.0};
    std::array<double, 3> emissive{0.0, 0.0, 0.0};
    bool double_sided = false;
    std::string alpha_mode = "OPAQUE"; // OPAQUE, MASK, BLEND
    double alpha_cutoff = 0.5;
    std::optional<std::string> base_texture_mime;
    std::optional<std::string> base_texture_uri;
    std::vector<uint8_t> base_texture_bytes;
};

struct GltfPrimitive {
    std::string material_name;
    int material_index = -1;
    /// Triangles already transformed into Virtools LH Y-up coordinates (flip_z + determinant winding).
    std::vector<Triangle> triangles;
};

struct GltfNodeData {
    int index = -1;
    std::string name;
    int parent = -1;
    std::vector<int> children;
    /// Node origin & forward in Virtools LH Y-up space.
    Vec3d position_vt{};
    Vec3d forward_vt{1.0, 0.0, 0.0};
    double yaw_deg_vt = 0.0;
    double det3 = 1.0;
    /// Optional raw JSON string of `node.extras.ballance` if present.
    std::string extras_ballance_json;
    std::vector<GltfPrimitive> primitives;
};

struct GltfAsset {
    std::filesystem::path source_path;
    std::vector<GltfMaterialInfo> materials;
    std::vector<GltfNodeData> nodes;
};

/// Loads a `.glb` or `.gltf` asset into Virtools LH Y-up coordinates (matching `ballance.core.gltf`).
GltfAsset load_gltf_asset(const std::filesystem::path& path);

/// Transforms a Virtools point by prop `(scale, turn_deg, position)`.
Vec3d transform_point_vt(Vec3d p, double scale, double turn_deg, Vec3d prop_pos) noexcept;

/// Rotates a Virtools direction vector by `turn_deg`.
Vec3d transform_dir_vt(Vec3d d, double turn_deg) noexcept;

} // namespace btk::core
