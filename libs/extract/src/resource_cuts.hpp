#pragma once

#include "btk/extract/elements.hpp"
#include "btk/core/json_util.hpp"

namespace btk::extract {

btk::core::Vec3d world_normal(const btk::core::Mat4d& matrix, btk::core::Vec3d normal);

struct CutFace {
    std::string material;
    std::array<btk::core::MeshCorner,3> corners;
};

void write_cut(const std::filesystem::path& file, const std::vector<CutFace>& faces, std::string_view mtls);

bool extract_cut(RetailLevels& levels, const std::filesystem::path& source, const std::filesystem::path& out,
                 const std::filesystem::path& dir, const std::string& name,
                 yyjson_val* recipe, std::map<std::string, btk::core::Vec3d>& centers);

}  // namespace btk::extract
