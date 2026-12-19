#pragma once
#include "btk/extract/scene.hpp"
#include <filesystem>
#include <yyjson.h>
#include <string>
namespace btk::verify {
struct NativeReport {
    std::string status, json;
};
NativeReport verify_stability(const std::filesystem::path& captures);
NativeReport verify_receivers(const std::vector<extract::SceneObject>& scene, const std::string& map_digest,
                              const std::filesystem::path& dir, yyjson_val* branches = nullptr);
} // namespace btk::verify
