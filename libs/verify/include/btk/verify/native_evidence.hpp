#pragma once
#include "btk/extract/scene.hpp"
#include <filesystem>
#include <yyjson.h>
#include <string>
namespace btk::verify {
struct NativeReport {
    std::string status, json;
};
NativeReport branch_coverage(yyjson_val* checks, yyjson_val* branches,
                             const std::vector<std::string>& receiver_reports);
NativeReport verify_stability(const std::filesystem::path& captures);
NativeReport verify_receivers(const std::vector<extract::SceneObject>& scene, const std::string& map_digest,
                              const std::filesystem::path& dir, yyjson_val* branches = nullptr);
} // namespace btk::verify
