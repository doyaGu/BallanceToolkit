#pragma once
#include "btk/verify/traces.hpp"
#include "btk/extract/scene.hpp"
namespace btk::verify {
std::string analyze_readability(std::vector<extract::SceneObject> scene, yyjson_val* ports,
                                yyjson_val* review, std::vector<TraceRow> rows = {});
std::string check_readability(const std::filesystem::path& project, const std::filesystem::path& review,
                              const core::Nmo& nmo, const std::filesystem::path& trace = {});
} // namespace btk::verify
