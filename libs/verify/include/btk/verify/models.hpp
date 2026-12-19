#pragma once
#include "btk/extract/scene.hpp"
namespace btk::verify {
struct ModelReport {
    std::string status, json;
    size_t scanned = 0, failures = 0, suspects = 0;
};
ModelReport inspect_models(const std::vector<extract::SceneObject>& scene,
                           const std::vector<extract::SceneObject>* reference = nullptr);
ModelReport inspect_penetration(const std::vector<extract::SceneObject>& scene,
                                const std::filesystem::path& csv, const std::vector<std::string>& names,
                                double radius = 2., double allowance = .2);
} // namespace btk::verify
