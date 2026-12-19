#pragma once
#include "btk/extract/scene.hpp"
namespace btk::verify {
struct ModelReport {
    std::string status, json;
    size_t scanned = 0, failures = 0, suspects = 0;
};
ModelReport inspect_models(const std::vector<extract::SceneObject>& scene,
                           const std::vector<extract::SceneObject>* reference = nullptr);
} // namespace btk::verify
