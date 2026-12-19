#pragma once
#include "btk/view/canvas.hpp"
#include "btk/view/client.hpp"
#include "btk/extract/scene.hpp"
#include <filesystem>
#include <optional>
#include <string>

namespace btk::view {
struct Region {
    std::string name;
    int x, y, w, h;
    double limit;
};
struct ModelDelta {
    std::string name;
    int visible = 0, changed = 0;
};
std::vector<ModelDelta> model_pixels(const Canvas& reference, const Canvas& candidate,
                                     const ClientFrame& camera,
                                     const std::vector<extract::SceneObject>& scene);
struct ModelBaseline {
    std::string digest;
    std::vector<extract::SceneObject> scene;
};
struct VisualResult {
    std::string status, json;
};
VisualResult shadow_pixels(const std::filesystem::path& normal, const std::filesystem::path& control,
                           const std::string& receiver_report,
                           const std::vector<extract::SceneObject>* subpixel = nullptr);
void write_tas_editor(const std::filesystem::path& capture, const std::filesystem::path& html,
                      const std::string& movie);
double changed_fraction(const Canvas& a, const Canvas& b, const Region& region);
VisualResult compare_captures(const std::filesystem::path& reference, const std::filesystem::path& current,
                              const std::optional<std::filesystem::path>& regions = {},
                              const std::optional<std::filesystem::path>& out = {},
                              const std::optional<std::filesystem::path>& html = {},
                              const ModelBaseline* models = nullptr);
} // namespace btk::view
