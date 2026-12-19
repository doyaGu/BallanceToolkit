#pragma once
#include "btk/view/canvas.hpp"
#include <filesystem>
#include <optional>
#include <string>

namespace btk::view {
struct Region {
    std::string name;
    int x, y, w, h;
    double limit;
};
struct VisualResult {
    std::string status, json;
};
double changed_fraction(const Canvas& a, const Canvas& b, const Region& region);
VisualResult compare_captures(const std::filesystem::path& reference, const std::filesystem::path& current,
                              const std::optional<std::filesystem::path>& regions = {},
                              const std::optional<std::filesystem::path>& out = {},
                              const std::optional<std::filesystem::path>& html = {});
} // namespace btk::view
