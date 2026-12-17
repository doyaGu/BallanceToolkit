#pragma once

#include "btk/extract/scene.hpp"

#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace btk::view {

struct WebScene {
    std::string meta_json;
    std::string bin_bytes;
    std::map<std::string, std::string> textures_png; // safe_key -> PNG bytes
    std::size_t triangle_count = 0;
};

/// Packs `scene` into the exact `/scene.json` + `/scene.bin` + `/texture/<key>.png` format
/// consumed by `ballance/view3d.js` and `ballance/live_page.html`.
WebScene build_web_scene(
    const std::vector<btk::extract::SceneObject>& scene,
    const std::optional<std::filesystem::path>& game_textures_dir = std::nullopt,
    const std::vector<std::string>& unframed_prefixes = {});

} // namespace btk::view
