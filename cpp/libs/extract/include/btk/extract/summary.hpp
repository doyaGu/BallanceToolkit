#pragma once

#include "btk/core/nmo.hpp"

#include <cstdint>
#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace btk::extract {

struct TextureInfo {
    uint32_t id = 0;
    std::string name;
    bool embedded = true;
    int width = 0;
    int height = 0;
    std::optional<std::string> file;
    std::optional<bool> in_game;
};

struct SectorSummary {
    int sector = 0;
    std::size_t objects = 0;
    std::map<std::string, int> holds;
};

struct LevelSummary {
    std::string file;
    std::size_t size_bytes = 0;
    int objects = 0;
    std::size_t groups = 0;
    std::vector<SectorSummary> sectors;
    std::map<std::string, int> markers;  // start, checkpoints, reset_points, balloon
    std::map<std::string, int> elements;
    std::map<std::string, int> physics;  // floors, rails, stoppers
    int texture_count = 0;
    int texture_embedded = 0;
    std::vector<std::string> missing_in_game;
    std::vector<std::string> problems;

    std::string to_json(bool pretty = true) const;
    std::vector<std::string> summary_lines(std::optional<std::string_view> start_ball = std::nullopt) const;
};

/// Lists textures in a .nmo file and whether external texture files exist under `<game>/Textures`.
std::vector<TextureInfo> level_textures(
    const std::filesystem::path& path,
    const btk::core::Nmo& nmo,
    const std::optional<std::filesystem::path>& game = std::nullopt);

/// Computes complete level summary matching `ballance.extract.summary.level_summary`.
LevelSummary summarize_level(
    const std::filesystem::path& path,
    const btk::core::Nmo& nmo,
    const std::optional<std::filesystem::path>& game = std::nullopt);

} // namespace btk::extract
