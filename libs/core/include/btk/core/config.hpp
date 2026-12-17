#pragma once

#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <utility>

namespace btk::core {

struct ConfigEntry {
    std::string value;
    std::string source; // "env", "project", "user"
};

/// Returns the user settings path ($BALLANCE_CONFIG or platform config dir).
std::filesystem::path user_config_path();

/// Returns the derived cache directory ($BALLANCE_CACHE_DIR or platform cache dir).
std::filesystem::path cache_dir();

/// Returns the nearest `ballance.toml` at or above `start` (defaults to cwd).
std::optional<std::filesystem::path> project_config_path(
    const std::optional<std::filesystem::path>& start = std::nullopt);

/// Reads known settings ("nmo", "game", "elements") from one TOML config file,
/// resolving relative paths against the config file's parent directory.
std::map<std::string, std::string> read_config_file(const std::filesystem::path& path);

/// Resolves all settings using exact BallanceToolkit precedence:
/// environment > nearest ballance.toml > user config.toml.
std::map<std::string, ConfigEntry> resolved_config(
    const std::optional<std::filesystem::path>& start = std::nullopt);

/// Applies file-based settings into environment variables when not already set.
void apply_config(const std::optional<std::filesystem::path>& start = std::nullopt);

} // namespace btk::core
