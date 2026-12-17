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

/// Returns the user settings path ($BTK_CONFIG or platform config dir).
std::filesystem::path user_config_path();

/// Returns the derived cache directory ($BTK_CACHE_DIR or platform cache dir).
std::filesystem::path cache_dir();

/// Returns the nearest `btk.toml` at or above `start` (defaults to cwd).
std::optional<std::filesystem::path> project_config_path(
    const std::optional<std::filesystem::path>& start = std::nullopt);

/// Reads known settings ("nmo", "game", "elements") from one TOML config file,
/// resolving relative paths against the config file's parent directory.
/// Rejects unknown keys and empty or non-string values.
std::map<std::string, std::string> read_config_file(const std::filesystem::path& path);

/// Writes known non-empty settings as `key = "value"` TOML lines to `path`.
void write_config(
    const std::filesystem::path& path,
    const std::map<std::string, std::string>& values);

/// Returns a cache folder for one game installation (`cache_dir() / what / sha1(game)[:12]`).
std::filesystem::path game_cache_dir(
    const std::filesystem::path& game,
    std::string_view what = "elements");

/// Resolves all settings using precedence:
/// environment > nearest btk.toml > user config.toml.
/// File-sourced settings applied by `apply_config()` retain `"user"` / `"project"` attribution.
std::map<std::string, ConfigEntry> resolved_config(
    const std::optional<std::filesystem::path>& start = std::nullopt);

/// Applies file-based settings into environment variables when not already set by environment.
void apply_config(const std::optional<std::filesystem::path>& start = std::nullopt);

} // namespace btk::core
