#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace btk::core {

struct EmbeddedAsset {
    std::string_view logical_path;
    const uint8_t* data;
    std::size_t size;
};

/// Returns all embedded specs, catalogs, and web assets compiled into the binary.
std::span<const EmbeddedAsset> embedded_assets() noexcept;

/// Finds an embedded asset by its logical path (e.g. "specs/game_rules.json").
std::optional<std::span<const uint8_t>> find_embedded_asset(std::string_view logical_path) noexcept;

/// Loads an asset as bytes, preferring override_dir / BALLANCE_DATA_DIR when present,
/// otherwise returning the embedded read-only payload.
std::optional<std::vector<uint8_t>> load_asset_bytes(
    std::string_view logical_path,
    const std::optional<std::filesystem::path>& override_dir = std::nullopt);

/// Loads an asset as UTF-8 text (same override precedence as load_asset_bytes).
std::optional<std::string> load_asset_text(
    std::string_view logical_path,
    const std::optional<std::filesystem::path>& override_dir = std::nullopt);

} // namespace btk::core
