#pragma once

#include "btk/core/nmo.hpp"

#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <string_view>

namespace btk::runtime {

inline constexpr int kFirstCheckpointMs = 4000;
inline constexpr int kSectorSettleMs = 1500;

/// How long (ms) the harness takes to activate `sector` (1-based) before steering begins.
inline constexpr int harness_setup_ms(int sector) noexcept {
    if (sector <= 2) return 0;
    return kFirstCheckpointMs + kSectorSettleMs * (sector - 2);
}

/// Environment overrides with `NMO_DATA_DIR` pinned for `nmo`.
std::map<std::string, std::string> harness_run_env(const btk::core::Nmo& nmo);

/// Ensures the cached harness `.cmo` for `(sector, ball)` exists and returns its path.
/// Built via `nmo patch apply` + `nmo data fill` and published atomically.
std::filesystem::path ensure_harness(
    const btk::core::Nmo& nmo,
    int sector = 1,
    std::string_view ball = "Wood");

/// Writes a fresh harness `.cmo` to `out`.
void write_harness(
    const std::filesystem::path& out,
    const btk::core::Nmo& nmo,
    int sector = 1,
    std::string_view ball = "Wood",
    const std::optional<std::filesystem::path>& data_dir = std::nullopt);

} // namespace btk::runtime
