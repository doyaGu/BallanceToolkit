#pragma once

#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace btk::core {

/// Searches PATH for an executable name (or resolves an explicit path if it contains a separator).
std::optional<std::filesystem::path> find_executable_on_path(std::string_view name);

/// Returns candidate `nmo` CLI executables in precedence order:
/// $NMO, $NMO_BIN, $NMO_TEST_CLI, saved ballance config, `nmo` on PATH.
std::vector<std::string> cli_candidates();

/// Returns libnmo's metadata `data/` directory beside a given CLI executable, if valid.
std::optional<std::filesystem::path> data_beside(const std::filesystem::path& executable);

/// Resolves libnmo's `data/` directory ($NMO_DATA_DIR, beside CLI, or $LIBNMO_ROOT/data).
std::optional<std::filesystem::path> data_dir(
    const std::optional<std::filesystem::path>& executable = std::nullopt);

/// Pins $NMO_DATA_DIR for this process and child processes if not already set.
std::optional<std::filesystem::path> pin_data_dir(
    const std::optional<std::filesystem::path>& executable = std::nullopt);

/// Discovers the shared libnmo library matching `executable` (or $NMO_LIBRARY),
/// respecting $NMO_DISABLE_NATIVE=1.
std::optional<std::filesystem::path> discover_library(
    const std::optional<std::filesystem::path>& executable = std::nullopt);

} // namespace btk::core
