#include "btk/core/embedded_assets.hpp"

#include <cstdlib>
#include <fstream>
#include <iterator>

namespace btk::core {
namespace {

std::optional<std::vector<uint8_t>> read_file_bytes(const std::filesystem::path& path) {
    std::error_code ec;
    if (!std::filesystem::is_regular_file(path, ec)) {
        return std::nullopt;
    }
    std::ifstream in(path, std::ios::binary | std::ios::ate);
    if (!in) {
        return std::nullopt;
    }
    const auto end_pos = in.tellg();
    if (end_pos < 0) {
        return std::nullopt;
    }
    std::vector<uint8_t> out(static_cast<std::size_t>(end_pos));
    in.seekg(0, std::ios::beg);
    if (!out.empty()) {
        in.read(reinterpret_cast<char*>(out.data()), static_cast<std::streamsize>(out.size()));
        if (!in) {
            return std::nullopt;
        }
    }
    return out;
}

std::optional<std::filesystem::path> env_override_dir() {
    const char* raw = std::getenv("BALLANCE_DATA_DIR");
    if (raw == nullptr || raw[0] == '\0') {
        return std::nullopt;
    }
    return std::filesystem::path(raw);
}

} // namespace

std::optional<std::vector<uint8_t>> load_asset_bytes(
    std::string_view logical_path,
    const std::optional<std::filesystem::path>& override_dir) {
    if (override_dir.has_value()) {
        if (auto disk = read_file_bytes(*override_dir / logical_path)) {
            return disk;
        }
    }
    if (auto env_dir = env_override_dir()) {
        if (auto disk = read_file_bytes(*env_dir / logical_path)) {
            return disk;
        }
    }
    if (auto embedded = find_embedded_asset(logical_path)) {
        return std::vector<uint8_t>(embedded->begin(), embedded->end());
    }
    return std::nullopt;
}

std::optional<std::string> load_asset_text(
    std::string_view logical_path,
    const std::optional<std::filesystem::path>& override_dir) {
    auto bytes = load_asset_bytes(logical_path, override_dir);
    if (!bytes.has_value()) {
        return std::nullopt;
    }
    return std::string(reinterpret_cast<const char*>(bytes->data()), bytes->size());
}

} // namespace btk::core
