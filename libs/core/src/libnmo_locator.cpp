#include "btk/core/libnmo_locator.hpp"
#include "btk/core/config.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cstdlib>

namespace btk::core {
namespace {

constexpr std::string_view kDataMarker = "virtools_building_blocks.json";

std::string get_env(const char* name) {
    const char* raw = std::getenv(name);
    return raw ? std::string(raw) : std::string{};
}

bool is_native_disabled() {
    std::string raw = get_env("NMO_DISABLE_NATIVE");
    std::transform(raw.begin(), raw.end(), raw.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    return raw == "1" || raw == "true" || raw == "yes";
}

bool holds_tables(const std::filesystem::path& dir) {
    std::error_code ec;
    return std::filesystem::is_regular_file(dir / kDataMarker, ec);
}

std::vector<std::string_view> library_names() {
#if defined(_WIN32)
    return {"nmo.dll", "libnmo.dll"};
#elif defined(__APPLE__)
    return {"libnmo.dylib", "libnmo.3.dylib"};
#else
    return {"libnmo.so", "libnmo.so.3"};
#endif
}

} // namespace

std::optional<std::filesystem::path> find_executable_on_path(std::string_view name) {
    if (name.empty()) return std::nullopt;
    std::filesystem::path p(name);
    std::error_code ec;
    if (p.has_parent_path()) {
        if (std::filesystem::is_regular_file(p, ec)) {
            auto can = std::filesystem::weakly_canonical(p, ec);
            return ec ? p : can;
        }
        return std::nullopt;
    }
    std::string path_env = get_env("PATH");
#if defined(_WIN32)
    constexpr char kSep = ';';
#else
    constexpr char kSep = ':';
#endif
    std::size_t pos = 0;
    while (pos <= path_env.size()) {
        std::size_t next = path_env.find(kSep, pos);
        std::string dir = (next == std::string::npos)
            ? path_env.substr(pos)
            : path_env.substr(pos, next - pos);
        if (!dir.empty()) {
            std::filesystem::path cand = std::filesystem::path(dir) / name;
            if (std::filesystem::is_regular_file(cand, ec)) {
                auto can = std::filesystem::weakly_canonical(cand, ec);
                return ec ? cand : can;
            }
#if defined(_WIN32)
            cand = std::filesystem::path(dir) / (std::string(name) + ".exe");
            if (std::filesystem::is_regular_file(cand, ec)) {
                auto can = std::filesystem::weakly_canonical(cand, ec);
                return ec ? cand : can;
            }
#endif
        }
        if (next == std::string::npos) break;
        pos = next + 1;
    }
    return std::nullopt;
}

std::vector<std::string> cli_candidates() {
    std::vector<std::string> out;
    for (const char* var : {"NMO", "NMO_BIN", "NMO_TEST_CLI"}) {
        if (auto val = get_env(var); !val.empty()) {
            out.push_back(std::move(val));
        }
    }
    try {
        auto cfg = resolved_config();
        if (auto it = cfg.find("nmo"); it != cfg.end() && !it->second.value.empty()) {
            out.push_back(it->second.value);
        }
    } catch (...) {
    }
    if (auto found = find_executable_on_path("nmo")) {
        out.push_back(found->string());
    }
    return out;
}

std::optional<std::filesystem::path> data_beside(const std::filesystem::path& executable) {
    if (executable.empty()) return std::nullopt;
    auto resolved = find_executable_on_path(executable.string());
    if (!resolved.has_value()) return std::nullopt;
    const auto home = resolved->parent_path();
    std::error_code ec;
    for (const char* rel : {"../share/libnmo/data", "../data", "../../data"}) {
        auto cand = std::filesystem::weakly_canonical(home / rel, ec);
        if (!ec && holds_tables(cand)) {
            return cand;
        }
    }
    return std::nullopt;
}

std::optional<std::filesystem::path> data_dir(
    const std::optional<std::filesystem::path>& executable) {
    std::error_code ec;
    if (auto raw = get_env("NMO_DATA_DIR"); !raw.empty()) {
        std::filesystem::path p(raw);
        if (std::filesystem::is_directory(p, ec)) {
            auto can = std::filesystem::weakly_canonical(p, ec);
            return ec ? p : can;
        }
    }
    if (executable.has_value()) {
        if (auto found = data_beside(*executable)) {
            return found;
        }
    }
    for (const auto& cand : cli_candidates()) {
        if (auto found = data_beside(cand)) {
            return found;
        }
    }
    if (auto root = get_env("LIBNMO_ROOT"); !root.empty()) {
        auto cand = std::filesystem::path(root) / "data";
        if (holds_tables(cand)) {
            auto can = std::filesystem::weakly_canonical(cand, ec);
            return ec ? cand : can;
        }
    }
    return std::nullopt;
}

std::optional<std::filesystem::path> pin_data_dir(
    const std::optional<std::filesystem::path>& executable) {
    if (auto existing = get_env("NMO_DATA_DIR"); !existing.empty()) {
        return std::filesystem::path(existing);
    }
    auto found = data_dir(executable);
    if (found.has_value()) {
#if defined(_WIN32)
        _putenv_s("NMO_DATA_DIR", found->string().c_str());
#else
        setenv("NMO_DATA_DIR", found->string().c_str(), 0);
#endif
    }
    return found;
}

std::optional<std::filesystem::path> discover_library(
    const std::optional<std::filesystem::path>& executable) {
    if (is_native_disabled()) return std::nullopt;
    std::error_code ec;
    if (auto env_lib = get_env("NMO_LIBRARY"); !env_lib.empty()) {
        std::filesystem::path p(env_lib);
        return std::filesystem::is_regular_file(p, ec) ? std::optional(p) : std::nullopt;
    }
    const auto names = library_names();
    if (executable.has_value() && !executable->empty()) {
        auto resolved = find_executable_on_path(executable->string());
        if (!resolved.has_value()) {
            return std::nullopt;
        }
        const std::array<std::filesystem::path, 3> bases = {
            resolved->parent_path(),
            resolved->parent_path().parent_path(),
            resolved->parent_path().parent_path() / "lib",
        };
        for (const auto& base : bases) {
            if (base.empty()) continue;
            for (const auto name : names) {
                auto cand = base / name;
                if (std::filesystem::is_regular_file(cand, ec)) {
                    auto can = std::filesystem::weakly_canonical(cand, ec);
                    return ec ? cand : can;
                }
            }
        }
        return std::nullopt;
    }
    return std::nullopt;
}

} // namespace btk::core
