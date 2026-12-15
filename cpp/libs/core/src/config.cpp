#include "btk/core/config.hpp"

#include <toml++/toml.hpp>

#include <array>
#include <cstdlib>
#include <stdexcept>

namespace btk::core {
namespace {

struct SettingSpec {
    std::string_view key;
    std::string_view env;
    bool is_path;
};

constexpr std::array<SettingSpec, 3> kSettings = {{
    {"nmo", "NMO", true},
    {"game", "BALLANCE", true},
    {"elements", "BALLANCE_ELEMENTS_DIR", true},
}};

std::string get_env_str(const char* name) {
    const char* raw = std::getenv(name);
    return (raw != nullptr) ? std::string(raw) : std::string{};
}

void set_env_if_missing(const char* name, const std::string& value) {
    if (!get_env_str(name).empty()) {
        return;
    }
#if defined(_WIN32)
    _putenv_s(name, value.c_str());
#else
    setenv(name, value.c_str(), 0);
#endif
}

std::filesystem::path home_dir() {
#if defined(_WIN32)
    if (auto p = get_env_str("USERPROFILE"); !p.empty()) return p;
    return std::filesystem::current_path();
#else
    if (auto p = get_env_str("HOME"); !p.empty()) return p;
    return std::filesystem::current_path();
#endif
}

std::filesystem::path expand_path(std::string_view raw, const std::filesystem::path& base_dir) {
    std::string s(raw);
    if (!s.empty() && s[0] == '~') {
        s = (home_dir() / s.substr(s.size() > 1 && (s[1] == '/' || s[1] == '\\') ? 2 : 1)).string();
    }
    std::filesystem::path p(s);
    if (p.is_relative()) {
        p = base_dir / p;
    }
    std::error_code ec;
    auto resolved = std::filesystem::weakly_canonical(p, ec);
    return ec ? p.lexically_normal() : resolved;
}

} // namespace

std::filesystem::path user_config_path() {
    if (auto raw = get_env_str("BALLANCE_CONFIG"); !raw.empty()) {
        return std::filesystem::path(raw);
    }
#if defined(_WIN32)
    auto appdata = get_env_str("APPDATA");
    std::filesystem::path base = appdata.empty() ? (home_dir() / "AppData" / "Roaming") : std::filesystem::path(appdata);
    return base / "ballance-toolkit" / "config.toml";
#else
    auto xdg = get_env_str("XDG_CONFIG_HOME");
    std::filesystem::path base = xdg.empty() ? (home_dir() / ".config") : std::filesystem::path(xdg);
    return base / "ballance-toolkit" / "config.toml";
#endif
}

std::filesystem::path cache_dir() {
    if (auto raw = get_env_str("BALLANCE_CACHE_DIR"); !raw.empty()) {
        return std::filesystem::path(raw);
    }
#if defined(_WIN32)
    auto local = get_env_str("LOCALAPPDATA");
    std::filesystem::path base = local.empty() ? (home_dir() / "AppData" / "Local") : std::filesystem::path(local);
    return base / "ballance-toolkit" / "cache";
#else
    auto xdg = get_env_str("XDG_CACHE_HOME");
    std::filesystem::path base = xdg.empty() ? (home_dir() / ".cache") : std::filesystem::path(xdg);
    return base / "ballance-toolkit";
#endif
}

std::optional<std::filesystem::path> project_config_path(
    const std::optional<std::filesystem::path>& start) {
    std::error_code ec;
    std::filesystem::path cur = start.has_value()
        ? std::filesystem::weakly_canonical(*start, ec)
        : std::filesystem::current_path(ec);
    if (ec) return std::nullopt;
    while (true) {
        auto candidate = cur / "ballance.toml";
        if (std::filesystem::is_regular_file(candidate, ec)) {
            return candidate;
        }
        auto parent = cur.parent_path();
        if (parent == cur || parent.empty()) {
            break;
        }
        cur = parent;
    }
    return std::nullopt;
}

std::map<std::string, std::string> read_config_file(const std::filesystem::path& path) {
    std::map<std::string, std::string> out;
    std::error_code ec;
    if (!std::filesystem::is_regular_file(path, ec)) {
        return out;
    }
    toml::table tbl;
    try {
        tbl = toml::parse_file(path.string());
    } catch (const toml::parse_error& err) {
        throw std::runtime_error(
            "Invalid TOML config " + path.string() + ": " + std::string(err.description()));
    }
    const auto base = path.parent_path();
    for (const auto& spec : kSettings) {
        if (auto node = tbl[spec.key]) {
            if (auto val = node.value<std::string>()) {
                if (!val->empty()) {
                    out[std::string(spec.key)] = spec.is_path
                        ? expand_path(*val, base).string()
                        : *val;
                }
            }
        }
    }
    return out;
}

std::map<std::string, ConfigEntry> resolved_config(
    const std::optional<std::filesystem::path>& start) {
    std::map<std::string, ConfigEntry> out;

    const auto user_path = user_config_path();
    for (const auto& [k, v] : read_config_file(user_path)) {
        out[k] = ConfigEntry{v, user_path.string()};
    }

    if (auto proj_path = project_config_path(start)) {
        for (const auto& [k, v] : read_config_file(*proj_path)) {
            out[k] = ConfigEntry{v, proj_path->string()};
        }
    }

    for (const auto& spec : kSettings) {
        std::string env_key(spec.env);
        if (auto val = get_env_str(env_key.c_str()); !val.empty()) {
            out[std::string(spec.key)] = ConfigEntry{val, "$" + env_key};
        }
    }
    return out;
}

void apply_config(const std::optional<std::filesystem::path>& start) {
    auto res = resolved_config(start);
    for (const auto& spec : kSettings) {
        auto it = res.find(std::string(spec.key));
        if (it != res.end()) {
            std::string env_key(spec.env);
            set_env_if_missing(env_key.c_str(), it->second.value);
        }
    }
}

} // namespace btk::core
