#include "btk/core/config.hpp"

#include <toml++/toml.hpp>

#include <array>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace btk::core {
namespace {

struct SettingSpec {
    std::string_view key;
    std::string_view env;
    std::string_view help;
    bool is_path;
};

constexpr std::array<SettingSpec, 3> kSettings = {{
    {"nmo", "NMO", "the nmo CLI of a libnmo build", true},
    {"game", "BALLANCE", "the Ballance installation (holds '3D Entities')", true},
    {"elements", "BTK_ELEMENTS_DIR", "extracted game meshes (default: extracted once into the cache)", true},
}};

std::mutex& applied_mutex() {
    static std::mutex m;
    return m;
}

std::map<std::string, std::string>& applied_env_map() {
    static std::map<std::string, std::string> m;
    return m;
}

std::string get_env_str(const char* name) {
    const char* raw = std::getenv(name);
    return (raw != nullptr) ? std::string(raw) : std::string{};
}

void set_env_var(const char* name, const std::string& value) {
#if defined(_WIN32)
    _putenv_s(name, value.c_str());
#else
    setenv(name, value.c_str(), 1);
#endif
}

std::string sha1_hex(std::string_view data) {
    uint32_t h0 = 0x67452301u;
    uint32_t h1 = 0xEFCDAB89u;
    uint32_t h2 = 0x98BADCFEu;
    uint32_t h3 = 0x10325476u;
    uint32_t h4 = 0xC3D2E1F0u;

    const uint64_t bit_len = static_cast<uint64_t>(data.size()) * 8ULL;
    const std::size_t total = ((data.size() + 9 + 63) / 64) * 64;
    std::vector<uint8_t> msg(total, 0);
    if (!data.empty()) std::memcpy(msg.data(), data.data(), data.size());
    msg[data.size()] = 0x80u;
    for (int i = 0; i < 8; ++i) {
        msg[total - 1 - static_cast<std::size_t>(i)] = static_cast<uint8_t>((bit_len >> (i * 8)) & 0xffu);
    }

    auto rotl = [](uint32_t x, uint32_t n) noexcept -> uint32_t {
        return (x << n) | (x >> (32u - n));
    };

    for (std::size_t off = 0; off < total; off += 64) {
        uint32_t w[80];
        for (int i = 0; i < 16; ++i) {
            const std::size_t k = off + static_cast<std::size_t>(i) * 4;
            w[i] = (uint32_t(msg[k]) << 24) | (uint32_t(msg[k + 1]) << 16) |
                   (uint32_t(msg[k + 2]) << 8) | uint32_t(msg[k + 3]);
        }
        for (int i = 16; i < 80; ++i) {
            w[i] = rotl(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);
        }
        uint32_t a = h0, b = h1, c = h2, d = h3, e = h4;
        for (int i = 0; i < 80; ++i) {
            uint32_t f = 0, k = 0;
            if (i < 20) {
                f = (b & c) | ((~b) & d);
                k = 0x5A827999u;
            } else if (i < 40) {
                f = b ^ c ^ d;
                k = 0x6ED9EBA1u;
            } else if (i < 60) {
                f = (b & c) | (b & d) | (c & d);
                k = 0x8F1BBCDCu;
            } else {
                f = b ^ c ^ d;
                k = 0xCA62C1D6u;
            }
            const uint32_t temp = rotl(a, 5) + f + e + k + w[i];
            e = d;
            d = c;
            c = rotl(b, 30);
            b = a;
            a = temp;
        }
        h0 += a; h1 += b; h2 += c; h3 += d; h4 += e;
    }

    static constexpr char kHex[] = "0123456789abcdef";
    const uint32_t hs[5] = {h0, h1, h2, h3, h4};
    std::string out(40, '0');
    for (int i = 0; i < 5; ++i) {
        for (int j = 0; j < 8; ++j) {
            out[static_cast<std::size_t>(i * 8 + j)] = kHex[(hs[i] >> ((7 - j) * 4)) & 0xfu];
        }
    }
    return out;
}

std::string toml_quote_string(std::string_view s) {
    std::string out;
    out.reserve(s.size() + 2);
    out.push_back('"');
    for (unsigned char c : s) {
        switch (c) {
            case '\\': out += "\\\\"; break;
            case '"': out += "\\\""; break;
            case '\b': out += "\\b"; break;
            case '\t': out += "\\t"; break;
            case '\n': out += "\\n"; break;
            case '\f': out += "\\f"; break;
            case '\r': out += "\\r"; break;
            default:
                if (c < 0x20) {
                    char buf[8];
                    std::snprintf(buf, sizeof(buf), "\\u%04x", c);
                    out += buf;
                } else {
                    out.push_back(static_cast<char>(c));
                }
                break;
        }
    }
    out.push_back('"');
    return out;
}

const SettingSpec* find_setting(std::string_view key) {
    for (const auto& s : kSettings) {
        if (s.key == key) return &s;
    }
    return nullptr;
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
    if (auto raw = get_env_str("BTK_CONFIG"); !raw.empty()) {
        return std::filesystem::path(raw);
    }
#if defined(_WIN32)
    auto appdata = get_env_str("APPDATA");
    std::filesystem::path base = appdata.empty() ? (home_dir() / "AppData" / "Roaming") : std::filesystem::path(appdata);
    return base / "btk" / "config.toml";
#else
    auto xdg = get_env_str("XDG_CONFIG_HOME");
    std::filesystem::path base = xdg.empty() ? (home_dir() / ".config") : std::filesystem::path(xdg);
    return base / "btk" / "config.toml";
#endif
}

std::filesystem::path cache_dir() {
    if (auto raw = get_env_str("BTK_CACHE_DIR"); !raw.empty()) {
        return std::filesystem::path(raw);
    }
#if defined(_WIN32)
    auto local = get_env_str("LOCALAPPDATA");
    std::filesystem::path base = local.empty() ? (home_dir() / "AppData" / "Local") : std::filesystem::path(local);
    return base / "btk" / "cache";
#else
    auto xdg = get_env_str("XDG_CACHE_HOME");
    std::filesystem::path base = xdg.empty() ? (home_dir() / ".cache") : std::filesystem::path(xdg);
    return base / "btk";
#endif
}

std::filesystem::path game_cache_dir(
    const std::filesystem::path& game,
    std::string_view what) {
    std::error_code ec;
    auto resolved = std::filesystem::weakly_canonical(game, ec);
    if (ec) {
        resolved = std::filesystem::absolute(game, ec);
        if (ec) resolved = game.lexically_normal();
    }
    const std::string tag = sha1_hex(resolved.string()).substr(0, 12);
    return cache_dir() / std::string(what) / tag;
}

std::optional<std::filesystem::path> project_config_path(
    const std::optional<std::filesystem::path>& start) {
    std::error_code ec;
    std::filesystem::path cur = start.has_value()
        ? std::filesystem::weakly_canonical(*start, ec)
        : std::filesystem::current_path(ec);
    if (ec) return std::nullopt;
    while (true) {
        auto candidate = cur / "btk.toml";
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
    for (auto&& [k, v] : tbl) {
        const std::string key_str(k.str());
        const SettingSpec* spec = find_setting(key_str);
        if (spec == nullptr) {
            throw std::invalid_argument(
                path.string() + ": unknown setting '" + key_str + "'; known: elements, game, nmo");
        }
        auto val = v.value<std::string>();
        if (!val.has_value() || val->empty()) {
            throw std::invalid_argument(
                path.string() + ": " + key_str + " must be a non-empty string");
        }
        out[key_str] = spec->is_path ? expand_path(*val, base).string() : *val;
    }
    return out;
}

void write_config(
    const std::filesystem::path& path,
    const std::map<std::string, std::string>& values) {
    if (path.has_parent_path()) {
        std::filesystem::create_directories(path.parent_path());
    }
    std::ostringstream oss;
    oss << "# Ballance toolkit settings; `btk config` reads and changes them.\n";
    for (const auto& spec : kSettings) {
        auto it = values.find(std::string(spec.key));
        if (it != values.end() && !it->second.empty()) {
            oss << spec.key << " = " << toml_quote_string(it->second) << "  # " << spec.help << "\n";
        }
    }
    const std::string content = oss.str();
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    if (!out) {
        throw std::runtime_error("Cannot write config file: " + path.string());
    }
    out.write(content.data(), static_cast<std::streamsize>(content.size()));
    if (!out) {
        throw std::runtime_error("Failed writing config file: " + path.string());
    }
}

std::map<std::string, ConfigEntry> resolved_config(
    const std::optional<std::filesystem::path>& start) {
    std::map<std::string, ConfigEntry> out;

    const auto user_path = user_config_path();
    for (const auto& [k, v] : read_config_file(user_path)) {
        out[k] = ConfigEntry{v, "user"};
    }

    if (auto proj_path = project_config_path(start)) {
        std::error_code ec1, ec2;
        const auto p_canon = std::filesystem::weakly_canonical(*proj_path, ec1);
        const auto u_canon = std::filesystem::weakly_canonical(user_path, ec2);
        const bool same_file = (!ec1 && !ec2) ? (p_canon == u_canon) : (*proj_path == user_path);
        if (!same_file) {
            for (const auto& [k, v] : read_config_file(*proj_path)) {
                out[k] = ConfigEntry{v, "project"};
            }
        }
    }

    std::lock_guard<std::mutex> lock(applied_mutex());
    const auto& applied = applied_env_map();
    for (const auto& spec : kSettings) {
        std::string env_key(spec.env);
        std::string val = get_env_str(env_key.c_str());
        if (val.empty() && spec.key == "game") {
            val = get_env_str("BALLANCE_GAME_DIR");
        }
        if (!val.empty()) {
            auto it = applied.find(env_key);
            if (it == applied.end() || it->second != val) {
                out[std::string(spec.key)] = ConfigEntry{val, "env"};
            }
        }
    }
    return out;
}

void apply_config(const std::optional<std::filesystem::path>& start) {
    auto res = resolved_config(start);
    std::lock_guard<std::mutex> lock(applied_mutex());
    auto& applied = applied_env_map();
    for (const auto& spec : kSettings) {
        auto it = res.find(std::string(spec.key));
        if (it != res.end() && it->second.source != "env") {
            std::string env_key(spec.env);
            set_env_var(env_key.c_str(), it->second.value);
            applied[env_key] = it->second.value;
        }
    }
}

} // namespace btk::core
