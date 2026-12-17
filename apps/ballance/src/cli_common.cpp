#include <cmath>
#include "cli_common.hpp"
#include "btk/core/project.hpp"

#include <algorithm>
#include <atomic>
#include <charconv>
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>

#if defined(_WIN32)
#include <process.h>
#else
#include <unistd.h>
#endif

#include "btk/core/process.hpp"
namespace btk::cli {
void open_page(const std::string& url) {
#ifdef __APPLE__
    auto res = btk::core::run_process({"open",url});
#elif defined(_WIN32)
    auto res = btk::core::run_process({"explorer.exe",url});
#else
    auto res = btk::core::run_process({"xdg-open",url});
#endif
    if (res.exit_code) throw std::runtime_error("failed to open "+url+": "+res.stderr_text);
}


namespace {

std::string canonical_opt(
    const std::string& tok,
    const std::map<std::string, std::string>& aliases) {
    if (auto it = aliases.find(tok); it != aliases.end()) {
        return it->second;
    }
    return tok;
}

std::optional<std::string> env_nonempty(const char* name) {
    const char* v = std::getenv(name);
    if (v && *v != '\0') return std::string(v);
    return std::nullopt;
}

} // namespace

bool ParsedArgs::has_flag(std::string_view name) const {
    return flags.find(std::string(name)) != flags.end();
}

bool ParsedArgs::has_value(std::string_view name) const {
    return values.find(std::string(name)) != values.end();
}

std::optional<std::string> ParsedArgs::get(std::string_view name) const {
    if (auto it = values.find(std::string(name)); it != values.end()) {
        return it->second;
    }
    return std::nullopt;
}

std::string ParsedArgs::get_or(std::string_view name, std::string_view fallback) const {
    if (auto v = get(name); v.has_value()) return *v;
    return std::string(fallback);
}

int ParsedArgs::get_int(std::string_view name, int fallback) const {
    auto v = get(name);
    if (!v.has_value()) return fallback;
    try {
        std::size_t used = 0;
        const auto value = std::stoi(*v, &used);
        if (used != v->size()) throw std::invalid_argument("invalid value");
        return value;
    } catch (...) {
        throw std::invalid_argument("invalid integer for " + std::string(name) + ": " + *v);
    }
}

double ParsedArgs::get_double(std::string_view name, double fallback) const {
    auto v = get(name);
    if (!v.has_value()) return fallback;
    try {
        std::size_t used = 0;
        const auto value = std::stod(*v, &used);
        if (used != v->size() || !std::isfinite(value)) throw std::invalid_argument("invalid value");
        return value;
    } catch (...) {
        throw std::invalid_argument("invalid number for " + std::string(name) + ": " + *v);
    }
}

uint64_t ParsedArgs::get_u64(std::string_view name, uint64_t fallback) const {
    auto v = get(name);
    if (!v.has_value()) return fallback;
    try {
        std::size_t used = 0;
        const auto value = static_cast<uint64_t>(std::stoull(*v, &used, 0));
        if (used != v->size() || v->starts_with("-")) throw std::invalid_argument("invalid value");
        return value;
    } catch (...) {
        throw std::invalid_argument("invalid integer for " + std::string(name) + ": " + *v);
    }
}

std::vector<std::string> ParsedArgs::get_all(std::string_view name) const {
    if (auto it = multi_values.find(std::string(name)); it != multi_values.end()) {
        return it->second;
    }
    return {};
}

std::string ParsedArgs::require_positional(std::size_t idx, std::string_view label) const {
    if (idx >= positionals.size()) {
        throw std::invalid_argument("missing required argument: <" + std::string(label) + ">");
    }
    return positionals[idx];
}

std::string ParsedArgs::require_value(std::string_view name) const {
    auto v = get(name);
    if (!v.has_value()) {
        throw std::invalid_argument("missing required option: " + std::string(name));
    }
    return *v;
}

ParsedArgs parse_args(
    const std::vector<std::string>& raw,
    const std::set<std::string>& bool_flags,
    const std::map<std::string, std::string>& short_aliases) {
    ParsedArgs out;
    bool positional_only = false;

    for (std::size_t i = 0; i < raw.size(); ++i) {
        const std::string& tok = raw[i];
        if (positional_only) {
            out.positionals.push_back(tok);
            continue;
        }
        if (tok == "--") {
            positional_only = true;
            continue;
        }
        if (tok == "-h" || tok == "--help") {
            out.flags.insert("--help");
            continue;
        }
        if (tok.size() >= 2 && tok[0] == '-') {
            const auto eq = tok.find('=');
            if (eq != std::string::npos) {
                std::string key = canonical_opt(tok.substr(0, eq), short_aliases);
                std::string val = tok.substr(eq + 1);
                if (bool_flags.count(key)) throw std::invalid_argument(key + " does not accept a value");
                out.ordered_values.emplace_back(key, val);
                out.values[key] = val;
                out.multi_values[key].push_back(val);
                continue;
            }
            std::string key = canonical_opt(tok, short_aliases);
            if (bool_flags.count(key) > 0) {
                out.flags.insert(key);
                continue;
            }
            if (i + 1 >= raw.size()) {
                throw std::invalid_argument("option requires a value: " + tok);
            }
            const std::string& val = raw[++i];
            if (val.starts_with("--")) throw std::invalid_argument(key + " requires a value");
            out.ordered_values.emplace_back(key, val);
            out.values[key] = val;
            out.multi_values[key].push_back(val);
            continue;
        }
        out.positionals.push_back(tok);
    }
    return out;
}

btk::core::Nmo resolve_nmo(const ParsedArgs& args) {
    if (auto v = args.get("--nmo"); v.has_value() && !v->empty()) {
        if (std::filesystem::path(*v).has_parent_path()) return btk::core::Nmo(std::filesystem::absolute(*v).string());
        return btk::core::Nmo(*v);
    }
    return btk::core::Nmo();
}

std::optional<std::filesystem::path> resolve_game(const ParsedArgs& args) {
    if (auto v = args.get("--game"); v.has_value() && !v->empty()) {
        return std::filesystem::absolute(*v);
    }
    if (auto v = env_nonempty("BALLANCE")) return std::filesystem::absolute(*v);
    if (auto v = env_nonempty("BALLANCE_GAME_DIR")) return std::filesystem::absolute(*v);
    auto cfg = btk::core::resolved_config();
    if (auto it = cfg.find("game"); it != cfg.end() && !it->second.value.empty()) {
        return std::filesystem::absolute(it->second.value);
    }
    return std::nullopt;
}

std::filesystem::path require_game(const ParsedArgs& args, std::string_view command_name) {
    if (auto g = resolve_game(args); g.has_value()) return *g;
    throw CliError(
        std::string(command_name) + " requires the Ballance game directory",
        "run 'ballance config set game /path/to/Ballance' or pass --game <DIR>",
        2);
}

std::filesystem::path resolve_work_dir(const ParsedArgs& args, std::string_view tag) {
    if (auto v = args.get("--work"); v.has_value() && !v->empty()) {
        std::filesystem::path p(*v);
        std::filesystem::create_directories(p);
        return p;
    }
    static std::atomic<uint64_t> s_work_seq{0};
#if defined(_WIN32)
    const auto pid = static_cast<long>(::_getpid());
#else
    const auto pid = static_cast<long>(::getpid());
#endif
    auto now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                      std::chrono::steady_clock::now().time_since_epoch())
                      .count();
    std::filesystem::path p =
        std::filesystem::temp_directory_path() /
        ("btk_" + std::string(tag) + "_" + std::to_string(pid) + "_" +
         std::to_string(now_ms) + "_" + std::to_string(++s_work_seq));
    std::filesystem::create_directories(p);
    return p;
}

ResolvedLevel resolve_level(
    std::string_view spec,
    const std::optional<std::filesystem::path>& game) {
    // Check official level number 1..13
    if (!spec.empty() && std::all_of(spec.begin(), spec.end(), [](unsigned char c) {
            return c >= '0' && c <= '9';
        })) {
        int num = 0;
        auto [ptr, ec] = std::from_chars(spec.data(), spec.data() + spec.size(), num);
        if (ec == std::errc{} && ptr == spec.data() + spec.size() && num >= 1 && num <= 13) {
            if (!game.has_value()) {
                throw CliError(
                    "official level number " + std::to_string(num) + " requires the Ballance game directory",
                    "run 'ballance config set game /path/to/Ballance' or pass --game <DIR>",
                    2);
            }
            std::ostringstream oss;
            oss << "Level_" << std::setw(2) << std::setfill('0') << num << ".NMO";
            std::filesystem::path p = *game / "3D Entities" / "Level" / oss.str();
            if (!std::filesystem::exists(p)) {
                throw std::runtime_error("official level file not found: " + p.string());
            }
            return ResolvedLevel{p, num};
        }
    }

    std::filesystem::path p(spec);
    if (std::filesystem::is_directory(p)) {
        if (std::filesystem::exists(p / "manifest.json")) {
            return ResolvedLevel{p, std::nullopt};
        }
    }
    if (!std::filesystem::exists(p)) {
        throw std::runtime_error("level path not found: " + p.string());
    }
    // Infer official level number only when the file resides inside the game's Level directory
    std::string fname = p.filename().string();
    std::optional<int> official;
    bool under_game = !game.has_value();
    if (game.has_value()) {
        std::error_code ec1, ec2;
        const auto cp = std::filesystem::weakly_canonical(p, ec1);
        const auto cg = std::filesystem::weakly_canonical(*game, ec2);
        if (!ec1 && !ec2) {
            const auto s_p = cp.string();
            const auto s_g = cg.string();
            under_game = (s_p.rfind(s_g, 0) == 0);
        }
    }
    if (under_game && fname.size() >= 8 && fname.rfind("Level_", 0) == 0) {
        int num = 0;
        auto [ptr, ec] = std::from_chars(fname.data() + 6, fname.data() + 8, num);
        if (ec == std::errc{} && num >= 1 && num <= 13) {
            official = num;
        }
    }
    return ResolvedLevel{p, official};
}

std::string read_text_file(const std::filesystem::path& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        throw std::runtime_error("failed to open file for reading: " + path.string());
    }
    std::ostringstream oss;
    oss << in.rdbuf();
    return oss.str();
}

void write_text_file(const std::filesystem::path& path, std::string_view content) {
    if (path.has_parent_path()) {
        std::filesystem::create_directories(path.parent_path());
    }
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    if (!out) {
        throw std::runtime_error("failed to open file for writing: " + path.string());
    }
    out.write(content.data(), static_cast<std::streamsize>(content.size()));
    if (!out) {
        throw std::runtime_error("failed to write file: " + path.string());
    }
}

std::size_t pack_project_dir(
    const btk::core::Nmo& nmo,
    const std::filesystem::path& project_dir,
    const std::filesystem::path& out_nmo,
    int compress) {
    const std::filesystem::path folder =
        std::filesystem::is_directory(project_dir) ? project_dir : project_dir.parent_path();
    btk::core::PackReleaseOptions opts;
    opts.compress = compress;
    opts.optimize = false;
    const auto res = btk::core::pack_project_release(folder, out_nmo, nmo, opts);
    return res.size_bytes;
}

} // namespace btk::cli
