#pragma once

#include "btk/core/config.hpp"
#include "btk/core/json_util.hpp"
#include "btk/core/nmo.hpp"

#include <filesystem>
#include <functional>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <vector>

namespace btk::cli {

inline std::string cli_executable;
void open_page(const std::string& url);
struct ParsedArgs;
int build_gallery(const ParsedArgs&,const std::filesystem::path&);
int shadow_check_render(const ParsedArgs&,const std::filesystem::path&,const std::filesystem::path&);
int cmd_editor(const std::vector<std::string>& raw);
int cmd_client(const std::vector<std::string>& raw);

struct ParsedArgs {
    std::vector<std::string> positionals;
    std::vector<std::pair<std::string, std::string>> ordered_values;
    std::map<std::string, std::string> values;
    std::map<std::string, std::vector<std::string>> multi_values;
    std::set<std::string> flags;

    bool has_flag(std::string_view name) const;
    bool has_value(std::string_view name) const;
    std::optional<std::string> get(std::string_view name) const;
    std::string get_or(std::string_view name, std::string_view fallback) const;
    int get_int(std::string_view name, int fallback) const;
    double get_double(std::string_view name, double fallback) const;
    uint64_t get_u64(std::string_view name, uint64_t fallback) const;
    std::vector<std::string> get_all(std::string_view name) const;
    std::string require_positional(std::size_t idx, std::string_view label) const;
    std::string require_value(std::string_view name) const;
};

/// Parses argv[start..argc) given lists of boolean flag names (e.g. "--json") and
/// value option names (e.g. "--out", "-o"). Supports `--opt=val` and `--opt val`.
ParsedArgs parse_args(
    const std::vector<std::string>& raw,
    const std::set<std::string>& bool_flags,
    const std::map<std::string, std::string>& short_aliases = {});

struct CommandSpec {
    std::string name;
    std::string summary;
    std::string usage;
    std::vector<std::string> options;
    std::function<int(const std::vector<std::string>&)> handler;
};

/// Resolves `--nmo`, `$NMO`, `$NMO_BIN`, or saved `ballance.toml`.
btk::core::Nmo resolve_nmo(const ParsedArgs& args);

/// Resolves `--game`, `$BALLANCE`, `$BALLANCE_GAME_DIR`, or saved `ballance.toml`.
std::optional<std::filesystem::path> resolve_game(const ParsedArgs& args);

/// Resolves `--work` or creates a clean temporary directory under `std::filesystem::temp_directory_path()`.
std::filesystem::path resolve_work_dir(const ParsedArgs& args, std::string_view tag);

/// Resolves a level specifier: official integer 1..13, `.nmo` file, or built project directory.
struct ResolvedLevel {
    std::filesystem::path path;
    std::optional<int> official_level;
};
ResolvedLevel resolve_level(
    std::string_view spec,
    const std::optional<std::filesystem::path>& game);

std::string read_text_file(const std::filesystem::path& path);
void write_text_file(const std::filesystem::path& path, std::string_view content);

/// Packs a project directory (`manifest.json`) to `out_nmo` via `nmo patch apply`.
std::size_t pack_project_dir(
    const btk::core::Nmo& nmo,
    const std::filesystem::path& project_dir,
    const std::filesystem::path& out_nmo,
    int compress = 9);

// Registration hooks implemented in each command module
int cmd_history(const std::vector<std::string>& raw);
void register_build_plan_commands(std::vector<CommandSpec>& out);
void register_play_verify_commands(std::vector<CommandSpec>& out);
void register_specialized_commands(std::vector<CommandSpec>& out);
void register_studio_extra_commands(std::vector<CommandSpec>& out);
void register_tools_dev_commands(std::vector<CommandSpec>& out, const std::vector<CommandSpec>& all_commands);

} // namespace btk::cli
