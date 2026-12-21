#pragma once

#include "btk/core/config.hpp"
#include "btk/core/json_util.hpp"
#include "btk/core/nmo.hpp"

#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace btk::cli {

inline std::string cli_executable;
void open_page(const std::string& url);

struct CliError : public std::runtime_error {
    std::string hint;
    int exit_code;

    CliError(std::string message, std::string hint_text = {}, int code = 1)
        : std::runtime_error(std::move(message)), hint(std::move(hint_text)), exit_code(code) {}
};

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
/// short aliases (e.g. {"-o", "--out"}). Supports `--opt=val` and `--opt val`.
ParsedArgs parse_args(
    const std::vector<std::string>& raw,
    const std::set<std::string>& bool_flags,
    const std::map<std::string, std::string>& short_aliases = {});

enum class CommandGroup {
    Authoring,
    LevelPlay,
    CheckVerify,
    ExtractMeta,
    Tas,
    Setup,
};

struct OptionSpec {
    std::string long_name;      // e.g. "--out"
    std::string short_name;     // e.g. "-o" (empty if none)
    std::string value_hint;     // e.g. "PATH" (empty => boolean flag)
    std::string description;    // concise one-line help text
    std::string default_value;  // optional default shown in help
    bool optional_value = false;

    bool takes_value() const noexcept { return !value_hint.empty(); }
};

struct CommandSpec {
    std::string name;
    CommandGroup group = CommandGroup::Authoring;
    std::string summary;
    std::string usage;
    std::vector<OptionSpec> options;
    std::vector<std::string> examples;
    std::vector<CommandSpec> subcommands;
    std::function<int(const std::vector<std::string>&)> handler;
};

/// Resolves `--nmo`, `$NMO`, or saved `btk.toml`.
btk::core::Nmo resolve_nmo(const ParsedArgs& args);

/// Resolves `--game`, `$BALLANCE`, or saved `btk.toml`.
std::optional<std::filesystem::path> resolve_game(const ParsedArgs& args);

/// Like resolve_game(), but throws a CliError with setup hint when missing.
std::filesystem::path require_game(const ParsedArgs& args, std::string_view command_name);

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

// Helpers shared across CLI modules
int build_gallery(const ParsedArgs&, const std::filesystem::path&);
int shadow_check_render(const ParsedArgs&, const std::filesystem::path&, const std::filesystem::path&);

// Command handlers exported by each CLI module
int cmd_schema(const std::vector<std::string>& raw);
int cmd_catalog(const std::vector<std::string>& raw);
int cmd_plan(const std::vector<std::string>& raw);
int cmd_build(const std::vector<std::string>& raw);
int cmd_pack(const std::vector<std::string>& raw);
int cmd_puzzle(const std::vector<std::string>& raw);
int cmd_progression(const std::vector<std::string>& raw);
int cmd_pipeline(const std::vector<std::string>& raw);

int cmd_solve(const std::vector<std::string>& raw);
int cmd_refine(const std::vector<std::string>& raw);
int cmd_info(const std::vector<std::string>& raw);
int cmd_compare(const std::vector<std::string>& raw);
int cmd_shadow_check(const std::vector<std::string>& raw);
int cmd_camera(const std::vector<std::string>& raw);
int cmd_verify(const std::vector<std::string>& raw);
int cmd_check(const std::vector<std::string>& raw);
int cmd_fuzz(const std::vector<std::string>& raw);
int cmd_preview(const std::vector<std::string>& raw);
int cmd_export_scene(const std::vector<std::string>& raw);

int cmd_tas_resume(const std::vector<std::string>& raw);
int cmd_tas_session(const std::vector<std::string>& raw);
int cmd_records(const std::vector<std::string>& raw);
int cmd_seek(const std::vector<std::string>& raw);
int cmd_view(const std::vector<std::string>& raw);
int cmd_readability(const std::vector<std::string>& raw);
int cmd_verify_stability(const std::vector<std::string>& raw);
int cmd_verify_receivers(const std::vector<std::string>& raw);
int cmd_verify_branches(const std::vector<std::string>& raw);
int cmd_verify_shadow_pixels(const std::vector<std::string>& raw);
int cmd_verify_rooms(const std::vector<std::string>& raw);
int cmd_verify_physics(const std::vector<std::string>& raw);
int cmd_verify_scenarios(const std::vector<std::string>& raw);
int cmd_verify_shortcuts(const std::vector<std::string>& raw);
int cmd_verify_native_motion(const std::vector<std::string>& raw);
int cmd_verify_pool_search(const std::vector<std::string>& raw);
int cmd_verify_acceptance(const std::vector<std::string>& raw);

int cmd_new(const std::vector<std::string>& raw);
int cmd_unpack(const std::vector<std::string>& raw);
int cmd_audit(const std::vector<std::string>& raw);
int cmd_topology(const std::vector<std::string>& raw);
int cmd_trace(const std::vector<std::string>& raw);
int cmd_connect(const std::vector<std::string>& raw);
int cmd_pieces(const std::vector<std::string>& raw);
int cmd_textures(const std::vector<std::string>& raw);
int cmd_edit(const std::vector<std::string>& raw);
int cmd_install(const std::vector<std::string>& raw);
int cmd_try(const std::vector<std::string>& raw);
int cmd_tas_editor(const std::vector<std::string>& raw);
int cmd_penetration(const std::vector<std::string>& raw);
int cmd_models(const std::vector<std::string>& raw);
int cmd_visual(const std::vector<std::string>& raw);
int cmd_client(const std::vector<std::string>& raw);
int cmd_harness(const std::vector<std::string>& raw);
int cmd_elements(const std::vector<std::string>& raw);
int cmd_materials(const std::vector<std::string>& raw);
int cmd_resources(const std::vector<std::string>& raw);
int cmd_motion_catalog(const std::vector<std::string>& raw);
int cmd_play(const std::vector<std::string>& raw);
int cmd_check_evidence(const std::vector<std::string>& raw);
int cmd_verify_tolerance(const std::vector<std::string>& raw);

int cmd_editor(const std::vector<std::string>& raw);
int cmd_config(const std::vector<std::string>& raw);
int cmd_doctor(const std::vector<std::string>& raw);
int cmd_assets(const std::vector<std::string>& raw);
int cmd_dev(const std::vector<std::string>& raw);

/// Central command tree builder (defined in cli_registry.cpp).
std::vector<CommandSpec> build_command_tree();

} // namespace btk::cli
