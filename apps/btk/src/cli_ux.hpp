#pragma once

#include "cli_common.hpp"

#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace btk::cli {

/// Prints a formatted error message (with optional actionable hint) to stderr.
void print_error(std::string_view message, std::string_view hint = {});

/// Prints the grouped, TTY-aware top-level help page.
void print_root_help(const std::vector<CommandSpec>& commands);

/// Prints structured help for a command or subcommand (`full_name` e.g. "ballance verify shadow").
void print_command_help(const CommandSpec& cmd, std::string_view full_name);

/// Computes Levenshtein edit distance between two ASCII strings.
std::size_t edit_distance(std::string_view a, std::string_view b) noexcept;

/// Returns the closest candidate within a sensible edit-distance threshold, if any.
std::optional<std::string> suggest_closest(
    std::string_view input,
    const std::vector<std::string>& candidates);

/// Returns a migration hint if `cmd_name` was retired or moved under a subcommand group.
std::optional<std::string> find_retired_hint(std::string_view cmd_name);

/// Dispatches top-level argv tokens (excluding argv[0]) against the command tree.
int dispatch_cli(const std::vector<CommandSpec>& commands, const std::vector<std::string>& tokens);

/// Generates a nested shell completion script for zsh, bash, fish, or powershell.
std::string generate_completion_script(
    std::string_view shell,
    const std::vector<CommandSpec>& commands);

/// Prints setup instructions when `ballance completion` is run without a shell argument.
void print_completion_guide();

} // namespace btk::cli
