#include "cli_ux.hpp"

#include "btk/core/version.hpp"

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <sstream>

#if defined(_WIN32)
#include <io.h>
#else
#include <unistd.h>
#endif

namespace btk::cli {

namespace {

bool use_color(bool is_stderr) noexcept {
    if (const char* nc = std::getenv("NO_COLOR"); nc && *nc != '\0') return false;
    if (const char* cc = std::getenv("CLICOLOR"); cc && std::string_view(cc) == "0") return false;
    if (const char* term = std::getenv("TERM"); term && std::string_view(term) == "dumb") return false;
#if defined(_WIN32)
    return ::_isatty(is_stderr ? 2 : 1) != 0;
#else
    return ::isatty(is_stderr ? STDERR_FILENO : STDOUT_FILENO) != 0;
#endif
}

struct Style {
    bool enabled = false;
    explicit Style(bool is_stderr = false) : enabled(use_color(is_stderr)) {}

    std::string bold(std::string_view s) const {
        return enabled ? ("\033[1m" + std::string(s) + "\033[0m") : std::string(s);
    }
    std::string dim(std::string_view s) const {
        return enabled ? ("\033[2m" + std::string(s) + "\033[0m") : std::string(s);
    }
    std::string heading(std::string_view s) const {
        return enabled ? ("\033[1;36m" + std::string(s) + "\033[0m") : std::string(s);
    }
    std::string err(std::string_view s) const {
        return enabled ? ("\033[1;31m" + std::string(s) + "\033[0m") : std::string(s);
    }
    std::string hint(std::string_view s) const {
        return enabled ? ("\033[1;33m" + std::string(s) + "\033[0m") : std::string(s);
    }
};

std::string to_lower_ascii(std::string_view s) {
    std::string out(s);
    for (char& c : out) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return out;
}

std::string_view group_title(CommandGroup g) noexcept {
    switch (g) {
        case CommandGroup::Authoring:   return "Authoring & Building";
        case CommandGroup::LevelPlay:   return "Level Tools & Play";
        case CommandGroup::CheckVerify: return "Check & Verify";
        case CommandGroup::ExtractMeta: return "Extract & Metadata";
        case CommandGroup::Tas:         return "Autoplay & TAS";
        case CommandGroup::Setup:       return "Setup & Environment";
    }
    return "Commands";
}

const CommandSpec* find_command(const std::vector<CommandSpec>& list, std::string_view name) {
    for (const auto& c : list) {
        if (c.name == name) return &c;
    }
    return nullptr;
}

const OptionSpec* find_option(const CommandSpec& cmd, std::string_view flag) {
    for (const auto& o : cmd.options) {
        if (o.long_name == flag || (!o.short_name.empty() && o.short_name == flag)) {
            return &o;
        }
    }
    return nullptr;
}

std::vector<std::string> option_names(const CommandSpec& cmd) {
    std::vector<std::string> names;
    for (const auto& o : cmd.options) {
        if (!o.long_name.empty()) names.push_back(o.long_name);
        if (!o.short_name.empty()) names.push_back(o.short_name);
    }
    names.emplace_back("--help");
    names.emplace_back("-h");
    return names;
}

std::string format_option_label(const OptionSpec& o) {
    std::string label;
    if (!o.short_name.empty()) {
        label = o.short_name + ", " + o.long_name;
    } else {
        label = "    " + o.long_name;
    }
    if (!o.value_hint.empty()) {
        label += " <" + o.value_hint + ">";
    }
    return label;
}

std::string esc_single_posix(std::string_view s) {
    std::string out;
    out.reserve(s.size());
    for (char c : s) {
        if (c == '\'') out += "'\\''";
        else out.push_back(c);
    }
    return out;
}

std::string esc_single_fish(std::string_view s) {
    std::string out;
    out.reserve(s.size());
    for (char c : s) {
        if (c == '\'' || c == '\\') out.push_back('\\');
        out.push_back(c);
    }
    return out;
}

std::string esc_single_ps(std::string_view s) {
    std::string out;
    out.reserve(s.size());
    for (char c : s) {
        if (c == '\'') out += "''";
        else out.push_back(c);
    }
    return out;
}

int validate_and_run(
    const CommandSpec& cmd,
    const std::string& full_name,
    const std::vector<std::string>& sub_args) {
    std::vector<std::string> normalized;
    normalized.reserve(sub_args.size());
    bool after_dd = false;
    for (std::size_t i = 0; i < sub_args.size(); ++i) {
        const auto& tok = sub_args[i];
        if (after_dd) {
            normalized.push_back(tok);
            continue;
        }
        if (tok == "--") {
            after_dd = true;
            normalized.push_back(tok);
            continue;
        }
        if (tok == "-h" || tok == "--help") {
            print_command_help(cmd, full_name);
            return 0;
        }
        const bool is_long = tok.starts_with("--") && tok.size() > 2;
        const bool is_short_eq =
            tok.size() >= 3 && tok[0] == '-' &&
            std::isalpha(static_cast<unsigned char>(tok[1])) && tok[2] == '=';
        const bool is_short_bundle =
            !is_long && !is_short_eq && tok.size() >= 2 && tok[0] == '-' &&
            std::isalpha(static_cast<unsigned char>(tok[1])) &&
            std::all_of(tok.begin() + 1, tok.end(), [](unsigned char c) {
                return std::isalpha(c) != 0;
            });
        if (!is_long && !is_short_eq && !is_short_bundle) {
            normalized.push_back(tok);
            continue;
        }

        auto unknown_opt = [&](const std::string& key) {
            const auto suggestion = suggest_closest(key, option_names(cmd));
            std::string hint;
            if (suggestion) {
                hint = "did you mean '" + *suggestion + "'? Run '" + full_name + " --help' for options.";
            } else {
                hint = "run '" + full_name + " --help' to see valid options.";
            }
            print_error("unknown option '" + key + "' for '" + full_name + "'", hint);
            return 2;
        };

        auto is_uint_tok = [](std::string_view s) {
            return !s.empty() && std::all_of(s.begin(), s.end(), [](unsigned char c) {
                return std::isdigit(c) != 0;
            });
        };

        if (is_long || is_short_eq) {
            const auto eq = tok.find('=');
            const std::string key = (eq == std::string::npos) ? tok : tok.substr(0, eq);
            const OptionSpec* spec = find_option(cmd, key);
            if (!spec) return unknown_opt(key);
            if (eq != std::string::npos && !spec->takes_value()) {
                print_error(
                    "option '" + key + "' does not accept a value",
                    "run '" + full_name + " --help' for usage.");
                return 2;
            }
            normalized.push_back(tok);
            if (spec->takes_value() && eq == std::string::npos) {
                if (spec->optional_value) {
                    if (i + 1 < sub_args.size() && is_uint_tok(sub_args[i + 1])) {
                        normalized.push_back(sub_args[++i]);
                    }
                } else {
                    if (i + 1 >= sub_args.size()) {
                        print_error(
                            "option '" + key + "' requires a value (<" + spec->value_hint + ">)",
                            "run '" + full_name + " --help' for usage.");
                        return 2;
                    }
                    normalized.push_back(sub_args[++i]); // Skip the option's value token cleanly.
                }
            }
            continue;
        }

        // Bundled or single short flags (e.g. -q, -abc, -qw 4)
        for (std::size_t k = 1; k < tok.size(); ++k) {
            const std::string key = std::string("-") + tok[k];
            if (key == "-h") {
                print_command_help(cmd, full_name);
                return 0;
            }
            const OptionSpec* spec = find_option(cmd, key);
            if (!spec) return unknown_opt(key);
            normalized.push_back(key);
            if (spec->takes_value()) {
                if (k + 1 < tok.size()) {
                    print_error(
                        "option '" + key + "' requires a value (<" + spec->value_hint +
                            ">) and cannot be bundled before '" + tok.substr(k + 1) + "'",
                        "pass it separately, e.g. '" + key + " <" + spec->value_hint + ">'.");
                    return 2;
                }
                if (spec->optional_value) {
                    if (i + 1 < sub_args.size() && is_uint_tok(sub_args[i + 1])) {
                        normalized.push_back(sub_args[++i]);
                    }
                } else {
                    if (i + 1 >= sub_args.size()) {
                        print_error(
                            "option '" + key + "' requires a value (<" + spec->value_hint + ">)",
                            "run '" + full_name + " --help' for usage.");
                        return 2;
                    }
                    normalized.push_back(sub_args[++i]);
                }
            }
        }
    }

    if (!cmd.handler) {
        print_command_help(cmd, full_name);
        return 0;
    }
    return cmd.handler(normalized);
}

} // namespace

void print_error(std::string_view message, std::string_view hint) {
    const Style st(true);
    std::cerr << st.err("error:") << " " << message << "\n";
    if (!hint.empty()) {
        std::cerr << "  " << st.hint("hint:") << " " << hint << "\n";
    }
}

void print_root_help(const std::vector<CommandSpec>& commands) {
    const Style st(false);
    std::cout << st.bold("btk") << " " << st.dim(btk::core::kToolkitVersion)
              << " — Ballance level toolchain\n\n"
              << st.heading("Usage") << "\n"
              << "  btk <command> [subcommand] [options]\n"
              << "  btk help <command> [subcommand]\n"
              << "  btk --version\n\n";

    std::size_t max_w = 0;
    for (const auto& c : commands) max_w = std::max(max_w, c.name.size());
    const std::size_t col_w = std::max<std::size_t>(max_w + 3, 14);

    constexpr CommandGroup kOrder[] = {
        CommandGroup::Authoring,
        CommandGroup::LevelPlay,
        CommandGroup::CheckVerify,
        CommandGroup::ExtractMeta,
        CommandGroup::Tas,
        CommandGroup::Setup,
    };
    for (CommandGroup g : kOrder) {
        bool any = false;
        for (const auto& c : commands) {
            if (c.group == g) { any = true; break; }
        }
        if (!any) continue;
        std::cout << st.heading(group_title(g)) << "\n";
        for (const auto& c : commands) {
            if (c.group != g) continue;
            const std::size_t pad = col_w > c.name.size() ? (col_w - c.name.size()) : 2;
            std::cout << "  " << st.bold(c.name) << std::string(pad, ' ') << c.summary << "\n";
        }
        std::cout << "\n";
    }
    std::cout << st.dim("Run 'btk <command> --help' for subcommands, options, and examples.") << "\n";
}

void print_command_help(const CommandSpec& cmd, std::string_view full_name) {
    const Style st(false);
    std::cout << st.bold(full_name) << " — " << cmd.summary << "\n\n";
    if (!cmd.usage.empty()) {
        std::cout << st.heading("Usage") << "\n  " << cmd.usage << "\n\n";
    }

    if (!cmd.subcommands.empty()) {
        std::size_t max_w = 0;
        for (const auto& sc : cmd.subcommands) max_w = std::max(max_w, sc.name.size());
        const std::size_t col_w = std::max<std::size_t>(max_w + 3, 14);
        std::cout << st.heading("Subcommands") << "\n";
        for (const auto& sc : cmd.subcommands) {
            const std::size_t pad = col_w > sc.name.size() ? (col_w - sc.name.size()) : 2;
            std::cout << "  " << st.bold(sc.name) << std::string(pad, ' ') << sc.summary << "\n";
        }
        std::cout << "\n";
    }

    std::vector<OptionSpec> visible = cmd.options;
    visible.push_back(OptionSpec{"--help", "-h", "", "Show this help message", ""});

    std::size_t opt_w = 0;
    for (const auto& o : visible) opt_w = std::max(opt_w, format_option_label(o).size());
    const std::size_t col_w = std::min<std::size_t>(std::max<std::size_t>(opt_w + 2, 20), 36);

    std::cout << st.heading("Options") << "\n";
    for (const auto& o : visible) {
        const std::string lbl = format_option_label(o);
        std::cout << "  " << st.bold(lbl);
        if (lbl.size() < col_w) {
            std::cout << std::string(col_w - lbl.size(), ' ');
        } else {
            std::cout << "  ";
        }
        std::cout << o.description;
        if (!o.default_value.empty()) {
            std::cout << " " << st.dim("[default: " + o.default_value + "]");
        }
        std::cout << "\n";
    }

    if (!cmd.examples.empty()) {
        std::cout << "\n" << st.heading("Examples") << "\n";
        for (const auto& ex : cmd.examples) {
            std::cout << "  " << st.dim("$") << " " << ex << "\n";
        }
    }
}

std::size_t edit_distance(std::string_view a, std::string_view b) noexcept {
    const std::string la = to_lower_ascii(a);
    const std::string lb = to_lower_ascii(b);
    const std::size_t m = la.size();
    const std::size_t n = lb.size();
    std::vector<std::size_t> prev(n + 1), curr(n + 1);
    for (std::size_t j = 0; j <= n; ++j) prev[j] = j;
    for (std::size_t i = 1; i <= m; ++i) {
        curr[0] = i;
        for (std::size_t j = 1; j <= n; ++j) {
            const std::size_t cost = (la[i - 1] == lb[j - 1]) ? 0u : 1u;
            curr[j] = std::min({prev[j] + 1, curr[j - 1] + 1, prev[j - 1] + cost});
        }
        std::swap(prev, curr);
    }
    return prev[n];
}

std::optional<std::string> suggest_closest(
    std::string_view input,
    const std::vector<std::string>& candidates) {
    if (input.empty() || candidates.empty()) return std::nullopt;
    const std::size_t max_dist = (input.size() <= 4) ? 1u : (input.size() <= 8 ? 2u : 3u);
    std::size_t best_d = max_dist + 1;
    std::string best;
    for (const auto& cand : candidates) {
        const std::size_t d = edit_distance(input, cand);
        if (d < best_d) {
            best_d = d;
            best = cand;
        }
    }
    if (best_d <= max_dist && !best.empty()) return best;
    return std::nullopt;
}

int dispatch_cli(const std::vector<CommandSpec>& commands, const std::vector<std::string>& tokens) {
    if (tokens.empty()) {
        print_root_help(commands);
        return 0;
    }

    const std::string_view first = tokens[0];
    if (first == "--version" || first == "-V") {
        std::cout << "btk " << btk::core::kToolkitVersion << "\n";
        return 0;
    }
    if (first == "--help" || first == "-h") {
        print_root_help(commands);
        return 0;
    }
    if (first == "help") {
        if (tokens.size() < 2) {
            print_root_help(commands);
            return 0;
        }
        const CommandSpec* cmd = find_command(commands, tokens[1]);
        if (!cmd) {
            std::vector<std::string> names;
            for (const auto& c : commands) names.push_back(c.name);
            auto sug = suggest_closest(tokens[1], names);
            print_error("unknown command '" + tokens[1] + "'",
                        sug ? ("did you mean '" + *sug + "'?") : "run 'btk --help' for all commands.");
            return 2;
        }
        if (tokens.size() >= 3 && !cmd->subcommands.empty()) {
            const CommandSpec* sub = find_command(cmd->subcommands, tokens[2]);
            if (!sub) {
                std::vector<std::string> snames;
                for (const auto& s : cmd->subcommands) snames.push_back(s.name);
                auto sug = suggest_closest(tokens[2], snames);
                print_error("unknown subcommand '" + tokens[2] + "' for 'btk " + cmd->name + "'",
                            sug ? ("did you mean '" + *sug + "'?") : ("run 'btk " + cmd->name + " --help'"));
                return 2;
            }
            print_command_help(*sub, "btk " + cmd->name + " " + sub->name);
            return 0;
        }
        print_command_help(*cmd, "btk " + cmd->name);
        return 0;
    }

    const CommandSpec* cmd = find_command(commands, first);
    if (!cmd) {
        std::vector<std::string> names;
        for (const auto& c : commands) names.push_back(c.name);
        auto sug = suggest_closest(first, names);
        std::string hint = sug
            ? ("did you mean '" + *sug + "'? Run 'btk --help' for all commands.")
            : "run 'btk --help' for available commands.";
        print_error("unknown command '" + std::string(first) + "'", hint);
        return 2;
    }

    std::vector<std::string> rest(tokens.begin() + 1, tokens.end());

    // Handle nested subcommands cleanly.
    if (!cmd->subcommands.empty()) {
        if (rest.empty()) {
            if (!cmd->handler) {
                print_command_help(*cmd, "btk " + cmd->name);
                return 0;
            }
        } else {
            const std::string& maybe_sub = rest[0];
            if (maybe_sub == "-h" || maybe_sub == "--help") {
                print_command_help(*cmd, "btk " + cmd->name);
                return 0;
            }
            if (const CommandSpec* sub = find_command(cmd->subcommands, maybe_sub)) {
                std::vector<std::string> sub_rest(rest.begin() + 1, rest.end());
                return validate_and_run(*sub, "btk " + cmd->name + " " + sub->name, sub_rest);
            }
            std::vector<std::string> snames;
            for (const auto& s : cmd->subcommands) snames.push_back(s.name);
            const auto sug = suggest_closest(maybe_sub, snames);
            if (!cmd->handler) {
                std::string hint = sug
                    ? ("did you mean '" + *sug + "'? Run 'btk " + cmd->name + " --help'.")
                    : ("run 'btk " + cmd->name + " --help' to list subcommands.");
                print_error("unknown subcommand '" + maybe_sub + "' for 'btk " + cmd->name + "'", hint);
                return 2;
            }
            // For dual-mode commands (default <level> + subcommands), catch obvious subcommand typos
            // when the token is neither an existing path nor an official level number.
            const bool is_num = !maybe_sub.empty() &&
                std::all_of(maybe_sub.begin(), maybe_sub.end(), [](unsigned char ch) {
                    return std::isdigit(ch) != 0;
                });
            if (sug.has_value() && !maybe_sub.starts_with('-') && !is_num &&
                !std::filesystem::exists(std::filesystem::path(maybe_sub))) {
                print_error(
                    "unknown subcommand '" + maybe_sub + "' for 'btk " + cmd->name + "'",
                    "did you mean '" + *sug + "'? Run 'btk " + cmd->name + " --help' for usage.");
                return 2;
            }
        }
    }

    return validate_and_run(*cmd, "btk " + cmd->name, rest);
}

std::string generate_completion_script(
    std::string_view shell,
    const std::vector<CommandSpec>& commands) {
    std::ostringstream out;
    if (shell == "zsh") {
        out << "#compdef btk\n"
            << "_btk() {\n"
            << "  local -a commands\n"
            << "  commands=(\n";
        for (const auto& c : commands) {
            out << "    '" << c.name << ":" << esc_single_posix(c.summary) << "'\n";
        }
        out << "  )\n"
            << "  if (( CURRENT == 2 )); then\n"
            << "    _describe 'command' commands\n"
            << "    return\n"
            << "  fi\n"
            << "  case $words[2] in\n";
        for (const auto& c : commands) {
            out << "    " << c.name << ")\n";
            if (!c.subcommands.empty()) {
                out << "      if (( CURRENT == 3 )); then\n"
                    << "        local -a subcmds\n"
                    << "        subcmds=(\n";
                for (const auto& sc : c.subcommands) {
                    out << "          '" << sc.name << ":" << esc_single_posix(sc.summary) << "'\n";
                }
                out << "        )\n"
                    << "        _describe 'subcommand' subcmds\n";
                if (c.handler) out << "        _files\n";
                out << "        return\n"
                    << "      fi\n"
                    << "      case $words[3] in\n";
                for (const auto& sc : c.subcommands) {
                    out << "        " << sc.name << ") _arguments";
                    for (const auto& o : sc.options) {
                        out << " '" << o.long_name << "[" << esc_single_posix(o.description) << "]'";
                        if (!o.short_name.empty()) {
                            out << " '" << o.short_name << "[" << esc_single_posix(o.description) << "]'";
                        }
                    }
                    out << " '*:file:_files' ;;\n";
                }
                if (c.handler) {
                    out << "        *) _arguments";
                    for (const auto& o : c.options) {
                        out << " '" << o.long_name << "[" << esc_single_posix(o.description) << "]'";
                        if (!o.short_name.empty()) {
                            out << " '" << o.short_name << "[" << esc_single_posix(o.description) << "]'";
                        }
                    }
                    out << " '*:file:_files' ;;\n";
                }
                out << "      esac\n";
            } else {
                out << "      _arguments";
                for (const auto& o : c.options) {
                    out << " '" << o.long_name << "[" << esc_single_posix(o.description) << "]'";
                    if (!o.short_name.empty()) {
                        out << " '" << o.short_name << "[" << esc_single_posix(o.description) << "]'";
                    }
                }
                out << " '*:file:_files'\n";
            }
            out << "      ;;\n";
        }
        out << "  esac\n"
            << "}\n"
            << "compdef _btk btk\n";
        return out.str();
    }

    if (shell == "bash") {
        out << "_btk_complete() {\n"
            << "  local cur cmd sub\n"
            << "  cur=\"${COMP_WORDS[COMP_CWORD]}\"\n"
            << "  if [[ ${COMP_CWORD} -eq 1 ]]; then\n"
            << "    COMPREPLY=( $(compgen -W \"";
        for (const auto& c : commands) out << c.name << " ";
        out << "help\" -- \"$cur\") )\n"
            << "    return 0\n"
            << "  fi\n"
            << "  cmd=\"${COMP_WORDS[1]}\"\n"
            << "  sub=\"${COMP_WORDS[2]:-}\"\n"
            << "  case \"$cmd\" in\n";
        for (const auto& c : commands) {
            out << "    " << c.name << ")\n";
            if (!c.subcommands.empty()) {
                out << "      if [[ ${COMP_CWORD} -eq 2 ]]; then\n"
                    << "        COMPREPLY=( $(compgen -W \"";
                for (const auto& sc : c.subcommands) out << sc.name << " ";
                if (c.handler) {
                    for (const auto& o : c.options) out << o.long_name << " ";
                }
                out << "\" -- \"$cur\") )\n"
                    << "        return 0\n"
                    << "      fi\n"
                    << "      case \"$sub\" in\n";
                for (const auto& sc : c.subcommands) {
                    out << "        " << sc.name << ") COMPREPLY=( $(compgen -W \"";
                    for (const auto& o : sc.options) out << o.long_name << " ";
                    out << "\" -- \"$cur\") ) ;;\n";
                }
                if (c.handler) {
                    out << "        *) COMPREPLY=( $(compgen -W \"";
                    for (const auto& o : c.options) out << o.long_name << " ";
                    out << "\" -- \"$cur\") ) ;;\n";
                }
                out << "      esac\n";
            } else {
                out << "      COMPREPLY=( $(compgen -W \"";
                for (const auto& o : c.options) out << o.long_name << " ";
                out << "\" -- \"$cur\") )\n";
            }
            out << "      ;;\n";
        }
        out << "  esac\n"
            << "}\n"
            << "complete -o default -F _btk_complete btk\n";
        return out.str();
    }

    if (shell == "fish") {
        for (const auto& c : commands) {
            out << "complete -c btk -n '__fish_use_subcommand' -a '" << c.name
                << "' -d '" << esc_single_fish(c.summary) << "'\n";
            std::string sub_list;
            for (const auto& sc : c.subcommands) {
                if (!sub_list.empty()) sub_list += " ";
                sub_list += sc.name;
            }
            for (const auto& sc : c.subcommands) {
                out << "complete -c btk -n '__fish_seen_subcommand_from " << c.name
                    << "; and not __fish_seen_subcommand_from " << sub_list
                    << "' -a '" << sc.name << "' -d '" << esc_single_fish(sc.summary) << "'\n";
            }
            auto emit_fish_opt = [&](const std::string& cond, const OptionSpec& o) {
                if (!o.long_name.starts_with("--")) return;
                out << "complete -c btk -n '" << cond
                    << "' -l '" << o.long_name.substr(2) << "'";
                if (o.short_name.size() == 2 && o.short_name[0] == '-') {
                    out << " -s '" << o.short_name[1] << "'";
                }
                if (o.takes_value()) out << " -r";
                out << " -d '" << esc_single_fish(o.description) << "'\n";
            };
            const std::string top_cond = c.subcommands.empty()
                ? ("__fish_seen_subcommand_from " + c.name)
                : ("__fish_seen_subcommand_from " + c.name + "; and not __fish_seen_subcommand_from " + sub_list);
            for (const auto& o : c.options) {
                emit_fish_opt(top_cond, o);
            }
            for (const auto& sc : c.subcommands) {
                const std::string sub_cond =
                    "__fish_seen_subcommand_from " + c.name + "; and __fish_seen_subcommand_from " + sc.name;
                for (const auto& o : sc.options) {
                    emit_fish_opt(sub_cond, o);
                }
            }
        }
        return out.str();
    }

    if (shell == "powershell" || shell == "pwsh") {
        auto emit_ps_opts = [&](const std::vector<OptionSpec>& opts) {
            out << "@(";
            bool first_opt = true;
            for (const auto& o : opts) {
                if (!o.long_name.empty()) {
                    if (!first_opt) out << ", ";
                    first_opt = false;
                    out << "@{ Name = '" << esc_single_ps(o.long_name) << "'; Tip = '" << esc_single_ps(o.description) << "' }";
                }
                if (!o.short_name.empty()) {
                    if (!first_opt) out << ", ";
                    first_opt = false;
                    out << "@{ Name = '" << esc_single_ps(o.short_name) << "'; Tip = '" << esc_single_ps(o.description) << "' }";
                }
            }
            if (!first_opt) out << ", ";
            out << "@{ Name = '--help'; Tip = 'Show help message' }, @{ Name = '-h'; Tip = 'Show help message' })";
        };

        out << "Register-ArgumentCompleter -Native -CommandName btk -ScriptBlock {\n"
            << "  param($wordToComplete, $commandAst, $cursorPosition)\n"
            << "  $tokens = @($commandAst.CommandElements | ForEach-Object { $_.Extent.Text })\n"
            << "  $top = @(\n";
        for (const auto& c : commands) {
            out << "    @{ Name = '" << c.name << "'; Tip = '" << esc_single_ps(c.summary) << "' }\n";
        }
        out << "  )\n"
            << "  $subMap = @{\n";
        for (const auto& c : commands) {
            if (c.subcommands.empty()) continue;
            out << "    '" << c.name << "' = @(";
            for (std::size_t i = 0; i < c.subcommands.size(); ++i) {
                if (i > 0) out << ", ";
                out << "'" << c.subcommands[i].name << "'";
            }
            out << ")\n";
        }
        out << "  }\n"
            << "  $optMap = @{\n";
        for (const auto& c : commands) {
            out << "    '" << c.name << "' = ";
            emit_ps_opts(c.options);
            out << "\n";
        }
        out << "  }\n"
            << "  $subOptMap = @{\n";
        for (const auto& c : commands) {
            for (const auto& sc : c.subcommands) {
                out << "    '" << c.name << "/" << sc.name << "' = ";
                emit_ps_opts(sc.options);
                out << "\n";
            }
        }
        out << "  }\n"
            << "  if ($tokens.Count -le 2 -and ($tokens.Count -lt 2 -or $wordToComplete -ne '')) {\n"
            << "    $top | Where-Object { $_.Name -like \"$wordToComplete*\" } | ForEach-Object {\n"
            << "      [System.Management.Automation.CompletionResult]::new($_.Name, $_.Name, 'ParameterValue', $_.Tip)\n"
            << "    }\n"
            << "    return\n"
            << "  }\n"
            << "  $cmd = $tokens[1]\n"
            << "  $sub = if ($tokens.Count -ge 3) { $tokens[2] } else { '' }\n"
            << "  $subKey = \"$cmd/$sub\"\n"
            << "  if ($wordToComplete -like '-*') {\n"
            << "    $candidates = if ($subOptMap.ContainsKey($subKey)) { $subOptMap[$subKey] }\n"
            << "                  elseif ($optMap.ContainsKey($cmd)) { $optMap[$cmd] }\n"
            << "                  else { @() }\n"
            << "    $candidates | Where-Object { $_.Name -like \"$wordToComplete*\" } | ForEach-Object {\n"
            << "      [System.Management.Automation.CompletionResult]::new($_.Name, $_.Name, 'ParameterName', $_.Tip)\n"
            << "    }\n"
            << "    return\n"
            << "  }\n"
            << "  if ($subMap.ContainsKey($cmd) -and $tokens.Count -le 3) {\n"
            << "    $subMap[$cmd] | Where-Object { $_ -like \"$wordToComplete*\" } | ForEach-Object {\n"
            << "      [System.Management.Automation.CompletionResult]::new($_, $_, 'ParameterValue', $_)\n"
            << "    }\n"
            << "  }\n"
            << "}\n";
        return out.str();
    }

    throw CliError(
        "unsupported shell: '" + std::string(shell) + "'",
        "supported shells are: zsh, bash, fish, powershell",
        2);
}

void print_completion_guide() {
    const Style st(false);
    std::cout << st.bold("Shell completion setup") << "\n\n"
              << st.heading("zsh") << " (~/.zshrc)\n"
              << "  eval \"$(btk completion zsh)\"\n\n"
              << st.heading("bash") << " (~/.bashrc)\n"
              << "  eval \"$(btk completion bash)\"\n\n"
              << st.heading("fish") << " (~/.config/fish/completions/btk.fish)\n"
              << "  btk completion fish > ~/.config/fish/completions/btk.fish\n\n"
              << st.heading("powershell") << " ($PROFILE)\n"
              << "  btk completion powershell | Out-String | Invoke-Expression\n";
}

} // namespace btk::cli
