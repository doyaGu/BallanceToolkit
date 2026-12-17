#include "cli_ux.hpp"

#include "btk/core/version.hpp"

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <unordered_map>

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
    bool after_dd = false;
    for (std::size_t i = 0; i < sub_args.size(); ++i) {
        const auto& tok = sub_args[i];
        if (after_dd) continue;
        if (tok == "--") {
            after_dd = true;
            continue;
        }
        if (tok == "-h" || tok == "--help") {
            print_command_help(cmd, full_name);
            return 0;
        }
        const bool is_long = tok.starts_with("--") && tok.size() > 2;
        const bool is_short = (tok.size() == 2 && tok[0] == '-' && std::isalpha(static_cast<unsigned char>(tok[1])));
        if (!is_long && !is_short) continue;

        const auto eq = tok.find('=');
        const std::string key = (eq == std::string::npos) ? tok : tok.substr(0, eq);
        const OptionSpec* spec = find_option(cmd, key);
        if (!spec) {
            const auto suggestion = suggest_closest(key, option_names(cmd));
            std::string hint;
            if (suggestion) {
                hint = "did you mean '" + *suggestion + "'? Run '" + full_name + " --help' for options.";
            } else {
                hint = "run '" + full_name + " --help' to see valid options.";
            }
            print_error("unknown option '" + key + "' for '" + full_name + "'", hint);
            return 2;
        }
        if (spec->takes_value() && eq == std::string::npos) {
            if (i + 1 >= sub_args.size()) {
                print_error(
                    "option '" + key + "' requires a value (<" + spec->value_hint + ">)",
                    "run '" + full_name + " --help' for usage.");
                return 2;
            }
            ++i; // Skip the option's value token cleanly (even if it begins with '-').
        }
    }

    if (!cmd.handler) {
        print_command_help(cmd, full_name);
        return 0;
    }
    return cmd.handler(sub_args);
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
    std::cout << st.bold("ballance") << " " << st.dim(btk::core::kToolkitVersion)
              << " — Ballance level toolchain\n\n"
              << st.heading("Usage") << "\n"
              << "  ballance <command> [subcommand] [options]\n"
              << "  ballance help <command> [subcommand]\n"
              << "  ballance --version\n\n";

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
    std::cout << st.dim("Run 'ballance <command> --help' for subcommands, options, and examples.") << "\n";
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

    std::vector<OptionSpec> visible;
    for (const auto& o : cmd.options) {
        if (!o.hidden) visible.push_back(o);
    }
    visible.push_back(OptionSpec{"--help", "-h", "", "Show this help message", "", false});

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

std::optional<std::string> find_retired_hint(std::string_view cmd_name) {
    static const std::unordered_map<std::string_view, std::string_view> kHints = {
        {"init",                 "'init' was merged into 'new' — run 'ballance new <dir>'"},
        {"summary",              "'summary' was merged into 'info' — run 'ballance info <level> --geometry'"},
        {"analyze",              "'analyze' was merged into 'info' — run 'ballance info <level> --full'"},
        {"connect",              "'connect' moved to 'plan return' — run 'ballance plan return <route.json> ...'"},
        {"preview",              "'preview' moved to 'view preview' — run 'ballance view preview <level> -o <dir>'"},
        {"export-scene",         "'export-scene' moved to 'view glb' — run 'ballance view glb <level> -o <out.glb>'"},
        {"trace",                "'trace' moved to 'view trace' — run 'ballance view trace <steer.csv>'"},
        {"audit",                "'audit' moved to 'check audit' — run 'ballance check audit <source>'"},
        {"progression",          "'progression' moved to 'check progression' — run 'ballance check progression <file>'"},
        {"camera",               "'camera' moved to 'check camera' — run 'ballance check camera <level>'"},
        {"check-evidence",       "'check-evidence' moved to 'check evidence' — run 'ballance check evidence [dir]'"},
        {"shadow-check",         "'shadow-check' moved to 'verify shadow' — run 'ballance verify shadow <level>'"},
        {"fuzz",                 "'fuzz' moved to 'verify fuzz' — run 'ballance verify fuzz <level>'"},
        {"verify-scenarios",     "'verify-scenarios' moved to 'verify scenarios' — run 'ballance verify scenarios ...'"},
        {"verify-shortcuts",     "'verify-shortcuts' moved to 'verify shortcuts' — run 'ballance verify shortcuts ...'"},
        {"verify-tolerance",     "'verify-tolerance' moved to 'verify tolerance' — run 'ballance verify tolerance ...'"},
        {"verify-native-motion", "'verify-native-motion' moved to 'verify motion' — run 'ballance verify motion ...'"},
        {"verify-pool-search",   "'verify-pool-search' moved to 'verify pool' — run 'ballance verify pool ...'"},
        {"client",               "'client' moved to 'verify client' — run 'ballance verify client <level>'"},
        {"elements",             "'elements' moved to 'extract elements' — run 'ballance extract elements ...'"},
        {"materials",            "'materials' moved to 'extract materials' — run 'ballance extract materials <level>'"},
        {"resources",            "'resources' moved to 'extract resources' — run 'ballance extract resources ...'"},
        {"motion-catalog",       "'motion-catalog' moved to 'extract motions' — run 'ballance extract motions ...'"},
        {"schema",               "'schema' moved to 'meta schema' — run 'ballance meta schema'"},
        {"catalog",              "'catalog' moved to 'meta catalog' — run 'ballance meta catalog'"},
        {"assets",               "'assets' moved to 'meta assets' — run 'ballance meta assets'"},
        {"--list-assets",        "'--list-assets' moved to 'meta assets' — run 'ballance meta assets'"},
        {"solve",                "'solve' moved to 'tas solve' — run 'ballance tas solve <level>'"},
        {"seek",                 "'seek' moved to 'tas seek' — run 'ballance tas seek <level>'"},
        {"refine",               "'refine' moved to 'tas refine' — run 'ballance tas refine <level> --route <file>'"},
        {"records",              "'records' moved to 'tas records' — run 'ballance tas records'"},
        {"history",              "'history' was retired (external zip/unzip snapshot tool removed)"},
        {"learn",                "'learn' was retired — use 'ballance tas solve' or 'ballance tas seek'"},
        {"explore",              "'explore' was retired — use 'ballance tas solve' or 'ballance tas seek'"},
        {"autopilot",            "'autopilot' was retired — use 'ballance try' or 'ballance tas solve'"},
    };
    if (auto it = kHints.find(cmd_name); it != kHints.end()) {
        return std::string(it->second);
    }
    return std::nullopt;
}

int dispatch_cli(const std::vector<CommandSpec>& commands, const std::vector<std::string>& tokens) {
    if (tokens.empty()) {
        print_root_help(commands);
        return 0;
    }

    const std::string_view first = tokens[0];
    if (first == "--version" || first == "-V") {
        std::cout << "ballance " << btk::core::kToolkitVersion << "\n";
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
            if (auto rh = find_retired_hint(tokens[1])) {
                print_error("unknown command '" + tokens[1] + "'", *rh);
                return 2;
            }
            std::vector<std::string> names;
            for (const auto& c : commands) names.push_back(c.name);
            auto sug = suggest_closest(tokens[1], names);
            print_error("unknown command '" + tokens[1] + "'",
                        sug ? ("did you mean '" + *sug + "'?") : "run 'ballance --help' for all commands.");
            return 2;
        }
        if (tokens.size() >= 3 && !cmd->subcommands.empty()) {
            const CommandSpec* sub = find_command(cmd->subcommands, tokens[2]);
            if (!sub) {
                std::vector<std::string> snames;
                for (const auto& s : cmd->subcommands) snames.push_back(s.name);
                auto sug = suggest_closest(tokens[2], snames);
                print_error("unknown subcommand '" + tokens[2] + "' for 'ballance " + cmd->name + "'",
                            sug ? ("did you mean '" + *sug + "'?") : ("run 'ballance " + cmd->name + " --help'"));
                return 2;
            }
            print_command_help(*sub, "ballance " + cmd->name + " " + sub->name);
            return 0;
        }
        print_command_help(*cmd, "ballance " + cmd->name);
        return 0;
    }

    const CommandSpec* cmd = find_command(commands, first);
    if (!cmd) {
        if (auto rh = find_retired_hint(first)) {
            print_error("unknown command '" + std::string(first) + "'", *rh);
            return 2;
        }
        std::vector<std::string> names;
        for (const auto& c : commands) names.push_back(c.name);
        auto sug = suggest_closest(first, names);
        std::string hint = sug
            ? ("did you mean '" + *sug + "'? Run 'ballance --help' for all commands.")
            : "run 'ballance --help' for available commands.";
        print_error("unknown command '" + std::string(first) + "'", hint);
        return 2;
    }

    std::vector<std::string> rest(tokens.begin() + 1, tokens.end());

    // Handle nested subcommands cleanly.
    if (!cmd->subcommands.empty()) {
        if (rest.empty()) {
            if (!cmd->handler) {
                print_command_help(*cmd, "ballance " + cmd->name);
                return 0;
            }
        } else {
            const std::string& maybe_sub = rest[0];
            if (maybe_sub == "-h" || maybe_sub == "--help") {
                print_command_help(*cmd, "ballance " + cmd->name);
                return 0;
            }
            if (const CommandSpec* sub = find_command(cmd->subcommands, maybe_sub)) {
                std::vector<std::string> sub_rest(rest.begin() + 1, rest.end());
                return validate_and_run(*sub, "ballance " + cmd->name + " " + sub->name, sub_rest);
            }
            std::vector<std::string> snames;
            for (const auto& s : cmd->subcommands) snames.push_back(s.name);
            const auto sug = suggest_closest(maybe_sub, snames);
            if (!cmd->handler) {
                std::string hint = sug
                    ? ("did you mean '" + *sug + "'? Run 'ballance " + cmd->name + " --help'.")
                    : ("run 'ballance " + cmd->name + " --help' to list subcommands.");
                print_error("unknown subcommand '" + maybe_sub + "' for 'ballance " + cmd->name + "'", hint);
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
                    "unknown subcommand '" + maybe_sub + "' for 'ballance " + cmd->name + "'",
                    "did you mean '" + *sug + "'? Run 'ballance " + cmd->name + " --help' for usage.");
                return 2;
            }
        }
    }

    return validate_and_run(*cmd, "ballance " + cmd->name, rest);
}

std::string generate_completion_script(
    std::string_view shell,
    const std::vector<CommandSpec>& commands) {
    std::ostringstream out;
    if (shell == "zsh") {
        out << "#compdef ballance\n"
            << "_ballance() {\n"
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
                        if (o.hidden) continue;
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
                        if (o.hidden) continue;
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
                    if (o.hidden) continue;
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
            << "compdef _ballance ballance\n";
        return out.str();
    }

    if (shell == "bash") {
        out << "_ballance_complete() {\n"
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
                    for (const auto& o : c.options) {
                        if (!o.hidden) out << o.long_name << " ";
                    }
                }
                out << "\" -- \"$cur\") )\n"
                    << "        return 0\n"
                    << "      fi\n"
                    << "      case \"$sub\" in\n";
                for (const auto& sc : c.subcommands) {
                    out << "        " << sc.name << ") COMPREPLY=( $(compgen -W \"";
                    for (const auto& o : sc.options) {
                        if (!o.hidden) out << o.long_name << " ";
                    }
                    out << "\" -- \"$cur\") ) ;;\n";
                }
                if (c.handler) {
                    out << "        *) COMPREPLY=( $(compgen -W \"";
                    for (const auto& o : c.options) {
                        if (!o.hidden) out << o.long_name << " ";
                    }
                    out << "\" -- \"$cur\") ) ;;\n";
                }
                out << "      esac\n";
            } else {
                out << "      COMPREPLY=( $(compgen -W \"";
                for (const auto& o : c.options) {
                    if (!o.hidden) out << o.long_name << " ";
                }
                out << "\" -- \"$cur\") )\n";
            }
            out << "      ;;\n";
        }
        out << "  esac\n"
            << "}\n"
            << "complete -o default -F _ballance_complete ballance\n";
        return out.str();
    }

    if (shell == "fish") {
        for (const auto& c : commands) {
            out << "complete -c ballance -n '__fish_use_subcommand' -a '" << c.name
                << "' -d '" << esc_single_fish(c.summary) << "'\n";
            for (const auto& sc : c.subcommands) {
                out << "complete -c ballance -n '__fish_seen_subcommand_from " << c.name
                    << "' -a '" << sc.name << "' -d '" << esc_single_fish(sc.summary) << "'\n";
            }
            for (const auto& o : c.options) {
                if (o.hidden || !o.long_name.starts_with("--")) continue;
                out << "complete -c ballance -n '__fish_seen_subcommand_from " << c.name
                    << "' -l '" << o.long_name.substr(2) << "'";
                if (o.short_name.size() == 2 && o.short_name[0] == '-') {
                    out << " -s '" << o.short_name[1] << "'";
                }
                out << " -d '" << esc_single_fish(o.description) << "'\n";
            }
        }
        return out.str();
    }

    if (shell == "powershell" || shell == "pwsh") {
        out << "Register-ArgumentCompleter -Native -CommandName ballance -ScriptBlock {\n"
            << "  param($wordToComplete, $commandAst, $cursorPosition)\n"
            << "  $tokens = $commandAst.CommandElements | ForEach-Object { $_.Extent.Text }\n"
            << "  $top = @(\n";
        for (const auto& c : commands) {
            out << "    @{ Name = '" << c.name << "'; Tip = '" << esc_single_ps(c.summary) << "' }\n";
        }
        out << "  )\n"
            << "  if ($tokens.Count -le 2 -and ($tokens.Count -lt 2 -or $wordToComplete -ne '')) {\n"
            << "    $top | Where-Object { $_.Name -like \"$wordToComplete*\" } | ForEach-Object {\n"
            << "      [System.Management.Automation.CompletionResult]::new($_.Name, $_.Name, 'ParameterValue', $_.Tip)\n"
            << "    }\n"
            << "    return\n"
            << "  }\n"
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
            << "  $cmd = $tokens[1]\n"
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
              << "  eval \"$(ballance completion zsh)\"\n\n"
              << st.heading("bash") << " (~/.bashrc)\n"
              << "  eval \"$(ballance completion bash)\"\n\n"
              << st.heading("fish") << " (~/.config/fish/completions/ballance.fish)\n"
              << "  ballance completion fish > ~/.config/fish/completions/ballance.fish\n\n"
              << st.heading("powershell") << " ($PROFILE)\n"
              << "  ballance completion powershell | Out-String | Invoke-Expression\n";
}

} // namespace btk::cli
