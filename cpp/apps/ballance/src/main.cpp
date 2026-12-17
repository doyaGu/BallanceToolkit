#include "btk/core/process.hpp"
#include <cstdlib>
#include <cctype>
#include "cli_common.hpp"

#include "btk/core/config.hpp"
#include "btk/core/embedded_assets.hpp"
#include "btk/core/version.hpp"

#include <algorithm>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <string>
#include <string_view>
#include <vector>

namespace {

void print_help(const std::vector<btk::cli::CommandSpec>& commands) {
    std::cout << "ballance " << btk::core::kToolkitVersion
              << " — Ballance level toolchain\n\n"
              << "Usage:\n"
              << "  ballance <command> [options]\n"
              << "  ballance help <command>\n"
              << "  ballance --version\n\n"
              << "Commands:\n";
    std::size_t max_w = 0;
    for (const auto& c : commands) max_w = std::max(max_w, c.name.size());
    for (const auto& c : commands) {
        std::cout << "  " << std::left << std::setw(static_cast<int>(max_w + 3)) << c.name
                  << c.summary << "\n";
    }
}

void print_command_help(const btk::cli::CommandSpec& c) {
    std::cout << c.name << " — " << c.summary << "\n\n"
              << "Usage:\n  " << c.usage << "\n";
}

} // namespace

int main(int argc, char** argv) {
    btk::cli::cli_executable = argv[0];
    try {
        btk::core::apply_config();

        std::vector<btk::cli::CommandSpec> commands;
        btk::cli::register_build_plan_commands(commands);
        btk::cli::register_play_verify_commands(commands);
        btk::cli::register_specialized_commands(commands);
        btk::cli::register_studio_extra_commands(commands);
        commands.push_back({"editor","Edit and play a route locally",
            "ballance editor ROUTE WORKSPACE [--game DIR] [--elements DIR] [--nmo PATH] [--port N] [--open]",
            {"--game","--nmo","--elements","--port","--open"},btk::cli::cmd_editor});
        btk::cli::register_tools_dev_commands(commands, commands);

        if (argc < 2) {
            print_help(commands);
            return 0;
        }

        const std::string_view first = argv[1];
        if (first == "--version" || first == "-V") {
            std::cout << "ballance " << btk::core::kToolkitVersion << "\n";
            return 0;
        }
        if (first == "--list-assets") {
            for (const auto& asset : btk::core::embedded_assets()) {
                std::cout << asset.logical_path << "\t" << asset.size << "\n";
            }
            return 0;
        }
        if (first == "--help" || first == "-h") {
            print_help(commands);
            return 0;
        }
        if (first == "help") {
            if (argc < 3) {
                print_help(commands);
                return 0;
            }
            const std::string_view target = argv[2];
            for (const auto& c : commands) {
                if (c.name == target) {
                    print_command_help(c);
                    return 0;
                }
            }
            std::cerr << "ballance: unknown command '" << target << "'\n";
            return 2;
        }

        for (const auto& c : commands) {
            if (c.name == first) {
                std::vector<std::string> sub_args;
                sub_args.reserve(static_cast<std::size_t>(argc - 2));
                bool want_help = false;
                bool after_dd = false;
                for (int i = 2; i < argc; ++i) {
                    std::string arg(argv[i]);
                    if (arg == "--") after_dd = true;
                    else if (!after_dd && (arg == "-h" || arg == "--help")) {
                        const bool prev_is_val_opt = !sub_args.empty() &&
                            sub_args.back().starts_with("--") && sub_args.back().find('=') == std::string::npos &&
                            sub_args.back() != "--json" && sub_args.back() != "--force" && sub_args.back() != "--quiet";
                        if (!prev_is_val_opt) want_help = true;
                    }
                    sub_args.push_back(std::move(arg));
                }
                if (want_help) {
                    print_command_help(c);
                    return 0;
                }
                for (std::size_t ai = 0; ai < sub_args.size(); ++ai) {
                    const auto& arg = sub_args[ai];
                    if (arg == "--") break;
                    if (!arg.starts_with("--") && !(arg.size() == 2 && arg[0] == '-' && std::isalpha(static_cast<unsigned char>(arg[1])))) continue;
                    if (ai > 0 && sub_args[ai - 1].find('=') == std::string::npos) {
                        const auto& prev = sub_args[ai - 1];
                        if (prev == "--delete" || prev == "--rename" || prev == "--move" || prev == "--name" || prev == "--box") {
                            continue;
                        }
                    }
                    const auto key = arg.substr(0, arg.find('='));
                    if (std::find(c.options.begin(), c.options.end(), key) == c.options.end()) {
                        std::cerr << "ballance " << first << ": unknown option " << key << "\n";
                        return 2;
                    }
                }
                // Author modules register Python objects for the lifetime of a single command.
                if (first == "build" || first == "connect") {
                    for (const auto& arg : sub_args) {
                        if (arg == "--") break;
                        if (arg != "--extension" && !arg.starts_with("--extension=")) continue;
                        const char* python = std::getenv("BTK_EXTENSION_PYTHON");
                        std::vector<std::string> argv_py;
                        if (python && *python) {
                            argv_py.emplace_back(python);
                        } else {
                            // An optional private venv keeps the old package off the default Python path.
                            auto legacy = btk::core::user_config_path().parent_path() / "legacy";
#ifdef _WIN32
                            legacy /= "Scripts/python.exe";
#else
                            legacy /= "bin/python3";
#endif
                            if (std::filesystem::is_regular_file(legacy))
                                argv_py = {legacy.string(), "-I"};
                            else
                                argv_py.emplace_back("python3");
                        }
                        argv_py.insert(argv_py.end(), {"-m", "ballance", std::string(first)});
                        for (const auto& value : sub_args) {
                            // The original connect parser always emits JSON and accepts only --out.
                            if (first == "connect" && value == "--json") continue;
                            argv_py.push_back(first == "connect" && value == "-o" ? "--out" : value);
                        }
                        auto result = btk::core::run_process(argv_py);
                        std::cout << result.stdout_text;
                        std::cerr << result.stderr_text;
                        if (result.exit_code == 127 || result.stderr_text.find("No module named ballance") != std::string::npos)
                            std::cerr << "--extension requires BTK_EXTENSION_PYTHON with the legacy ballance package installed\n";
                        return result.exit_code;
                    }
                }
                return c.handler(sub_args);
            }
        }

        std::cerr << "ballance: unknown command '" << first
                  << "' (run 'ballance --help' for available commands)\n";
        return 2;
    } catch (const std::invalid_argument& ex) {
        std::cerr << "error: " << ex.what() << "\n";
        return 2;
    } catch (const std::exception& ex) {
        std::cerr << "error: " << ex.what() << "\n";
        return 1;
    }
}
