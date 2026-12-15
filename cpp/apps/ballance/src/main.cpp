#include "cli_common.hpp"

#include "btk/core/config.hpp"
#include "btk/core/embedded_assets.hpp"
#include "btk/core/version.hpp"

#include <algorithm>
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
    try {
        btk::core::apply_config();

        std::vector<btk::cli::CommandSpec> commands;
        btk::cli::register_build_plan_commands(commands);
        btk::cli::register_play_verify_commands(commands);
        btk::cli::register_specialized_commands(commands);
        btk::cli::register_studio_extra_commands(commands);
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
                for (int i = 2; i < argc; ++i) {
                    std::string arg(argv[i]);
                    if (arg == "-h" || arg == "--help") {
                        want_help = true;
                    }
                    sub_args.push_back(std::move(arg));
                }
                if (want_help) {
                    print_command_help(c);
                    return 0;
                }
                return c.handler(sub_args);
            }
        }

        std::cerr << "ballance: unknown command '" << first
                  << "' (run 'ballance --help' for available commands)\n";
        return 2;
    } catch (const std::exception& ex) {
        std::cerr << "error: " << ex.what() << "\n";
        return 1;
    }
}
