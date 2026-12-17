#include "cli_common.hpp"
#include "cli_ux.hpp"

#include "btk/core/config.hpp"

#include <stdexcept>
#include <string>
#include <vector>

int main(int argc, char** argv) {
    btk::cli::cli_executable = argv[0];
    try {
        btk::core::apply_config();
        const auto commands = btk::cli::build_command_tree();
        std::vector<std::string> tokens;
        tokens.reserve(static_cast<std::size_t>(argc > 1 ? argc - 1 : 0));
        for (int i = 1; i < argc; ++i) tokens.emplace_back(argv[i]);
        return btk::cli::dispatch_cli(commands, tokens);
    } catch (const btk::cli::CliError& ex) {
        btk::cli::print_error(ex.what(), ex.hint);
        return ex.exit_code;
    } catch (const std::invalid_argument& ex) {
        btk::cli::print_error(ex.what());
        return 2;
    } catch (const std::exception& ex) {
        btk::cli::print_error(ex.what());
        return 1;
    }
}
