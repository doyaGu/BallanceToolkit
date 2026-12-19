#pragma once
#include "btk/verify/constraints.hpp"
#include "btk/autoplay/solve.hpp"
#include "cli_common.hpp"
namespace btk::cli {
std::string hunt_skips(const ParsedArgs& args, const autoplay::SolverConfig& cfg, const std::filesystem::path& level,
                       const std::string& required, const std::optional<std::string>& forbidden,
                       const std::filesystem::path& folder, yyjson_mut_doc* doc, yyjson_mut_val* root);
bool native_solve(const ParsedArgs& args, const autoplay::SolverConfig& cfg, const autoplay::Solution& sol,
                  const verify::Objectives& goals, int opening, int checkpoints, yyjson_mut_doc* doc,
                  yyjson_mut_val* root, const verify::RouteAudit& audit, bool& review);
} // namespace btk::cli
