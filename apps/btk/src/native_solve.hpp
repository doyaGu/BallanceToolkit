#pragma once
#include "btk/verify/constraints.hpp"
#include "btk/autoplay/solve.hpp"
#include "cli_common.hpp"
namespace btk::cli {
bool native_solve(const ParsedArgs& args, const autoplay::SolverConfig& cfg, const autoplay::Solution& sol,
                  const verify::Objectives& goals, int opening, int checkpoints, yyjson_mut_doc* doc,
                  yyjson_mut_val* root);
}
