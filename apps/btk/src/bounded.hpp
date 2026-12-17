#pragma once
#include "btk/autoplay/solve.hpp"

namespace btk::cli {
struct BoundedOptions {
    int nodes, frames, step;
    int used = 0;
    std::string failed{};
};

btk::autoplay::Solution solve_bounded(btk::autoplay::Solver &solver, const btk::autoplay::SolverConfig &cfg,
                                      const btk::autoplay::SolveOptions &opts, BoundedOptions &limits,
                                      const std::filesystem::path &project, yyjson_val *objectives = nullptr,
                                      bool finish = true);
} // namespace btk::cli
