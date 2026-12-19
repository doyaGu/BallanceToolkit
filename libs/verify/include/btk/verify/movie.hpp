#pragma once
#include "btk/verify/playback.hpp"
#include "btk/autoplay/solve.hpp"
namespace btk::verify {
struct RecordedSolution {
    std::string masks;
    std::vector<std::string> steps;
    std::vector<size_t> boundaries;
};
RecordedSolution record_commands(const std::vector<std::string>& commands,
                                 const std::vector<runtime::State>& states,
                                 const std::vector<TraceRow>& steering);
std::string replay_movie(const autoplay::SolverConfig& cfg, const autoplay::Solution& solution,
                         const std::string& ball, const std::optional<std::filesystem::path>& physics,
                         std::vector<runtime::State>& states);
} // namespace btk::verify
