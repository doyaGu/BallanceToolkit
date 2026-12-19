#include "btk/verify/movie.hpp"
#include "btk/core/project.hpp"
#include <sstream>
#include <stdexcept>
namespace btk::verify {
RecordedSolution record_commands(const std::vector<std::string>& commands,
                                 const std::vector<runtime::State>& states,
                                 const std::vector<TraceRow>& steering) {
    if (commands.empty() || states.size() != commands.size() + 1 || states.front().frame < 1 ||
        states.back().frame > 2000000 || states.back().frame <= states.front().frame)
        throw std::invalid_argument("incomplete command trace");
    RecordedSolution result;
    // Control frame f is the pre-step counter. The same input produces pose f+1.
    // Native playback tick 1 is the neutral BallNav activation observation.
    result.masks.push_back(0);
    size_t row = 0;
    for (size_t i = 0; i < commands.size(); ++i) {
        auto first = states[i].frame, end = states[i + 1].frame;
        std::istringstream in(commands[i]);
        std::string op;
        int duration, mask;
        if (!(in >> op >> duration >> mask) || (op != "steer" && op != "step") || duration < 1 ||
            duration > runtime::kMostFrames || end <= first || end - first > duration || mask < 0 ||
            (op == "step" && mask > 15))
            throw std::invalid_argument("invalid autoplay input span: " + commands[i]);
        int prior = -1, count = 0;
        auto flush = [&] {
            if (count)
                result.steps.push_back("step " + std::to_string(count) + " " + std::to_string(prior));
        };
        for (int f = first; f < end; ++f) {
            if (row < steering.size() && steering[row].frame < f)
                throw std::invalid_argument("unordered steering log");
            int k = mask;
            if (op == "steer") {
                // The host releases all arrows when there is no steerable ball
                // during a transformation. Recheck every span independently.
                k = 0;
                if (row < steering.size() && steering[row].frame == f) {
                    auto& sample = steering[row++];
                    if (!sample.has_input || sample.keymask < 0 || sample.keymask > 15)
                        throw std::invalid_argument("bad steering mask");
                    k = sample.keymask;
                }
            }
            if (k != prior) {
                flush();
                prior = k;
                count = 0;
            }
            ++count;
            result.masks.push_back(char(k));
        }
        flush();
        result.boundaries.push_back(result.steps.size());
    }
    if (row != steering.size()) throw std::invalid_argument("unmatched steering frames");
    return result;
}
std::string replay_movie(const autoplay::SolverConfig& cfg, const autoplay::Solution& solution,
                         const std::string& ball, const std::optional<std::filesystem::path>& physics,
                         std::vector<runtime::State>& states) {
    auto commands = solution.commands();
    commands.erase(commands.begin(), commands.begin() + solution.opening.size());
    auto log = std::filesystem::absolute(cfg.work / "autoplay-steering.csv");
    auto guide = runtime::replay_control_commands(cfg.nmo, cfg.game, solution.level_nmo, commands, 1, ball,
                                                  true, physics, &states, log);
    if (guide.exit_code || !solution.matches_replay(guide.final_state))
        throw std::runtime_error("autoplay replay diverged");
    auto input = record_commands(commands, states, read_trace_csv(log));
    std::vector<runtime::State> actual;
    auto check = runtime::replay_control_commands(cfg.nmo, cfg.game, solution.level_nmo, input.steps, 1,
                                                  ball, true, std::nullopt, &actual);
    if (check.exit_code || actual.size() != input.steps.size() + 1)
        throw std::runtime_error("arrow replay incomplete");
    for (size_t i = 0; i < commands.size(); ++i) {
        auto& a = actual.at(input.boundaries[i]);
        auto& b = states[i + 1];
        if (a.frame != b.frame || a.ball != b.ball || a.at != b.at || a.velocity != b.velocity ||
            a.checkpoints != b.checkpoints || a.finished != b.finished || a.deaths ||
            a.non_ball_bodies_key() != b.non_ball_bodies_key())
            throw std::runtime_error("arrow replay diverged after command " + std::to_string(i + 1) +
                                     " at frame " + std::to_string(b.frame));
    }
    if (!solution.matches_replay(check.final_state))
        throw std::runtime_error("arrow replay final state mismatch");
    ClientPlayback tape;
    tape.first = 1;
    tape.last = int(input.masks.size());
    tape.map_digest = core::sha256_file(solution.level_nmo);
    return input_movie(tape, input.masks);
}
} // namespace btk::verify
