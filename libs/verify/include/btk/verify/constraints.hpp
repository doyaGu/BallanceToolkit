#pragma once
#include "btk/autoplay/objectives.hpp"
#include "btk/core/json_util.hpp"
#include <filesystem>
namespace btk::verify {
using Objectives = std::vector<autoplay::SemanticSubgoal>;
// Coordinates of explicit waypoints and bodies are centres. Ports are floor positions.
Objectives read_constraints(const std::filesystem::path& file, const std::string& map_digest,
                            const std::vector<extract::SceneObject>& scene);
bool check_legs(const Objectives& goals, const std::vector<size_t>& ends,
                const std::vector<runtime::State>& states, std::vector<int>& frames);
struct Visits {
    std::vector<int> frames;
    std::vector<bool> observed;
    bool complete() const;
};
Visits scan_visits(const Objectives& goals, const std::filesystem::path& motion,
                   int first, int last, const std::vector<int>& checkpoint_ticks);
std::vector<int> native_checkpoints(const std::filesystem::path& log, int expected);
} // namespace btk::verify
