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
} // namespace btk::verify
