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
    std::vector<int> first_match, wrong_ball, samples;
    std::vector<int> ordered_after_gap;
    bool complete() const;
};
Visits scan_visits(const Objectives& goals, const std::filesystem::path& motion,
                   int first, int last, const std::vector<int>& checkpoint_ticks);
std::vector<int> native_checkpoints(const std::filesystem::path& log, int expected);
// Evaluate a completed run. The caller establishes replay provenance and finish.
struct RouteAudit {
    Objectives required, forbidden;
    bool empty() const { return required.empty() && forbidden.empty(); }
};
std::string audit_visits(const RouteAudit& plan, const std::filesystem::path& motion,
                         int first, int last, const std::vector<int>& checkpoint_ticks,
                         yyjson_mut_doc* doc, yyjson_mut_val* report);
} // namespace btk::verify
