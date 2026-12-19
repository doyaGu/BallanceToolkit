#pragma once
#include "btk/verify/physics.hpp"
#include "btk/extract/scene.hpp"
#include <set>
namespace btk::verify {
struct TrialScope {
    std::string only;
    // Absent means a full run. Unknown dependencies always run.
    std::optional<std::set<std::string>> changed;
};
bool trial_selected(yyjson_val* suite, std::string_view id, const TrialScope& scope);
// Expand logic witnesses to local IVP cases. No harness is needed to inspect the plan.
core::JsonDoc plan_room_solutions(yyjson_val* checks, yyjson_val* suite);
bool sweep_intersects(const extract::SceneObject& moving, core::Vec3d delta,
                      const extract::SceneObject& obstacle);
PhysicsReport run_room_trials(const std::filesystem::path& project, const std::filesystem::path& suite,
                              const std::filesystem::path& out, const core::Nmo& nmo,
                              const std::filesystem::path& game, const TrialScope& scope = {});
} // namespace btk::verify
