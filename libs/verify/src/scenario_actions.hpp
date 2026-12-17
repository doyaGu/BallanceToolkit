#pragma once

#include "btk/verify/specialized.hpp"
#include "btk/verify/traces.hpp"

namespace btk::verify {

bool scenario_actions(const CompiledScenario& scenario, const std::vector<TraceRow>& trace,
                      const std::filesystem::path& folder, int first, int last,
                      bool blocked, bool recovery = false);

} // namespace btk::verify
