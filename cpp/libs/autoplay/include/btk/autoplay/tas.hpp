#pragma once

#include "btk/runtime/control.hpp"

#include <stdexcept>

namespace btk::autoplay {

enum class TasMode { frames, sr, hr };

inline const runtime::Energy& require_energy(const runtime::State& state) {
    if (!state.energy)
        throw std::runtime_error("SR/HR requires nmo control with Energy and TT clock support");
    return *state.energy;
}

// Only compare states at equivalent goals. The same order is used for
// sector exits, full routes and accepting independently replayed refinements.
inline bool better_run(TasMode mode, const runtime::State& a, const runtime::State& b) {
    if (mode != TasMode::frames) {
        const auto& x = require_energy(a);
        const auto& y = require_energy(b);
        if (mode == TasMode::hr && x.score() != y.score()) return x.score() > y.score();
        if (x.elapsed_ms != y.elapsed_ms) return x.elapsed_ms < y.elapsed_ms;
    }
    return a.frame < b.frame;
}

} // namespace btk::autoplay
