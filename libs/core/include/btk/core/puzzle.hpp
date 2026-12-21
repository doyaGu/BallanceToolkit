#pragma once
#include "btk/core/machine.hpp"
#include <map>
#include <set>

namespace btk::core {
struct PuzzlePad {
    std::string id, port;
    MachineSensor sensor;
    std::vector<MachineSensor> holds;
    std::optional<double> marker_offset;
};
struct PuzzleStep {
    size_t pad;
    std::string to;
};
struct PuzzleProof {
    std::vector<std::string> solution, mandatory, unreachable, trapped, counterexample;
    bool valid() const { return !solution.empty() && unreachable.empty() && trapped.empty(); }
};
struct Puzzle {
    std::string id;
    std::vector<PuzzlePad> pads;
    std::map<std::string, std::vector<PuzzleStep>> states;
    std::string event(const std::string& from, const PuzzleStep& step) const;
    std::set<std::string> required_bodies() const;
    PuzzleProof analyze() const;
    static Puzzle parse(yyjson_val* spec);
};
} // namespace btk::core
