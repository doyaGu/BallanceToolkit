#pragma once
#include "btk/core/json_util.hpp"
#include "btk/core/types.hpp"
#include <array>
#include <vector>

namespace btk::core {
// States are also the entry points of the native BB graph. Conditions are
// evaluated in order. A pending move waits for an unoccupied deck.
enum class BridgeState { home, keyed, loaded, armed, away, returning, count };
enum class BridgeTest { reset, key, load, recall, clear };
struct BridgeRule {
    BridgeTest test;
    BridgeState next;
    const char* event;
};
inline const std::array<std::vector<BridgeRule>, static_cast<size_t>(BridgeState::count)>& bridge_rules() {
    using S = BridgeState;
    using T = BridgeTest;
    static const BridgeRule reset{T::reset, S::home, "Reset"};
    static const std::array<std::vector<BridgeRule>, 6> rules{
        {{reset, {T::key, S::keyed, "Key"}, {T::load, S::loaded, "Weight"}},
         {reset, {T::load, S::armed, "Weight"}},
         {reset, {T::key, S::armed, "Key"}},
         {reset, {T::clear, S::away, "Borrow"}},
         {{T::recall, S::returning, "Recall"}, {T::reset, S::returning, "Reset"}},
         {{T::clear, S::home, "Return"}}}};
    return rules;
}
struct BridgeProgram {
    std::string id, deck, gate, weight, key, socket, reset, recall;
    Vec3d home, away, closed, open, spawn;
    double duration_ms, reach, seat_radius, mass, keep_out;
    std::vector<std::string> balls;
    std::string event(const std::string& label) const { return id + "_" + label; }
    static BridgeProgram parse(yyjson_val* entry);
};
} // namespace btk::core
