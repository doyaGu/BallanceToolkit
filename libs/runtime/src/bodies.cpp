#include "btk/runtime/bodies.hpp"

#include <cctype>
#include <vector>

namespace btk::runtime {

namespace {

bool is_generic_box_mf(std::string_view s) noexcept {
    if (!s.starts_with("P_Box_MF")) return false;
    const auto rest = s.substr(8);
    if (rest.empty()) return true;
    if (rest.size() < 3) return false;
    for (char c : rest) {
        if (!std::isdigit(static_cast<unsigned char>(c))) return false;
    }
    return true;
}

} // namespace

std::optional<int> bind_box(
    const State& state,
    std::string_view name,
    const std::optional<btk::core::Vec3d>& spawn) {
    const auto& bodies_opt = state.bodies();
    if (!bodies_opt.has_value()) return std::nullopt;
    const auto& bodies = *bodies_opt;
    std::vector<int> matches;
    for (const auto& [body, entry] : bodies) {
        if (entry.name == name) {
            matches.push_back(body);
        }
    }
    if (matches.empty() && spawn.has_value() && name.starts_with("P_Box_")) {
        for (const auto& [body, entry] : bodies) {
            if (is_generic_box_mf(entry.name) && btk::core::v_dist(entry.position, *spawn) < 1.5) {
                matches.push_back(body);
            }
        }
    }
    return (matches.size() == 1) ? std::optional<int>(matches[0]) : std::nullopt;
}

std::optional<btk::core::Vec3d> box_position(
    const State& state,
    std::string_view name,
    std::optional<int> body_id) {
    if (!body_id.has_value()) {
        body_id = bind_box(state, name);
    }
    if (!body_id.has_value()) return std::nullopt;
    const auto& bodies_opt = state.bodies();
    if (!bodies_opt.has_value()) return std::nullopt;
    const auto it = bodies_opt->find(*body_id);
    if (it == bodies_opt->end()) return std::nullopt;
    return it->second.position;
}

} // namespace btk::runtime
