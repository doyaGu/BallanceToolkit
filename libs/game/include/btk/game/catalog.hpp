#pragma once

#include "btk/core/types.hpp"

#include <array>
#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <vector>

namespace btk::game {

struct MechanismSpec {
    std::string key;
    std::string name;
    std::array<uint8_t, 3> colour{};
    std::string note;

    bool operator==(const MechanismSpec&) const = default;
};

struct GameCatalog {
    std::map<std::string, std::map<std::string, double>> ride_penalties;
    std::map<std::string, std::map<std::string, double>> push_penalties;
    std::vector<std::string> fan_blocker_prefixes;
    std::set<std::string> level_classes;
    std::vector<std::string> markers;
    std::vector<std::string> element_kinds;
    std::map<std::string, std::vector<std::string>> group_presets;
    std::set<std::string> floor_materials;
    std::vector<std::string> scenery_materials;
    std::set<std::string> retail_textures_lower;
    std::vector<std::string> finish_preferred_balls;
    std::vector<std::string> finish_allowed_balls;
    std::vector<std::string> finish_forbidden_balls;
    std::string finish_overweight_reason;
    std::map<std::string, double> shadow_rules;
    std::map<std::string, btk::core::Vec3d> camera_directions;
};

/// Returns the lazily-loaded singleton GameCatalog parsed from embedded game_rules & mechanism_rules.
const GameCatalog& catalog();

/// Soft prior penalty for a ball riding or pushing a mechanism part kind (matches ballance.game.catalog).
double mechanism_step_penalty(
    std::string_view action, std::string_view part, std::string_view ball) noexcept;

/// Whether `part_kind` starts with any prefix in `fan_blocker_prefixes`.
bool is_fan_blocker_kind(std::string_view part_kind) noexcept;

/// Resolves Virtools physics/sound/shadow group memberships from declarative role tokens.
std::vector<std::string> resolve_collision_groups(
    std::string_view collision,
    std::string_view sound = "auto",
    std::optional<bool> shadow_override = std::nullopt);

/// Returns an error message when `ball` is overweight for PE_Balloon, else std::nullopt.
std::optional<std::string> finish_balloon_ball_error(std::string_view ball);

/// Extracts the element kind prefix from a placeholder name ("P_Box_03" -> "P_Box").
std::optional<std::string> element_kind(std::string_view name);

/// Returns all 27 mechanisms, elements, and markers in canonical catalog order.
const std::vector<MechanismSpec>& mechanisms();

/// Identifies the mechanism, element, or marker an object is, by its groups or (for a marker) its name prefix.
std::optional<MechanismSpec> mechanism_of(
    std::string_view name,
    const std::vector<std::string>& groups);

/// Convenience overload when no groups are supplied (matches marker name prefixes).
std::optional<MechanismSpec> mechanism_of(std::string_view name);

} // namespace btk::game
