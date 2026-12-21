#pragma once

#include "btk/core/json_util.hpp"
#include "btk/core/types.hpp"

#include <optional>
#include <string>
#include <vector>

namespace btk::core {
struct RigidPart {
    std::string name, shape, material, collision_group;
    Vec3d center, size;
    std::optional<std::pair<Vec3d, Vec3d>> span;
    bool fixed = false, deck = false, collide = true;
    double mass = 1.0, friction = 0.7, elasticity = 0.05, linear_damping = 0.1, angular_damping = 0.1;
};

struct MachineJoint {
    std::string name, kind, body, other;
    Vec3d pivot{}, axis{};
    bool limited = false;
    double lower = 0, upper = 0;
};

struct MachineSpring {
    std::string name, body, other;
    Vec3d offset, other_offset;
    double length, stiffness, damping, global_damping;
};
struct MachineDrive {
    std::string name, body, kind;
    Vec3d offset, direction;
    double magnitude;
};
struct MachineSensor {
    std::string name, body;
    Vec3d at;
    double radius;
    std::vector<std::string> balls;
    bool player() const { return body.empty(); }
};

struct HingeBalance {
    std::string joint, body;
    double rest_torque = 0.0;
    double deck_arm = 0.0;
    double wood_torque = 0.0;
    double stone_torque = 0.0;
    double paper_torque = 0.0;
    bool reverses_with_wood = false;
    bool reverses_with_stone = false;
};

struct MachineAnalysis {
    std::string id;
    bool vanilla_compatible = true;
    bool has_reset = false;
    bool reset_on_death = false;
    int fixed_bodies = 0;
    int mobile_bodies = 0;
    int joints = 0;
    int springs = 0;
    int drives = 0;
    std::vector<std::string> disconnected_bodies;
    std::vector<std::string> findings;
    std::vector<HingeBalance> hinges;
};

struct Machine {
    std::string id, unlock;
    Vec3d origin;
    double yaw;
    bool reset_on_death = false;
    std::vector<RigidPart> bodies;
    std::vector<MachineJoint> joints;
    std::vector<MachineSpring> springs;
    std::vector<MachineDrive> drives;
    std::optional<MachineSensor> trigger, reset;
    const RigidPart& part(const std::string& name) const;

    Vec3d point(Vec3d local) const;
    Vec3d direction(Vec3d local) const;
    static Machine parse(yyjson_val* spec);
};

/// Inspects a parsed Machine for kinematic connectivity, static lever/counterweight
/// balance, reset wiring, and vanilla Virtools physics compatibility.
MachineAnalysis analyze_machine(const Machine& machine);
} // namespace btk::core
