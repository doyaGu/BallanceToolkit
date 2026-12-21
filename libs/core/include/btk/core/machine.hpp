#pragma once

#include "btk/core/json_util.hpp"
#include "btk/core/types.hpp"

#include <optional>
#include <string>
#include <vector>

namespace btk::core {
struct RigidPart {
    std::string name, shape, material;
    Vec3d center, size;
    bool fixed, deck;
    double mass, friction, elasticity, linear_damping, angular_damping;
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
struct Machine {
    std::string id, unlock;
    Vec3d origin;
    double yaw;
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
} // namespace btk::core
