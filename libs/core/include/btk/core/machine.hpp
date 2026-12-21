#pragma once

#include "btk/core/json_util.hpp"
#include "btk/core/types.hpp"

#include <string>
#include <vector>

namespace btk::core {
struct RigidPart {
    std::string name, shape, material;
    Vec3d center, size;
    bool fixed, deck;
    double mass, friction, elasticity, linear_damping, angular_damping;
};

struct Machine {
    std::string id;
    Vec3d origin;
    double yaw;
    std::vector<RigidPart> bodies;

    Vec3d point(Vec3d local) const;
    Vec3d direction(Vec3d local) const;
    static Machine parse(yyjson_val* spec);
};
} // namespace btk::core
