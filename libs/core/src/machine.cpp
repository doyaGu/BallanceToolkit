#include "btk/core/machine.hpp"
#include "btk/core/gltf.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>

namespace btk::core {
namespace {
using V = yyjson_val*;
void check(bool ok, const std::string& why) {
    if (!ok) throw std::invalid_argument("machine: " + why);
}
void fields(V obj, std::set<std::string_view> keys) {
    check(yyjson_is_obj(obj), "expected object");
    size_t i, n;
    V key, val;
    yyjson_obj_foreach(obj, i, n, key, val) {
        std::string name(yyjson_get_str(key), yyjson_get_len(key));
        check(keys.erase(name) && !yyjson_is_null(val), "unexpected or duplicate field " + name);
    }
}
std::string word(V obj, const char* key, std::string fallback = {}) {
    if (yyjson_obj_get(obj, key)) fallback = std::string(json_str(obj, key).value_or(""));
    check(!fallback.empty() && fallback.size() <= 64 &&
              fallback.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_") ==
                  fallback.npos,
          std::string("invalid ") + key);
    return fallback;
}
double number(V obj, const char* key, double fallback, double lo, double hi) {
    auto v = yyjson_obj_get(obj, key);
    if (!v) return fallback;
    double value = yyjson_get_num(v);
    check(yyjson_is_num(v) && value >= lo && value <= hi, std::string("invalid ") + key);
    return value;
}
bool flag(V obj, const char* key) {
    auto v = yyjson_obj_get(obj, key);
    check(!v || yyjson_is_bool(v), std::string("invalid ") + key);
    return yyjson_get_bool(v);
}
Vec3d vector(V obj, const char* key, bool optional = false) {
    auto v = yyjson_obj_get(obj, key);
    if (optional && !v) return {};
    check(yyjson_arr_size(v) == 3, std::string("expected xyz for ") + key);
    auto coord = [&](int i) {
        auto p = yyjson_arr_get(v, i);
        check(yyjson_is_num(p) && std::abs(yyjson_get_num(p)) <= 100000, std::string("invalid ") + key);
        return yyjson_get_num(p);
    };
    return {coord(0), coord(1), coord(2)};
}
} // namespace
Vec3d Machine::point(Vec3d local) const { return transform_point_vt(local, 1, yaw, origin); }
Vec3d Machine::direction(Vec3d local) const { return transform_point_vt(local, 1, yaw, {}); }

const RigidPart& Machine::part(const std::string& name) const {
    for (const auto& p : bodies)
        if (p.name == name) return p;
    throw std::invalid_argument("machine: unknown body " + name);
}

Machine Machine::parse(V spec) {
    fields(spec, {"kind", "id", "at", "yaw", "bodies", "joints"});
    check(word(spec, "kind", "machine") == "machine", "invalid kind");
    Machine m;
    m.id = word(spec, "id");
    m.origin = vector(spec, "at", true);
    m.yaw = number(spec, "yaw", 0, -36000, 36000);
    auto parts = yyjson_obj_get(spec, "bodies");
    check(yyjson_arr_size(parts) > 0 && yyjson_arr_size(parts) <= 64, "expected 1 to 64 bodies");
    std::set<std::string> ids;
    size_t i, n;
    V v;
    yyjson_arr_foreach(parts, i, n, v) {
        fields(v, {"id", "at", "size", "shape", "material", "fixed", "deck", "mass", "friction", "elasticity",
                   "linear_damping", "angular_damping"});
        RigidPart part;
        auto id = word(v, "id");
        check(ids.insert(id).second, "duplicate body " + id);
        part.name = m.id + "_" + id;
        part.shape = word(v, "shape", "box");
        part.center = m.point(vector(v, "at"));
        part.size = vector(v, "size");
        const auto [x, y, z] = part.size;
        check(std::min({x, y, z}) >= .02 && std::max({x, y, z}) <= 500, "invalid body size");
        check(part.shape == "box" || (part.shape == "cylinder" && x == z),
              "expected box or Y cylinder with equal diameters");
        part.fixed = flag(v, "fixed");
        part.deck = flag(v, "deck");
        part.material = word(v, "material", part.deck ? "Floor_Wood" : "Floor_Stopper_Wood");
        part.mass = number(v, "mass", 1, .001, 100000);
        part.friction = number(v, "friction", .7, 0, 10);
        part.elasticity = number(v, "elasticity", .05, 0, 1);
        part.linear_damping = number(v, "linear_damping", .1, 0, 1);
        part.angular_damping = number(v, "angular_damping", .1, 0, 1);
        m.bodies.push_back(part);
    }
    auto joints = yyjson_obj_get(spec, "joints");
    check(!joints || (yyjson_is_arr(joints) && yyjson_arr_size(joints) <= 128), "expected at most 128 joints");
    yyjson_arr_foreach(joints, i, n, v) {
        MachineJoint j;
        auto id = word(v, "id");
        check(ids.insert(id).second, "duplicate joint " + id);
        j.name = m.id + "_" + id;
        j.kind = word(v, "kind");
        j.body = m.id + "_" + word(v, "body");
        j.other = m.id + "_" + word(v, "other");
        check(j.body != j.other && !m.part(j.body).fixed, "joint requires a mobile body and a distinct anchor");
        m.part(j.other);
        j.pivot = m.point(vector(v, "pivot"));
        if (j.kind == "ball") {
            fields(v, {"kind", "id", "body", "other", "pivot"});
        } else {
            check(j.kind == "hinge" || j.kind == "slider", "unsupported joint " + j.kind);
            fields(v, {"kind", "id", "body", "other", "pivot", "axis", "limits"});
            auto axis = m.direction(vector(v, "axis"));
            check(v_len(axis) > .0001, "zero joint axis");
            j.axis = v_unit(axis);
            if (auto limits = yyjson_obj_get(v, "limits")) {
                auto a = yyjson_arr_get(limits, 0), b = yyjson_arr_get(limits, 1);
                check(yyjson_arr_size(limits) == 2 && yyjson_is_num(a) && yyjson_is_num(b),
                      "expected [lower,upper] limits");
                j.limited = true;
                j.lower = yyjson_get_num(a);
                j.upper = yyjson_get_num(b);
                const double bound = j.kind == "hinge" ? 180. : 10000.;
                check(j.lower >= -bound && j.upper <= bound && j.lower <= 0 && j.upper >= 0 &&
                          j.upper - j.lower >= .001,
                      "limits must include the rest pose and allow movement");
            }
        }
        m.joints.push_back(j);
    }
    return m;
}
} // namespace btk::core
