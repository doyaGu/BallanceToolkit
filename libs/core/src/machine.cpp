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
    fields(spec, {"kind", "id", "at", "yaw", "bodies", "joints", "springs", "drives", "trigger", "reset", "unlock"});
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
    auto springs = yyjson_obj_get(spec, "springs");
    check(!springs || (yyjson_is_arr(springs) && yyjson_arr_size(springs) <= 64),
          "expected at most 64 springs");
    yyjson_arr_foreach(springs, i, n, v) {
        fields(v, {"id", "body", "other", "offset", "other_offset", "length", "stiffness", "damping",
                   "global_damping"});
        MachineSpring spring;
        auto id = word(v, "id");
        check(ids.insert(id).second, "duplicate spring " + id);
        spring.name = m.id + "_" + id;
        spring.body = m.id + "_" + word(v, "body");
        spring.other = m.id + "_" + word(v, "other");
        const auto& a = m.part(spring.body);
        const auto& b = m.part(spring.other);
        check(!a.fixed && spring.body != spring.other, "spring needs a mobile body and a distinct anchor");
        spring.offset = m.direction(vector(v, "offset", true));
        spring.other_offset = m.direction(vector(v, "other_offset", true));
        double distance = v_dist(v_add(a.center, spring.offset), v_add(b.center, spring.other_offset));
        check(distance > .001, "coincident spring endpoints");
        spring.length = number(v, "length", distance, .001, 10000);
        spring.stiffness = number(v, "stiffness", 50, .001, 100000);
        spring.damping = number(v, "damping", .1, 0, 10000);
        spring.global_damping = number(v, "global_damping", .1, 0, 10000);
        m.springs.push_back(spring);
    }
    auto drives = yyjson_obj_get(spec, "drives");
    check(!drives || (yyjson_is_arr(drives) && yyjson_arr_size(drives) <= 64), "expected at most 64 drives");
    yyjson_arr_foreach(drives, i, n, v) {
        fields(v, {"id", "kind", "body", "offset", "direction", "magnitude"});
        MachineDrive d;
        auto id = word(v, "id");
        check(ids.insert(id).second, "duplicate drive " + id);
        d.name = m.id + "_" + id;
        d.body = m.id + "_" + word(v, "body");
        check(!m.part(d.body).fixed, "cannot drive fixed body");
        d.kind = word(v, "kind");
        check(d.kind == "force" || d.kind == "impulse", "unknown drive " + d.kind);
        d.offset = m.direction(vector(v, "offset", true));
        auto dir = m.direction(vector(v, "direction"));
        check(v_len(dir) > .0001, "zero drive direction");
        d.direction = v_unit(dir);
        d.magnitude = number(v, "magnitude", 0, .0001, 1000000);
        check(d.magnitude > 0, "drive requires positive magnitude");
        m.drives.push_back(d);
    }
    auto read_sensor = [&](V sensor, const std::string& suffix) {
        fields(sensor, {"at", "radius", "body", "balls"});
        MachineSensor s;
        s.name = m.id + suffix;
        s.at = m.point(vector(sensor, "at"));
        s.radius = number(sensor, "radius", 3, .01, 1000);
        if (yyjson_obj_get(sensor, "body")) {
            s.body = m.id + "_" + word(sensor, "body");
            check(!m.part(s.body).fixed, "sensor requires a mobile body");
        }
        if (auto balls = yyjson_obj_get(sensor, "balls")) {
            check(s.player() && yyjson_arr_size(balls) > 0, "ball filter requires a player sensor");
            std::set<std::string> available{"Wood", "Stone", "Paper"};
            yyjson_arr_foreach(balls, i, n, v) {
                check(yyjson_is_str(v) && available.erase(std::string(yyjson_get_str(v), yyjson_get_len(v))),
                      "invalid or duplicate ball");
                s.balls.emplace_back(yyjson_get_str(v));
            }
        }
        return s;
    };
    if (auto v = yyjson_obj_get(spec, "trigger")) {
        check(!m.drives.empty(), "trigger requires a drive");
        m.trigger = read_sensor(v, "_Trigger");
    }
    if (auto v = yyjson_obj_get(spec, "reset")) {
        m.reset = read_sensor(v, "_ResetPad");
        if (m.trigger && m.trigger->body == m.reset->body)
            check(v_dist(m.trigger->at, m.reset->at) > m.trigger->radius + m.reset->radius,
                  "overlapping trigger and reset regions");
    }
    if (yyjson_obj_get(spec, "unlock")) {
        m.unlock = word(spec, "unlock");
        check(!m.drives.empty() && !m.trigger && !m.reset, "puzzle drive requires exclusive control");
    }
    return m;
}
} // namespace btk::core
