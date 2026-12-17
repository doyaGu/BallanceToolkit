#include "scenario_actions.hpp"
#include "btk/core/embedded_assets.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <numbers>
#include <sstream>

namespace btk::verify {
namespace {
using namespace btk::core;
using Box = std::array<double, 6>;

Box bounds(yyjson_val *input) {
    Box b{};
    if (yyjson_arr_size(input) != b.size()) throw std::invalid_argument("expected six region bounds");
    for (std::size_t i = 0; i < b.size(); ++i) {
        auto *value = yyjson_arr_get(input, i);
        if (!yyjson_is_num(value)) throw std::invalid_argument("invalid region bound");
        b[i] = yyjson_get_num(value);
        if ((i % 2) && b[i] <= b[i - 1]) throw std::invalid_argument("region bounds must increase");
    }
    return b;
}
bool inside(const Box &b, Vec3d v) {
    return v.x >= b[0] && v.x <= b[1] && v.y >= b[2] && v.y <= b[3] && v.z >= b[4] && v.z <= b[5];
}
double distance(Vec3d a, Vec3d b) { return std::hypot(a.x - b.x, a.y - b.y, a.z - b.z); }
double dot(Vec3d a, Vec3d b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
Vec3d project(Vec3d v, Vec3d n) {
    const double k = dot(v, n);
    return {v.x - n.x * k, v.y - n.y * k, v.z - n.z * k};
}
struct Window {
    int first, last, hold;
    int prev = -1, streak = 0, count = 0;
    bool hit = false;
    void observe(int frame, bool matched) {
        if (frame < first || frame > last) return;
        if (frame <= prev) throw std::runtime_error("ambiguous or unordered scenario trace");
        streak = matched ? (frame == prev + 1 ? streak + 1 : 1) : 0;
        hit |= streak >= hold;
        prev = frame;
        ++count;
    }
};

void inspect_rotation(Window &window, const CompiledScenario &c, yyjson_val *rotation,
                      const std::filesystem::path &folder, bool recovery) {
    const auto body = std::string(json_str(rotation, "body").value_or(""));
    const double min_angle = json_num(rotation, "min_degrees").value_or(-1);
    const auto direction = json_str(rotation, "direction").value_or("either");
    auto catalog = JsonDoc::parse(load_asset_text("data/motion_catalog.json").value());
    auto *recipe = yyjson_obj_get(yyjson_obj_get(catalog.root(), "recipes"), c.kind.c_str());
    auto *matrix = yyjson_obj_get(yyjson_obj_get(yyjson_obj_get(recipe, "bodies"), body.c_str()), "matrix");
    if (body.empty() || json_str(recipe, "type") != "hinge" || yyjson_arr_size(matrix) != 16 || min_angle <= 0 ||
        min_angle > 180 || (direction != "positive" && direction != "negative" && direction != "either"))
        throw std::invalid_argument("invalid hinge action for " + c.mechanism);
    const double angle = c.yaw * std::numbers::pi / 180, co = std::cos(angle), sn = std::sin(angle);
    auto rotated = [&](yyjson_val *values, int offset) {
        const double x = yyjson_get_num(yyjson_arr_get(values, offset)),
                     z = yyjson_get_num(yyjson_arr_get(values, offset + 2));
        return Vec3d{x * co + z * sn, yyjson_get_num(yyjson_arr_get(values, offset + 1)), z * co - x * sn};
    };
    const auto axis = rotated(yyjson_obj_get(recipe, "axis"), 0);
    if (std::abs(dot(axis, axis) - 1) > 0.01) throw std::runtime_error("invalid hinge axis");
    auto expected = rotated(matrix, 12);
    for (int j = 0; j < 3; ++j)
        expected[j] += c.origin[j];
    int row = 0;
    for (int j : {1, 2})
        if (std::abs(dot(rotated(matrix, 4 * j), axis)) < std::abs(dot(rotated(matrix, 4 * row), axis))) row = j;
    const auto a = project(rotated(matrix, 4 * row), axis);
    std::ifstream stream(folder / "physics.csv");
    std::string line, id;
    bool rest = !recovery;
    int rest_streak = 0;
    while (std::getline(stream, line)) {
        if (line.find(body) == std::string::npos) continue;
        std::istringstream fields(line);
        std::string frame_s, object, name;
        std::getline(fields, frame_s, ',');
        std::getline(fields, object, ',');
        std::getline(fields, name, ',');
        if (name.starts_with('"') && name.ends_with('"')) name = name.substr(1, name.size() - 2);
        if (!name.starts_with(body) || name.find_first_not_of("0123456789", body.size()) != std::string::npos)
            continue;
        std::array<double, 16> m{};
        for (auto &val : m) {
            std::string token;
            if (!std::getline(fields, token, ',') || !std::isfinite(val = std::stod(token)))
                throw std::runtime_error("invalid body pose");
        }
        const Vec3d pos{m[12], m[13], m[14]};
        if (object != id) {
            if (distance(pos, expected) >= 1) continue;
            if (!id.empty()) throw std::runtime_error("ambiguous hinge identity");
            id = object;
        }
        std::array<Vec3d, 3> basis{};
        for (int i = 0; i < 3; ++i) {
            auto &v = basis[i];
            v = {m[i * 4], m[i * 4 + 1], m[i * 4 + 2]};
            double len = std::sqrt(dot(v, v));
            if (len < 1e-8) throw std::runtime_error("degenerate body pose");
            for (int j = 0; j < 3; ++j)
                v[j] /= len;
            for (int j = 0; j < i; ++j)
                if (std::abs(dot(v, basis[j])) > 0.01) throw std::runtime_error("nonorthogonal body pose");
        }
        auto b = project(basis[row], axis);
        Vec3d cross{a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
        double deg = std::atan2(dot(cross, axis), dot(a, b)) * 180 / std::numbers::pi;
        int frame = std::stoi(frame_s);
        if (recovery && !rest && frame < window.first) {
            if (std::abs(deg) < 3.0 && distance(pos, expected) < 0.15) {
                if (++rest_streak >= 30) rest = true;
            } else {
                rest_streak = 0;
            }
        }
        double magnitude = direction == "either" ? std::abs(deg) : direction == "positive" ? deg : -deg;
        window.observe(frame, magnitude >= min_angle);
    }
    if (!rest) window.hit = false;
}

bool inspect(const CompiledScenario &base, const std::vector<TraceRow> &trace, const std::filesystem::path &folder,
             const std::string &description, int first, int last, bool blocked, bool recovery) {
    auto d = JsonDoc::parse(description);
    auto *action = d.root();
    const auto key = std::string(json_str(action,"mechanism").value_or(base.mechanism));
    CompiledScenario target_frame;
    if (key != base.mechanism) {
        auto it = base.mechanisms.find(key);
        if (it == base.mechanisms.end()) throw std::invalid_argument("unknown mechanism: " + key);
        target_frame.mechanism = key;
        target_frame.origin = it->second.origin;
        target_frame.yaw = it->second.yaw;
        target_frame.kind = it->second.kind;
        target_frame.ball = base.ball;
    }
    const auto& c = key == base.mechanism ? base : target_frame;
    auto *rotation = yyjson_obj_get(action, "rotation");
    auto *box = yyjson_obj_get(action, "ball_region");
    auto *rise = yyjson_obj_get(action, "rise");
    auto hold = json_int(action, "hold").value_or(3);
    if (json_str(action, "mechanism").value_or(c.mechanism) != c.mechanism || bool(rotation) == bool(box) ||
        (rotation && rise) || hold < 1 || hold > 600)
        throw std::invalid_argument("invalid or unresolved scenario action: " + description);
    Window w{first, last, static_cast<int>(hold)};
    if (rotation)
        inspect_rotation(w, c, rotation, folder, recovery);
    else {
        auto target = bounds(box);
        const auto from = rise ? bounds(yyjson_obj_get(rise, "from")) : Box{};
        const double height = json_num(rise, "min_height").value_or(0);
        const auto within = json_int(rise, "within").value_or(0);
        if (rise && (height <= 0 || within < 1 || within > 3600))
            throw std::invalid_argument("invalid rise constraint");
        const double angle = c.yaw * std::numbers::pi / 180, co = std::cos(angle), sn = std::sin(angle);
        const TraceRow *origin = nullptr, *prev = nullptr;
        for (const auto &r : trace) {
            if (r.frame < first || r.frame > last || !r.object_name.starts_with("Ball_")) continue;
            const auto x = r.pos.x - c.origin.x, z = r.pos.z - c.origin.z;
            Vec3d pos{x * co - z * sn, r.pos.y - c.origin.y, x * sn + z * co};
            bool hit = inside(target, pos);
            if (rise) {
                if (origin && (r.frame - origin->frame > within || origin->object_id != r.object_id ||
                               origin->object_name != r.object_name || !prev || r.frame != prev->frame + 1 ||
                               distance(r.pos, prev->pos) > 20))
                    origin = nullptr;
                if (!origin && inside(from, pos)) origin = &r;
                hit = hit && origin && prev && r.pos.y - origin->pos.y >= height && r.pos.y > prev->pos.y;
                prev = &r;
            }
            w.observe(r.frame, hit);
        }
    }
    return w.count >= 30 && (blocked ? (!w.hit && w.count == last - first + 1) : w.hit);
}
} // namespace
bool scenario_actions(const CompiledScenario &c, const std::vector<TraceRow> &trace,
                      const std::filesystem::path &folder, int first, int last, bool blocked, bool recovery) {
    if (c.landing) {
        std::vector<TraceRow> window;
        for (const auto& r:trace)
            if (r.frame>=first && r.frame<=last && r.object_name=="Ball_"+c.ball) window.push_back(r);
        const auto& l = *c.landing;
        return observe_landing(c.id,l.departure,l.target,l.radius,window).status=="passed";
    }
    if (!recovery && !inspect(c, trace, folder, c.guard_description, first, last, false, false)) return false;
    for (const auto &condition : c.condition_descriptions)
        if (!inspect(c, trace, folder, condition, first, last, blocked, recovery)) return false;
    return !c.condition_descriptions.empty();
}
} // namespace btk::verify
