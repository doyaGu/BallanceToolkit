#include "scene_inlays.hpp"
#include "scene_transaction.hpp"
#include "btk/kit/joints.hpp"
#include "btk/kit/shapes.hpp"
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace btk::route::detail {
namespace {
using core::Triangle;
using core::Vec2d;
using core::Vec3d;
using V = yyjson_val*;
std::vector<Triangle> stencil(const Inlay& mark) {
    std::vector<Triangle> result;
    auto triangle = [&](Vec2d a, Vec2d b, Vec2d c) {
        Triangle tri;
        tri.material = mark.material;
        auto p = [&](Vec2d v) { return core::v_turn_y({v.x, 0, v.y}, mark.yaw); };
        tri.points = {p(a), p(b), p(c)};
        auto uv = [](Vec2d v) { return Vec2d{v.x / 5, v.y / 5}; };
        tri.uvs = std::array{uv(a), uv(b), uv(c)};
        result.push_back(tri);
    };
    if (mark.outer) {
        auto p = [](int i, double radius) {
            auto t = (i % 48) * std::numbers::pi / 24;
            return Vec2d{radius * std::cos(t), radius * std::sin(t)};
        };
        for (int i = 0; i < 48; ++i) {
            triangle(p(i, mark.inner), p(i, mark.outer), p(i + 1, mark.outer));
            triangle(p(i, mark.inner), p(i + 1, mark.outer), p(i + 1, mark.inner));
        }
    } else {
        auto poly = kit::validate_polygon(mark.outline);
        for (auto [a, b, c] : kit::triangulate_polygon(poly)) triangle(poly[a], poly[b], poly[c]);
    }
    return result;
}
bool floor_object(V object, const SceneTracks& tracks) {
    if (auto groups = yyjson_obj_get(object, "groups")) {
        size_t i, n;
        V group;
        yyjson_arr_foreach(groups, i, n,
                           group) if (yyjson_is_str(group) &&
                                      std::string_view(yyjson_get_str(group)) == "Phys_Floors") return true;
        return false;
    }
    auto file = core::json_str(yyjson_obj_get(object, "mesh"), "obj");
    if (!file) return false;
    auto it = tracks.group_presets.find(std::string(*file));
    return it != tracks.group_presets.end() && (it->second == "stone_floor" || it->second == "wood_floor");
}
core::Mat4d placement(V obj) {
    auto tr = yyjson_obj_get(obj, "transform");
    auto m = core::kIdentityMat4d;
    auto read = [](V a, int i) {
        auto n = yyjson_arr_get(a, i);
        if (!yyjson_is_num(n)) throw std::invalid_argument("bad inlay support transform");
        return yyjson_get_num(n);
    };
    if (auto matrix = yyjson_obj_get(tr, "matrix")) {
        if (yyjson_arr_size(matrix) != 16) throw std::invalid_argument("invalid support matrix");
        for (int i = 0; i < 16; ++i) m[i] = read(matrix, i);
        return m;
    }
    if (auto a = yyjson_obj_get(tr, "rotation_euler_deg")) {
        if (read(a, 0) || read(a, 2)) throw std::invalid_argument("use a matrix for tilted inlay supports");
        auto d = core::v_turn_y({1, 0, 0}, read(a, 1));
        m[0] = m[10] = d.x;
        m[2] = d.z;
        m[8] = -d.z;
    }
    for (int i = 0; i < 3; ++i) {
        if (auto p = yyjson_obj_get(tr, "position")) m[12 + i] = read(p, i);
        if (auto a = yyjson_obj_get(tr, "scale"))
            for (int j = 0; j < 3; ++j) m[4 * i + j] *= read(a, i);
    }
    return m;
}
core::MeshBuilder project(const Inlay& mark, const std::vector<Triangle>& floor) {
    auto pattern = stencil(mark);
    std::vector<Triangle> support;
    double radius = 0;
    for (const auto& t : pattern)
        for (auto p : t.points) radius = std::max(radius, v_len(p));
    for (const auto& t : floor) {
        auto local = t;
        core::Aabb3d box;
        for (auto& p : local.points) {
            p = v_sub(p, mark.at);
            box.expand(p);
        }
        if (box.lo.x > radius || box.hi.z < -radius || box.lo.z > radius || box.hi.x < -radius ||
            box.hi.y < -mark.reach || box.lo.y > mark.reach)
            continue;
        support.push_back(local);
    }
    for (int step = 0; step <= 20; ++step) {
        double scale = std::max(mark.min_scale, 1 - .05 * step);
        auto scaled = pattern;
        for (auto& tri : scaled)
            for (auto& p : tri.points) p = v_scale(p, scale);
        bool complete;
        auto mesh = kit::project_marking(scaled, support, .016, mark.reach, &complete);
        if (complete && mesh.face_count() && mesh.vertex_count() <= core::kMaxMeshVertices) return mesh;
        if (scale <= mark.min_scale) break;
    }
    throw std::invalid_argument("incomplete or overlapping floor coverage");
}
} // namespace
void build_inlays(const RoomParts& parts, V scenes, const SceneTracks& tracks, SceneEvidence& evidence,
                  SceneTransaction& transaction) {
    auto path = transaction.directory();
    std::map<std::string, std::vector<Triangle>> floors;
    size_t i, n;
    V obj;
    yyjson_arr_foreach(yyjson_obj_get(yyjson_arr_get_first(scenes), "objects"), i, n, obj) {
        if (!floor_object(obj, tracks) || core::json_bool(obj, "visible") == false) continue;
        std::string name(core::json_str(obj, "name").value_or(""));
        auto file = core::json_str(yyjson_obj_get(obj, "mesh"), "obj");
        if (!file || parts.inlays.contains(std::string(*file))) continue;
        if (!floors.try_emplace(name).second) throw std::invalid_argument("ambiguous floor " + name);
        auto matrix = placement(obj);
        for (auto tri : core::read_obj(path / std::string(*file))) {
            for (auto& p : tri.points) p = core::place_point(matrix, p);
            floors[name].push_back(tri);
        }
    }
    for (const auto& [name, mark] : parts.inlays) {
        try {
            if (!floors.contains(mark.support))
                throw std::invalid_argument("missing static floor " + mark.support);
            auto mesh = project(mark, floors.at(mark.support));
            auto bytes = mesh.to_obj_text();
            auto key = core::sha256_text("inlay-v1:" + bytes);
            evidence.mesh_key(name, key);
            if (!transaction.reuse(name, key)) core::write_text_atomic(path / name, bytes);
        } catch (const std::exception& e) {
            throw std::invalid_argument("inlay " + name + ": " + e.what());
        }
    }
}
} // namespace btk::route::detail
