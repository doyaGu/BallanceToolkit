#include "scene_art.hpp"
#include "btk/kit/sculpt.hpp"
#include <cmath>
#include <map>
#include <numbers>
#include <set>
#include <stdexcept>

namespace btk::route::detail {
namespace {
using V = yyjson_val*;
using core::Vec2d;
using core::Vec3d;

void check(bool condition, const std::string& message) {
    if (!condition) throw std::invalid_argument("art: " + message);
}
void fields(V obj, std::set<std::string_view> known) {
    check(yyjson_is_obj(obj), "expected object");
    size_t i, count;
    V k, v;
    yyjson_obj_foreach(obj, i, count, k, v) {
        std::string key(yyjson_get_str(k), yyjson_get_len(k));
        check(known.erase(key) && !yyjson_is_null(v), "unknown or duplicate field " + key);
    }
}
double number(V v) {
    check(yyjson_is_num(v) && std::abs(yyjson_get_num(v)) <= 1e6, "expected a bounded number");
    return yyjson_get_num(v);
}
Vec2d pair(V a) {
    check(yyjson_arr_size(a) == 2, "expected pair");
    return {number(yyjson_arr_get(a, 0)), number(yyjson_arr_get(a, 1))};
}
struct Finish {
    std::string material, projection;
    Vec2d tile{1, 1}, offset{};
    double c = 1, s = 0;
    bool used = false;
    Finish(std::string name, V spec) : material(std::move(name)), projection("native") {
        fields(spec, {"material", "projection", "tile", "angle", "offset"});
        if (yyjson_obj_get(spec, "material")) material = core::json_str(spec, "material").value_or("");
        check(!material.empty() && material.find_first_of("\r\n\0", 0, 3) == std::string::npos,
              "invalid material");
        if (yyjson_obj_get(spec, "projection")) projection = core::json_str(spec, "projection").value_or("");
        check(projection == "native" || projection == "box" || projection == "xy" || projection == "xz" ||
                  projection == "zy",
              "invalid UV projection");
        if (auto a = yyjson_obj_get(spec, "tile")) tile = pair(a);
        check(tile.x > 0 && tile.y > 0, "invalid tile size");
        if (auto a = yyjson_obj_get(spec, "offset")) offset = pair(a);
        if (auto a = yyjson_obj_get(spec, "angle")) {
            double theta = number(a) * std::numbers::pi / 180;
            c = std::cos(theta);
            s = std::sin(theta);
        }
    }
    Vec2d map(Vec3d p, Vec3d n, Vec2d uv) const {
        auto plane = std::string_view(projection);
        if (plane == "box") {
            double x = std::abs(n.x), y = std::abs(n.y), z = std::abs(n.z);
            plane = y >= x && y >= z ? "xz" : x >= z ? "zy" : "xy";
        }
        if (plane == "xy") uv = {p.x, p.y};
        if (plane == "xz") uv = {p.x, p.z};
        if (plane == "zy") uv = {p.z, p.y};
        return {(uv.x * c - uv.y * s) / tile.x + offset.x, (uv.x * s + uv.y * c) / tile.y + offset.y};
    }
};
} // namespace

core::MeshBuilder sculpt_model(V spec) {
    fields(spec, {"sculpt", "uv_scale", "finishes"});
    auto scale = yyjson_obj_get(spec, "uv_scale");
    auto model = kit::build_sculpt_from_spec(yyjson_obj_get(spec, "sculpt"), scale ? number(scale) : .2);
    check(model.face_count() && model.vertex_count() <= core::kMaxMeshVertices, "empty or oversized model");
    auto palette = yyjson_obj_get(spec, "finishes");
    if (!palette) return std::move(model.mesh());
    check(yyjson_is_obj(palette), "expected finish table");
    std::map<std::string, Finish> finishes;
    size_t i, n;
    V key, v;
    yyjson_obj_foreach(palette, i, n, key, v) {
        std::string slot(yyjson_get_str(key), yyjson_get_len(key));
        check(finishes.try_emplace(slot, slot, v).second, "duplicate finish " + slot);
    }
    core::MeshBuilder out;
    for (const auto& face : core::read_obj_text(model.mesh().to_obj_text())) {
        const auto& p = face.points;
        const auto normal = v_cross(v_sub(p[1], p[0]), v_sub(p[2], p[0]));
        auto uv = face.uvs.value();
        auto material = face.material.value();
        if (auto it = finishes.find(material); it != finishes.end()) {
            auto& finish = it->second;
            finish.used = true;
            for (int k = 0; k < 3; ++k) uv[k] = finish.map(p[k], normal, uv[k]);
            double det =
                (uv[1].x - uv[0].x) * (uv[2].y - uv[0].y) - (uv[2].x - uv[0].x) * (uv[1].y - uv[0].y);
            check(std::isfinite(det) && std::abs(det) > 1e-12, "collapsed UVs on " + material);
            material = finish.material;
        }
        auto corner = [&](int k) { return core::MeshCorner{p[k], uv[k], face.normals->at(k)}; };
        out.add_triangle(material, normal, corner(0), corner(1), corner(2));
    }
    for (auto& [slot, f] : finishes) check(f.used, "unused finish " + slot);
    check(out.vertex_count() <= core::kMaxMeshVertices, "oversized model after UV splits");
    return out;
}
} // namespace btk::route::detail
