#include "btk/verify/models.hpp"
#include "btk/core/json_util.hpp"
#include <algorithm>
#include <cmath>
#include <map>
#include <set>

namespace btk::verify {
namespace {
using Point = std::array<long long, 3>;
using Edge = std::pair<Point, Point>;
struct Shape {
    size_t triangles = 0, invalid = 0, degenerate = 0, duplicates = 0, boundary = 0, inconsistent = 0,
           branching = 0;
    size_t flat_uv = 0, textured = 0;
    double area = 0;
    core::Vec3d lo{}, hi{};
    bool solid = false, planar = true;
};
Shape measure(const core::PackedGeometry& mesh) {
    Shape s;
    s.triangles = mesh.triangle_count();
    std::map<Edge, std::pair<int, int>> edges;
    std::set<std::array<Point, 3>> faces;
    core::Vec3d normal{}, origin{};
    bool planar = true;
    const bool uv = mesh.uvs.size() == s.triangles * 6;
    if (mesh.positions.size() % 9 || (!mesh.uvs.empty() && !uv)) ++s.invalid;
    for (size_t i = 0; i < s.triangles; ++i) {
        std::array<Point, 3> face;
        core::Vec3d points[3];
        bool valid = true;
        for (int j = 0; j < 3; ++j) {
            auto p = mesh.positions.data() + 9 * i + 3 * j;
            points[j] = {p[0], p[1], p[2]};
            if (!(v_len(points[j]) < 1e9)) {
                valid = false;
                break;
            }
            for (int k = 0; k < 3; ++k)
                face[j][k] = std::llround(double(p[k]) * 10000);
        }
        if (!valid) {
            ++s.invalid;
            continue;
        }
        auto cross = v_cross(v_sub(points[1], points[0]), v_sub(points[2], points[0]));
        if (v_len(cross) < 1e-8) {
            ++s.degenerate;
            continue;
        }
        if (!s.area) {
            s.lo = s.hi = origin = points[0];
            normal = v_unit(cross);
        }
        s.area += v_len(cross) * .5;
        for (int j = 0; j < 3; ++j) {
            auto p = points[j];
            if (std::abs(v_dot(v_sub(p, origin), normal)) > 1e-3) planar = false;
            s.lo = {std::min(s.lo.x, p.x), std::min(s.lo.y, p.y), std::min(s.lo.z, p.z)};
            s.hi = {std::max(s.hi.x, p.x), std::max(s.hi.y, p.y), std::max(s.hi.z, p.z)};
            auto a = face[j], b = face[(j + 1) % 3];
            if (a == b) continue;
            auto& [count, balance] = edges[std::minmax(a, b)];
            ++count;
            balance += a < b ? 1 : -1;
        }
        std::sort(face.begin(), face.end());
        if (!faces.insert(face).second) ++s.duplicates;
        if (uv) {
            auto p = mesh.uvs.data() + 6 * i;
            double a = (double(p[2]) - p[0]) * (double(p[5]) - p[1]) -
                       (double(p[4]) - p[0]) * (double(p[3]) - p[1]);
            if (!std::isfinite(a))
                ++s.invalid;
            else if (std::abs(a) < 1e-10)
                ++s.flat_uv;
            else
                ++s.textured;
        }
    }
    for (auto& [edge, val] : edges) {
        auto [count, balance] = val;
        if (count == 1)
            ++s.boundary;
        else if (count > 2)
            ++s.branching;
        else if (balance)
            ++s.inconsistent;
    }
    s.planar = planar;
    s.solid = !planar && !s.boundary && !s.branching && !s.inconsistent;
    return s;
}
} // namespace
ModelReport inspect_models(const std::vector<extract::SceneObject>& scene,
                           const std::vector<extract::SceneObject>* reference) {
    ModelReport result;
    core::JsonMutDoc doc;
    auto d = doc.get();
    auto root = yyjson_mut_obj(d);
    yyjson_mut_doc_set_root(d, root);
    auto findings = yyjson_mut_obj_add_arr(d, root, "findings");
    using Index = std::map<std::string, std::vector<const extract::SceneObject*>>;
    Index before, after;
    if (reference)
        for (auto& o : *reference)
            if (o.visible && !o.packed.empty()) before[o.name].push_back(&o);
    for (auto& o : scene)
        if (o.visible && !o.packed.empty()) after[o.name].push_back(&o);
    std::map<const extract::SceneObject*, Shape> measures;
    using Signature = std::array<size_t, 8>;
    auto signature = [](const Shape& s) -> Signature {
        return {s.triangles,    s.degenerate, s.duplicates, s.boundary,
                s.inconsistent, s.branching,  s.flat_uv,    s.textured};
    };
    // Repeated numbered instances commonly share intentional seams and UV singularities.
    auto family = [](std::string name) {
        auto k = name.find_last_not_of("0123456789");
        if (k != std::string::npos && k + 1 < name.size()) name.resize(k + 1);
        return name;
    };
    std::map<std::string, std::map<Signature, size_t>> families;
    for (auto& [name, objects] : after)
        for (auto obj : objects) {
            auto& shape = measures[obj];
            shape = measure(obj->packed);
            ++families[family(name)][signature(shape)];
        }
    size_t shared = 0;
    auto issue = [&](const extract::SceneObject& object, const char* kind, bool failed, size_t count) {
        if (!count) return;
        if (failed)
            ++result.failures;
        else
            ++result.suspects;
        auto v = yyjson_mut_arr_add_obj(d, findings);
        // The native reader can return byte strings from legacy CK files.
        // Preserve their exact identity without relaxing the writer for the rest of the report.
        auto label = yyjson_mut_strncpy(d, object.name.data(), object.name.size());
        yyjson_write_err error{};
        auto encoded = yyjson_mut_val_write_opts(label, 0, nullptr, nullptr, &error);
        if (encoded) {
            std::free(encoded);
            yyjson_mut_obj_add_val(d, v, "object", label);
        } else if (error.code == YYJSON_WRITE_ERROR_INVALID_STRING) {
            constexpr char hex[] = "0123456789abcdef";
            std::string bytes;
            for (unsigned char c : object.name) {
                bytes += hex[c >> 4];
                bytes += hex[c & 15];
            }
            yyjson_mut_obj_add_strcpy(d, v, "object", ("bytes:" + bytes).c_str());
            yyjson_mut_obj_add_strcpy(d, v, "object_bytes_hex", bytes.c_str());
            yyjson_mut_obj_add_str(d, v, "encoding_error", "object");
        } else {
            throw std::runtime_error("Cannot serialize model finding object name");
        }
        yyjson_mut_obj_add_str(d, v, "kind", kind);
        yyjson_mut_obj_add_str(d, v, "severity", failed ? "failed" : "review");
        yyjson_mut_obj_add_uint(d, v, "count", count);
        auto pos = yyjson_mut_obj_add_arr(d, v, "position");
        auto center = v_lerp(object.packed.bbox_min, object.packed.bbox_max, .5);
        for (double x : {center.x, center.y, center.z}) {
            if (std::isfinite(x))
                yyjson_mut_arr_add_real(d, pos, x);
            else
                yyjson_mut_arr_add_null(d, pos);
        }
    };
    size_t matched = 0;
    for (auto& [name, objects] : before) {
        auto n = after[name].size();
        if (!n)
            issue(*objects.front(), "missing_or_hidden", true, objects.size());
        else if (objects.size() != 1 || n != 1)
            issue(*objects.front(), "ambiguous_name", false, n);
    }
    for (auto& [name, objects] : after)
        for (auto obj : objects) {
            ++result.scanned;
            auto s = measures.at(obj);
            auto ref = before.find(name);
            bool paired = ref != before.end() && ref->second.size() == 1 && objects.size() == 1;
            auto r = paired ? measure(ref->second.front()->packed) : Shape{};
            if (paired) ++matched;
            auto& peers = families.at(family(name));
            bool common = peers.at(signature(s)) >= 4;
            if (!paired && !common) {
                for (auto& [key, count] : peers)
                    if (count >= 4 && s.triangles < key[0] && s.boundary > key[3]) {
                        issue(*obj, "incomplete_instance", false, key[0] - s.triangles);
                        break;
                    }
            }
            auto center = v_lerp(obj->packed.bbox_min, obj->packed.bbox_max, .5);
            if (!std::isfinite(center.x) || !std::isfinite(center.y) || !std::isfinite(center.z))
                issue(*obj, "invalid_bounds", true, 1);
            issue(*obj, "invalid_data", true, s.invalid);
            if (!s.area) issue(*obj, "degenerate_faces", true, s.degenerate);
            if (paired ? signature(s) != signature(r) : !common) {
                if (s.area) issue(*obj, "degenerate_faces", false, s.degenerate);
                issue(*obj, "duplicate_faces", false, s.duplicates);
                issue(*obj, "nonmanifold_edges", false, s.branching);
                issue(*obj, "winding_conflict", false, s.inconsistent);
                // A small hole in an otherwise paired shell. Open strips and single-sided planes are
                // common.
                if (!s.planar && s.boundary >= 3 &&
                    s.boundary <= std::clamp<size_t>(s.triangles / 8, 4, 32) && !s.branching &&
                    !s.duplicates && !s.inconsistent && s.triangles >= 8)
                    issue(*obj, "possible_open_shell", false, s.boundary);
                if (s.textured && s.flat_uv && s.flat_uv * 10 < s.triangles)
                    issue(*obj, "local_uv_collapse", false, s.flat_uv);
            } else
                ++shared;
            if (!paired) continue;
            if (r.solid && s.boundary) issue(*obj, "opened_solid", true, s.boundary);
            if (r.triangles > s.triangles && s.area < .95 * r.area)
                issue(*obj, "lost_surface", true, r.triangles - s.triangles);
            auto a = v_sub(r.hi, r.lo), b = v_sub(s.hi, s.lo);
            if (s.area < r.area * .85 && (b.x < a.x * .8 || b.y < a.y * .8 || b.z < a.z * .8))
                issue(*obj, "truncated_extent", true, 1);
            if (s.triangles == r.triangles && s.textured < r.textured)
                issue(*obj, "lost_uv_mapping", true, r.textured - s.textured);
        }
    result.status = result.failures                              ? "failed"
                    : !result.scanned || (reference && !matched) ? "unavailable"
                    : result.suspects                            ? "review"
                                                                 : "passed";
    yyjson_mut_obj_add_strcpy(d, root, "status", result.status.c_str());
    yyjson_mut_obj_add_uint(d, root, "visible_meshes", result.scanned);
    yyjson_mut_obj_add_uint(d, root, "baseline_or_repeated_topology", shared);
    yyjson_mut_obj_add_uint(d, root, "matched_reference_meshes", matched);
    yyjson_mut_obj_add_uint(d, root, "failures", result.failures);
    yyjson_mut_obj_add_uint(d, root, "suspects", result.suspects);
    result.json = doc.dump(YYJSON_WRITE_PRETTY);
    return result;
}
} // namespace btk::verify
