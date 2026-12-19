#include "btk/verify/models.hpp"
#include "btk/core/json_util.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <map>
#include <optional>
#include <set>
#include <sstream>

namespace btk::verify {
namespace {
using core::Mat4d;
using core::Vec3d;
using Face = std::array<Vec3d, 3>;
using Axes = std::array<Vec3d, 3>;
struct Pose {
    int id;
    Vec3d center;
    Axes axes;
};
Pose decode(const Mat4d& m, int id) {
    return {id, {m[12], m[13], m[14]}, {{{m[0], m[1], m[2]}, {m[4], m[5], m[6]}, {m[8], m[9], m[10]}}}};
}
bool rigid(const Axes& m) {
    for (auto v : m)
        if (std::abs(v_len(v) - 1.) > .001) return false;
    return v_dist(v_cross(m[0], m[1]), m[2]) < .001 && std::abs(v_dot(m[0], m[1])) < .001;
}
Vec3d local(const Axes& a, Vec3d p) { return {v_dot(p, a[0]), v_dot(p, a[1]), v_dot(p, a[2])}; }
double distance(Vec3d p, const Face& f) {
    auto n = v_cross(v_sub(f[1], f[0]), v_sub(f[2], f[0]));
    bool inside = v_len(n) > 1e-10;
    double best = 1e20;
    for (int i = 0; i < 3; ++i) {
        auto e = v_sub(f[(i + 1) % 3], f[i]), r = v_sub(p, f[i]);
        if (v_dot(v_cross(e, r), n) < 0) inside = false;
        auto t = std::clamp(v_dot(r, e) / std::max(1e-18, v_dot(e, e)), 0., 1.);
        best = std::min(best, v_dist(r, v_scale(e, t)));
    }
    return inside ? std::abs(v_dot(v_sub(p, f[0]), v_unit(n))) : best;
}

struct Body {
    std::vector<Face> faces;
    double reach = 0;
    size_t checked = 0, skipped = 0, moved = 0;
    double peak = 0, when = 0;
    int face = -1;
    bool unresolved = false, gap = false, approached = false;
    int previous = 0, first = 0;
    std::set<int> ids;
    Pose actor{}, ball{};
    void init(const extract::SceneObject& o) {
        auto rest = decode(o.bind, 0);
        if (!rigid(rest.axes)) return;
        auto& xyz = o.packed.positions;
        for (size_t i = 0; i + 8 < xyz.size(); i += 9) {
            Face f;
            for (int j = 0; j < 3; ++j) {
                auto p = xyz.data() + i + 3 * j;
                f[j] = local(rest.axes, v_sub({p[0], p[1], p[2]}, rest.center));
                reach = std::max(reach, v_len(f[j]));
            }
            faces.push_back(f);
        }
    }
    void sweep(int frame, const Pose& a, const Pose& b, double radius, double allowance) {
        if (faces.empty() || actor.id != a.id || ball.id != b.id || !rigid(a.axes) || !rigid(actor.axes)) {
            ++skipped;
            return;
        }
        Vec3d axis{};
        double trace = 0;
        for (int j = 0; j < 3; ++j) {
            axis = v_add(axis, v_cross(actor.axes[j], a.axes[j]));
            trace += v_dot(actor.axes[j], a.axes[j]);
        }
        double angle = std::atan2(v_len(axis), trace - 1.);
        axis = v_unit(axis);
        auto p = v_sub(ball.center, actor.center), q = v_sub(b.center, a.center);
        double linear = v_dist(p, q);
        if (angle > 3.14159 || linear > 40) {
            ++skipped;
            return;
        }
        const bool far = v_len(p) > reach + 2 * radius + linear;
        // Inverse shortest-arc rigid interpolation. Bound the maximum distance
        // from an unsampled instant to the nearest sample by half a substep.
        double travel = linear + angle * std::max(v_len(p), v_len(q));
        if (!far && travel > 200) {
            ++skipped;
            return;
        }
        ++checked;
        if (angle > 1e-5 || v_dist(a.center, actor.center) > 1e-5) ++moved;
        if (far) return;
        int steps = std::max(1, int(std::ceil(travel / .04)));
        double bound = travel / (2 * steps);
        double deepest = -1e20;
        for (int k = 0; k <= steps; ++k) {
            double t = double(k) / steps, c = std::cos(angle * t), s = std::sin(angle * t);
            auto v = v_lerp(p, q, t);
            auto pos = local(actor.axes, v_add(v_sub(v_scale(v, c), v_scale(v_cross(axis, v), s)),
                                               v_scale(axis, v_dot(axis, v) * (1 - c))));
            for (size_t j = 0; j < faces.size(); ++j) {
                double depth = radius - distance(pos, faces[j]);
                deepest = std::max(deepest, depth);
                if (depth > peak) {
                    peak = depth;
                    when = frame - 1 + t;
                    face = int(j);
                }
            }
        }
        if (deepest >= -radius) approached = true;
        if (deepest <= allowance && deepest + bound > allowance) unresolved = true;
    }
};
} // namespace
ModelReport inspect_penetration(const std::vector<extract::SceneObject>& scene,
                                const std::filesystem::path& csv, const std::vector<std::string>& names,
                                double radius, double allowance) {
    if (!(radius > 0 && radius <= 100 && allowance >= 0 && allowance < radius))
        throw std::invalid_argument("invalid contact tolerance");
    std::ifstream in(csv);
    std::string line;
    if (!std::getline(in, line) || !line.starts_with("frame,id,name,m0,"))
        throw std::invalid_argument("invalid motion CSV");
    std::map<std::string, const extract::SceneObject*> objects;
    for (auto& o : scene)
        if (!o.packed.empty() && !objects.emplace(o.name, &o).second) objects[o.name] = nullptr;
    std::map<std::string, Body> bodies;
    std::set<std::string> filter(names.begin(), names.end());
    auto ensure = [&](const std::string& name) -> Body& {
        auto [it, fresh] = bodies.try_emplace(name);
        if (fresh && objects.contains(name) && objects.at(name)) it->second.init(*objects.at(name));
        return it->second;
    };
    for (auto& name : filter)
        ensure(name);
    int frame = -1, first_player = 0, last_player = 0;
    std::optional<Pose> player;
    std::map<std::string, Pose> actors;
    auto flush = [&] {
        if (player) {
            if (!first_player) first_player = frame;
            last_player = frame;
            for (auto& [name, actor] : actors) {
                auto& body = ensure(name);
                if (!body.first) body.first = frame;
                body.ids.insert(actor.id);
                if (body.previous && body.previous == frame - 1)
                    body.sweep(frame, actor, *player, radius, allowance);
                else if (body.previous)
                    body.gap = true;
                body.previous = frame;
                body.actor = actor;
                body.ball = *player;
            }
        }
        player.reset();
        actors.clear();
    };
    while (std::getline(in, line)) {
        int f, id;
        char sep;
        std::string name;
        std::istringstream row(line);
        if (!(row >> f >> sep) || sep != ',' || !(row >> id >> sep) || sep != ',' ||
            !(row >> std::quoted(name)) || f < frame || f < 1 || id < 1)
            throw std::invalid_argument("invalid motion record");
        if (f != frame) {
            flush();
            frame = f;
        }
        bool is_player = name == "Ball_Wood" || name == "Ball_Paper" || name == "Ball_Stone";
        if (!is_player && !(filter.empty() ? objects.contains(name) : filter.contains(name))) continue;
        Mat4d m;
        for (auto& x : m)
            if (!(row >> sep >> x) || sep != ',' || !std::isfinite(x) || std::abs(x) > 1e8)
                throw std::invalid_argument("invalid motion matrix");
        if (is_player) {
            if (player) throw std::invalid_argument("ambiguous player frame");
            player = decode(m, id);
        } else if (!actors.emplace(name, decode(m, id)).second)
            throw std::invalid_argument("ambiguous actor " + name);
    }
    flush();
    // The BML+ callback carries the most recently completed sample number.
    // Keep this evidence distinct from the geometric test and from IVP contacts.
    std::ifstream events(csv.parent_path() / "replay.log");
    std::map<std::pair<std::string, int>, int> enabled;
    const bool native = events.is_open() && csv.filename() == "motion.csv";
    while (native && std::getline(events, line)) {
        constexpr std::string_view marker = "[ToolkitProbe] physicalize ";
        auto pos = line.find(marker);
        if (pos == line.npos) continue;
        std::istringstream data(line.substr(pos + marker.size()));
        int tick, id;
        std::string collision, fixed, name;
        if (data >> tick >> id >> collision >> fixed && collision == "true" && tick >= 0 &&
            std::getline(data >> std::ws, name)) {
            if (!name.empty() && name.back() == '\r') name.pop_back();
            enabled.try_emplace(std::pair{name, id}, tick);
        }
    }
    ModelReport result;
    core::JsonMutDoc doc;
    auto d = doc.get();
    auto root = yyjson_mut_obj(d);
    yyjson_mut_doc_set_root(d, root);
    yyjson_mut_obj_add_str(d, root, "evidence", "sphere_vs_recorded_surface");
    yyjson_mut_obj_add_real(d, root, "radius", radius);
    yyjson_mut_obj_add_real(d, root, "allowance", allowance);
    auto array = yyjson_mut_obj_add_arr(d, root, "bodies");
    for (auto& [name, b] : bodies) {
        result.scanned += b.checked;
        bool fail = b.peak > allowance;
        if (b.first != first_player || b.previous != last_player) b.gap = true;
        std::optional<int> attached;
        for (auto id : b.ids) {
            auto it = enabled.find({name, id});
            if (it != enabled.end() && it->second <= last_player && (!attached || it->second < *attached))
                attached = it->second;
        }
        bool review = b.gap || b.skipped || !b.checked || b.unresolved || !b.moved || !b.approached ||
                      (native && !attached);
        if (fail)
            ++result.failures;
        else if (review)
            ++result.suspects;
        auto o = yyjson_mut_arr_add_obj(d, array);
        yyjson_mut_obj_add_strcpy(d, o, "name", name.c_str());
        yyjson_mut_obj_add_str(d, o, "status",
                               fail         ? "failed"
                               : !b.checked ? "unavailable"
                               : review     ? "review"
                                            : "passed");
        yyjson_mut_obj_add_uint(d, o, "intervals", b.checked);
        yyjson_mut_obj_add_uint(d, o, "moving", b.moved);
        yyjson_mut_obj_add_uint(d, o, "skipped", b.skipped);
        yyjson_mut_obj_add_bool(d, o, "gaps", b.gap);
        if (native) {
            yyjson_mut_obj_add_bool(d, o, "collision_enable_observed", attached.has_value());
            if (attached) yyjson_mut_obj_add_int(d, o, "first_enable_event", *attached);
        }
        yyjson_mut_obj_add_bool(d, o, "within_two_radii", b.approached);
        yyjson_mut_obj_add_bool(d, o, "near_threshold", b.unresolved);
        if (b.checked) yyjson_mut_obj_add_real(d, o, "max_sampled_depth", b.peak);
        if (b.face >= 0) {
            yyjson_mut_obj_add_real(d, o, "frame", b.when);
            yyjson_mut_obj_add_int(d, o, "triangle", b.face);
        }
    }
    result.status = result.failures   ? "failed"
                    : !result.scanned ? "unavailable"
                    : result.suspects ? "review"
                                      : "passed";
    yyjson_mut_obj_add_strcpy(d, root, "status", result.status.c_str());
    result.json = doc.dump(YYJSON_WRITE_PRETTY);
    return result;
}
} // namespace btk::verify
