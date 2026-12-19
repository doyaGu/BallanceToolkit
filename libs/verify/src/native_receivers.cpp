#include "native_capture.hpp"
#include "face_distance.hpp"
#include "sightline.hpp"
#include "btk/core/shadow.hpp"
namespace btk::verify {
using namespace capture;
namespace {
using core::Mat4d;
using core::ShadowTri3;
using core::Vec3d;
using extract::SceneObject;
struct Sample {
    bool scanned = false;
    std::set<std::string> channels;
};
struct Events {
    std::map<int, Sample> samples;
    std::multimap<int, std::pair<std::string, bool>> changes;
    int last = 0, rendered = 0, observed = 0;
    explicit Events(const fs::path& path) {
        std::ifstream in(path);
        std::string line;
        constexpr std::string_view tag = "[ToolkitProbe] ";
        while (std::getline(in, line)) {
            auto p = line.find(tag);
            if (p == line.npos) continue;
            std::istringstream row(line.substr(p + tag.size()));
            std::string kind, name, enabled, fixed;
            int frame, id;
            if (!(row >> kind >> frame)) continue;
            if (kind == "receivers") {
                auto& sample = samples[frame];
                require(!sample.scanned && bool(row >> id) && id >= 0, "ambiguous receiver scan");
                sample.scanned = true;
            } else if (kind == "receiver") {
                std::getline(row >> std::ws, name);
                if (name.ends_with('\r')) name.pop_back();
                samples[frame].channels.insert(name);
            } else if (kind == "physicalize" || kind == "unphysicalize") {
                if (!(row >> id)) continue;
                if (kind == "physicalize" && !(row >> enabled >> fixed)) continue;
                std::getline(row >> std::ws, name);
                if (name.ends_with('\r')) name.pop_back();
                changes.emplace(frame, std::pair{name, enabled == "true"});
            } else if (kind == "replay-end") {
                require(!last && bool(row >> rendered >> observed), "invalid replay end");
                last = frame;
            }
        }
    }
};
Vec3d center(const Mat4d& m) { return {m[12], m[13], m[14]}; }
Vec3d moved(Vec3d p, const Mat4d& rest, const Mat4d& live) {
    auto a = core::turn_vec(rest, {1, 0, 0}), b = core::turn_vec(rest, {0, 1, 0}),
         c = core::turn_vec(rest, {0, 0, 1});
    auto det = v_dot(a, v_cross(b, c));
    require(std::abs(det) > 1e-10, "singular mesh transform");
    auto d = v_sub(p, center(rest));
    return core::place_point(live, {v_dot(d, v_cross(b, c)) / det, v_dot(d, v_cross(c, a)) / det,
                                    v_dot(d, v_cross(a, b)) / det});
}
bool matches(V arr, const Mat4d& m) {
    if (yyjson_arr_size(arr) != 16) return false;
    for (size_t i = 0; i < 16; ++i) {
        auto v = yyjson_arr_get(arr, i);
        if (!yyjson_is_num(v) || std::abs(yyjson_get_num(v) - m[i]) > 1e-5 * std::max(1., std::abs(m[i])))
            return false;
    }
    return true;
}
struct Surface {
    const SceneObject* object = nullptr;
    size_t face = 0;
    double y = -1e30, distance = 1e30;
    std::string material() const {
        auto& g = object->packed;
        if (face < g.tri_material_id.size()) {
            auto it = g.material_names_by_id.find(g.tri_material_id[face]);
            if (it != g.material_names_by_id.end()) return it->second;
        }
        if (face < g.tri_material_slot.size()) return "slot_" + std::to_string(g.tri_material_slot[face]);
        return "unknown";
    }
};
// Test the renderer's view of the receiver, including moving gates. A blocked
// ray explains an inconclusive differential, but cannot prove a visible shadow.
std::string blocker(const std::vector<SceneObject>& scene, const Poses& poses, V view, Vec3d point,
                    const SceneObject* receiver) {
    if (yyjson_arr_size(view) != 16) return {};
    Mat4d m;
    for (size_t i = 0; i < 16; ++i)
        m[i] = yyjson_get_num(yyjson_arr_get(view, i));
    auto eye = moved({}, m, core::kIdentityMat4d);
    auto delta = v_sub(point, eye);
    double best = v_len(delta) - .08;
    if (best <= 0) return {};
    auto dir = v_unit(delta);
    Vec3d inv;
    for (int i = 0; i < 3; ++i)
        inv[i] = std::abs(dir[i]) < 1e-12 ? 1e30 : 1. / dir[i];
    std::string result;
    for (auto& o : scene) {
        if (!o.visible || o.packed.empty() || &o == receiver) continue;
        auto pose = poses.find(o.name);
        if (pose == poses.end() &&
            !detail::ray_aabb_hit(eye, inv, best, o.packed.bbox_min, o.packed.bbox_max))
            continue;
        for (size_t i = 0; i < o.triangle_count(); ++i) {
            ShadowTri3 tri;
            for (size_t j = 0; j < 3; ++j) {
                auto p = o.packed.positions.data() + 9 * i + 3 * j;
                tri[j] = {p[0], p[1], p[2]};
                if (pose != poses.end()) tri[j] = moved(tri[j], o.bind, pose->second);
            }
            double t;
            if (detail::ray_tri_hit(eye, dir, tri[0], tri[1], tri[2], .5, best, t)) {
                best = t;
                result = o.name;
            }
        }
    }
    return result;
}
struct Contact {
    Surface visible, physical, rail, receiver;
    bool finish = false, ambiguous = false;
};
Contact beneath(const std::vector<SceneObject>& scene, Vec3d ball, const Poses& poses,
                const std::map<std::string, bool>& enabled, const Sample& scan) {
    Contact result;
    for (auto& o : scene) {
        auto& geom = o.packed;
        auto live = poses.find(o.name);
        bool track = live != poses.end();
        if (o.has_group("PE_Levelende") && v_dist(ball, o.at) < 6) result.finish = true;
        if (geom.empty()) continue;
        if (!track && (ball.x < geom.bbox_min.x - 2.15 || ball.x > geom.bbox_max.x + 2.15 ||
                       ball.z < geom.bbox_min.z - 2.15 || ball.z > geom.bbox_max.z + 2.15 ||
                       ball.y < geom.bbox_min.y))
            continue;
        bool rail = o.has_group("Phys_FloorRails");
        bool physical = enabled.contains(o.name) ? enabled.at(o.name) : o.has_group("Phys_Floors") || rail;
        for (size_t i = 0; i < geom.triangle_count(); ++i) {
            ShadowTri3 f;
            for (int j = 0; j < 3; ++j) {
                auto pt = geom.positions.data() + i * 9 + 3 * j;
                f[j] = {pt[0], pt[1], pt[2]};
                if (track) f[j] = moved(f[j], o.bind, live->second);
            }
            auto normal = v_cross(v_sub(f[1], f[0]), v_sub(f[2], f[0]));
            if (normal.y <= 1e-9) continue;
            Vec3d nearest;
            double distance = detail::face_distance(ball, f, &nearest);
            if (physical && distance <= 2.15 && v_dot(v_sub(ball, f[0]), normal) >= 0) {
                auto& support = rail ? result.rail : result.physical;
                if (nearest.y < ball.y && distance < support.distance)
                    support = {&o, i, nearest.y, distance};
            }
            if (!o.visible) continue;
            bool inside = true;
            for (int k = 0; k < 3; ++k)
                if (v_cross(v_sub(f[(k + 1) % 3], f[k]), v_sub(ball, f[k])).y < -1e-6) inside = false;
            if (!inside) continue;
            double y = core::tri_y_at(f, ball.x, ball.z);
            if (y > ball.y) continue;
            if (scan.scanned && scan.channels.contains(o.name + " TT_SimpleShadow Material") &&
                y > result.receiver.y)
                result.receiver = {&o, i, y, distance};
            auto& visible = result.visible;
            if (y > visible.y + 1e-5) {
                visible = {&o, i, y, distance};
                result.ambiguous = false;
            } else if (std::abs(y - visible.y) <= 1e-5 && visible.object != &o)
                result.ambiguous = true;
        }
    }
    return result;
}
struct Range {
    int first, last;
    std::string kind;
};
void mark(std::vector<Range>& ranges, int tick, std::string kind) {
    if (!ranges.empty() && ranges.back().kind == kind && ranges.back().last + 1 == tick)
        ranges.back().last = tick;
    else
        ranges.push_back({tick, tick, kind});
}
} // namespace
NativeReport verify_receivers(const std::vector<extract::SceneObject>& scene, const std::string& digest,
                              const fs::path& dir, V branches) {
    auto data = core::JsonDoc::parse_file(dir / "playback.json"),
         manifest = core::JsonDoc::parse_file(dir / "frames.json");
    auto obj = data.root();
    require(core::json_str(obj, "platform") == "Ballanced + BML+" &&
                core::json_str(obj, "map_sha256") == digest &&
                core::json_str(manifest.root(), "map_sha256") == digest,
            "wrong game or level");
    require(core::json_str(obj, "shadow_control").value_or("normal") == "normal",
            "a shadow-off control cannot prove receiver coverage");
    auto movie = prepare_playback(dir / "movie.json", digest);
    Events events(dir / "replay.log");
    Report r;
    auto mode = std::string(core::json_str(obj, "playback").value_or("unknown"));
    r.str(r.root, "mode", mode);
    r.str(r.root, "tape_sha256", core::sha256_text(movie.tape));
    yyjson_mut_obj_add_bool(r.d, r.root, "inputs_match",
                            core::json_bool(obj, "inputs_match").value_or(false));
    if (mode == "keys")
        require(core::json_str(obj, "tape_sha256") == core::sha256_text(movie.tape), "changed input movie");
    r.str(r.root, "map_sha256", digest);
    r.str(r.root, "evidence", "visible mesh under ball + native material channel, no pixel differential");
    int ticks = movie.last - movie.first + 1;
    r.num(r.root, "logical", ticks);
    yyjson_mut_obj_add_bool(r.d, r.root, "native_finish",
                            core::json_bool(obj, "native_finish").value_or(false));
    r.num(r.root, "first", movie.first);
    r.num(r.root, "last", movie.last);
    r.num(r.root, "rendered", events.rendered);
    require(events.last == movie.last && events.observed == ticks &&
                core::json_int(obj, "rendered") == events.rendered &&
                core::json_int(obj, "observed") == ticks,
            "incomplete replay");
    std::map<int, V> frames;
    size_t i, n;
    V item, key;
    yyjson_arr_foreach(yyjson_obj_get(manifest.root(), "frames"), i, n, item) {
        auto f = core::json_int(item, "frame").value_or(-1);
        require(f >= movie.first && f <= movie.last && frames.emplace(f, item).second,
                "duplicate or out-of-range frame");
    }
    r.num(r.root, "captured", frames.size());
    std::vector<Range> ranges;
    std::vector<std::string> visited;
    Motion motion(dir);
    auto rows = yyjson_mut_obj_add_arr(r.d, r.root, "frames");
    int missing = 0, unknown = 0, channels = 0, overlays = 0;
    std::map<std::string, bool> enabled;
    auto change = events.changes.begin();
    for (int f = movie.first; f <= movie.last; ++f) {
        while (change != events.changes.end() && change->first <= f) {
            auto& [name, value] = change->second;
            enabled[name] = value;
            ++change;
        }
        auto poses = motion.read(f);
        auto row = yyjson_mut_arr_add_obj(r.d, rows);
        r.num(row, "frame", f);
        auto gap = [&](std::string kind) {
            ++unknown;
            r.str(row, "kind", kind);
            mark(ranges, f, kind);
        };
        if (!frames.contains(f)) {
            gap("uncaptured");
            continue;
        }
        auto frame = frames.at(f);
        auto path = dir / ("frame-" + std::to_string(f) + ".png");
        if (!fs::is_regular_file(path) || core::json_str(frame, "sha256") != core::sha256_file(path)) {
            gap("image_mismatch");
            continue;
        }
        auto material = std::string(core::json_str(frame, "material").value_or(""));
        bool sync = player(material) && poses.contains(material) &&
                    matches(yyjson_obj_get(frame, "ball"), poses.at(material));
        for (auto& [name, m] : poses)
            if (!player(name) && !matches(yyjson_obj_get(yyjson_obj_get(frame, "bodies"), name.c_str()), m))
                sync = false;
        if (!sync) {
            gap("pose_mismatch");
            continue;
        }
        auto ball = center(poses.at(material));
        r.str(row, "ball", material);
        auto xyz = yyjson_mut_obj_add_arr(r.d, row, "position");
        for (auto v : {ball.x, ball.y, ball.z})
            yyjson_mut_arr_add_real(r.d, xyz, v);
        auto result = beneath(scene, ball, poses, enabled, events.samples[f]);
        // The vertical ray can miss a rim touched by the underside of the sphere.
        // Only admit an actual visible contact, never a hidden collision proxy.
        auto& bearing = result.physical;
        bool rim = bearing.object && bearing.object->visible && bearing.distance >= 1.85 &&
                   (!result.visible.object || result.visible.distance > 2.15);
        if (rim) {
            result.visible = bearing;
            result.ambiguous = false;
            if (events.samples[f].channels.contains(bearing.object->name + " TT_SimpleShadow Material"))
                result.receiver = bearing;
            yyjson_mut_obj_add_bool(r.d, row, "edge_contact", true);
        }
        auto& top = result.visible;
        auto& scan = events.samples[f];
        bool channel = false;
        if (top.object) {
            auto& name = top.object->name;
            r.str(row, "surface", name);
            r.str(row, "material", top.material());
            r.num(row, "face", top.face);
            yyjson_mut_obj_add_real(r.d, row, "y", top.y);
            yyjson_mut_obj_add_bool(r.d, row, "shadow_group", top.object->has_group("Shadow"));
            channel = scan.channels.contains(name + " TT_SimpleShadow Material");
            if (scan.scanned) yyjson_mut_obj_add_bool(r.d, row, "shadow_channel", channel);
        }
        auto& support = result.physical;
        if (support.object) r.str(row, "support", support.object->name);
        auto& backing = result.receiver;
        if (backing.object) {
            auto obstruction = blocker(scene, poses, yyjson_obj_get(frame, "view"),
                                       {ball.x, backing.y, ball.z}, backing.object);
            if (!obstruction.empty()) r.str(row, "sightline_blocker", obstruction);
            r.str(row, "receiver", backing.object->name);
            r.str(row, "receiver_material", backing.material());
            r.num(row, "receiver_face", backing.face);
            yyjson_mut_obj_add_real(r.d, row, "receiver_y", backing.y);
        }
        std::string kind;
        if (result.rail.object && result.rail.distance < support.distance) {
            kind = "rail";
            r.str(row, "rail", result.rail.object->name);
        } else if (!support.object && result.finish)
            kind = "finish";
        else if (!support.object &&
                 (!top.object || top.distance > 2.15 || (backing.object && backing.distance > 2.15)))
            kind = "airborne";
        else if (!top.object || top.distance > 2.15) {
            gap("no_visible_support");
            continue;
        } else if (!support.object) {
            gap("unconfirmed_support");
            continue;
        } else if (result.ambiguous) {
            gap("coplanar_surfaces");
            continue;
        } else if (!scan.scanned) {
            gap("missing_scan");
            continue;
        } else if (!channel && backing.object && backing.distance <= 2.15 &&
                   (support.object == backing.object || top.y - backing.y < .15)) {
            kind = "overlay";
            ++overlays;
            mark(ranges, f, kind);
        } else if (!channel) {
            kind = "missing_channel";
            ++missing;
            mark(ranges, f, kind);
        } else {
            kind = "receiver";
            ++channels;
        }
        r.str(row, "kind", kind);
        if (kind == "receiver" || kind == "rail" || kind == "overlay") {
            auto& name = kind == "rail" ? result.rail.object->name : backing.object->name;
            if (visited.empty() || visited.back() != name) visited.push_back(name);
        }
    }
    motion.end();
    r.num(r.root, "receiver_frames", channels);
    r.num(r.root, "missing_channel", missing);
    r.num(r.root, "uncovered", unknown);
    r.num(r.root, "overlay_review", overlays);
    auto gaps = yyjson_mut_obj_add_arr(r.d, r.root, "intervals");
    for (auto& range : ranges) {
        auto o = yyjson_mut_arr_add_obj(r.d, gaps);
        r.str(o, "kind", range.kind);
        r.num(o, "first", range.first);
        r.num(o, "last", range.last);
    }
    auto unknownBranches = yyjson_mut_obj_add_arr(r.d, r.root, "unverified_branches");
    auto seen = yyjson_mut_obj_add_arr(r.d, r.root, "observed_branches");
    require(!branches || yyjson_is_obj(branches), "branches must map IDs to ordered surfaces");
    yyjson_obj_foreach(branches, i, n, key, item) {
        require(yyjson_arr_size(item) > 0 && yyjson_get_len(key) > 0, "empty branch");
        size_t j, m;
        V label;
        auto it = visited.begin();
        yyjson_arr_foreach(item, j, m, label) {
            require(yyjson_is_str(label) && yyjson_get_len(label) > 0, "invalid branch surface");
            it = std::find(it, visited.end(), yyjson_get_str(label));
            if (it != visited.end())
                ++it;
            else
                break;
        }
        yyjson_mut_arr_add_strcpy(r.d, j == m ? seen : unknownBranches, yyjson_get_str(key));
    }
    bool review = overlays || unknown || mode != "keys" || core::json_bool(obj, "inputs_match") != true ||
                  yyjson_mut_arr_size(unknownBranches) || events.rendered != ticks || !channels;
    return r.finish(missing ? "failed" : review ? "review" : "passed");
}
} // namespace btk::verify
