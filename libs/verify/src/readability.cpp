#include "btk/verify/readability.hpp"
#include "btk/verify/camera_occlusion.hpp"
#include "btk/core/project.hpp"
#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <stdexcept>
namespace btk::verify {
namespace {
using V = yyjson_val*;
using M = yyjson_mut_val*;
using P = core::Vec3d;
V get(V o, const char* k) { return yyjson_obj_get(o, k); }
void need(bool ok, const std::string& why) {
    if (!ok) throw std::invalid_argument("readability: " + why);
}
std::string text(V o, const char* k) {
    auto s = core::json_str(o, k);
    need(s && !s->empty(), std::string("missing ") + k);
    return std::string(*s);
}
int frame(V o, const char* k) {
    auto i = core::json_int(o, k);
    need(i && *i >= 0 && *i < 100000000, k);
    return int(*i);
}
template <class F> void each(V a, F f) {
    if (!a) return;
    need(yyjson_is_arr(a), "expected array");
    size_t i, n;
    V v;
    yyjson_arr_foreach(a, i, n, v) {
        need(yyjson_is_obj(v), "expected object");
        f(v);
    }
}
P xyz(V a) {
    need(yyjson_arr_size(a) == 3, "expected XYZ");
    auto coord = [&](int i) {
        auto x = yyjson_arr_get(a, i);
        need(yyjson_is_num(x) && std::isfinite(yyjson_get_num(x)), "invalid coordinate");
        return yyjson_get_num(x);
    };
    return {coord(0), coord(1), coord(2)};
}
struct Window {
    std::string id;
    int first, last;
    V target;
    int seen = -1;
    std::set<std::string> headings;
};
struct Beat {
    int first, touch, feedback, back, last;
    int observations = 0, understood = 0;
};
} // namespace
std::string analyze_readability(std::vector<extract::SceneObject> scene, V ports, V review,
                                std::vector<TraceRow> rows) {
    std::map<std::string, extract::SceneObject*> objects;
    for (auto& obj : scene)
        need(objects.emplace(obj.name, &obj).second, "ambiguous object " + obj.name);
    auto point = [&](V v) {
        if (!yyjson_is_str(v)) return xyz(v);
        std::string name = yyjson_get_str(v);
        if (auto p = get(ports, name.c_str())) return xyz(get(p, "at"));
        need(objects.contains(name), "unknown target " + name);
        return objects.at(name)->at;
    };
    bool authored = rows.empty();
    if (authored)
        each(get(review, "waypoints"), [&](V item) {
            TraceRow row;
            row.frame = frame(item, "frame");
            row.has_input = false;
            row.pos = v_add(point(get(item, "at")), {0, 2, 0});
            if (!rows.empty()) {
                auto prev = rows.back();
                need(row.frame > prev.frame && row.frame - rows.front().frame < 200000,
                     "unordered or excessive waypoint span");
                for (int f = prev.frame + 1; f < row.frame; ++f) {
                    auto middle = prev;
                    middle.frame = f;
                    middle.pos =
                        v_lerp(prev.pos, row.pos, double(f - prev.frame) / (row.frame - prev.frame));
                    rows.push_back(middle);
                }
            }
            rows.push_back(row);
        });
    need(rows.size() >= 2, "provide waypoints or a player trace");
    for (size_t i = 0; i < rows.size(); ++i) {
        need(rows[i].frame >= 0 && rows[i].frame < 100000000 && std::isfinite(v_len(rows[i].pos)),
             "invalid trace");
        if (i)
            need(rows[i].frame == rows[i - 1].frame + 1 && v_dist(rows[i].pos, rows[i - 1].pos) < 10,
                 "trace discontinuity; split at placements and respawns");
    }
    core::JsonMutDoc doc;
    auto d = doc.get();
    auto root = yyjson_mut_obj(d);
    yyjson_mut_doc_set_root(d, root);
    auto put = [&](M o, const char* key, const std::string& s) {
        yyjson_mut_obj_add_strcpy(d, o, key, s.c_str());
    };
    put(root, "path", authored ? "interpolated design waypoints" : "supplied player trace");
    put(root, "camera", "stock four-way estimate, not measured visibility");
    std::map<std::string, Beat> beats;
    std::vector<Window> windows;
    PacingOptions pace;
    pace.minimum_seconds = core::json_num(review, "straight_seconds").value_or(4);
    need(pace.minimum_seconds > 0, "straight_seconds must be positive");
    each(get(review, "beats"), [&](V b) {
        auto id = text(b, "id");
        Beat t{frame(b, "first"), frame(b, "touch"), frame(b, "feedback"), frame(b, "return"),
               frame(b, "last")};
        need(rows.front().frame <= t.first && t.first < t.touch && t.touch <= t.feedback &&
                 t.feedback < t.back && t.back <= t.last && t.last <= rows.back().frame,
             "duplicate or invalid beat " + id);
        if (auto trigger = get(b, "trigger")) {
            auto at = point(trigger);
            double radius = core::json_num(b, "reach").value_or(3.7);
            need(radius > 0 && std::isfinite(radius), "bad contact radius");
            int first = t.first;
            while (first <= t.touch && v_dist(rows[first - rows.front().frame].pos, at) > radius)
                ++first;
            need(first <= t.touch, "path does not touch trigger " + id);
            t.touch = first;
        }
        need(beats.emplace(id, t).second, "duplicate beat " + id);
        pace.events.emplace_back(t.touch, id);
        auto add = [&](const std::string& label, const char* key, int first, int last) {
            auto target = get(b, key);
            need(target, "missing target " + std::string(key));
            windows.push_back({id + "/" + label, first, last, target, -1, {}});
        };
        add("goal_before_contact", "goal", t.first, t.touch - 1);
        add("response_after_contact", "response", t.feedback, t.back - 1);
        add("landmark_outbound", "landmark", t.first, t.touch);
        add("landmark_on_return", "landmark", t.back, t.last);
    });
    need(!beats.empty(), "missing beats");
    // Split only at authored state changes. Keep original vertices and translate
    // from the current absolute position, never move the player's camera.
    std::map<int, std::map<std::string, P>> poses;
    each(get(review, "poses"), [&](V pose) {
        auto f = frame(pose, "frame");
        auto id = text(pose, "object");
        need(objects.contains(id) && f >= rows.front().frame && f <= rows.back().frame &&
                 poses[f].emplace(id, xyz(get(pose, "at"))).second,
             "invalid pose " + id);
    });
    auto phases = yyjson_mut_obj_add_arr(d, root, "camera_phases");
    bool attention = false;
    for (size_t i = 0; i < rows.size();) {
        auto first = rows[i].frame;
        if (poses.contains(first))
            for (auto& [id, p] : poses.at(first)) {
                auto& obj = *objects.at(id);
                auto delta = v_sub(p, obj.at);
                auto& pos = obj.packed.positions;
                for (size_t k = 0; k < pos.size(); k += 3) {
                    pos[k] += float(delta.x);
                    pos[k + 1] += float(delta.y);
                    pos[k + 2] += float(delta.z);
                }
                obj.at = p;
            }
        std::vector<TrackCameraSample> samples;
        do {
            auto& row = rows[i++];
            samples.push_back({v_sub(row.pos, {0, 2, 0}), "", "path", {}, 0, row.frame});
        } while (i < rows.size() && !poses.contains(rows[i].frame));
        CameraOcclusion4WayOptions opts;
        std::map<std::string, Window*> current;
        for (auto& w : windows) {
            if (w.last < first || w.first > samples.back().frame) continue;
            auto p = point(w.target);
            std::string obj;
            if (yyjson_is_str(w.target) && objects.contains(yyjson_get_str(w.target))) {
                obj = yyjson_get_str(w.target);
                if (!objects.at(obj)->visible) continue;
            }
            opts.cues.push_back({{w.id, p, w.first}, w.first, w.last, obj});
            current[w.id] = &w;
        }
        auto cam = analyze_camera_occlusion_4way(scene, samples, opts);
        auto item = yyjson_mut_arr_add_obj(d, phases);
        yyjson_mut_obj_add_int(d, item, "first", first);
        yyjson_mut_obj_add_int(d, item, "last", samples.back().frame);
        yyjson_mut_obj_add_uint(d, item, "blind_spots", cam.blind_spots);
        yyjson_mut_obj_add_uint(d, item, "forced_switches", cam.forced_switches);
        if (cam.blind_spots) attention = true;
        for (auto& view : cam.cue_views) {
            auto& w = *current.at(view.target.area);
            if (w.seen < 0) w.seen = view.frame;
            w.headings.insert(view.directions.begin(), view.directions.end());
        }
    }
    auto cues = yyjson_mut_obj_add_arr(d, root, "cues");
    for (auto& w : windows) {
        auto item = yyjson_mut_arr_add_obj(d, cues);
        put(item, "id", w.id);
        yyjson_mut_obj_add_int(d, item, "first", w.first);
        yyjson_mut_obj_add_int(d, item, "last", w.last);
        if (w.seen < 0) {
            attention = true;
            yyjson_mut_obj_add_null(d, item, "first_visible");
        } else
            yyjson_mut_obj_add_int(d, item, "first_visible", w.seen);
        auto list = yyjson_mut_obj_add_arr(d, item, "possible_headings");
        for (auto& h : w.headings)
            yyjson_mut_arr_add_strcpy(d, list, h.c_str());
    }
    auto landmarks = yyjson_mut_obj_add_arr(d, root, "landmarks");
    for (auto& [id, t] : beats) {
        auto find = [&](const std::string& label) -> const Window& {
            return *std::find_if(windows.begin(), windows.end(),
                                 [&](auto& w) { return w.id == id + "/" + label; });
        };
        auto item = yyjson_mut_arr_add_obj(d, landmarks);
        put(item, "beat", id);
        yyjson_mut_obj_add_int(d, item, "first_contact", t.touch);
        auto& a = find("landmark_outbound");
        auto& b = find("landmark_on_return");
        auto common = yyjson_mut_obj_add_arr(d, item, "common_headings");
        for (auto& h : a.headings)
            if (b.headings.contains(h)) yyjson_mut_arr_add_strcpy(d, common, h.c_str());
        if (!yyjson_mut_arr_size(common)) attention = true;
        put(item, "status",
            a.seen < 0 || b.seen < 0      ? "not_visible"
            : yyjson_mut_arr_size(common) ? "shared_view"
                                          : "requires_reorientation");
    }
    auto tempo = core::JsonDoc::parse(analyze_tempo(rows, pace));
    auto hints = yyjson_mut_obj_add_arr(d, root, "straight_review");
    each(get(tempo.root(), "markers"), [&](V mark) {
        if (core::json_str(mark, "kind") != "straight") return;
        auto item = yyjson_val_mut_copy(d, mark);
        yyjson_mut_arr_append(hints, item);
        std::string intent;
        each(get(review, "intent"), [&](V v) {
            if (frame(v, "first") <= frame(mark, "start") && frame(v, "last") >= frame(mark, "end"))
                intent = text(v, "reason");
        });
        put(item, "intent", intent);
        put(item, "severity", "advisory");
    });
    yyjson_mut_obj_add_val(d, root, "pace", yyjson_val_mut_copy(d, tempo.root()));
    std::set<std::pair<std::string, std::string>> seen;
    each(get(review, "observations"), [&](V row) {
        auto id = text(row, "beat"), player = text(row, "player");
        need(beats.contains(id) && yyjson_is_true(get(row, "first_play")) &&
                 seen.emplace(id, player).second,
             "expected unique first-play observation");
        auto& t = beats.at(id);
        auto feedback = core::json_bool(row, "saw_response"),
             recognized = core::json_bool(row, "recognized_return"),
             unaided = core::json_bool(row, "unaided");
        need(feedback && recognized && unaided, "missing first-play outcome");
        auto touch = frame(row, "touch");
        auto notice = get(row, "noticed");
        need(notice, "missing noticed frame or null");
        bool before = !yyjson_is_null(notice) && frame(row, "noticed") < touch;
        ++t.observations;
        if (before && *feedback && *recognized && *unaided) ++t.understood;
    });
    auto observations = yyjson_mut_obj_add_arr(d, root, "first_play");
    for (auto& [id, t] : beats) {
        auto item = yyjson_mut_arr_add_obj(d, observations);
        put(item, "beat", id);
        yyjson_mut_obj_add_int(d, item, "observed", t.observations);
        yyjson_mut_obj_add_int(d, item, "understood_unaided", t.understood);
        bool ok = t.observations && t.understood == t.observations;
        put(item, "status", !t.observations ? "unobserved" : ok ? "understood" : "review");
        if (!ok) attention = true;
    }
    put(root, "status", attention ? "review" : "passed");
    return doc.dump(YYJSON_WRITE_PRETTY);
}
std::string check_readability(const std::filesystem::path& project, const std::filesystem::path& review,
                              const core::Nmo& nmo, const std::filesystem::path& trace) {
    auto evidence = core::inspect_project(project);
    need(evidence.status == "passed", "rebuild scene before review");
    auto setup = core::JsonDoc::parse_file(project / "scene_checks.json");
    auto input = core::JsonDoc::parse_file(review);
    auto rows = trace.empty() ? std::vector<TraceRow>{} : read_trace_csv(trace);
    need(trace.empty() || !rows.empty(), "empty trace");
    return analyze_readability(extract::load_scene(project, nmo, true),
                               get(get(setup.root(), "surface_checks"), "ports"), input.root(),
                               std::move(rows));
}
} // namespace btk::verify
