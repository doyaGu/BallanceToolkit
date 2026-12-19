#include "btk/verify/room_trials.hpp"
#include "btk/core/bridge.hpp"
#include "btk/core/process.hpp"
#include "btk/core/project.hpp"
#include "btk/extract/release.hpp"
#include "btk/extract/surfaces.hpp"
#include "btk/runtime/harness.hpp"
#include "btk/verify/models.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <set>
#include <sstream>

namespace btk::verify {
namespace fs = std::filesystem;
namespace {
using P = core::Vec3d;
using Face = std::array<P, 3>;
using Object = extract::SceneObject;
using V = yyjson_val*;
using M = yyjson_mut_val*;
Face face(const Object& o, size_t i) {
    Face tri;
    for (size_t j = 0; j < 3; ++j) {
        auto a = o.packed.positions.data() + 9 * i + 3 * j;
        tri[j] = {a[0], a[1], a[2]};
    }
    return tri;
}
P normal(const Face& f) { return v_cross(v_sub(f[1], f[0]), v_sub(f[2], f[0])); }
template <class Points> auto interval(const Points& points, P axis) {
    double lo = 1e99, hi = -lo;
    for (auto p : points) {
        auto a = v_dot(p, axis);
        lo = std::min(lo, a);
        hi = std::max(hi, a);
    }
    return std::pair{lo, hi};
}
} // namespace
// Continuous separating-axis test. The moving deck/gate is a translated
// convex hull, like the native Convex input. Touching support is intentional.
bool sweep_intersects(const Object& moving, P delta, const Object& obstacle) {
    std::vector<P> vertices, axes, edges;
    for (size_t i = 0; i < moving.triangle_count(); ++i) {
        auto f = face(moving, i);
        axes.push_back(normal(f));
        for (int j = 0; j < 3; j++) {
            vertices.push_back(f[j]);
            edges.push_back(v_sub(f[(j + 1) % 3], f[j]));
        }
    }
    if (vertices.empty()) throw std::invalid_argument("empty moving collider");
    for (size_t i = 0; i < obstacle.triangle_count(); ++i) {
        auto tri = face(obstacle, i);
        double first = 0, last = 1;
        auto test = [&](P axis) {
            if (v_len(axis) < 1e-8) return true;
            axis = v_unit(axis);
            auto [a, b] = interval(vertices, axis);
            auto [c, d] = interval(tri, axis);
            double speed = v_dot(delta, axis);
            constexpr double eps = .001;
            if (std::abs(speed) < 1e-9) return b > c + eps && a < d - eps;
            auto t = (c + eps - b) / speed, u = (d - eps - a) / speed;
            first = std::max(first, std::min(t, u));
            last = std::min(last, std::max(t, u));
            return last > first;
        };
        if (!test({1, 0, 0}) || !test({0, 1, 0}) || !test({0, 0, 1}) || !test(normal(tri))) continue;
        bool hit = true;
        for (auto n : axes)
            if (!test(n)) {
                hit = false;
                break;
            }
        for (int j = 0; j < 3 && hit; ++j)
            for (auto edge : edges)
                if (!test(v_cross(edge, v_sub(tri[(j + 1) % 3], tri[j])))) {
                    hit = false;
                    break;
                }
        if (hit) return true;
    }
    return false;
}
namespace {
void need(bool ok, const std::string& msg) {
    if (!ok) throw std::invalid_argument("room trial: " + msg);
}
std::string label(V o, const char* key) {
    auto name = core::json_str(o, key);
    need(name && !name->empty() &&
             name->find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_") ==
                 name->npos,
         key);
    return std::string(*name);
}
P vector(V a) {
    need(yyjson_arr_size(a) == 3, "expected XYZ");
    auto x = [&](int i) {
        auto n = yyjson_arr_get(a, i);
        need(yyjson_is_num(n) && std::isfinite(yyjson_get_num(n)), "coordinate");
        return yyjson_get_num(n);
    };
    return {x(0), x(1), x(2)};
}
int number(V o, const char* key, int max) {
    auto v = core::json_int(o, key);
    need(v && *v >= 0 && *v <= max, key);
    return static_cast<int>(*v);
}
std::vector<std::string> labels(V a) {
    std::vector<std::string> result;
    if (a) need(yyjson_is_arr(a), "expected event array");
    size_t i, n;
    V v;
    yyjson_arr_foreach(a, i, n, v) {
        need(yyjson_is_str(v), "event");
        result.emplace_back(yyjson_get_str(v));
    }
    return result;
}
using Scene = std::vector<Object>;
using Index = std::map<std::string, const Object*>;
void overlay(const fs::path& path, const Scene& scene, const std::set<std::string>& bound) {
    std::ostringstream out;
    double x = 1e8, z = x, right = -x, bottom = -z;
    std::array<std::ostringstream, 3> panes;
    for (const auto& obj : scene) {
        if (obj.packed.empty()) continue;
        bool phys =
            bound.contains(obj.name) || obj.has_group("Phys_Floors") || obj.has_group("Phys_FloorRails");
        std::array<bool, 3> active{obj.visible, phys, obj.has_group("Shadow")};
        if (!active[0] && !active[1] && !active[2]) continue;
        for (size_t i = 0; i < obj.triangle_count(); ++i) {
            auto t = face(obj, i);
            if (normal(t).y <= 1e-7) continue;
            for (auto p : t) {
                x = std::min(x, p.x);
                z = std::min(z, p.z);
                right = std::max(right, p.x);
                bottom = std::max(bottom, p.z);
            }
            for (int j = 0; j < 3; ++j)
                if (active[j]) {
                    panes[j] << "M";
                    for (auto p : t)
                        panes[j] << p.x << " " << p.z << " ";
                    panes[j] << "Z";
                }
        }
    }
    need(right > x && bottom > z, "no upward faces");
    out << R"(<!doctype html><html lang="zh"><meta charset="utf-8"><title>承重面检查</title><style>body{background:#101827;color:#fff;font:16px system-ui;margin:3vw}label{padding-right:2em}svg{display:block;margin-top:20px;width:100%;height:75vh;background:#192539}path{mix-blend-mode:screen;fill-opacity:.65}#v:not(:checked)~svg .v,#p:not(:checked)~svg .p,#s:not(:checked)~svg .s{display:none}</style><h2>房间 · 上向面叠图</h2><p>初始位置的 XZ 投影。碰撞层含声明的脚本物理化目标。重叠楼层会投到同一平面。</p>)";
    std::array<const char*, 3> colors{"#ff6457", "#50db9e", "#669eff"}, names{"可见面", "碰撞面", "接影面"},
        ids{"v", "p", "s"};
    for (int i = 0; i < 3; ++i)
        out << "<input checked type=checkbox id=" << ids[i] << "><label for=" << ids[i]
            << " style='color:" << colors[i] << "'>" << names[i] << "</label>";
    out << "<svg viewBox='" << x - 3 << " " << z - 3 << " " << right - x + 6 << " " << bottom - z + 6
        << "'>";
    for (int i = 0; i < 3; ++i)
        out << "<path class='" << ids[i] << "' fill='" << colors[i] << "' d='" << panes[i].str() << "'/>";
    core::write_text_atomic(path, out.str() + "</svg></html>");
}
struct Report {
    core::JsonMutDoc doc;
    yyjson_mut_doc* d = doc.get();
    M root = yyjson_mut_obj(d);
    bool failed = false, review = false;
    Report() { yyjson_mut_doc_set_root(d, root); }
    void str(M o, const char* key, const std::string& value) {
        yyjson_mut_obj_add_strcpy(d, o, key, value.c_str());
    }
    void append(M a, const std::string& value) { yyjson_mut_arr_add_strcpy(d, a, value.c_str()); }
    void embed(M o, const char* key, const std::string& json) {
        auto j = core::JsonDoc::parse(json);
        yyjson_mut_obj_add_val(d, o, key, yyjson_val_mut_copy(d, j.root()));
    }
};
struct Trial {
    Report& report;
    const core::BridgeProgram& p;
    const std::map<std::string, core::BridgeProgram>& relays;
    const Scene& scene;
    const Index& objects;
    const core::Nmo& nmo;
    fs::path game, folder, level;
    V ports;
    void run(V c, M record) {
        auto d = report.d;
        auto ball = label(c, "ball");
        need(ball == "Stone" || ball == "Paper" || ball == "Wood", "ball");
        auto frames = number(c, "frames", 10000);
        auto steps = yyjson_obj_get(c, "steps");
        need(yyjson_arr_size(steps) > 0 && yyjson_arr_size(steps) <= 32, "expected 1..32 steps");
        auto expected = labels(yyjson_obj_get(c, "expect")), banned = labels(yyjson_obj_get(c, "forbid"));
        need(!expected.empty() || !banned.empty(), "missing event assertions");
        auto known = std::set<std::string>{"Reset",
                                           "Key",
                                           "Weight",
                                           "Borrow",
                                           "Docked",
                                           "Home",
                                           "Recall",
                                           "Return",
                                           "Ball Off",
                                           "Counter active",
                                           "Checkpoint reached",
                                           "Trafo",
                                           "Refresh"};
        for (auto& list : {expected, banned})
            for (auto& e : list)
                need(known.contains(e), "unknown event " + e);
        std::map<std::string, std::pair<int, int>> windows;
        if (auto timing = yyjson_obj_get(c, "windows")) {
            need(yyjson_is_obj(timing), "windows must be an object");
            size_t j, m;
            V k, v;
            yyjson_obj_foreach(timing, j, m, k, v) {
                std::string event = yyjson_get_str(k);
                need(std::find(expected.begin(), expected.end(), event) != expected.end(),
                     "window for unexpected event " + event);
                auto begin = number(v, "first", frames - 1), end = number(v, "last", frames - 1);
                need(begin <= end, "inverted event window");
                windows.emplace(event, std::pair{begin, end});
            }
        }
        runtime::ProbePlacement probe{};
        probe.game = game;
        std::map<int, P> starts;
        size_t i, n;
        V step;
        int prev = -5;
        yyjson_arr_foreach(steps, i, n, step) {
            auto at = yyjson_obj_get(step, "at");
            P pos;
            if (yyjson_is_str(at)) {
                auto name = label(step, "at");
                if (auto port = yyjson_obj_get(ports, name.c_str()))
                    pos = vector(yyjson_obj_get(port, "at"));
                else {
                    need(objects.contains(name), "unknown anchor " + name);
                    pos = objects.at(name)->at;
                }
            } else
                pos = vector(at);
            if (auto v = yyjson_obj_get(step, "offset"))
                pos = v_add(pos, vector(v));
            else
                pos.y += 2.1;
            P vel{};
            if (auto v = yyjson_obj_get(step, "velocity")) vel = vector(v);
            auto frame = number(step, "frame", frames);
            need((i || frame == 0) && frame - prev >= 5 && frame + 5 < frames, "probe step spacing");
            prev = frame;
            starts[frame] = pos;
            if (!i) {
                probe.position = pos;
                probe.velocity = vel;
            } else
                probe.steps.push_back({pos, vel, frame});
        }
        fs::create_directory(folder);
        fs::copy_file(level, folder / "Level_01.NMO");
        auto harness = folder / "probe.cmo";
        runtime::write_harness(harness, nmo, 1, ball, std::nullopt, probe);
        std::vector<std::string> actors = {"Ball_" + ball, p.deck, p.gate, p.weight};
        std::map<std::string, P> inactive;
        for (auto& [id, relay] : relays) {
            if (id == p.id) continue;
            inactive.emplace(relay.deck, relay.home);
            inactive.emplace(relay.gate, relay.closed);
            actors.push_back(relay.deck);
            actors.push_back(relay.gate);
        }
        // A checkpoint probe starts in sector one. Observe both the original
        // player and the destination ball of an explicitly selected native pad.
        auto activation = yyjson_obj_get(c, "activation");
        std::string destination, device;
        if (activation) {
            device = label(activation, "object");
            auto target = label(activation, "ball");
            need(target != ball && (target == "Stone" || target == "Wood" || target == "Paper"),
                 "transformation needs a different ball");
            need(objects.contains(device) && objects.at(device)->has_group("P_Trafo_" + target),
                 "unknown transformation pad");
            destination = "Ball_" + target;
            actors.push_back(destination);
        }
        // The Lua hook only observes positions. All placements live in the separate
        // harness and never enter the level. The bridge and gate translate rigidly.
        std::string script = "function on_frame(run)\nif run.frame>=355 then\n";
        for (auto& name : actors) {
            need(name.find_first_not_of(
                     "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789_") == name.npos,
                 "invalid actor name");
            script += "print('POSE',run.frame,'" + name + "',run:entity('" + name + "'))\n";
        }
        core::write_text_atomic(folder / "observe.lua", script + "end end\n");
        core::ProcessOptions opts;
        opts.cwd = game;
        opts.env_overrides = runtime::harness_run_env(nmo);
        // At 16.667 ms the 6 s stock spawn timer fires on zero-based frame 359.
        constexpr int origin = 359;
        int count = frames + origin;
        auto result = core::run_process({nmo.executable(), "behavior", "run", "--physics", "ivp", "--seed",
                                         "1", "--delta", "16.667", "--write", folder.string(), "--path",
                                         game.string(), "-n", std::to_string(count), "--lua",
                                         (folder / "observe.lua").string(), harness.string()},
                                        opts);
        need(!result.exit_code, "IVP execution failed " + result.stderr_text.substr(0, 400));
        std::istringstream raw(result.stdout_text);
        std::ostringstream events;
        std::map<int, std::map<std::string, P>> samples;
        std::string line;
        while (std::getline(raw, line)) {
            if (line.starts_with("POSE")) {
                std::istringstream in(line);
                std::string tag, name;
                int frame;
                P v;
                if (in >> tag >> frame >> name >> v.x >> v.y >> v.z) samples[frame][name] = v;
            } else if (line.find(" sends \"") != line.npos || line.starts_with("Frames: "))
                events << line << "\n";
        }
        core::write_text_atomic(folder / "events.log", events.str());
        std::istringstream stream(events.str());
        auto trace = read_playback(stream);
        need(trace.frames == count, "short runtime trace");
        auto errors = yyjson_mut_obj_add_arr(d, record, "errors");
        auto fail = [&](const std::string& reason) {
            report.failed = true;
            report.append(errors, reason);
        };
        auto signals = yyjson_mut_obj_add_arr(d, record, "events");
        size_t matched = 0;
        int motion = -1, death = -1;
        int sector = 1, transformed = -1;
        bool active = false, respawned = false;
        int switch_frame = count;
        auto player = [&](int frame) -> const std::string& {
            return frame < switch_frame ? actors.front() : destination;
        };
        std::set<int> cut;
        for (auto& [frame, pos] : starts) {
            int placed = 0;
            for (int f = frame + origin; f <= frame + origin + 3; ++f)
                if (samples[f].contains(actors[0]) && v_dist(samples[f].at(actors[0]), pos) < 1.) {
                    placed = f;
                    break;
                }
            if (!placed)
                fail("placement not observed at " + std::to_string(frame));
            else
                cut.insert(placed);
        }
        for (auto& ev : trace.signals) {
            if (ev.recipient == "All_Sound" && ev.name != "Trafo") continue;
            if (ev.frame < origin) {
                if (ev.recipient == "Script_Dispatcher" && ev.name.find("_Relay_") != ev.name.npos)
                    fail("relay active before placement: " + ev.name);
                continue;
            }
            auto key = ev.name;
            if (key.starts_with(p.id + "_"))
                key.erase(0, p.id.size() + 1);
            else if (key == "Checkpoint reached") {
                ++sector;
                respawned = false;
            } else if (key == "Trafo") {
                if (transformed >= 0) fail("multiple transformations need separate trials");
                transformed = ev.frame;
                if (activation) {
                    if (yyjson_is_true(yyjson_obj_get(activation, "after_respawn")) &&
                        (!respawned || sector < 2))
                        fail("activation before checkpoint respawn");
                    auto pad = objects.at(device);
                    auto group = "Sector_" + std::string(sector < 10 ? "0" : "") + std::to_string(sector);
                    if (!pad->has_group(group) || !samples[ev.frame].contains(actors.front()) ||
                        v_dist(samples[ev.frame].at(actors.front()), pad->at) > 4.)
                        fail("unexpected transformation at " + device + " in " + group);
                }
            } else if (key == "Refresh" && transformed >= 0 && !active) {
                if (activation) {
                    active = samples[ev.frame].contains(destination) &&
                             v_dist(samples[ev.frame].at(destination), objects.at(device)->at) < 4.5;
                    if (!active)
                        fail("new ball not observed on " + device);
                    else {
                        switch_frame = ev.frame;
                        cut.insert(ev.frame);
                        if (starts.rbegin()->first + origin > transformed)
                            fail("cannot place the original ball after a transformation");
                    }
                }
            } else if (key != "Ball Off" && key != "Counter active") {
                if (ev.recipient == "Script_Dispatcher" && key.find("_Relay_") != key.npos)
                    fail("foreign relay event " + key);
                continue;
            }
            auto e = yyjson_mut_arr_add_obj(d, signals);
            report.str(e, "name", key);
            yyjson_mut_obj_add_int(d, e, "frame", ev.frame - origin);
            if (auto it = windows.find(key); it != windows.end()) {
                auto [lo, hi] = it->second;
                if (ev.frame - origin < lo || ev.frame - origin > hi) fail("outside frame window: " + key);
            }
            if (key == "Ball Off" && (matched >= expected.size() || expected[matched] != key))
                fail("unexpected Ball Off");
            if (matched < expected.size() && expected[matched] == key) ++matched;
            if (std::find(banned.begin(), banned.end(), key) != banned.end()) fail("forbidden " + key);
            if (key == "Borrow" || key == "Return") motion = ev.frame;
            if (key == "Ball Off") {
                motion = -1;
                death = ev.frame;
                cut.insert(ev.frame);
                cut.insert(ev.frame + 1);
            }
            if (key == "Counter active" && death >= 0) {
                // A dead ball keeps falling until the stock respawn graph
                // teleports it. Never sweep that discontinuity as player input.
                for (int f = death + 1; f <= ev.frame; ++f) {
                    if (samples[f].contains(actors.front()) && samples[f - 1].contains(actors.front()) &&
                        v_dist(samples[f].at(actors.front()), samples[f - 1].at(actors.front())) > 8.)
                        cut.insert(f);
                }
                if (!samples[ev.frame].contains(p.weight) ||
                    v_dist(samples[ev.frame].at(p.weight), p.spawn) > .25)
                    fail("counterweight drift after respawn");
                if (yyjson_obj_get(c, "resetpoint")) {
                    auto marker = label(c, "resetpoint");
                    need(objects.contains(marker) && objects.at(marker)->has_group("PR_Resetpoints"),
                         "invalid resetpoint");
                    auto expected =
                        "PR_Resetpoint_" + std::string(sector < 10 ? "0" : "") + std::to_string(sector);
                    if (marker != expected || !samples[ev.frame].contains(actors.front()) ||
                        v_dist(samples[ev.frame].at(actors.front()), objects.at(marker)->at) > .75)
                        fail("wrong respawn point for sector " + std::to_string(sector));
                    else
                        respawned = true;
                }
                death = -1;
                for (auto target : {p.deck, p.gate}) {
                    auto dest = target == p.deck ? p.home : p.closed;
                    if (!samples[ev.frame].contains(target) ||
                        v_dist(samples[ev.frame].at(target), dest) > .002)
                        fail("failed to reset " + target);
                }
            }
            if (key == "Docked" || key == "Home") {
                bool home = key == "Home";
                if (home && (!samples[ev.frame].contains(p.weight) ||
                             v_dist(samples[ev.frame].at(p.weight), p.spawn) > .25))
                    fail("counterweight not reseated");
                if (motion < 0 || std::abs(ev.frame - motion - p.duration_ms / 16.667) > 3)
                    fail("unexpected travel duration");
                for (auto target : {p.deck, p.gate}) {
                    auto dest = target == p.deck ? (home ? p.home : p.away) : (home ? p.closed : p.open);
                    if (!samples[ev.frame].contains(target) ||
                        v_dist(samples[ev.frame].at(target), dest) > .002)
                        fail("misaligned " + target);
                }
                motion = -1;
            }
        }
        if (matched != expected.size()) fail("missing " + expected[matched]);
        if (transformed >= 0 && !activation) report.review = true;
        if (activation && yyjson_is_true(yyjson_obj_get(activation, "after_respawn")) &&
            (!respawned || sector < 2 || death >= 0))
            fail("missing checkpoint and respawn evidence before activation");
        if (activation && !active) fail("missing pad activation");
        if (yyjson_obj_get(c, "resetpoint") && !respawned) fail("missing resetpoint evidence");
        yyjson_mut_obj_add_int(d, record, "sector", sector);
        if (active) report.str(record, "activated", device);
        if (respawned) report.str(record, "respawned_at", label(c, "resetpoint"));
        if (motion >= 0) fail("unfinished motion");
        if (death >= 0) fail("unfinished respawn");
        auto cuts = yyjson_mut_obj_add_arr(d, record, "discontinuities");
        for (int f : cut)
            yyjson_mut_arr_add_int(d, cuts, f - origin);
        auto parts = yyjson_mut_obj_add_arr(d, record, "contact_intervals");
        int first = origin;
        std::ofstream csv(folder / "positions.csv");
        csv << "frame,name,x,y,z\n";
        auto inspect = [&](int end) {
            if (end <= first) return;
            auto path = folder / ("segment-" + std::to_string(first) + ".csv");
            std::ofstream file(path);
            file << std::setprecision(10)
                 << "frame,id,name,m0,m1,m2,m3,m4,m5,m6,m7,m8,m9,m10,m11,m12,m13,m14,m15\n";
            for (int f = first; f <= end; ++f)
                for (int j = 0; j < 3; ++j) {
                    auto& v = samples.at(f).at(j == 0 ? player(f) : actors[j]);
                    file << f << "," << j + 1 << "," << std::quoted(j == 0 ? player(f) : actors[j])
                         << ",1,0,0,0,0,1,0,0,0,0,1,0," << v.x << "," << v.y << "," << v.z << ",1\n";
                }
            file.close();
            auto result = inspect_penetration(scene, path, {p.deck, p.gate}, 2, .12);
            auto part = yyjson_mut_arr_add_obj(d, parts);
            report.embed(part, "contacts", result.json);
            auto detail = core::JsonDoc::parse(result.json);
            size_t k, m;
            V row;
            yyjson_arr_foreach(yyjson_obj_get(detail.root(), "bodies"), k, m, row) {
                if (core::json_int(row, "intervals") != end - first ||
                    core::json_bool(row, "near_threshold").value_or(false))
                    report.review = true;
                if (core::json_str(row, "status") == "failed")
                    fail("ball penetration in " + std::string(core::json_str(row, "name").value()));
            }
        };
        std::set<std::string> displaced;
        for (int f = origin; f < count; ++f) {
            for (auto& name : actors) {
                need(samples[f].contains(name), "missing " + name + " at " + std::to_string(f));
                auto v = samples[f][name];
                if (inactive.contains(name) && v_dist(inactive.at(name), v) > .002 &&
                    displaced.insert(name).second)
                    fail("foreign relay moved " + name + " at frame " + std::to_string(f - origin));
                csv << f << "," << name << "," << v.x << "," << v.y << "," << v.z << "\n";
            }
            if (cut.contains(f)) {
                inspect(f - 1);
                first = f;
            }
        }
        inspect(count - 1);
        // Check physical support after settling, not just the deck transform.
        if (auto holds = yyjson_obj_get(c, "holds")) {
            need(yyjson_is_arr(holds), "expected holds array");
            size_t j, m;
            V hold;
            yyjson_arr_foreach(holds, j, m, hold) {
                auto lo = number(hold, "first", frames - 1), hi = number(hold, "last", frames - 1);
                auto pos = vector(yyjson_obj_get(hold, "center"));
                auto tol = core::json_num(hold, "tolerance").value_or(.1);
                need(lo <= hi && tol > 0 && std::isfinite(tol), "invalid hold");
                for (int f = lo; f <= hi; ++f) {
                    if (v_dist(samples.at(f + origin).at(player(f + origin)), pos) > tol) {
                        fail("ball left expected hold at frame " + std::to_string(f));
                        break;
                    }
                }
            }
        }
        yyjson_mut_obj_add_uint(d, record, "isolated_bodies", inactive.size());
        report.str(record, "ball", ball);
        report.str(record, "relay", p.id);
        yyjson_mut_obj_add_uint(d, record, "frames", frames);
        yyjson_mut_obj_add_int(d, record, "origin", origin);
    }
};
} // namespace

bool trial_selected(V suite, std::string_view id, const TrialScope& scope) {
    if (!scope.only.empty()) return id == scope.only;
    if (!scope.changed || scope.changed->contains("*")) return true;
    auto deps = yyjson_obj_get(yyjson_obj_get(suite, "dependencies"), std::string(id).c_str());
    if (!yyjson_arr_size(deps)) return true;
    for (auto& dependency : labels(deps))
        if (dependency == "*" || scope.changed->contains(dependency)) return true;
    return false;
}

PhysicsReport run_room_trials(const fs::path& project, const fs::path& suite, const fs::path& out,
                              const core::Nmo& nmo, const fs::path& game, const TrialScope& scope) {
    auto evidence = core::inspect_project(project);
    need(evidence.status == "passed", "rebuild project before probing");
    auto setup = core::JsonDoc::parse_file(project / "scene_checks.json");
    auto checks = yyjson_obj_get(setup.root(), "surface_checks");
    auto programs = core::JsonDoc::parse_file(project / "scripts.json");
    std::map<std::string, core::BridgeProgram> relays;
    std::set<std::string> targets;
    size_t i, n;
    V v;
    yyjson_arr_foreach(yyjson_obj_get(programs.root(), "scripts"), i, n, v) {
        if (core::json_str(v, "kind") != "borrow_bridge") continue;
        auto p = core::BridgeProgram::parse(v);
        relays.emplace(p.id, p);
        targets.insert({p.deck, p.gate, p.weight});
    }
    need(!relays.empty(), "no room relays");
    auto tests = core::JsonDoc::parse_file(suite);
    core::JsonDoc planned;
    if (yyjson_obj_get(tests.root(), "solutions")) {
        planned = plan_room_solutions(setup.root(), tests.root());
    }
    auto cases = yyjson_obj_get(planned.root() ? planned.root() : tests.root(), "cases");
    need(yyjson_arr_size(cases) > 0, "missing cases");
    auto root = fs::absolute(out);
    auto run =
        root / ("probe-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    need(fs::create_directories(run), "cannot create clean probe folder");
    auto level = run / "candidate.nmo";
    extract::pack_release(project, level, nmo);
    auto scene = extract::load_scene(level, nmo, true);
    Index objects;
    for (auto& obj : scene)
        if (!objects.emplace(obj.name, &obj).second)
            throw std::runtime_error("ambiguous object " + obj.name);
    auto surfaces = extract::inspect_surfaces(scene, checks);
    overlay(run / "layers.html", scene, targets);
    Report report;
    if (planned.root()) {
        core::JsonMutDoc copy;
        yyjson_mut_doc_set_root(copy.get(), yyjson_val_mut_copy(copy.get(), planned.root()));
        core::write_text_atomic(run / "plan.json", copy.dump(YYJSON_WRITE_PRETTY));
        yyjson_mut_obj_add_val(report.d, report.root, "solutions",
                               yyjson_val_mut_copy(report.d, yyjson_obj_get(planned.root(), "solutions")));
    }
    report.str(report.root, "build_id", evidence.build_id);
    report.str(report.root, "level_sha256", core::sha256_file(level));
    report.str(report.root, "suite_sha256", core::sha256_file(suite));
    report.str(report.root, "folder", run.filename().string());
    report.embed(report.root, "surfaces", surfaces.to_json());
    report.failed = surfaces.status == "failed";
    report.review = surfaces.status == "review";
    if (yyjson_obj_get(checks, "extension_effects")) {
        report.review = true;
        yyjson_mut_obj_add_val(report.d, report.root, "extension_effects",
                               yyjson_val_mut_copy(report.d, yyjson_obj_get(checks, "extension_effects")));
    }
    // A selection never suppresses global surface or swept-volume checks.
    auto inventory = core::JsonDoc::parse_file(project / core::kBuildRecordFile);
    std::map<std::string, V> origin;
    yyjson_arr_foreach(yyjson_obj_get(yyjson_obj_get(inventory.root(), "scene"), "instances"), i, n, v)
        origin[std::string(core::json_str(v, "name").value_or(""))] = v;
    struct Issue {
        std::string object, reason, trial;
        int frames;
    };
    std::map<std::pair<std::string, std::string>, Issue> shortest;
    auto link = [&](std::string object, std::string why, std::string trial = "", int frames = 0) {
        auto k = std::pair{object, why};
        if (!shortest.contains(k) || shortest.at(k).frames > frames)
            shortest[k] = {object, why, trial, frames};
    };
    for (auto& f : surfaces.findings) {
        auto name = f.object;
        if (!origin.contains(name)) name = name.substr(0, name.find('/'));
        link(name, f.kind + " " + f.detail);
    }
    auto conflicts = yyjson_mut_obj_add_arr(report.d, report.root, "sweep_conflicts");
    for (const auto& [id, p] : relays) {
        for (auto& name : {p.deck, p.gate}) {
            auto& moving = *objects.at(name);
            auto delta = name == p.deck ? v_sub(p.away, p.home) : v_sub(p.open, p.closed);
            for (auto& o : scene) {
                if (o.name == name || o.name == p.weight || o.packed.empty()) continue;
                if (!o.has_group("Phys_Floors") && !o.has_group("Phys_FloorRails") &&
                    !targets.contains(o.name))
                    continue;
                auto relative = delta;
                if (o.name == p.deck) relative = v_sub(delta, v_sub(p.away, p.home));
                if (o.name == p.gate) relative = v_sub(delta, v_sub(p.open, p.closed));
                if (sweep_intersects(moving, relative, o)) {
                    report.failed = true;
                    report.append(conflicts, name + " / " + o.name);
                    link(name, "sweep intersects " + o.name);
                }
            }
        }
    }
    std::map<std::string, V> failed_cases;
    auto records = yyjson_mut_obj_add_arr(report.d, report.root, "cases");
    auto skipped = yyjson_mut_obj_add_arr(report.d, report.root, "skipped_cases");
    std::set<std::string> ids;
    yyjson_arr_foreach(cases, i, n, v) {
        auto key = label(v, "relay"), id = label(v, "id");
        need(ids.insert(id).second && relays.contains(key), "duplicate case or unknown relay " + key);
        if (!trial_selected(tests.root(), id, scope)) {
            report.append(skipped, id);
            continue;
        }
        auto r = yyjson_mut_arr_add_obj(report.d, records);
        report.str(r, "id", id);
        Trial{report, relays.at(key),     relays,   scene, objects,
              nmo,    fs::absolute(game), run / id, level, yyjson_obj_get(checks, "ports")}
            .run(v, r);
        auto& relay = relays.at(key);
        size_t j, m;
        M error;
        yyjson_mut_arr_foreach(yyjson_mut_obj_get(r, "errors"), j, m, error) {
            std::string why = yyjson_mut_get_str(error);
            auto object = why.find("weight") != why.npos || why.find("Weight") != why.npos ? relay.weight
                                                                                           : relay.deck;
            for (std::string_view prefix : {"ball penetration in ", "misaligned ", "failed to reset ",
                                            "foreign relay moved "}) {
                if (!why.starts_with(prefix)) continue;
                auto name = why.substr(prefix.size());
                if (auto pos = name.find(" at frame "); pos != name.npos) name.resize(pos);
                if (origin.contains(name)) object = name;
            }
            if (why.ends_with(" Key")) object = relay.key;
            if (why.ends_with(" Recall")) object = relay.recall;
            if (why.ends_with(" Reset")) object = relay.reset;
            link(object, why, id, number(v, "frames", 10000));
        }
        if (yyjson_mut_arr_size(yyjson_mut_obj_get(r, "errors"))) {
            failed_cases.emplace(id, v);
            core::JsonMutDoc mini;
            auto o = yyjson_mut_obj(mini.get());
            yyjson_mut_doc_set_root(mini.get(), o);
            yyjson_mut_arr_append(yyjson_mut_obj_add_arr(mini.get(), o, "cases"),
                                  yyjson_val_mut_copy(mini.get(), v));
            core::write_text_atomic(run / id / "reproduce.json", mini.dump(YYJSON_WRITE_PRETTY));
        }
    }
    need(scope.only.empty() || ids.contains(scope.only), "unknown case " + scope.only);
    auto issues = yyjson_mut_obj_add_arr(report.d, report.root, "issues");
    for (auto& [_, issue] : shortest) {
        auto o = yyjson_mut_arr_add_obj(report.d, issues);
        report.str(o, "object", issue.object);
        report.str(o, "reason", issue.reason);
        if (origin.contains(issue.object)) {
            auto src = origin.at(issue.object);
            for (auto key : {"id", "field"})
                report.str(o, key, std::string(core::json_str(src, key).value_or("")));
        }
        if (!issue.trial.empty()) {
            report.str(o, "case", issue.trial);
            report.str(o, "reproduce", (run.filename() / issue.trial / "reproduce.json").generic_string());
            yyjson_mut_obj_add_val(report.d, o, "trial", yyjson_val_mut_copy(report.d, failed_cases.at(issue.trial)));
            yyjson_mut_obj_add_int(report.d, o, "frames", issue.frames);
        }
    }
    yyjson_mut_obj_add_bool(report.d, report.root, "partial", yyjson_mut_arr_size(skipped) > 0);
    std::string status = report.failed ? "failed" : report.review ? "review" : "passed";
    report.str(report.root, "status", status);
    auto json = report.doc.dump(YYJSON_WRITE_PRETTY);
    auto output = root / "rooms.json";
    core::write_text_atomic(output, json);
    return {status, json, output};
}
} // namespace btk::verify
