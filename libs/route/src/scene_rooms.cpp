#include "scene_rooms.hpp"
#include "scene_tracks.hpp"
#include "btk/core/bridge.hpp"
#include "btk/core/machine.hpp"
#include "btk/core/puzzle.hpp"
#include "btk/core/embedded_assets.hpp"
#include "btk/core/shadow.hpp"
#include "btk/game/catalog.hpp"
#include "btk/kit/joints.hpp"
#include "btk/kit/rails.hpp"
#include "btk/kit/sculpt.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace btk::route::detail {
namespace {
using V = yyjson_val*;
using M = yyjson_mut_val*;
using P = core::Vec3d;
using Rim = std::array<P, 2>;
using Names = std::set<std::string>;
void require(bool ok, const std::string& message) {
    if (!ok) throw std::invalid_argument("room: " + message);
}
std::string identifier(std::string s) {
    require(!s.empty() && s.find_first_not_of(
                              "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_") == s.npos,
            "invalid id " + s);
    return s;
}
std::string text(V v, const char* key, std::string def = {}) {
    auto s = core::json_str(v, key);
    require(s || !yyjson_obj_get(v, key), std::string("expected text for ") + key);
    return s ? std::string(*s) : def;
}
double number(V v, const char* key, double def) {
    auto x = core::json_num(v, key);
    require((x && std::isfinite(*x)) || !yyjson_obj_get(v, key), std::string("expected number for ") + key);
    return x.value_or(def);
}
P point(V v, const char* key, P fallback = {}) {
    auto a = yyjson_obj_get(v, key);
    if (!a) return fallback;
    require(yyjson_arr_size(a) == 3, std::string("expected vector for ") + key);
    auto get = [&](size_t i) {
        auto x = yyjson_arr_get(a, i);
        require(yyjson_is_num(x) && std::isfinite(yyjson_get_num(x)), "non-numeric vector");
        return yyjson_get_num(x);
    };
    return {get(0), get(1), get(2)};
}
template <class F> void each(V a, F f) {
    require(yyjson_is_arr(a), "expected array");
    size_t i, n;
    V v;
    yyjson_arr_foreach(a, i, n, v) {
        require(yyjson_is_obj(v), "expected entry object");
        f(v, i);
    }
}
struct Frame {
    P at, forward, up, right;
    P rotate(P v) const {
        return v_add(v_scale(forward, v.x), v_add(v_scale(up, v.y), v_scale(right, -v.z)));
    }
    P world(P v) const { return v_add(at, rotate(v)); }
};
Frame frame(P at, P f, P u) {
    require(v_len(f) > 1e-6 && v_len(u) > 1e-6, "empty frame");
    f = v_unit(f);
    auto r = v_cross(u, f);
    require(v_len(r) > 1e-6, "parallel axes");
    r = v_unit(r);
    u = v_cross(f, r);
    require(u.y > 0.05, "inverted or vertical floor");
    return {at, f, u, r};
}
struct Port {
    Frame pose;
    double width, depth, clearance, gauge;
    std::string section, paving, edge;
    Names balls;
    Rim ends() const {
        auto side = v_scale(pose.right, width * .5);
        return {v_sub(pose.at, side), v_add(pose.at, side)};
    }
};
Port port(V spec, const Frame& room, double span) {
    auto pos = point(spec, "at");
    pos.x += number(spec, "along", 0) * span;
    Port p{frame(room.world(pos), room.rotate(point(spec, "forward", {1, 0, 0})),
                 room.rotate(point(spec, "up", {0, 1, 0}))),
           number(spec, "width", 8),
           number(spec, "depth", 1),
           number(spec, "clearance", 5),
           number(spec, "gauge", kit::kRailGauge),
           text(spec, "section", "flat"),
           text(spec, "paving", "stone"),
           text(spec, "edge", "open"),
           {}};
    require(p.width > 0 && p.depth > 0 && p.clearance >= 4 && p.gauge > 2 * kit::kRailTube,
            "invalid port dimensions");
    require(p.section == "flat" || p.section == "rail", "invalid section");
    require(p.paving == "stone" || p.paving == "wood" || p.paving == "plain", "invalid paving");
    require(p.edge == "open" || p.edge == "guard", "invalid edge treatment");
    const Names allowed{"Wood", "Paper", "Stone"};
    if (auto list = yyjson_obj_get(spec, "balls")) {
        require(yyjson_arr_size(list) > 0, "empty ball list");
        size_t i, n;
        V b;
        yyjson_arr_foreach(list, i, n, b) {
            require(yyjson_is_str(b) && allowed.contains(yyjson_get_str(b)), "unknown ball");
            p.balls.insert(yyjson_get_str(b));
        }
    } else
        p.balls = allowed;
    return p;
}
struct Writer {
    core::JsonMutDoc doc;
    yyjson_mut_doc* d = doc.get();
    M root, objects, meshes, checks, groups, ports, runs;
    Names declared, names;
    RoomParts out;
    std::string field;
    M ensure(M obj, const char* key, bool array = false) {
        auto v = yyjson_mut_obj_get(obj, key);
        if (!v) return array ? yyjson_mut_obj_add_arr(d, obj, key) : yyjson_mut_obj_add_obj(d, obj, key);
        require(array ? yyjson_mut_is_arr(v) : yyjson_mut_is_obj(v), std::string("bad ") + key);
        return v;
    }
    Writer(V src) {
        root = yyjson_val_mut_copy(d, src);
        yyjson_mut_doc_set_root(d, root);
        auto manifest = ensure(root, "manifest");
        auto scene = yyjson_mut_arr_get_first(yyjson_mut_obj_get(manifest, "scenes"));
        require(yyjson_mut_is_obj(scene), "requires a destination scene");
        objects = ensure(scene, "objects", true);
        meshes = ensure(root, "meshes");
        checks = ensure(root, "surface_checks");
        groups = ensure(manifest, "groups", true);
        ports = ensure(checks, "ports");
        runs = ensure(checks, "runs", true);
        size_t i, n;
        M item;
        yyjson_mut_arr_foreach(groups, i, n, item) {
            if (auto s =
                    yyjson_mut_get_str(yyjson_mut_is_str(item) ? item : yyjson_mut_obj_get(item, "name")))
                declared.insert(s);
        }
        yyjson_mut_arr_foreach(objects, i, n,
                               item) if (auto s = yyjson_mut_get_str(yyjson_mut_obj_get(item, "name")))
            names.insert(s);
    }
    void str(M v, const char* key, const std::string& s) {
        yyjson_mut_obj_add_strcpy(d, v, key, s.c_str());
    }
    void vec(M v, const char* key, P p) {
        auto a = yyjson_mut_obj_add_arr(d, v, key);
        for (double x : {p.x, p.y, p.z})
            yyjson_mut_arr_add_real(d, a, x);
    }
    M entry(M dest, const std::string& key) {
        require(!yyjson_mut_obj_get(dest, key.c_str()), "duplicate " + key);
        auto v = yyjson_mut_obj(d);
        yyjson_mut_obj_add(dest, yyjson_mut_strcpy(d, key.c_str()), v);
        return v;
    }
    void role(const std::string& name, const std::string& value) {
        auto roles = ensure(checks, "roles");
        require(!yyjson_mut_obj_get(roles, name.c_str()), "duplicate role: " + name);
        yyjson_mut_obj_add(roles, yyjson_mut_strcpy(d, name.c_str()), yyjson_mut_strcpy(d, value.c_str()));
    }
    M object(const std::string& name, P at, const std::vector<std::string>& membership,
             bool preset = false) {
        require(names.insert(name).second, "duplicate object: " + name);
        auto o = yyjson_mut_arr_add_obj(d, objects);
        str(o, "name", name);
        str(o, "class", "CK3dObject");
        vec(ensure(o, "transform"), "position", at);
        auto file = name + ".obj";
        str(ensure(o, "mesh"), "obj", file);
        out.fields[name] = field;
        if (!preset) {
            auto list = yyjson_mut_obj_add_arr(d, o, "groups");
            for (auto& g : membership) {
                yyjson_mut_arr_add_strcpy(d, list, g.c_str());
                if (declared.insert(g).second) str(yyjson_mut_arr_add_obj(d, groups), "name", g);
            }
        }
        return entry(meshes, file);
    }
    std::map<std::string, P> centers;
    void shape(std::string name, P at, core::MeshBuilder shape, const std::string& purpose,
               std::string preset = "stone_floor", bool receive = false) {
        require(shape.face_count() && shape.vertex_count() <= core::kMaxMeshVertices,
                "empty or oversized " + name);
        std::vector<std::string> membership;
        if (purpose != "decoration") {
            membership = game::catalog().group_presets.at(preset);
            if (purpose == "moving_deck") std::erase(membership, "Phys_Floors");
            if (purpose == "barrier") std::erase(membership, "Shadow");
        }
        // Projected stripes are the visible surface. Give them the same
        // shadow channel as the deck without creating a second collider.
        if (purpose == "decoration" && receive) membership.push_back("Shadow");
        centers[name] = at;
        if (purpose == "dynamic" || purpose == "rolling_weight") membership.clear();
        object(name, at, membership);
        role(name, purpose == "dynamic" ? "barrier" : purpose);
        if (purpose == "deck" || purpose == "moving_deck")
            yyjson_mut_arr_add_strcpy(d, ensure(checks, "receivers", true), name.c_str());
        for (auto& face : core::extract_faces(shape))
            if (face.material) out.materials.insert(*face.material);
        out.shapes.emplace(name + ".obj", std::move(shape));
    }
    void save_port(const std::string& id, const Port& p) {
        auto m = entry(ports, id);
        vec(m, "at", p.pose.at);
        vec(m, "forward", p.pose.forward);
        vec(m, "right", p.pose.right);
        vec(m, "up", p.pose.up);
        str(m, "section", p.section);
        str(m, "paving", p.paving);
        str(m, "edge", p.edge);
        yyjson_mut_obj_add_real(d, m, "width", p.width);
        yyjson_mut_obj_add_real(d, m, "depth", p.depth);
        yyjson_mut_obj_add_real(d, m, "gauge", p.gauge);
        yyjson_mut_obj_add_real(d, m, "clearance", p.clearance);
        auto a = yyjson_mut_obj_add_arr(d, m, "balls");
        for (auto& ball : p.balls)
            yyjson_mut_arr_add_strcpy(d, a, ball.c_str());
    }
};

struct End {
    std::string object;
    double lo, hi;
    bool start;
};
struct Deck {
    std::vector<core::Triangle> top;
    double depth, clearance;
};
struct Builder : Writer {
    using Writer::Writer;
    std::map<std::string, Port> points;
    std::map<std::string, std::vector<End>> ends;
    std::map<std::string, Deck> decks;
    std::string scope;
    void joint(const std::string& id, End a, End b) {
        double lo = std::max(a.lo, b.lo), hi = std::min(a.hi, b.hi);
        if (lo >= hi) return;
        require(a.start != b.start, "overlapping approaches at " + id);
        auto rim = points.at(id).ends();
        auto j = yyjson_mut_arr_add_obj(d, ensure(checks, "joints", true));
        str(j, "id", a.object + "/" + b.object);
        str(j, "left", a.object);
        str(j, "right", b.object);
        vec(j, "start", v_lerp(rim[0], rim[1], lo));
        vec(j, "end", v_lerp(rim[0], rim[1], hi));
    }
    Rim rim(const std::string& id, const std::string& name, bool start, std::string half) {
        require(half.empty() || half == "left" || half == "right", "expected left or right");
        End e{name, half == "right" ? .5 : 0., half == "left" ? .5 : 1., start};
        auto r = points.at(id).ends();
        for (auto prev : ends[id])
            joint(id, prev, e);
        ends[id].push_back(e);
        return {v_lerp(r[0], r[1], e.lo), v_lerp(r[0], r[1], e.hi)};
    }
    void overpass(std::string upper, std::string lower) {
        require(decks.contains(upper) && decks.contains(lower), "overpass needs two deck runs");
        auto& hi = decks.at(upper);
        auto& lo = decks.at(lower);
        bool crossed = false;
        for (auto& u : hi.top)
            for (auto& l : lo.top) {
                auto overlap = core::xz_tri_intersection(u.points, l.points);
                if (core::xz_poly_area(overlap) <= 1e-8) continue;
                crossed = true;
                for (auto q : overlap)
                    require(core::tri_y_at(u.points, q.x, q.y) - hi.depth -
                                    core::tri_y_at(l.points, q.x, q.y) >=
                                lo.clearance - 1e-5,
                            "insufficient clearance below " + upper);
            }
        require(crossed, "overpass decks do not cross");
    }
    void track(const std::string& name, const Port& a, const Port& b) {
        auto delta = v_sub(b.pose.at, a.pose.at);
        auto length = std::hypot(delta.x, delta.z);
        require(length > 1e-5, "zero length track");
        P f{delta.x / length, 0, delta.z / length};
        for (auto& p : {a, b})
            require(std::abs(v_dot(f, p.pose.right)) < 1e-5 && v_dot(p.pose.forward, f) > 0,
                    "skew sweep endpoint, use transition");
        auto m = object(name, {}, {}, true);
        auto s = ensure(m, "sweep");
        str(s, "kind", a.section == "rail" ? "rail" : "floor");
        vec(s, "origin", a.pose.at);
        yyjson_mut_obj_add_real(d, s, "yaw", std::atan2(-f.z, f.x) * 180 / std::numbers::pi);
        auto seg = yyjson_mut_arr_add_obj(d, ensure(s, "segments", true));
        vec(seg, "line", {length, 0, delta.y});
        auto series = [&](const char* key, double x, double y) {
            auto list = ensure(s, key, true);
            for (int i : {0, 1}) {
                auto row = yyjson_mut_arr_add_arr(d, list);
                yyjson_mut_arr_add_int(d, row, i);
                yyjson_mut_arr_add_real(d, row, i ? y : x);
            }
        };
        series("bank", std::asin(std::clamp(a.pose.right.y, -1., 1.)) * 180 / std::numbers::pi,
               std::asin(std::clamp(b.pose.right.y, -1., 1.)) * 180 / std::numbers::pi);
        if (a.section == "rail") {
            series("gauge", a.gauge, b.gauge);
            role(name, "rail");
        } else {
            series("width", a.width, b.width);
            series("depth", a.depth, b.depth);
            str(s, "paving", a.paving);
            role(name, "deck");
        }
    }
    void run(V spec) {
        auto name = scope + identifier(text(spec, "id"));
        auto qualify = [&](std::string s) { return scope + identifier(s); };
        auto from = qualify(text(spec, "from")), to = qualify(text(spec, "to"));
        auto kind = text(spec, "kind", "transition");
        if (kind == "connect") {
            auto m = object(name, {}, {}, true);
            auto c = ensure(m, "connect");
            str(c, "from", from + ".obj");
            str(c, "to", to + ".obj");
            return;
        }
        require(points.contains(from) && points.contains(to), "unknown port in " + name);
        auto& a = points.at(from);
        auto& b = points.at(to);
        require(a.section == b.section, "section mismatch at " + name);
        auto record = yyjson_mut_arr_add_obj(d, runs);
        str(record, "object", name);
        str(record, "from", from);
        str(record, "to", to);
        auto balls = ensure(record, "balls", true);
        for (auto& ball : a.balls)
            if (b.balls.contains(ball)) yyjson_mut_arr_add_strcpy(d, balls, ball.c_str());
        require(yyjson_mut_arr_size(balls) > 0, "incompatible ball sets at " + name);
        if (kind == "sweep" || a.section == "rail") {
            require(kind == "sweep" || kind == "transition", "unknown run kind");
            require(!yyjson_obj_get(spec, "marking") && !yyjson_obj_get(spec, "from_half") &&
                        !yyjson_obj_get(spec, "to_half") && a.edge == "open" && b.edge == "open",
                    "use a transition for markings, splits and guards");
            if (a.section != "rail") {
                rim(from, name, true, {});
                rim(to, name, false, {});
            }
            track(name, a, b);
            return;
        }
        require(kind == "transition" && std::abs(a.depth - b.depth) < 1e-6,
                "expected transition with matching depths");
        auto l = rim(from, name, true, text(spec, "from_half")),
             r = rim(to, name, false, text(spec, "to_half"));
        auto center = v_scale(v_add(v_add(l[0], l[1]), v_add(r[0], r[1])), .25);
        for (auto* e : {&l, &r})
            for (auto& p : *e)
                p = v_sub(p, center);
        auto paving = text(spec, "paving", a.paving);
        require(paving == "stone" || paving == "wood" || paving == "plain", "unknown paving");
        auto top = paving == "stone"  ? "Floor_Top_Flat"
                   : paving == "wood" ? "Floor_Wood"
                                      : "Floor_Top_Boderless";
        auto mesh = kit::build_transition(l, r, a.depth, top);
        auto triangles = core::read_obj_text(mesh.to_obj_text());
        Deck deck{{}, a.depth, std::max(a.clearance, b.clearance)};
        for (auto tri : triangles)
            if (tri.material == top) {
                for (auto& pt : tri.points)
                    pt = v_add(pt, center);
                deck.top.push_back(tri);
            }
        decks[name] = deck;
        auto purpose = text(spec, "role", "deck");
        require(purpose == "deck" || purpose == "moving_deck" || purpose == "decoration" ||
                    purpose == "barrier",
                "invalid run role");
        shape(name, center, std::move(mesh), purpose, paving == "wood" ? "wood_floor" : "stone_floor");
        if (auto marking = yyjson_obj_get(spec, "marking")) {
            require(yyjson_is_obj(marking) && purpose == "deck", "marking needs a fixed deck");
            double offset = number(marking, "offset", 0), width = number(marking, "width", .35);
            require(width > 0, "invalid stripe width");
            auto slice = [&](Rim q) {
                auto m = v_lerp(q[0], q[1], .5), side = v_unit(v_sub(q[1], q[0]));
                return Rim{v_add(m, v_scale(side, offset - width * .5)),
                           v_add(m, v_scale(side, offset + width * .5))};
            };
            auto ink =
                kit::build_transition(slice(l), slice(r), .1, text(marking, "material", "Floor_Wood"));
            auto faces = core::read_obj_text(ink.to_obj_text());
            faces.resize(2);
            // A skew sloping quad and its narrower stripe need not have
            // coincident triangulations. Only project onto this run's own top.
            double reach = .2;
            for (auto& f : faces)
                for (auto q : f.points)
                    for (auto& t : deck.top)
                        for (auto p : t.points)
                            reach = std::max(reach, std::abs(q.y + center.y - p.y) + .01);
            shape(name + "_mark", center, kit::project_marking(faces, triangles, .016, reach),
                  "decoration", "stone_floor", true);
        }
        auto edge = text(spec, "edge", a.edge);
        require(edge == "guard" || edge == "open", "invalid guard style");
        if (edge == "guard") {
            require(purpose == "deck", "guards need a fixed deck");
            kit::SculptMesh guard;
            // Cut both tubes on the port planes. Independent cylinders end
            // perpendicular to each run, leaving wedges at a bend or grade.
            auto ring = [](P foot, const Frame& frame, int k) {
                double angle = k * (std::numbers::pi / 4);
                return v_add(foot, v_add(v_scale(frame.up, .45 * (1 + std::sin(angle))),
                                         v_scale(frame.right, .45 * std::cos(angle))));
            };
            for (int i : {0, 1}) {
                auto u = v_add(l[i], v_scale(a.pose.up, .45)), v = v_add(r[i], v_scale(b.pose.up, .45));
                for (int k = 0; k < 8; ++k) {
                    auto x = ring(l[i], a.pose, k), y = ring(l[i], a.pose, k + 1),
                         p = ring(r[i], b.pose, k), q = ring(r[i], b.pose, k + 1);
                    guard.add_quad("Floor_Side", x, y, q, p, v_add(v_sub(x, u), v_sub(p, v)));
                    guard.add_triangle("Floor_Side", u, x, y, v_sub(u, v));
                    guard.add_triangle("Floor_Side", v, p, q, v_sub(v, u));
                }
            }
            shape(name + "_guard", center, std::move(guard.mesh()), "barrier");
        }
    }
    // A broad landing can span several disjoint docks. Test only the
    // actual deck rims, in world coordinates at both ends of travel.
    void docks(V banks, const std::string& deck, P home, P travel) {
        require(yyjson_arr_size(banks) == 2, "bridge banks must name the entry and exit landings");
        int found = 0;
        for (const auto& [id, uses] : ends)
            for (const auto& end : uses) {
                if (end.object != deck) continue;
                ++found;
                auto s = yyjson_arr_get(banks, end.start ? 0 : 1);
                require(yyjson_is_str(s), "expected bank name");
                auto bank = scope + identifier(yyjson_get_str(s));
                require(decks.contains(bank) && bank != deck, "unknown landing " + bank);
                auto role = yyjson_mut_get_str(yyjson_mut_obj_get(ensure(checks, "roles"), bank.c_str()));
                require(role && std::string_view(role) == "deck", "landing requires a fixed deck");
                auto rim = points.at(id).ends();
                for (bool away : {false, true}) {
                    auto delta = away ? travel : P{};
                    auto j = yyjson_mut_arr_add_obj(d, ensure(checks, "joints", true));
                    str(j, "id", deck + "/" + bank + (away ? "/away" : "/home"));
                    str(j, "left", bank);
                    str(j, "right", deck);
                    vec(j, "start", v_add(v_lerp(rim[0], rim[1], end.lo), delta));
                    vec(j, "end", v_add(v_lerp(rim[0], rim[1], end.hi), delta));
                    if (away) {
                        auto pos = yyjson_mut_obj_add_obj(d, j, "positions");
                        auto a = yyjson_mut_arr(d);
                        yyjson_mut_obj_add(pos, yyjson_mut_strcpy(d, deck.c_str()), a);
                        auto target = v_add(home, delta);
                        for (double x : {target.x, target.y, target.z})
                            yyjson_mut_arr_add_real(d, a, x);
                    }
                }
            }
        require(found == 2, "expected two bridge rims");
    }
    void machine(V def, V instance, const Frame& basis, double yaw) {
        auto bridge = yyjson_obj_get(def, "bridge"), weight = yyjson_obj_get(def, "counterweight"),
             lock = yyjson_obj_get(def, "lock");
        if (!bridge && !weight && !lock) return;
        require(yyjson_is_obj(bridge) && yyjson_is_obj(weight) && yyjson_is_obj(lock),
                "bridge requires counterweight and lock");
        const std::string deck = scope + identifier(text(bridge, "run"));
        auto r = yyjson_mut_get_str(yyjson_mut_obj_get(ensure(checks, "roles"), deck.c_str()));
        require(r && std::string_view(r) == "moving_deck" && decks.contains(deck),
                "bridge needs a moving_deck run");
        auto pos = [&](V v, const char* key) {
            auto name = scope + identifier(text(v, key));
            require(points.contains(name), "unknown mechanism port " + name);
            return points.at(name).pose.at;
        };
        auto programs = ensure(root, "room_programs", true);
        auto m = yyjson_mut_arr_add_obj(d, programs);
        str(m, "kind", "borrow_bridge");
        str(m, "id", scope + "Relay");
        str(m, "deck", deck);
        auto home = centers.at(deck);
        vec(m, "home", home);
        auto travel = basis.rotate(point(bridge, "travel"));
        vec(m, "away", v_add(home, travel));
        if (auto banks = yyjson_obj_get(bridge, "banks")) docks(banks, deck, home, travel);
        auto real = [&](const char* key, double x) { yyjson_mut_obj_add_real(d, m, key, x); };
        real("duration_ms", number(bridge, "duration_ms", 1400));
        auto size = point(lock, "size", {1.2, 5, 8});
        require(std::min({size.x, size.y, size.z}) > 0, "invalid gate size");
        auto closed = v_add(pos(lock, "at"), P{0, size.y * .5, 0});
        auto gate = scope + "Gate";
        kit::SculptMesh barrier;
        barrier.add_box("Floor_Stopper_Wood", {}, v_scale(size, .5), yaw);
        shape(gate, closed, std::move(barrier.mesh()), "dynamic");
        str(m, "gate", gate);
        vec(m, "closed", closed);
        vec(m, "open", v_add(closed, basis.rotate(point(lock, "travel", {0, size.y + 1, 0}))));
        double radius = number(weight, "radius", 1.65);
        require(radius >= .5 && radius <= 4, "invalid counterweight radius");
        auto spawn = v_add(pos(weight, "start"), P{0, radius + .05, 0});
        auto body = scope + "Weight";
        str(m, "weight", body);
        vec(m, "spawn", spawn);
        real("mass", number(weight, "mass", 3));
        kit::SculptMesh ball;
        auto vertex = [&](int i, int j) {
            double t = std::numbers::pi * (i / 10. - .5), a = std::numbers::pi * j / 10.;
            return v_scale(P{std::cos(t) * std::cos(a), std::sin(t), std::cos(t) * std::sin(a)}, radius);
        };
        for (int i = 0; i < 10; ++i)
            for (int j = 0; j < 20; ++j) {
                auto a = vertex(i, j), b = vertex(i, j + 1), c = vertex(i + 1, j + 1), e = vertex(i + 1, j);
                auto mat = i == 4 || i == 5 ? "Rail" : "Floor_Wood";
                if (i) ball.add_triangle(mat, a, b, c, c);
                if (i != 9) ball.add_triangle(mat, a, c, e, a);
            }
        shape(body, spawn, std::move(ball.mesh()), "rolling_weight");
        auto balls = yyjson_obj_get(instance, "weight_balls");
        if (!balls) balls = yyjson_obj_get(weight, "balls");
        if (balls)
            yyjson_mut_obj_add_val(d, m, "balls", yyjson_val_mut_copy(d, balls));
        else {
            auto a = ensure(m, "balls", true);
            for (auto b : {"Wood", "Paper", "Stone"})
                yyjson_mut_arr_add_str(d, a, b);
        }
        auto marker = [&](const char* key, P at, const char* material) {
            auto name = scope + key;
            str(m, key, name);
            kit::SculptMesh pad;
            pad.add_ring_prism(material, .015, .048, 1.2, 2.2, 24);
            shape(name, at, std::move(pad.mesh()), "decoration");
        };
        marker("key", pos(lock, "key"), "Floor_Top_Checkpoint");
        marker("socket", pos(weight, "socket"), "Floor_Trafo_Stone");
        marker("reset", pos(bridge, "reset"), "Rail");
        marker("recall", pos(bridge, "recall"), "Floor_Top_Checkpoint");
        real("seat_radius", std::hypot(radius, number(weight, "tolerance", 2.15)));
        real("reach", number(bridge, "reach", 3.7));
        double bound = 0;
        for (auto& tri : decks.at(deck).top)
            for (auto p : tri.points)
                bound = std::max(bound, v_dist(home, p));
        real("keep_out", bound + 2.1);
    }
    void reference(const std::string& name, P at) {
        require(names.insert(name).second, "duplicate reference " + name);
        auto o = yyjson_mut_arr_add_obj(d, objects);
        str(o, "name", name);
        str(o, "class", "CK3dObject");
        vec(ensure(o, "transform"), "position", at);
        yyjson_mut_obj_add_bool(d, o, "visible", false);
        out.fields[name] = field;
    }
    void assembly(const core::Machine& m) {
        if (m.trigger) reference(m.trigger->name, m.trigger->at);
        if (m.reset) reference(m.reset->name, m.reset->at);
        for (const auto& j : m.joints) {
            if (j.kind == "hinge" || j.kind == "slider") reference(j.name + "_Pivot", j.pivot);
            if (j.kind == "slider") reference(j.name + "_End", v_add(j.pivot, j.axis));
        }
        for (const auto& body : m.bodies) {
            kit::SculptMesh mesh;
            auto half = v_scale(body.size, .5);
            if (body.shape == "box") {
                mesh.add_box(body.material, {}, half, m.yaw);
            } else if (body.shape == "rod" && body.span) {
                mesh.add_cylinder(body.material, v_sub(body.span->first, body.center),
                                  v_sub(body.span->second, body.center), half.x, {}, 12, true);
            } else {
                mesh.add_cylinder(body.material, {0, -half.y, 0}, {0, half.y, 0}, half.x, {}, 20);
            }
            shape(body.name, body.center, std::move(mesh.mesh()), body.deck ? "moving_deck" : "dynamic",
                  body.material == "Floor_Wood" ? "wood_floor" : "stone_floor");
        }
    }
    Names machines;
    core::JsonDoc presets;
    void instantiate(V source, V spec, const Frame& basis, double yaw) {
        core::JsonMutDoc copy;
        auto doc = copy.get();
        auto id = scope + identifier(text(spec, "id"));
        require(machines.insert(id).second, "duplicate machine " + id);
        auto at = basis.world(point(spec, "at"));
        auto instance = yyjson_mut_obj(doc);
        yyjson_mut_doc_set_root(doc, instance);
        auto merge = [&](M dest, V data, bool placement) {
            Names seen;
            size_t i, n;
            V key, value;
            yyjson_obj_foreach(data, i, n, key, value) {
                auto field = identifier(std::string(yyjson_get_str(key), yyjson_get_len(key)));
                require(seen.insert(field).second, "duplicate machine field " + field);
                if (placement && (field == "id" || field == "at" || field == "yaw" || field == "type" ||
                                  field == "preset" || field == "overrides"))
                    continue;
                require(field != "id", "cannot rename a machine part");
                yyjson_mut_obj_put(dest, yyjson_mut_strcpy(doc, field.c_str()),
                                   yyjson_val_mut_copy(doc, value));
            }
        };
        auto builtin = yyjson_obj_get(spec, "preset");
        if (builtin || yyjson_obj_get(spec, "type")) {
            require(!builtin || !yyjson_obj_get(spec, "type"), "choose one machine template");
            if (builtin && !presets) {
                auto asset = core::load_asset_text("specs/machine_presets.json");
                require(asset.has_value(), "missing machine presets");
                presets = core::JsonDoc::parse(*asset);
            }
            auto name = identifier(text(spec, builtin ? "preset" : "type"));
            auto types = builtin ? presets.root() : yyjson_obj_get(source, "machine_types");
            auto base = yyjson_obj_get(types, name.c_str());
            require(yyjson_is_obj(base), "unknown machine template " + name);
            merge(instance, base, false);
        }
        if (yyjson_obj_get(spec, "unlock") && builtin) {
            yyjson_mut_obj_remove_key(instance, "trigger");
            yyjson_mut_obj_remove_key(instance, "reset");
        }
        merge(instance, spec, true);
        if (auto unlock = yyjson_mut_obj_get(instance, "unlock")) {
            require(yyjson_mut_is_str(unlock), "unlock requires a puzzle id");
            auto key = scope + identifier(std::string(yyjson_mut_get_str(unlock), yyjson_mut_get_len(unlock)));
            yyjson_mut_obj_remove_key(instance, "unlock");
            yyjson_mut_obj_add_strcpy(doc, instance, "unlock", key.c_str());
        }
        yyjson_mut_obj_add_strcpy(doc, instance, "id", id.c_str());
        auto position = yyjson_mut_obj_add_arr(doc, instance, "at");
        for (double x : {at.x, at.y, at.z}) yyjson_mut_arr_add_real(doc, position, x);
        yyjson_mut_obj_add_real(doc, instance, "yaw", yaw + number(spec, "yaw", 0));
        // Apply edits to an isolated copy. The expanded scripts.json remains
        // independent of the catalog used to author the scene.
        if (auto overrides = yyjson_obj_get(spec, "overrides")) {
            require(yyjson_is_obj(overrides), "expected part overrides");
            std::map<std::string, M> parts;
            for (auto list : {"bodies", "joints", "springs", "drives"}) {
                size_t i, n;
                M v;
                yyjson_mut_arr_foreach(yyjson_mut_obj_get(instance, list), i, n, v) {
                    auto name = yyjson_mut_obj_get(v, "id");
                    if (yyjson_mut_is_str(name)) parts[yyjson_mut_get_str(name)] = v;
                }
            }
            size_t i, n;
            V key, value;
            yyjson_obj_foreach(overrides, i, n, key, value) {
                auto name = identifier(std::string(yyjson_get_str(key), yyjson_get_len(key)));
                require(parts.contains(name) && yyjson_is_obj(value), "unknown or duplicate override " + name);
                merge(parts.at(name), value, false);
                parts.erase(name);
            }
        }
        auto expanded = core::JsonDoc::parse(copy.dump());
        assembly(core::Machine::parse(expanded.root()));
        yyjson_mut_arr_append(ensure(root, "machines", true), yyjson_val_mut_copy(d, expanded.root()));
    }
    std::map<std::string, std::string> originals;
    void details(V src, V def, const Frame& basis) {
        auto list = yyjson_obj_get(def, "details");
        if (!list) return;
        auto parent = field;
        each(list, [&](V spec, size_t i) {
            field = parent + "/details/" + std::to_string(i);
            auto id = scope + identifier(text(spec, "id"));
            auto file = text(spec, "mesh");
            require(yyjson_obj_get(yyjson_obj_get(yyjson_obj_get(src, "meshes"), file.c_str()), "sculpt"),
                    "expected a sculpt mesh for " + id);
            bool along = yyjson_obj_get(spec, "along");
            Names keys{"id", "mesh", "yaw", "offset"};
            if (along)
                keys.insert({"along", "edge", "spacing", "start", "end", "upright"});
            else
                keys.insert("at");
            size_t n, m;
            V key, value;
            yyjson_obj_foreach(spec, n, m, key, value) {
                std::string k(yyjson_get_str(key), yyjson_get_len(key));
                require(keys.erase(k) && !yyjson_is_null(value), "bad detail field " + k);
                if (k == "upright") require(yyjson_is_bool(value), "expected upright boolean");
                if (k == "edge") require(yyjson_is_str(value), "expected edge name");
            }
            std::vector<DetailFrame> poses;
            if (along) {
                require(scope.empty(), "place sweep arrays at scene level");
                poses = detail_frames(src, spec);
            } else
                poses.push_back({basis.world(point(spec, "at")), basis.forward, basis.up});
            auto offset = point(spec, "offset");
            auto yaw = number(spec, "yaw", 0);
            for (size_t j = 0; j < poses.size(); ++j) {
                const auto& pose = poses[j];
                auto right = v_unit(v_cross(pose.up, pose.forward));
                Frame local{pose.at, pose.forward, pose.up, right};
                auto name = along ? id + "_" + std::to_string(j) : id;
                require(names.insert(name).second, "duplicate detail " + name);
                auto obj = yyjson_mut_arr_add_obj(d, objects);
                str(obj, "class", "CK3dObject");
                str(obj, "name", name);
                auto mesh = ensure(obj, "mesh");
                if (originals.contains(file))
                    str(mesh, "of", originals.at(file));
                else {
                    str(mesh, "obj", file);
                    originals[file] = name;
                }
                auto matrix = yyjson_mut_obj_add_arr(d, ensure(obj, "transform"), "matrix");
                auto row = [&](P p, int w) {
                    for (auto coord : {p.x, p.y, p.z}) yyjson_mut_arr_add_real(d, matrix, coord);
                    yyjson_mut_arr_add_int(d, matrix, w);
                };
                row(local.rotate(core::v_turn_y({1, 0, 0}, yaw)), 0);
                row(local.up, 0);
                row(local.rotate(core::v_turn_y({0, 0, 1}, yaw)), 0);
                row(local.world(offset), 1);
                role(name, "decoration");
                out.fields[name] = field;
            }
        });
        field=parent;
    }
    void inlay(const std::string& name, Inlay mark) {
        object(name, mark.at, {"Shadow"});
        role(name, "decoration");
        out.materials.insert(mark.material);
        out.inlays.emplace(name + ".obj", std::move(mark));
    }
    void inlays(V def, const Frame& basis, double yaw) {
        auto list = yyjson_obj_get(def, "inlays");
        if (!list) return;
        auto parent = field;
        each(list, [&](V item, size_t i) {
            field = parent + "/inlays/" + std::to_string(i);
            Names keys{"id", "on", "material", "at", "yaw", "ring", "outline", "min_scale", "reach"};
            size_t z, count;
            V k, v;
            yyjson_obj_foreach(item, z, count, k, v) {
                std::string key(yyjson_get_str(k), yyjson_get_len(k));
                require(keys.erase(key) && !yyjson_is_null(v), "unsupported inlay field " + key);
            }
            Inlay mark;
            mark.at = basis.world(point(item, "at"));
            mark.yaw = yaw + number(item, "yaw", 0);
            mark.support = scope + identifier(text(item, "on"));
            mark.material = identifier(text(item, "material"));
            mark.reach = number(item, "reach", 1);
            mark.min_scale = number(item, "min_scale", 1);
            require(mark.reach > .016 && mark.reach <= 10 && mark.min_scale >= .1 && mark.min_scale <= 1,
                    "invalid inlay limits");
            auto pair = [](V p) {
                auto a = yyjson_arr_get(p, 0), b = yyjson_arr_get(p, 1);
                require(yyjson_arr_size(p) == 2 && yyjson_is_num(a) && yyjson_is_num(b),
                        "expected numeric pair");
                return core::Vec2d{yyjson_get_num(a), yyjson_get_num(b)};
            };
            auto ring = yyjson_obj_get(item, "ring"), outline = yyjson_obj_get(item, "outline");
            require(bool(ring) != bool(outline), "choose a ring or outline");
            if (ring) {
                auto radii = pair(ring);
                mark.inner = radii.x;
                mark.outer = radii.y;
                require(mark.inner > 0 && mark.outer > mark.inner, "invalid inlay radii");
            } else {
                require(yyjson_arr_size(outline) >= 3, "empty inlay polygon");
                yyjson_arr_foreach(outline, z, count, v) mark.outline.push_back(pair(v));
            }
            inlay(scope + identifier(text(item, "id")), std::move(mark));
        });
        field = parent;
    }
    void puzzles(V def, const Frame& basis) {
        auto specs = yyjson_obj_get(def, "puzzles");
        if (!specs) return;
        auto path = field;
        each(specs, [&](V spec, size_t index) {
            field = path + "/puzzles/" + std::to_string(index);
            auto p = core::Puzzle::parse(spec);
            p.id = scope + p.id;
            auto item = yyjson_val_mut_copy(d, spec);
            yyjson_mut_obj_remove_key(item, "id");
            str(item, "id", p.id);
            auto pads = yyjson_mut_obj_get(item, "pads");
            for (size_t i = 0; i < p.pads.size(); ++i) {
                auto& pad = p.pads[i];
                auto v = yyjson_mut_arr_get(pads, i);
                auto at = basis.world(pad.sensor.at);
                yyjson_mut_obj_remove_key(v, "at");
                vec(v, "at", at);
                auto qualify = [&](const char* key, const std::string& name) {
                    if (name.empty()) return;
                    yyjson_mut_obj_remove_key(v, key);
                    str(v, key, scope + name);
                };
                qualify("body", pad.sensor.body);
                qualify("port", pad.port);
                auto name = scope + pad.sensor.name;
                reference(name, at);
                for (size_t k = 0; k < pad.holds.size(); ++k) {
                    const auto& hold = pad.holds[k];
                    auto sensor = yyjson_mut_arr_get(yyjson_mut_obj_get(v, "holds"), k);
                    auto position = basis.world(hold.at);
                    yyjson_mut_obj_remove_key(sensor, "at");
                    yyjson_mut_obj_remove_key(sensor, "body");
                    vec(sensor, "at", position);
                    str(sensor, "body", scope + hold.body);
                    reference(scope + hold.name, position);
                }
                if (pad.marker_offset) {
                    kit::SculptMesh marker;
                    auto material = pad.sensor.balls.size() == 1 ? "Floor_Trafo_" + pad.sensor.balls[0]
                                                                  : "Floor_Top_Checkpoint";
                    auto radius = pad.sensor.radius * .8;
                    marker.add_ring_prism(material, .015, .048, radius * .65, radius, 32);
                    at.y += *pad.marker_offset;
                    shape(name + "_Ring", at, std::move(marker.mesh()), "decoration");
                }
            }
            yyjson_mut_arr_append(ensure(root, "puzzles", true), item);
        });
        field = path;
    }
    void expand(V src) {
        yyjson_mut_obj_remove_key(root, "puzzles");
        inlays(src, frame({}, {1, 0, 0}, {0, 1, 0}), 0);
        details(src, src, frame({}, {1, 0, 0}, {0, 1, 0}));
        puzzles(src, frame({}, {1, 0, 0}, {0, 1, 0}));
        yyjson_mut_obj_remove_key(root, "machines");
        if (auto specs = yyjson_obj_get(src, "machines"))
            each(specs, [&](V entry, size_t index) {
                field = "/machines/" + std::to_string(index);
                instantiate(src, entry, frame({}, {1, 0, 0}, {0, 1, 0}), 0);
            });
        if (!yyjson_obj_get(src, "rooms")) return;
        auto types = yyjson_obj_get(src, "room_types");
        auto rooms = yyjson_obj_get(src, "rooms");
        Names ids;
        for (int pass : {0, 1})
            each(rooms, [&](V instance, size_t index) {
                auto id = identifier(text(instance, "id"));
                scope = id + "_";
                auto type = identifier(text(instance, "type"));
                auto def = yyjson_obj_get(types, type.c_str());
                require(yyjson_is_obj(def), "unknown room type " + type);
                field = "/rooms/" + std::to_string(index);
                auto span = number(instance, "span", 1);
                require(span > 0, "invalid span");
                auto yaw = number(instance, "yaw", 0) * std::numbers::pi / 180;
                auto basis = frame(point(instance, "at"), {std::cos(yaw), 0, -std::sin(yaw)}, {0, 1, 0});
                if (!pass) {
                    require(ids.insert(id).second, "duplicate room " + id);
                    auto ports_spec = yyjson_obj_get(def, "ports");
                    require(yyjson_is_obj(ports_spec), "missing ports");
                    size_t i, n;
                    V key, value;
                    yyjson_obj_foreach(ports_spec, i, n, key, value) {
                        auto pname = scope + identifier(yyjson_get_str(key));
                        require(yyjson_is_obj(value), "port must be an object: " + pname);
                        auto p = port(value, basis, span);
                        require(points.emplace(pname, p).second, "duplicate port " + pname);
                        save_port(pname, p);
                    }
                } else {
                    each(yyjson_obj_get(def, "runs"), [&](V spec, size_t j) {
                        field = "/rooms/" + std::to_string(index) + " -> /room_types/" + type + "/runs/" +
                                std::to_string(j);
                        run(spec);
                    });
                    field = "/rooms/" + std::to_string(index) + " -> /room_types/" + type;
                    inlays(def, basis, number(instance, "yaw", 0));
                    details(src, def, basis);
                    puzzles(def, basis);
                    machine(def, instance, basis, yaw * 180 / std::numbers::pi);
                    if (auto rigs=yyjson_obj_get(def,"machines")) {
                        auto parent=field;
                        each(rigs,[&](V rig,size_t k){
                            field=parent+"/machines/"+std::to_string(k);
                            instantiate(src,rig,basis,number(instance,"yaw",0));
                        });
                        field=parent;
                    }
                    if (auto crossings = yyjson_obj_get(def, "overpasses"))
                        each(crossings, [&](V x, size_t) {
                            overpass(scope + text(x, "upper"), scope + text(x, "lower"));
                        });
                }
            });
        scope.clear();
        if (auto links = yyjson_obj_get(src, "room_links"))
            each(links, [&](V link, size_t j) {
                field = "/room_links/" + std::to_string(j);
                run(link);
            });
    }
};
} // namespace
RoomParts expand_rooms(V src) {
    Builder b(src);
    b.expand(src);
    b.out.expanded = core::JsonDoc::parse(b.doc.dump());
    return std::move(b.out);
}
} // namespace btk::route::detail
