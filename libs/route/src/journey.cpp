#include "btk/route/journey.hpp"
#include "btk/route/progression.hpp"
#include "btk/core/bridge.hpp"
#include "btk/core/puzzle.hpp"
#include "scene_rooms.hpp"
#include <map>
#include <set>
#include <algorithm>
#include <stdexcept>
namespace btk::route {
namespace {
using V = yyjson_val*;
using M = yyjson_mut_val*;
using Names = std::set<std::string>;
const Names balls{"Paper", "Stone", "Wood"};
void check(bool ok, const std::string& why) {
    if (!ok) throw std::invalid_argument("journey: " + why);
}
V get(V v, const char* k) { return yyjson_obj_get(v, k); }
std::string name(V v, const char* k) {
    auto s = core::json_str(v, k);
    check(s && !s->empty() && s->find('\0') == s->npos, std::string("expected ") + k);
    return std::string(*s);
}
template <class F> void each(V a, F f) {
    if (!a) return;
    check(yyjson_is_arr(a), "expected array");
    size_t i, n;
    V v;
    yyjson_arr_foreach(a, i, n, v) f(v);
}
Names names(V o, const char* k, const std::string& local = "") {
    Names out;
    each(get(o, k), [&](V v) {
        check(yyjson_is_str(v) && yyjson_get_len(v) > 0, "invalid " + std::string(k));
        std::string s = yyjson_get_str(v);
        if (s.starts_with('.')) s = local + s;
        check(out.insert(s).second, "duplicate " + s);
    });
    return out;
}
void merge(Names& a, const Names& b) { a.insert(b.begin(), b.end()); }
struct Guard {
    Names need, block;
    void read(V v, const std::string& scope) {
        merge(need, names(v, "needs", scope));
        merge(block, names(v, "excludes", scope));
        if (get(v, "balls")) allow(names(v, "balls"));
    }
    void allow(const Names& allowed) {
        check(!allowed.empty(), "empty ball set");
        for (auto& b : allowed)
            check(balls.contains(b), "unknown ball " + b);
        for (auto& b : balls)
            if (!allowed.contains(b)) block.insert("ball." + b);
    }
};
struct Port {
    std::string room;
    int sector;
    Guard access, entry;
};
struct Edge {
    std::string id, from, to;
    Edge(std::string id, std::string from, std::string to)
        : id(std::move(id)), from(std::move(from)), to(std::move(to)) {}
    Guard guard;
    Names add, remove;
    bool optional = false, automatic = false;
    std::string action, relay;
    void ball(const std::string& b) {
        check(balls.contains(b), "unknown ball " + b);
        for (auto& v : balls)
            (v == b ? add : remove).insert("ball." + v);
    }
};
struct Model {
    V scene, journey;
    core::JsonMutDoc doc;
    yyjson_mut_doc* d = doc.get();
    M root = yyjson_mut_obj(d), spec = yyjson_mut_obj_add_obj(d, root, "progression"),
      bindings = yyjson_mut_obj_add_obj(d, root, "bindings"),
      regions = yyjson_mut_obj_add_obj(d, spec, "regions"),
      edges = yyjson_mut_obj_add_arr(d, spec, "edges");
    Names flags, custom, initial, used, ids;
    std::map<std::string, Port> ports;
    std::map<int, std::string> resets;
    Names persistent;
    std::map<std::string, std::string> held, locks;
    Model(V src) : scene(src), journey(get(scene, "journey")) {
        check(yyjson_is_obj(journey), "expected scene.journey");
        yyjson_mut_doc_set_root(d, root);
        custom = names(journey, "flags");
        initial = names(journey, "initial");
        for (auto& f : initial)
            check(custom.contains(f), "unregistered initial flag " + f);
        for (auto& b : balls)
            flags.insert("ball." + b);
        auto b = get(journey, "ball") ? name(journey, "ball") : "Wood";
        check(balls.contains(b), "unknown starting ball");
        initial.insert("ball." + b);
    }
    void strings(M o, const char* k, const Names& ss) {
        auto a = yyjson_mut_obj_add_arr(d, o, k);
        for (auto& s : ss)
            yyjson_mut_arr_add_strcpy(d, a, s.c_str());
    }
    void str(M o, const char* k, const std::string& s) { yyjson_mut_obj_add_strcpy(d, o, k, s.c_str()); }
    void use(const std::string& id) {
        check(ports.contains(id), "unknown logical port " + id);
        if (used.insert(id).second)
            yyjson_mut_obj_add(regions, yyjson_mut_strcpy(d, id.c_str()),
                               yyjson_mut_int(d, ports.at(id).sector));
    }
    void add(Edge e) {
        use(e.from);
        use(e.to);
        check(ids.insert(e.id).second, "duplicate operation " + e.id);
        auto& a = ports.at(e.from);
        auto& b = ports.at(e.to);
        check(e.action == "checkpoint" ? b.sector == a.sector + 1 : a.sector == b.sector,
              "crossing sectors requires a checkpoint: " + e.id);
        auto arrive = [&](const Guard& g) {
            for (auto& f : g.need)
                if (!e.add.contains(f)) {
                    check(!e.remove.contains(f), "arrival clears " + f);
                    e.guard.need.insert(f);
                }
            for (auto& f : g.block)
                if (!e.remove.contains(f)) {
                    check(!e.add.contains(f), "arrival sets forbidden " + f);
                    e.guard.block.insert(f);
                }
        };
        if (e.from != e.to) {
            if (held.contains(e.from)) e.remove.insert(held.at(e.from));
            arrive(b.access);
            if (a.room != b.room) arrive(b.entry);
        }
        auto m = yyjson_mut_arr_add_obj(d, edges);
        str(m, "id", e.id);
        str(m, "from", e.from);
        str(m, "to", e.to);
        strings(m, "needs", e.guard.need);
        strings(m, "excludes", e.guard.block);
        strings(m, "set", e.add);
        strings(m, "clear", e.remove);
        if (e.automatic) yyjson_mut_obj_add_bool(d, m, "automatic", true);
        if (e.optional) yyjson_mut_obj_add_bool(d, m, "optional", true);
        auto record = yyjson_mut_obj(d);
        yyjson_mut_obj_add(bindings, yyjson_mut_strcpy(d, e.id.c_str()), record);
        str(record, "action", e.action.empty() ? "walk" : e.action);
        if (!e.relay.empty()) str(record, "relay", e.relay);
        str(record, "at", e.to);
    }
    void passage(V v, const std::string& room, bool run) {
        check(yyjson_is_obj(v), "expected passage");
        auto prefix = room.empty() ? "" : room + "_";
        if (run) {
            auto w = get(v, "walk");
            check(!w || yyjson_is_bool(w), "walk must be boolean");
            if (!yyjson_is_true(w)) return;
            auto role = core::json_str(v, "role").value_or("deck");
            check(role == "deck" || role == "moving_deck", "non traversable run");
        }
        Edge e{prefix + name(v, "id"), prefix + name(v, "from"), prefix + name(v, "to")};
        e.guard.read(v, room);
        if (get(v, "through")) {
            auto gate = prefix + name(v, "through");
            check(locks.contains(gate), "expected puzzle-controlled machine " + gate);
            e.guard.need.insert(locks.at(gate));
        }
        if (run && core::json_str(v, "role") == "moving_deck") e.guard.block.insert(room + ".away");
        e.add = names(v, "set", room);
        e.remove = names(v, "clear", room);
        for (auto* list : {&e.add, &e.remove})
            for (auto& f : *list)
                check(custom.contains(f), "cannot write " + f);
        if (get(v, "become")) {
            e.ball(name(v, "become"));
            e.action = "transform";
        }
        if (get(v, "decision")) e.action = "choose:" + name(v, "decision");
        check(!get(v, "both") || yyjson_is_bool(get(v, "both")), "both must be boolean");
        add(e);
        if (yyjson_is_true(get(v, "both"))) {
            std::swap(e.from, e.to);
            e.id += ".back";
            add(e);
        }
    }
    void puzzles() {
        Names keys;
        each(get(scene, "puzzles"), [&](V entry) {
            auto p = core::Puzzle::parse(entry);
            check(keys.insert(p.id).second, "duplicate puzzle " + p.id);
            auto state = [&](const std::string& s) { return p.id + "." + s; };
            for (auto& [s, row] : p.states) {
                check(flags.insert(state(s)).second, "reserved puzzle state " + state(s));
                persistent.insert(state(s));
            }
            initial.insert(state("start"));
            for (auto& pad : p.pads) {
                auto at = pad.port;
                check(ports.contains(at), "bind pad to an interaction port " + pad.sensor.name);
                auto latch = p.id + ".held." + pad.id;
                check(held.emplace(at, latch).second, "ambiguous pad port " + at);
                flags.insert(latch);
                use(at);
                if (pad.sensor.player()) {
                    auto pos = get(get(get(get(scene, "surface_checks"), "ports"), at.c_str()), "at");
                    auto coord = [&](size_t i) { return yyjson_get_num(yyjson_arr_get(pos, i)); };
                    core::Vec3d center{coord(0), coord(1) + 2, coord(2)};
                    check(yyjson_arr_size(pos) == 3 &&
                              core::v_dist(center, pad.sensor.at) < pad.sensor.radius,
                          "player port outside sensor " + pad.sensor.name);
                }
            }
            for (auto& [from, row] : p.states) {
                for (auto& t : row) {
                    const auto& pad = p.pads[t.pad];
                    Edge e{p.event(from, t), pad.port, pad.port};
                    // A body placement is an abstract action. Only playback proves simultaneous contact.
                    e.automatic = pad.sensor.player() && pad.holds.empty();
                    e.action = e.automatic ? "press" : "place";
                    e.optional = true;
                    e.relay = p.id;
                    e.guard.need.insert(state(from));
                    e.guard.block.insert(held.at(pad.port));
                    if (!pad.sensor.balls.empty())
                        e.guard.allow(Names(pad.sensor.balls.begin(), pad.sensor.balls.end()));
                    e.add.insert(held.at(pad.port));
                    if (t.to != from) {
                        e.remove.insert(state(from));
                        e.add.insert(state(t.to));
                    }
                    add(e);
                }
            }
        });
        each(get(scene, "machines"), [&](V v) {
            auto m = core::Machine::parse(v);
            if (m.unlock.empty()) return;
            check(keys.contains(m.unlock), "unknown puzzle " + m.unlock);
            locks.emplace(m.id, m.unlock + ".solved");
        });
    }
    void native(V def, const std::string& id, const core::BridgeProgram& p) {
        auto times = yyjson_mut_obj_get(root, "travel_ms");
        if (!times) times = yyjson_mut_obj_add_obj(d, root, "travel_ms");
        yyjson_mut_obj_add(times, yyjson_mut_strcpy(d, p.id.c_str()), yyjson_mut_real(d, p.duration_ms));
        using S = core::BridgeState;
        using T = core::BridgeTest;
        auto decks = yyjson_mut_obj_get(root, "deck_ports");
        if (!decks) decks = yyjson_mut_obj_add_obj(d, root, "deck_ports");
        each(get(def, "runs"), [&](V run) {
            if (id + "_" + name(run, "id") != p.deck) return;
            auto ends = yyjson_mut_obj(d);
            yyjson_mut_obj_add(decks, yyjson_mut_strcpy(d, p.id.c_str()), ends);
            for (auto k : {"from", "to"})
                str(ends, k, id + "_" + name(run, k));
        });
        auto key = id + ".key", load = id + ".loaded", away = id + ".away";
        for (auto f : {key, load, away})
            flags.insert(f);
        auto bits = [&](S state) {
            Names out;
            if (state == S::keyed || state == S::away) out.insert(key);
            if (state == S::loaded || state == S::away) out.insert(load);
            if (state == S::away) out.insert(away);
            return out;
        };
        // Collapse only the automatic clear-deck and travel steps. A logical
        // operation ends at rest. The IVP trial still checks intermediate events.
        for (auto state : {S::home, S::keyed, S::loaded, S::away}) {
            for (auto rule : core::bridge_rules().at(static_cast<size_t>(state))) {
                auto at = id + "_" +
                          (rule.test == T::key ? name(get(def, "lock"), "key")
                           : rule.test == T::load
                               ? name(get(def, "counterweight"), "socket")
                               : name(get(def, "bridge"), rule.test == T::reset ? "reset" : "recall"));
                if (!used.contains(at)) continue;
                auto next = rule.next;
                if (next == S::armed || next == S::returning) {
                    const auto& pending = core::bridge_rules().at(static_cast<size_t>(next));
                    auto move = std::find_if(pending.begin(), pending.end(),
                                             [](auto r) { return r.test == T::clear; });
                    check(move != pending.end(), "missing automatic bridge transition");
                    next = move->next;
                }
                if (next == state) continue;
                auto before = bits(state), after = bits(next);
                Edge e{id + "." + rule.event + "." +
                           (state == S::home     ? "home"
                            : state == S::keyed  ? "keyed"
                            : state == S::loaded ? "loaded"
                                                 : "away"),
                       at, at};
                e.optional = true;
                e.action = rule.event;
                e.relay = p.id;
                for (auto f : {key, load, away}) {
                    (before.contains(f) ? e.guard.need : e.guard.block).insert(f);
                    if (before.contains(f) != after.contains(f))
                        (after.contains(f) ? e.add : e.remove).insert(f);
                }
                if (rule.test == T::load) e.guard.allow(Names(p.balls.begin(), p.balls.end()));
                add(e);
            }
        }
    }
    void checkpoints(const std::string& start) {
        // Sector is the loaded retail sector, not the room visit number.
        // A one-way checkpoint owns the only transition to the next sector.
        check(ports.at(start).sector == 1, "start outside sector 1");
        resets.emplace(1, start);
        flags.insert("checkpoint.1");
        initial.insert("checkpoint.1");
        each(get(journey, "checkpoints"), [&](V item) {
            Edge e{name(item, "id"), name(item, "from"), name(item, "to")};
            use(e.from);
            use(e.to);
            auto n = ports.at(e.to).sector;
            check(!get(item, "both") && resets.emplace(n, e.to).second,
                  "duplicate or reversible checkpoint");
            auto flag = "checkpoint." + std::to_string(n);
            e.guard.read(item, "");
            flags.insert(flag);
            e.add.insert(flag);
            e.action = "checkpoint";
            add(e);
        });
        for (auto& p : used)
            check(resets.contains(ports.at(p).sector), "missing checkpoint for " + p);
    }
    void respawns() {
        auto death = get(journey, "respawn");
        if (!death) return;
        check(yyjson_is_obj(death), "respawn must be an object");
        auto keep = names(death, "retain");
        for (auto& f : keep)
            check(custom.contains(f), "only declared puzzle flags can survive death: " + f);
        for (const auto& at : used) {
            auto sector = ports.at(at).sector;
            Edge e{"respawn." + at, at, resets.at(sector)};
            e.action = "respawn";
            e.optional = true;
            for (auto& f : flags) {
                if (persistent.contains(f) || keep.contains(f) || f.starts_with("checkpoint.") || f.starts_with("ball.")) continue;
                (initial.contains(f) ? e.add : e.remove).insert(f);
            }
            // By default the current ball survives. A declared reset ball
            // describes a level-specific respawn contract.
            if (get(death, "ball")) e.ball(name(death, "ball"));
            add(e);
        }
    }
    core::JsonDoc build() {
        std::map<std::string, V> defs;
        each(get(scene, "rooms"), [&](V r) {
            auto id = name(r, "id");
            auto def = get(get(scene, "room_types"), name(r, "type").c_str());
            defs[id] = def;
            auto sector = core::json_int(r, "sector").value_or(1);
            check(sector >= 1 && sector <= 999 && (!get(r, "sector") || yyjson_is_int(get(r, "sector"))),
                  "invalid sector");
            Guard entry;
            entry.read(def, id);
            entry.read(r, id);
            size_t i, n;
            V k, v;
            yyjson_obj_foreach(get(def, "ports"), i, n, k, v) {
                Port port{id, int(sector), {}, entry};
                port.access.read(v, id);
                ports.emplace(id + "_" + yyjson_get_str(k), port);
            }
        });
        auto start = name(journey, "start");
        use(start);
        str(spec, "start", start);
        auto finish = names(journey, "finish");
        strings(spec, "finish", finish);
        for (auto& f : finish)
            use(f);
        puzzles();
        for (auto& [id, def] : defs) {
            each(get(def, "runs"), [&](V v) { passage(v, id, true); });
            each(get(def, "passages"), [&](V v) { passage(v, id, false); });
        }
        each(get(scene, "room_links"), [&](V v) { passage(v, "", true); });
        each(get(journey, "passages"), [&](V v) { passage(v, "", false); });
        std::set<int> extensions;
        each(get(journey, "extensions"), [&](V v) {
            auto i = core::json_int(v, "graph").value_or(-1);
            check(i >= 0 && size_t(i) < yyjson_arr_size(get(scene, "graphs")) &&
                      extensions.insert(int(i)).second,
                  "invalid extension index");
            check(yyjson_arr_size(get(v, "passages")) > 0, "script needs explicit passages");
            each(get(v, "passages"), [&](V step) {
                check(get(step, "needs") || get(step, "excludes") || get(step, "set") || get(step, "clear"),
                      "script needs explicit conditions");
                passage(step, "", false);
            });
        });
        check(extensions.size() == yyjson_arr_size(get(scene, "graphs")),
              "supply journey.extensions for every custom graph");
        checkpoints(start);
        each(get(scene, "room_programs"), [&](V v) {
            auto p = core::BridgeProgram::parse(v);
            auto id = p.id.substr(0, p.id.size() - 6);
            native(defs.at(id), id, p);
        });
        for (auto& f : custom)
            check(!f.starts_with("checkpoint.") && !f.starts_with("ball.") && flags.insert(f).second,
                  "reserved flag " + f);
        respawns();
        for (auto g : {ports.at(start).access, ports.at(start).entry}) {
            for (auto& f : g.need)
                check(initial.contains(f), "start requires " + f);
            for (auto& f : g.block)
                check(flags.contains(f) && !initial.contains(f), "invalid start exclusion " + f);
        }
        strings(spec, "flags", flags);
        strings(spec, "initial", initial);
        auto out = core::JsonDoc::parse(doc.dump());
        // Parse even unreachable guards before publishing. Limit expansion to one state.
        (void)analyze_progression(get(out.root(), "progression"), std::nullopt, 1);
        return out;
    }
};
} // namespace
core::JsonDoc analyze_puzzles(V scene) {
    auto parts = detail::expand_rooms(scene);
    auto src = parts.expanded.root();
    check(yyjson_arr_size(get(src, "puzzles")) > 0, "scene has no puzzles");
    core::JsonMutDoc doc;
    auto d = doc.get();
    auto root = yyjson_mut_obj(d);
    yyjson_mut_doc_set_root(d, root);
    auto list = yyjson_mut_obj_add_arr(d, root, "puzzles");
    yyjson_mut_obj_add_str(d, root, "scope", "input sequences independent of physical reachability");
    bool ok = true;
    Names ids, bodies;
    std::map<std::string, std::vector<std::string>> gates;
    each(get(src, "machines"), [&](V entry) {
        auto m = core::Machine::parse(entry);
        if (!m.unlock.empty()) gates[m.unlock].push_back(m.id);
        for (auto& part : m.bodies)
            if (!part.fixed) bodies.insert(part.name);
    });
    each(get(src, "puzzles"), [&](V entry) {
        auto p = core::Puzzle::parse(entry);
        check(ids.insert(p.id).second, "duplicate puzzle " + p.id);
        for (const auto& body : p.required_bodies())
            check(bodies.contains(body), "invalid body " + body);
        auto proof = p.analyze();
        auto o = yyjson_mut_arr_add_obj(d, list);
        yyjson_mut_obj_add_strcpy(d, o, "id", p.id.c_str());
        yyjson_mut_obj_add_uint(d, o, "states", p.states.size());
        yyjson_mut_obj_add_str(d, o, "status", proof.valid() ? "passed" : "failed");
        auto emit = [&](const char* key, const std::vector<std::string>& strings) {
            auto arr = yyjson_mut_obj_add_arr(d, o, key);
            for (auto& s : strings) yyjson_mut_arr_add_strcpy(d, arr, s.c_str());
        };
        emit("shortest", proof.solution);
        emit("mandatory", proof.mandatory);
        emit("unreachable", proof.unreachable);
        emit("trapped", proof.trapped);
        emit("shortest_trap", proof.counterexample);
        auto required = p.required_bodies();
        emit("contact_bodies", std::vector<std::string>(required.begin(), required.end()));
        emit("unlocks", gates[p.id]);
        if (proof.valid()) {
            auto contract = yyjson_mut_obj_add_obj(d, o, "replay");
            yyjson_mut_obj_add_strcpy(d, contract, "id", p.id.c_str());
            yyjson_mut_obj_add_bool(d, contract, "solved", true);
            auto presses = yyjson_mut_obj_add_arr(d, contract, "presses");
            std::string state = "start";
            for (auto& id : proof.solution) {
                yyjson_mut_arr_add_strcpy(d, presses, (state + "." + id).c_str());
                for (const auto& step : p.states.at(state)) {
                    if (p.pads[step.pad].id == id) {
                        state = step.to;
                        break;
                    }
                }
            }
            auto drives = yyjson_mut_obj_add_arr(d, contract, "drives");
            for (auto& id : gates[p.id]) yyjson_mut_arr_add_strcpy(d, drives, id.c_str());
        }
        ok &= proof.valid();
    });
    for (auto& [key, targets] : gates) check(ids.contains(key), "missing puzzle " + key);
    yyjson_mut_obj_add_str(d, root, "status", ok ? "passed" : "failed");
    return core::JsonDoc::parse(doc.dump());
}
core::JsonDoc detail::compile_expanded_journey(V scene) { return Model(scene).build(); }
core::JsonDoc compile_journey(V scene) {
    check(get(scene, "rooms"), "rooms required");
    auto parts = detail::expand_rooms(scene);
    return Model(parts.expanded.root()).build();
}
} // namespace btk::route
