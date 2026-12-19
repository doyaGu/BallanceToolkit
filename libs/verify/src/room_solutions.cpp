#include "btk/verify/room_trials.hpp"
#include "btk/route/progression.hpp"
#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>
namespace btk::verify {
namespace {
using V = yyjson_val*;
using M = yyjson_mut_val*;
using Path = std::vector<std::string>;
using P = core::Vec3d;
void require(bool b, const std::string& msg) {
    if (!b) throw std::invalid_argument("room solutions: " + msg);
}
V get(V v, const char* key) { return yyjson_obj_get(v, key); }
std::string str(V v, const char* key) {
    auto s = core::json_str(v, key);
    require(s && !s->empty(), std::string("expected ") + key);
    return std::string(*s);
}
template <class Fn> void each(V a, Fn fn) {
    require(yyjson_is_arr(a), "expected array");
    size_t i, n;
    V v;
    yyjson_arr_foreach(a, i, n, v) fn(v);
}
struct Planner {
    V setup, config, model, spec, bindings;
    std::string relay, room, reverse;
    core::JsonMutDoc doc;
    yyjson_mut_doc* d = doc.get();
    M root = yyjson_mut_obj(d), cases = yyjson_mut_obj_add_arr(d, root, "cases"),
      report = yyjson_mut_obj_add_obj(d, root, "solutions");
    std::map<std::string, V> edges;
    std::set<std::string> observed;
    explicit Planner(V checks, V suite)
        : setup(checks), config(get(suite, "solutions")), model(get(setup, "journey")),
          spec(get(model, "progression")), bindings(get(model, "bindings")), relay(str(config, "relay")),
          reverse(str(config, "reverse_edge")) {
        require(spec && relay.ends_with("_Relay"), "requires a compiled journey and a native relay");
        room = relay.substr(0, relay.size() - 6);
        yyjson_mut_doc_set_root(d, root);
        if (auto a = get(suite, "cases"))
            each(a, [&](V c) { yyjson_mut_arr_append(cases, yyjson_val_mut_copy(d, c)); });
        each(get(spec, "edges"), [&](V edge) {
            auto id = str(edge, "id");
            edges.emplace(id, edge);
            auto b = get(bindings, id.c_str());
            if (core::json_str(b, "relay") == relay || str(b, "action") == "respawn") observed.insert(id);
        });
    }
    void put(M o, const char* k, const std::string& s) { yyjson_mut_obj_add_strcpy(d, o, k, s.c_str()); }
    void array(M o, const char* k, const Path& path) {
        auto a = yyjson_mut_obj_add_arr(d, o, k);
        for (auto& id : path)
            yyjson_mut_arr_add_strcpy(d, a, id.c_str());
    }
    V binding(const std::string& id) {
        auto b = get(bindings, id.c_str());
        require(b, "unknown binding " + id);
        return b;
    }
    std::string ball(const Path& path, const Path& order) {
        std::string current, trial;
        auto update = [&](V a) {
            each(a, [&](V f) {
                std::string s = yyjson_get_str(f);
                if (s.starts_with("ball.")) current = s.substr(5);
            });
        };
        update(get(spec, "initial"));
        size_t i = 0;
        for (auto& id : path) {
            if (id == order[i]) {
                if (trial.empty()) trial = current;
                require(trial == current, "split trial at ball changes");
                if (++i == order.size()) break;
            }
            update(get(edges.at(id), "set"));
        }
        return trial;
    }
    void return_span(V launch, V target) {
        auto xyz = [](V a) {
            require(yyjson_arr_size(a) == 3, "return crossing requires XYZ coordinates");
            for (int i = 0; i < 3; ++i)
                require(yyjson_is_num(yyjson_arr_get(a, i)), "non-numeric return coordinate");
            return P{yyjson_get_num(yyjson_arr_get(a, 0)), yyjson_get_num(yyjson_arr_get(a, 1)),
                     yyjson_get_num(yyjson_arr_get(a, 2))};
        };
        auto ends = get(get(model, "deck_ports"), relay.c_str());
        auto a = position(str(ends, "from")), b = position(str(ends, "to"));
        auto axis = v_unit(v_sub(b, a));
        auto start = xyz(get(launch, "at"));
        if (auto offset = get(launch, "offset")) start = v_add(start, xyz(offset));
        require(v_dot(v_sub(start, b), axis) > 0 && v_dot(v_sub(xyz(target), a), axis) < -1.25 &&
                    v_dot(xyz(get(launch, "velocity")), axis) < 0,
                "return must launch from the far bank and land beyond the near rim");
    }
    void scenario(const char* label, Path order) {
        route::ProgressionQuery query{order, observed, {}};
        auto proof = route::analyze_progression(spec, {}, 50000, query);
        require(proof.shortest.has_value(),
                std::string("no completing path for ") + label + " " + proof.reason);
        auto witness = yyjson_mut_obj_add_obj(d, report, label);
        array(witness, "path", *proof.shortest);
        array(witness, "probed", order);
        auto c = yyjson_mut_arr_add_obj(d, cases);
        put(c, "id", label);
        put(c, "relay", relay);
        put(c, "ball", ball(*proof.shortest, order));
        auto steps = yyjson_mut_obj_add_arr(d, c, "steps");
        Path events;
        int time = 0;
        auto place = [&](V placement) {
            require(placement && !get(placement, "frame"),
                    "supply un-timed placements for push, clear, fall and crossing");
            auto step = yyjson_val_mut_copy(d, placement);
            require(yyjson_mut_is_obj(step) && get(placement, "at"), "placement needs at");
            yyjson_mut_obj_add_int(d, step, "frame", time);
            yyjson_mut_arr_append(steps, step);
        };
        auto pad = [&](const std::string& at) {
            auto step = yyjson_mut_arr_add_obj(d, steps);
            put(step, "at", at);
            yyjson_mut_obj_add_int(d, step, "frame", time);
        };
        int armed = 0;
        for (auto& id : order) {
            auto b = binding(id);
            auto action = str(b, "action");
            if (id == reverse) {
                auto crossing = get(config, "crossing");
                require(get(crossing, "velocity"), "return requires a launch velocity");
                place(crossing);
                auto target = get(config, "landing");
                return_span(crossing, target);
                auto delay = core::json_int(config, "landing_frame").value_or(90);
                require(delay > 5 && delay < 2000, "invalid landing frame");
                auto h = yyjson_mut_arr_add_obj(d, yyjson_mut_obj_add_arr(d, c, "holds"));
                yyjson_mut_obj_add_val(d, h, "center", yyjson_val_mut_copy(d, target));
                yyjson_mut_obj_add_int(d, h, "first", time + delay);
                yyjson_mut_obj_add_int(d, h, "last", time + delay + 1);
                yyjson_mut_obj_add_real(d, h, "tolerance", 1.25);
                time += int(delay) + 5;
            } else if (action == "respawn") {
                place(get(config, "fall"));
                time += 370;
                events.insert(events.end(), {"Ball Off", "Counter active"});
                armed = 0;
            } else if (action == "Recall") {
                pad(str(b, "at"));
                events.insert(events.end(), {"Recall", "Return", "Home"});
                time += travel() + 24;
            } else {
                require(action == "Weight" || action == "Key", "unknown operation " + id);
                if (action == "Weight") {
                    place(get(config, "push"));
                    time += 100;
                    if (auto follow = get(config, "follow")) {
                        place(follow);
                        time += 20;
                    }
                } else {
                    pad(str(b, "at"));
                    time += 25;
                }
                events.push_back(action);
                if (++armed == 2) {
                    place(get(config, "clear"));
                    time += travel() + 20;
                    events.insert(events.end(), {"Borrow", "Docked"});
                }
            }
        }
        array(c, "expect", events);
        yyjson_mut_obj_add_int(d, c, "frames", time + 25);
    }
    int travel() const {
        auto ms = core::json_num(get(model, "travel_ms"), relay.c_str());
        require(ms && *ms > 0 && *ms < 100000, "unavailable travel time for " + relay);
        return int(std::ceil(*ms / 16.667));
    }
    P position(const std::string& id) {
        auto ports = get(get(setup, "surface_checks"), "ports");
        auto p = get(get(ports, id.c_str()), "at");
        require(yyjson_arr_size(p) == 3, "unknown position " + id);
        return {yyjson_get_num(yyjson_arr_get(p, 0)), yyjson_get_num(yyjson_arr_get(p, 1)),
                yyjson_get_num(yyjson_arr_get(p, 2))};
    }
    struct Route {
        Path actions;
        std::vector<P> points;
    };
    Route route_path(V list) {
        Route result;
        std::string previous;
        each(list, [&](V op) {
            require(yyjson_is_str(op), "expected edge id");
            std::string id = yyjson_get_str(op);
            require(edges.contains(id), "unknown edge " + id);
            auto e = edges.at(id);
            auto from = str(e, "from");
            if (previous.empty())
                result.points.push_back(position(from));
            else
                require(from == previous, "discontinuous comparison route");
            previous = str(e, "to");
            result.points.push_back(position(previous));
            auto signature = str(binding(id), "action");
            for (auto field : {"needs", "excludes", "set", "clear"}) {
                signature += "/";
                each(get(e, field), [&](V f) { signature += std::string(yyjson_get_str(f)) + ","; });
            }
            result.actions.push_back(signature);
        });
        return result;
    }
    bool mirrored(V item) {
        auto a = route_path(get(item, "left")), b = route_path(get(item, "right"));
        if (a.actions != b.actions || a.points.size() < 3) return false;
        auto start = a.points.front(), end = a.points.back();
        if (v_dist(start, b.points.front()) > .01 || v_dist(end, b.points.back()) > .01) return false;
        auto axis = v_sub(end, start);
        axis.y = 0;
        if (v_len(axis) < .01) return false;
        axis = v_unit(axis);
        bool distinct = false;
        for (size_t i = 1; i + 1 < a.points.size(); ++i) {
            auto p = a.points[i], v = v_sub(p, start);
            v.y = 0;
            auto reflected = v_sub(p, v_scale(v_sub(v, v_scale(axis, v_dot(axis, v))), 2));
            if (v_dist(reflected, b.points[i]) > .01) return false;
            distinct |= v_dist(p, b.points[i]) > .01;
        }
        return distinct;
    }
    core::JsonDoc build() {
        auto base = route::analyze_progression(spec);
        require(base.status == "passed", "check progression first: " + base.status);
        auto key = room + ".Key.home", weight = room + ".Weight.home", recall = room + ".Recall.away";
        auto after = room + ".Weight.keyed";
        auto pad = str(binding(key), "at");
        auto outbound = str(binding(recall), "at");
        require(edges.contains(reverse) && str(edges.at(reverse), "from") == outbound &&
                    str(edges.at(reverse), "to") != outbound,
                "reverse edge must leave the recall pad");
        scenario("KeyFirst", {key, after});
        scenario("WeightFirst", {weight, room + ".Key.loaded"});
        scenario("Recover", {key, "respawn." + pad, key, after});
        scenario("Revisit", {key, after, recall, reverse});
        route::ProgressionQuery mutation;
        mutation.disabled.insert(recall);
        auto bad = route::analyze_progression(spec, {}, 50000, mutation);
        require(bad.status != "unavailable", "state budget exhausted for recall mutation");
        if (yyjson_is_true(get(config, "require_recall_trap")))
            require(bad.trapped_states > 0, "removing recall does not produce a deadlock in this model");
        auto m = yyjson_mut_obj_add_obj(d, report, "without_recall");
        put(m, "disabled", recall);
        yyjson_mut_obj_add_int(d, m, "trapped_states", bad.trapped_states);
        if (bad.shortest_trap) array(m, "shortest_trap", *bad.shortest_trap);
        auto duplicates = yyjson_mut_obj_add_arr(d, report, "mirrored_decisions");
        if (auto pairs = get(config, "compare"))
            each(pairs, [&](V pair) {
                if (mirrored(pair)) yyjson_mut_arr_append(duplicates, yyjson_val_mut_copy(d, pair));
            });
        return core::JsonDoc::parse(doc.dump());
    }
};
} // namespace
core::JsonDoc plan_room_solutions(V checks, V suite) { return Planner(checks, suite).build(); }
} // namespace btk::verify
