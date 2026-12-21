#include "btk/core/puzzle.hpp"
#include <algorithm>
#include <bit>
#include <cmath>
#include <queue>
#include <stdexcept>

namespace btk::core {
namespace {
using V = yyjson_val*;
void require(bool ok, const std::string& message) {
    if (!ok) throw std::invalid_argument("puzzle: " + message);
}
void fields(V v, std::set<std::string_view> allowed) {
    require(yyjson_is_obj(v), "expected object");
    size_t i, n;
    V key, item;
    yyjson_obj_foreach(v, i, n, key, item) {
        std::string k(yyjson_get_str(key), yyjson_get_len(key));
        require(allowed.erase(k) && !yyjson_is_null(item), "unexpected or duplicate field " + k);
    }
}
std::string word(V v) {
    require(yyjson_is_str(v), "expected identifier");
    std::string s(yyjson_get_str(v), yyjson_get_len(v));
    require(!s.empty() && s.size() <= 64 &&
                s.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQR"
                                    "STUVWXYZ0123456789_") == s.npos,
            "invalid identifier " + s);
    return s;
}
std::string name(V v, const char* key) { return word(yyjson_obj_get(v, key)); }
double value(V v, double bound = 100000) {
    require(yyjson_is_num(v) && std::abs(yyjson_get_num(v)) <= bound, "bad coordinate or radius");
    return yyjson_get_num(v);
}
template <class F> void each(V a, size_t max, F f) {
    require(yyjson_arr_size(a) > 0 && yyjson_arr_size(a) <= max,
            "expected 1.." + std::to_string(max) + " entries");
    size_t i, n;
    V v;
    yyjson_arr_foreach(a, i, n, v) f(v);
}
void read_sensor(V v, MachineSensor& s) {
    auto coords = yyjson_obj_get(v, "at");
    require(yyjson_arr_size(coords) == 3, "expected xyz");
    s.at = {value(yyjson_arr_get(coords, 0)), value(yyjson_arr_get(coords, 1)),
            value(yyjson_arr_get(coords, 2))};
    s.radius = yyjson_obj_get(v, "radius") ? value(yyjson_obj_get(v, "radius"), 1000) : 3.;
    require(s.radius > 0, "nonpositive radius");
    if (yyjson_obj_get(v, "body")) s.body = name(v, "body");
}
} // namespace
std::set<std::string> Puzzle::required_bodies() const {
    std::set<std::string> bodies;
    for (const auto& pad : pads) {
        if (!pad.sensor.player()) bodies.insert(pad.sensor.body);
        for (const auto& hold : pad.holds) bodies.insert(hold.body);
    }
    return bodies;
}
std::string Puzzle::event(const std::string& from, const PuzzleStep& step) const {
    return id + ".press." + from + "." + pads.at(step.pad).id;
}
Puzzle Puzzle::parse(V spec) {
    Puzzle p;
    p.id = name(spec, "id");
    auto mode = name(spec, "mode");
    auto get = [&](const char* k) { return yyjson_obj_get(spec, k); };
    if (get("kind")) require(name(spec, "kind") == "puzzle", "bad program kind");
    std::set<std::string_view> keys{"kind", "id", "mode", "pads"};
    if (mode == "sequence")
        keys.insert("order");
    else if (mode == "count")
        keys.insert("count");
    else if (mode == "custom")
        keys.insert("transitions");
    else
        require(mode == "any" || mode == "all", "unknown mode " + mode);
    fields(spec, keys);
    std::map<std::string, size_t> index;
    each(get("pads"), 16, [&](V v) {
        fields(v, {"id", "port", "at", "radius", "balls", "body", "marker_offset", "holds"});
        PuzzlePad pad;
        pad.id = name(v, "id");
        require(index.emplace(pad.id, p.pads.size()).second, "duplicate pad " + pad.id);
        auto& s = pad.sensor;
        s.name = p.id + "_Pad_" + pad.id;
        read_sensor(v, s);
        if (auto holds = yyjson_obj_get(v, "holds")) {
            std::set<std::string> bodies{s.body};
            each(holds, 4, [&](V item) {
                fields(item, {"body", "at", "radius"});
                MachineSensor hold;
                hold.name = s.name + "_Hold" + std::to_string(pad.holds.size());
                read_sensor(item, hold);
                require(!hold.player() && bodies.insert(hold.body).second,
                        "expected distinct pressure bodies");
                pad.holds.push_back(hold);
            });
        }
        if (yyjson_obj_get(v, "port")) pad.port = name(v, "port");
        if (auto m = yyjson_obj_get(v, "marker_offset")) pad.marker_offset = value(m, 1000);
        if (auto balls = yyjson_obj_get(v, "balls")) {
            require(s.player(), "body pad cannot filter player types");
            std::set<std::string> valid{"Paper", "Wood", "Stone"};
            each(balls, 3, [&](V b) {
                auto ball = word(b);
                require(valid.erase(ball), "invalid or repeated ball " + ball);
                s.balls.push_back(ball);
            });
        }
        p.pads.push_back(pad);
    });
    auto lookup = [&](V v) {
        auto key = word(v);
        require(index.contains(key), "unknown pad " + key);
        return index.at(key);
    };
    p.states["start"];
    p.states["solved"];
    size_t edges = 0;
    auto connect = [&](std::string from, size_t pad, std::string to) {
        require(from != "solved", "solution must be terminal");
        auto& row = p.states[from];
        for (auto& existing : row) require(existing.pad != pad, "duplicate transition from " + from);
        row.push_back({pad, to});
        p.states[to];
        require(++edges <= 256, "too many transitions (max 256)");
    };
    size_t n = p.pads.size();
    if (mode == "custom") {
        each(get("transitions"), 256, [&](V v) {
            fields(v, {"from", "pad", "to"});
            connect(name(v, "from"), lookup(yyjson_obj_get(v, "pad")), name(v, "to"));
        });
    } else if (mode == "sequence") {
        std::vector<size_t> order;
        if (auto a = get("order"))
            each(a, 64, [&](V v) { order.push_back(lookup(v)); });
        else
            for (size_t i = 0; i < n; ++i) order.push_back(i);
        auto state = [&](size_t i) -> std::string {
            return i == 0 ? "start" : i == order.size() ? "solved" : "step" + std::to_string(i);
        };
        // Preserve the longest valid prefix after a wrong press, including
        // overlapping patterns.
        for (size_t i = 0; i < order.size(); ++i)
            for (size_t pad = 0; pad < n; ++pad) {
                std::vector<size_t> trial(order.begin(), order.begin() + i);
                trial.push_back(pad);
                size_t k = trial.size();
                while (k && !std::equal(trial.end() - k, trial.end(), order.begin())) --k;
                connect(state(i), pad, state(k));
            }
    } else {
        int count = mode == "all" ? int(n) : 1;
        if (mode == "count") {
            auto v = get("count");
            require(yyjson_is_int(v) && yyjson_get_sint(v) > 0 && yyjson_get_sint(v) <= int(n),
                    "invalid count");
            count = int(yyjson_get_sint(v));
        }
        auto state = [&](unsigned mask) -> std::string {
            if (!mask) return "start";
            return std::popcount(mask) == count ? "solved" : "set" + std::to_string(mask);
        };
        for (unsigned m = 0; m < (1u << n); ++m)
            if (std::popcount(m) < count)
                for (size_t pad = 0; pad < n; ++pad)
                    if (!(m & (1u << pad))) connect(state(m), pad, state(m | (1u << pad)));
    }
    return p;
}

PuzzleProof Puzzle::analyze() const {
    PuzzleProof out;
    using Paths = std::map<std::string, std::vector<std::string>>;
    auto paths = [&](size_t skip) {
        Paths result{{"start", {}}};
        std::queue<std::string> pending;
        pending.push("start");
        while (!pending.empty()) {
            auto from = pending.front();
            pending.pop();
            for (auto& t : states.at(from)) {
                if (t.pad == skip || result.contains(t.to)) continue;
                result[t.to] = result.at(from);
                result[t.to].push_back(pads[t.pad].id);
                pending.push(t.to);
            }
        }
        return result;
    };
    auto reached = paths(pads.size());
    if (reached.contains("solved")) {
        out.solution = reached.at("solved");
        for (size_t i = 0; i < pads.size(); ++i)
            if (!paths(i).contains("solved")) out.mandatory.push_back(pads[i].id);
    }
    std::set<std::string> win{"solved"};
    bool changed;
    do {
        changed = false;
        for (auto& [from, row] : states)
            for (auto& t : row)
                if (win.contains(t.to) && win.insert(from).second) changed = true;
    } while (changed);
    for (auto& [from, row] : states) {
        if (!reached.contains(from))
            out.unreachable.push_back(from);
        else if (!win.contains(from)) {
            if (out.trapped.empty() || reached.at(from).size() < out.counterexample.size())
                out.counterexample = reached.at(from);
            out.trapped.push_back(from);
        }
    }
    return out;
}
} // namespace btk::core
