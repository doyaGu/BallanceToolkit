#include "btk/verify/traces.hpp"
#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <stdexcept>

namespace btk::verify {
bool nearby_change(const TraceRow& prev, const TraceRow& next, const PacingOptions& opts) {
    auto player = [](std::string_view name) {
        if (name.starts_with("Ball_")) name.remove_prefix(5);
        return name == "Wood" || name == "Paper" || name == "Stone";
    };
    if (next.frame <= prev.frame || !player(prev.object_name) || !player(next.object_name) ||
        next.object_name == prev.object_name)
        return false;
    auto distance = v_dist(prev.pos, next.pos);
    if (next.frame - prev.frame <= 2) return distance <= 2;
    // A physicalized ball leaves the IVP log for the transformation animation.
    // Bridge only the spatial identity, never the missing movement samples.
    if (next.frame - prev.frame > 240 || distance > 5) return false;
    bool start = false, resume = false;
    for (auto& [frame, name] : opts.events) {
        if (frame < prev.frame - 5 || frame > next.frame) continue;
        if (name == "Ball Off" || name == "Checkpoint reached") return false;
        if (name == "Trafo" && frame <= prev.frame + 5) start = true;
        if (name == "BallNav activate" && frame >= next.frame - 5) resume = true;
    }
    return start && resume;
}
namespace {
struct Beat {
    std::string kind, id;
};
using Rules = std::map<std::string, Beat>;
Rules rules(const PacingOptions& opts) {
    Rules table = {{"Checkpoint reached", {"checkpoint", "checkpoint"}}, {"Ball Off", {"failure", "fall"}}};
    if (!opts.beats) return table;
    auto doc = core::JsonDoc::parse_file(*opts.beats);
    if (!yyjson_arr_size(doc.root())) throw std::invalid_argument("expected nonempty event annotations");
    std::set<std::string> seen;
    size_t i, n;
    yyjson_val* v;
    yyjson_arr_foreach(doc.root(), i, n, v) {
        auto name = std::string(core::json_str(v, "signal").value_or(""));
        Beat b{std::string(core::json_str(v, "kind").value_or("")),
               std::string(core::json_str(v, "id").value_or(name))};
        if (name.empty() || b.id.empty() || !seen.insert(name).second ||
            (b.kind != "decision" && b.kind != "mechanic" && b.kind != "failure" &&
             b.kind != "checkpoint" && b.kind != "requirement"))
            throw std::invalid_argument("invalid or duplicate beat annotation");
        table[name] = b;
    }
    return table;
}
// Count observed paths through authored choices. Speed, steering corrections
// and repeated signals at the same choice do not create additional paths.
void add_orders(yyjson_mut_doc* d, yyjson_mut_val* root, const PacingOptions& opts, const Rules& table) {
    std::map<std::vector<std::string>, int> orders;
    std::set<std::filesystem::path> seen;
    std::string digest, ball;
    core::Vec3d start{};
    for (auto& dir : opts.solutions) {
        if (!seen.insert(std::filesystem::canonical(dir)).second)
            throw std::invalid_argument("duplicate solution");
        auto doc = core::JsonDoc::parse_file(dir / "result.json");
        auto hash = core::json_str(doc.root(), "map_sha256").value_or("");
        auto finish = core::json_int(doc.root(), "finish").value_or(-1);
        auto rows = read_trace_csv(dir / "steer.csv");
        auto falls = yyjson_obj_get(doc.root(), "falls");
        if (rows.size() < 2 || hash.empty() || finish != rows.back().frame || !yyjson_is_arr(falls) ||
            yyjson_arr_size(falls))
            throw std::invalid_argument("solution requires a complete zero-fall trace");
        if (digest.empty()) {
            digest = hash;
            start = rows.front().pos;
            ball = rows.front().object_name;
        }
        if (hash != digest || ball != rows.front().object_name || !(v_dist(start, rows.front().pos) < 2))
            throw std::invalid_argument("different solution map, starting material or position");
        std::vector<std::string> order;
        int previous = rows.front().frame;
        bool finished = false;
        size_t i, n;
        yyjson_val* pair;
        yyjson_arr_foreach(yyjson_obj_get(doc.root(), "signals"), i, n, pair) {
            auto f = yyjson_arr_get(pair, 0), name = yyjson_arr_get(pair, 1);
            if (!yyjson_is_int(f) || !yyjson_is_str(name) || yyjson_get_sint(f) < previous ||
                yyjson_get_sint(f) > finish)
                throw std::invalid_argument("invalid solution event order");
            previous = static_cast<int>(yyjson_get_sint(f));
            std::string key = yyjson_get_str(name);
            if (key == "Level_Finish" && previous == finish) finished = true;
            auto it = table.find(key);
            if (it != table.end() && it->second.kind == "decision" &&
                (order.empty() || order.back() != it->second.id))
                order.push_back(it->second.id);
        }
        if (!finished || order.empty()) throw std::invalid_argument("missing finish or annotated choices");
        ++orders[order];
    }
    auto array = yyjson_mut_obj_add_arr(d, root, "observed_orders");
    for (auto& [order, count] : orders) {
        auto entry = yyjson_mut_arr_add_obj(d, array);
        yyjson_mut_obj_add_int(d, entry, "runs", count);
        auto steps = yyjson_mut_obj_add_arr(d, entry, "steps");
        for (auto& id : order)
            yyjson_mut_arr_add_strcpy(d, steps, id.c_str());
    }
}
struct Window {
    int changes = 0, coast = 0, sampled = 0, turns = 0, signals = 0;
    double distance = 0;
};
struct Marker {
    int first, last;
    std::string type, label;
};
struct Stats {
    int transitions = 0, changes = 0, coast = 0, turns = 0, longest = 0, stopped = 0;
    bool controls = true;
    std::map<int, Window> windows;
    std::vector<Marker> marks;
    double distance = 0;
};

// Fit successive one-unit chords. Insignificant steering jitter and a
// stationary ball must not split or extend long straight sections.
Stats measure(const std::vector<TraceRow>& rows, double dt, double minimum, const PacingOptions& opts) {
    if (rows.size() < 2) throw std::invalid_argument("pacing needs at least two samples");
    Stats r;
    int bin = std::max(1, int(std::min(1e8, std::round(10 / dt))));
    size_t anchor = 0, start = 0;
    core::Vec3d heading{};
    int coast_start = -1;
    std::vector<std::pair<int, std::string>> presses;
    auto straight = [&](size_t end) {
        if (v_len(heading) > 0) {
            int length = rows[end].frame - rows[start].frame;
            r.longest = std::max(r.longest, length);
            if (length * dt >= minimum)
                r.marks.push_back({rows[start].frame, rows[end].frame, "straight", ""});
        }
        heading = {};
    };
    auto flush = [&](int end) {
        if (coast_start >= 0 && (end - coast_start) * dt >= minimum)
            r.marks.push_back({coast_start, end, "no_input", ""});
        coast_start = -1;
        // A repeated sequence of input transitions, independent of hold duration.
        for (size_t i = 0; i + 3 <= presses.size();) {
            size_t best = 0, period = 0;
            for (size_t k = 1; k <= 6 && i + 3 * k <= presses.size(); ++k) {
                size_t j = i + k;
                while (j < presses.size() && presses[j].second == presses[i + (j - i) % k].second)
                    ++j;
                size_t count = (j - i) / k;
                if (count >= 3 && k * count > best) {
                    best = k * count;
                    period = k;
                }
            }
            if (!best) {
                ++i;
                continue;
            }
            std::string pattern;
            for (size_t j = 0; j < period; ++j)
                pattern += (j ? " " : "") + presses[i + j].second;
            if ((presses[i + best - 1].first - presses[i].first) * dt >= minimum)
                r.marks.push_back({presses[i].first, presses[i + best - 1].first, "repeat",
                                   pattern + " x" + std::to_string(best / period)});
            i += best;
        }
        presses.clear();
    };
    for (size_t i = 1; i < rows.size(); ++i) {
        auto& prev = rows[i - 1];
        auto& cur = rows[i];
        if (prev.frame < 0 || cur.frame <= prev.frame || !std::isfinite(v_len(cur.pos)) ||
            !std::isfinite(v_len(prev.pos)))
            throw std::invalid_argument("invalid pacing trace");
        if (!prev.has_input || !cur.has_input) r.controls = false;
        auto step = v_dist(cur.pos, prev.pos);
        if (cur.frame != prev.frame + 1 || step > 10 || cur.object_name != prev.object_name) {
            straight(i - 1);
            flush(prev.frame);
            start = anchor = i;
            if (nearby_change(prev, cur, opts))
                r.marks.push_back(
                    {cur.frame, cur.frame, "transform", prev.object_name + " to " + cur.object_name});
            continue;
        }
        auto& window = r.windows[(prev.frame - rows.front().frame) / bin * bin + rows.front().frame];
        ++window.sampled;
        ++r.transitions;
        r.distance += step;
        window.distance += step;
        if (cur.has_input && prev.has_input) {
            if (cur.keys != prev.keys) {
                ++r.changes;
                ++window.changes;
            }
            if (cur.keys.empty()) {
                ++r.coast;
                ++window.coast;
                if (coast_start < 0) coast_start = prev.frame;
            } else {
                if (coast_start >= 0 && (prev.frame - coast_start) * dt >= minimum)
                    r.marks.push_back({coast_start, prev.frame, "no_input", ""});
                coast_start = -1;
                if (presses.empty() || cur.keys != prev.keys) presses.emplace_back(cur.frame, cur.keys);
            }
        }
        if (step < .5 * dt) {
            ++r.stopped;
            straight(i - 1);
            anchor = start = i;
            continue;
        }
        auto chord = v_sub(cur.pos, rows[anchor].pos);
        if (v_len(chord) < 1) continue;
        auto dir = v_unit(chord);
        if (v_len(heading) == 0) {
            start = anchor;
            heading = dir;
        } else if (v_dot(heading, dir) < .965925826) {
            straight(anchor);
            ++r.turns;
            ++window.turns;
            start = anchor;
            heading = dir;
        }
        anchor = i;
    }
    straight(rows.size() - 1);
    flush(rows.back().frame);
    return r;
}
} // namespace

std::string analyze_tempo(const std::vector<TraceRow>& rows, const PacingOptions& opts) {
    const double dt = opts.frame_ms / 1000.;
    if (!(dt > 0) || !std::isfinite(dt)) throw std::invalid_argument("invalid frame duration");
    if (rows.size() < 2) return "{}";
    auto stats = measure(rows, dt, opts.minimum_seconds, opts);
    auto table = rules(opts);
    auto events = opts.events;
    std::sort(events.begin(), events.end());
    int checkpoint = rows.front().frame, decisions = 0, failures = 0;
    std::map<std::string, int> previous;
    bool annotated =
        std::any_of(table.begin(), table.end(), [](auto& e) { return e.second.kind == "decision"; });
    for (auto& [frame, name] : events) {
        if (frame < rows.front().frame || frame > rows.back().frame) continue;
        auto w = stats.windows.upper_bound(frame);
        if (w != stats.windows.begin() && (frame - std::prev(w)->first) * dt < 10.01)
            ++std::prev(w)->second.signals;
        if (!table.contains(name)) continue;
        auto& [kind, id] = table.at(name);
        if (kind == "checkpoint")
            checkpoint = frame;
        else if (kind == "failure") {
            ++failures;
            stats.marks.push_back({checkpoint, frame, "lost_progress", id});
            checkpoint = frame;
        } else if (kind == "mechanic") {
            if (previous.contains(id))
                stats.marks.push_back({previous[id], frame, "reuse", id});
            else
                stats.marks.push_back({frame, frame, "introduction", id});
            previous[id] = frame;
        } else {
            if (kind == "decision") ++decisions;
            if (kind == "requirement") {
                auto it = std::lower_bound(rows.begin(), rows.end(), frame,
                                           [](auto& r, int f) { return r.frame < f; });
                if (it == rows.end() || it->frame != frame) continue;
                stats.marks.push_back({frame, frame, kind, id + " / " + it->object_name});
            } else
                stats.marks.push_back({frame, frame, kind, id});
        }
    }
    core::JsonMutDoc json;
    auto d = json.get();
    auto root = yyjson_mut_obj(d);
    yyjson_mut_doc_set_root(d, root);
    if (!opts.solutions.empty()) add_orders(d, root, opts, table);
    double observed = stats.transitions * dt;
    yyjson_mut_obj_add_real(d, root, "observed_seconds", observed);
    yyjson_mut_obj_add_real(d, root, "longest_straight_s", stats.longest * dt);
    yyjson_mut_obj_add_real(d, root, "stationary_s", stats.stopped * dt);
    yyjson_mut_obj_add_int(d, root, "turns", stats.turns);
    yyjson_mut_obj_add_int(d, root, "recorded_failures", failures);
    if (annotated && observed > 0)
        yyjson_mut_obj_add_real(d, root, "annotated_decisions_per_min", 60 * decisions / observed);
    else
        yyjson_mut_obj_add_null(d, root, "annotated_decisions_per_min");
    if (stats.controls)
        yyjson_mut_obj_add_real(d, root, "no_input_s", stats.coast * dt);
    else
        yyjson_mut_obj_add_null(d, root, "no_input_s");
    auto bins = yyjson_mut_obj_add_arr(d, root, "windows");
    for (auto& [frame, w] : stats.windows) {
        auto o = yyjson_mut_arr_add_obj(d, bins);
        yyjson_mut_obj_add_int(d, o, "start", frame);
        yyjson_mut_obj_add_real(d, o, "sampled_s", w.sampled * dt);
        yyjson_mut_obj_add_real(d, o, "distance", w.distance);
        yyjson_mut_obj_add_int(d, o, "turns", w.turns);
        yyjson_mut_obj_add_int(d, o, "signals", w.signals);
        if (stats.controls) {
            yyjson_mut_obj_add_int(d, o, "changes", w.changes);
            yyjson_mut_obj_add_real(d, o, "no_input_s", w.coast * dt);
        }
    }
    auto marks = yyjson_mut_obj_add_arr(d, root, "markers");
    std::stable_sort(stats.marks.begin(), stats.marks.end(),
                     [](auto& a, auto& b) { return a.first < b.first; });
    for (auto& m : stats.marks) {
        auto o = yyjson_mut_arr_add_obj(d, marks);
        yyjson_mut_obj_add_strcpy(d, o, "kind", m.type.c_str());
        yyjson_mut_obj_add_strcpy(d, o, "label", m.label.c_str());
        yyjson_mut_obj_add_int(d, o, "start", m.first);
        yyjson_mut_obj_add_int(d, o, "end", m.last);
        yyjson_mut_obj_add_real(d, o, "seconds", (m.last - m.first) * dt);
    }
    if (observed > 0) yyjson_mut_obj_add_real(d, root, "turns_per_min", 60 * stats.turns / observed);
    if (!opts.references.empty()) {
        std::vector<double> straight, turns;
        auto refs = yyjson_mut_obj_add_arr(d, root, "references");
        std::set<std::filesystem::path> seen;
        for (auto& path : opts.references) {
            if (!seen.insert(std::filesystem::canonical(path)).second)
                throw std::invalid_argument("duplicate reference");
            auto s = measure(read_trace_csv(path), dt, opts.minimum_seconds, {});
            if (!s.transitions) throw std::invalid_argument("discontinuous reference");
            straight.push_back(s.longest * dt);
            turns.push_back(60 * s.turns / (s.transitions * dt));
            auto o = yyjson_mut_arr_add_obj(d, refs);
            yyjson_mut_obj_add_strcpy(d, o, "file", path.filename().string().c_str());
            yyjson_mut_obj_add_real(d, o, "longest_straight_s", straight.back());
            yyjson_mut_obj_add_real(d, o, "turns_per_min", turns.back());
            yyjson_mut_obj_add_real(d, o, "observed_seconds", s.transitions * dt);
        }
        auto quantile = [](std::vector<double> v, double p) {
            std::sort(v.begin(), v.end());
            return v[size_t(std::ceil(p * v.size())) - 1];
        };
        yyjson_mut_obj_add_real(d, root, "reference_straight_p90_s", quantile(straight, .90));
        yyjson_mut_obj_add_real(d, root, "reference_turns_p50_per_min", quantile(turns, .50));
    }
    return json.dump();
}
} // namespace btk::verify
