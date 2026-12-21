#include "btk/verify/traces.hpp"
#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <stdexcept>

namespace btk::verify {
using core::Vec3d;
std::vector<TraceArea> read_trace_areas(const std::filesystem::path& file) {
    auto doc = core::JsonDoc::parse_file(file);
    if (!yyjson_arr_size(doc.root())) throw std::invalid_argument("expected nonempty area list");
    std::set<std::string> names;
    std::vector<TraceArea> result;
    size_t i, n;
    yyjson_val* a;
    yyjson_arr_foreach(doc.root(), i, n, a) {
        auto corner = [&](const char* key) {
            auto p = yyjson_obj_get(a, key);
            if (yyjson_arr_size(p) != 3) throw std::invalid_argument("expected three area coordinates");
            auto number = [&](int k) {
                auto x = yyjson_arr_get(p, k);
                if (!yyjson_is_num(x) || !std::isfinite(yyjson_get_num(x)))
                    throw std::invalid_argument("bad area coordinate");
                return yyjson_get_num(x);
            };
            return Vec3d{number(0), number(1), number(2)};
        };
        TraceArea area{std::string(core::json_str(a, "name").value_or("")), corner("low"), corner("high"),
                       std::string(core::json_str(a, "role").value_or("room"))};
        if (area.name.empty() || !names.insert(area.name).second || area.high.x <= area.low.x ||
            area.high.y <= area.low.y || area.high.z <= area.low.z)
            throw std::invalid_argument("duplicate or invalid trace area");
        result.push_back(area);
    }
    return result;
}

namespace {
struct Visit {
    size_t begin, end;
    double distance;
    int chain;
};
struct Column {
    std::vector<Visit> visits;
    bool stacked = false, revisited = false;
};
} // namespace

std::string analyze_space(const std::vector<TraceRow>& rows, const PacingOptions& opts) {
    const double size = opts.cell_size;
    if (!std::isfinite(size) || size < 1 || size > 10000)
        throw std::invalid_argument("cell size must be in [1,10000]");
    std::map<std::pair<int, int>, Column> grid;
    std::vector<std::vector<Visit>> named(opts.areas.size());
    int chain = 0;
    double distance = 0;
    auto events = opts.events;
    std::sort(events.begin(), events.end());
    auto record = [&](std::vector<Visit>& visits, size_t i) {
        if (!visits.empty() && visits.back().end + 1 == i && visits.back().chain == chain) {
            visits.back().end = i;
            visits.back().distance = distance;
        } else
            visits.push_back({i, i, distance, chain});
    };
    for (size_t i = 0; i < rows.size(); ++i) {
        auto& row = rows[i];
        auto p = row.pos;
        if (!(v_len(p) < 1e9)) throw std::invalid_argument("invalid trace coordinate");
        if (i) {
            auto& prev = rows[i - 1];
            double step = v_dist(p, prev.pos);
            if ((row.frame != prev.frame + 1 && !nearby_change(prev, row, opts)) || step > 10)
                ++chain;
            else
                distance += step;
        }
        record(grid[{int(std::floor(p.x / size)), int(std::floor(p.z / size))}].visits, i);
        for (size_t k = 0; k < named.size(); ++k) {
            auto& [name, lo, hi, role] = opts.areas[k];
            if (p.x >= lo.x && p.x <= hi.x && p.y >= lo.y && p.y <= hi.y && p.z >= lo.z && p.z <= hi.z)
                record(named[k], i);
        }
    }
    core::JsonMutDoc json;
    auto d = json.get();
    auto root = yyjson_mut_obj(d);
    yyjson_mut_doc_set_root(d, root);
    yyjson_mut_obj_add_real(d, root, "cell_size", size);
    auto add = [&](yyjson_mut_val* array, const Visit& now, const Visit* before, const char* kind) {
        auto& r = rows[now.begin];
        auto o = yyjson_mut_arr_add_obj(d, array);
        yyjson_mut_obj_add_int(d, o, "frame", r.frame);
        yyjson_mut_obj_add_int(d, o, "end", rows[now.end].frame);
        yyjson_mut_obj_add_strcpy(d, o, "kind", kind);
        yyjson_mut_obj_add_strcpy(d, o, "ball", r.object_name.c_str());
        auto pos = yyjson_mut_obj_add_arr(d, o, "position");
        for (double x : {r.pos.x, r.pos.y, r.pos.z})
            yyjson_mut_arr_add_real(d, pos, x);
        if (!before) return;
        auto& old = rows[before->end];
        yyjson_mut_obj_add_int(d, o, "first", rows[before->begin].frame);
        yyjson_mut_obj_add_bool(d, o, "material_changed", old.object_name != r.object_name);
        yyjson_mut_obj_add_real(d, o, "height_delta", r.pos.y - old.pos.y);
        auto e = std::lower_bound(events.begin(), events.end(), r.frame,
                                  [](auto& sig, int frame) { return sig.first < frame; });
        if (e != events.begin() && std::prev(e)->first > old.frame)
            yyjson_mut_obj_add_strcpy(d, o, "since", std::prev(e)->second.c_str());
    };
    auto areas = yyjson_mut_obj_add_arr(d, root, "areas");
    for (size_t k = 0; k < named.size(); ++k) {
        auto o = yyjson_mut_arr_add_obj(d, areas);
        yyjson_mut_obj_add_strcpy(d, o, "name", opts.areas[k].name.c_str());
        yyjson_mut_obj_add_strcpy(d, o, "role", opts.areas[k].role.c_str());
        yyjson_mut_obj_add_uint(d, o, "visit_count", named[k].size());
        std::vector<double> visit_ys;
        visit_ys.reserve(named[k].size());
        auto a = yyjson_mut_obj_add_arr(d, o, "visits");
        const Visit* prev = nullptr;
        for (auto& now : named[k]) {
            if (prev && prev->chain != now.chain) prev = nullptr;
            add(a, now, prev, prev ? "return" : "entry");
            visit_ys.push_back(rows[(now.begin + now.end) / 2].pos.y);
            prev = &now;
        }
        std::sort(visit_ys.begin(), visit_ys.end());
        size_t distinct_layers = 0;
        double last_y = -1e30;
        for (double y : visit_ys) {
            if (distinct_layers == 0 || y - last_y >= 5.0) {
                ++distinct_layers;
                last_y = y;
            }
        }
        yyjson_mut_obj_add_uint(d, o, "distinct_layers", distinct_layers);
    }
    auto returns = yyjson_mut_obj_add_arr(d, root, "returns");
    size_t stacked = 0, revisited = 0, reverse = 0;
    size_t max_column_layers = 0, triple_visit_columns = 0;
    for (auto& [key, col] : grid) {
        // Ignore grid-line jitter. Require two cells of intervening travel
        // and compare actual 3D samples instead of quantized height bins.
        std::vector<const Visit*> history;
        std::vector<double> col_layer_ys;
        for (auto& now : col.visits) {
            if (!history.empty() && history.back()->chain != now.chain) history.clear();
            const Visit* layer = nullptr;
            const Visit* same = nullptr;
            auto mid = [&](const Visit& v) { return rows[(v.begin + v.end) / 2].pos; };
            const double now_y = mid(now).y;
            bool new_layer = true;
            for (double ly : col_layer_ys) {
                if (std::abs(now_y - ly) < 5.0) { new_layer = false; break; }
            }
            if (new_layer) col_layer_ys.push_back(now_y);

            for (auto it = history.rbegin(); it != history.rend(); ++it) {
                auto& old = **it;
                if (now.distance - old.distance < 2 * size) continue;
                auto delta = v_sub(mid(now), mid(old));
                if (std::hypot(delta.x, delta.z) > size * .75) continue;
                if (std::abs(delta.y) >= 6 && !layer) layer = &old;
                if (std::abs(delta.y) <= 3 && !same) same = &old;
                if (layer && same) break;
            }
            if (layer) {
                col.stacked = true;
                add(returns, now, layer, "stacked");
            }
            if (same) {
                col.revisited = true;
                auto direction = [&](const Visit& v) {
                    auto dir = v_sub(rows[v.end].pos, rows[v.begin].pos);
                    dir.y = 0;
                    return v_len(dir) >= 1 ? v_unit(dir) : Vec3d{};
                };
                auto dot = v_dot(direction(*same), direction(now));
                if (dot < -.7) ++reverse;
                add(returns, now, same, dot < -.7 ? "reverse" : dot > .7 ? "repeat" : "revisit");
            }
            history.push_back(&now);
        }
        max_column_layers = std::max(max_column_layers, col_layer_ys.size());
        if (col_layer_ys.size() >= 3) ++triple_visit_columns;
        stacked += col.stacked;
        revisited += col.revisited;
    }
    yyjson_mut_obj_add_uint(d, root, "columns", grid.size());
    yyjson_mut_obj_add_uint(d, root, "stacked", stacked);
    yyjson_mut_obj_add_uint(d, root, "revisited", revisited);
    yyjson_mut_obj_add_uint(d, root, "reverse_visits", reverse);
    yyjson_mut_obj_add_uint(d, root, "max_column_layers", max_column_layers);
    yyjson_mut_obj_add_uint(d, root, "triple_visit_columns", triple_visit_columns);
    return json.dump();
}
} // namespace btk::verify
