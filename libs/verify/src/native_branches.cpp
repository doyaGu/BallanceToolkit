#include "native_capture.hpp"
#include <algorithm>
#include <optional>

namespace btk::verify {
using namespace capture;
namespace {
using core::Vec3d;
Vec3d point(V coords) {
    require(yyjson_arr_size(coords) == 3, "missing XYZ");
    Vec3d result;
    for (int i = 0; i < 3; ++i) {
        auto v = yyjson_arr_get(coords, i);
        require(yyjson_is_num(v) && std::isfinite(yyjson_get_num(v)), "invalid XYZ");
        result[i] = yyjson_get_num(v);
    }
    return result;
}
struct Stop {
    std::string name;
    std::optional<Vec3d> at;
};
struct Hit {
    int frame;
    std::string surface;
    double distance;
    std::string ball;
};
struct Path {
    std::string id;
    std::vector<Stop> stops;
    std::vector<Hit> hits;
    int capture = 0;
    void replay(V frames, int run) {
        if (capture) return;
        hits.clear();
        bool left_start = false;
        size_t i, n;
        V f;
        yyjson_arr_foreach(frames, i, n, f) {
            auto kind = core::json_str(f, "kind").value_or("");
            if (hits.size() == stops.size() && kind != "receiver" && kind != "overlay" &&
                kind != "rail" && kind != "missing_channel") break;
            if (kind != "receiver" && kind != "overlay" && kind != "rail" && kind != "missing_channel") {
                // Do not join observations across holes in the recording.
                if (kind != "airborne") hits.clear();
                continue;
            }
            auto surface = std::string(core::json_str(f, kind == "rail"      ? "rail"
                                                         : kind == "overlay" ? "receiver"
                                                                             : "surface")
                                           .value_or(""));
            if (surface.empty()) continue;
            auto p = point(yyjson_obj_get(f, "position"));
            auto match = [&](const Stop& s) -> double {
                if (!s.at) return s.name == surface ? 0. : 1e10;
                // The ball centre must pass above the port, within one ball radius in plan.
                if (std::abs(p.y - s.at->y - 2.) > .5) return 1e10;
                return std::hypot(p.x - s.at->x, p.z - s.at->z);
            };
            Hit h{int(core::json_int(f, "frame").value()), surface, 0,
                  std::string(core::json_str(f, "ball").value())};
            // On a loop, prove this visit from its own latest departure, not an
            // earlier pass through the same junction on the opposite branch.
            bool at_start = match(stops.front()) <= 2.;
            if (hits.size() < stops.size() && at_start && left_start) hits.clear();
            left_start = !at_start;
            if (!hits.empty() && match(stops[hits.size() - 1]) <= 2.) {
                h.distance = match(stops[hits.size() - 1]);
                if (h.distance < hits.back().distance) hits.back() = h;
                continue;
            }
            if (hits.size() == stops.size()) break;
            h.distance = match(stops[hits.size()]);
            if (h.distance <= 2.) hits.push_back(h);
        }
        if (hits.size() == stops.size()) capture = run;
    }
};
} // namespace
NativeReport branch_coverage(V checks, V branches, const std::vector<std::string>& reports) {
    require(yyjson_obj_size(branches) && !reports.empty(), "need branches and captures");
    auto ports = yyjson_obj_get(yyjson_obj_get(checks, "surface_checks"), "ports");
    auto edges = yyjson_obj_get(yyjson_obj_get(yyjson_obj_get(checks, "journey"), "progression"), "edges");
    std::map<std::string, std::pair<std::string, std::string>> passages;
    size_t i, n;
    V k, v;
    yyjson_arr_foreach(edges, i, n, v) {
        auto id = core::json_str(v, "id");
        require(id && passages
                          .emplace(*id, std::pair{std::string(core::json_str(v, "from").value()),
                                                  std::string(core::json_str(v, "to").value())})
                          .second,
                "ambiguous passage");
    }
    std::vector<Path> paths;
    yyjson_obj_foreach(branches, i, n, k, v) {
        Path path;
        path.id = yyjson_get_str(k);
        require(!path.id.empty() && yyjson_arr_size(v), "empty branch");
        size_t j, m;
        V name;
        yyjson_arr_foreach(v, j, m, name) {
            require(yyjson_is_str(name) && yyjson_get_len(name), "expected surface or passage name");
            std::string id = yyjson_get_str(name);
            if (auto it = passages.find(id); it != passages.end()) {
                auto& [from, to] = it->second;
                auto append = [&](const std::string& port) {
                    path.stops.push_back(
                        {port, point(yyjson_obj_get(yyjson_obj_get(ports, port.c_str()), "at"))});
                };
                if (path.stops.empty() || path.stops.back().name != from) append(from);
                append(to);
            } else
                path.stops.push_back({id, {}});
        }
        paths.push_back(std::move(path));
    }
    Report r;
    int index = 0;
    std::string digest;
    auto tapes = yyjson_mut_obj_add_arr(r.d, r.root, "tapes");
    for (auto& text : reports) {
        auto doc = core::JsonDoc::parse(text);
        auto obj = doc.root();
        require(core::json_str(obj, "mode") == "keys" && core::json_bool(obj, "inputs_match") == true,
                "pure replay required");
        auto map = core::json_str(obj, "map_sha256").value();
        if (!index) digest = map;
        require(digest == map, "mixed map captures");
        auto rows = yyjson_obj_get(obj, "frames");
        auto ticks = core::json_int(obj, "logical").value_or(0);
        require(ticks > 0 && ticks == core::json_int(obj, "rendered") &&
                    ticks == core::json_int(obj, "captured") && size_t(ticks) == yyjson_arr_size(rows),
                "expected full capture");
        yyjson_mut_arr_add_strcpy(r.d, tapes, core::json_str(obj, "tape_sha256").value().data());
        ++index;
        for (auto& path : paths)
            path.replay(rows, index);
    }
    r.str(r.root, "map_sha256", digest);
    r.str(r.root, "checks_sha256", core::canonical_json_sha256(checks));
    auto proofs = yyjson_mut_obj_add_arr(r.d, r.root, "proofs");
    auto unverified = yyjson_mut_obj_add_arr(r.d, r.root, "unverified_branches");
    for (auto& path : paths) {
        if (!path.capture) {
            yyjson_mut_arr_add_strcpy(r.d, unverified, path.id.c_str());
            continue;
        }
        auto o = yyjson_mut_arr_add_obj(r.d, proofs);
        r.str(o, "branch", path.id);
        r.num(o, "capture", path.capture);
        auto points = yyjson_mut_obj_add_arr(r.d, o, "contacts");
        for (size_t j = 0; j < path.hits.size(); ++j) {
            auto& h = path.hits[j];
            auto row = yyjson_mut_arr_add_obj(r.d, points);
            r.str(row, "target", path.stops[j].name);
            r.num(row, "frame", h.frame);
            r.str(row, "surface", h.surface);
            r.str(row, "ball", h.ball);
            if (path.stops[j].at) yyjson_mut_obj_add_real(r.d, row, "distance", h.distance);
        }
    }
    return r.finish(yyjson_mut_arr_size(unverified) ? "review" : "passed");
}
} // namespace btk::verify
