#include "btk/core/embedded_assets.hpp"
#include "btk/core/obj.hpp"
#include "btk/core/types.hpp"
#include "btk/kit/architecture.hpp"
#include "btk/kit/floors.hpp"
#include "btk/kit/rails.hpp"
#include "btk/route/falls.hpp"
#include "btk/route/layout.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <map>
#include <numbers>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace btk::route::detail {

// Defined in attachments.cpp
std::string part_id(const PartRecord& part);
bool surface_contact(const Box6& box, const std::vector<btk::core::Triangle>& triangles) noexcept;
bool supported(
    const Box6& box,
    const std::vector<Box6>& regions,
    const std::vector<btk::core::Triangle>& surface_tris);
bool poles_symmetric(
    const std::vector<btk::core::Vec3d>& positions,
    const std::optional<MarkerPlacement>& balloon) noexcept;

namespace {

constexpr double kTowerHalf = 2.5;
constexpr double kStickHalf = 1.2;
constexpr double kTowerRoof = 18.0;
constexpr double kClashHeadroom = 4.5;
constexpr double kSceneryMargin = 0.5;
constexpr double kBallRadius = 2.0;
constexpr double kStartOpening = 7.5;
constexpr double kInsetEps = 0.05;

struct TowerOffset {
    double along;
    double right;
    double up;
};

constexpr std::array<TowerOffset, 2> kStartTowers{{
    {17.4, 13.0, -2.42},
    {17.4, -13.0, -2.42},
}};
constexpr std::array<TowerOffset, 2> kCheckpointTowers{{
    {20.0, 12.5, -4.92},
    {20.0, -12.5, -4.92},
}};
constexpr std::array<TowerOffset, 4> kBalloonTowers{{
    {-50.0, 32.0, -10.0},
    {-50.0, -32.0, -10.0},
    {36.0, 26.0, -14.1},
    {36.0, -26.0, -14.1},
}};
constexpr std::array<TowerOffset, 6> kBalloonSticks{{
    {-56.0, 45.5, 3.7},
    {-56.0, -45.5, 3.7},
    {3.0, 30.5, 3.7},
    {3.0, -30.5, 3.7},
    {52.0, 15.5, 3.7},
    {52.0, -15.5, 3.7},
}};

std::pair<double, double> at_heading(
    double x, double z, btk::core::Heading2 d, double along, double right = 0.0) noexcept {
    return {
        x + along * d.x + right * d.y,
        z + along * d.y - right * d.x,
    };
}

Box6 box_inflate(const Box6& b, double m) noexcept {
    return {b[0] - m, b[1] + m, b[2] - m, b[3] + m, b[4] - m, b[5] + m};
}

Box6 box_inset(const Box6& b, double eps = kInsetEps) noexcept {
    const double ex = std::min(eps, 0.25 * (b[1] - b[0]));
    const double ey = std::min(eps, 0.25 * (b[3] - b[2]));
    const double ez = std::min(eps, 0.25 * (b[5] - b[4]));
    return {b[0] + ex, b[1] - ex, b[2] + ey, b[3] - ey, b[4] + ez, b[5] - ez};
}

bool box_overlap(const Box6& a, const Box6& b) noexcept {
    return a[0] < b[1] - 1e-9 && a[1] > b[0] + 1e-9 &&
           a[2] < b[3] - 1e-9 && a[3] > b[2] + 1e-9 &&
           a[4] < b[5] - 1e-9 && a[5] > b[4] + 1e-9;
}

Box6 box_translate(const Box6& b, const btk::core::Vec3d& p) noexcept {
    return {b[0] + p.x, b[1] + p.x, b[2] + p.y, b[3] + p.y, b[4] + p.z, b[5] + p.z};
}

btk::core::Vec3d rotate_y_pt(const btk::core::Vec3d& p, double turn_deg) noexcept {
    const double rad = turn_deg * (std::numbers::pi / 180.0);
    const double cs = std::cos(rad);
    const double sn = std::sin(rad);
    return {p.x * cs + p.z * sn, p.y, -p.x * sn + p.z * cs};
}

std::optional<Box6> placed_mesh_box(
    const std::filesystem::path& obj_path,
    const btk::core::Vec3d& pos,
    double turn_deg,
    std::map<std::string, std::vector<btk::core::Triangle>>& tri_cache) {
    const std::string key = obj_path.string();
    auto it = tri_cache.find(key);
    if (it == tri_cache.end()) {
        if (!std::filesystem::is_regular_file(obj_path)) return std::nullopt;
        it = tri_cache.emplace(key, btk::core::read_obj(obj_path)).first;
    }
    if (it->second.empty()) return std::nullopt;
    Box6 bb{1e30, -1e30, 1e30, -1e30, 1e30, -1e30};
    for (const auto& tri : it->second) {
        for (const auto& pt : tri.points) {
            const auto rp = (std::abs(std::fmod(turn_deg, 360.0)) > 1e-6) ? rotate_y_pt(pt, turn_deg) : pt;
            const double wx = rp.x + pos.x;
            const double wy = rp.y + pos.y;
            const double wz = rp.z + pos.z;
            bb[0] = std::min(bb[0], wx); bb[1] = std::max(bb[1], wx);
            bb[2] = std::min(bb[2], wy); bb[3] = std::max(bb[3], wy);
            bb[4] = std::min(bb[4], wz); bb[5] = std::max(bb[5], wz);
        }
    }
    return bb;
}

double dist_sq_segment_aabb(btk::core::Vec3d a, btk::core::Vec3d b, const Box6& box) noexcept {
    auto pt_aabb_dist_sq = [&](btk::core::Vec3d p) {
        double dx = (p.x < box[0]) ? (box[0] - p.x) : ((p.x > box[1]) ? (p.x - box[1]) : 0.0);
        double dy = (p.y < box[2]) ? (box[2] - p.y) : ((p.y > box[3]) ? (p.y - box[3]) : 0.0);
        double dz = (p.z < box[4]) ? (box[4] - p.z) : ((p.z > box[5]) ? (p.z - box[5]) : 0.0);
        return dx * dx + dy * dy + dz * dz;
    };
    double lo = 0.0, hi = 1.0;
    for (int iter = 0; iter < 20; ++iter) {
        const double m1 = lo + (hi - lo) / 3.0;
        const double m2 = hi - (hi - lo) / 3.0;
        btk::core::Vec3d p1{a.x + (b.x - a.x) * m1, a.y + (b.y - a.y) * m1, a.z + (b.z - a.z) * m1};
        btk::core::Vec3d p2{a.x + (b.x - a.x) * m2, a.y + (b.y - a.y) * m2, a.z + (b.z - a.z) * m2};
        if (pt_aabb_dist_sq(p1) <= pt_aabb_dist_sq(p2)) hi = m2;
        else lo = m1;
    }
    const double t = 0.5 * (lo + hi);
    return pt_aabb_dist_sq({a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t});
}

struct SpaceVolume {
    std::string owner;
    std::string kind;
    Box6 box{};
    std::optional<std::pair<btk::core::Vec3d, btk::core::Vec3d>> segment;
    double radius = 0.0;
};

struct SpaceIndex {
    std::vector<SpaceVolume> volumes;
    std::set<std::string> suppressed;

    void add_box(std::string owner, std::string kind, const Box6& b) {
        volumes.push_back(SpaceVolume{std::move(owner), std::move(kind), b, std::nullopt, 0.0});
    }

    void add_segment(std::string owner, std::string kind, btk::core::Vec3d a, btk::core::Vec3d b, double radius) {
        Box6 bb{
            std::min(a.x, b.x) - radius, std::max(a.x, b.x) + radius,
            std::min(a.y, b.y) - radius, std::max(a.y, b.y) + radius,
            std::min(a.z, b.z) - radius, std::max(a.z, b.z) + radius,
        };
        volumes.push_back(SpaceVolume{std::move(owner), std::move(kind), bb, std::make_pair(a, b), radius});
    }

    void remove_owner(const std::string& owner) {
        suppressed.insert(owner);
    }

    void restore_owner(const std::string& owner) {
        suppressed.erase(owner);
    }

    std::optional<SpaceVolume> query_first(
        const std::vector<Box6>& boxes,
        double margin = 0.0,
        const std::string& ignore_owner = {}) const {
        for (const auto& raw_box : boxes) {
            const Box6 b = (margin > 0.0) ? box_inflate(raw_box, margin) : raw_box;
            for (const auto& v : volumes) {
                if (!ignore_owner.empty() && v.owner == ignore_owner) continue;
                if (suppressed.contains(v.owner)) continue;
                if (!box_overlap(b, v.box)) continue;
                if (v.segment.has_value()) {
                    if (dist_sq_segment_aabb(v.segment->first, v.segment->second, b) >
                        (v.radius + 1e-6) * (v.radius + 1e-6)) {
                        continue;
                    }
                }
                return v;
            }
        }
        return std::nullopt;
    }

    std::vector<SpaceVolume> query_all(
        const std::vector<Box6>& boxes,
        double margin = 0.0,
        const std::string& ignore_owner = {}) const {
        std::vector<SpaceVolume> out;
        std::set<std::pair<std::string, std::string>> seen;
        for (const auto& raw_box : boxes) {
            const Box6 b = (margin > 0.0) ? box_inflate(raw_box, margin) : raw_box;
            for (const auto& v : volumes) {
                if (!ignore_owner.empty() && v.owner == ignore_owner) continue;
                if (suppressed.contains(v.owner)) continue;
                if (!box_overlap(b, v.box)) continue;
                if (v.segment.has_value()) {
                    if (dist_sq_segment_aabb(v.segment->first, v.segment->second, b) >
                        (v.radius + 1e-6) * (v.radius + 1e-6)) {
                        continue;
                    }
                }
                if (seen.insert({v.owner, v.kind}).second) {
                    out.push_back(v);
                }
            }
        }
        return out;
    }
};

SpaceIndex build_route_space(
    const RouteLayout& layout,
    const std::vector<std::vector<std::array<btk::kit::Ring, 2>>>& part_rail_segments) {
    SpaceIndex sp;
    if (layout.balloon.has_value()) {
        for (const auto& b : ball_keepout_boxes(layout.balloon->position, layout.balloon->heading)) {
            sp.add_box("finish/balloon", "balloon departure", b);
        }
    }
    for (std::size_t pi = 0; pi < layout.parts.size() && pi < part_rail_segments.size(); ++pi) {
        const std::string owner = part_id(layout.parts[pi]);
        for (const auto& seg : part_rail_segments[pi]) {
            const auto& a = seg[0];
            const auto& b = seg[1];
            const double radius = std::max(a.radius, b.radius);
            if (a.gauge == 0.0 && b.gauge == 0.0) {
                sp.add_segment(owner, "rail", {a.x, a.y, a.z}, {b.x, b.y, b.z}, radius);
            } else {
                const auto [ar, au] = a.axes();
                const auto [br, bu] = b.axes();
                for (double side : {-1.0, 1.0}) {
                    btk::core::Vec3d pa{
                        a.x + side * 0.5 * a.gauge * ar.x,
                        a.y + side * 0.5 * a.gauge * ar.y,
                        a.z + side * 0.5 * a.gauge * ar.z,
                    };
                    btk::core::Vec3d pb{
                        b.x + side * 0.5 * b.gauge * br.x,
                        b.y + side * 0.5 * b.gauge * br.y,
                        b.z + side * 0.5 * b.gauge * br.z,
                    };
                    sp.add_segment(owner, "rail", pa, pb, radius);
                }
            }
            const auto [ar, au] = a.axes();
            const auto [br, bu] = b.axes();
            auto centre_pt = [](const btk::kit::Ring& r, btk::core::Vec3d up) -> btk::core::Vec3d {
                const double h = std::sqrt(std::max(0.0, (kBallRadius + r.radius) * (kBallRadius + r.radius) -
                                                         0.25 * r.gauge * r.gauge));
                return {r.x + h * up.x, r.y + h * up.y, r.z + h * up.z};
            };
            sp.add_segment(owner, "ball clearance", centre_pt(a, au), centre_pt(b, bu), kBallRadius);
        }
    }
    return sp;
}

bool on_floor(
    const RouteLayout& layout,
    const std::vector<std::vector<Box6>>& part_floor_solids,
    double x,
    double z,
    double half,
    std::optional<double> y) {
    for (const auto& boxes : part_floor_solids) {
        for (const auto& b : boxes) {
            if (b[0] - half < x && x < b[1] + half && b[4] - half < z && z < b[5] + half) {
                if (!y.has_value() || !(b[2] > *y + kTowerRoof || b[3] + kClashHeadroom < *y)) {
                    return true;
                }
            }
        }
    }
    auto check_marker = [&](double mx, double my, double mz) {
        if (std::hypot(mx - x, mz - z) < kStartOpening + half + 2.0) {
            if (!y.has_value() || !(my - btk::kit::kFloorWall > *y + kTowerRoof || my + kClashHeadroom < *y)) {
                return true;
            }
        }
        return false;
    };
    if (check_marker(layout.start.first, layout.marker_y, layout.start.second)) return true;
    for (const auto& cp : layout.checkpoints) {
        if (check_marker(cp.position.x, cp.position.y, cp.position.z)) return true;
    }
    return false;
}

struct SceneryRule {
    std::string mode;
    double max_shift = 15.0;
    bool allow_brace = false;
    bool allow_omit = false;
    std::string parent;
    std::optional<btk::core::Vec3d> position;
    std::optional<double> yaw;
};

SceneryRule parse_rule(
    yyjson_val* settings,
    const std::string& id,
    const std::string& default_mode,
    const std::string& default_parent) {
    SceneryRule res;
    res.mode = default_mode;
    res.parent = default_parent;
    yyjson_val* val = settings ? yyjson_obj_get(settings, id.c_str()) : nullptr;
    if (!val) return res;
    if (!yyjson_is_obj(val)) {
        throw std::invalid_argument(id + ": placement rule must be an object");
    }
    std::size_t ki = 0, km = 0;
    yyjson_val *kv = nullptr, *vv = nullptr;
    yyjson_obj_foreach(val, ki, km, kv, vv) {
        const std::string_view k(yyjson_get_str(kv), yyjson_get_len(kv));
        if (k != "mode" && k != "max_shift" && k != "allow_brace" && k != "allow_omit" &&
            k != "parent" && k != "position" && k != "yaw") {
            throw std::invalid_argument(id + ": unknown rule key '" + std::string(k) + "'");
        }
    }
    if (auto m = btk::core::json_str(val, "mode")) res.mode = std::string(*m);
    if (auto p = btk::core::json_str(val, "parent")) res.parent = std::string(*p);
    if (res.parent.empty()) throw std::invalid_argument(id + ": parent must be an entity ID");
    if (res.mode != "locked" && res.mode != "nearby" && res.mode != "attached") {
        throw std::invalid_argument(id + ": mode must be locked, nearby or attached");
    }
    if (default_mode != "nearby" && res.mode == "nearby") {
        throw std::invalid_argument(id + ": a support cannot discard its attachment");
    }
    if (default_mode == "nearby" && res.mode == "attached") {
        throw std::invalid_argument(id + ": lamps move as an assembly; use nearby or locked");
    }
    if (default_mode == "nearby" && res.parent != default_parent) {
        throw std::invalid_argument(id + ": cannot change a lamp assembly parent");
    }
    if (auto ms = btk::core::json_num(val, "max_shift")) {
        if (!std::isfinite(*ms) || *ms < 0.0 || *ms > 40.0) {
            throw std::invalid_argument(id + ": max_shift must be within 0..40");
        }
        res.max_shift = *ms;
    }
    if (yyjson_val* ab = yyjson_obj_get(val, "allow_brace")) {
        if (!yyjson_is_bool(ab)) throw std::invalid_argument(id + ": allow_brace must be boolean");
        res.allow_brace = yyjson_get_bool(ab);
    }
    if (yyjson_val* ao = yyjson_obj_get(val, "allow_omit")) {
        if (!yyjson_is_bool(ao)) throw std::invalid_argument(id + ": allow_omit must be boolean");
        res.allow_omit = yyjson_get_bool(ao);
    }
    if (res.allow_brace && res.mode != "attached") {
        throw std::invalid_argument(id + ": a brace requires attached mode");
    }
    if (yyjson_val* posv = yyjson_obj_get(val, "position")) {
        if (!yyjson_is_arr(posv) || yyjson_arr_size(posv) != 3) {
            throw std::invalid_argument(id + ": position needs 3 coordinates");
        }
        res.position = btk::core::Vec3d{
            yyjson_get_num(yyjson_arr_get(posv, 0)),
            yyjson_get_num(yyjson_arr_get(posv, 1)),
            yyjson_get_num(yyjson_arr_get(posv, 2)),
        };
    }
    if (auto yv = btk::core::json_num(val, "yaw")) {
        if (!std::isfinite(*yv)) throw std::invalid_argument("scenery yaw must be finite");
        res.yaw = std::fmod(*yv, 360.0);
        if (*res.yaw < 0.0) *res.yaw += 360.0;
    }
    return res;
}

struct SceneryActor {
    std::string id;
    std::string role;
    std::vector<std::string> kinds;
    btk::core::Vec3d anchor{};
    std::string parent;
    int sector = 0;
    double turn = 0.0;
    std::string default_mode;
    SceneryRule rule;
    std::vector<Box6> regions;
    std::vector<btk::core::Triangle> surface_tris;
    bool has_floor_surface = false;
    std::string source;
};

struct BraceInfo {
    btk::core::Vec3d anchor{};
    std::array<btk::core::Vec3d, 2> ends{};
    std::size_t face_begin = 0;
    std::size_t face_end = 0;
};

} // namespace

void prepare_and_fit_scenery(
    RouteLayout& layout,
    yyjson_val* route_obj,
    const std::filesystem::path& out_dir,
    bool has_native_elements,
    const std::vector<std::vector<Box6>>& part_solids,
    const std::vector<std::vector<Box6>>& part_rooms,
    const std::vector<std::vector<Box6>>& part_floor_solids,
    const std::vector<std::vector<btk::core::Triangle>>& part_surface_tris,
    const std::vector<std::vector<std::array<btk::kit::Ring, 2>>>& part_rail_segments,
    const std::vector<std::uint8_t>& part_has_floors,
    std::vector<btk::core::Vec3d>& out_towers,
    std::vector<btk::core::Vec3d>& out_sticks,
    bool& out_has_braces,
    std::string& out_scenery_placement_json) {
    out_towers.clear();
    out_sticks.clear();
    out_has_braces = false;
    layout.scenery_items.clear();
    layout.scenery_bindings.clear();

    yyjson_val* decoration = yyjson_obj_get(route_obj, "scenery");
    if (decoration && !yyjson_is_obj(decoration)) {
        throw std::invalid_argument("scenery must be a JSON object");
    }
    if (decoration) {
        std::size_t ki = 0, km = 0;
        yyjson_val *kv = nullptr, *vv = nullptr;
        yyjson_obj_foreach(decoration, ki, km, kv, vv) {
            const std::string_view k(yyjson_get_str(kv), yyjson_get_len(kv));
            if (k != "finish_poles" && k != "omit_supports" && k != "rules" && k != "instances") {
                throw std::invalid_argument("scenery accepts finish_poles, omit_supports, rules and instances");
            }
        }
    }

    // Build part lookup
    std::unordered_map<std::string, std::size_t> part_idx_by_id;
    for (std::size_t i = 0; i < layout.parts.size(); ++i) {
        part_idx_by_id[part_id(layout.parts[i])] = i;
    }

    // Validate authored scenery.instances
    struct AuthoredSpec {
        std::string id;
        std::string role;
        std::vector<std::string> kinds;
        std::string parent;
        btk::core::Vec3d anchor{};
        double turn = 0.0;
        std::string mode;
    };
    std::vector<AuthoredSpec> authored;
    yyjson_val* instances_val = decoration ? yyjson_obj_get(decoration, "instances") : nullptr;
    if (instances_val) {
        if (!yyjson_is_arr(instances_val)) {
            throw std::invalid_argument("scenery.instances must be a list");
        }
        std::map<std::string, std::pair<std::string, std::vector<std::string>>> auth_catalog;
        std::map<std::string, std::string> auth_modes;
        if (auto ctxt = btk::core::load_asset_text("data/resource_catalog.json")) {
            auto cdoc = btk::core::JsonDoc::parse(*ctxt);
            yyjson_val* res = yyjson_obj_get(cdoc.root(), "resources");
            if (res && yyjson_is_obj(res)) {
                std::size_t ri = 0, rm = 0;
                yyjson_val *rk = nullptr, *rv = nullptr;
                yyjson_obj_foreach(res, ri, rm, rk, rv) {
                    yyjson_val* pl = yyjson_obj_get(rv, "placement");
                    if (!btk::core::json_bool(pl, "authorable").value_or(false)) continue;
                    std::string rname(yyjson_get_str(rk), yyjson_get_len(rk));
                    std::string role(btk::core::json_str(pl, "role").value_or(""));
                    std::string mode(btk::core::json_str(pl, "mode").value_or("attached"));
                    std::vector<std::string> kinds;
                    if (yyjson_val* att = yyjson_obj_get(rv, "attachments")) {
                        if (yyjson_val* asm_v = yyjson_obj_get(att, "assembly")) {
                            yyjson_val* pv = yyjson_obj_get(asm_v, "parts");
                            if (pv && yyjson_is_arr(pv)) {
                                std::size_t pi = 0, pm = 0;
                                yyjson_val* pk = nullptr;
                                yyjson_arr_foreach(pv, pi, pm, pk) {
                                    if (yyjson_is_str(pk)) kinds.emplace_back(yyjson_get_str(pk), yyjson_get_len(pk));
                                }
                            }
                        }
                    }
                    auth_catalog[rname] = {role, std::move(kinds)};
                    auth_modes[rname] = mode;
                }
            }
        }
        std::set<std::string> seen_ids;
        std::size_t ii = 0, im = 0;
        yyjson_val* iv = nullptr;
        yyjson_arr_foreach(instances_val, ii, im, iv) {
            if (!yyjson_is_obj(iv)) throw std::invalid_argument("scenery instance must be an object");
            auto sid = btk::core::json_str(iv, "id");
            auto rname = btk::core::json_str(iv, "resource");
            auto parent = btk::core::json_str(iv, "parent");
            yyjson_val* atv = yyjson_obj_get(iv, "at");
            if (!sid || sid->empty() || !rname || !parent || !atv) {
                throw std::invalid_argument("a scenery instance needs id, resource, parent and at");
            }
            if (!seen_ids.insert(std::string(*sid)).second) {
                throw std::invalid_argument("scenery instance IDs must be nonempty and unique");
            }
            auto acit = auth_catalog.find(std::string(*rname));
            if (acit == auth_catalog.end()) {
                throw std::invalid_argument(std::string(*rname) + ": not an authorable scenery resource");
            }
            auto pit = part_idx_by_id.find(std::string(*parent));
            if (pit == part_idx_by_id.end()) {
                throw std::invalid_argument(std::string(*sid) + ": unknown parent " + std::string(*parent));
            }
            if (!yyjson_is_arr(atv) || yyjson_arr_size(atv) != 3) {
                throw std::invalid_argument(std::string(*sid) + ": at needs 3 coordinates");
            }
            const double off0 = yyjson_get_num(yyjson_arr_get(atv, 0));
            const double off1 = yyjson_get_num(yyjson_arr_get(atv, 1));
            const double off2 = yyjson_get_num(yyjson_arr_get(atv, 2));
            if (!std::isfinite(off0) || !std::isfinite(off1) || !std::isfinite(off2)) {
                throw std::invalid_argument(std::string(*sid) + ": at needs finite coordinates");
            }
            double yaw = 0.0;
            if (auto yv = btk::core::json_num(iv, "yaw")) {
                if (!std::isfinite(*yv)) throw std::invalid_argument("scenery yaw must be finite");
                yaw = std::fmod(*yv, 360.0);
                if (yaw < 0.0) yaw += 360.0;
            }
            const auto& pr = layout.parts[pit->second];
            const auto ep = pr.end_pos.value_or(btk::core::Vec3d{});
            const auto eh = pr.end_heading.value_or(btk::core::Heading2{1.0, 0.0});
            const auto [wx, wz] = at_heading(ep.x, ep.z, eh, off0, off1);
            authored.push_back(AuthoredSpec{
                "scenery/id/" + std::string(*sid),
                acit->second.first,
                acit->second.second,
                std::string(*parent),
                {wx, ep.y + off2, wz},
                yaw,
                auth_modes[std::string(*rname)],
            });
        }
        if (!authored.empty() && !has_native_elements) {
            layout.warnings.push_back("scenery resource instances need --elements; placement checks skipped");
        }
    }

    yyjson_val* rules_val = decoration ? yyjson_obj_get(decoration, "rules") : nullptr;
    if (rules_val) {
        if (!yyjson_is_obj(rules_val)) throw std::invalid_argument("scenery.rules must be an object");
        std::size_t ri = 0, rm = 0;
        yyjson_val *rk = nullptr, *rv = nullptr;
        yyjson_obj_foreach(rules_val, ri, rm, rk, rv) {
            if (!yyjson_is_obj(rv)) throw std::invalid_argument("scenery rules must map IDs to objects");
        }
        if (!has_native_elements) {
            layout.warnings.push_back("scenery placement rules need --elements; attachment checks skipped");
        }
    }

    // Validate omit_supports
    std::set<std::string> omitted_kinds;
    if (yyjson_val* omit_v = decoration ? yyjson_obj_get(decoration, "omit_supports") : nullptr) {
        if (!yyjson_is_arr(omit_v)) throw std::invalid_argument("omit_supports needs a list of module support kinds");
        std::set<std::string> known_supports;
        for (const auto& sp : layout.supports) known_supports.insert(sp.kind);
        std::size_t oi = 0, om = 0;
        yyjson_val* ov = nullptr;
        yyjson_arr_foreach(omit_v, oi, om, ov) {
            if (!yyjson_is_str(ov)) throw std::invalid_argument("omit_supports needs a list of strings");
            std::string k(yyjson_get_str(ov), yyjson_get_len(ov));
            if (!known_supports.contains(k)) {
                throw std::invalid_argument("unknown module support kind: " + k);
            }
            omitted_kinds.insert(std::move(k));
        }
    }

    // Validate finish_poles syntax even if !has_native_elements
    std::vector<TowerOffset> custom_poles;
    bool has_custom_poles = false;
    if (yyjson_val* fp_v = decoration ? yyjson_obj_get(decoration, "finish_poles") : nullptr) {
        if (!yyjson_is_arr(fp_v)) {
            throw std::invalid_argument("finish_poles needs [back, right, up] offsets from the balloon");
        }
        has_custom_poles = true;
        std::size_t fi = 0, fm = 0;
        yyjson_val* fv = nullptr;
        yyjson_arr_foreach(fp_v, fi, fm, fv) {
            if (!yyjson_is_arr(fv) || yyjson_arr_size(fv) != 3) {
                throw std::invalid_argument("finish_poles needs [back, right, up] offsets from the balloon");
            }
            double a = yyjson_get_num(yyjson_arr_get(fv, 0));
            double c = yyjson_get_num(yyjson_arr_get(fv, 1));
            double u = yyjson_get_num(yyjson_arr_get(fv, 2));
            if (!std::isfinite(a) || !std::isfinite(c) || !std::isfinite(u)) {
                throw std::invalid_argument("finish_poles offsets must be finite");
            }
            custom_poles.push_back({a, c, u});
        }
    }

    // Record intentionally omitted supports in scenery_placement.json and strip from layout.supports
    btk::core::JsonMutDoc pdoc;
    yyjson_mut_val* parr = yyjson_mut_arr(pdoc.get());
    yyjson_mut_doc_set_root(pdoc.get(), parr);

    std::vector<PlacedModuleFloor> remaining_supports;
    for (const auto& sp : layout.supports) {
        if (omitted_kinds.contains(sp.kind)) {
            yyjson_mut_val* o = yyjson_mut_obj(pdoc.get());
            yyjson_mut_obj_add_strcpy(pdoc.get(), o, "kind", sp.kind.c_str());
            yyjson_mut_val* fa = yyjson_mut_arr(pdoc.get());
            yyjson_mut_arr_add_real(pdoc.get(), fa, sp.position.x);
            yyjson_mut_arr_add_real(pdoc.get(), fa, sp.position.y);
            yyjson_mut_arr_add_real(pdoc.get(), fa, sp.position.z);
            yyjson_mut_obj_add_val(pdoc.get(), o, "from", fa);
            yyjson_mut_obj_add_null(pdoc.get(), o, "to");
            yyjson_mut_obj_add_str(pdoc.get(), o, "action", "omitted by design");
            yyjson_mut_obj_add_str(pdoc.get(), o, "reason", "scenery.omit_supports");
            yyjson_mut_arr_append(parr, o);

            SceneryPlacement sp_rec;
            sp_rec.id = sp.kind;
            sp_rec.kind = sp.kind;
            sp_rec.role = "module";
            sp_rec.sector = sp.sector;
            sp_rec.position = sp.position;
            sp_rec.turn = sp.turn;
            sp_rec.source = "route";
            sp_rec.omitted = true;
            layout.scenery_items.push_back(std::move(sp_rec));
        } else {
            remaining_supports.push_back(sp);
        }
    }
    layout.supports = std::move(remaining_supports);

    if (!has_native_elements) {
        out_scenery_placement_json = pdoc.dump(true);
        return;
    }

    // Native elements present: compute towers, sticks, and run scenery.fit
    struct LampSpot {
        btk::core::Vec3d pos{};
        std::string id;
        std::string parent;
        int sector = 1;
    };
    std::vector<LampSpot> lamp_spots;
    {
        struct AnchorGroup {
            double x = 0.0, y = 0.0, z = 0.0;
            btk::core::Heading2 d{1.0, 0.0};
            std::vector<TowerOffset> offsets;
            double sign = 1.0;
            std::string parent;
            int sector = 1;
        };
        std::vector<AnchorGroup> groups;
        groups.push_back({layout.start.first, layout.marker_y, layout.start.second, layout.heading,
                          {kStartTowers.begin(), kStartTowers.end()}, 1.0, "marker/start", 1});
        for (std::size_t ci = 0; ci < layout.checkpoints.size(); ++ci) {
            const auto& cp = layout.checkpoints[ci];
            groups.push_back({cp.position.x, cp.position.y, cp.position.z, cp.heading,
                              {kCheckpointTowers.begin(), kCheckpointTowers.end()}, 1.0,
                              "marker/checkpoint/" + std::to_string(ci), static_cast<int>(ci + 1)});
        }
        if (layout.balloon.has_value()) {
            const auto& bl = *layout.balloon;
            groups.push_back({bl.position.x, bl.position.y, bl.position.z, bl.heading,
                              {kBalloonTowers.begin(), kBalloonTowers.end()}, -1.0,
                              "marker/finish", static_cast<int>(layout.sectors.size())});
        }
        for (const auto& g : groups) {
            for (std::size_t oi = 0; oi < g.offsets.size(); ++oi) {
                const auto& off = g.offsets[oi];
                const auto [lx, lz] = at_heading(g.x, g.z, g.d, g.sign * off.along, off.right);
                const double ly = g.y + off.up;
                if (!on_floor(layout, part_floor_solids, lx, lz, kTowerHalf, ly)) {
                    lamp_spots.push_back({{lx, ly, lz}, g.parent + "/lamp/" + std::to_string(oi), g.parent, g.sector});
                }
            }
        }
    }

    std::vector<btk::core::Vec3d> pole_spots;
    if (layout.balloon.has_value()) {
        const auto& bl = *layout.balloon;
        const auto& offsets = has_custom_poles ? custom_poles
                                               : std::vector<TowerOffset>(kBalloonSticks.begin(), kBalloonSticks.end());
        for (const auto& off : offsets) {
            const auto [sx, sz] = at_heading(bl.position.x, bl.position.z, bl.heading, -off.along, off.right);
            const double sy = bl.position.y + off.up;
            if (has_custom_poles || !on_floor(layout, part_floor_solids, sx, sz, kStickHalf, sy)) {
                pole_spots.push_back({sx, sy, sz});
            }
        }
    }
    if (pole_spots.size() == 2 && !poles_symmetric(pole_spots, layout.balloon)) {
        throw std::invalid_argument("finish pole pair must be symmetric on opposite sides of the balloon");
    }

    // Build clearance indices
    SpaceIndex route_sp = build_route_space(layout, part_rail_segments);
    SpaceIndex floor_sp;
    SpaceIndex occupied_sp;
    for (std::size_t pi = 0; pi < layout.parts.size(); ++pi) {
        const std::string pid = part_id(layout.parts[pi]);
        if (pi < part_solids.size()) {
            for (const auto& b : part_solids[pi]) floor_sp.add_box(pid, "floor solid", box_inset(b));
        }
        if (pi < part_rooms.size()) {
            for (const auto& b : part_rooms[pi]) floor_sp.add_box(pid, "floor headroom", box_inset(b));
        }
    }

    std::map<std::string, std::vector<btk::core::Triangle>> tri_cache;
    std::map<std::pair<std::string, double>, Box6> mesh_box_cache;
    auto actor_boxes = [&](const btk::core::Vec3d& pos, const std::vector<std::string>& kinds, double turn) {
        std::vector<Box6> out;
        for (const auto& k : kinds) {
            double norm_turn = std::fmod(turn, 360.0);
            if (norm_turn < 0.0) norm_turn += 360.0;
            const auto ckey = std::make_pair(k, norm_turn);
            auto it = mesh_box_cache.find(ckey);
            if (it == mesh_box_cache.end()) {
                auto bb = placed_mesh_box(out_dir / (k + ".obj"), {0.0, 0.0, 0.0}, norm_turn, tri_cache);
                if (!bb.has_value()) {
                    throw std::invalid_argument(k + ": empty scenery mesh");
                }
                it = mesh_box_cache.emplace(ckey, *bb).first;
            }
            out.push_back(box_translate(it->second, pos));
        }
        return out;
    };

    auto has_conflicts = [&](
        const std::vector<Box6>& boxes,
        const std::string& owner,
        const std::vector<std::string>& kinds) -> std::optional<SpaceVolume> {
        if (auto c = route_sp.query_first(boxes, kSceneryMargin)) return c;
        std::vector<Box6> physical;
        for (std::size_t i = 0; i < boxes.size() && i < kinds.size(); ++i) {
            if (kinds[i] == "Tower") physical.push_back(boxes[i]);
        }
        if (!physical.empty()) {
            if (auto c = floor_sp.query_first(physical, 0.0)) return c;
        }
        if (auto c = occupied_sp.query_first(boxes, 0.0, owner)) return c;
        return std::nullopt;
    };

    // Assemble actors in canonical Python order
    std::vector<SceneryActor> actors;
    for (const auto& ls : lamp_spots) {
        SceneryActor a;
        a.id = ls.id;
        a.role = "lamp";
        a.kinds = {"Tower", "Pillar"};
        a.anchor = ls.pos;
        a.parent = ls.parent;
        a.sector = ls.sector;
        a.default_mode = "nearby";
        actors.push_back(std::move(a));
    }

    std::map<std::string, int> pillar_counters;
    for (const auto& pillar : layout.pillars) {
        std::string found_parent;
        for (const auto& pr : layout.parts) {
            for (const auto& pp : pr.pillars) {
                if (std::abs(pp.position.x - pillar.position.x) < 1e-6 &&
                    std::abs(pp.position.y - pillar.position.y) < 1e-6 &&
                    std::abs(pp.position.z - pillar.position.z) < 1e-6) {
                    found_parent = part_id(pr);
                    break;
                }
            }
            if (!found_parent.empty()) break;
        }
        if (found_parent.empty()) {
            const Box6 pbox = actor_boxes(pillar.position, {"Pillar"}, 0.0)[0];
            for (std::size_t pi = 0; pi < layout.parts.size(); ++pi) {
                const auto& regs = (pi < part_solids.size()) ? part_solids[pi] : std::vector<Box6>{};
                const auto& tris = (pi < part_surface_tris.size()) ? part_surface_tris[pi] : std::vector<btk::core::Triangle>{};
                if (supported(pbox, regs, tris)) {
                    found_parent = part_id(layout.parts[pi]);
                    break;
                }
            }
        }
        if (found_parent.empty()) {
            throw std::invalid_argument("Pillar at position has no parent platform supporting its capital");
        }
        const int idx = pillar_counters[found_parent]++;
        SceneryActor a;
        a.id = found_parent + "/pillar/" + std::to_string(idx);
        a.role = "pillar";
        a.kinds = {"Pillar"};
        a.anchor = pillar.position;
        a.parent = found_parent;
        a.sector = pillar.sector;
        a.default_mode = "attached";
        actors.push_back(std::move(a));
    }

    for (const auto& sp : layout.supports) {
        std::string found_parent;
        for (const auto& pr : layout.parts) {
            for (const auto& mf : pr.module_floors) {
                if (std::abs(mf.position.x - sp.position.x) < 1e-6 &&
                    std::abs(mf.position.y - sp.position.y) < 1e-6 &&
                    std::abs(mf.position.z - sp.position.z) < 1e-6 &&
                    std::abs(mf.turn - sp.turn) < 1e-6) {
                    found_parent = part_id(pr);
                    break;
                }
            }
            if (!found_parent.empty()) break;
        }
        if (found_parent.empty()) {
            throw std::invalid_argument(sp.kind + ": no owning native module");
        }
        SceneryActor a;
        a.id = found_parent + "/support/" + sp.kind;
        a.role = "module";
        a.kinds = {sp.kind};
        a.anchor = sp.position;
        a.parent = found_parent;
        a.sector = sp.sector;
        a.turn = sp.turn;
        a.default_mode = "locked";
        actors.push_back(std::move(a));
    }

    for (const auto& au : authored) {
        SceneryActor a;
        a.id = au.id;
        a.role = au.role;
        a.kinds = au.kinds;
        a.anchor = au.anchor;
        a.parent = au.parent;
        a.sector = layout.parts[part_idx_by_id[au.parent]].sector;
        a.turn = au.turn;
        a.default_mode = au.mode;
        actors.push_back(std::move(a));
    }

    // Group lamps before pillars/modules (stable partition)
    std::stable_sort(actors.begin(), actors.end(), [](const SceneryActor& a, const SceneryActor& b) {
        return (a.role == "lamp") && (b.role != "lamp");
    });

    if (rules_val) {
        std::set<std::string> known;
        for (const auto& a : actors) known.insert(a.id);
        std::size_t ri = 0, rm = 0;
        yyjson_val *rk = nullptr, *rv = nullptr;
        yyjson_obj_foreach(rules_val, ri, rm, rk, rv) {
            std::string key(yyjson_get_str(rk), yyjson_get_len(rk));
            if (!known.contains(key)) {
                throw std::invalid_argument("unknown scenery rule ID: " + key);
            }
        }
    }

    for (auto& a : actors) {
        a.rule = parse_rule(rules_val, a.id, a.default_mode, a.parent);
        if (a.role != "lamp" && !part_idx_by_id.contains(a.rule.parent)) {
            throw std::invalid_argument(a.id + ": unknown parent " + a.rule.parent);
        }
        if (a.rule.position.has_value()) a.anchor = *a.rule.position;
        if (a.rule.yaw.has_value()) a.turn = *a.rule.yaw;
        a.parent = a.rule.parent;
        if (auto pit = part_idx_by_id.find(a.parent); pit != part_idx_by_id.end()) {
            const std::size_t pi = pit->second;
            if (pi < part_solids.size()) a.regions = part_solids[pi];
            if (pi < part_surface_tris.size()) a.surface_tris = part_surface_tris[pi];
            if (pi < part_has_floors.size()) a.has_floor_surface = (part_has_floors[pi] != 0);
            a.source = layout.parts[pi].pointer;
        }
    }

    for (std::size_t pi = 0; pi < pole_spots.size(); ++pi) {
        SceneryActor a;
        a.id = "finish/pole/" + std::to_string(pi);
        a.role = "pole";
        a.kinds = {"Stick"};
        a.anchor = pole_spots[pi];
        a.parent = "finish/balloon";
        a.sector = static_cast<int>(layout.sectors.size());
        a.rule = SceneryRule{"locked", 0.0, false, false, "finish/balloon", std::nullopt, std::nullopt};
        actors.push_back(std::move(a));
    }

    // Reserve every original assembly before moving any
    for (const auto& a : actors) {
        for (const auto& b : actor_boxes(a.anchor, a.kinds, a.turn)) {
            occupied_sp.add_box(a.id, "scenery separation", b);
        }
    }

    btk::core::MeshBuilder braces_mesh;
    std::vector<btk::core::Vec3d> out_pillars;
    std::vector<PlacedModuleFloor> out_supports;
    int tower_cnt = 0;
    int col_cnt = 0;
    int stick_cnt = 0;
    std::map<std::string, int> sup_counts;

    // Precompute sorted 2.5-unit search offsets up to 40
    for (const auto& a : actors) {
        const auto original = actor_boxes(a.anchor, a.kinds, a.turn);
        auto is_attached = [&](const btk::core::Vec3d& cand) {
            if (a.role == "pillar" || a.rule.mode == "attached") {
                return supported(actor_boxes(cand, a.kinds, a.turn)[0], a.regions, a.surface_tris);
            }
            return true;
        };

        auto first_conflict = has_conflicts(original, a.id, a.kinds);
        if (!first_conflict.has_value() && a.role == "lamp" &&
            on_floor(layout, part_floor_solids, a.anchor.x, a.anchor.z, kTowerHalf, a.anchor.y)) {
            first_conflict = SpaceVolume{a.parent, "lamp over floor", {}, std::nullopt, 0.0};
        }

        std::optional<btk::core::Vec3d> chosen;
        std::optional<BraceInfo> brace;
        if (!first_conflict.has_value() && is_attached(a.anchor)) {
            chosen = a.anchor;
        } else if (a.rule.mode != "locked") {
            const int reach = static_cast<int>(std::floor(a.rule.max_shift / 2.5));
            struct Off {
                double dx, dz;
            };
            std::vector<Off> offsets;
            for (int ix = -reach; ix <= reach; ++ix) {
                for (int iz = -reach; iz <= reach; ++iz) {
                    const double dx = ix * 2.5;
                    const double dz = iz * 2.5;
                    if (std::hypot(dx, dz) <= a.rule.max_shift + 1e-8) {
                        offsets.push_back({dx, dz});
                    }
                }
            }
            std::sort(offsets.begin(), offsets.end(), [](const Off& p, const Off& q) {
                const double dp = p.dx * p.dx + p.dz * p.dz;
                const double dq = q.dx * q.dx + q.dz * q.dz;
                if (std::abs(dp - dq) > 1e-9) return dp < dq;
                if (std::abs(std::abs(p.dx) - std::abs(q.dx)) > 1e-9) return std::abs(p.dx) < std::abs(q.dx);
                if (std::abs(p.dx - q.dx) > 1e-9) return p.dx < q.dx;
                return p.dz < q.dz;
            });

            for (const auto& [dx, dz] : offsets) {
                btk::core::Vec3d cand{a.anchor.x + dx, a.anchor.y, a.anchor.z + dz};
                if (!is_attached(cand)) continue;
                if (a.role == "lamp" && on_floor(layout, part_floor_solids, cand.x, cand.z, kTowerHalf, cand.y)) {
                    continue;
                }
                const auto cboxes = actor_boxes(cand, a.kinds, a.turn);
                if (!has_conflicts(cboxes, a.id, a.kinds).has_value()) {
                    chosen = cand;
                    break;
                }
            }

            if (!chosen.has_value() && a.rule.allow_brace) {
                if (!supported(original[0], a.regions, a.surface_tris)) {
                    throw std::invalid_argument(a.id + ": brace anchor is not under parent " + a.parent);
                }
                const Box6& ob = original[0];
                const btk::core::Vec3d anchor{0.5 * (ob[0] + ob[1]), ob[3] - 0.5, 0.5 * (ob[4] + ob[5])};
                for (const auto& [dx, dz] : offsets) {
                    btk::core::Vec3d cand{a.anchor.x + dx, a.anchor.y, a.anchor.z + dz};
                    const auto cboxes = actor_boxes(cand, a.kinds, a.turn);
                    if (has_conflicts(cboxes, a.id, {}).has_value()) continue;
                    bool hits_solid = false;
                    for (const auto& cb : cboxes) {
                        for (const auto& ps : part_solids) {
                            for (const auto& fb : ps) {
                                if (std::min(cb[1], fb[1]) - std::max(cb[0], fb[0]) > 1e-5 &&
                                    std::min(cb[3], fb[3]) - std::max(cb[2], fb[2]) > 1e-5 &&
                                    std::min(cb[5], fb[5]) - std::max(cb[4], fb[4]) > 1e-5) {
                                    hits_solid = true;
                                    break;
                                }
                            }
                            if (hits_solid) break;
                        }
                        if (hits_solid) break;
                    }
                    if (hits_solid) continue;
                    const std::array<btk::core::Vec3d, 2> ends{{
                        {anchor.x + dx, anchor.y, anchor.z + dz},
                        {anchor.x + dx, anchor.y - 4.0, anchor.z + dz},
                    }};
                    std::vector<Box6> b_boxes;
                    for (const auto& end : ends) {
                        b_boxes.push_back(box_inflate(Box6{
                            std::min(anchor.x, end.x), std::max(anchor.x, end.x),
                            std::min(anchor.y, end.y), std::max(anchor.y, end.y),
                            std::min(anchor.z, end.z), std::max(anchor.z, end.z),
                        }, 0.5));
                    }
                    if (has_conflicts(b_boxes, a.id, {}).has_value()) continue;
                    const std::size_t f0 = braces_mesh.face_count();
                    for (const auto& end : ends) {
                        btk::kit::add_bar(braces_mesh, anchor, end, 0.5);
                    }
                    chosen = cand;
                    brace = BraceInfo{anchor, ends, f0, braces_mesh.face_count()};
                    break;
                }
            }
        }

        if (!chosen.has_value() && !a.rule.allow_omit) {
            const std::string cause_kind = first_conflict ? first_conflict->kind : "attachment";
            const std::string cause_owner = first_conflict ? first_conflict->owner : a.parent;
            throw std::invalid_argument(
                a.id + ": cannot satisfy " + cause_kind + " against " + cause_owner +
                " within " + std::to_string(a.rule.max_shift) + " units");
        }

        const std::string action = !chosen.has_value() ? "omitted"
                                 : (brace.has_value() ? "braced"
                                 : ((std::abs(chosen->x - a.anchor.x) > 1e-9 ||
                                     std::abs(chosen->y - a.anchor.y) > 1e-9 ||
                                     std::abs(chosen->z - a.anchor.z) > 1e-9) ? "moved" : "kept"));

        occupied_sp.remove_owner(a.id);
        // Replace old reservation with new volumes (using a fresh volume owner key for the active pos)
        if (chosen.has_value()) {
            const auto new_boxes = actor_boxes(*chosen, a.kinds, a.turn);
            // Note: since remove_owner suppresses old owner id, append with the same id and unsuppress!
            occupied_sp.volumes.erase(
                std::remove_if(occupied_sp.volumes.begin(), occupied_sp.volumes.end(),
                               [&](const SpaceVolume& v) { return v.owner == a.id; }),
                occupied_sp.volumes.end());
            occupied_sp.restore_owner(a.id);
            for (const auto& b : new_boxes) occupied_sp.add_box(a.id, "scenery separation", b);
            if (brace.has_value()) {
                for (const auto& end : brace->ends) {
                    occupied_sp.add_box(a.id, "scenery separation", box_inflate(Box6{
                        std::min(brace->anchor.x, end.x), std::max(brace->anchor.x, end.x),
                        std::min(brace->anchor.y, end.y), std::max(brace->anchor.y, end.y),
                        std::min(brace->anchor.z, end.z), std::max(brace->anchor.z, end.z),
                    }, 0.5));
                }
            }
        }

        std::vector<std::string> obj_names;
        if (chosen.has_value()) {
            if (a.role == "lamp") {
                out_towers.push_back(*chosen);
                ++tower_cnt;
                char b1[32], b2[32];
                std::snprintf(b1, sizeof(b1), "Tower_%02d", tower_cnt);
                std::snprintf(b2, sizeof(b2), "Floor_Columns_%02d", tower_cnt);
                obj_names = {b1, b2};
            } else if (a.role == "pillar") {
                out_pillars.push_back(*chosen);
                ++col_cnt;
                char buf[32];
                std::snprintf(buf, sizeof(buf), "Floor_Columns_%02d", tower_cnt + col_cnt);
                obj_names = {buf};
            } else if (a.role == "pole") {
                out_sticks.push_back(*chosen);
                ++stick_cnt;
                char buf[32];
                std::snprintf(buf, sizeof(buf), "Stick_%02d", stick_cnt);
                obj_names = {buf};
            } else {
                const std::string kind = a.kinds[0];
                const int n = ++sup_counts[kind];
                out_supports.push_back(PlacedModuleFloor{kind, a.sector, *chosen, a.turn});
                char buf[64];
                std::snprintf(buf, sizeof(buf), "A%02d_%s_%02d", a.sector, kind.c_str(), n);
                obj_names = {buf};
            }
        }

        // Serialize binding metadata into rule_json for bind_scenery_objects & check_exported_scenery
        btk::core::JsonMutDoc bdoc;
        yyjson_mut_val* broot = yyjson_mut_obj(bdoc.get());
        yyjson_mut_doc_set_root(bdoc.get(), broot);
        yyjson_mut_obj_add_int(bdoc.get(), broot, "sector", a.sector);
        yyjson_mut_obj_add_bool(bdoc.get(), broot, "has_floor_surface", a.has_floor_surface);
        auto add_vec3 = [&](yyjson_mut_val* parent_o, const char* key, const btk::core::Vec3d& v) {
            yyjson_mut_val* arr = yyjson_mut_arr(bdoc.get());
            yyjson_mut_arr_add_real(bdoc.get(), arr, v.x);
            yyjson_mut_arr_add_real(bdoc.get(), arr, v.y);
            yyjson_mut_arr_add_real(bdoc.get(), arr, v.z);
            yyjson_mut_obj_add_val(bdoc.get(), parent_o, key, arr);
        };
        add_vec3(broot, "anchor", a.anchor);
        if (chosen.has_value()) add_vec3(broot, "position", *chosen);
        else yyjson_mut_obj_add_null(bdoc.get(), broot, "position");

        yyjson_mut_val* objs_m = yyjson_mut_arr(bdoc.get());
        for (const auto& on : obj_names) yyjson_mut_arr_add_strcpy(bdoc.get(), objs_m, on.c_str());
        yyjson_mut_obj_add_val(bdoc.get(), broot, "objects", objs_m);

        yyjson_mut_val* rule_m = yyjson_mut_obj(bdoc.get());
        yyjson_mut_obj_add_strcpy(bdoc.get(), rule_m, "mode", a.rule.mode.c_str());
        yyjson_mut_obj_add_real(bdoc.get(), rule_m, "max_shift", a.rule.max_shift);
        yyjson_mut_obj_add_bool(bdoc.get(), rule_m, "allow_brace", a.rule.allow_brace);
        yyjson_mut_obj_add_bool(bdoc.get(), rule_m, "allow_omit", a.rule.allow_omit);
        yyjson_mut_obj_add_strcpy(bdoc.get(), rule_m, "parent", a.rule.parent.c_str());
        yyjson_mut_obj_add_val(bdoc.get(), broot, "rule", rule_m);

        yyjson_mut_val* regs_m = yyjson_mut_arr(bdoc.get());
        for (const auto& r : a.regions) {
            yyjson_mut_val* ra = yyjson_mut_arr(bdoc.get());
            for (double v : r) yyjson_mut_arr_add_real(bdoc.get(), ra, v);
            yyjson_mut_arr_append(regs_m, ra);
        }
        yyjson_mut_obj_add_val(bdoc.get(), broot, "regions", regs_m);

        if (brace.has_value()) {
            yyjson_mut_val* bm = yyjson_mut_obj(bdoc.get());
            add_vec3(bm, "anchor", brace->anchor);
            yyjson_mut_val* ends_m = yyjson_mut_arr(bdoc.get());
            for (const auto& end : brace->ends) {
                yyjson_mut_val* ea = yyjson_mut_arr(bdoc.get());
                yyjson_mut_arr_add_real(bdoc.get(), ea, end.x);
                yyjson_mut_arr_add_real(bdoc.get(), ea, end.y);
                yyjson_mut_arr_add_real(bdoc.get(), ea, end.z);
                yyjson_mut_arr_append(ends_m, ea);
            }
            yyjson_mut_obj_add_val(bdoc.get(), bm, "ends", ends_m);
            yyjson_mut_val* fm = yyjson_mut_arr(bdoc.get());
            yyjson_mut_arr_add_uint(bdoc.get(), fm, brace->face_begin);
            yyjson_mut_arr_add_uint(bdoc.get(), fm, brace->face_end);
            yyjson_mut_obj_add_val(bdoc.get(), bm, "faces", fm);
            yyjson_mut_obj_add_val(bdoc.get(), broot, "brace", bm);
        }

        SceneryBinding sb;
        sb.id = a.id;
        sb.kind = a.kinds.empty() ? std::string{} : a.kinds[0];
        sb.role = a.role;
        sb.parent = a.parent;
        sb.action = action;
        sb.source = a.source;
        sb.from = a.anchor;
        sb.to = chosen.value_or(a.anchor);
        sb.turn = a.turn;
        sb.braced = brace.has_value();
        sb.rule_json = bdoc.dump(false);
        layout.scenery_bindings.push_back(std::move(sb));

        SceneryPlacement sp_rec;
        sp_rec.id = a.id;
        sp_rec.kind = a.kinds.empty() ? std::string{} : a.kinds[0];
        sp_rec.role = a.role;
        sp_rec.parent = a.parent;
        sp_rec.sector = a.sector;
        sp_rec.position = chosen.value_or(a.anchor);
        sp_rec.turn = a.turn;
        sp_rec.source = a.source;
        sp_rec.omitted = !chosen.has_value();
        layout.scenery_items.push_back(std::move(sp_rec));

        if (action != "kept") {
            yyjson_mut_val* co = yyjson_mut_obj(pdoc.get());
            yyjson_mut_obj_add_strcpy(pdoc.get(), co, "id", a.id.c_str());
            yyjson_mut_obj_add_strcpy(pdoc.get(), co, "kind", a.kinds[0].c_str());
            yyjson_mut_obj_add_strcpy(pdoc.get(), co, "parent", a.parent.c_str());
            yyjson_mut_val* fa = yyjson_mut_arr(pdoc.get());
            yyjson_mut_arr_add_real(pdoc.get(), fa, a.anchor.x);
            yyjson_mut_arr_add_real(pdoc.get(), fa, a.anchor.y);
            yyjson_mut_arr_add_real(pdoc.get(), fa, a.anchor.z);
            yyjson_mut_obj_add_val(pdoc.get(), co, "from", fa);
            if (chosen.has_value()) {
                yyjson_mut_val* ta = yyjson_mut_arr(pdoc.get());
                yyjson_mut_arr_add_real(pdoc.get(), ta, chosen->x);
                yyjson_mut_arr_add_real(pdoc.get(), ta, chosen->y);
                yyjson_mut_arr_add_real(pdoc.get(), ta, chosen->z);
                yyjson_mut_obj_add_val(pdoc.get(), co, "to", ta);
            } else {
                yyjson_mut_obj_add_null(pdoc.get(), co, "to");
            }
            yyjson_mut_obj_add_strcpy(pdoc.get(), co, "action", action.c_str());
            yyjson_mut_obj_add_strcpy(
                pdoc.get(), co, "reason",
                (first_conflict ? first_conflict->kind : std::string("attachment")).c_str());
            yyjson_mut_arr_append(parr, co);
        }
    }

    // Replace pillars with fitted pillar positions
    layout.pillars.clear();
    for (const auto& pp : out_pillars) {
        layout.pillars.push_back(PillarPlacement{1, pp});
    }
    layout.supports = std::move(out_supports);
    if (braces_mesh.face_count() > 0) {
        braces_mesh.write_obj(out_dir / "scenery_braces.obj");
        out_has_braces = true;
    }
    out_scenery_placement_json = pdoc.dump(true);
}

void check_exported_scenery(
    const RouteLayout& layout,
    const std::filesystem::path& out_dir,
    yyjson_val* manifest_root,
    const std::vector<std::vector<Box6>>& part_floor_solids,
    const std::vector<std::vector<std::array<btk::kit::Ring, 2>>>& part_rail_segments) {
    if (!manifest_root || !yyjson_is_obj(manifest_root)) return;
    yyjson_val* scenes = yyjson_obj_get(manifest_root, "scenes");
    if (!scenes || !yyjson_is_arr(scenes) || yyjson_arr_size(scenes) == 0) return;
    yyjson_val* objects_arr = yyjson_obj_get(yyjson_arr_get(scenes, 0), "objects");
    if (!objects_arr || !yyjson_is_arr(objects_arr)) return;

    struct LoadedObj {
        std::string name;
        btk::core::Vec3d pos{};
        double turn = 0.0;
        std::vector<std::string> groups;
        std::vector<btk::core::Triangle> world_tris;
        Box6 bbox{};
    };

    std::unordered_map<std::string, yyjson_val*> json_by_name;
    std::vector<yyjson_val*> json_objs;
    {
        std::size_t i = 0, m = 0;
        yyjson_val* ov = nullptr;
        yyjson_arr_foreach(objects_arr, i, m, ov) {
            if (!yyjson_is_obj(ov)) continue;
            if (auto nm = btk::core::json_str(ov, "name")) json_by_name[std::string(*nm)] = ov;
            json_objs.push_back(ov);
        }
    }

    std::map<std::string, std::vector<btk::core::Triangle>> raw_mesh_cache;
    auto resolve_mesh = [&](yyjson_val* ov) -> std::string {
        yyjson_val* cur = ov;
        for (int d = 0; d < 16 && cur != nullptr; ++d) {
            yyjson_val* mv = yyjson_obj_get(cur, "mesh");
            if (!mv || !yyjson_is_obj(mv)) return {};
            if (auto o = btk::core::json_str(mv, "obj"); o && !o->empty()) return std::string(*o);
            auto of = btk::core::json_str(mv, "of");
            if (!of || of->empty()) break;
            auto it = json_by_name.find(std::string(*of));
            cur = (it != json_by_name.end()) ? it->second : nullptr;
        }
        return {};
    };

    std::vector<LoadedObj> loaded;
    std::unordered_map<std::string, std::size_t> idx_by_name;
    for (yyjson_val* ov : json_objs) {
        auto nm = btk::core::json_str(ov, "name");
        if (!nm) continue;
        LoadedObj lo;
        lo.name = std::string(*nm);
        if (yyjson_val* tr = yyjson_obj_get(ov, "transform")) {
            if (yyjson_val* p = yyjson_obj_get(tr, "position"); p && yyjson_is_arr(p) && yyjson_arr_size(p) >= 3) {
                lo.pos = {yyjson_get_num(yyjson_arr_get(p, 0)),
                          yyjson_get_num(yyjson_arr_get(p, 1)),
                          yyjson_get_num(yyjson_arr_get(p, 2))};
            }
            if (yyjson_val* r = yyjson_obj_get(tr, "rotation_euler_deg"); r && yyjson_is_arr(r) && yyjson_arr_size(r) >= 2) {
                lo.turn = yyjson_get_num(yyjson_arr_get(r, 1));
            }
        }
        if (yyjson_val* ga = yyjson_obj_get(ov, "groups"); ga && yyjson_is_arr(ga)) {
            std::size_t gi = 0, gm = 0;
            yyjson_val* gv = nullptr;
            yyjson_arr_foreach(ga, gi, gm, gv) {
                if (yyjson_is_str(gv)) lo.groups.emplace_back(yyjson_get_str(gv), yyjson_get_len(gv));
            }
        }
        const std::string mesh_file = resolve_mesh(ov);
        if (!mesh_file.empty()) {
            const auto mpath = out_dir / mesh_file;
            if (!raw_mesh_cache.contains(mesh_file) && std::filesystem::is_regular_file(mpath)) {
                raw_mesh_cache[mesh_file] = btk::core::read_obj(mpath);
            }
            const auto& base_tris = raw_mesh_cache[mesh_file];
            if (!base_tris.empty()) {
                Box6 bb{1e30, -1e30, 1e30, -1e30, 1e30, -1e30};
                const bool rot = std::abs(std::fmod(lo.turn, 360.0)) > 1e-6;
                lo.world_tris.reserve(base_tris.size());
                for (const auto& t : base_tris) {
                    btk::core::Triangle wt = t;
                    for (int k = 0; k < 3; ++k) {
                        const auto p = rot ? rotate_y_pt(t.points[k], lo.turn) : t.points[k];
                        wt.points[k] = {p.x + lo.pos.x, p.y + lo.pos.y, p.z + lo.pos.z};
                        bb[0] = std::min(bb[0], wt.points[k].x); bb[1] = std::max(bb[1], wt.points[k].x);
                        bb[2] = std::min(bb[2], wt.points[k].y); bb[3] = std::max(bb[3], wt.points[k].y);
                        bb[4] = std::min(bb[4], wt.points[k].z); bb[5] = std::max(bb[5], wt.points[k].z);
                    }
                    lo.world_tris.push_back(std::move(wt));
                }
                lo.bbox = bb;
            }
        }
        idx_by_name[lo.name] = loaded.size();
        loaded.push_back(std::move(lo));
    }

    auto is_scenery_name = [](const std::string& n) {
        return n.rfind("Tower_", 0) == 0 || n.rfind("Floor_Columns_", 0) == 0 ||
               n.rfind("Stick_", 0) == 0 || n == "Support_Scenery" ||
               n.find("_FanTower_Pillar_") != std::string::npos;
    };

    std::set<std::string> registered;
    for (const auto& sb : layout.scenery_bindings) {
        try {
            auto doc = btk::core::JsonDoc::parse(sb.rule_json);
            if (yyjson_val* oa = yyjson_obj_get(doc.root(), "objects"); oa && yyjson_is_arr(oa)) {
                std::size_t i = 0, m = 0;
                yyjson_val* v = nullptr;
                yyjson_arr_foreach(oa, i, m, v) {
                    if (yyjson_is_str(v)) registered.emplace(yyjson_get_str(v), yyjson_get_len(v));
                }
            }
        } catch (...) {
        }
    }

    const SpaceIndex route_sp = build_route_space(layout, part_rail_segments);
    for (const auto& lo : loaded) {
        if ((!registered.contains(lo.name) && !is_scenery_name(lo.name)) || lo.world_tris.empty()) continue;
        std::vector<Box6> boxes;
        if (lo.name == "Support_Scenery") {
            for (const auto& t : lo.world_tris) {
                boxes.push_back({
                    std::min({t.points[0].x, t.points[1].x, t.points[2].x}),
                    std::max({t.points[0].x, t.points[1].x, t.points[2].x}),
                    std::min({t.points[0].y, t.points[1].y, t.points[2].y}),
                    std::max({t.points[0].y, t.points[1].y, t.points[2].y}),
                    std::min({t.points[0].z, t.points[1].z, t.points[2].z}),
                    std::max({t.points[0].z, t.points[1].z, t.points[2].z}),
                });
            }
        } else {
            boxes.push_back(lo.bbox);
        }
        if (auto hit = route_sp.query_first(boxes, kSceneryMargin)) {
            throw std::invalid_argument(
                "exported scenery failed " + hit->kind + ": " + lo.name + " (against " + hit->owner + ")");
        }
    }

    // Collect floor_objs for _tower_hits_floor
    std::vector<std::pair<const LoadedObj*, Box6>> floor_objs;
    for (const auto& lo : loaded) {
        if (lo.world_tris.empty() || registered.contains(lo.name) || is_scenery_name(lo.name)) continue;
        if (std::find(lo.groups.begin(), lo.groups.end(), "Phys_Floors") == lo.groups.end()) continue;
        floor_objs.emplace_back(&lo, Box6{lo.bbox[0], lo.bbox[1], lo.bbox[2], lo.bbox[3] + kClashHeadroom, lo.bbox[4], lo.bbox[5]});
    }

    auto tower_hits_floor = [&](const Box6& tbox) {
        const Box6 tb = box_inset(tbox);
        for (const auto& [fo, fbb] : floor_objs) {
            if (!box_overlap(tb, fbb)) continue;
            for (const auto& t : fo->world_tris) {
                Box6 tbb{
                    std::min({t.points[0].x, t.points[1].x, t.points[2].x}),
                    std::max({t.points[0].x, t.points[1].x, t.points[2].x}),
                    std::min({t.points[0].y, t.points[1].y, t.points[2].y}),
                    std::max({t.points[0].y, t.points[1].y, t.points[2].y}) + kClashHeadroom,
                    std::min({t.points[0].z, t.points[1].z, t.points[2].z}),
                    std::max({t.points[0].z, t.points[1].z, t.points[2].z}),
                };
                if (box_overlap(tb, box_inset(tbb))) return true;
            }
        }
        return false;
    };

    SpaceIndex occ_check;
    struct BindingBoxes {
        std::string id;
        std::vector<Box6> boxes;
    };
    std::vector<BindingBoxes> all_binding_boxes;
    std::vector<btk::core::Vec3d> pole_positions;
    int pole_binding_count = 0;

    for (const auto& sb : layout.scenery_bindings) {
        if (sb.rule_json.empty()) continue;
        auto bdoc = btk::core::JsonDoc::parse(sb.rule_json);
        yyjson_val* r = bdoc.root();
        yyjson_val* rule_v = yyjson_obj_get(r, "rule");
        yyjson_val* pos_v = yyjson_obj_get(r, "position");
        if (!pos_v || yyjson_is_null(pos_v)) {
            if (!btk::core::json_bool(rule_v, "allow_omit").value_or(false)) {
                throw std::invalid_argument("exported scenery failed omission was not permitted: " + sb.id);
            }
            continue;
        }
        std::vector<std::string> names;
        if (yyjson_val* oa = yyjson_obj_get(r, "objects"); oa && yyjson_is_arr(oa)) {
            std::size_t i = 0, m = 0;
            yyjson_val* v = nullptr;
            yyjson_arr_foreach(oa, i, m, v) {
                if (yyjson_is_str(v)) names.emplace_back(yyjson_get_str(v), yyjson_get_len(v));
            }
        }
        if (names.empty()) {
            throw std::invalid_argument("exported scenery failed missing assembly object: " + sb.id);
        }
        std::vector<const LoadedObj*> members;
        for (const auto& n : names) {
            auto it = idx_by_name.find(n);
            if (it == idx_by_name.end() || loaded[it->second].world_tris.empty()) {
                throw std::invalid_argument("exported scenery failed missing assembly object or mesh: " + n);
            }
            members.push_back(&loaded[it->second]);
        }
        const auto pos = members[0]->pos;
        if (sb.role == "pole") {
            ++pole_binding_count;
            pole_positions.push_back(pos);
        } else if (sb.role == "lamp") {
            const LoadedObj* tower_obj = members[0];
            for (const auto* m : members) {
                if (m->name.rfind("Tower_", 0) == 0) { tower_obj = m; break; }
            }
            if (on_floor(layout, part_floor_solids, pos.x, pos.z, kTowerHalf, pos.y) ||
                tower_hits_floor(tower_obj->bbox)) {
                throw std::invalid_argument("exported scenery failed lamp over floor: " + members[0]->name);
            }
        }
        auto dist3 = [](btk::core::Vec3d a, btk::core::Vec3d b) {
            return std::sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z));
        };
        for (const auto* m : members) {
            if (dist3(m->pos, pos) > 1e-4) {
                throw std::invalid_argument("exported scenery failed frame sync: " + m->name);
            }
        }
        const std::string mode(btk::core::json_str(rule_v, "mode").value_or("locked"));
        const double max_shift = btk::core::json_num(rule_v, "max_shift").value_or(0.0);
        if (mode == "locked" && dist3(pos, sb.from) > 1e-4) {
            throw std::invalid_argument("exported scenery failed locked placement moved: " + members[0]->name);
        }
        if (std::abs(pos.y - sb.from.y) > 1e-4 ||
            std::hypot(pos.x - sb.from.x, pos.z - sb.from.z) > max_shift + 1e-4) {
            throw std::invalid_argument("exported scenery failed max_shift: " + members[0]->name);
        }

        if (sb.role == "pillar" || sb.role == "module") {
            std::vector<std::string> parent_objs;
            if (yyjson_val* po = yyjson_obj_get(r, "parent_objects"); po && yyjson_is_arr(po)) {
                std::size_t i = 0, m = 0;
                yyjson_val* v = nullptr;
                yyjson_arr_foreach(po, i, m, v) {
                    if (yyjson_is_str(v)) parent_objs.emplace_back(yyjson_get_str(v), yyjson_get_len(v));
                }
            }
            if (parent_objs.empty()) {
                throw std::invalid_argument("exported scenery failed missing parent object: " + sb.id);
            }
            std::vector<btk::core::Triangle> p_tris;
            for (const auto& pn : parent_objs) {
                auto pit = idx_by_name.find(pn);
                if (pit == idx_by_name.end()) {
                    throw std::invalid_argument("exported scenery failed owning platform missing: " + pn);
                }
                const auto& wt = loaded[pit->second].world_tris;
                p_tris.insert(p_tris.end(), wt.begin(), wt.end());
            }
            std::vector<Box6> regions;
            if (yyjson_val* ra = yyjson_obj_get(r, "regions"); ra && yyjson_is_arr(ra)) {
                std::size_t i = 0, m = 0;
                yyjson_val* v = nullptr;
                yyjson_arr_foreach(ra, i, m, v) {
                    if (yyjson_is_arr(v) && yyjson_arr_size(v) == 6) {
                        regions.push_back({
                            yyjson_get_num(yyjson_arr_get(v, 0)), yyjson_get_num(yyjson_arr_get(v, 1)),
                            yyjson_get_num(yyjson_arr_get(v, 2)), yyjson_get_num(yyjson_arr_get(v, 3)),
                            yyjson_get_num(yyjson_arr_get(v, 4)), yyjson_get_num(yyjson_arr_get(v, 5)),
                        });
                    }
                }
            }
            yyjson_val* brace_v = yyjson_obj_get(r, "brace");
            if (brace_v && yyjson_is_obj(brace_v)) {
                const Box6 orig{
                    members[0]->bbox[0] + sb.from.x - pos.x, members[0]->bbox[1] + sb.from.x - pos.x,
                    members[0]->bbox[2] + sb.from.y - pos.y, members[0]->bbox[3] + sb.from.y - pos.y,
                    members[0]->bbox[4] + sb.from.z - pos.z, members[0]->bbox[5] + sb.from.z - pos.z,
                };
                if (!supported(orig, regions, p_tris)) {
                    throw std::invalid_argument("exported scenery failed brace anchor has no contact: " + sb.id);
                }
            } else if (sb.role == "pillar" || mode == "attached") {
                if (!supported(members[0]->bbox, regions, p_tris)) {
                    throw std::invalid_argument("exported scenery failed capital has no contact: " + sb.id);
                }
            }
        }

        std::vector<Box6> mboxes;
        for (const auto* m : members) mboxes.push_back(m->bbox);
        for (const auto& mb : mboxes) occ_check.add_box(sb.id, "scenery separation", mb);
        all_binding_boxes.push_back({sb.id, std::move(mboxes)});
    }

    for (const auto& bb : all_binding_boxes) {
        if (auto hit = occ_check.query_first(bb.boxes, 0.0, bb.id)) {
            throw std::invalid_argument("exported scenery failed scenery separation: " + bb.id);
        }
    }
    if (pole_binding_count == 2 && !poles_symmetric(pole_positions, layout.balloon)) {
        throw std::invalid_argument("exported scenery failed finish poles symmetry");
    }
}

} // namespace btk::route::detail
