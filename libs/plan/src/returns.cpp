#include "btk/plan/returns.hpp"

#include "btk/core/geometry.hpp"
#include "btk/core/obj.hpp"
#include "btk/kit/floors.hpp"
#include "btk/plan/router.hpp"
#include "btk/route/analysis.hpp"
#include "btk/route/falls.hpp"
#include "btk/route/layout.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <stdexcept>

namespace btk::plan {

namespace {

yyjson_mut_val* deep_copy_json(yyjson_mut_doc* dst, yyjson_val* src) {
    if (!src) return yyjson_mut_null(dst);
    switch (yyjson_get_type(src)) {
        case YYJSON_TYPE_NULL:
            return yyjson_mut_null(dst);
        case YYJSON_TYPE_BOOL:
            return yyjson_mut_bool(dst, yyjson_get_bool(src));
        case YYJSON_TYPE_NUM: {
            if (yyjson_is_uint(src)) return yyjson_mut_uint(dst, yyjson_get_uint(src));
            if (yyjson_is_sint(src)) return yyjson_mut_sint(dst, yyjson_get_sint(src));
            return yyjson_mut_real(dst, yyjson_get_real(src));
        }
        case YYJSON_TYPE_STR: {
            const char* s = yyjson_get_str(src);
            const size_t n = yyjson_get_len(src);
            return yyjson_mut_strncpy(dst, s ? s : "", n);
        }
        case YYJSON_TYPE_ARR: {
            yyjson_mut_val* arr = yyjson_mut_arr(dst);
            size_t i, m;
            yyjson_val* item;
            yyjson_arr_foreach(src, i, m, item) {
                yyjson_mut_arr_append(arr, deep_copy_json(dst, item));
            }
            return arr;
        }
        case YYJSON_TYPE_OBJ: {
            yyjson_mut_val* obj = yyjson_mut_obj(dst);
            yyjson_obj_iter it = yyjson_obj_iter_with(src);
            yyjson_val* k;
            while ((k = yyjson_obj_iter_next(&it))) {
                yyjson_val* v = yyjson_obj_iter_get_val(k);
                const char* ks = yyjson_get_str(k);
                const size_t kn = yyjson_get_len(k);
                yyjson_mut_val* mk = yyjson_mut_strncpy(dst, ks ? ks : "", kn);
                yyjson_mut_obj_add(obj, mk, deep_copy_json(dst, v));
            }
            return obj;
        }
        default:
            return yyjson_mut_null(dst);
    }
}

std::string part_id_of(const btk::route::PartRecord& part) {
    if (!part.entity_id.empty()) return part.entity_id;
    return "sector/" + std::to_string(part.sector) + "/" + part.what + "/" + std::to_string(part.step);
}

bool vec3_near(btk::core::Vec3d a, btk::core::Vec3d b, double eps = 1e-5) noexcept {
    return std::abs(a.x - b.x) <= eps && std::abs(a.y - b.y) <= eps && std::abs(a.z - b.z) <= eps;
}

bool markers_equal(const btk::route::MarkerPlacement& a, const btk::route::MarkerPlacement& b) noexcept {
    return vec3_near(a.position, b.position) &&
           std::abs(a.heading.x - b.heading.x) <= 1e-5 &&
           std::abs(a.heading.y - b.heading.y) <= 1e-5;
}

bool boxes_overlap(const btk::route::Box6& a, const btk::route::Box6& b) noexcept {
    return a[0] < b[1] && a[1] > b[0] &&
           a[2] < b[3] && a[3] > b[2] &&
           a[4] < b[5] && a[5] > b[4];
}

btk::core::Vec3d read_vec3_or(yyjson_val* v, btk::core::Vec3d fallback = {}) noexcept {
    if (!v || !yyjson_is_arr(v) || yyjson_arr_size(v) < 3) return fallback;
    return {
        yyjson_get_num(yyjson_arr_get(v, 0)),
        yyjson_get_num(yyjson_arr_get(v, 1)),
        yyjson_get_num(yyjson_arr_get(v, 2)),
    };
}

} // namespace

ReturnPlanResult plan_return(
    yyjson_val* route_obj,
    const std::string& source_name,
    const std::string& target_name,
    const std::string& edge_id,
    const std::optional<std::string>& side,
    const std::optional<std::string>& target_side,
    int max_expansions) {
    constexpr std::string_view letters = "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ";
    if (edge_id.empty() || letters.find(edge_id.front()) == letters.npos ||
        edge_id.find_first_not_of(std::string(letters) + "0123456789_.-") != edge_id.npos) {
        throw std::invalid_argument("invalid return edge ID");
    }
    if (side.has_value() && *side != "straight" && *side != "left" && *side != "right") {
        throw std::invalid_argument("invalid source side: " + *side);
    }
    if (target_side.has_value() && *target_side != "straight" && *target_side != "left" && *target_side != "right") {
        throw std::invalid_argument("invalid target side: " + *target_side);
    }
    if (max_expansions < 1 || max_expansions > 10000) {
        throw std::invalid_argument("max_expansions must be in 1..10000");
    }

    const auto layout = btk::route::layout_route(route_obj);
    for (const auto& br : layout.branch_records) {
        if (br.id == edge_id) {
            throw std::invalid_argument("duplicate return edge ID: " + edge_id);
        }
    }

    auto sit = layout.named.find(source_name);
    auto tit = layout.named.find(target_name);
    if (sit == layout.named.end()) throw std::invalid_argument("unknown source area: " + source_name);
    if (tit == layout.named.end()) throw std::invalid_argument("unknown target area: " + target_name);
    if (sit->second.sector <= tit->second.sector) {
        throw std::invalid_argument("return path source must be in a later sector than target");
    }

    // Collect occupied branch sides, area dimensions, and direct route pointers from route_obj.
    std::map<std::string, std::set<std::string>> used_sides;
    std::map<std::string, std::pair<double, double>> area_dims; // name -> (along, across)
    std::map<std::string, std::string> area_pointers;
    {
        std::size_t i = 0, n = 0, j = 0, m = 0, k = 0, l = 0;
        yyjson_val *sector = nullptr, *entry = nullptr, *branch = nullptr;
        yyjson_arr_foreach(yyjson_obj_get(route_obj, "sectors"), i, n, sector) {
            yyjson_arr_foreach(sector, j, m, entry) {
                if (!yyjson_is_obj(entry)) continue;
                yyjson_val* av = yyjson_obj_get(entry, "area");
                if (!av) continue;
                auto nm = btk::core::json_str(entry, "name");
                if (!nm || nm->empty()) continue;
                std::string name_s(*nm);
                if (yyjson_is_num(av)) {
                    const double sz = yyjson_get_num(av);
                    area_dims[name_s] = {sz, sz};
                } else if (yyjson_is_arr(av) && yyjson_arr_size(av) >= 2) {
                    area_dims[name_s] = {yyjson_get_num(yyjson_arr_get(av, 0)), yyjson_get_num(yyjson_arr_get(av, 1))};
                }
                area_pointers[name_s] = "/sectors/" + std::to_string(i) + "/" + std::to_string(j);

                std::string exit_side(btk::core::json_str(entry, "exit").value_or(""));
                if (exit_side.empty()) {
                    exit_side = std::string(btk::core::json_str(entry, "turn").value_or("straight"));
                }
                used_sides[name_s].insert(exit_side);

                yyjson_arr_foreach(yyjson_obj_get(entry, "branches"), k, l, branch) {
                    if (auto sd = btk::core::json_str(branch, "side"); sd && !sd->empty()) {
                        used_sides[name_s].insert(std::string(*sd));
                    }
                }
            }
        }
    }
    for (const auto& br : layout.branch_records) {
        if (!br.to_node.empty() && !br.to_port.empty()) {
            used_sides[br.to_node].insert(br.to_port);
        }
    }
    if (!area_pointers.contains(source_name)) {
        throw std::invalid_argument("source must be an editable direct area in route.json: " + source_name);
    }

    auto find_part_id = [&](const std::string& name, const btk::route::NamedLocation& loc) -> std::string {
        if (auto pit = area_pointers.find(name); pit != area_pointers.end()) {
            for (const auto& pr : layout.parts) {
                if (pr.pointer == pit->second) return part_id_of(pr);
            }
        }
        for (const auto& pr : layout.parts) {
            if (pr.sector == loc.sector && pr.what == "area") {
                if (pr.entity_id == "route/id/" + name) return part_id_of(pr);
            }
        }
        return "route/id/" + name;
    };

    const std::string src_part_id = find_part_id(source_name, sit->second);
    const std::string dst_part_id = find_part_id(target_name, tit->second);

    auto dims_of = [&](const std::string& name, const btk::route::NamedLocation& loc) -> std::pair<double, double> {
        if (auto dit = area_dims.find(name); dit != area_dims.end()) return dit->second;
        return {loc.width, loc.width};
    };
    const auto [src_along, src_across] = dims_of(source_name, sit->second);
    const auto [dst_along, dst_across] = dims_of(target_name, tit->second);

    auto area_ports = [&](const std::string& name, const btk::route::NamedLocation& loc) {
        const auto [along, across] = dims_of(name, loc);
        const double half_along = along * 0.5;
        const double half_across = across * 0.5;
        const auto d = loc.heading;
        const auto l = btk::core::left_of(d);
        const auto r = btk::core::right_of(d);
        const double y = loc.position.y + btk::kit::kFloorRise;
        const auto occ_it = used_sides.find(name);
        auto is_used = [&](const std::string& s) {
            return occ_it != used_sides.end() && occ_it->second.count(s) > 0;
        };
        std::vector<std::pair<std::string, PortPose>> out;
        if (!is_used("straight")) {
            out.emplace_back("straight", PortPose{loc.position.x + d.x * half_along, y, loc.position.z + d.y * half_along, d, 0.0, "floor", 5.0});
        }
        if (!is_used("left")) {
            out.emplace_back("left", PortPose{loc.position.x + l.x * half_across, y, loc.position.z + l.y * half_across, l, 0.0, "floor", 5.0});
        }
        if (!is_used("right")) {
            out.emplace_back("right", PortPose{loc.position.x + r.x * half_across, y, loc.position.z + r.y * half_across, r, 0.0, "floor", 5.0});
        }
        return out;
    };

    const auto src_ports = area_ports(source_name, sit->second);
    const auto dst_ports = area_ports(target_name, tit->second);

    struct PairCand {
        std::string s_side;
        std::string t_side;
        PortPose p;
        PortPose q;
        double dist;
    };
    std::vector<PairCand> pairs;
    for (const auto& [sn, sp] : src_ports) {
        if (side.has_value() && *side != sn) continue;
        for (const auto& [tn, tp] : dst_ports) {
            if (target_side.has_value() && *target_side != tn) continue;
            const double d = std::hypot(sp.x - tp.x, sp.y - tp.y, sp.z - tp.z);
            pairs.push_back({sn, tn, sp, tp, d});
        }
    }
    if (pairs.empty()) {
        throw std::invalid_argument("no available pair of area ports");
    }
    std::sort(pairs.begin(), pairs.end(), [](const PairCand& a, const PairCand& b) { return a.dist < b.dist; });

    auto in_area_footprint = [](
        btk::core::Vec3d pt,
        const btk::route::NamedLocation& loc,
        double along,
        double across) noexcept {
        const double dx = pt.x - loc.position.x;
        const double dz = pt.z - loc.position.z;
        const auto r = btk::core::right_of(loc.heading);
        const double fwd = dx * loc.heading.x + dz * loc.heading.y;
        const double sid = dx * r.x + dz * r.y;
        return std::abs(fwd) <= along * 0.5 + 0.15 &&
               std::abs(sid) <= across * 0.5 + 0.15 &&
               pt.y >= loc.position.y - btk::kit::kFloorWall - 1.0 &&
               pt.y <= loc.position.y + btk::kit::kFloorRise + 4.5 + 1.0;
    };

    // Build obstacle volumes from checkpoints, balloon, mechanisms/elements/modules, props (with swept latch moves),
    // floor grids, rail/beam runs, and track segments. Source/target areas are tagged with their part IDs and ignored
    // via `req.ignore_owners` (NO distance cutoff).
    std::vector<SpaceVolume> space;
    for (std::size_t ci = 0; ci < layout.checkpoints.size(); ++ci) {
        const auto& p = layout.checkpoints[ci].position;
        space.push_back(SpaceVolume{
            "checkpoint/" + std::to_string(ci + 1), "activation",
            {p.x - 7.0, p.x + 7.0, p.y - 7.0, p.y + 7.0, p.z - 7.0, p.z + 7.0}});
    }
    if (layout.balloon.has_value()) {
        const auto& p = layout.balloon->position;
        for (const auto& kb : btk::route::ball_keepout_boxes(p, layout.balloon->heading)) {
            space.push_back(SpaceVolume{"finish/balloon", "balloon departure", kb});
        }
        space.push_back(SpaceVolume{
            "finish/balloon", "solid",
            {p.x - 9.0, p.x + 9.0, p.y - 5.0, p.y + 12.0, p.z - 9.0, p.z + 9.0}});
    }

    for (const auto& pr : layout.parts) {
        const std::string pid = part_id_of(pr);
        for (const auto& el : pr.elements) {
            const auto& p = el.position;
            space.push_back(SpaceVolume{
                pid, "mechanism",
                {p.x - 5.0, p.x + 5.0, p.y - 5.0, p.y + 5.0, p.z - 5.0, p.z + 5.0}});
        }
        for (const auto& mod : pr.modules) {
            const auto& p = mod.position;
            space.push_back(SpaceVolume{
                pid, "mechanism",
                {p.x - 5.0, p.x + 5.0, p.y - 5.0, p.y + 5.0, p.z - 5.0, p.z + 5.0}});
        }
        for (const auto& mf : pr.module_floors) {
            const auto& p = mf.position;
            space.push_back(SpaceVolume{
                pid, "mechanism",
                {p.x - 5.0, p.x + 5.0, p.y - 5.0, p.y + 5.0, p.z - 5.0, p.z + 5.0}});
        }
    }
    for (const auto& dm : layout.detached_mechanisms) {
        const auto& p = dm.position;
        space.push_back(SpaceVolume{
            "detached/" + dm.id, "mechanism",
            {p.x - 5.0, p.x + 5.0, p.y - 5.0, p.y + 5.0, p.z - 5.0, p.z + 5.0}});
    }
    for (const auto& el : layout.elevators) {
        space.push_back(SpaceVolume{"elevator/" + el.id, "mechanism", el.corridor});
    }

    // Props + swept latch moves from scripts
    {
        std::map<std::string, std::vector<btk::core::Vec3d>> latch_moves;
        yyjson_val* scripts_val = yyjson_obj_get(route_obj, "scripts");
        yyjson_val* script_items = nullptr;
        if (scripts_val && yyjson_is_arr(scripts_val)) {
            script_items = scripts_val;
        } else if (scripts_val && yyjson_is_obj(scripts_val)) {
            script_items = yyjson_obj_get(scripts_val, "items");
        }
        if (script_items && yyjson_is_arr(script_items)) {
            std::size_t si = 0, sm = 0;
            yyjson_val* sc = nullptr;
            yyjson_arr_foreach(script_items, si, sm, sc) {
                if (btk::core::json_str(sc, "kind") != "latch") continue;
                yyjson_val* moves = yyjson_obj_get(sc, "moves");
                if (!moves || !yyjson_is_arr(moves)) continue;
                std::size_t mi = 0, mm = 0;
                yyjson_val* mv = nullptr;
                yyjson_arr_foreach(moves, mi, mm, mv) {
                    auto tgt = btk::core::json_str(mv, "target");
                    if (!tgt || tgt->empty()) continue;
                    auto& list = latch_moves[std::string(*tgt)];
                    if (yyjson_val* fv = yyjson_obj_get(mv, "from"); fv && yyjson_is_arr(fv) && yyjson_arr_size(fv) >= 3) {
                        list.push_back(read_vec3_or(fv));
                    }
                    if (yyjson_val* tv = yyjson_obj_get(mv, "to"); tv && yyjson_is_arr(tv) && yyjson_arr_size(tv) >= 3) {
                        list.push_back(read_vec3_or(tv));
                    }
                }
            }
        }

        yyjson_val* prop_defs = yyjson_obj_get(route_obj, "prop_defs");
        if (yyjson_val* props = yyjson_obj_get(route_obj, "props"); props && yyjson_is_arr(props)) {
            std::size_t pi = 0, pm = 0;
            yyjson_val* prop = nullptr;
            yyjson_arr_foreach(props, pi, pm, prop) {
                const std::string pname(btk::core::json_str(prop, "name").value_or("prop_" + std::to_string(pi)));
                const btk::core::Vec3d pos = read_vec3_or(yyjson_obj_get(prop, "position"));
                double radius = 2.0;
                yyjson_val* def_obj = prop;
                if (auto dname = btk::core::json_str(prop, "def"); dname && prop_defs && yyjson_is_obj(prop_defs)) {
                    std::string ds(*dname);
                    if (yyjson_val* dv = yyjson_obj_get(prop_defs, ds.c_str()); dv && yyjson_is_obj(dv)) {
                        def_obj = dv;
                    }
                }
                if (yyjson_val* parts = yyjson_obj_get(def_obj, "parts"); parts && yyjson_is_arr(parts)) {
                    std::size_t shi = 0, shm = 0;
                    yyjson_val* shape = nullptr;
                    yyjson_arr_foreach(parts, shi, shm, shape) {
                        if (yyjson_val* box = yyjson_obj_get(shape, "box"); box && yyjson_is_obj(box)) {
                            const auto c = read_vec3_or(yyjson_obj_get(box, "center"));
                            const auto h = read_vec3_or(yyjson_obj_get(box, "half"));
                            const double r = std::hypot(c.x, c.y, c.z) + std::hypot(h.x, h.y, h.z);
                            radius = std::max(radius, r);
                        }
                    }
                }
                btk::route::Box6 bb{pos.x, pos.x, pos.y, pos.y, pos.z, pos.z};
                if (auto mit = latch_moves.find(pname); mit != latch_moves.end()) {
                    for (const auto& mp : mit->second) {
                        bb[0] = std::min(bb[0], mp.x); bb[1] = std::max(bb[1], mp.x);
                        bb[2] = std::min(bb[2], mp.y); bb[3] = std::max(bb[3], mp.y);
                        bb[4] = std::min(bb[4], mp.z); bb[5] = std::max(bb[5], mp.z);
                    }
                }
                bb[0] -= radius; bb[1] += radius;
                bb[2] -= radius; bb[3] += radius;
                bb[4] -= radius; bb[5] += radius;
                space.push_back(SpaceVolume{"prop/" + pname, "prop", bb});
            }
        }
    }

    // Floor grid pieces and rail/beam runs
    for (std::size_t si = 0; si < layout.sectors.size(); ++si) {
        const auto& sec = layout.sectors[si];
        for (std::size_t gi = 0; gi < sec.grids.size(); ++gi) {
            const auto& grid = sec.grids[gi];
            for (std::size_t pidx = 0; pidx < grid.pieces().size(); ++pidx) {
                std::set<std::size_t> only_p{pidx};
                btk::core::MeshBuilder probe;
                grid.build(probe, &only_p);
                if (probe.face_count() == 0) continue;
                const auto tris = btk::core::read_obj_text(probe.to_obj_text());
                if (tris.empty()) continue;
                btk::route::Box6 sb{1e30, -1e30, 1e30, -1e30, 1e30, -1e30};
                for (const auto& t : tris) {
                    for (const auto& pt : t.points) {
                        sb[0] = std::min(sb[0], pt.x); sb[1] = std::max(sb[1], pt.x);
                        sb[2] = std::min(sb[2], pt.y); sb[3] = std::max(sb[3], pt.y);
                        sb[4] = std::min(sb[4], pt.z); sb[5] = std::max(sb[5], pt.z);
                    }
                }
                const btk::core::Vec3d center{0.5 * (sb[0] + sb[1]), sb[3] - btk::kit::kFloorRise, 0.5 * (sb[4] + sb[5])};
                std::string owner = "floor/" + std::to_string(si + 1) + "/" + std::to_string(gi) + "/" + std::to_string(pidx);
                if (grid.pieces()[pidx].kind == "area") {
                    if (in_area_footprint(center, sit->second, src_along, src_across)) owner = src_part_id;
                    else if (in_area_footprint(center, tit->second, dst_along, dst_across)) owner = dst_part_id;
                }
                space.push_back(SpaceVolume{owner, "road", sb});
                space.push_back(SpaceVolume{owner, "room", {sb[0], sb[1], sb[2], sb[3] + 4.5, sb[4], sb[5]}});
            }
        }
        for (std::size_t ri = 0; ri < sec.rails.runs.size(); ++ri) {
            const auto& rings = sec.rails.runs[ri].rings;
            for (std::size_t rki = 1; rki < rings.size(); ++rki) {
                const auto& a = rings[rki - 1];
                const auto& b = rings[rki];
                const double reach = std::max(a.gauge * 0.5 + a.radius, b.gauge * 0.5 + b.radius);
                const double rpad = std::max(reach, 2.0);
                space.push_back(SpaceVolume{
                    "rail/" + std::to_string(si + 1) + "/" + std::to_string(ri) + "/" + std::to_string(rki),
                    "rail",
                    {std::min(a.x, b.x) - rpad, std::max(a.x, b.x) + rpad,
                     std::min(a.y, b.y) - a.radius, std::max(a.y, b.y) + 4.5,
                     std::min(a.z, b.z) - rpad, std::max(a.z, b.z) + rpad}});
            }
        }
    }

    // Track segments (covering non-grid turns/ramps/freeform pieces with exact lateral width)
    for (std::size_t pi = 1; pi < layout.points3d.size(); ++pi) {
        const auto& a = layout.points3d[pi - 1];
        const auto& b = layout.points3d[pi];
        const double dx = b.x - a.x;
        const double dz = b.z - a.z;
        const double hlen = std::hypot(dx, dz);
        if (hlen < 1e-4) continue;
        const btk::core::Vec3d mid{(a.x + b.x) * 0.5, (a.y + b.y) * 0.5, (a.z + b.z) * 0.5};
        std::string owner = "track/" + std::to_string(pi);
        if (in_area_footprint(mid, sit->second, src_along, src_across)) owner = src_part_id;
        else if (in_area_footprint(mid, tit->second, dst_along, dst_across)) owner = dst_part_id;
        const double fx = dx / hlen;
        const double fz = dz / hlen;
        const double hw_x = std::abs(fz) * 2.5;
        const double hw_z = std::abs(fx) * 2.5;
        space.push_back(SpaceVolume{
            owner, "solid",
            {std::min(a.x, b.x) - hw_x, std::max(a.x, b.x) + hw_x,
             std::min(a.y, b.y) - btk::kit::kFloorWall, std::max(a.y, b.y) + btk::kit::kFloorRise + 4.5,
             std::min(a.z, b.z) - hw_z, std::max(a.z, b.z) + hw_z}});
    }

    const std::set<std::string> ignore_owners{src_part_id, dst_part_id};

    for (const auto& pc : pairs) {
        CorridorRequest req;
        req.edge_id = edge_id;
        req.priority = 1;
        req.start = pc.p;
        req.goal = pc.q;
        req.goal.heading = btk::core::back_of(pc.q.heading);
        req.ignore_owners = ignore_owners;
        try {
            const auto fc = route_free_segment(req, space, max_expansions);

            bool hits = false;
            for (const auto& fv : fc.volumes) {
                for (const auto& sv : space) {
                    if (ignore_owners.contains(sv.owner)) continue;
                    if (boxes_overlap(fv.box, sv.box)) {
                        hits = true;
                        break;
                    }
                }
                if (hits) break;
            }
            if (hits) continue;

            // Inject return branch into source area in a deep copy of route_obj
            btk::core::JsonMutDoc mdoc;
            yyjson_mut_val* root = deep_copy_json(mdoc.get(), route_obj);
            yyjson_mut_doc_set_root(mdoc.get(), root);
            yyjson_mut_obj_put(root, yyjson_mut_str(mdoc.get(), "schema_version"), yyjson_mut_int(mdoc.get(), 1));

            bool injected = false;
            if (yyjson_mut_val* secs = yyjson_mut_obj_get(root, "sectors"); secs && yyjson_mut_is_arr(secs)) {
                std::size_t si = 0, sm = 0;
                yyjson_mut_val* sec = nullptr;
                yyjson_mut_arr_foreach(secs, si, sm, sec) {
                    std::size_t pi = 0, pm = 0;
                    yyjson_mut_val* piece = nullptr;
                    yyjson_mut_arr_foreach(sec, pi, pm, piece) {
                        if (!yyjson_mut_is_obj(piece)) continue;
                        yyjson_mut_val* nm = yyjson_mut_obj_get(piece, "name");
                        if (!nm || !yyjson_mut_is_str(nm) || std::string_view(yyjson_mut_get_str(nm)) != source_name) continue;
                        yyjson_mut_val* brs = yyjson_mut_obj_get(piece, "branches");
                        if (!brs) {
                            brs = yyjson_mut_arr(mdoc.get());
                            yyjson_mut_obj_add_val(mdoc.get(), piece, "branches", brs);
                        }
                        yyjson_mut_val* br = yyjson_mut_obj(mdoc.get());
                        yyjson_mut_obj_add_strcpy(mdoc.get(), br, "id", edge_id.c_str());
                        yyjson_mut_obj_add_strcpy(mdoc.get(), br, "side", pc.s_side.c_str());
                        yyjson_mut_obj_add_str(mdoc.get(), br, "role", "optional");
                        yyjson_mut_obj_add_str(mdoc.get(), br, "end_mode", "rejoin");
                        yyjson_mut_obj_add_strcpy(mdoc.get(), br, "to", target_name.c_str());
                        yyjson_mut_obj_add_bool(mdoc.get(), br, "cross_sector", true);
                        yyjson_mut_obj_add_real(mdoc.get(), br, "rise", 0.0);

                        yyjson_mut_val* rarr = yyjson_mut_arr(mdoc.get());
                        yyjson_mut_val* fpp = yyjson_mut_obj(mdoc.get());
                        yyjson_mut_val* fps = yyjson_mut_obj(mdoc.get());
                        auto sdoc = btk::core::JsonDoc::parse(fc.segments_json);
                        yyjson_mut_obj_add_val(mdoc.get(), fps, "segments", deep_copy_json(mdoc.get(), sdoc.root()));
                        yyjson_mut_obj_add_real(mdoc.get(), fps, "width", fc.width);
                        yyjson_mut_obj_add_str(mdoc.get(), fps, "section", "v");
                        yyjson_mut_obj_add_real(mdoc.get(), fps, "step", 2.0);
                        yyjson_mut_obj_add_val(mdoc.get(), fpp, "floor_path", fps);
                        yyjson_mut_arr_append(rarr, fpp);
                        yyjson_mut_obj_add_val(mdoc.get(), br, "route", rarr);
                        yyjson_mut_arr_append(brs, br);
                        injected = true;
                        break;
                    }
                    if (injected) break;
                }
            }
            if (!injected) {
                throw std::runtime_error("could not locate editable source area in route.json: " + source_name);
            }

            const std::string updated = mdoc.dump(YYJSON_WRITE_PRETTY);
            auto check_doc = btk::core::JsonDoc::parse(updated);
            const auto after = btk::route::layout_route(check_doc.root());
            if (after.checkpoints.size() != layout.checkpoints.size() ||
                after.balloon.has_value() != layout.balloon.has_value()) {
                continue;
            }
            bool cp_ok = true;
            for (std::size_t ci = 0; ci < after.checkpoints.size(); ++ci) {
                if (!markers_equal(after.checkpoints[ci], layout.checkpoints[ci])) {
                    cp_ok = false;
                    break;
                }
            }
            if (!cp_ok) continue;
            if (after.balloon.has_value() && !markers_equal(*after.balloon, *layout.balloon)) {
                continue;
            }

            const auto prox = btk::route::scan_proximity_hazards(after, false);
            if (!prox.hazards.empty()) continue;

            double total_len = 0.0;
            for (std::size_t i = 0; i + 1 < fc.world_points.size(); ++i) {
                total_len += std::hypot(
                    fc.world_points[i + 1].x - fc.world_points[i].x,
                    fc.world_points[i + 1].y - fc.world_points[i].y,
                    fc.world_points[i + 1].z - fc.world_points[i].z);
            }
            return ReturnPlanResult{
                updated,
                ReturnPreview{edge_id, source_name, target_name, pc.s_side, pc.t_side, fc.world_points, fc.expansions_used, total_len},
            };
        } catch (const PlanFailure&) {
            continue;
        }
    }
    throw PlanFailure("invalid_constraint", "no collision-free return corridor found from " + source_name + " to " + target_name);
}

} // namespace btk::plan
