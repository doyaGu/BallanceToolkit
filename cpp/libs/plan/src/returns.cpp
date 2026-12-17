#include "btk/plan/returns.hpp"

#include "btk/core/geometry.hpp"
#include "btk/plan/router.hpp"
#include "btk/route/analysis.hpp"
#include "btk/route/layout.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace btk::plan {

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
        edge_id.find_first_not_of(std::string(letters) + "0123456789_.-") != edge_id.npos)
        throw std::invalid_argument("invalid return edge ID");
    size_t i,n,j,m,k,l;
    yyjson_val *sector, *entry, *branch;
    yyjson_arr_foreach(yyjson_obj_get(route_obj,"sectors"),i,n,sector) {
        yyjson_arr_foreach(sector,j,m,entry) {
            yyjson_arr_foreach(yyjson_obj_get(entry,"branches"),k,l,branch) {
                if (btk::core::json_str(branch,"id") == edge_id)
                    throw std::invalid_argument("duplicate return edge ID: " + edge_id);
            }
        }
    }
    if (max_expansions < 1 || max_expansions > 10000) {
        throw std::invalid_argument("max_expansions must be in 1..10000");
    }

    const auto layout = btk::route::layout_route(route_obj);
    auto sit = layout.named.find(source_name);
    auto tit = layout.named.find(target_name);
    if (sit == layout.named.end()) throw std::invalid_argument("unknown source area: " + source_name);
    if (tit == layout.named.end()) throw std::invalid_argument("unknown target area: " + target_name);
    if (sit->second.sector <= tit->second.sector) {
        throw std::invalid_argument("return path source must be in a later sector than target");
    }

    // Collect occupied branch sides and rectangular area dimensions from route_obj.
    std::map<std::string, std::set<std::string>> used_sides;
    std::map<std::string, std::pair<double, double>> area_dims; // name -> (along, across)
    yyjson_arr_foreach(yyjson_obj_get(route_obj, "sectors"), i, n, sector) {
        yyjson_arr_foreach(sector, j, m, entry) {
            if (!yyjson_is_obj(entry)) continue;
            auto nm = btk::core::json_str(entry, "name");
            if (!nm || nm->empty()) continue;
            std::string name_s(*nm);
            if (yyjson_val* av = yyjson_obj_get(entry, "area"); av && yyjson_is_arr(av) && yyjson_arr_size(av) >= 2) {
                area_dims[name_s] = {yyjson_get_num(yyjson_arr_get(av, 0)), yyjson_get_num(yyjson_arr_get(av, 1))};
            }
            if (j + 1 < m) used_sides[name_s].insert("straight");
            yyjson_arr_foreach(yyjson_obj_get(entry, "branches"), k, l, branch) {
                if (auto sd = btk::core::json_str(branch, "side"); sd && !sd->empty()) {
                    used_sides[name_s].insert(std::string(*sd));
                }
            }
        }
    }

    auto area_ports = [&](const std::string& name, const btk::route::NamedLocation& loc) {
        double half_along = loc.width * 0.5;
        double half_across = loc.width * 0.5;
        if (auto dit = area_dims.find(name); dit != area_dims.end()) {
            half_along = dit->second.first * 0.5;
            half_across = dit->second.second * 0.5;
        }
        const auto d = loc.heading;
        const auto l = btk::core::left_of(d);
        const auto r = btk::core::right_of(d);
        const double y = loc.position.y + btk::kit::kFloorRise;
        const auto occ_it = used_sides.find(name);
        auto is_used = [&](const std::string& s) {
            return occ_it != used_sides.end() && occ_it->second.count(s) > 0;
        };
        std::vector<std::pair<std::string, PortPose>> out;
        auto push_if_free = [&](const std::string& s, const PortPose& pp, bool force_allowed) {
            if (force_allowed || !is_used(s)) out.emplace_back(s, pp);
        };
        push_if_free("straight", {loc.position.x + d.x * half_along, y, loc.position.z + d.y * half_along, d, 0.0, "floor", 5.0},
                     (name == source_name && side.has_value() && *side == "straight") ||
                     (name == target_name && target_side.has_value() && *target_side == "straight"));
        push_if_free("left", {loc.position.x + l.x * half_across, y, loc.position.z + l.y * half_across, l, 0.0, "floor", 5.0},
                     (name == source_name && side.has_value() && *side == "left") ||
                     (name == target_name && target_side.has_value() && *target_side == "left"));
        push_if_free("right", {loc.position.x + r.x * half_across, y, loc.position.z + r.y * half_across, r, 0.0, "floor", 5.0},
                     (name == source_name && side.has_value() && *side == "right") ||
                     (name == target_name && target_side.has_value() && *target_side == "right"));
        if (out.empty()) {
            // Fall back to all sides if all ports were marked used
            out.push_back({"left", {loc.position.x + l.x * half_across, y, loc.position.z + l.y * half_across, l, 0.0, "floor", 5.0}});
            out.push_back({"right", {loc.position.x + r.x * half_across, y, loc.position.z + r.y * half_across, r, 0.0, "floor", 5.0}});
            out.push_back({"straight", {loc.position.x + d.x * half_along, y, loc.position.z + d.y * half_along, d, 0.0, "floor", 5.0}});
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
    std::sort(pairs.begin(), pairs.end(), [](const PairCand& a, const PairCand& b) { return a.dist < b.dist; });

    // Build obstacle volumes from checkpoints, balloon, mechanisms/elements, and existing track segments
    // (excluding immediate clearance spheres around source/target ports so entry/exit stay unblocked).
    std::vector<SpaceVolume> space;
    for (std::size_t ci = 0; ci < layout.checkpoints.size(); ++ci) {
        const auto& p = layout.checkpoints[ci].position;
        space.push_back(SpaceVolume{
            "checkpoint/" + std::to_string(ci + 1), "activation",
            {p.x - 7.0, p.x + 7.0, p.y - 7.0, p.y + 7.0, p.z - 7.0, p.z + 7.0}});
    }
    if (layout.balloon.has_value()) {
        const auto& p = layout.balloon->position;
        space.push_back(SpaceVolume{
            "balloon", "solid",
            {p.x - 9.0, p.x + 9.0, p.y - 5.0, p.y + 12.0, p.z - 9.0, p.z + 9.0}});
    }
    auto near_endpoint = [&](const btk::core::Vec3d& pt) {
        const double ds = std::hypot(pt.x - sit->second.position.x, pt.z - sit->second.position.z);
        const double dt = std::hypot(pt.x - tit->second.position.x, pt.z - tit->second.position.z);
        return ds < 12.0 || dt < 12.0;
    };
    for (std::size_t ei = 0; ei < layout.modules.size(); ++ei) {
        const auto& p = layout.modules[ei].position;
        if (near_endpoint(p)) continue;
        space.push_back(SpaceVolume{
            "module/" + std::to_string(ei), "solid",
            {p.x - 4.0, p.x + 4.0, p.y - 2.0, p.y + 6.0, p.z - 4.0, p.z + 4.0}});
    }
    for (std::size_t pi = 1; pi < layout.points3d.size(); ++pi) {
        const auto& a = layout.points3d[pi - 1];
        const auto& b = layout.points3d[pi];
        const btk::core::Vec3d mid{(a.x + b.x) * 0.5, (a.y + b.y) * 0.5, (a.z + b.z) * 0.5};
        if (near_endpoint(mid)) continue;
        const double pad = 3.0;
        space.push_back(SpaceVolume{
            "track/" + std::to_string(pi), "solid",
            {std::min(a.x, b.x) - pad, std::max(a.x, b.x) + pad,
             std::min(a.y, b.y) - 2.0, std::max(a.y, b.y) + 4.5,
             std::min(a.z, b.z) - pad, std::max(a.z, b.z) + pad}});
    }

    for (const auto& pc : pairs) {
        CorridorRequest req;
        req.edge_id = edge_id;
        req.priority = 1;
        req.start = pc.p;
        req.goal = pc.q;
        req.goal.heading = btk::core::back_of(pc.q.heading);
        try {
            const auto fc = route_free_segment(req, space, max_expansions);

            // Inject return branch into source area in a deep copy of route_obj
            btk::core::JsonMutDoc mdoc;
            yyjson_mut_val* root = yyjson_val_mut_copy(mdoc.get(), route_obj);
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
                        yyjson_mut_obj_add_val(mdoc.get(), fps, "segments", yyjson_val_mut_copy(mdoc.get(), sdoc.root()));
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
