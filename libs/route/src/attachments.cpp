#include "btk/core/embedded_assets.hpp"
#include "btk/core/obj.hpp"
#include "btk/core/types.hpp"
#include "btk/kit/floors.hpp"
#include "btk/route/falls.hpp"
#include "btk/route/layout.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace btk::route::detail {

std::string part_id(const PartRecord& part) {
    if (!part.entity_id.empty()) return part.entity_id;
    return "sector/" + std::to_string(part.sector) + "/" + part.what + "/" + std::to_string(part.step);
}

std::optional<double> surface_at(const btk::core::Triangle& tri, double x, double z) noexcept {
    const auto& a = tri.points[0];
    const auto& b = tri.points[1];
    const auto& c = tri.points[2];
    const double den = (b.z - c.z) * (a.x - c.x) + (c.x - b.x) * (a.z - c.z);
    if (std::abs(den) < 1e-10) return std::nullopt;
    const double u = ((b.z - c.z) * (x - c.x) + (c.x - b.x) * (z - c.z)) / den;
    const double v = ((c.z - a.z) * (x - c.x) + (a.x - c.x) * (z - c.z)) / den;
    const double w = 1.0 - u - v;
    if (std::min({u, v, w}) < -1e-5) return std::nullopt;
    return u * a.y + v * b.y + w * c.y;
}

bool surface_contact(const Box6& box, const std::vector<btk::core::Triangle>& triangles) noexcept {
    if (triangles.empty()) return true;
    const double top = box[3];
    const std::array<std::pair<double, double>, 5> probes{{
        {box[0], box[4]},
        {box[0], box[5]},
        {box[1], box[4]},
        {box[1], box[5]},
        {0.5 * (box[0] + box[1]), 0.5 * (box[4] + box[5])},
    }};
    for (const auto& [px, pz] : probes) {
        bool ok = false;
        for (const auto& tri : triangles) {
            auto y = surface_at(tri, px, pz);
            if (!y.has_value()) continue;
            if ((*y - 0.02 <= top && top <= *y + btk::kit::kFloorRise + 0.02) ||
                (*y - btk::kit::kFloorWall - 0.02 <= top &&
                 top <= *y - btk::kit::kFloorWall + btk::kit::kFloorRise + 0.02)) {
                ok = true;
                break;
            }
        }
        if (!ok) return false;
    }
    return true;
}

bool supported(
    const Box6& box,
    const std::vector<Box6>& regions,
    const std::vector<btk::core::Triangle>& surface_tris) {
    const double top = box[3];
    std::vector<const Box6*> cands;
    for (const auto& r : regions) {
        if (r[2] - 0.02 <= top && top <= r[3] + btk::kit::kFloorRise + 0.02 &&
            r[0] <= box[1] + 0.02 && r[1] >= box[0] - 0.02 &&
            r[4] <= box[5] + 0.02 && r[5] >= box[4] - 0.02) {
            cands.push_back(&r);
        }
    }
    if (cands.empty()) return false;

    std::vector<double> xs{box[0], box[1]};
    std::vector<double> zs{box[4], box[5]};
    for (const Box6* r : cands) {
        xs.push_back(std::max(box[0], std::min(box[1], (*r)[0])));
        xs.push_back(std::max(box[0], std::min(box[1], (*r)[1])));
        zs.push_back(std::max(box[4], std::min(box[5], (*r)[4])));
        zs.push_back(std::max(box[4], std::min(box[5], (*r)[5])));
    }
    auto dedup_sort = [](std::vector<double>& vals) {
        std::sort(vals.begin(), vals.end());
        std::vector<double> out;
        for (double v : vals) {
            if (out.empty() || std::abs(v - out.back()) > 1e-12) out.push_back(v);
        }
        vals.swap(out);
    };
    dedup_sort(xs);
    dedup_sort(zs);

    if (xs.size() < 2 || zs.size() < 2) return false;
    for (std::size_t ix = 0; ix + 1 < xs.size(); ++ix) {
        const double mx = 0.5 * (xs[ix] + xs[ix + 1]);
        for (std::size_t iz = 0; iz + 1 < zs.size(); ++iz) {
            const double mz = 0.5 * (zs[iz] + zs[iz + 1]);
            bool cell_covered = false;
            for (const Box6* r : cands) {
                if ((*r)[0] - 0.02 <= mx && mx <= (*r)[1] + 0.02 &&
                    (*r)[4] - 0.02 <= mz && mz <= (*r)[5] + 0.02) {
                    cell_covered = true;
                    break;
                }
            }
            if (!cell_covered) return false;
        }
    }
    if (!surface_tris.empty()) {
        return surface_contact(box, surface_tris);
    }
    return true;
}

bool poles_symmetric(
    const std::vector<btk::core::Vec3d>& positions,
    const std::optional<MarkerPlacement>& balloon) noexcept {
    if (positions.size() != 2 || !balloon.has_value()) return false;
    const auto& bp = balloon->position;
    const auto& bd = balloon->heading;
    auto to_local = [&](const btk::core::Vec3d& p) -> std::array<double, 3> {
        const double dx = p.x - bp.x;
        const double dz = p.z - bp.z;
        return {
            dx * bd.x + dz * bd.y,
            dx * bd.y - dz * bd.x,
            p.y - bp.y,
        };
    };
    const auto a = to_local(positions[0]);
    const auto b = to_local(positions[1]);
    return std::abs(a[0] - b[0]) < 1e-5 &&
           std::abs(a[2] - b[2]) < 1e-5 &&
           std::abs(a[1] + b[1]) < 1e-5 &&
           (a[1] * b[1]) < 0.0;
}

namespace {

std::string resolve_manifest_mesh_obj(
    yyjson_val* obj,
    const std::unordered_map<std::string, yyjson_val*>& by_name) {
    yyjson_val* cur = obj;
    for (int depth = 0; depth < 16 && cur != nullptr; ++depth) {
        yyjson_val* m = yyjson_obj_get(cur, "mesh");
        if (!m || !yyjson_is_obj(m)) return {};
        if (auto o = btk::core::json_str(m, "obj"); o && !o->empty()) {
            return std::string(*o);
        }
        auto of = btk::core::json_str(m, "of");
        if (!of || of->empty()) break;
        auto it = by_name.find(std::string(*of));
        cur = (it != by_name.end()) ? it->second : nullptr;
    }
    return {};
}

std::array<double, 3> read_obj_pos(yyjson_val* obj) {
    yyjson_val* tr = yyjson_obj_get(obj, "transform");
    yyjson_val* p = tr ? yyjson_obj_get(tr, "position") : nullptr;
    if (p && yyjson_is_arr(p) && yyjson_arr_size(p) >= 3) {
        return {
            yyjson_get_num(yyjson_arr_get(p, 0)),
            yyjson_get_num(yyjson_arr_get(p, 1)),
            yyjson_get_num(yyjson_arr_get(p, 2)),
        };
    }
    return {0.0, 0.0, 0.0};
}

} // namespace

void bind_scenery_objects(RouteLayout& layout, yyjson_val* manifest_root) {
    if (!manifest_root || !yyjson_is_obj(manifest_root)) return;
    yyjson_val* scenes = yyjson_obj_get(manifest_root, "scenes");
    if (!scenes || !yyjson_is_arr(scenes) || yyjson_arr_size(scenes) == 0) return;
    yyjson_val* objects = yyjson_obj_get(yyjson_arr_get(scenes, 0), "objects");
    if (!objects || !yyjson_is_arr(objects)) return;

    std::unordered_map<std::string, yyjson_val*> by_name;
    std::vector<yyjson_val*> obj_list;
    {
        std::size_t i = 0, m = 0;
        yyjson_val* ov = nullptr;
        yyjson_arr_foreach(objects, i, m, ov) {
            if (!yyjson_is_obj(ov)) continue;
            if (auto nm = btk::core::json_str(ov, "name")) {
                by_name[std::string(*nm)] = ov;
            }
            obj_list.push_back(ov);
        }
    }

    // Build module_floor -> non-support part names from data/resource_catalog.json
    std::map<std::string, std::vector<std::string>> module_floor_parts;
    if (auto ctxt = btk::core::load_asset_text("data/resource_catalog.json")) {
        auto cdoc = btk::core::JsonDoc::parse(*ctxt);
        yyjson_val* res = yyjson_obj_get(cdoc.root(), "resources");
        if (res && yyjson_is_obj(res)) {
            std::size_t ri = 0, rm = 0;
            yyjson_val *rk = nullptr, *rv = nullptr;
            yyjson_obj_foreach(res, ri, rm, rk, rv) {
                yyjson_val* pl = yyjson_obj_get(rv, "placement");
                auto mf_kind = btk::core::json_str(pl, "module_floor");
                if (!mf_kind) mf_kind = btk::core::json_str(pl, "module");
                if (!mf_kind) continue;
                yyjson_val* parts = yyjson_obj_get(rv, "parts");
                if (!parts || !yyjson_is_arr(parts)) continue;
                std::vector<std::string> names;
                std::size_t pi = 0, pm = 0;
                yyjson_val* pv = nullptr;
                yyjson_arr_foreach(parts, pi, pm, pv) {
                    if (btk::core::json_str(pv, "role") == "placement_marker") continue;
                    if (btk::core::json_bool(pv, "support").value_or(false)) continue;
                    if (auto pn = btk::core::json_str(pv, "name")) {
                        names.emplace_back(*pn);
                    }
                }
                if (!names.empty()) {
                    module_floor_parts[std::string(*mf_kind)] = std::move(names);
                }
            }
        }
    }

    std::unordered_map<std::string, const PartRecord*> parts_by_id;
    for (const auto& p : layout.parts) {
        parts_by_id[part_id(p)] = &p;
    }

    for (auto& binding : layout.scenery_bindings) {
        std::vector<std::string> parent_names;
        auto pit = parts_by_id.find(binding.parent);
        if (pit != parts_by_id.end()) {
            const PartRecord* part = pit->second;
            bool has_floor_surface = !part->grid_indices.empty();
            std::string existing_meta = binding.rule_json;
            if (!existing_meta.empty()) {
                try {
                    auto bdoc = btk::core::JsonDoc::parse(existing_meta);
                    if (auto hf = btk::core::json_bool(bdoc.root(), "has_floor_surface")) {
                        has_floor_surface = *hf;
                    }
                } catch (...) {
                }
            }
            if (has_floor_surface && part->sector >= 1 &&
                static_cast<std::size_t>(part->sector) <= layout.sectors.size()) {
                const auto& sec = layout.sectors[static_cast<std::size_t>(part->sector - 1)];
                const std::size_t chunk_count = std::max<std::size_t>(1, sec.floor_files.size());
                for (std::size_t ci = 0; ci < chunk_count; ++ci) {
                    char buf[64];
                    std::snprintf(buf, sizeof(buf), "A%02d_Floor_%02zu", part->sector, ci + 2);
                    parent_names.emplace_back(buf);
                }
            }
            for (const auto& mf : part->module_floors) {
                auto mfit = module_floor_parts.find(mf.kind);
                if (mfit == module_floor_parts.end()) continue;
                for (const auto& fn : mfit->second) {
                    const std::string want_obj = fn + ".obj";
                    for (yyjson_val* ov : obj_list) {
                        const auto mesh = resolve_manifest_mesh_obj(ov, by_name);
                        if (mesh != want_obj) continue;
                        const auto op = read_obj_pos(ov);
                        if (std::abs(op[0] - mf.position.x) < 1e-6 &&
                            std::abs(op[1] - mf.position.y) < 1e-6 &&
                            std::abs(op[2] - mf.position.z) < 1e-6) {
                            if (auto onm = btk::core::json_str(ov, "name")) {
                                parent_names.emplace_back(*onm);
                            }
                        }
                    }
                }
            }
        }

        // Update binding.rule_json with parent_objects & parent_positions
        btk::core::JsonMutDoc jdoc;
        yyjson_mut_val* root = nullptr;
        if (!binding.rule_json.empty()) {
            try {
                auto old = btk::core::JsonDoc::parse(binding.rule_json);
                root = yyjson_val_mut_copy(jdoc.get(), old.root());
            } catch (...) {
                root = nullptr;
            }
        }
        if (!root || !yyjson_mut_is_obj(root)) {
            root = yyjson_mut_obj(jdoc.get());
        }
        yyjson_mut_doc_set_root(jdoc.get(), root);

        yyjson_mut_val* po_arr = yyjson_mut_arr(jdoc.get());
        yyjson_mut_val* pp_obj = yyjson_mut_obj(jdoc.get());
        std::set<std::string> seen_parents;
        for (const auto& pn : parent_names) {
            if (!seen_parents.insert(pn).second) continue;
            yyjson_mut_arr_add_strcpy(jdoc.get(), po_arr, pn.c_str());
            auto oit = by_name.find(pn);
            if (oit != by_name.end()) {
                const auto op = read_obj_pos(oit->second);
                yyjson_mut_val* posa = yyjson_mut_arr(jdoc.get());
                yyjson_mut_arr_add_real(jdoc.get(), posa, op[0]);
                yyjson_mut_arr_add_real(jdoc.get(), posa, op[1]);
                yyjson_mut_arr_add_real(jdoc.get(), posa, op[2]);
                yyjson_mut_obj_add(pp_obj, yyjson_mut_strcpy(jdoc.get(), pn.c_str()), posa);
            }
        }
        yyjson_mut_obj_remove_key(root, "parent_objects");
        yyjson_mut_obj_remove_key(root, "parent_positions");
        yyjson_mut_obj_add_val(jdoc.get(), root, "parent_objects", po_arr);
        yyjson_mut_obj_add_val(jdoc.get(), root, "parent_positions", pp_obj);
        binding.rule_json = jdoc.dump(false);
    }
}

} // namespace btk::route::detail
