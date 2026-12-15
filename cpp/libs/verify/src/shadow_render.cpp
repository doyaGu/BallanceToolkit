#include "btk/verify/shadow_render.hpp"

#include "btk/core/json_util.hpp"
#include "btk/core/shadow.hpp"

#include <algorithm>

namespace btk::verify {

ShadowVerifyReport verify_shadow_geometry(
    const std::vector<btk::extract::SceneObject>& scene,
    double vertical_gap,
    double ball_height) {
    ShadowVerifyReport rep;

    struct IndexedShadow {
        const btk::extract::SceneObject* obj = nullptr;
        btk::core::UpwardTriIndex idx;
        double ymin = 0.0;
        double ymax = 0.0;
    };
    std::vector<IndexedShadow> shadows;
    for (const auto& obj : scene) {
        if (!obj.visible || obj.packed.empty()) continue;
        if (std::find(obj.groups.begin(), obj.groups.end(), "Shadow") == obj.groups.end()) continue;
        const auto& pos = obj.packed.positions;
        const std::size_t n_tris = pos.size() / 9;
        std::vector<btk::core::ShadowTri3> tris;
        tris.reserve(n_tris);
        for (std::size_t t = 0; t < n_tris; ++t) {
            const float* p = pos.data() + t * 9;
            tris.push_back({{
                {p[0], p[1], p[2]},
                {p[3], p[4], p[5]},
                {p[6], p[7], p[8]},
            }});
        }
        auto up_idx = btk::core::index_upward_triangles(tris);
        if (btk::core::has_intra_vertical_overlap(up_idx, btk::core::kShadowDefaultCellSize, vertical_gap)) {
            rep.findings.push_back(ShadowFinding{"intra_vertical_overlap", obj.name, ""});
        }
        shadows.push_back(IndexedShadow{&obj, std::move(up_idx), obj.packed.bbox_min.y, obj.packed.bbox_max.y});
    }
    rep.shadow_objects = shadows.size();

    // Cross-mesh upward bleed check
    for (std::size_t i = 0; i < shadows.size(); ++i) {
        for (std::size_t j = 0; j < shadows.size(); ++j) {
            if (i == j) continue;
            const auto& hi = shadows[i];
            const auto& lo = shadows[j];
            if (hi.ymax <= lo.ymin + vertical_gap) continue;
            if (hi.ymin > lo.ymax + ball_height) continue;
            if (std::min(hi.obj->packed.bbox_max.x, lo.obj->packed.bbox_max.x) -
                std::max(hi.obj->packed.bbox_min.x, lo.obj->packed.bbox_min.x) <= 1e-4 ||
                std::min(hi.obj->packed.bbox_max.z, lo.obj->packed.bbox_max.z) -
                std::max(hi.obj->packed.bbox_min.z, lo.obj->packed.bbox_min.z) <= 1e-4) {
                continue;
            }
            bool bleeds = false;
            auto check_pair = [&](const btk::core::ShadowTriEntry& ut, const btk::core::ShadowTriEntry& lt) -> bool {
                if (ut.bbox[3] <= lt.bbox[2] + vertical_gap) return false;
                if (std::min(ut.bbox[1], lt.bbox[1]) - std::max(ut.bbox[0], lt.bbox[0]) <= 1e-4 ||
                    std::min(ut.bbox[5], lt.bbox[5]) - std::max(ut.bbox[4], lt.bbox[4]) <= 1e-4) {
                    return false;
                }
                const auto poly = btk::core::xz_tri_intersection(ut.tri, lt.tri);
                return !poly.empty() &&
                       btk::core::tris_bleed_upward(poly, ut.tri, lt.tri, hi.ymin, vertical_gap, ball_height);
            };
            // Use spatial grid intersection between hi.idx and lo.idx instead of O(T1 * T2)
            for (const auto& [cell, hi_list] : hi.idx.tri_grid) {
                auto lit = lo.idx.tri_grid.find(cell);
                if (lit == lo.idx.tri_grid.end()) continue;
                for (std::size_t ui : hi_list) {
                    const auto& ut = hi.idx.up_tris[ui];
                    for (std::size_t li : lit->second) {
                        if (check_pair(ut, lo.idx.up_tris[li])) {
                            bleeds = true;
                            break;
                        }
                    }
                    if (bleeds) break;
                }
                if (bleeds) break;
            }
            if (!bleeds && !hi.idx.oversized.empty()) {
                for (std::size_t ui : hi.idx.oversized) {
                    for (const auto& lt : lo.idx.up_tris) {
                        if (check_pair(hi.idx.up_tris[ui], lt)) { bleeds = true; break; }
                    }
                    if (bleeds) break;
                }
            }
            if (!bleeds && !lo.idx.oversized.empty()) {
                for (const auto& ut : hi.idx.up_tris) {
                    for (std::size_t li : lo.idx.oversized) {
                        if (check_pair(ut, lo.idx.up_tris[li])) { bleeds = true; break; }
                    }
                    if (bleeds) break;
                }
            }
            if (bleeds) {
                rep.findings.push_back(ShadowFinding{"cross_mesh_bleed", hi.obj->name, lo.obj->name});
            }
        }
    }

    rep.status = rep.findings.empty() ? "passed" : "failed";
    return rep;
}

std::string ShadowVerifyReport::to_json(bool pretty) const {
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_strcpy(doc.get(), root, "status", status.c_str());
    yyjson_mut_obj_add_uint(doc.get(), root, "shadow_objects", shadow_objects);
    yyjson_mut_val* fa = yyjson_mut_arr(doc.get());
    for (const auto& f : findings) {
        yyjson_mut_val* fo = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_strcpy(doc.get(), fo, "kind", f.kind.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), fo, "object", f.object.c_str());
        if (!f.other_object.empty()) {
            yyjson_mut_obj_add_strcpy(doc.get(), fo, "other_object", f.other_object.c_str());
        }
        yyjson_mut_arr_append(fa, fo);
    }
    yyjson_mut_obj_add_val(doc.get(), root, "findings", fa);
    return doc.dump(pretty);
}

} // namespace btk::verify
