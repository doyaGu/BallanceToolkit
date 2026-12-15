#include "btk/verify/compare.hpp"

#include "btk/core/json_util.hpp"
#include "btk/core/shadow.hpp"

#include <cmath>
#include <numeric>

namespace btk::verify {

SceneSnapshot snapshot_scene(
    const std::vector<btk::extract::SceneObject>& scene,
    std::string source_label) {
    SceneSnapshot snap;
    snap.source = std::move(source_label);
    for (const auto& obj : scene) {
        ObjectSnapshot os;
        os.name = obj.name;
        os.visible = obj.visible;
        os.position = obj.at;
        os.groups.insert(obj.groups.begin(), obj.groups.end());
        os.triangle_count = obj.packed.triangle_count();
        if (!obj.packed.empty()) {
            const auto& pos = obj.packed.positions;
            const std::size_t n_verts = pos.size() / 3;
            std::vector<btk::core::Vec3d> pts;
            std::vector<uint32_t> idx(n_verts);
            pts.reserve(n_verts);
            for (std::size_t i = 0; i < n_verts; ++i) {
                pts.push_back({pos[i * 3 + 0], pos[i * 3 + 1], pos[i * 3 + 2]});
                idx[i] = static_cast<uint32_t>(i);
            }
            os.geometry_sha256 = btk::core::geometry_digest(pts, idx);
        }
        snap.objects[os.name] = std::move(os);
    }
    return snap;
}

CompareReport compare_snapshots(
    const SceneSnapshot& a,
    const SceneSnapshot& b,
    double pos_tol) {
    CompareReport rep;
    for (const auto& [name, oa] : a.objects) {
        auto it = b.objects.find(name);
        if (it == b.objects.end()) {
            rep.only_in_a.push_back(name);
            continue;
        }
        const auto& ob = it->second;
        const double pdiff = btk::core::v_dist(oa.position, ob.position);
        const bool vis_chg = (oa.visible != ob.visible);
        const bool grp_chg = (oa.groups != ob.groups);
        const bool geom_chg = (oa.geometry_sha256 != ob.geometry_sha256);
        if (pdiff > pos_tol || vis_chg || grp_chg || geom_chg) {
            rep.modified.push_back(ObjectDiff{name, pdiff, vis_chg, grp_chg, geom_chg});
        }
    }
    for (const auto& [name, _] : b.objects) {
        if (!a.objects.contains(name)) rep.only_in_b.push_back(name);
    }
    rep.identical = rep.only_in_a.empty() && rep.only_in_b.empty() && rep.modified.empty();
    return rep;
}

CompareReport compare_nmo_files(
    const btk::core::Nmo& nmo,
    const std::filesystem::path& path_a,
    const std::filesystem::path& path_b,
    double pos_tol) {
    const auto sa = btk::extract::load_scene(path_a, nmo, true);
    const auto sb = btk::extract::load_scene(path_b, nmo, true);
    return compare_snapshots(
        snapshot_scene(sa, path_a.string()),
        snapshot_scene(sb, path_b.string()),
        pos_tol);
}

std::string CompareReport::to_json(bool pretty) const {
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_bool(doc.get(), root, "identical", identical);

    yyjson_mut_val* oa = yyjson_mut_arr(doc.get());
    for (const auto& s : only_in_a) yyjson_mut_arr_add_strcpy(doc.get(), oa, s.c_str());
    yyjson_mut_obj_add_val(doc.get(), root, "only_in_a", oa);

    yyjson_mut_val* ob = yyjson_mut_arr(doc.get());
    for (const auto& s : only_in_b) yyjson_mut_arr_add_strcpy(doc.get(), ob, s.c_str());
    yyjson_mut_obj_add_val(doc.get(), root, "only_in_b", ob);

    yyjson_mut_val* mod = yyjson_mut_arr(doc.get());
    for (const auto& m : modified) {
        yyjson_mut_val* mo = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_strcpy(doc.get(), mo, "name", m.name.c_str());
        yyjson_mut_obj_add_real(doc.get(), mo, "position_diff", m.position_diff);
        yyjson_mut_obj_add_bool(doc.get(), mo, "visibility_changed", m.visibility_changed);
        yyjson_mut_obj_add_bool(doc.get(), mo, "groups_changed", m.groups_changed);
        yyjson_mut_obj_add_bool(doc.get(), mo, "geometry_changed", m.geometry_changed);
        yyjson_mut_arr_append(mod, mo);
    }
    yyjson_mut_obj_add_val(doc.get(), root, "modified", mod);
    return doc.dump(pretty);
}

} // namespace btk::verify
