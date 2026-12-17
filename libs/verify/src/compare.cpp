#include "btk/verify/compare.hpp"

#include "btk/core/json_util.hpp"
#include "btk/core/shadow.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numeric>

namespace btk::verify {

SceneSnapshot snapshot_scene(
    const std::vector<btk::extract::SceneObject>& scene,
    std::string source_label) {
    SceneSnapshot snap;
    snap.source = std::move(source_label);
    std::map<std::string, int> occ;
    for (const auto& obj : scene) {
        ObjectSnapshot os;
        const int k = occ[obj.name]++;
        os.name = (k == 0) ? obj.name : (obj.name + "#" + std::to_string(k));
        os.visible = obj.visible;
        os.position = obj.at;
        os.groups.insert(obj.groups.begin(), obj.groups.end());
        os.triangle_count = obj.packed.triangle_count();
        if (!obj.packed.empty()) {
            const auto& pos = obj.packed.positions;
            const std::size_t n_tris = pos.size() / 9;
            // Hash translation-invariant, order-invariant quantized triangles so
            // moving an object reports only `moved` and face-reordered round-trips match.
            using QPt = std::array<int64_t, 3>;
            using QTri = std::array<QPt, 3>;
            auto quant = [&](float x, float y, float z) -> QPt {
                return {
                    static_cast<int64_t>(std::llround((static_cast<double>(x) - obj.at.x) * 1000.0)),
                    static_cast<int64_t>(std::llround((static_cast<double>(y) - obj.at.y) * 1000.0)),
                    static_cast<int64_t>(std::llround((static_cast<double>(z) - obj.at.z) * 1000.0)),
                };
            };
            std::vector<QTri> tris;
            tris.reserve(n_tris);
            for (std::size_t t = 0; t < n_tris; ++t) {
                const float* p = pos.data() + t * 9;
                QPt a = quant(p[0], p[1], p[2]);
                QPt b = quant(p[3], p[4], p[5]);
                QPt c = quant(p[6], p[7], p[8]);
                // Canonical cyclic rotation preserving winding
                if (b <= a && b <= c) {
                    tris.push_back({b, c, a});
                } else if (c <= a && c <= b) {
                    tris.push_back({c, a, b});
                } else {
                    tris.push_back({a, b, c});
                }
            }
            std::sort(tris.begin(), tris.end());
            std::vector<btk::core::Vec3d> pts;
            std::vector<uint32_t> idx(tris.size() * 3);
            pts.reserve(tris.size() * 3);
            for (std::size_t t = 0; t < tris.size(); ++t) {
                for (int k = 0; k < 3; ++k) {
                    const auto& q = tris[t][static_cast<std::size_t>(k)];
                    pts.push_back({static_cast<double>(q[0]), static_cast<double>(q[1]), static_cast<double>(q[2])});
                    idx[t * 3 + static_cast<std::size_t>(k)] = static_cast<uint32_t>(t * 3 + static_cast<std::size_t>(k));
                }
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
    return doc.dump(pretty ? YYJSON_WRITE_PRETTY : 0);
}

std::vector<HumanChange> describe_changes(
    const SceneSnapshot& a,
    const SceneSnapshot& b,
    const CompareReport& rep) {
    std::vector<HumanChange> out;
    std::set<std::string> paired_a, paired_b;

    // Pair uniquely matched removed + added objects with identical groups and position <= 1e-3u as renames
    for (const auto& old_nm : rep.only_in_a) {
        auto ait = a.objects.find(old_nm);
        if (ait == a.objects.end()) continue;
        std::vector<std::string> matches;
        for (const auto& new_nm : rep.only_in_b) {
            if (paired_b.contains(new_nm)) continue;
            auto bit = b.objects.find(new_nm);
            if (bit == b.objects.end()) continue;
            if (ait->second.groups == bit->second.groups &&
                btk::core::v_dist(ait->second.position, bit->second.position) <= 1e-3) {
                matches.push_back(new_nm);
            }
        }
        if (matches.size() == 1) {
            paired_a.insert(old_nm);
            paired_b.insert(matches[0]);
            out.push_back(HumanChange{"renamed", matches[0], "was " + old_nm});
        }
    }

    for (const auto& nm : rep.only_in_b) {
        if (!paired_b.contains(nm)) out.push_back(HumanChange{"added", nm, ""});
    }
    for (const auto& nm : rep.only_in_a) {
        if (!paired_a.contains(nm)) out.push_back(HumanChange{"removed", nm, ""});
    }
    for (const auto& m : rep.modified) {
        if (m.position_diff > 1e-3) {
            out.push_back(HumanChange{"moved", m.name, std::to_string(m.position_diff) + "u"});
        }
        if (m.geometry_changed) out.push_back(HumanChange{"reshaped", m.name, ""});
        if (m.visibility_changed) {
            const bool now_vis = b.objects.contains(m.name) ? b.objects.at(m.name).visible : true;
            out.push_back(HumanChange{now_vis ? "shown" : "hidden", m.name, ""});
        }
        if (m.groups_changed) out.push_back(HumanChange{"regrouped", m.name, ""});
    }
    return out;
}

std::vector<std::string> format_change_lines(
    const std::vector<HumanChange>& changes,
    std::size_t max_objects) {
    std::vector<std::string> lines;
    if (changes.empty()) {
        lines.push_back("No differences.");
        return lines;
    }
    std::size_t shown = 0;
    for (const auto& ch : changes) {
        if (shown >= max_objects) {
            lines.push_back("... and " + std::to_string(changes.size() - shown) + " more change(s)");
            break;
        }
        lines.push_back("  " + ch.verb + ": " + ch.name + (ch.detail.empty() ? "" : (" (" + ch.detail + ")")));
        ++shown;
    }
    return lines;
}

} // namespace btk::verify
