#include "btk/verify/compare.hpp"

#include "btk/core/json_util.hpp"
#include "btk/core/project.hpp"
#include "btk/core/shadow.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numeric>
#include <stdexcept>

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
            // Keep material and UV bindings attached to the same oriented face.
            // Numeric material IDs and triangle order can change during a repack.
            using Corner = std::array<int64_t, 5>;
            using Surface = std::array<Corner, 3>;
            std::vector<std::pair<Surface, std::string_view>> surfaces;
            surfaces.reserve(n_tris);
            const auto& uv = obj.packed.uvs;
            const auto& ids = obj.packed.tri_material_id;
            const auto& names = obj.packed.material_names_by_id;
            if ((!uv.empty() && uv.size() != 6 * n_tris) || (!ids.empty() && ids.size() != n_tris)) {
                throw std::runtime_error("Incomplete surface data for " + obj.name);
            }
            std::vector<QTri> tris;
            tris.reserve(n_tris);
            for (std::size_t t = 0; t < n_tris; ++t) {
                const float* p = pos.data() + t * 9;
                QPt a = quant(p[0], p[1], p[2]);
                QPt b = quant(p[3], p[4], p[5]);
                QPt c = quant(p[6], p[7], p[8]);
                tris.push_back(std::min({QTri{a,b,c}, QTri{b,c,a}, QTri{c,a,b}}));
                auto corner = [&](const QPt& point, std::size_t off) -> Corner {
                    auto texel = [&](std::size_t axis) -> int64_t {
                        if (uv.empty()) return 0;
                        const double v = uv[t * 6 + off * 2 + axis];
                        if (!std::isfinite(v) || std::abs(v) > 9e13) {
                            throw std::runtime_error("Invalid UV for " + obj.name);
                        }
                        return std::llround(v * 1e5);
                    };
                    return {point[0], point[1], point[2], texel(0), texel(1)};
                };
                const auto x = corner(a, 0), y = corner(b, 1), z = corner(c, 2);
                const auto mat = ids.empty() ? names.end() : names.find(ids[t]);
                surfaces.emplace_back(std::min({Surface{x,y,z}, Surface{y,z,x}, Surface{z,x,y}}),
                                      mat == names.end() ? std::string_view{} : std::string_view(mat->second));
            }
            std::sort(surfaces.begin(), surfaces.end());
            std::string bytes(1, uv.empty() ? 0 : 1);
            for (const auto& [face, material] : surfaces) {
                for (const auto& pt : face) {
                    bytes.append(reinterpret_cast<const char*>(pt.data()), pt.size() * sizeof(int64_t));
                }
                const uint64_t len = material.size();
                bytes.append(reinterpret_cast<const char*>(&len), sizeof(len));
                bytes.append(material);
            }
            os.surface_sha256 = btk::core::sha256_text(bytes);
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
        const bool surface_chg = oa.surface_sha256 != ob.surface_sha256;
        if (pdiff > pos_tol || vis_chg || grp_chg || geom_chg || surface_chg) {
            rep.modified.push_back(ObjectDiff{name, pdiff, vis_chg, grp_chg, geom_chg, surface_chg});
        }
    }
    for (const auto& [name, _] : b.objects) {
        if (!a.objects.contains(name)) rep.only_in_b.push_back(name);
    }
    rep.identical = rep.only_in_a.empty() && rep.only_in_b.empty() && rep.modified.empty();
    rep.objects_identical = rep.identical;
    auto physics = [](const SceneSnapshot& scene) {
        std::map<std::string, std::string> groups;
        for (const auto& [name, obj] : scene.objects)
            for (const auto& g : obj.groups)
                if (g.starts_with("Phys_") || g == "Shadow")
                    groups[name] += g + " ";
        return groups;
    };
    auto left = physics(a), right = physics(b);
    for (const auto& [name, groups] : right) left.try_emplace(name);
    for (const auto& [name, groups] : left)
        if (groups != right[name])
            rep.semantic_changes.push_back({"physics_groups", name, "membership", groups, right[name]});
    return rep;
}

CompareReport compare_nmo_files(
    const btk::core::Nmo& nmo,
    const std::filesystem::path& path_a,
    const std::filesystem::path& path_b,
    double pos_tol) {
    const auto sa = btk::extract::load_scene(path_a, nmo, true);
    const auto sb = btk::extract::load_scene(path_b, nmo, true);
    auto rep = compare_snapshots(
        snapshot_scene(sa, path_a.string()),
        snapshot_scene(sb, path_b.string()),
        pos_tol);
    compare_script_files(rep, nmo, path_a, path_b);
    return rep;
}

std::string CompareReport::to_json(bool pretty) const {
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_bool(doc.get(), root, "identical", identical);

    auto d = doc.get();
    auto scope = yyjson_mut_obj_add_obj(d, root, "scope");
    auto state = [&](const char* key, bool checked, bool same) {
        yyjson_mut_obj_add_str(d, scope, key, !checked ? "unchecked" : same ? "same" : "changed");
    };
    state("objects", true, objects_identical);
    bool scripts_same = true, physics_same = true, arrays_same = true;
    auto changes = yyjson_mut_obj_add_arr(d, root, "semantic_changes");
    for (const auto& c : semantic_changes) {
        if (c.scope == "data_arrays") arrays_same = false;
        if (c.scope == "scripts") scripts_same = false;
        if (c.scope == "physics_groups") physics_same = false;
        auto v = yyjson_mut_arr_add_obj(d, changes);
        yyjson_mut_obj_add_strcpy(d, v, "scope", c.scope.c_str());
        yyjson_mut_obj_add_strcpy(d, v, "name", c.name.c_str());
        yyjson_mut_obj_add_strcpy(d, v, "field", c.field.c_str());
        yyjson_mut_obj_add_strcpy(d, v, "before", c.before.c_str());
        yyjson_mut_obj_add_strcpy(d, v, "after", c.after.c_str());
    }
    state("physics_groups", true, physics_same);
    state("scripts", scripts_unchecked.empty(), scripts_same);
    state("data_arrays", arrays_unchecked.empty(), arrays_same);
    if (!arrays_unchecked.empty())
        yyjson_mut_obj_add_strcpy(d, root, "arrays_unchecked", arrays_unchecked.c_str());
    state("runtime", false, false);
    if (!scripts_unchecked.empty())
        yyjson_mut_obj_add_strcpy(d, root, "scripts_unchecked", scripts_unchecked.c_str());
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
        yyjson_mut_obj_add_bool(doc.get(), mo, "surface_changed", m.surface_changed);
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

    for (auto& c : rep.semantic_changes)
        if (c.scope != "physics_groups")
            out.push_back({c.scope, c.name, c.field + " " + c.before + " -> " + c.after});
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
        else if (m.surface_changed) out.push_back(HumanChange{"retextured", m.name, ""});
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
