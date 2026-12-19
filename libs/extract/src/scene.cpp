#include "btk/extract/scene.hpp"
#include "btk/core/json_util.hpp"
#include "btk/core/obj.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <unordered_map>

namespace btk::extract {
namespace {

bool is_left_out(std::string_view name) noexcept {
    return name == "SkyLayer";
}

bool is_token_delim(char c) noexcept {
    return c == ' ' || c == '\t' || c == '\r' || c == '\n' ||
           c == '(' || c == ')' || c == '[' || c == ']' || c == ',' || c == ';';
}

struct NormalMatrix3 {
    double n00 = 1.0, n01 = 0.0, n02 = 0.0;
    double n10 = 0.0, n11 = 1.0, n12 = 0.0;
    double n20 = 0.0, n21 = 0.0, n22 = 1.0;

    static NormalMatrix3 from_mat4(const btk::core::Mat4d& m) noexcept {
        const double m0 = m[0], m1 = m[1], m2 = m[2];
        const double m4 = m[4], m5 = m[5], m6 = m[6];
        const double m8 = m[8], m9 = m[9], m10 = m[10];
        const double c00 = m5 * m10 - m6 * m9;
        const double c01 = m6 * m8 - m4 * m10;
        const double c02 = m4 * m9 - m5 * m8;
        const double c10 = m9 * m2 - m10 * m1;
        const double c11 = m10 * m0 - m8 * m2;
        const double c12 = m8 * m1 - m9 * m0;
        const double c20 = m1 * m6 - m2 * m5;
        const double c21 = m2 * m4 - m0 * m6;
        const double c22 = m0 * m5 - m1 * m4;
        const double det = m0 * c00 + m1 * c01 + m2 * c02;
        if (std::abs(det) > 1e-12) {
            const double inv_det = 1.0 / det;
            return {
                c00 * inv_det, c01 * inv_det, c02 * inv_det,
                c10 * inv_det, c11 * inv_det, c12 * inv_det,
                c20 * inv_det, c21 * inv_det, c22 * inv_det,
            };
        }
        return {m0, m1, m2, m4, m5, m6, m8, m9, m10};
    }

    btk::core::Vec3d transform(btk::core::Vec3d n) const noexcept {
        const double rx = n.x * n00 + n.y * n10 + n.z * n20;
        const double ry = n.x * n01 + n.y * n11 + n.z * n21;
        const double rz = n.x * n02 + n.y * n12 + n.z * n22;
        const double ln = std::sqrt(rx * rx + ry * ry + rz * rz);
        if (ln > 1e-12) {
            return {rx / ln, ry / ln, rz / ln};
        }
        return {0.0, 0.0, 0.0};
    }
};

} // namespace

btk::core::Mat4d parse_matrix_text(std::string_view text) {
    btk::core::Mat4d out = btk::core::kIdentityMat4d;
    std::vector<double> nums;
    nums.reserve(16);
    std::size_t i = 0;
    const std::size_t n = text.size();
    while (i < n) {
        while (i < n && is_token_delim(text[i])) ++i;
        std::size_t start = i;
        while (i < n && !is_token_delim(text[i])) ++i;
        if (i > start) {
            std::string tok(text.substr(start, i - start));
            char* endptr = nullptr;
            double v = std::strtod(tok.c_str(), &endptr);
            if (endptr && *endptr == '\0' && std::isfinite(v)) {
                nums.push_back(v);
            }
        }
    }
    if (nums.size() == 16) {
        for (std::size_t k = 0; k < 16; ++k) out[k] = nums[k];
    }
    return out;
}

std::vector<LevelObjectInfo> level_objects(
    const std::filesystem::path& path, const btk::core::Nmo& nmo) {
    std::unordered_map<uint32_t, std::vector<std::string>> groups_by_id;
    std::unordered_map<std::string, std::vector<std::string>> groups_by_name;
    bool has_member_ids = false;

    for (const auto& [gname, members] : nmo.groups(path)) {
        for (const auto& m : members) {
            if (m.id != 0) {
                has_member_ids = true;
                groups_by_id[m.id].push_back(gname);
            } else {
                groups_by_name[m.name].push_back(gname);
            }
        }
    }

    std::vector<LevelObjectInfo> out;
    for (const auto& doc : nmo.objects(path, "CK3dObject")) {
        yyjson_val* root = doc.root();
        if (!root || !yyjson_is_obj(root)) continue;

        LevelObjectInfo info;
        info.id = static_cast<uint32_t>(btk::core::json_int(root, "id").value_or(0));
        info.name = std::string(btk::core::json_str(root, "name").value_or(""));
        if (info.id != 0 && has_member_ids) {
            if (auto it = groups_by_id.find(info.id); it != groups_by_id.end()) {
                info.groups = it->second;
            }
        } else {
            if (auto it = groups_by_name.find(info.name); it != groups_by_name.end()) {
                info.groups = it->second;
            }
        }

        if (yyjson_val* fields = yyjson_obj_get(root, "fields"); fields && yyjson_is_arr(fields)) {
            std::size_t idx, max;
            yyjson_val* f;
            yyjson_arr_foreach(fields, idx, max, f) {
                auto fname = btk::core::json_str(f, "name").value_or("");
                yyjson_val* fval = yyjson_obj_get(f, "value");
                if (!fval || yyjson_is_null(fval)) continue;
                if (fname == "current_mesh") {
                    if (yyjson_is_int(fval)) {
                        int64_t mid = yyjson_get_sint(fval);
                        if (mid > 0) info.mesh_id = static_cast<uint32_t>(mid);
                    } else if (yyjson_is_str(fval)) {
                        std::string s(yyjson_get_str(fval), yyjson_get_len(fval));
                        try {
                            long long mid = std::stoll(s);
                            if (mid > 0) info.mesh_id = static_cast<uint32_t>(mid);
                        } catch (...) {
                        }
                    }
                } else if (fname == "world_matrix" && yyjson_is_str(fval)) {
                    info.matrix = parse_matrix_text(
                        std::string_view(yyjson_get_str(fval), yyjson_get_len(fval)));
                } else if (fname == "visibility_flags") {
                    if (yyjson_is_str(fval)) {
                        std::string_view sv(yyjson_get_str(fval), yyjson_get_len(fval));
                        info.visible = (sv.find("CK_OBJECT_INTERFACEOBJ") != std::string_view::npos);
                    } else if (yyjson_is_int(fval)) {
                        info.visible = (yyjson_get_uint(fval) & btk::core::kNmoCkObjectVisible) != 0;
                    }
                }
            }
        }
        out.push_back(std::move(info));
    }
    return out;
}

std::vector<SceneObject> load_manifest_project(
    const std::filesystem::path& source, bool hidden) {
    const std::filesystem::path manifest =
        std::filesystem::is_directory(source) ? (source / "manifest.json") : source;
    const std::filesystem::path base_dir = manifest.parent_path();

    std::ifstream in(manifest, std::ios::binary);
    if (!in) {
        throw std::runtime_error("failed to open manifest.json: " + manifest.string());
    }
    std::ostringstream oss;
    oss << in.rdbuf();
    auto doc = btk::core::JsonDoc::parse(oss.str());
    yyjson_val* root = doc.root();
    if (!root || !yyjson_is_obj(root)) {
        return {};
    }

    // Collect top-level group memberships (group.objects and group.members -> object id/name)
    std::map<std::string, std::vector<std::string>> extra_groups_by_ref;
    if (yyjson_val* grps = yyjson_obj_get(root, "groups"); grps && yyjson_is_arr(grps)) {
        std::size_t gi = 0, gm = 0;
        yyjson_val* g = nullptr;
        yyjson_arr_foreach(grps, gi, gm, g) {
            auto gname = btk::core::json_str(g, "name");
            if (!gname || gname->empty()) continue;
            for (const char* key : {"objects", "members"}) {
                yyjson_val* mems = yyjson_obj_get(g, key);
                if (!mems || !yyjson_is_arr(mems)) continue;
                std::size_t mi = 0, mm = 0;
                yyjson_val* mv = nullptr;
                yyjson_arr_foreach(mems, mi, mm, mv) {
                    if (yyjson_is_str(mv)) {
                        std::string ref(yyjson_get_str(mv), yyjson_get_len(mv));
                        auto& vec = extra_groups_by_ref[ref];
                        if (std::find(vec.begin(), vec.end(), *gname) == vec.end()) {
                            vec.emplace_back(*gname);
                        }
                    }
                }
            }
        }
    }

    std::vector<yyjson_val*> all_items;
    if (yyjson_val* scenes = yyjson_obj_get(root, "scenes"); scenes && yyjson_is_arr(scenes)) {
        std::size_t si = 0, sm = 0;
        yyjson_val* sc = nullptr;
        yyjson_arr_foreach(scenes, si, sm, sc) {
            if (yyjson_val* objs = yyjson_obj_get(sc, "objects"); objs && yyjson_is_arr(objs)) {
                std::size_t oi = 0, om = 0;
                yyjson_val* o = nullptr;
                yyjson_arr_foreach(objs, oi, om, o) {
                    if (o && yyjson_is_obj(o)) all_items.push_back(o);
                }
            }
        }
    }
    if (all_items.empty()) {
        if (yyjson_val* objs = yyjson_obj_get(root, "objects"); objs && yyjson_is_arr(objs)) {
            std::size_t oi = 0, om = 0;
            yyjson_val* o = nullptr;
            yyjson_arr_foreach(objs, oi, om, o) {
                if (o && yyjson_is_obj(o)) all_items.push_back(o);
            }
        }
    }

    // Pass 1: map object id/name -> OBJ path for shared `mesh.of` references.
    std::unordered_map<std::string, std::filesystem::path> obj_path_by_ref;
    for (yyjson_val* item : all_items) {
        if (yyjson_val* mesh = yyjson_obj_get(item, "mesh"); mesh && yyjson_is_obj(mesh)) {
            if (auto rel = btk::core::json_str(mesh, "obj"); rel.has_value() && !rel->empty()) {
                const auto p = base_dir / std::string(*rel);
                if (auto id = btk::core::json_str(item, "id"); id && !id->empty()) {
                    obj_path_by_ref[std::string(*id)] = p;
                }
                if (auto nm = btk::core::json_str(item, "name"); nm && !nm->empty()) {
                    obj_path_by_ref.emplace(std::string(*nm), p);
                }
            }
        }
    }

    std::vector<SceneObject> scene;
    scene.reserve(all_items.size());
    for (yyjson_val* item : all_items) {
        SceneObject obj;
        obj.name = std::string(btk::core::json_str(item, "name").value_or(""));
        const std::string item_id(btk::core::json_str(item, "id").value_or(""));
        if (yyjson_val* vis = yyjson_obj_get(item, "visible"); vis && yyjson_is_bool(vis)) {
            obj.visible = yyjson_get_bool(vis);
        }
        if (!hidden && !obj.visible) continue;

        std::set<std::string> grp_seen;
        if (yyjson_val* grps = yyjson_obj_get(item, "groups"); grps && yyjson_is_arr(grps)) {
            std::size_t gi = 0, gm = 0;
            yyjson_val* gv = nullptr;
            yyjson_arr_foreach(grps, gi, gm, gv) {
                if (yyjson_is_str(gv)) {
                    std::string gn(yyjson_get_str(gv), yyjson_get_len(gv));
                    if (grp_seen.insert(gn).second) obj.groups.push_back(std::move(gn));
                }
            }
        }
        for (const auto& ref_key : {item_id, obj.name}) {
            if (ref_key.empty()) continue;
            if (auto git = extra_groups_by_ref.find(ref_key); git != extra_groups_by_ref.end()) {
                for (const auto& gn : git->second) {
                    if (grp_seen.insert(gn).second) obj.groups.push_back(gn);
                }
            }
        }

        bool has_mat4 = false;
        btk::core::Mat4d mat4 = btk::core::kIdentityMat4d;
        double rot_x_deg = 0.0, rot_y_deg = 0.0, rot_z_deg = 0.0;
        btk::core::Vec3d scale{1.0, 1.0, 1.0};
        if (yyjson_val* tr = yyjson_obj_get(item, "transform"); tr && yyjson_is_obj(tr)) {
            if (yyjson_val* mv = yyjson_obj_get(tr, "matrix"); mv && yyjson_is_arr(mv) && yyjson_arr_size(mv) == 16) {
                has_mat4 = true;
                for (std::size_t k = 0; k < 16; ++k) mat4[k] = yyjson_get_num(yyjson_arr_get(mv, k));
                obj.at = {mat4[12], mat4[13], mat4[14]};
            } else {
                if (yyjson_val* pos = yyjson_obj_get(tr, "position"); pos && yyjson_is_arr(pos) && yyjson_arr_size(pos) >= 3) {
                    obj.at.x = yyjson_get_num(yyjson_arr_get(pos, 0));
                    obj.at.y = yyjson_get_num(yyjson_arr_get(pos, 1));
                    obj.at.z = yyjson_get_num(yyjson_arr_get(pos, 2));
                }
                if (yyjson_val* rot = yyjson_obj_get(tr, "rotation_euler_deg"); rot && yyjson_is_arr(rot) && yyjson_arr_size(rot) >= 3) {
                    rot_x_deg = yyjson_get_num(yyjson_arr_get(rot, 0));
                    rot_y_deg = yyjson_get_num(yyjson_arr_get(rot, 1));
                    rot_z_deg = yyjson_get_num(yyjson_arr_get(rot, 2));
                }
                if (yyjson_val* sc = yyjson_obj_get(tr, "scale"); sc && yyjson_is_arr(sc) && yyjson_arr_size(sc) >= 3) {
                    scale.x = yyjson_get_num(yyjson_arr_get(sc, 0));
                    scale.y = yyjson_get_num(yyjson_arr_get(sc, 1));
                    scale.z = yyjson_get_num(yyjson_arr_get(sc, 2));
                }
            }
        }

        std::optional<std::filesystem::path> obj_path;
        if (yyjson_val* mesh = yyjson_obj_get(item, "mesh"); mesh && yyjson_is_obj(mesh)) {
            if (auto rel = btk::core::json_str(mesh, "obj"); rel.has_value() && !rel->empty()) {
                obj_path = base_dir / std::string(*rel);
            } else if (auto ref = btk::core::json_str(mesh, "of"); ref.has_value() && !ref->empty()) {
                if (auto it = obj_path_by_ref.find(std::string(*ref)); it != obj_path_by_ref.end()) {
                    obj_path = it->second;
                }
            }
        }
        if (obj_path.has_value() && std::filesystem::is_regular_file(*obj_path)) {
            auto tris = btk::core::read_obj(*obj_path);
            if (has_mat4) {
                const auto nmat = NormalMatrix3::from_mat4(mat4);
                for (auto& t : tris) {
                    for (auto& pt : t.points) {
                        pt = btk::core::Vec3d{
                            pt.x * mat4[0] + pt.y * mat4[4] + pt.z * mat4[8] + mat4[12],
                            pt.x * mat4[1] + pt.y * mat4[5] + pt.z * mat4[9] + mat4[13],
                            pt.x * mat4[2] + pt.y * mat4[6] + pt.z * mat4[10] + mat4[14],
                        };
                    }
                    if (t.normals.has_value()) {
                        for (auto& n : *t.normals) {
                            n = nmat.transform(n);
                        }
                    }
                }
            } else {
                constexpr double kDeg2Rad = 3.14159265358979323846 / 180.0;
                const bool has_scale =
                    std::abs(scale.x - 1.0) > 1e-6 || std::abs(scale.y - 1.0) > 1e-6 || std::abs(scale.z - 1.0) > 1e-6;
                const bool has_rot =
                    std::abs(rot_x_deg) > 1e-6 || std::abs(rot_y_deg) > 1e-6 || std::abs(rot_z_deg) > 1e-6;
                const bool has_trans = (obj.at.x != 0.0 || obj.at.y != 0.0 || obj.at.z != 0.0);
                if (has_scale || has_rot || has_trans) {
                    const double cx = std::cos(rot_x_deg * kDeg2Rad), sx = std::sin(rot_x_deg * kDeg2Rad);
                    const double cy = std::cos(rot_y_deg * kDeg2Rad), sy = std::sin(rot_y_deg * kDeg2Rad);
                    const double cz = std::cos(rot_z_deg * kDeg2Rad), sz = std::sin(rot_z_deg * kDeg2Rad);
                    auto rotate_vec = [&](btk::core::Vec3d v) {
                        double y1 = v.y * cx - v.z * sx;
                        double z1 = v.y * sx + v.z * cx;
                        double x2 = v.x * cy + z1 * sy;
                        double z2 = -v.x * sy + z1 * cy;
                        double x3 = x2 * cz - y1 * sz;
                        double y3 = x2 * sz + y1 * cz;
                        return btk::core::Vec3d{x3, y3, z2};
                    };
                    btk::core::Mat4d comp = btk::core::kIdentityMat4d;
                    if (has_scale || has_rot) {
                        const btk::core::Vec3d ax = rotate_vec({scale.x, 0.0, 0.0});
                        const btk::core::Vec3d ay = rotate_vec({0.0, scale.y, 0.0});
                        const btk::core::Vec3d az = rotate_vec({0.0, 0.0, scale.z});
                        comp[0] = ax.x; comp[1] = ax.y; comp[2] = ax.z;
                        comp[4] = ay.x; comp[5] = ay.y; comp[6] = ay.z;
                        comp[8] = az.x; comp[9] = az.y; comp[10] = az.z;
                    }
                    const auto nmat = NormalMatrix3::from_mat4(comp);
                    for (auto& t : tris) {
                        for (auto& pt : t.points) {
                            if (has_scale) { pt.x *= scale.x; pt.y *= scale.y; pt.z *= scale.z; }
                            if (has_rot) pt = rotate_vec(pt);
                            pt.x += obj.at.x;
                            pt.y += obj.at.y;
                            pt.z += obj.at.z;
                        }
                        if ((has_scale || has_rot) && t.normals.has_value()) {
                            for (auto& n : *t.normals) {
                                n = nmat.transform(n);
                            }
                        }
                    }
                }
            }
            obj.packed = btk::core::pack_triangles(tris);
        }
        scene.push_back(std::move(obj));
    }
    return scene;
}

std::vector<SceneObject> load_level_cli_fallback(
    const std::filesystem::path& path, const btk::core::Nmo& nmo, bool hidden) {
    auto objs = level_objects(path, nmo);
    auto bridge = nmo.native_bridge();

    std::unordered_map<uint32_t, std::vector<btk::core::Triangle>> mesh_tris;
    if (bridge) {
        std::unordered_map<uint32_t, std::string> mat_names_by_id;
        try {
            for (const auto& o : nmo.object_list(path)) {
                if (o.class_name == "CKMaterial") {
                    mat_names_by_id.emplace(o.id, o.name);
                }
            }
        } catch (...) {
        }
        std::set<uint32_t> mids;
        for (const auto& o : objs) {
            if (o.mesh_id.has_value() && *o.mesh_id != 0) mids.insert(*o.mesh_id);
        }
        for (uint32_t mid : mids) {
            try {
                if (auto mv = bridge->mesh_view(path, mid); mv.has_value() && !mv->indices.empty() && mv->vertex_count > 0) {
                    const std::size_t n_verts = mv->vertex_count;
                    if (mv->vertices.size() < n_verts * 8) continue;

                    std::vector<btk::core::Vec3d> v_pos(n_verts);
                    std::vector<btk::core::Vec3d> v_nrm(n_verts);
                    std::vector<btk::core::Vec2d> v_uv(n_verts);
                    bool all_zero_normals = true;
                    for (std::size_t vi = 0; vi < n_verts; ++vi) {
                        const float* vp = mv->vertices.data() + vi * 8;
                        v_pos[vi] = {vp[0], vp[1], vp[2]};
                        v_nrm[vi] = {vp[3], vp[4], vp[5]};
                        v_uv[vi] = {vp[6], vp[7]};
                        if (all_zero_normals && (vp[3] != 0.0f || vp[4] != 0.0f || vp[5] != 0.0f)) {
                            all_zero_normals = false;
                        }
                    }

                    if (all_zero_normals) {
                        bool zero_normals_stored = false;
                        try {
                            auto mdoc = bridge->export_object_json(path, mid);
                            if (yyjson_val* flds = yyjson_obj_get(mdoc.root(), "fields"); flds && yyjson_is_arr(flds)) {
                                std::size_t fi = 0, fm = 0;
                                yyjson_val* fv = nullptr;
                                yyjson_arr_foreach(flds, fi, fm, fv) {
                                    if (btk::core::json_str(fv, "name").value_or("") == "zero_normals_stored") {
                                        zero_normals_stored = btk::core::json_bool(fv, "value").value_or(false);
                                        break;
                                    }
                                }
                            }
                        } catch (...) {
                        }
                        if (!zero_normals_stored) {
                            std::vector<btk::core::Vec3d> acc(n_verts, {0.0, 0.0, 0.0});
                            for (std::size_t k = 0; k + 2 < mv->indices.size(); k += 3) {
                                const uint16_t ia = mv->indices[k];
                                const uint16_t ib = mv->indices[k + 1];
                                const uint16_t ic = mv->indices[k + 2];
                                if (ia >= n_verts || ib >= n_verts || ic >= n_verts) continue;
                                const auto& pa = v_pos[ia];
                                const auto& pb = v_pos[ib];
                                const auto& pc = v_pos[ic];
                                const double ux = pb.x - pa.x, uy = pb.y - pa.y, uz = pb.z - pa.z;
                                const double vx = pc.x - pa.x, vy = pc.y - pa.y, vz = pc.z - pa.z;
                                const double nx = uy * vz - uz * vy;
                                const double ny = uz * vx - ux * vz;
                                const double nz = ux * vy - uy * vx;
                                const double ln = std::sqrt(nx * nx + ny * ny + nz * nz);
                                if (ln > 1e-12) {
                                    const double ix = nx / ln, iy = ny / ln, iz = nz / ln;
                                    acc[ia].x += ix; acc[ia].y += iy; acc[ia].z += iz;
                                    acc[ib].x += ix; acc[ib].y += iy; acc[ib].z += iz;
                                    acc[ic].x += ix; acc[ic].y += iy; acc[ic].z += iz;
                                }
                            }
                            for (std::size_t vi = 0; vi < n_verts; ++vi) {
                                const double ln = btk::core::v_len(acc[vi]);
                                v_nrm[vi] = (ln > 1e-12)
                                    ? btk::core::Vec3d{acc[vi].x / ln, acc[vi].y / ln, acc[vi].z / ln}
                                    : btk::core::Vec3d{0.0, 0.0, 0.0};
                            }
                        }
                    }

                    std::vector<std::string> mat_slots;
                    mat_slots.reserve(mv->material_ids.size());
                    for (std::size_t gi = 0; gi < mv->material_ids.size(); ++gi) {
                        const uint32_t mobj_id = mv->material_ids[gi];
                        std::string mname;
                        if (mobj_id != 0) {
                            if (auto mit = mat_names_by_id.find(mobj_id); mit != mat_names_by_id.end()) {
                                mname = mit->second;
                            }
                        }
                        if (mname.empty()) {
                            mname = "material_" + std::to_string(gi);
                        }
                        mat_slots.push_back(std::move(mname));
                    }
                    const std::optional<std::string> default_mat =
                        mat_slots.empty() ? std::nullopt : std::optional<std::string>(mat_slots[0]);

                    std::vector<btk::core::Triangle> ts;
                    const std::size_t tri_count = mv->indices.size() / 3;
                    ts.reserve(tri_count);
                    for (std::size_t fi = 0; fi < tri_count; ++fi) {
                        const uint16_t ia = mv->indices[fi * 3];
                        const uint16_t ib = mv->indices[fi * 3 + 1];
                        const uint16_t ic = mv->indices[fi * 3 + 2];
                        if (ia >= n_verts || ib >= n_verts || ic >= n_verts) continue;
                        btk::core::Triangle t;
                        if (fi < mv->face_materials.size()) {
                            const uint32_t gi = mv->face_materials[fi];
                            t.material = (gi < mat_slots.size()) ? std::optional<std::string>(mat_slots[gi]) : default_mat;
                        } else {
                            t.material = default_mat;
                        }
                        t.points = std::array<btk::core::Vec3d, 3>{{v_pos[ia], v_pos[ib], v_pos[ic]}};
                        t.uvs = std::array<btk::core::Vec2d, 3>{{v_uv[ia], v_uv[ib], v_uv[ic]}};
                        t.normals = std::array<btk::core::Vec3d, 3>{{v_nrm[ia], v_nrm[ib], v_nrm[ic]}};
                        ts.push_back(std::move(t));
                    }
                    mesh_tris.emplace(mid, std::move(ts));
                }
            } catch (...) {
            }
        }
    }

    if (mesh_tris.empty()) {
        static std::atomic<uint64_t> s_seq{0};
        const auto tmp = std::filesystem::temp_directory_path() /
            ("btk_scene_fb_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) +
             "_" + std::to_string(++s_seq));
        std::filesystem::create_directories(tmp);
        struct Cleanup {
            std::filesystem::path p;
            ~Cleanup() { std::error_code ec; std::filesystem::remove_all(p, ec); }
        } cleanup{tmp};
        try {
            auto edoc = nmo.run_json({"mesh", "export", "--out-dir", tmp.string(), "--all", path.string()});
            yyjson_val* data = yyjson_obj_get(edoc.root(), "data");
            yyjson_val* exported = data ? yyjson_obj_get(data, "exported") : nullptr;
            if (!exported && data) exported = yyjson_obj_get(data, "meshes");
            if (exported && yyjson_is_arr(exported)) {
                std::size_t ei = 0, em = 0;
                yyjson_val* item = nullptr;
                yyjson_arr_foreach(exported, ei, em, item) {
                    const uint32_t mid = static_cast<uint32_t>(btk::core::json_int(item, "id").value_or(0));
                    auto op = btk::core::json_str(item, "obj");
                    if (!op) op = btk::core::json_str(item, "path");
                    if (!op) op = btk::core::json_str(item, "file");
                    if (mid != 0 && op && !op->empty()) {
                        std::filesystem::path fp(*op);
                        if (!fp.is_absolute()) fp = tmp / fp;
                        if (std::filesystem::is_regular_file(fp)) {
                            mesh_tris.emplace(mid, btk::core::read_obj(fp));
                        }
                    }
                }
            }
            if (mesh_tris.empty()) {
                std::unordered_map<std::string, uint32_t> mesh_id_by_name;
                for (const auto& ms : nmo.object_list(path)) {
                    if (ms.class_name == "CKMesh" && !ms.name.empty()) mesh_id_by_name[ms.name] = ms.id;
                }
                for (const auto& entry : std::filesystem::directory_iterator(tmp)) {
                    if (!entry.is_regular_file() || entry.path().extension() != ".obj") continue;
                    const std::string stem = entry.path().stem().string();
                    uint32_t mid = 0;
                    if (auto mit = mesh_id_by_name.find(stem); mit != mesh_id_by_name.end()) {
                        mid = mit->second;
                    } else {
                        auto pos = stem.rfind('_');
                        std::string num_s = (pos != std::string::npos) ? stem.substr(pos + 1) : stem;
                        try { mid = static_cast<uint32_t>(std::stoul(num_s)); } catch (...) {}
                    }
                    if (mid != 0) mesh_tris.emplace(mid, btk::core::read_obj(entry.path()));
                }
            }
        } catch (...) {
        }
    }

    std::vector<SceneObject> scene;
    scene.reserve(objs.size());
    for (const auto& info : objs) {
        if (!hidden && !info.visible) continue;
        SceneObject obj;
        obj.name = info.name;
        obj.groups = info.groups;
        obj.visible = info.visible;
        obj.bind = info.matrix;
        obj.at = {info.matrix[12], info.matrix[13], info.matrix[14]};
        if (info.mesh_id.has_value()) {
            if (auto it = mesh_tris.find(*info.mesh_id); it != mesh_tris.end() && !it->second.empty()) {
                auto tris = it->second;
                const auto nmat = NormalMatrix3::from_mat4(info.matrix);
                for (auto& t : tris) {
                    for (auto& pt : t.points) {
                        pt = btk::core::Vec3d{
                            pt.x * info.matrix[0] + pt.y * info.matrix[4] + pt.z * info.matrix[8] + info.matrix[12],
                            pt.x * info.matrix[1] + pt.y * info.matrix[5] + pt.z * info.matrix[9] + info.matrix[13],
                            pt.x * info.matrix[2] + pt.y * info.matrix[6] + pt.z * info.matrix[10] + info.matrix[14],
                        };
                    }
                    if (t.normals.has_value()) {
                        for (auto& n : *t.normals) {
                            n = nmat.transform(n);
                        }
                    }
                }
                obj.packed = btk::core::pack_triangles(tris);
            }
        }
        scene.push_back(std::move(obj));
    }
    return scene;
}

std::vector<SceneObject> load_level(
    const std::filesystem::path& path, const btk::core::Nmo& nmo, bool hidden) {
    if (std::filesystem::is_directory(path) || path.filename() == "manifest.json") {
        return load_manifest_project(path, hidden);
    }
    uint32_t flags = btk::core::kSceneExtractDeriveNormals;
    if (hidden) flags |= btk::core::kSceneExtractIncludeHidden;

    auto geom = nmo.extract_scene_geometry(path, flags);
    if (!geom.has_value()) {
        return load_level_cli_fallback(path, nmo, hidden);
    }

    std::vector<SceneObject> scene;
    scene.reserve(geom->entities.size());
    for (const auto& ent : geom->entities) {
        const std::size_t start = ent.first_triangle;
        const std::size_t end = start + ent.triangle_count;

        SceneObject obj;
        obj.name = ent.name;
        obj.groups = ent.groups;
        obj.visible = ent.visible;
        for (size_t i = 0; i < 16; ++i) obj.bind[i] = ent.world_matrix[i];
        obj.at = {
            static_cast<double>(ent.world_matrix[12]),
            static_cast<double>(ent.world_matrix[13]),
            static_cast<double>(ent.world_matrix[14]),
        };

        if (end > start && end * 9 <= geom->positions_xyz.size()) {
            obj.packed.positions.assign(
                geom->positions_xyz.begin() + static_cast<std::ptrdiff_t>(start * 9),
                geom->positions_xyz.begin() + static_cast<std::ptrdiff_t>(end * 9));
            if (end * 9 <= geom->normals_xyz.size()) {
                obj.packed.normals.assign(
                    geom->normals_xyz.begin() + static_cast<std::ptrdiff_t>(start * 9),
                    geom->normals_xyz.begin() + static_cast<std::ptrdiff_t>(end * 9));
            }
            if (end * 6 <= geom->uvs_uv.size()) {
                obj.packed.uvs.assign(
                    geom->uvs_uv.begin() + static_cast<std::ptrdiff_t>(start * 6),
                    geom->uvs_uv.begin() + static_cast<std::ptrdiff_t>(end * 6));
            }
            if (end <= geom->tri_material_id.size()) {
                obj.packed.tri_material_id.assign(
                    geom->tri_material_id.begin() + static_cast<std::ptrdiff_t>(start),
                    geom->tri_material_id.begin() + static_cast<std::ptrdiff_t>(end));
            }
            if (end <= geom->tri_material_slot.size()) {
                obj.packed.tri_material_slot.assign(
                    geom->tri_material_slot.begin() + static_cast<std::ptrdiff_t>(start),
                    geom->tri_material_slot.begin() + static_cast<std::ptrdiff_t>(end));
            }
            if (!obj.packed.tri_material_id.empty() && !geom->material_names_by_id.empty()) {
                for (uint32_t mid : obj.packed.tri_material_id) {
                    if (obj.packed.material_names_by_id.find(mid) == obj.packed.material_names_by_id.end()) {
                        if (auto mit = geom->material_names_by_id.find(mid);
                            mit != geom->material_names_by_id.end()) {
                            obj.packed.material_names_by_id.emplace(mid, mit->second);
                        }
                    }
                }
            }
            obj.packed.bbox_min = {
                static_cast<double>(ent.bbox_min.x),
                static_cast<double>(ent.bbox_min.y),
                static_cast<double>(ent.bbox_min.z),
            };
            obj.packed.bbox_max = {
                static_cast<double>(ent.bbox_max.x),
                static_cast<double>(ent.bbox_max.y),
                static_cast<double>(ent.bbox_max.z),
            };
        }
        scene.push_back(std::move(obj));
    }
    return scene;
}

std::vector<SceneObject> load_scene(
    const std::filesystem::path& source, const btk::core::Nmo& nmo, bool hidden) {
    auto all = load_level(source, nmo, hidden);
    all.erase(
        std::remove_if(all.begin(), all.end(), [](const SceneObject& o) {
            return is_left_out(o.name);
        }),
        all.end());
    return all;
}

} // namespace btk::extract
