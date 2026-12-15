#include "btk/extract/motion.hpp"

#include "btk/core/geometry.hpp"
#include "btk/core/json_util.hpp"
#include "btk/core/project.hpp"
#include "btk/extract/materials.hpp"
#include "btk/extract/scene.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <stdexcept>
#include <vector>

namespace btk::extract {

namespace {

const std::vector<std::string> kOrder = {
    "P_Modul_17", "P_Modul_25", "P_Modul_37", "P_Modul_41",
    "P_Modul_26", "P_Modul_18",
    "P_Modul_01", "P_Modul_03", "P_Modul_08", "P_Modul_19",
    "P_Modul_29", "P_Modul_30", "P_Modul_34",
};

const std::map<std::string, std::pair<std::string, std::string>> kHinges = {
    {"P_Modul_17", {"Modul17_Dreharme", "P_Modul_17_HingeFrame"}},
    {"P_Modul_25", {"P_Modul_25_Bridge", "P_Modul_25_HingeFrame"}},
    {"P_Modul_37", {"P_Modul_37_Bridge", "P_Modul_37_HingeFrame"}},
    {"P_Modul_41", {"P_Modul_41", "P_Modul_41_HingeFrame"}},
};

yyjson_mut_val* make_vec3(yyjson_mut_doc* doc, btk::core::Vec3d v) {
    yyjson_mut_val* a = yyjson_mut_arr(doc);
    yyjson_mut_arr_add_real(doc, a, v.x);
    yyjson_mut_arr_add_real(doc, a, v.y);
    yyjson_mut_arr_add_real(doc, a, v.z);
    return a;
}

} // namespace

std::string measure_motions_json(
    const std::filesystem::path& game,
    const btk::core::Nmo& nmo,
    bool pretty) {
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_int(doc.get(), root, "schema_version", 1);
    yyjson_mut_val* recipes = yyjson_mut_obj(doc.get());

    for (const auto& kind : kOrder) {
        const std::string rel = "3D Entities/PH/" + kind + ".nmo";
        const auto ph_path = game / rel;
        if (!std::filesystem::is_regular_file(ph_path)) continue;

        auto scene = load_scene(ph_path, nmo, true);
        std::map<std::string, btk::core::Mat4d> matrices;
        for (const auto& eo : export_objects_with_fields(nmo, ph_path, "CK3dEntity")) {
            if (auto it = eo.fields.find("world_matrix"); it != eo.fields.end() && it->second) {
                if (yyjson_val* v = yyjson_obj_get(it->second, "value"); v && yyjson_is_str(v)) {
                    matrices[eo.name] = parse_matrix_text({yyjson_get_str(v), yyjson_get_len(v)});
                }
            }
        }

        yyjson_mut_val* rec = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_strcpy(doc.get(), rec, "template", rel.c_str());
        const std::string sha = btk::core::sha256_file(ph_path);
        yyjson_mut_obj_add_strcpy(doc.get(), rec, "sha256", sha.c_str());

        yyjson_mut_val* bodies = yyjson_mut_obj(doc.get());
        for (const auto& obj : scene) {
            if (obj.packed.empty()) continue;
            yyjson_mut_val* bo = yyjson_mut_obj(doc.get());
            yyjson_mut_val* mb = yyjson_mut_arr(doc.get());
            yyjson_mut_arr_add_real(doc.get(), mb, obj.packed.bbox_min.x);
            yyjson_mut_arr_add_real(doc.get(), mb, obj.packed.bbox_max.x);
            yyjson_mut_arr_add_real(doc.get(), mb, obj.packed.bbox_min.y);
            yyjson_mut_arr_add_real(doc.get(), mb, obj.packed.bbox_max.y);
            yyjson_mut_arr_add_real(doc.get(), mb, obj.packed.bbox_min.z);
            yyjson_mut_arr_add_real(doc.get(), mb, obj.packed.bbox_max.z);
            yyjson_mut_obj_add_val(doc.get(), bo, "mesh_box", mb);
            yyjson_mut_obj_add(bodies, yyjson_mut_strcpy(doc.get(), obj.name.c_str()), bo);
        }
        yyjson_mut_obj_add_val(doc.get(), rec, "bodies", bodies);

        if (auto hit = kHinges.find(kind); hit != kHinges.end()) {
            yyjson_mut_obj_add_str(doc.get(), rec, "type", "hinge");
            yyjson_mut_obj_add_strcpy(doc.get(), rec, "body", hit->second.first.c_str());
            auto mit = matrices.find(hit->second.second);
            if (mit != matrices.end()) {
                const auto& m = mit->second;
                btk::core::Vec3d pivot{m[12], m[13], m[14]};
                btk::core::Vec3d axis = btk::core::obj_unit({m[8], m[9], m[10]});
                yyjson_mut_obj_add_val(doc.get(), rec, "pivot", make_vec3(doc.get(), pivot));
                yyjson_mut_obj_add_val(doc.get(), rec, "axis", make_vec3(doc.get(), axis));
            }
            yyjson_mut_val* ang = yyjson_mut_arr(doc.get());
            yyjson_mut_arr_add_real(doc.get(), ang, -180.0);
            yyjson_mut_arr_add_real(doc.get(), ang, 180.0);
            yyjson_mut_obj_add_val(doc.get(), rec, "angles", ang);
        } else if (kind == "P_Modul_26") {
            yyjson_mut_obj_add_str(doc.get(), rec, "type", "ball_joint");
            auto t_it = matrices.find("P_Modul_26_Balljoint_oben");
            auto b_it = matrices.find("P_Modul_26_Balljoint_unten");
            if (t_it != matrices.end() && b_it != matrices.end()) {
                btk::core::Vec3d top{t_it->second[12], t_it->second[13], t_it->second[14]};
                btk::core::Vec3d bot{b_it->second[12], b_it->second[13], b_it->second[14]};
                double max_sack = 0.0;
                for (const auto& obj : scene) {
                    if (obj.name == "P_Modul_26_Sack" && !obj.packed.empty()) {
                        max_sack = std::max(btk::core::v_dist(obj.packed.bbox_min, bot),
                                            btk::core::v_dist(obj.packed.bbox_max, bot));
                    }
                }
                yyjson_mut_obj_add_val(doc.get(), rec, "pivot", make_vec3(doc.get(), top));
                yyjson_mut_obj_add_real(doc.get(), rec, "radius", btk::core::v_dist(top, bot) + max_sack);
            }
        } else if (kind == "P_Modul_18") {
            yyjson_mut_obj_add_str(doc.get(), rec, "type", "fan");
            yyjson_mut_obj_add_str(doc.get(), rec, "body", "P_Modul_18_Rotor");
            yyjson_mut_obj_add_val(doc.get(), rec, "pivot", make_vec3(doc.get(), {0.0, -0.55, 0.0}));
            yyjson_mut_obj_add_val(doc.get(), rec, "axis", make_vec3(doc.get(), {0.0, 1.0, 0.0}));
            yyjson_mut_obj_add_str(doc.get(), rec, "effect_body", "P_Modul_18_Kollisionsquader");
        } else {
            yyjson_mut_obj_add_str(doc.get(), rec, "type", "assembly");
            yyjson_mut_obj_add_real(doc.get(), rec, "solver_tolerance", 0.5);
        }

        yyjson_mut_obj_add(recipes, yyjson_mut_strcpy(doc.get(), kind.c_str()), rec);
    }

    yyjson_mut_obj_add_val(doc.get(), root, "recipes", recipes);
    return doc.dump(pretty);
}

} // namespace btk::extract
