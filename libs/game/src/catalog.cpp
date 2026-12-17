#include "btk/game/catalog.hpp"
#include "btk/core/registry.hpp"

#include <algorithm>
#include <cctype>
#include <stdexcept>

namespace btk::game {
namespace {

std::string to_lower(std::string_view s) {
    std::string out(s);
    std::transform(out.begin(), out.end(), out.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    return out;
}

void read_penalty_table(
    yyjson_val* root,
    const char* key,
    std::map<std::string, std::map<std::string, double>>& out) {
    yyjson_val* tbl = yyjson_obj_get(root, key);
    if (!tbl || !yyjson_is_obj(tbl)) return;
    std::size_t idx, max;
    yyjson_val *part_k, *part_v;
    yyjson_obj_foreach(tbl, idx, max, part_k, part_v) {
        if (!yyjson_is_obj(part_v)) continue;
        std::string pname(yyjson_get_str(part_k), yyjson_get_len(part_k));
        auto& per_ball = out[pname];
        std::size_t bi, bmax;
        yyjson_val *bk, *bv;
        yyjson_obj_foreach(part_v, bi, bmax, bk, bv) {
            if (auto cost = btk::core::json_num(bv, "cost")) {
                per_ball[std::string(yyjson_get_str(bk), yyjson_get_len(bk))] = *cost;
            }
        }
    }
}

void read_str_array(yyjson_val* arr, std::vector<std::string>& out) {
    if (!arr || !yyjson_is_arr(arr)) return;
    std::size_t idx, max;
    yyjson_val* item;
    yyjson_arr_foreach(arr, idx, max, item) {
        if (yyjson_is_str(item)) {
            out.emplace_back(yyjson_get_str(item), yyjson_get_len(item));
        }
    }
}

GameCatalog build_catalog() {
    GameCatalog cat;
    auto rules_doc = btk::core::load_spec("game_rules");
    auto mech_doc = btk::core::load_spec("mechanism_rules");
    yyjson_val* r = rules_doc.root();
    yyjson_val* m = mech_doc.root();

    read_penalty_table(m, "ride_penalties", cat.ride_penalties);
    read_penalty_table(m, "push_penalties", cat.push_penalties);
    read_str_array(yyjson_obj_get(m, "fan_blocker_prefixes"), cat.fan_blocker_prefixes);

    std::vector<std::string> tmp;
    read_str_array(yyjson_obj_get(r, "level_classes"), tmp);
    cat.level_classes.insert(tmp.begin(), tmp.end());
    read_str_array(yyjson_obj_get(r, "markers"), cat.markers);
    read_str_array(yyjson_obj_get(r, "element_kinds"), cat.element_kinds);

    if (yyjson_val* presets = yyjson_obj_get(r, "group_presets"); presets && yyjson_is_obj(presets)) {
        std::size_t i, mx;
        yyjson_val *k, *v;
        yyjson_obj_foreach(presets, i, mx, k, v) {
            std::vector<std::string> gs;
            read_str_array(v, gs);
            cat.group_presets[std::string(yyjson_get_str(k), yyjson_get_len(k))] = std::move(gs);
        }
    }

    if (yyjson_val* mroles = yyjson_obj_get(r, "material_roles"); mroles && yyjson_is_obj(mroles)) {
        tmp.clear();
        read_str_array(yyjson_obj_get(mroles, "floor_materials"), tmp);
        cat.floor_materials.insert(tmp.begin(), tmp.end());
        read_str_array(yyjson_obj_get(mroles, "scenery_materials"), cat.scenery_materials);
    }

    tmp.clear();
    read_str_array(yyjson_obj_get(r, "retail_textures"), tmp);
    for (const auto& t : tmp) {
        cat.retail_textures_lower.insert(to_lower(t));
    }

    if (yyjson_val* fb = yyjson_obj_get(r, "finish_balloon"); fb && yyjson_is_obj(fb)) {
        read_str_array(yyjson_obj_get(fb, "preferred_balls"), cat.finish_preferred_balls);
        read_str_array(yyjson_obj_get(fb, "allowed_balls"), cat.finish_allowed_balls);
        read_str_array(yyjson_obj_get(fb, "forbidden_balls"), cat.finish_forbidden_balls);
        if (auto reason = btk::core::json_str(fb, "reason")) {
            cat.finish_overweight_reason = std::string(*reason);
        }
    }

    if (yyjson_val* sh = yyjson_obj_get(r, "shadow"); sh && yyjson_is_obj(sh)) {
        std::size_t i, mx;
        yyjson_val *k, *v;
        yyjson_obj_foreach(sh, i, mx, k, v) {
            if (yyjson_is_num(v)) {
                cat.shadow_rules[std::string(yyjson_get_str(k), yyjson_get_len(k))] = yyjson_get_num(v);
            }
        }
    }

    if (yyjson_val* cam = yyjson_obj_get(r, "camera"); cam && yyjson_is_obj(cam)) {
        if (yyjson_val* dirs = yyjson_obj_get(cam, "directions"); dirs && yyjson_is_obj(dirs)) {
            std::size_t i, mx;
            yyjson_val *k, *v;
            yyjson_obj_foreach(dirs, i, mx, k, v) {
                if (yyjson_is_arr(v) && yyjson_arr_size(v) == 3) {
                    cat.camera_directions[std::string(yyjson_get_str(k), yyjson_get_len(k))] = {
                        yyjson_get_num(yyjson_arr_get(v, 0)),
                        yyjson_get_num(yyjson_arr_get(v, 1)),
                        yyjson_get_num(yyjson_arr_get(v, 2)),
                    };
                }
            }
        }
    }
    return cat;
}

} // namespace

const GameCatalog& catalog() {
    static const GameCatalog instance = build_catalog();
    return instance;
}

double mechanism_step_penalty(
    std::string_view action, std::string_view part, std::string_view ball) noexcept {
    const auto& cat = catalog();
    const auto* table = (action == "ride")
        ? &cat.ride_penalties
        : (action == "push" ? &cat.push_penalties : nullptr);
    if (!table) return 0.0;

    std::string part_s(part);
    std::string ball_s(ball);
    if (auto it = table->find(part_s); it != table->end()) {
        auto bit = it->second.find(ball_s);
        return bit != it->second.end() ? bit->second : 0.0;
    }
    for (const auto& [prefix, per_ball] : *table) {
        if (part.starts_with(prefix)) {
            auto bit = per_ball.find(ball_s);
            return bit != per_ball.end() ? bit->second : 0.0;
        }
    }
    return 0.0;
}

bool is_fan_blocker_kind(std::string_view part_kind) noexcept {
    for (const auto& pref : catalog().fan_blocker_prefixes) {
        if (part_kind.starts_with(pref)) return true;
    }
    return false;
}

std::vector<std::string> resolve_collision_groups(
    std::string_view collision,
    std::string_view sound,
    std::optional<bool> shadow_override) {
    std::string phys;
    std::string auto_sound;
    if (collision == "none") {
        auto_sound = "none";
    } else if (collision == "floor") {
        phys = "Phys_Floors";
        auto_sound = "stone";
    } else if (collision == "wood") {
        phys = "Phys_Floors";
        auto_sound = "wood";
    } else if (collision == "rail") {
        phys = "Phys_FloorRails";
        auto_sound = "metal";
    } else if (collision == "railing") {
        phys = "Phys_FloorRails";
        auto_sound = "metal";
    } else if (collision == "stopper") {
        phys = "Phys_FloorStopper";
        auto_sound = "none";
    } else {
        throw std::invalid_argument("unknown prop collision mode: " + std::string(collision));
    }

    if (sound != "auto" && sound != "stone" && sound != "wood" && sound != "metal" && sound != "none") {
        throw std::invalid_argument("unknown prop sound mode: " + std::string(sound));
    }

    std::vector<std::string> groups;
    if (!phys.empty()) groups.push_back(phys);

    const std::string resolved_sound = (sound == "auto") ? auto_sound : std::string(sound);
    std::string sid;
    if (resolved_sound == "stone") sid = "01";
    else if (resolved_sound == "wood") sid = "02";
    else if (resolved_sound == "metal") sid = "03";
    if (!sid.empty()) {
        if (collision == "railing") {
            groups.push_back("Sound_HitID_" + sid);
        } else {
            groups.push_back("Sound_RollID_" + sid);
            groups.push_back("Sound_HitID_" + sid);
        }
    }

    const bool want_shadow = shadow_override.has_value()
        ? *shadow_override
        : (collision == "floor" || collision == "wood");
    if (want_shadow) groups.push_back("Shadow");
    return groups;
}

std::optional<std::string> finish_balloon_ball_error(std::string_view ball) {
    if (ball.empty()) return std::nullopt;
    auto kind = btk::core::normalize_ball_kind(ball);
    if (!kind.has_value()) return std::nullopt;
    const std::string kname(btk::core::ball_kind_name(*kind));
    const auto& cat = catalog();
    if (std::find(cat.finish_forbidden_balls.begin(), cat.finish_forbidden_balls.end(), kname) !=
        cat.finish_forbidden_balls.end()) {
        std::string allowed;
        for (std::size_t i = 0; i < cat.finish_allowed_balls.size(); ++i) {
            if (i > 0) allowed += " or ";
            allowed += to_lower(cat.finish_allowed_balls[i]);
        }
        return "the ball reaches PE_Balloon as " + to_lower(kname) + ": " +
            cat.finish_overweight_reason + " Transform back to " + allowed +
            " before the finish balloon.";
    }
    return std::nullopt;
}

std::optional<std::string> element_kind(std::string_view name) {
    for (const auto& kind : catalog().element_kinds) {
        if (name.size() > kind.size() + 1 &&
            name.starts_with(kind) &&
            name[kind.size()] == '_' &&
            std::isdigit(static_cast<unsigned char>(name[kind.size() + 1]))) {
            bool rest_ok = true;
            for (std::size_t i = kind.size() + 1; i < name.size(); ++i) {
                unsigned char c = static_cast<unsigned char>(name[i]);
                if (!std::isalnum(c) && c != '_') {
                    rest_ok = false;
                    break;
                }
            }
            if (rest_ok) return kind;
        }
    }
    return std::nullopt;
}

const std::vector<MechanismSpec>& mechanisms() {
    static const std::vector<MechanismSpec> table = {
        {
            "P_Modul_01",
            "pusher",
            {255, 120, 60},
            "stone key in a groove under the road and a frame with a target; woken near the ball",
        },
        {"P_Modul_03", "gate", {190, 140, 255}, "walls and a gate on a floor of its own"},
        {"P_Modul_08", "swing", {120, 220, 120}, "a swing hung from a fixed frame"},
        {"P_Modul_17", "rotating arms", {255, 90, 160}, "arms turning over the track"},
        {"P_Modul_18", "fan", {80, 200, 255}, "lifts a paper ball 21 up"},
        {"P_Modul_19", "flaps", {230, 200, 90}, "flaps on an axle"},
        {"P_Modul_25", "drawbridge", {255, 170, 60}, "plank the ball pushes over a gap 10 long"},
        {"P_Modul_26", "sack", {200, 120, 70}, "swings across the track"},
        {"P_Modul_29", "plates", {140, 200, 200}, "nine plates"},
        {"P_Modul_30", "seesaw", {170, 230, 70}, "a seesaw"},
        {
            "P_Modul_34",
            "stone on box",
            {180, 180, 220},
            "stands on a box in a lower channel; drops flush when the box is pushed out",
        },
        {
            "P_Modul_37",
            "switch",
            {255, 60, 60},
            "a stone ball on the target tips the plank across the cross track's gap",
        },
        {
            "P_Modul_41",
            "slabs",
            {60, 220, 200},
            "tip under a wood or stone ball; paper crosses",
        },
        {"P_Trafo_Paper", "to paper", {245, 245, 245}, "ball changer"},
        {"P_Trafo_Stone", "to stone", {150, 150, 160}, "ball changer"},
        {"P_Trafo_Wood", "to wood", {190, 130, 70}, "ball changer"},
        {"P_Ball_Paper", "paper ball", {235, 235, 210}, "loose ball to push"},
        {"P_Ball_Stone", "stone ball", {120, 120, 130}, "loose ball to push"},
        {"P_Ball_Wood", "wood ball", {170, 110, 50}, "loose ball to push"},
        {"P_Box", "box", {150, 95, 50}, "box to push"},
        {"P_Dome", "dome", {90, 170, 90}, "dome"},
        {"P_Extra_Point", "extra point", {250, 220, 40}, "points"},
        {"P_Extra_Life", "extra life", {250, 120, 200}, "a life"},
        {"PS_", "start", {230, 40, 40}, "the level starts here"},
        {"PC_", "checkpoint", {230, 40, 40}, "ends a sector"},
        {"PR_", "reset point", {240, 110, 110}, "the ball comes back here"},
        {"PE_", "balloon", {230, 40, 40}, "the level ends here"},
    };
    return table;
}

std::optional<MechanismSpec> mechanism_of(
    std::string_view name,
    const std::vector<std::string>& groups) {
    for (const auto& mech : mechanisms()) {
        if ((!mech.key.empty() && mech.key.back() == '_' && name.starts_with(mech.key)) ||
            std::find(groups.begin(), groups.end(), mech.key) != groups.end()) {
            return mech;
        }
    }
    return std::nullopt;
}

std::optional<MechanismSpec> mechanism_of(std::string_view name) {
    static const std::vector<std::string> empty;
    return mechanism_of(name, empty);
}

} // namespace btk::game
