#include "btk/plan/compiler.hpp"

#include "btk/core/geometry.hpp"
#include "btk/core/project.hpp"
#include "btk/core/shadow.hpp"
#include "btk/game/catalog.hpp"
#include "btk/kit/floors.hpp"
#include "btk/route/analysis.hpp"
#include "btk/route/layout.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

namespace btk::plan {

namespace {

struct DeckDef {
    int id = 0;
    double y = 0.0;
};

struct ObstacleDef {
    std::string id;
    btk::route::Box6 box{};
};

struct NodeDef {
    std::string id;
    int sector = 1;
    int deck = 0;
    std::string kind = "hub";
    int order = 0;
    std::array<double, 2> area{20.0, 20.0};
    std::string exit_side = "straight";
    std::optional<std::string> trafo;
    std::vector<std::array<double, 3>> blocks;
    std::optional<btk::core::Vec3d> position;
    std::optional<btk::core::Heading2> heading;
    double slope = 0.0;
};

struct EdgeDef {
    std::string id;
    std::string from;
    std::optional<std::string> to;
    int sector = 1;
    std::string role = "main";
    std::string kind = "road";
    int priority = 1;
    std::string ball = "Wood";
    std::string surface = "narrow_v_road";
    std::optional<std::string> side;
    std::string params_json = "{}";
};

btk::core::Heading2 parse_heading_val(yyjson_val* v, btk::core::Heading2 fallback) {
    if (!v || yyjson_is_null(v)) return fallback;
    if (yyjson_is_str(v)) {
        std::string_view s(yyjson_get_str(v), yyjson_get_len(v));
        if (s == "+x") return {1.0, 0.0};
        if (s == "-x") return {-1.0, 0.0};
        if (s == "+z") return {0.0, 1.0};
        if (s == "-z") return {0.0, -1.0};
        throw PlanFailure("invalid_constraint", "unknown heading string: " + std::string(s));
    }
    if (yyjson_is_arr(v) && yyjson_arr_size(v) >= 2) {
        const double dx = yyjson_get_num(yyjson_arr_get(v, 0));
        const double dz = yyjson_get_num(yyjson_arr_get(v, 1));
        if (std::abs(std::hypot(dx, dz) - 1.0) > 1e-4) {
            throw PlanFailure("invalid_constraint", "heading vector must have unit length");
        }
        return {dx, dz};
    }
    throw PlanFailure("invalid_constraint", "invalid heading value");
}

int heading_to_idx(btk::core::Heading2 d) noexcept {
    if (std::abs(d.x) >= std::abs(d.y)) return d.x >= 0.0 ? 0 : 2;
    return d.y >= 0.0 ? 3 : 1;
}

std::string normalize_ball(std::string_view raw) {
    if (raw == "wood" || raw == "Wood") return "Wood";
    if (raw == "stone" || raw == "Stone") return "Stone";
    if (raw == "paper" || raw == "Paper") return "Paper";
    throw PlanFailure("invalid_constraint", "unknown ball kind: " + std::string(raw));
}

void validate_grade(std::string_view ball, std::string_view surface, double grade, const std::string& eid) {
    const bool stone = (ball == "Stone");
    double max_c = 0.35, max_d = 0.45;
    if (surface == "rail" || surface == "rail_path") { max_c = stone ? 0.22 : 0.25; max_d = stone ? 0.30 : 0.35; }
    else if (surface == "floor_path") { max_c = stone ? 0.28 : 0.32; max_d = stone ? 0.35 : 0.40; }
    else if (stone) { max_c = 0.30; max_d = 0.40; }
    if (grade > max_c + 1e-9 || grade < -max_d - 1e-9) {
        throw PlanFailure("invalid_constraint",
                          "edge '" + eid + "' grade " + std::to_string(grade) +
                              " exceeds surface limits [-" + std::to_string(max_d) + ", " + std::to_string(max_c) + "]");
    }
}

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

yyjson_mut_val* make_road(yyjson_mut_doc* d, const std::string& id, int deck, double len) {
    yyjson_mut_val* o = yyjson_mut_obj(d);
    yyjson_mut_obj_add_strcpy(d, o, "id", id.c_str());
    yyjson_mut_obj_add_int(d, o, "deck", deck);
    yyjson_mut_obj_add_real(d, o, "road", len);
    return o;
}

yyjson_mut_val* make_turn(yyjson_mut_doc* d, const std::string& id, int deck, std::string_view dir) {
    yyjson_mut_val* o = yyjson_mut_obj(d);
    yyjson_mut_obj_add_strcpy(d, o, "id", id.c_str());
    yyjson_mut_obj_add_int(d, o, "deck", deck);
    yyjson_mut_obj_add_strncpy(d, o, "turn", dir.data(), dir.size());
    return o;
}

struct PendingLoopback {
    yyjson_mut_val* branch_obj = nullptr;
    std::string dst_name;
    bool drop_onto_target = false;
    double land_along = 15.0;
};

double round4(double v) noexcept {
    return std::round(v * 10000.0) / 10000.0;
}

std::array<double, 2> read_pair_or(
    yyjson_val* obj,
    const char* key,
    std::array<double, 2> fallback) {
    if (!obj || !yyjson_is_obj(obj)) return fallback;
    yyjson_val* arr = yyjson_obj_get(obj, key);
    if (arr && yyjson_is_arr(arr) && yyjson_arr_size(arr) >= 2) {
        return {
            yyjson_get_num(yyjson_arr_get(arr, 0)),
            yyjson_get_num(yyjson_arr_get(arr, 1)),
        };
    }
    return fallback;
}

yyjson_mut_val* build_branch_object(
    yyjson_mut_doc* d,
    const EdgeDef& edge,
    const std::string& side,
    const NodeDef& src,
    const std::map<std::string, NodeDef>& nodes_by_id,
    const std::map<int, double>& deck_ys,
    yyjson_mut_val* source_map,
    std::vector<PendingLoopback>& pending_loopbacks) {
    auto pdoc = btk::core::JsonDoc::parse(edge.params_json);
    yyjson_val* params = pdoc.root();

    yyjson_mut_val* br = yyjson_mut_obj(d);
    yyjson_mut_obj_add_strcpy(d, br, "id", edge.id.c_str());
    yyjson_mut_obj_add_strcpy(d, br, "side", side.c_str());
    yyjson_mut_obj_add_strcpy(d, br, "role", edge.role.c_str());
    yyjson_mut_obj_add_int(d, br, "deck", src.deck);
    if (auto em = btk::core::json_str(params, "end_mode")) {
        yyjson_mut_obj_add_strncpy(d, br, "end_mode", em->data(), em->size());
    }
    if (auto rv = btk::core::json_num(params, "rise")) {
        yyjson_mut_obj_add_real(d, br, "rise", *rv);
    }

    yyjson_mut_val* route = yyjson_mut_arr(d);

    auto tag_src = [&](const std::string& pid) {
        yyjson_mut_val* sm = yyjson_mut_obj(d);
        yyjson_mut_obj_add_str(d, sm, "graph_kind", "edge");
        yyjson_mut_obj_add_strcpy(d, sm, "graph_id", edge.id.c_str());
        yyjson_mut_obj_add_strcpy(d, sm, "role", edge.role.c_str());
        yyjson_mut_obj_add(source_map, yyjson_mut_strcpy(d, pid.c_str()), sm);
    };

    const std::string arch = (edge.kind == "trafo_alcove") ? "trafo_alcove" : edge.role;
    const auto def_doc = btk::core::JsonDoc::parse(PlanCatalog::instance().branch_defaults_json(arch));
    yyjson_val* defs = def_doc.root();

    auto num_param = [&](const char* key, double fallback) -> double {
        if (auto v = btk::core::json_num(params, key)) return *v;
        if (auto v = btk::core::json_num(defs, key)) return *v;
        return fallback;
    };
    auto str_param = [&](const char* key, const char* fallback) -> std::string {
        if (auto v = btk::core::json_str(params, key)) return std::string(*v);
        if (auto v = btk::core::json_str(defs, key)) return std::string(*v);
        return std::string(fallback);
    };

    if (arch == "alt_main") {
        if (edge.to.has_value()) yyjson_mut_obj_add_strcpy(d, br, "to", edge.to->c_str());
        const std::string turn_back = (side == "right") ? "left" : "right";
        const double out_len = num_param("out_length", 15.0);
        const double mid_len = num_param("mid_length", 40.0);
        const double in_len = btk::core::json_num(params, "in_length").value_or(out_len);
        yyjson_mut_arr_append(route, make_road(d, edge.id + "__out", src.deck, out_len));
        yyjson_mut_arr_append(route, make_turn(d, edge.id + "__t1", src.deck, turn_back));
        yyjson_mut_arr_append(route, make_road(d, edge.id + "__mid", src.deck, mid_len));
        yyjson_mut_arr_append(route, make_turn(d, edge.id + "__t2", src.deck, turn_back));
        yyjson_mut_arr_append(route, make_road(d, edge.id + "__in", src.deck, in_len));
        for (const char* sfx : {"__out", "__t1", "__mid", "__t2", "__in"}) tag_src(edge.id + sfx);
    } else if (arch == "trafo_alcove") {
        yyjson_mut_obj_add_str(d, br, "end_mode", "deadend");
        const double r1 = btk::core::json_num(params, "approach")
            .value_or(btk::core::json_num(params, "approach_length")
                .value_or(btk::core::json_num(defs, "approach").value_or(5.0)));
        const std::string trk = normalize_ball(str_param("trafo", "Stone"));
        const auto turnaround = read_pair_or(params, "turnaround", read_pair_or(defs, "turnaround", {15.0, 15.0}));
        yyjson_mut_arr_append(route, make_road(d, edge.id + "__r1", src.deck, r1));
        yyjson_mut_val* tr = yyjson_mut_obj(d);
        yyjson_mut_obj_add_strcpy(d, tr, "id", (edge.id + "__trafo").c_str());
        yyjson_mut_obj_add_int(d, tr, "deck", src.deck);
        yyjson_mut_obj_add_strcpy(d, tr, "trafo", trk.c_str());
        yyjson_mut_arr_append(route, tr);
        yyjson_mut_val* pad = yyjson_mut_obj(d);
        yyjson_mut_obj_add_strcpy(d, pad, "id", (edge.id + "__pad").c_str());
        yyjson_mut_obj_add_int(d, pad, "deck", src.deck);
        yyjson_mut_val* a = yyjson_mut_arr(d);
        yyjson_mut_arr_add_real(d, a, turnaround[0]);
        yyjson_mut_arr_add_real(d, a, turnaround[1]);
        yyjson_mut_obj_add_val(d, pad, "area", a);
        yyjson_mut_arr_append(route, pad);
        for (const char* sfx : {"__r1", "__trafo", "__pad"}) tag_src(edge.id + sfx);
    } else if (arch == "decoy_deadend" || arch == "optional") {
        yyjson_mut_obj_add_str(d, br, "end_mode", "deadend");
        yyjson_mut_obj_add_real(d, br, "end_wall_offset", num_param("end_wall_offset", -3.0));
        const double approach_len = btk::core::json_num(params, "approach")
            .value_or(btk::core::json_num(params, "road_length")
                .value_or(btk::core::json_num(defs, "approach").value_or(10.0)));
        const auto chamber = read_pair_or(params, "chamber", read_pair_or(defs, "chamber", {25.0, 15.0}));
        yyjson_mut_arr_append(route, make_road(d, edge.id + "__road", src.deck, approach_len));
        yyjson_mut_val* ch = yyjson_mut_obj(d);
        yyjson_mut_obj_add_strcpy(d, ch, "id", (edge.id + "__chamber").c_str());
        yyjson_mut_obj_add_int(d, ch, "deck", src.deck);
        yyjson_mut_val* a = yyjson_mut_arr(d);
        yyjson_mut_arr_add_real(d, a, chamber[0]);
        yyjson_mut_arr_add_real(d, a, chamber[1]);
        yyjson_mut_obj_add_val(d, ch, "area", a);
        yyjson_val* p_blocks = yyjson_obj_get(params, "blocks");
        yyjson_mut_val* blks = nullptr;
        if (p_blocks && yyjson_is_arr(p_blocks)) {
            blks = deep_copy_json(d, p_blocks);
        } else if (yyjson_val* d_blocks = yyjson_obj_get(defs, "blocks"); d_blocks && yyjson_is_arr(d_blocks)) {
            blks = deep_copy_json(d, d_blocks);
        } else {
            blks = yyjson_mut_arr(d);
            for (double c : {-2.5, 2.5}) {
                yyjson_mut_val* b = yyjson_mut_arr(d);
                yyjson_mut_arr_add_real(d, b, 17.5);
                yyjson_mut_arr_add_real(d, b, c);
                yyjson_mut_arr_add_real(d, b, 5.0);
                yyjson_mut_arr_append(blks, b);
            }
        }
        yyjson_mut_obj_add_val(d, ch, "blocks", blks);
        yyjson_mut_arr_append(route, ch);
        tag_src(edge.id + "__road");
        tag_src(edge.id + "__chamber");
    } else if (arch == "decoy_trap") {
        yyjson_mut_obj_add_str(d, br, "end_mode", "trap");
        yyjson_mut_obj_add_strcpy(d, br, "trap_mode", str_param("trap_mode", "death").c_str());
        if (auto rs = btk::core::json_str(params, "recovery_strategy")) {
            yyjson_mut_obj_add_strncpy(d, br, "recovery_strategy", rs->data(), rs->size());
        }
        const double approach_len = btk::core::json_num(params, "approach")
            .value_or(btk::core::json_num(params, "road_length")
                .value_or(btk::core::json_num(defs, "approach").value_or(5.0)));
        yyjson_mut_arr_append(route, make_road(d, edge.id + "__road", src.deck, approach_len));
        yyjson_mut_val* rl = yyjson_mut_obj(d);
        yyjson_mut_obj_add_strcpy(d, rl, "id", (edge.id + "__rail").c_str());
        yyjson_mut_obj_add_int(d, rl, "deck", src.deck);
        yyjson_mut_obj_add_real(d, rl, "rail", num_param("rail_length", 15.0));
        yyjson_mut_arr_append(route, rl);
        tag_src(edge.id + "__road");
        tag_src(edge.id + "__rail");
    } else if (arch == "decoy_gate") {
        yyjson_mut_obj_add_str(d, br, "end_mode", "gate");
        yyjson_mut_val* gate = yyjson_mut_obj(d);
        yyjson_mut_obj_add_strcpy(d, gate, "kind", str_param("gate_kind", "ball_kind").c_str());
        yyjson_mut_obj_add_strcpy(d, gate, "blocked_ball", normalize_ball(str_param("blocked_ball", "Stone")).c_str());
        yyjson_mut_obj_add_strcpy(d, gate, "allowed_ball", normalize_ball(str_param("allowed_ball", "Wood")).c_str());
        yyjson_mut_obj_add_strcpy(d, gate, "gate_piece", (edge.id + "__gate").c_str());
        yyjson_mut_obj_add_val(d, br, "gate", gate);
        const double near_len = btk::core::json_num(params, "approach")
            .value_or(btk::core::json_num(params, "near_length")
                .value_or(btk::core::json_num(defs, "approach").value_or(10.0)));
        yyjson_mut_arr_append(route, make_road(d, edge.id + "__near", src.deck, near_len));
        yyjson_mut_val* gm = yyjson_mut_obj(d);
        yyjson_mut_obj_add_strcpy(d, gm, "id", (edge.id + "__gate").c_str());
        yyjson_mut_obj_add_int(d, gm, "deck", src.deck);
        yyjson_mut_obj_add_strcpy(d, gm, "module", str_param("module", "P_Modul_29").c_str());
        yyjson_mut_arr_append(route, gm);
        yyjson_mut_arr_append(route, make_road(d, edge.id + "__far", src.deck, num_param("far_length", 15.0)));
        for (const char* sfx : {"__near", "__gate", "__far"}) tag_src(edge.id + sfx);
    } else if (arch == "decoy_loopback") {
        yyjson_mut_obj_add_str(d, br, "end_mode", "loopback");
        const bool drop_onto_target = btk::core::json_bool(params, "drop_onto_target").value_or(false);
        const double lip_len = btk::core::json_num(params, "lip")
            .value_or(btk::core::json_num(params, "lip_length")
                .value_or(btk::core::json_num(defs, "lip").value_or(5.0)));
        double land_along = 15.0;
        if (drop_onto_target) {
            yyjson_val* pland = yyjson_obj_get(params, "landing");
            if (pland && yyjson_is_obj(pland)) {
                yyjson_mut_val* lcopy = deep_copy_json(d, pland);
                if (!yyjson_mut_obj_get(lcopy, "sector")) {
                    yyjson_mut_obj_add_int(d, lcopy, "sector", src.sector);
                }
                yyjson_mut_obj_add_val(d, br, "landing", lcopy);
            } else {
                yyjson_mut_val* lobj = yyjson_mut_obj(d);
                yyjson_mut_obj_add_int(d, lobj, "sector", src.sector);
                yyjson_mut_obj_add_real(d, lobj, "radius", btk::core::json_num(params, "landing_radius").value_or(5.0));
                yyjson_mut_obj_add_val(d, br, "landing", lobj);
            }
            yyjson_mut_arr_append(route, make_road(d, edge.id + "__lip", src.deck, lip_len));
            tag_src(edge.id + "__lip");
        } else {
            int land_deck = src.deck - 1;
            double drop_h = num_param("drop", 15.0);
            if (edge.to.has_value() && nodes_by_id.contains(*edge.to)) {
                land_deck = nodes_by_id.at(*edge.to).deck;
                if (deck_ys.contains(src.deck) && deck_ys.contains(land_deck)) {
                    drop_h = deck_ys.at(src.deck) - deck_ys.at(land_deck);
                }
            }
            yyjson_val* pland = yyjson_obj_get(params, "landing");
            if (pland && yyjson_is_obj(pland)) {
                yyjson_mut_val* lcopy = deep_copy_json(d, pland);
                if (!yyjson_mut_obj_get(lcopy, "sector")) {
                    yyjson_mut_obj_add_int(d, lcopy, "sector", src.sector);
                }
                if (!yyjson_mut_obj_get(lcopy, "radius")) {
                    yyjson_mut_obj_add_real(d, lcopy, "radius", num_param("landing_radius", 5.5));
                }
                if (!yyjson_mut_obj_get(lcopy, "min_stable_frames")) {
                    yyjson_mut_obj_add_int(d, lcopy, "min_stable_frames",
                                           static_cast<int>(btk::core::json_int(params, "min_stable_frames").value_or(
                                               btk::core::json_int(defs, "min_stable_frames").value_or(15))));
                }
                yyjson_mut_obj_add_val(d, br, "landing", lcopy);
            } else {
                yyjson_mut_val* lobj = yyjson_mut_obj(d);
                yyjson_mut_obj_add_int(d, lobj, "sector", src.sector);
                yyjson_mut_obj_add_real(d, lobj, "radius", num_param("landing_radius", 5.5));
                yyjson_mut_obj_add_int(d, lobj, "min_stable_frames",
                                       static_cast<int>(btk::core::json_int(params, "min_stable_frames").value_or(
                                           btk::core::json_int(defs, "min_stable_frames").value_or(15))));
                yyjson_mut_obj_add_val(d, br, "landing", lobj);
            }
            const double approach_len = num_param("approach", 10.0);
            const auto land_area = read_pair_or(
                params, "landing_area",
                read_pair_or(params, "landing_size",
                    read_pair_or(params, "landing",
                        read_pair_or(defs, "landing_area", {15.0, 15.0}))));
            land_along = land_area[0];
            const double drop_land_rad = btk::core::json_num(params, "landing_radius")
                .value_or(btk::core::json_num(defs, "drop_landing_radius").value_or(4.5));
            const double post_len = num_param("post_length", 15.0);

            yyjson_mut_arr_append(route, make_road(d, edge.id + "__entry", src.deck, approach_len));
            yyjson_mut_val* ds = yyjson_mut_obj(d);
            yyjson_mut_obj_add_strcpy(d, ds, "id", (edge.id + "__drop").c_str());
            yyjson_mut_obj_add_int(d, ds, "deck", land_deck);
            yyjson_mut_val* dspec = yyjson_mut_obj(d);
            yyjson_mut_obj_add_real(d, dspec, "drop", drop_h);
            yyjson_mut_obj_add_real(d, dspec, "lip", lip_len);
            yyjson_mut_obj_add_real(d, dspec, "gap", 0.0);
            yyjson_mut_val* land = yyjson_mut_arr(d);
            yyjson_mut_arr_add_real(d, land, land_area[0]);
            yyjson_mut_arr_add_real(d, land, land_area[1]);
            yyjson_mut_obj_add_val(d, dspec, "landing", land);
            yyjson_mut_obj_add_real(d, dspec, "landing_radius", drop_land_rad);
            yyjson_mut_obj_add_val(d, ds, "drop_shaft", dspec);
            yyjson_mut_obj_add_str(d, ds, "exit", "straight");
            yyjson_mut_arr_append(route, ds);
            yyjson_mut_arr_append(route, make_road(d, edge.id + "__post", land_deck, post_len));
            for (const char* sfx : {"__entry", "__drop", "__post"}) tag_src(edge.id + sfx);
        }
        pending_loopbacks.push_back({br, edge.to.value_or(""), drop_onto_target, land_along});
    }

    yyjson_mut_obj_add_val(d, br, "route", route);
    return br;
}

} // namespace

PlanResult plan_level_graph_text(
    std::string_view graph_json_text,
    int max_expansions,
    bool verify_exact) {
    auto doc = btk::core::JsonDoc::parse(graph_json_text);
    yyjson_val* root = doc.root();
    if (!root || !yyjson_is_obj(root)) {
        throw PlanFailure("invalid_constraint", "level_graph must be a JSON object");
    }

    if (yyjson_val* sv = yyjson_obj_get(root, "schema_version"); sv && !yyjson_is_null(sv)) {
        if (!yyjson_is_int(sv) || yyjson_get_sint(sv) != 1) {
            throw PlanFailure("invalid_constraint", "unsupported level_graph schema_version (expected 1)");
        }
    }
    const std::string name(btk::core::json_str(root, "name").value_or("Planned_Level"));
    double start_x = 0.0, start_z = 0.0;
    std::string start_heading_s = "+x";
    std::string start_ball = "Wood";
    if (yyjson_val* st = yyjson_obj_get(root, "start"); st && yyjson_is_obj(st)) {
        start_x = btk::core::json_num(st, "x").value_or(0.0);
        start_z = btk::core::json_num(st, "z").value_or(0.0);
        start_heading_s = std::string(btk::core::json_str(st, "heading").value_or("+x"));
        start_ball = normalize_ball(btk::core::json_str(st, "ball").value_or("Wood"));
    } else if (auto hs = btk::core::json_str(root, "heading"); hs.has_value()) {
        start_heading_s = std::string(*hs);
    }
    const auto start_h = parse_heading_val(
        yyjson_obj_get(root, "start") ? yyjson_obj_get(yyjson_obj_get(root, "start"), "heading") : yyjson_obj_get(root, "heading"),
        {1.0, 0.0});

    // Parse decks (default deck 0 at y=0 if omitted for compact graphs)
    std::map<int, double> deck_ys;
    if (yyjson_val* decks = yyjson_obj_get(root, "decks"); decks && yyjson_is_arr(decks)) {
        std::size_t i = 0, m = 0;
        yyjson_val* dv = nullptr;
        yyjson_arr_foreach(decks, i, m, dv) {
            const int id = static_cast<int>(btk::core::json_int(dv, "id").value_or(0));
            const double y = btk::core::json_num(dv, "y").value_or(0.0);
            if (!deck_ys.emplace(id, y).second) {
                throw PlanFailure("invalid_constraint", "duplicate deck id: " + std::to_string(id));
            }
        }
    }
    if (deck_ys.empty()) deck_ys[0] = 0.0;

    // Parse obstacles (sorted by id for canonical hash)
    std::vector<ObstacleDef> obstacles_def;
    std::set<std::string> seen_obs;
    std::vector<SpaceVolume> static_obs;
    std::vector<btk::route::Box6> occupied_boxes;
    if (yyjson_val* obs = yyjson_obj_get(root, "obstacles"); obs && yyjson_is_arr(obs)) {
        std::size_t i = 0, m = 0;
        yyjson_val* ov = nullptr;
        yyjson_arr_foreach(obs, i, m, ov) {
            const std::string oid(btk::core::json_str(ov, "id").value_or("obs_" + std::to_string(i)));
            if (!seen_obs.insert(oid).second) {
                throw PlanFailure("invalid_constraint", "duplicate obstacle id: " + oid);
            }
            yyjson_val* bv = yyjson_obj_get(ov, "box");
            if (!bv || !yyjson_is_arr(bv) || yyjson_arr_size(bv) != 6) {
                throw PlanFailure("invalid_constraint", "obstacle box must have 6 coordinates");
            }
            btk::route::Box6 b{};
            for (int k = 0; k < 6; ++k) b[k] = yyjson_get_num(yyjson_arr_get(bv, k));
            if (b[0] >= b[1] || b[2] >= b[3] || b[4] >= b[5]) {
                throw PlanFailure("invalid_constraint", "obstacle box bounds must be strictly increasing");
            }
            obstacles_def.push_back({oid, b});
        }
    }
    std::sort(obstacles_def.begin(), obstacles_def.end(), [](const ObstacleDef& a, const ObstacleDef& b) {
        return a.id < b.id;
    });
    for (const auto& od : obstacles_def) {
        static_obs.push_back(SpaceVolume{"obstacle:" + od.id, "obstacle", od.box});
        occupied_boxes.push_back(od.box);
    }

    // Parse nodes
    yyjson_val* jnodes = yyjson_obj_get(root, "nodes");
    if (!jnodes || !yyjson_is_arr(jnodes) || yyjson_arr_size(jnodes) == 0) {
        throw PlanFailure("invalid_constraint", "level_graph must contain non-empty 'nodes'");
    }
    std::map<std::string, NodeDef> nodes_by_id;
    std::set<int> sector_nums;
    const auto& catalog = PlanCatalog::instance();
    {
        std::size_t i = 0, m = 0;
        yyjson_val* nv = nullptr;
        yyjson_arr_foreach(jnodes, i, m, nv) {
            NodeDef n;
            n.id = std::string(btk::core::json_str(nv, "id").value_or("n_" + std::to_string(i)));
            n.sector = static_cast<int>(btk::core::json_int(nv, "sector").value_or(1));
            n.deck = static_cast<int>(btk::core::json_int(nv, "deck").value_or(0));
            n.kind = std::string(btk::core::json_str(nv, "kind").value_or("hub"));
            try {
                const auto& nspec = catalog.require_node_kind(n.kind);
                if (nspec.default_area.has_value()) {
                    n.area = {nspec.default_area->first, nspec.default_area->second};
                }
            } catch (const std::invalid_argument& ex) {
                throw PlanFailure("invalid_constraint", ex.what());
            }
            n.order = static_cast<int>(btk::core::json_int(nv, "order").value_or(0));
            if (!deck_ys.contains(n.deck)) deck_ys[n.deck] = 0.0;
            if (yyjson_val* av = yyjson_obj_get(nv, "area"); av && yyjson_is_arr(av) && yyjson_arr_size(av) >= 2) {
                n.area = {yyjson_get_num(yyjson_arr_get(av, 0)), yyjson_get_num(yyjson_arr_get(av, 1))};
            }
            n.exit_side = std::string(btk::core::json_str(nv, "exit").value_or("straight"));
            if (auto tr = btk::core::json_str(nv, "trafo")) n.trafo = normalize_ball(*tr);
            if (yyjson_val* pv = yyjson_obj_get(nv, "position"); pv && yyjson_is_arr(pv) && yyjson_arr_size(pv) >= 3) {
                n.position = btk::core::Vec3d{
                    yyjson_get_num(yyjson_arr_get(pv, 0)),
                    yyjson_get_num(yyjson_arr_get(pv, 1)),
                    yyjson_get_num(yyjson_arr_get(pv, 2))};
            }
            if (yyjson_val* hv = yyjson_obj_get(nv, "heading"); hv && !yyjson_is_null(hv)) {
                n.heading = parse_heading_val(hv, start_h);
            }
            n.slope = btk::core::json_num(nv, "slope").value_or(0.0);
            if (yyjson_val* blks = yyjson_obj_get(nv, "blocks"); blks && yyjson_is_arr(blks)) {
                std::size_t bi = 0, bm = 0;
                yyjson_val* bv = nullptr;
                yyjson_arr_foreach(blks, bi, bm, bv) {
                    if (yyjson_is_arr(bv) && yyjson_arr_size(bv) >= 3) {
                        n.blocks.push_back({
                            yyjson_get_num(yyjson_arr_get(bv, 0)),
                            yyjson_get_num(yyjson_arr_get(bv, 1)),
                            yyjson_get_num(yyjson_arr_get(bv, 2))});
                    }
                }
            }
            sector_nums.insert(n.sector);
            if (!nodes_by_id.emplace(n.id, std::move(n)).second) {
                throw PlanFailure("invalid_constraint", "duplicate node id: " + n.id);
            }
        }
    }

    // Parse & validate edges
    std::vector<EdgeDef> edges;
    if (yyjson_val* jedges = yyjson_obj_get(root, "edges"); jedges && yyjson_is_arr(jedges)) {
        std::set<std::string> seen_eids;
        std::size_t i = 0, m = 0;
        yyjson_val* ev = nullptr;
        yyjson_arr_foreach(jedges, i, m, ev) {
            EdgeDef e;
            e.id = std::string(btk::core::json_str(ev, "id").value_or("e_" + std::to_string(i)));
            if (!seen_eids.insert(e.id).second) {
                throw PlanFailure("invalid_constraint", "duplicate edge id: " + e.id);
            }
            e.from = std::string(btk::core::json_str(ev, "from").value_or(""));
            if (!nodes_by_id.contains(e.from)) {
                throw PlanFailure("invalid_constraint", "edge '" + e.id + "' references unknown from node: " + e.from);
            }
            if (auto tv = btk::core::json_str(ev, "to"); tv.has_value() && !tv->empty()) {
                e.to = std::string(*tv);
                if (!nodes_by_id.contains(*e.to)) {
                    throw PlanFailure("invalid_constraint", "edge '" + e.id + "' references unknown to node: " + *e.to);
                }
            }
            const auto& src = nodes_by_id.at(e.from);
            e.sector = static_cast<int>(btk::core::json_int(ev, "sector").value_or(src.sector));
            e.role = std::string(btk::core::json_str(ev, "role").value_or("main"));
            e.kind = std::string(btk::core::json_str(ev, "kind").value_or("road"));
            e.priority = static_cast<int>(btk::core::json_int(ev, "priority").value_or(e.role == "main" ? 1 : 2));
            e.ball = normalize_ball(btk::core::json_str(ev, "ball").value_or(start_ball));
            e.surface = std::string(btk::core::json_str(ev, "surface").value_or(e.kind == "routed_3d" ? "floor_path" : "narrow_v_road"));
            if (auto sd = btk::core::json_str(ev, "side")) e.side = std::string(*sd);
            if (yyjson_val* pv = yyjson_obj_get(ev, "params"); pv && yyjson_is_obj(pv)) {
                std::size_t len = 0;
                char* raw = yyjson_val_write(pv, 0, &len);
                if (raw) { e.params_json.assign(raw, len); std::free(raw); }
            }

            // Cross-sector validation
            if (e.role != "main" && e.to.has_value() && nodes_by_id.at(*e.to).sector != src.sector) {
                throw PlanFailure("invalid_constraint", "non-main edge '" + e.id + "' cannot cross sectors");
            }

            // Calibration checks
            auto pdoc = btk::core::JsonDoc::parse(e.params_json);
            yyjson_val* pr = pdoc.root();
            if (e.role == "decoy_loopback") {
                const int lsec = static_cast<int>(btk::core::json_int(pr, "landing_sector").value_or(src.sector));
                if (lsec != src.sector) {
                    throw PlanFailure("invalid_constraint", "cross-sector decoy_loopback forbidden for edge '" + e.id + "'");
                }
            }
            if (e.kind == "road") {
                auto len = btk::core::json_num(pr, "length");
                auto drp = btk::core::json_num(pr, "drop");
                if (len.has_value() && drp.has_value()) {
                    if (*len <= 0.0) throw PlanFailure("invalid_constraint", "road length must be > 0");
                    validate_grade(e.ball, e.surface, -(*drp) / (*len), e.id);
                }
            } else if (e.kind == "drop_shaft") {
                const double drop = e.to
                    ? (deck_ys.at(src.deck) - deck_ys.at(nodes_by_id.at(*e.to).deck))
                    : btk::core::json_num(pr, "drop").value_or(10.0);
                const double max_drop = (e.ball == "Stone") ? 20.0 : 22.0;
                if (drop < 3.0 - 1e-9 || drop > max_drop + 1e-9) {
                    throw PlanFailure("invalid_constraint", "drop_shaft drop out of calibrated range for " + e.ball);
                }
            } else if (e.kind == "fan_shaft") {
                const double rise = btk::core::json_num(pr, "rise").value_or(0.0);
                const double max_r = (e.ball == "Paper") ? 15.0 : 0.0;
                if (rise < -1e-9 || rise > max_r + 1e-9) {
                    throw PlanFailure("invalid_constraint", "fan_shaft rise exceeds calibrated limit for " + e.ball);
                }
            } else if (e.kind == "helix") {
                const double rad = btk::core::json_num(pr, "radius").value_or(14.0);
                const double pitch = btk::core::json_num(pr, "pitch").value_or(12.0);
                const double min_r = (e.ball == "Stone") ? 14.0 : 12.0;
                if (rad < min_r - 1e-9 || std::abs(pitch) < 10.2 - 1e-9) {
                    throw PlanFailure("invalid_constraint", "helix radius or pitch below calibrated minimum");
                }
            } else if (e.kind == "switchback") {
                const double lr = btk::core::json_num(pr, "leg_rise").value_or(7.0);
                const double ll = btk::core::json_num(pr, "leg_length").value_or(25.0);
                if (ll <= 0.0 || 2.0 * std::abs(lr) < 10.2 - 1e-9) {
                    throw PlanFailure("invalid_constraint", "switchback clearance or leg_length invalid");
                }
                validate_grade(e.ball, e.surface, lr / ll, e.id);
            }
            if ((e.role == "main" || e.role == "alt_main") && e.to.has_value() &&
                nodes_by_id.at(*e.to).kind == "goal") {
                if (auto err = btk::game::finish_balloon_ball_error(e.ball); err.has_value()) {
                    throw PlanFailure("invalid_constraint", *err);
                }
            }
            edges.push_back(std::move(e));
        }
    }
    std::sort(edges.begin(), edges.end(), [](const EdgeDef& a, const EdgeDef& b) {
        return std::tie(a.priority, a.id) < std::tie(b.priority, b.id);
    });

    // Track spine ball to finish balloon
    {
        std::string spine_ball = start_ball;
        for (int sec : sector_nums) {
            std::vector<const NodeDef*> s_nodes;
            for (const auto& [_, nd] : nodes_by_id) {
                if (nd.sector == sec) s_nodes.push_back(&nd);
            }
            std::sort(s_nodes.begin(), s_nodes.end(), [](const NodeDef* a, const NodeDef* b) {
                return std::tie(a->order, a->id) < std::tie(b->order, b->id);
            });
            for (const NodeDef* nd : s_nodes) {
                if (nd->kind == "trafo") spine_ball = nd->trafo.value_or("Paper");
            }
        }
        if (auto err = btk::game::finish_balloon_ball_error(spine_ball); err.has_value()) {
            throw PlanFailure("invalid_constraint", *err);
        }
    }

    // Build order-independent canonical representation for graph_sha256 (matching graph.py:_canonical_dict_for_hash)
    const std::string canonical_graph_sha256 = [&]() {
        btk::core::JsonMutDoc cdoc;
        yyjson_mut_val* cr = yyjson_mut_obj(cdoc.get());
        yyjson_mut_doc_set_root(cdoc.get(), cr);
        yyjson_mut_obj_add_int(cdoc.get(), cr, "schema_version", 1);
        yyjson_mut_obj_add_strcpy(cdoc.get(), cr, "name", name.c_str());

        yyjson_mut_val* cst = yyjson_mut_obj(cdoc.get());
        yyjson_mut_obj_add_real(cdoc.get(), cst, "x", start_x);
        yyjson_mut_obj_add_real(cdoc.get(), cst, "z", start_z);
        yyjson_mut_obj_add_strcpy(cdoc.get(), cst, "heading", start_heading_s.c_str());
        yyjson_mut_obj_add_strcpy(cdoc.get(), cst, "ball", start_ball.c_str());
        yyjson_mut_obj_add_val(cdoc.get(), cr, "start", cst);

        yyjson_mut_val* cdecks = yyjson_mut_arr(cdoc.get());
        for (const auto& [did, dy] : deck_ys) {
            yyjson_mut_val* do_ = yyjson_mut_obj(cdoc.get());
            yyjson_mut_obj_add_int(cdoc.get(), do_, "id", did);
            yyjson_mut_obj_add_real(cdoc.get(), do_, "y", dy);
            yyjson_mut_arr_append(cdecks, do_);
        }
        yyjson_mut_obj_add_val(cdoc.get(), cr, "decks", cdecks);

        yyjson_mut_val* cobs = yyjson_mut_arr(cdoc.get());
        for (const auto& od : obstacles_def) {
            yyjson_mut_val* oo = yyjson_mut_obj(cdoc.get());
            yyjson_mut_obj_add_strcpy(cdoc.get(), oo, "id", od.id.c_str());
            yyjson_mut_val* ba = yyjson_mut_arr(cdoc.get());
            for (double v : od.box) yyjson_mut_arr_add_real(cdoc.get(), ba, v);
            yyjson_mut_obj_add_val(cdoc.get(), oo, "box", ba);
            yyjson_mut_arr_append(cobs, oo);
        }
        yyjson_mut_obj_add_val(cdoc.get(), cr, "obstacles", cobs);

        yyjson_mut_val* cnodes = yyjson_mut_arr(cdoc.get());
        for (const auto& [_, nd] : nodes_by_id) {
            yyjson_mut_val* no = yyjson_mut_obj(cdoc.get());
            yyjson_mut_obj_add_strcpy(cdoc.get(), no, "id", nd.id.c_str());
            yyjson_mut_obj_add_int(cdoc.get(), no, "sector", nd.sector);
            yyjson_mut_obj_add_int(cdoc.get(), no, "deck", nd.deck);
            yyjson_mut_obj_add_strcpy(cdoc.get(), no, "kind", nd.kind.c_str());
            yyjson_mut_obj_add_int(cdoc.get(), no, "order", nd.order);
            yyjson_mut_val* aa = yyjson_mut_arr(cdoc.get());
            yyjson_mut_arr_add_real(cdoc.get(), aa, nd.area[0]);
            yyjson_mut_arr_add_real(cdoc.get(), aa, nd.area[1]);
            yyjson_mut_obj_add_val(cdoc.get(), no, "area", aa);
            yyjson_mut_obj_add_strcpy(cdoc.get(), no, "exit", nd.exit_side.c_str());
            if (nd.trafo.has_value()) {
                yyjson_mut_obj_add_strcpy(cdoc.get(), no, "trafo", nd.trafo->c_str());
            } else {
                yyjson_mut_obj_add_null(cdoc.get(), no, "trafo");
            }
            yyjson_mut_val* ba = yyjson_mut_arr(cdoc.get());
            for (const auto& blk : nd.blocks) {
                yyjson_mut_val* b1 = yyjson_mut_arr(cdoc.get());
                for (double v : blk) yyjson_mut_arr_add_real(cdoc.get(), b1, v);
                yyjson_mut_arr_append(ba, b1);
            }
            yyjson_mut_obj_add_val(cdoc.get(), no, "blocks", ba);
            if (nd.position.has_value()) {
                yyjson_mut_val* pa = yyjson_mut_arr(cdoc.get());
                yyjson_mut_arr_add_real(cdoc.get(), pa, nd.position->x);
                yyjson_mut_arr_add_real(cdoc.get(), pa, nd.position->y);
                yyjson_mut_arr_add_real(cdoc.get(), pa, nd.position->z);
                yyjson_mut_obj_add_val(cdoc.get(), no, "position", pa);
            } else {
                yyjson_mut_obj_add_null(cdoc.get(), no, "position");
            }
            if (nd.heading.has_value()) {
                yyjson_mut_val* ha = yyjson_mut_arr(cdoc.get());
                yyjson_mut_arr_add_real(cdoc.get(), ha, nd.heading->x);
                yyjson_mut_arr_add_real(cdoc.get(), ha, nd.heading->y);
                yyjson_mut_obj_add_val(cdoc.get(), no, "heading", ha);
            } else {
                yyjson_mut_obj_add_null(cdoc.get(), no, "heading");
            }
            yyjson_mut_obj_add_real(cdoc.get(), no, "slope", nd.slope);
            yyjson_mut_arr_append(cnodes, no);
        }
        yyjson_mut_obj_add_val(cdoc.get(), cr, "nodes", cnodes);

        yyjson_mut_val* cedges = yyjson_mut_arr(cdoc.get());
        for (const auto& ed : edges) {
            yyjson_mut_val* eo = yyjson_mut_obj(cdoc.get());
            yyjson_mut_obj_add_strcpy(cdoc.get(), eo, "id", ed.id.c_str());
            yyjson_mut_obj_add_strcpy(cdoc.get(), eo, "from", ed.from.c_str());
            if (ed.to.has_value()) {
                yyjson_mut_obj_add_strcpy(cdoc.get(), eo, "to", ed.to->c_str());
            } else {
                yyjson_mut_obj_add_null(cdoc.get(), eo, "to");
            }
            yyjson_mut_obj_add_int(cdoc.get(), eo, "sector", ed.sector);
            yyjson_mut_obj_add_strcpy(cdoc.get(), eo, "role", ed.role.c_str());
            yyjson_mut_obj_add_strcpy(cdoc.get(), eo, "kind", ed.kind.c_str());
            yyjson_mut_obj_add_int(cdoc.get(), eo, "priority", ed.priority);
            yyjson_mut_obj_add_strcpy(cdoc.get(), eo, "ball", ed.ball.c_str());
            yyjson_mut_obj_add_strcpy(cdoc.get(), eo, "surface", ed.surface.c_str());
            if (ed.side.has_value()) {
                yyjson_mut_obj_add_strcpy(cdoc.get(), eo, "side", ed.side->c_str());
            } else {
                yyjson_mut_obj_add_null(cdoc.get(), eo, "side");
            }
            auto pdoc = btk::core::JsonDoc::parse(ed.params_json);
            yyjson_mut_obj_add_val(cdoc.get(), eo, "params", deep_copy_json(cdoc.get(), pdoc.root()));
            yyjson_mut_arr_append(cedges, eo);
        }
        yyjson_mut_obj_add_val(cdoc.get(), cr, "edges", cedges);

        if (yyjson_val* dz = yyjson_obj_get(root, "death_zones"); dz && yyjson_is_obj(dz)) {
            yyjson_mut_obj_add_val(cdoc.get(), cr, "death_zones", deep_copy_json(cdoc.get(), dz));
        } else {
            yyjson_mut_val* dzm = yyjson_mut_obj(cdoc.get());
            yyjson_mut_obj_add_str(cdoc.get(), dzm, "mode", "layered");
            yyjson_mut_obj_add_str(cdoc.get(), dzm, "slab_order", "first");
            yyjson_mut_obj_add_val(cdoc.get(), cr, "death_zones", dzm);
        }
        if (yyjson_val* ovs = yyjson_obj_get(root, "overrides"); ovs && yyjson_is_obj(ovs)) {
            yyjson_mut_obj_add_val(cdoc.get(), cr, "overrides", deep_copy_json(cdoc.get(), ovs));
        } else {
            yyjson_mut_obj_add_val(cdoc.get(), cr, "overrides", yyjson_mut_obj(cdoc.get()));
        }

        const auto dumped = cdoc.dump(0);
        auto parsed = btk::core::JsonDoc::parse(dumped);
        return btk::core::canonical_json_sha256(parsed.root());
    }();

    // Route all `routed_3d` edges with `plan_corridor_set`
    std::vector<CorridorRequest> reqs3d;
    for (const auto& e : edges) {
        if (e.kind != "routed_3d") continue;
        if (!e.to.has_value()) {
            throw PlanFailure("invalid_constraint", "routed_3d edge '" + e.id + "' requires 'to'");
        }
        const auto& src = nodes_by_id.at(e.from);
        const auto& dst = nodes_by_id.at(*e.to);
        if (!src.position.has_value() || !dst.position.has_value()) {
            throw PlanFailure("invalid_constraint", "routed_3d edge '" + e.id + "' requires explicit node positions");
        }
        auto pdoc = btk::core::JsonDoc::parse(e.params_json);
        yyjson_val* pr = pdoc.root();
        CorridorRequest r;
        r.edge_id = e.id;
        r.priority = e.priority;
        r.start = {src.position->x, src.position->y, src.position->z, src.heading.value_or(start_h), src.slope, "floor", 5.0};
        r.goal = {dst.position->x, dst.position->y, dst.position->z, dst.heading.value_or(start_h), dst.slope, "floor", 5.0};
        r.ball_kind = e.ball;
        r.surface = e.surface;
        r.grid_step = btk::core::json_num(pr, "grid_step").value_or(5.0);
        r.vert_step = btk::core::json_num(pr, "vert_step").value_or(2.5);
        r.clearance_margin = btk::core::json_num(pr, "clearance_margin").value_or(0.5);
        r.sightline_penalty = btk::core::json_num(pr, "sightline_penalty").value_or(0.0);
        r.forbid_blind_spots = btk::core::json_bool(pr, "forbid_blind_spots").value_or(false);
        reqs3d.push_back(std::move(r));
    }

    PlanResult result;
    result.planner_id = "2c.1";
    result.graph_sha256 = canonical_graph_sha256;
    result.sectors = static_cast<int>(sector_nums.size());

    if (!reqs3d.empty()) {
        auto [fcs, rlog] = plan_corridor_set(reqs3d, static_obs, max_expansions);
        result.reroute_log = std::move(rlog);
        for (auto& fc : fcs) {
            RoutedCorridor rc;
            rc.expansions = fc.expansions_used;
            for (std::size_t k = 0; k < fc.world_points.size(); ++k) {
                int hidx = heading_to_idx(start_h);
                if (k + 1 < fc.world_points.size()) {
                    const double dx = fc.world_points[k + 1].x - fc.world_points[k].x;
                    const double dz = fc.world_points[k + 1].z - fc.world_points[k].z;
                    if (std::hypot(dx, dz) > 1e-6) {
                        hidx = heading_to_idx({dx, dz});
                    }
                    rc.cost += std::hypot(dx, fc.world_points[k + 1].y - fc.world_points[k].y, dz);
                }
                rc.steps.push_back(CorridorStep{fc.world_points[k], hidx});
            }
            result.corridors[fc.edge_id] = std::move(rc);
            result.free_corridors[fc.edge_id] = std::move(fc);
        }
    } else {
        // Legacy discrete corridor compat ONLY when no routed_3d edges exist and main edge has positioned endpoints
        for (const auto& e : edges) {
            if (e.role != "main" || !e.to.has_value()) continue;
            const auto& src = nodes_by_id.at(e.from);
            const auto& dst = nodes_by_id.at(*e.to);
            if (src.position.has_value() && dst.position.has_value()) {
                if (auto cor = route_corridor_3d(
                        *src.position, heading_to_idx(src.heading.value_or(start_h)),
                        *dst.position, heading_to_idx(dst.heading.value_or(start_h)),
                        occupied_boxes, PlanCatalog::instance().router_profile(), max_expansions);
                    cor.has_value()) {
                    result.corridors[e.id] = std::move(*cor);
                }
            }
        }
    }

    // Compile route.json
    btk::core::JsonMutDoc mdoc;
    yyjson_mut_val* out_root = yyjson_mut_obj(mdoc.get());
    yyjson_mut_doc_set_root(mdoc.get(), out_root);
    yyjson_mut_obj_add_int(mdoc.get(), out_root, "schema_version", 1);
    yyjson_mut_obj_add_strcpy(mdoc.get(), out_root, "name", name.c_str());

    yyjson_mut_val* st_obj = yyjson_mut_obj(mdoc.get());
    yyjson_mut_obj_add_real(mdoc.get(), st_obj, "x", start_x);
    yyjson_mut_obj_add_real(mdoc.get(), st_obj, "z", start_z);
    yyjson_mut_obj_add_strcpy(mdoc.get(), st_obj, "heading", start_heading_s.c_str());
    yyjson_mut_obj_add_val(mdoc.get(), out_root, "start", st_obj);

    if (yyjson_val* dz = yyjson_obj_get(root, "death_zones"); dz && yyjson_is_obj(dz)) {
        yyjson_mut_obj_add_val(mdoc.get(), out_root, "death_zones", deep_copy_json(mdoc.get(), dz));
    } else {
        yyjson_mut_val* dzm = yyjson_mut_obj(mdoc.get());
        yyjson_mut_obj_add_str(mdoc.get(), dzm, "mode", "layered");
        yyjson_mut_obj_add_str(mdoc.get(), dzm, "slab_order", "first");
        yyjson_mut_obj_add_val(mdoc.get(), out_root, "death_zones", dzm);
    }

    yyjson_mut_val* source_map = yyjson_mut_obj(mdoc.get());
    yyjson_mut_val* sectors_arr = yyjson_mut_arr(mdoc.get());
    std::vector<PendingLoopback> pending_loopbacks;

    for (int sec : sector_nums) {
        yyjson_mut_val* sec_pieces = yyjson_mut_arr(mdoc.get());
        std::vector<const NodeDef*> s_nodes;
        for (const auto& [_, nd] : nodes_by_id) {
            if (nd.sector == sec) s_nodes.push_back(&nd);
        }
        std::sort(s_nodes.begin(), s_nodes.end(), [](const NodeDef* a, const NodeDef* b) {
            return std::tie(a->order, a->id) < std::tie(b->order, b->id);
        });

        for (const NodeDef* nd : s_nodes) {
            // NODE_EMITTERS
            if (nd->kind == "hub" || nd->kind == "chamber") {
                yyjson_mut_val* p = yyjson_mut_obj(mdoc.get());
                yyjson_mut_obj_add_strcpy(mdoc.get(), p, "id", nd->id.c_str());
                yyjson_mut_obj_add_strcpy(mdoc.get(), p, "name", nd->id.c_str());
                yyjson_mut_obj_add_int(mdoc.get(), p, "deck", nd->deck);
                yyjson_mut_val* a = yyjson_mut_arr(mdoc.get());
                yyjson_mut_arr_add_real(mdoc.get(), a, nd->area[0]);
                yyjson_mut_arr_add_real(mdoc.get(), a, nd->area[1]);
                yyjson_mut_obj_add_val(mdoc.get(), p, "area", a);
                yyjson_mut_obj_add_strcpy(mdoc.get(), p, "exit", nd->exit_side.c_str());
                if (nd->kind == "chamber") yyjson_mut_obj_add_bool(mdoc.get(), p, "railings", true);
                if (!nd->blocks.empty()) {
                    yyjson_mut_val* blks = yyjson_mut_arr(mdoc.get());
                    for (const auto& b : nd->blocks) {
                        yyjson_mut_val* ba = yyjson_mut_arr(mdoc.get());
                        for (double v : b) yyjson_mut_arr_add_real(mdoc.get(), ba, v);
                        yyjson_mut_arr_append(blks, ba);
                    }
                    yyjson_mut_obj_add_val(mdoc.get(), p, "blocks", blks);
                }
                // Attach non-main outgoing branches
                std::vector<const EdgeDef*> br_edges;
                for (const auto& e : edges) {
                    if (e.from == nd->id && e.role != "main") br_edges.push_back(&e);
                }
                std::sort(br_edges.begin(), br_edges.end(), [](const EdgeDef* a, const EdgeDef* b) {
                    return std::tie(a->priority, a->id) < std::tie(b->priority, b->id);
                });
                if (!br_edges.empty()) {
                    std::set<std::string> used{nd->exit_side};
                    std::vector<std::string> free_sides;
                    for (const char* s : {"left", "right", "straight"}) {
                        if (!used.contains(s)) free_sides.emplace_back(s);
                    }
                    yyjson_mut_val* brs = yyjson_mut_arr(mdoc.get());
                    for (const EdgeDef* be : br_edges) {
                        std::string side;
                        if (be->side.has_value()) {
                            if (used.contains(*be->side)) {
                                throw PlanFailure("invalid_constraint", "branch side '" + *be->side + "' already used on node " + nd->id);
                            }
                            side = *be->side;
                            used.insert(side);
                            free_sides.erase(std::remove(free_sides.begin(), free_sides.end(), side), free_sides.end());
                        } else {
                            if (free_sides.empty()) {
                                throw PlanFailure("invalid_constraint", "no free branch side left on node " + nd->id);
                            }
                            side = free_sides.front();
                            free_sides.erase(free_sides.begin());
                            used.insert(side);
                        }
                        yyjson_mut_arr_append(brs, build_branch_object(mdoc.get(), *be, side, *nd, nodes_by_id, deck_ys, source_map, pending_loopbacks));
                    }
                    yyjson_mut_obj_add_val(mdoc.get(), p, "branches", brs);
                }
                yyjson_mut_arr_append(sec_pieces, p);
                yyjson_mut_val* sm = yyjson_mut_obj(mdoc.get());
                yyjson_mut_obj_add_str(mdoc.get(), sm, "graph_kind", "node");
                yyjson_mut_obj_add_strcpy(mdoc.get(), sm, "graph_id", nd->id.c_str());
                yyjson_mut_obj_add(source_map, yyjson_mut_strcpy(mdoc.get(), nd->id.c_str()), sm);
            } else if (nd->kind == "trafo") {
                yyjson_mut_val* p = yyjson_mut_obj(mdoc.get());
                yyjson_mut_obj_add_strcpy(mdoc.get(), p, "id", nd->id.c_str());
                yyjson_mut_obj_add_int(mdoc.get(), p, "deck", nd->deck);
                const std::string tk = nd->trafo.value_or("Paper");
                yyjson_mut_obj_add_strcpy(mdoc.get(), p, "trafo", tk.c_str());
                yyjson_mut_arr_append(sec_pieces, p);
                yyjson_mut_val* sm = yyjson_mut_obj(mdoc.get());
                yyjson_mut_obj_add_str(mdoc.get(), sm, "graph_kind", "node");
                yyjson_mut_obj_add_strcpy(mdoc.get(), sm, "graph_id", nd->id.c_str());
                yyjson_mut_obj_add(source_map, yyjson_mut_strcpy(mdoc.get(), nd->id.c_str()), sm);
            }

            // MAIN_EDGE_EMITTERS (at most 1 main outgoing edge per node in this sector)
            const EdgeDef* main_e = nullptr;
            for (const auto& e : edges) {
                if (e.from == nd->id && e.role == "main" && e.sector == sec) {
                    if (main_e != nullptr) {
                        throw PlanFailure("invalid_constraint", "multiple main outgoing edges from node " + nd->id);
                    }
                    main_e = &e;
                }
            }
            if (!main_e) continue;

            auto pdoc = btk::core::JsonDoc::parse(main_e->params_json);
            yyjson_val* pr = pdoc.root();
            auto tag_edge = [&](const std::string& pid) {
                yyjson_mut_val* sm = yyjson_mut_obj(mdoc.get());
                yyjson_mut_obj_add_str(mdoc.get(), sm, "graph_kind", "edge");
                yyjson_mut_obj_add_strcpy(mdoc.get(), sm, "graph_id", main_e->id.c_str());
                yyjson_mut_obj_add_str(mdoc.get(), sm, "role", "main");
                yyjson_mut_obj_add(source_map, yyjson_mut_strcpy(mdoc.get(), pid.c_str()), sm);
            };

            auto append_extra_steps = [&](yyjson_val* arr, int step_deck, const char* prefix_tag) {
                if (!arr || !yyjson_is_arr(arr)) return;
                std::size_t si = 0, sm = 0;
                yyjson_val* sub = nullptr;
                yyjson_arr_foreach(arr, si, sm, sub) {
                    if (!yyjson_is_obj(sub)) continue;
                    const std::string sub_id = main_e->id + prefix_tag + std::to_string(si);
                    yyjson_mut_val* sp = deep_copy_json(mdoc.get(), sub);
                    yyjson_mut_obj_put(sp, yyjson_mut_str(mdoc.get(), "id"),
                                       yyjson_mut_strcpy(mdoc.get(), sub_id.c_str()));
                    if (!yyjson_mut_obj_get(sp, "deck")) {
                        yyjson_mut_obj_add_int(mdoc.get(), sp, "deck", step_deck);
                    }
                    yyjson_mut_arr_append(sec_pieces, sp);
                    tag_edge(sub_id);
                }
            };

            if (main_e->kind == "routed_3d") {
                const auto& fc = result.free_corridors.at(main_e->id);
                yyjson_mut_val* p = yyjson_mut_obj(mdoc.get());
                yyjson_mut_obj_add_strcpy(mdoc.get(), p, "id", main_e->id.c_str());
                yyjson_mut_obj_add_int(mdoc.get(), p, "deck", nd->deck);
                yyjson_mut_val* fp = yyjson_mut_obj(mdoc.get());
                auto sdoc = btk::core::JsonDoc::parse(fc.segments_json);
                yyjson_mut_obj_add_val(mdoc.get(), fp, "segments", deep_copy_json(mdoc.get(), sdoc.root()));
                yyjson_mut_obj_add_real(mdoc.get(), fp, "width", fc.width);
                yyjson_mut_obj_add_str(mdoc.get(), fp, "section", "v");
                yyjson_mut_obj_add_val(mdoc.get(), p, "floor_path", fp);
                yyjson_mut_arr_append(sec_pieces, p);
                tag_edge(main_e->id);
            } else if (main_e->kind == "drop_shaft") {
                const int dst_deck = main_e->to ? nodes_by_id.at(*main_e->to).deck : nd->deck;
                const double drop = main_e->to
                    ? (deck_ys.at(nd->deck) - deck_ys.at(dst_deck))
                    : btk::core::json_num(pr, "drop").value_or(15.0);
                const auto landing = read_pair_or(pr, "landing", {15.0, 15.0});
                yyjson_mut_val* p = yyjson_mut_obj(mdoc.get());
                yyjson_mut_obj_add_strcpy(mdoc.get(), p, "id", main_e->id.c_str());
                yyjson_mut_obj_add_int(mdoc.get(), p, "deck", dst_deck);
                yyjson_mut_val* ds = yyjson_mut_obj(mdoc.get());
                yyjson_mut_obj_add_real(mdoc.get(), ds, "drop", drop);
                yyjson_mut_obj_add_real(mdoc.get(), ds, "lip", btk::core::json_num(pr, "lip").value_or(5.0));
                yyjson_mut_obj_add_real(mdoc.get(), ds, "gap", btk::core::json_num(pr, "gap").value_or(0.0));
                yyjson_mut_val* ld = yyjson_mut_arr(mdoc.get());
                yyjson_mut_arr_add_real(mdoc.get(), ld, landing[0]);
                yyjson_mut_arr_add_real(mdoc.get(), ld, landing[1]);
                yyjson_mut_obj_add_val(mdoc.get(), ds, "landing", ld);
                yyjson_mut_obj_add_real(mdoc.get(), ds, "landing_radius", btk::core::json_num(pr, "landing_radius").value_or(4.5));
                yyjson_mut_obj_add_val(mdoc.get(), p, "drop_shaft", ds);
                yyjson_mut_obj_add_strcpy(mdoc.get(), p, "exit", std::string(btk::core::json_str(pr, "exit").value_or("straight")).c_str());
                yyjson_mut_arr_append(sec_pieces, p);
                tag_edge(main_e->id);
                append_extra_steps(yyjson_obj_get(pr, "after_steps"), dst_deck, "__after");
            } else if (main_e->kind == "fan_shaft") {
                const auto area = read_pair_or(pr, "area", {15.0, 15.0});
                const auto fan_at = read_pair_or(pr, "fan_at", {7.5, 0.0});
                yyjson_mut_val* p = yyjson_mut_obj(mdoc.get());
                yyjson_mut_obj_add_strcpy(mdoc.get(), p, "id", main_e->id.c_str());
                yyjson_mut_obj_add_int(mdoc.get(), p, "deck", nd->deck);
                yyjson_mut_val* fs = yyjson_mut_obj(mdoc.get());
                yyjson_mut_val* a = yyjson_mut_arr(mdoc.get());
                yyjson_mut_arr_add_real(mdoc.get(), a, area[0]);
                yyjson_mut_arr_add_real(mdoc.get(), a, area[1]);
                yyjson_mut_obj_add_val(mdoc.get(), fs, "area", a);
                yyjson_mut_obj_add_real(mdoc.get(), fs, "rise", btk::core::json_num(pr, "rise").value_or(15.0));
                yyjson_mut_val* fa = yyjson_mut_arr(mdoc.get());
                yyjson_mut_arr_add_real(mdoc.get(), fa, fan_at[0]);
                yyjson_mut_arr_add_real(mdoc.get(), fa, fan_at[1]);
                yyjson_mut_obj_add_val(mdoc.get(), fs, "fan_at", fa);
                yyjson_mut_obj_add_val(mdoc.get(), p, "fan_shaft", fs);
                yyjson_mut_obj_add_strcpy(mdoc.get(), p, "exit", std::string(btk::core::json_str(pr, "exit").value_or("straight")).c_str());
                yyjson_mut_arr_append(sec_pieces, p);
                tag_edge(main_e->id);
            } else if (main_e->kind == "helix") {
                yyjson_mut_val* p = yyjson_mut_obj(mdoc.get());
                yyjson_mut_obj_add_strcpy(mdoc.get(), p, "id", main_e->id.c_str());
                yyjson_mut_obj_add_int(mdoc.get(), p, "deck", nd->deck);
                yyjson_mut_val* hx = yyjson_mut_obj(mdoc.get());
                yyjson_mut_obj_add_real(mdoc.get(), hx, "radius", btk::core::json_num(pr, "radius").value_or(14.0));
                yyjson_mut_obj_add_real(mdoc.get(), hx, "turns", btk::core::json_num(pr, "turns").value_or(1.0));
                yyjson_mut_obj_add_real(mdoc.get(), hx, "pitch", btk::core::json_num(pr, "pitch").value_or(-15.0));
                yyjson_mut_obj_add_strcpy(mdoc.get(), hx, "direction", std::string(btk::core::json_str(pr, "direction").value_or("right")).c_str());
                yyjson_mut_obj_add_strcpy(mdoc.get(), hx, "surface", std::string(btk::core::json_str(pr, "surface").value_or("floor")).c_str());
                yyjson_mut_obj_add_val(mdoc.get(), p, "helix", hx);
                yyjson_mut_arr_append(sec_pieces, p);
                tag_edge(main_e->id);
            } else if (main_e->kind == "switchback") {
                yyjson_mut_val* p = yyjson_mut_obj(mdoc.get());
                yyjson_mut_obj_add_strcpy(mdoc.get(), p, "id", main_e->id.c_str());
                yyjson_mut_obj_add_int(mdoc.get(), p, "deck", nd->deck);
                yyjson_mut_val* sw = yyjson_mut_obj(mdoc.get());
                yyjson_mut_obj_add_int(mdoc.get(), sw, "legs", btk::core::json_int(pr, "legs").value_or(3));
                yyjson_mut_obj_add_real(mdoc.get(), sw, "leg_length", btk::core::json_num(pr, "leg_length").value_or(25.0));
                yyjson_mut_obj_add_real(mdoc.get(), sw, "leg_rise", btk::core::json_num(pr, "leg_rise").value_or(7.0));
                yyjson_mut_obj_add_strcpy(mdoc.get(), sw, "turn", std::string(btk::core::json_str(pr, "turn").value_or("right")).c_str());
                yyjson_mut_obj_add_real(mdoc.get(), sw, "gap", btk::core::json_num(pr, "gap").value_or(5.0));
                yyjson_mut_obj_add_val(mdoc.get(), p, "switchback", sw);
                yyjson_mut_arr_append(sec_pieces, p);
                tag_edge(main_e->id);
            } else if (main_e->kind == "gate_plates") {
                const auto def_doc = btk::core::JsonDoc::parse(PlanCatalog::instance().branch_defaults_json("decoy_gate"));
                yyjson_val* defs = def_doc.root();
                const double approach_len = btk::core::json_num(pr, "approach")
                    .value_or(btk::core::json_num(defs, "approach").value_or(10.0));
                const std::string mod_name(btk::core::json_str(pr, "module")
                    .value_or(btk::core::json_str(defs, "module").value_or("P_Modul_29")));
                const double far_len = btk::core::json_num(pr, "far_length")
                    .value_or(btk::core::json_num(defs, "far_length").value_or(15.0));
                yyjson_mut_arr_append(sec_pieces, make_road(mdoc.get(), main_e->id + "__near", nd->deck, approach_len));
                yyjson_mut_val* gm = yyjson_mut_obj(mdoc.get());
                yyjson_mut_obj_add_strcpy(mdoc.get(), gm, "id", main_e->id.c_str());
                yyjson_mut_obj_add_int(mdoc.get(), gm, "deck", nd->deck);
                yyjson_mut_obj_add_strcpy(mdoc.get(), gm, "module", mod_name.c_str());
                yyjson_mut_arr_append(sec_pieces, gm);
                yyjson_mut_arr_append(sec_pieces, make_road(mdoc.get(), main_e->id + "__far", nd->deck, far_len));
                tag_edge(main_e->id + "__near");
                tag_edge(main_e->id);
                tag_edge(main_e->id + "__far");
            } else {
                // road (default)
                const double len = btk::core::json_num(pr, "length").value_or(15.0);
                yyjson_mut_val* p = make_road(mdoc.get(), main_e->id, nd->deck, len);
                if (auto dp = btk::core::json_num(pr, "drop"); dp.has_value()) {
                    yyjson_mut_obj_add_real(mdoc.get(), p, "drop", *dp);
                }
                if (auto w = btk::core::json_str(pr, "width"); w.has_value()) {
                    yyjson_mut_obj_add_strncpy(mdoc.get(), p, "width", w->data(), w->size());
                }
                if (auto rl = btk::core::json_str(pr, "railings"); rl.has_value()) {
                    yyjson_mut_obj_add_strncpy(mdoc.get(), p, "railings", rl->data(), rl->size());
                }
                yyjson_mut_arr_append(sec_pieces, p);
                tag_edge(main_e->id);
                append_extra_steps(yyjson_obj_get(pr, "steps"), nd->deck, "__s");
                append_extra_steps(yyjson_obj_get(pr, "after_steps"), nd->deck, "__after");
            }
        }

        if (yyjson_mut_arr_size(sec_pieces) == 0) {
            yyjson_mut_arr_append(sec_pieces, make_road(mdoc.get(), "pad_s" + std::to_string(sec), 0, 15.0));
        }
        yyjson_mut_arr_append(sectors_arr, sec_pieces);
    }
    yyjson_mut_obj_add_val(mdoc.get(), out_root, "sectors", sectors_arr);

    // _resolve_loopback_landings before overrides
    if (!pending_loopbacks.empty()) {
        const auto pre_str = mdoc.dump(0);
        auto pre_doc = btk::core::JsonDoc::parse(pre_str);
        const auto pre_layout = btk::route::layout_route(pre_doc.root());
        std::map<std::string, const btk::route::BranchRecord*> branch_by_id;
        for (const auto& rec : pre_layout.branch_records) {
            branch_by_id[rec.id] = &rec;
        }
        for (const auto& lb : pending_loopbacks) {
            yyjson_mut_val* landing = yyjson_mut_obj_get(lb.branch_obj, "landing");
            if (!landing) {
                landing = yyjson_mut_obj(mdoc.get());
                yyjson_mut_obj_add_val(mdoc.get(), lb.branch_obj, "landing", landing);
            }
            if (lb.drop_onto_target && !lb.dst_name.empty() && pre_layout.named.contains(lb.dst_name)) {
                const auto& loc = pre_layout.named.at(lb.dst_name);
                auto heading = loc.heading;
                if (auto eit = pre_layout.exit_poses.find("route/id/" + lb.dst_name); eit != pre_layout.exit_poses.end()) {
                    heading = eit->second.heading;
                }
                const double cx = round4(loc.position.x);
                const double cy = round4(loc.position.y);
                const double cz = round4(loc.position.z);
                yyjson_mut_val* c_arr = yyjson_mut_arr(mdoc.get());
                yyjson_mut_arr_add_real(mdoc.get(), c_arr, cx);
                yyjson_mut_arr_add_real(mdoc.get(), c_arr, cy);
                yyjson_mut_arr_add_real(mdoc.get(), c_arr, cz);
                yyjson_mut_obj_put(landing, yyjson_mut_str(mdoc.get(), "center"), c_arr);

                yyjson_mut_val* p_arr = yyjson_mut_arr(mdoc.get());
                yyjson_mut_arr_add_real(mdoc.get(), p_arr, round4(cx + heading.x * 10.0));
                yyjson_mut_arr_add_real(mdoc.get(), p_arr, cy);
                yyjson_mut_arr_add_real(mdoc.get(), p_arr, round4(cz + heading.y * 10.0));
                yyjson_mut_obj_put(landing, yyjson_mut_str(mdoc.get(), "post_landing_point"), p_arr);
            } else {
                const char* bid_c = yyjson_mut_get_str(yyjson_mut_obj_get(lb.branch_obj, "id"));
                auto bit = bid_c ? branch_by_id.find(bid_c) : branch_by_id.end();
                if (bit != branch_by_id.end() && bit->second->waypoints_3d.size() >= 3) {
                    const auto& wps = bit->second->waypoints_3d;
                    const auto& end_pos = wps[2];
                    const auto& post_end = wps.back();
                    const auto heading = bit->second->exit_heading;
                    const double cx = round4(end_pos.x - heading.x * (0.5 * lb.land_along));
                    const double cy = round4(end_pos.y - btk::kit::kFloorRise);
                    const double cz = round4(end_pos.z - heading.y * (0.5 * lb.land_along));
                    const double post_mid_x = round4(0.5 * (end_pos.x + post_end.x));
                    const double post_mid_z = round4(0.5 * (end_pos.z + post_end.z));

                    yyjson_mut_val* c_arr = yyjson_mut_arr(mdoc.get());
                    yyjson_mut_arr_add_real(mdoc.get(), c_arr, cx);
                    yyjson_mut_arr_add_real(mdoc.get(), c_arr, cy);
                    yyjson_mut_arr_add_real(mdoc.get(), c_arr, cz);
                    yyjson_mut_obj_put(landing, yyjson_mut_str(mdoc.get(), "center"), c_arr);

                    yyjson_mut_val* p_arr = yyjson_mut_arr(mdoc.get());
                    yyjson_mut_arr_add_real(mdoc.get(), p_arr, post_mid_x);
                    yyjson_mut_arr_add_real(mdoc.get(), p_arr, cy);
                    yyjson_mut_arr_add_real(mdoc.get(), p_arr, post_mid_z);
                    yyjson_mut_obj_put(landing, yyjson_mut_str(mdoc.get(), "post_landing_point"), p_arr);
                }
            }
        }
    }

    // Apply validated overrides onto emitted pieces
    if (yyjson_val* ovs = yyjson_obj_get(root, "overrides"); ovs && yyjson_is_obj(ovs)) {
        std::map<std::string, yyjson_mut_val*> piece_by_id;
        auto index_list = [&](auto&& self, yyjson_mut_val* arr) -> void {
            if (!arr || !yyjson_mut_is_arr(arr)) return;
            std::size_t i = 0, m = 0;
            yyjson_mut_val* pc = nullptr;
            yyjson_mut_arr_foreach(arr, i, m, pc) {
                if (!yyjson_mut_is_obj(pc)) continue;
                if (yyjson_mut_val* idv = yyjson_mut_obj_get(pc, "id"); idv && yyjson_mut_is_str(idv)) {
                    piece_by_id[yyjson_mut_get_str(idv)] = pc;
                }
                if (yyjson_mut_val* brs = yyjson_mut_obj_get(pc, "branches"); brs && yyjson_mut_is_arr(brs)) {
                    std::size_t bi = 0, bm = 0;
                    yyjson_mut_val* br = nullptr;
                    yyjson_mut_arr_foreach(brs, bi, bm, br) {
                        self(self, yyjson_mut_obj_get(br, "route"));
                    }
                }
            }
        };
        std::size_t si = 0, sm = 0;
        yyjson_mut_val* sec = nullptr;
        yyjson_mut_arr_foreach(sectors_arr, si, sm, sec) index_list(index_list, sec);

        std::size_t oi = 0, om = 0;
        yyjson_val* ok = nullptr;
        yyjson_val* ov = nullptr;
        yyjson_obj_foreach(ovs, oi, om, ok, ov) {
            const std::string pid(yyjson_get_str(ok));
            auto pit = piece_by_id.find(pid);
            if (pit == piece_by_id.end()) {
                throw PlanFailure("invalid_constraint", "override references unknown piece id: " + pid);
            }
            std::set<std::string> set_keys, rem_keys;
            if (yyjson_val* sv = yyjson_obj_get(ov, "set"); sv && yyjson_is_obj(sv)) {
                std::size_t ki = 0, km = 0;
                yyjson_val* k = nullptr;
                yyjson_val* v = nullptr;
                yyjson_obj_foreach(sv, ki, km, k, v) {
                    const std::string ks(yyjson_get_str(k));
                    set_keys.insert(ks);
                    yyjson_mut_obj_put(pit->second, yyjson_mut_strcpy(mdoc.get(), ks.c_str()),
                                       deep_copy_json(mdoc.get(), v));
                }
            }
            if (yyjson_val* rv = yyjson_obj_get(ov, "remove"); rv && yyjson_is_arr(rv)) {
                std::size_t ri = 0, rm = 0;
                yyjson_val* rk = nullptr;
                yyjson_arr_foreach(rv, ri, rm, rk) {
                    if (!yyjson_is_str(rk)) continue;
                    const std::string ks(yyjson_get_str(rk));
                    if (set_keys.contains(ks)) {
                        throw PlanFailure("invalid_constraint", "override set and remove overlap on key: " + ks);
                    }
                    rem_keys.insert(ks);
                    yyjson_mut_obj_remove_key(pit->second, ks.c_str());
                }
            }
        }
    }

    // planner_meta
    yyjson_mut_val* pmeta = yyjson_mut_obj(mdoc.get());
    yyjson_mut_obj_add_str(mdoc.get(), pmeta, "planner_version", "2c.1");
    const auto cal_sha = btk::core::sha256_text(load_calibration_json());
    yyjson_mut_obj_add_strcpy(mdoc.get(), pmeta, "calibration_sha256", cal_sha.c_str());
    yyjson_mut_obj_add_strcpy(mdoc.get(), pmeta, "graph_sha256", result.graph_sha256.c_str());
    yyjson_mut_obj_add_val(mdoc.get(), pmeta, "source_map", source_map);
    yyjson_mut_val* rarr = yyjson_mut_arr(mdoc.get());
    for (const auto& re : result.reroute_log) {
        yyjson_mut_val* ro = yyjson_mut_obj(mdoc.get());
        yyjson_mut_obj_add_strcpy(mdoc.get(), ro, "action", re.action.c_str());
        yyjson_mut_obj_add_strcpy(mdoc.get(), ro, "promoted_edge", re.promoted_edge.c_str());
        yyjson_mut_obj_add_strcpy(mdoc.get(), ro, "yielded_edge", re.yielded_edge.c_str());
        yyjson_mut_obj_add_strcpy(mdoc.get(), ro, "reason", re.reason.c_str());
        yyjson_mut_arr_append(rarr, ro);
    }
    yyjson_mut_obj_add_val(mdoc.get(), pmeta, "reroute_log", rarr);
    {
        std::size_t plen = 0;
        if (char* praw = yyjson_mut_val_write(pmeta, 0, &plen)) {
            result.planner_meta_json.assign(praw, plen);
            std::free(praw);
        }
    }
    yyjson_mut_obj_add_val(mdoc.get(), out_root, "planner_meta", pmeta);

    result.route_json = mdoc.dump(YYJSON_WRITE_PRETTY);

    // Tier-2 exact verification
    if (verify_exact) {
        auto rdoc = btk::core::JsonDoc::parse(result.route_json);
        const auto lay = btk::route::layout_route(rdoc.root());
        (void)btk::route::scan_proximity_hazards(lay, true);
    }

    return result;
}

PlanResult plan_level_graph_file(
    const std::filesystem::path& graph_json_path,
    int max_expansions,
    bool verify_exact) {
    std::ifstream in(graph_json_path);
    if (!in) throw std::runtime_error("cannot open level_graph file: " + graph_json_path.string());
    std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    return plan_level_graph_text(text, max_expansions, verify_exact);
}

} // namespace btk::plan
