#include "btk/rooms/compile.hpp"

#include "btk/core/embedded_assets.hpp"
#include "btk/core/geometry.hpp"
#include "btk/core/gltf.hpp"
#include "btk/core/obj.hpp"
#include "btk/core/registry.hpp"
#include "btk/game/catalog.hpp"
#include "btk/kit/pieces.hpp"
#include "btk/rooms/catalog.hpp"
#include "btk/route/falls.hpp"
#include "btk/route/layout.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace btk::rooms {

namespace {

std::pair<double, double> dir_vec(std::string_view d) {
    if (d == "+x") return {1.0, 0.0};
    if (d == "-x") return {-1.0, 0.0};
    if (d == "+z") return {0.0, 1.0};
    if (d == "-z") return {0.0, -1.0};
    throw std::invalid_argument("unknown board direction: " + std::string(d));
}

std::string opp_dir(std::string_view d) {
    if (d == "+x") return "-x";
    if (d == "-x") return "+x";
    if (d == "+z") return "-z";
    if (d == "-z") return "+z";
    throw std::invalid_argument("unknown board direction: " + std::string(d));
}

std::string dir_name_of(double dx, double dz) {
    if (std::abs(dx) >= std::abs(dz)) return dx >= 0.0 ? "+x" : "-x";
    return dz >= 0.0 ? "+z" : "-z";
}

double turn_deg_of(double dx, double dz) noexcept {
    constexpr double kPi = 3.14159265358979323846;
    double deg = std::fmod(std::atan2(-dz, dx) * (180.0 / kPi), 360.0);
    if (deg < 0.0) deg += 360.0;
    return deg;
}

double norm_deg(double deg) noexcept {
    double out = std::fmod(deg, 360.0);
    if (out < 0.0) out += 360.0;
    return out;
}

std::string y_band_tag(double y) {
    char buf[32];
    std::snprintf(buf, sizeof(buf), "y%+05d", static_cast<int>(std::llround(y * 10.0)));
    return std::string(buf);
}

double tile_half_extent(const TileNode& t) noexcept {
    if (t.native_pad == "Floor_Start") return btk::route::kStartOpening;
    if (t.native_pad == "Floor_Checkpoint") return btk::route::kCheckpointOpening;
    return t.size * 0.5;
}

double tile_wall_t(const TileNode& t) noexcept {
    if (t.no_walls || t.native_pad.has_value()) return 0.0;
    if (t.guide_width.has_value()) return std::max(0.0, (t.size - *t.guide_width) * 0.5);
    return kRoomWallT;
}

char road_uv_axis(const TileNode& t) noexcept {
    const bool has_x = t.open_sides.contains("+x") || t.open_sides.contains("-x");
    const bool has_z = t.open_sides.contains("+z") || t.open_sides.contains("-z");
    if (has_z && !has_x) return 'z';
    return 'x';
}

bool ends_with(std::string_view s, std::string_view suffix) noexcept {
    return s.size() >= suffix.size() &&
           s.compare(s.size() - suffix.size(), suffix.size(), suffix) == 0;
}

struct ResourceLiftTable {
    std::map<std::string, double> trafo_lifts;
    std::map<std::string, double> element_lifts;
};

const ResourceLiftTable& resource_lift_table() {
    static const ResourceLiftTable kTable = []() {
        ResourceLiftTable tbl;
        tbl.trafo_lifts = {{"Paper", 0.1}, {"Stone", 0.1}, {"Wood", 0.1}};
        tbl.element_lifts = {
            {"P_Box", 2.5},
            {"P_Extra_Point", 2.5},
            {"P_Extra_Life", 2.56},
            {"P_Ball_Wood", 2.0},
            {"P_Ball_Stone", 2.0},
            {"P_Ball_Paper", 2.0},
            {"P_Modul_18", -btk::route::kFanBelow},
        };
        if (auto txt = btk::core::load_asset_text("data/resource_catalog.json"); txt.has_value()) {
            try {
                auto doc = btk::core::JsonDoc::parse(*txt);
                yyjson_val* res = yyjson_obj_get(doc.root(), "resources");
                if (res && yyjson_is_obj(res)) {
                    for (const char* ball : {"Paper", "Stone", "Wood"}) {
                        const std::string key = std::string(ball) + "Changer";
                        yyjson_val* entry = yyjson_obj_getn(res, key.data(), key.size());
                        yyjson_val* pl = entry ? yyjson_obj_get(entry, "placement") : nullptr;
                        if (auto lift = btk::core::json_num(pl, "lift"); lift.has_value()) {
                            tbl.trafo_lifts[ball] = *lift;
                        }
                    }
                    std::size_t ri = 0, rm = 0;
                    yyjson_val *rk = nullptr, *rv = nullptr;
                    yyjson_obj_foreach(res, ri, rm, rk, rv) {
                        yyjson_val* pl = yyjson_obj_get(rv, "placement");
                        if (!pl) continue;
                        auto lift = btk::core::json_num(pl, "lift");
                        if (!lift.has_value()) continue;
                        auto mk = btk::core::json_str(pl, "element");
                        if (!mk) mk = btk::core::json_str(pl, "module");
                        if (!mk) mk = btk::core::json_str(pl, "marker");
                        if (mk && !mk->empty()) tbl.element_lifts[std::string(*mk)] = *lift;
                    }
                }
            } catch (...) {
            }
        }
        return tbl;
    }();
    return kTable;
}

double trafo_lift(std::string_view ball) {
    const auto& tbl = resource_lift_table().trafo_lifts;
    auto it = tbl.find(std::string(ball));
    if (it == tbl.end()) {
        throw std::invalid_argument("unknown trafo ball kind: " + std::string(ball));
    }
    return it->second;
}

double elem_lift(std::string_view kind) noexcept {
    if (kind.rfind("P_Trafo_", 0) == 0) {
        const auto& tbl = resource_lift_table().trafo_lifts;
        auto it = tbl.find(std::string(kind.substr(8)));
        return it != tbl.end() ? it->second : 0.1;
    }
    const auto& el = resource_lift_table().element_lifts;
    auto it = el.find(std::string(kind));
    if (it != el.end()) return it->second;
    if (kind.rfind("P_Ball_", 0) == 0) return 2.0;
    return 0.0;
}

struct SupportPartSpec {
    std::string name;
    bool support = false;
    bool visible = true;
    std::vector<std::string> groups;
    std::vector<btk::core::Box> fallback_boxes;
};

std::map<std::string, std::vector<SupportPartSpec>> load_module_floor_specs() {
    std::map<std::string, std::vector<SupportPartSpec>> out;
    auto txt = btk::core::load_asset_text("data/resource_catalog.json");
    if (!txt) return out;
    try {
        auto doc = btk::core::JsonDoc::parse(*txt);
        yyjson_val* res = yyjson_obj_get(doc.root(), "resources");
        if (!res || !yyjson_is_obj(res)) return out;
        std::size_t ri = 0, rn = 0;
        yyjson_val *key = nullptr, *resource = nullptr;
        yyjson_obj_foreach(res, ri, rn, key, resource) {
            yyjson_val* pl = yyjson_obj_get(resource, "placement");
            auto kind = btk::core::json_str(pl, "module_floor");
            if (!kind) kind = btk::core::json_str(pl, "module");
            if (!kind) continue;
            yyjson_val* parts = yyjson_obj_get(resource, "parts");
            if (!parts || !yyjson_is_arr(parts)) continue;
            std::vector<SupportPartSpec> specs;
            std::size_t pi = 0, pn = 0;
            yyjson_val* part = nullptr;
            yyjson_arr_foreach(parts, pi, pn, part) {
                if (btk::core::json_str(part, "role") == "placement_marker") continue;
                SupportPartSpec sp;
                sp.name = std::string(btk::core::json_str(part, "name").value_or(""));
                if (sp.name.empty()) continue;
                sp.support = btk::core::json_bool(part, "support").value_or(false);
                sp.visible = btk::core::json_bool(part, "visible").value_or(true);
                if (yyjson_val* ga = yyjson_obj_get(part, "groups"); ga && yyjson_is_arr(ga)) {
                    std::size_t gi = 0, gn = 0;
                    yyjson_val* gv = nullptr;
                    yyjson_arr_foreach(ga, gi, gn, gv) {
                        if (yyjson_is_str(gv)) sp.groups.emplace_back(yyjson_get_str(gv), yyjson_get_len(gv));
                    }
                }
                if (yyjson_val* fb = yyjson_obj_get(part, "fallback_boxes"); fb && yyjson_is_arr(fb)) {
                    std::size_t bi = 0, bn = 0;
                    yyjson_val* bv = nullptr;
                    yyjson_arr_foreach(fb, bi, bn, bv) {
                        if (yyjson_is_arr(bv) && yyjson_arr_size(bv) == 6) {
                            sp.fallback_boxes.push_back(btk::core::Box{
                                yyjson_get_num(yyjson_arr_get(bv, 0)),
                                yyjson_get_num(yyjson_arr_get(bv, 1)),
                                yyjson_get_num(yyjson_arr_get(bv, 2)),
                                yyjson_get_num(yyjson_arr_get(bv, 3)),
                                yyjson_get_num(yyjson_arr_get(bv, 4)),
                                yyjson_get_num(yyjson_arr_get(bv, 5)),
                            });
                        }
                    }
                }
                specs.push_back(std::move(sp));
            }
            if (!specs.empty()) out[std::string(*kind)] = std::move(specs);
        }
    } catch (...) {
    }
    return out;
}

std::vector<std::string> scan_obj_materials(const std::filesystem::path& obj_path) {
    std::vector<std::string> out;
    std::ifstream in(obj_path, std::ios::binary);
    if (!in) return out;
    std::set<std::string> seen;
    std::string line;
    while (std::getline(in, line)) {
        if (line.rfind("usemtl ", 0) == 0) {
            std::string m = line.substr(7);
            while (!m.empty() && (m.back() == '\r' || m.back() == '\n' || m.back() == ' ')) m.pop_back();
            if (!m.empty() && seen.insert(m).second) out.push_back(std::move(m));
        }
    }
    return out;
}

void prune_unused_floor_materials_doc(
    yyjson_mut_val* root,
    const std::filesystem::path& out_dir,
    const std::set<std::string>& floor_materials) {
    std::set<std::string> used;
    std::set<std::string> scanned;
    yyjson_mut_val* scenes = yyjson_mut_obj_get(root, "scenes");
    if (!scenes || !yyjson_mut_is_arr(scenes)) return;
    std::size_t si = 0, sm = 0;
    yyjson_mut_val* scene = nullptr;
    yyjson_mut_arr_foreach(scenes, si, sm, scene) {
        yyjson_mut_val* objects = yyjson_mut_obj_get(scene, "objects");
        if (!objects || !yyjson_mut_is_arr(objects)) continue;
        std::size_t oi = 0, om = 0;
        yyjson_mut_val* obj = nullptr;
        yyjson_mut_arr_foreach(objects, oi, om, obj) {
            yyjson_mut_val* mesh = yyjson_mut_obj_get(obj, "mesh");
            if (!mesh || !yyjson_mut_is_obj(mesh)) continue;
            yyjson_mut_val* mobj = yyjson_mut_obj_get(mesh, "obj");
            if (!mobj || !yyjson_mut_is_str(mobj)) continue;
            const std::string rel(yyjson_mut_get_str(mobj), yyjson_mut_get_len(mobj));
            if (rel.empty() || !scanned.insert(rel).second) continue;
            std::filesystem::path p(rel);
            if (!p.is_absolute()) p = out_dir / p;
            std::ifstream in(p, std::ios::binary);
            if (!in) continue;
            std::string cur_mat;
            std::string line;
            while (std::getline(in, line)) {
                if (line.rfind("usemtl ", 0) == 0) {
                    cur_mat = line.substr(7);
                    while (!cur_mat.empty() &&
                           (cur_mat.back() == '\r' || cur_mat.back() == '\n' || cur_mat.back() == ' ')) {
                        cur_mat.pop_back();
                    }
                } else if (line.rfind("f ", 0) == 0 && !cur_mat.empty()) {
                    used.insert(cur_mat);
                }
            }
        }
    }

    yyjson_mut_val* mats = yyjson_mut_obj_get(root, "materials");
    if (!mats || !yyjson_mut_is_arr(mats)) return;
    std::vector<yyjson_mut_val*> kept;
    std::size_t mi = 0, mm = 0;
    yyjson_mut_val* mv = nullptr;
    yyjson_mut_arr_foreach(mats, mi, mm, mv) {
        yyjson_mut_val* nm = yyjson_mut_obj_get(mv, "name");
        const std::string mname = (nm && yyjson_mut_is_str(nm))
            ? std::string(yyjson_mut_get_str(nm), yyjson_mut_get_len(nm))
            : std::string{};
        if (!floor_materials.contains(mname) || used.contains(mname)) {
            kept.push_back(mv);
        }
    }
    yyjson_mut_arr_clear(mats);
    for (auto* k : kept) yyjson_mut_arr_append(mats, k);
}

struct NativeBindings {
    std::map<std::string, std::vector<std::string>> stoppers;
    std::map<std::size_t, std::string> boxes;
    std::map<std::string, std::string> free_balls;
    std::map<std::string, std::vector<std::string>> checkpoints;
    std::map<std::string, std::vector<std::string>> latches;
};

using LinkAdjMap = std::map<std::pair<std::string, std::string>, std::pair<std::string, const LinkSpec*>>;

LinkAdjMap build_board_adjacency(const BoardSpec& board, const RoomCatalog& cat) {
    LinkAdjMap adj;
    for (const auto& lk : board.links) {
        const auto& spec = cat.require_link(lk.kind);
        adj[{lk.u, lk.direction}] = {lk.v, &lk};
        if (!spec.directed) {
            adj[{lk.v, opp_dir(lk.direction)}] = {lk.u, &lk};
        }
    }
    return adj;
}

std::string derive_board_semantics_json_impl(
    const BoardSpec& board,
    bool pretty,
    const NativeBindings* bindings) {
    const auto& cat = RoomCatalog::instance();
    const auto& geom = cat.geometry();
    const std::vector<std::string> default_push_balls = geom.default_push_balls.empty()
        ? std::vector<std::string>{"Wood", "Stone"}
        : geom.default_push_balls;

    LinkAdjMap adj;
    std::map<std::pair<std::string, std::string>, std::string> pair_direction;
    for (const auto& lk : board.links) {
        const auto& spec = cat.require_link(lk.kind);
        adj[{lk.u, lk.direction}] = {lk.v, &lk};
        pair_direction[{lk.u, lk.v}] = lk.direction;
        if (!spec.directed) {
            const std::string opp = opp_dir(lk.direction);
            adj[{lk.v, opp}] = {lk.u, &lk};
            pair_direction[{lk.v, lk.u}] = opp;
        }
    }

    auto stopper_eid = [](const std::string& tid, const std::string& sd) {
        return "board/stopper/" + tid + "/" + sd;
    };

    auto blocking_stoppers = [&](const std::string& mid, const std::string& target,
                                 std::optional<std::string_view> dir) {
        std::vector<std::string> out;
        std::string resolved_dir;
        if (dir.has_value()) {
            resolved_dir = std::string(*dir);
        } else {
            auto pdit = pair_direction.find({mid, target});
            if (pdit == pair_direction.end()) return out;
            resolved_dir = pdit->second;
        }
        const auto& tm = board.tiles.at(mid);
        const auto& tt = board.tiles.at(target);
        if (tm.stopper_sides.contains(resolved_dir)) {
            out.push_back(stopper_eid(mid, resolved_dir));
        }
        const std::string opp = opp_dir(resolved_dir);
        if (tt.stopper_sides.contains(opp)) {
            out.push_back(stopper_eid(target, opp));
        }
        std::sort(out.begin(), out.end());
        out.erase(std::unique(out.begin(), out.end()), out.end());
        return out;
    };

    std::vector<PushRule> box_pushes, blocked_box_pushes, fb_pushes, blocked_fb_pushes;
    auto classify_manual = [&](const std::vector<PushRule>& src,
                               std::vector<PushRule>& legal,
                               std::vector<PushRule>& blocked) {
        for (const auto& rule : src) {
            if (!board.tiles.contains(rule.pusher_room) ||
                !board.tiles.contains(rule.from_room) ||
                !board.tiles.contains(rule.to_room)) {
                continue;
            }
            PushRule copy = rule;
            if (copy.push_balls.empty()) copy.push_balls = default_push_balls;
            copy.blocked_by = blocking_stoppers(rule.from_room, rule.to_room, std::nullopt);
            if (copy.blocked_by.empty()) legal.push_back(std::move(copy));
            else blocked.push_back(std::move(copy));
        }
    };
    classify_manual(board.manual_box_pushes, box_pushes, blocked_box_pushes);
    classify_manual(board.free_ball_pushes, fb_pushes, blocked_fb_pushes);

    std::set<std::tuple<std::string, std::string, std::string>> seen_box;
    for (const auto& r : box_pushes) seen_box.insert({r.pusher_room, r.from_room, r.to_room});
    std::set<std::tuple<std::string, std::string, std::string, std::optional<std::string>, std::optional<std::string>>> seen_fb;
    for (const auto& r : fb_pushes) {
        seen_fb.insert({r.pusher_room, r.from_room, r.to_room, r.requires_latch, r.requires_pit});
    }

    for (const auto& [mid, _] : board.tiles) {
        for (const char* d : {"+x", "-x", "+z", "-z"}) {
            auto pit = adj.find({mid, opp_dir(d)});
            auto nit = adj.find({mid, d});
            if (pit == adj.end() || nit == adj.end()) continue;
            const auto& [pusher, prev_lk] = pit->second;
            const auto& [target, next_lk] = nit->second;
            const auto& prev_spec = cat.require_link(prev_lk->kind);
            const auto& next_spec = cat.require_link(next_lk->kind);
            const auto blk = blocking_stoppers(mid, target, std::string_view(d));

            if (prev_spec.is_open_passage && next_lk->kind == "open") {
                PushRule pr{pusher, mid, target, default_push_balls, std::nullopt, std::nullopt, true, blk};
                if (!blk.empty()) {
                    blocked_box_pushes.push_back(std::move(pr));
                } else if (seen_box.insert({pusher, mid, target}).second) {
                    box_pushes.push_back(std::move(pr));
                }
            }
            if (prev_spec.free_ball_passable && next_spec.free_ball_passable) {
                if (prev_lk->kind == "box_pit" && next_lk->kind == "box_pit" && prev_lk->pit_id != next_lk->pit_id) {
                    continue;
                }
                if (prev_spec.is_latch_bridge && next_spec.is_latch_bridge && prev_lk->latch_id != next_lk->latch_id) {
                    continue;
                }
                std::optional<std::string> req_pit;
                if (next_lk->kind == "box_pit") req_pit = next_lk->pit_id;
                else if (prev_lk->kind == "box_pit") req_pit = prev_lk->pit_id;
                std::optional<std::string> req_latch;
                if (next_spec.is_latch_bridge) req_latch = next_lk->latch_id;
                else if (prev_spec.is_latch_bridge) req_latch = prev_lk->latch_id;

                PushRule pr{pusher, mid, target, default_push_balls, req_latch, req_pit, true, blk};
                if (!blk.empty()) {
                    blocked_fb_pushes.push_back(std::move(pr));
                } else if (seen_fb.insert({pusher, mid, target, req_latch, req_pit}).second) {
                    fb_pushes.push_back(std::move(pr));
                }
            }
        }
    }
    for (const auto& ch : board.chutes) {
        if (!board.tiles.contains(ch.pusher_tile) ||
            !board.tiles.contains(ch.box_tile) ||
            !board.tiles.contains(ch.landing_tile)) {
            continue;
        }
        PushRule pr{ch.pusher_tile, ch.box_tile, ch.landing_tile, {"Wood", "Stone"}, std::nullopt, std::nullopt, false, {}};
        if (ch.kind == "ball") fb_pushes.push_back(std::move(pr));
        else box_pushes.push_back(std::move(pr));
    }

    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_int(doc.get(), root, "schema_version", 1);
    yyjson_mut_obj_add_str(doc.get(), root, "kind", "room_board");
    yyjson_mut_obj_add_strcpy(doc.get(), root, "name", board.name.c_str());
    if (board.start_tile) yyjson_mut_obj_add_strcpy(doc.get(), root, "start_tile", board.start_tile->c_str());
    else yyjson_mut_obj_add_null(doc.get(), root, "start_tile");
    if (board.goal_tile) yyjson_mut_obj_add_strcpy(doc.get(), root, "goal_tile", board.goal_tile->c_str());
    else yyjson_mut_obj_add_null(doc.get(), root, "goal_tile");
    yyjson_mut_obj_add_strcpy(doc.get(), root, "start_ball", board.start_ball.c_str());

    auto add_str_arr = [&](yyjson_mut_val* obj, const char* k, const std::vector<std::string>& vs) {
        yyjson_mut_val* a = yyjson_mut_arr(doc.get());
        for (const auto& s : vs) yyjson_mut_arr_add_strcpy(doc.get(), a, s.c_str());
        yyjson_mut_obj_add_val(doc.get(), obj, k, a);
    };
    const auto& gc = btk::game::catalog();
    add_str_arr(root, "goal_allowed_balls", gc.finish_allowed_balls);
    add_str_arr(root, "goal_forbidden_balls", gc.finish_forbidden_balls);
    add_str_arr(root, "goal_preferred_balls", gc.finish_preferred_balls);

    // tiles & stoppers
    yyjson_mut_val* tarr = yyjson_mut_arr(doc.get());
    yyjson_mut_val* sarr = yyjson_mut_arr(doc.get());
    for (const auto& [tid, t] : board.tiles) {
        yyjson_mut_val* to = yyjson_mut_obj(doc.get());
        const std::string eid = "board/tile/" + tid;
        yyjson_mut_obj_add_strcpy(doc.get(), to, "entity_id", eid.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), to, "id", tid.c_str());
        yyjson_mut_val* c = yyjson_mut_arr(doc.get());
        yyjson_mut_arr_add_real(doc.get(), c, t.cx);
        yyjson_mut_arr_add_real(doc.get(), c, t.cy);
        yyjson_mut_arr_add_real(doc.get(), c, t.cz);
        yyjson_mut_obj_add_val(doc.get(), to, "center", c);
        yyjson_mut_obj_add_real(doc.get(), to, "size", t.size);
        yyjson_mut_obj_add_int(doc.get(), to, "deck", t.deck);
        yyjson_mut_obj_add_int(doc.get(), to, "sector", t.sector);
        if (t.trafo) yyjson_mut_obj_add_strcpy(doc.get(), to, "trafo", t.trafo->c_str());
        else yyjson_mut_obj_add_null(doc.get(), to, "trafo");
        yyjson_mut_obj_add_bool(doc.get(), to, "can_fall", t.can_fall);
        add_str_arr(to, "open_sides", {t.open_sides.begin(), t.open_sides.end()});
        add_str_arr(to, "lintel_sides", {t.lintel_sides.begin(), t.lintel_sides.end()});
        add_str_arr(to, "stopper_sides", {t.stopper_sides.begin(), t.stopper_sides.end()});
        yyjson_mut_obj_add_strcpy(doc.get(), to, "note", t.note.c_str());
        yyjson_mut_arr_append(tarr, to);

        for (const auto& sd : t.stopper_sides) {
            yyjson_mut_val* so = yyjson_mut_obj(doc.get());
            const std::string seid = stopper_eid(tid, sd);
            yyjson_mut_obj_add_strcpy(doc.get(), so, "entity_id", seid.c_str());
            yyjson_mut_obj_add_strcpy(doc.get(), so, "tile", tid.c_str());
            yyjson_mut_obj_add_strcpy(doc.get(), so, "side", sd.c_str());
            yyjson_mut_obj_add_int(doc.get(), so, "sector", t.sector);
            std::vector<std::string> nobs;
            if (bindings) {
                if (auto sit = bindings->stoppers.find(seid); sit != bindings->stoppers.end()) {
                    nobs = sit->second;
                    std::sort(nobs.begin(), nobs.end());
                    nobs.erase(std::unique(nobs.begin(), nobs.end()), nobs.end());
                }
            }
            add_str_arr(so, "native_objects", nobs);
            yyjson_mut_arr_append(sarr, so);
        }
    }
    yyjson_mut_obj_add_val(doc.get(), root, "tiles", tarr);

    // edges & pits
    yyjson_mut_val* earr = yyjson_mut_arr(doc.get());
    std::map<std::string, yyjson_mut_val*> pits_map;
    std::vector<std::string> pit_order;
    for (const auto& lk : board.links) {
        const auto& spec = cat.require_link(lk.kind);
        yyjson_mut_val* eo = yyjson_mut_obj(doc.get());
        const std::string eid = "board/link/" + lk.u + "/" + lk.direction + "/" + lk.v;
        yyjson_mut_obj_add_strcpy(doc.get(), eo, "entity_id", eid.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), eo, "u", lk.u.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), eo, "v", lk.v.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), eo, "direction", lk.direction.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), eo, "raw_kind", lk.kind.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), eo, "kind", spec.edge_kind.c_str());
        yyjson_mut_obj_add_bool(doc.get(), eo, "directed", spec.directed);
        if (lk.latch_id) yyjson_mut_obj_add_strcpy(doc.get(), eo, "latch_id", lk.latch_id->c_str());
        else yyjson_mut_obj_add_null(doc.get(), eo, "latch_id");
        if (lk.pit_id) yyjson_mut_obj_add_strcpy(doc.get(), eo, "pit_id", lk.pit_id->c_str());
        else yyjson_mut_obj_add_null(doc.get(), eo, "pit_id");
        if (lk.blocked_by_box_at) yyjson_mut_obj_add_strcpy(doc.get(), eo, "blocked_by_box_at", lk.blocked_by_box_at->c_str());
        else yyjson_mut_obj_add_null(doc.get(), eo, "blocked_by_box_at");
        yyjson_mut_obj_add_bool(doc.get(), eo, "box_passable", spec.box_passable);
        yyjson_mut_obj_add_bool(doc.get(), eo, "free_ball_passable", spec.free_ball_passable);
        yyjson_mut_obj_add_int(doc.get(), eo, "sector", lk.sector);
        std::vector<std::string> nobs;
        if (bindings && lk.latch_id) {
            if (auto lit = bindings->latches.find(*lk.latch_id); lit != bindings->latches.end()) {
                nobs = lit->second;
                std::sort(nobs.begin(), nobs.end());
                nobs.erase(std::unique(nobs.begin(), nobs.end()), nobs.end());
            }
        }
        add_str_arr(eo, "native_objects", nobs);
        yyjson_mut_obj_add_strcpy(doc.get(), eo, "note", lk.note.c_str());
        yyjson_mut_arr_append(earr, eo);

        if (lk.kind == "box_pit") {
            const std::string pid = lk.pit_id.value_or(lk.u);
            yyjson_mut_val* po = yyjson_mut_obj(doc.get());
            const std::string peid = "board/pit/" + pid;
            yyjson_mut_obj_add_strcpy(doc.get(), po, "entity_id", peid.c_str());
            yyjson_mut_obj_add_strcpy(doc.get(), po, "id", pid.c_str());
            yyjson_mut_obj_add_int(doc.get(), po, "capacity", lk.pit_capacity);
            yyjson_mut_val* entries = yyjson_mut_arr(doc.get());
            auto add_entry = [&](const std::string& a, const std::string& b) {
                yyjson_mut_val* pair = yyjson_mut_arr(doc.get());
                yyjson_mut_arr_add_strcpy(doc.get(), pair, a.c_str());
                yyjson_mut_arr_add_strcpy(doc.get(), pair, b.c_str());
                yyjson_mut_arr_append(entries, pair);
            };
            const std::string opp = opp_dir(lk.direction);
            if (auto bu = adj.find({lk.u, opp}); bu != adj.end()) {
                if (cat.require_link(bu->second.second->kind).is_open_passage &&
                    !board.tiles.at(lk.u).stopper_sides.contains(lk.direction)) {
                    add_entry(bu->second.first, lk.u);
                }
            }
            if (auto bv = adj.find({lk.v, lk.direction}); bv != adj.end()) {
                if (cat.require_link(bv->second.second->kind).is_open_passage &&
                    !board.tiles.at(lk.v).stopper_sides.contains(opp)) {
                    add_entry(bv->second.first, lk.v);
                }
            }
            yyjson_mut_obj_add_val(doc.get(), po, "entries", entries);
            add_str_arr(po, "push_balls", default_push_balls);
            if (!pits_map.contains(pid)) pit_order.push_back(pid);
            pits_map[pid] = po;
        }
    }
    yyjson_mut_obj_add_val(doc.get(), root, "edges", earr);
    yyjson_mut_obj_add_val(doc.get(), root, "stoppers", sarr);

    // boxes
    yyjson_mut_val* barr = yyjson_mut_arr(doc.get());
    for (std::size_t i = 0; i < board.box_starts.size(); ++i) {
        const auto& tid = board.box_starts[i];
        if (!board.tiles.contains(tid)) continue;
        yyjson_mut_val* bo = yyjson_mut_obj(doc.get());
        char idb[32];
        std::snprintf(idb, sizeof(idb), "board/box/%02zu", i + 1);
        yyjson_mut_obj_add_strcpy(doc.get(), bo, "entity_id", idb);
        yyjson_mut_obj_add_strcpy(doc.get(), bo, "start_tile", tid.c_str());
        yyjson_mut_obj_add_int(doc.get(), bo, "sector", board.tiles.at(tid).sector);
        if (bindings && bindings->boxes.contains(i)) {
            yyjson_mut_obj_add_strcpy(doc.get(), bo, "native_object", bindings->boxes.at(i).c_str());
        } else {
            yyjson_mut_obj_add_null(doc.get(), bo, "native_object");
        }
        yyjson_mut_arr_append(barr, bo);
    }
    yyjson_mut_obj_add_val(doc.get(), root, "boxes", barr);

    // free_balls
    yyjson_mut_val* fbarr = yyjson_mut_arr(doc.get());
    for (const auto& fb : board.free_balls) {
        if (!board.tiles.contains(fb.start_room)) continue;
        yyjson_mut_val* fbo = yyjson_mut_obj(doc.get());
        const std::string feid = "board/free_ball/" + fb.id;
        yyjson_mut_obj_add_strcpy(doc.get(), fbo, "entity_id", feid.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), fbo, "id", fb.id.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), fbo, "kind", fb.kind.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), fbo, "start_room", fb.start_room.c_str());
        yyjson_mut_obj_add_int(doc.get(), fbo, "sector", board.tiles.at(fb.start_room).sector);
        if (bindings && bindings->free_balls.contains(fb.id)) {
            yyjson_mut_obj_add_strcpy(doc.get(), fbo, "native_object", bindings->free_balls.at(fb.id).c_str());
        } else {
            yyjson_mut_obj_add_null(doc.get(), fbo, "native_object");
        }
        yyjson_mut_arr_append(fbarr, fbo);
    }
    yyjson_mut_obj_add_val(doc.get(), root, "free_balls", fbarr);

    // pits
    yyjson_mut_val* parr = yyjson_mut_arr(doc.get());
    for (const auto& pid : pit_order) yyjson_mut_arr_append(parr, pits_map[pid]);
    yyjson_mut_obj_add_val(doc.get(), root, "pits", parr);

    // switches
    yyjson_mut_val* swarr = yyjson_mut_arr(doc.get());
    for (const auto& sw : board.switches) {
        if (!board.tiles.contains(sw.room)) continue;
        if (sw.free_ball_room && !board.tiles.contains(*sw.free_ball_room)) continue;
        yyjson_mut_val* swo = yyjson_mut_obj(doc.get());
        const std::string sweid = "board/switch/" + sw.id;
        yyjson_mut_obj_add_strcpy(doc.get(), swo, "entity_id", sweid.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), swo, "id", sw.id.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), swo, "latch_id", sw.latch_id.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), swo, "room", sw.room.c_str());
        add_str_arr(swo, "player_balls", sw.player_balls);
        if (sw.requires_latch) yyjson_mut_obj_add_strcpy(doc.get(), swo, "requires_latch", sw.requires_latch->c_str());
        if (sw.requires_pit) yyjson_mut_obj_add_strcpy(doc.get(), swo, "requires_pit", sw.requires_pit->c_str());
        if (sw.needs_free_ball_kind) yyjson_mut_obj_add_strcpy(doc.get(), swo, "needs_free_ball_kind", sw.needs_free_ball_kind->c_str());
        else yyjson_mut_obj_add_null(doc.get(), swo, "needs_free_ball_kind");
        if (sw.free_ball_room) yyjson_mut_obj_add_strcpy(doc.get(), swo, "free_ball_room", sw.free_ball_room->c_str());
        else yyjson_mut_obj_add_null(doc.get(), swo, "free_ball_room");
        yyjson_mut_obj_add_int(doc.get(), swo, "sector", board.tiles.at(sw.room).sector);
        yyjson_mut_arr_append(swarr, swo);
    }
    yyjson_mut_obj_add_val(doc.get(), root, "switches", swarr);

    // checkpoints sorted by sector_before
    std::vector<CheckpointSpec> sorted_cps = board.checkpoints;
    std::stable_sort(sorted_cps.begin(), sorted_cps.end(),
                     [](const CheckpointSpec& a, const CheckpointSpec& b) {
                         return a.sector_before < b.sector_before;
                     });
    yyjson_mut_val* cparr = yyjson_mut_arr(doc.get());
    for (std::size_t i = 0; i < sorted_cps.size(); ++i) {
        const auto& cp = sorted_cps[i];
        yyjson_mut_val* co = yyjson_mut_obj(doc.get());
        const std::string cid = "board/checkpoint/" + std::to_string(i + 1);
        yyjson_mut_obj_add_strcpy(doc.get(), co, "entity_id", cid.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), co, "tile", cp.tile_id.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), co, "direction", cp.direction.c_str());
        yyjson_mut_obj_add_int(doc.get(), co, "sector_before", cp.sector_before);
        yyjson_mut_obj_add_int(doc.get(), co, "sector_after", cp.sector_after);
        std::vector<std::string> nobs;
        if (bindings) {
            if (auto cit = bindings->checkpoints.find(cp.tile_id); cit != bindings->checkpoints.end()) {
                nobs = cit->second;
                std::sort(nobs.begin(), nobs.end());
                nobs.erase(std::unique(nobs.begin(), nobs.end()), nobs.end());
            }
        }
        add_str_arr(co, "native_objects", nobs);
        yyjson_mut_arr_append(cparr, co);
    }
    yyjson_mut_obj_add_val(doc.get(), root, "checkpoints", cparr);

    auto emit_pushes = [&](const char* key, const std::vector<PushRule>& list, bool with_blk) {
        yyjson_mut_val* arr = yyjson_mut_arr(doc.get());
        for (const auto& pr : list) {
            yyjson_mut_val* po = yyjson_mut_obj(doc.get());
            yyjson_mut_obj_add_strcpy(doc.get(), po, "pusher_room", pr.pusher_room.c_str());
            yyjson_mut_obj_add_strcpy(doc.get(), po, "from_room", pr.from_room.c_str());
            yyjson_mut_obj_add_strcpy(doc.get(), po, "to_room", pr.to_room.c_str());
            add_str_arr(po, "push_balls", pr.push_balls);
            if (pr.requires_latch) yyjson_mut_obj_add_strcpy(doc.get(), po, "requires_latch", pr.requires_latch->c_str());
            else yyjson_mut_obj_add_null(doc.get(), po, "requires_latch");
            if (pr.requires_pit) yyjson_mut_obj_add_strcpy(doc.get(), po, "requires_pit", pr.requires_pit->c_str());
            else yyjson_mut_obj_add_null(doc.get(), po, "requires_pit");
            yyjson_mut_obj_add_bool(doc.get(), po, "player_follows", pr.player_follows);
            if (!pr.clear_rooms.empty()) add_str_arr(po, "clear_rooms", pr.clear_rooms);
            if (with_blk) add_str_arr(po, "blocked_by", pr.blocked_by);
            yyjson_mut_arr_append(arr, po);
        }
        yyjson_mut_obj_add_val(doc.get(), root, key, arr);
    };
    emit_pushes("box_pushes", box_pushes, false);
    emit_pushes("blocked_box_pushes", blocked_box_pushes, true);
    emit_pushes("free_ball_pushes", fb_pushes, false);
    emit_pushes("blocked_free_ball_pushes", blocked_fb_pushes, true);

    yyjson_mut_val* ch_arr = yyjson_mut_arr(doc.get());
    for (const auto& ch : board.chutes) {
        yyjson_mut_val* co = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_strcpy(doc.get(), co, "pusher_tile", ch.pusher_tile.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), co, "box_tile", ch.box_tile.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), co, "landing_tile", ch.landing_tile.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), co, "direction", ch.direction.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), co, "kind", ch.kind.c_str());
        yyjson_mut_obj_add_int(doc.get(), co, "sector", ch.sector);
        yyjson_mut_arr_append(ch_arr, co);
    }
    yyjson_mut_obj_add_val(doc.get(), root, "chutes", ch_arr);
    add_str_arr(root, "extra_points", board.extra_points);
    add_str_arr(root, "extra_lives", board.extra_lives);

    return doc.dump(pretty ? YYJSON_WRITE_PRETTY : 0);
}

std::set<std::string> flush_open_sides_of(
    const TileNode& tile,
    const std::map<std::string, TileNode>& tiles,
    const LinkAdjMap& adj) {
    std::set<std::string> flush;
    for (const char* dname : {"+x", "-x", "+z", "-z"}) {
        if (!tile.open_sides.contains(dname)) continue;
        auto it = adj.find({tile.id, dname});
        if (it == adj.end()) continue;
        const auto& [nb_id, lk] = it->second;
        if (lk->kind != "open" && lk->kind != "lintel") continue;
        auto nit = tiles.find(nb_id);
        if (nit == tiles.end()) continue;
        const auto& nb = nit->second;
        if (nb.native_pad.has_value() || std::abs(nb.cy - tile.cy) > 1e-3) continue;
        const auto [dx, dz] = dir_vec(dname);
        const double u_ext = tile_half_extent(tile);
        const double v_ext = tile_half_extent(nb);
        const double gap = ((nb.cx - dx * v_ext) - (tile.cx + dx * u_ext)) * dx +
                           ((nb.cz - dz * v_ext) - (tile.cz + dz * u_ext)) * dz;
        if (gap <= 0.05) flush.insert(dname);
    }
    return flush;
}

} // namespace

TileNode& BoardSpec::add_tile(TileNode tile) {
    const std::string id = tile.id;
    if (tiles.contains(id)) {
        throw std::invalid_argument("duplicate tile id: " + id);
    }
    auto [it, _] = tiles.emplace(id, std::move(tile));
    return it->second;
}

void BoardSpec::connect(LinkSpec link) {
    const auto& spec = RoomCatalog::instance().require_link(link.kind);
    auto uit = tiles.find(link.u);
    auto vit = tiles.find(link.v);
    if (uit == tiles.end() || vit == tiles.end()) {
        throw std::invalid_argument("link references unknown tile: " + link.u + " -> " + link.v);
    }
    auto& tu = uit->second;
    auto& tv = vit->second;
    if (link.sector <= 0) link.sector = tu.sector;

    const std::string opp = opp_dir(link.direction);
    if (spec.opens_u) tu.open_sides.insert(link.direction);
    if (spec.opens_v) tv.open_sides.insert(opp);
    if (spec.adds_lintel) {
        tu.lintel_sides.insert(link.direction);
        tv.lintel_sides.insert(opp);
    }
    if (spec.creates_fan_hole) tu.has_fan_hole = true;
    if (spec.sets_can_fall) {
        tu.can_fall = true;
        tv.can_fall = true;
    }
    if (link.kind == "switch_bridge" && link.switch_room.has_value()) {
        if (auto sit = tiles.find(*link.switch_room); sit != tiles.end()) {
            const auto [dx, dz] = dir_vec(link.direction);
            const double sign = (link.switch_side == "right") ? 1.0 : -1.0;
            const double ox = sign * dz;
            const double oz = sign * (-dx);
            sit->second.open_sides.insert(opp_dir(dir_name_of(ox, oz)));
        }
        if (link.latch_id.has_value() && !link.latch_id->empty()) {
            const bool exists = std::any_of(switches.begin(), switches.end(), [&](const SwitchSpec& sw) {
                return sw.latch_id == *link.latch_id;
            });
            if (!exists) {
                SwitchSpec sw;
                sw.id = "sw_" + *link.latch_id;
                sw.latch_id = *link.latch_id;
                sw.room = *link.switch_room;
                sw.player_balls = link.switch_player_balls.empty()
                    ? std::vector<std::string>{"Wood", "Stone"}
                    : link.switch_player_balls;
                switches.push_back(std::move(sw));
            }
        }
    }
    links.push_back(std::move(link));
}

void BoardSpec::add_chute(ChuteSpec chute) {
    auto bit = tiles.find(chute.box_tile);
    if (bit == tiles.end()) throw std::invalid_argument("chute references unknown box_tile: " + chute.box_tile);
    if (chute.sector <= 0) chute.sector = bit->second.sector;
    bit->second.open_sides.insert(chute.direction);
    bit->second.is_chute_pad = true;
    bit->second.can_fall = true;
    chutes.push_back(std::move(chute));
}

TileNode& BoardSpec::add_checkpoint(
    std::string id, double cx, double cy, double cz,
    std::string direction, int sector_before, int sector_after) {
    TileNode t;
    t.id = id;
    t.cx = cx; t.cy = cy; t.cz = cz;
    t.size = 9.84;
    t.deck = 0;
    t.sector = sector_after;
    t.native_pad = "Floor_Checkpoint";
    t.checkpoint_dir = direction;
    checkpoints.push_back(CheckpointSpec{id, direction, sector_before, sector_after});
    return add_tile(std::move(t));
}

BoardSpec parse_board_spec(yyjson_val* root) {
    if (!root || !yyjson_is_obj(root)) {
        throw std::invalid_argument("board spec must be a JSON object");
    }
    BoardSpec b;
    b.name = std::string(btk::core::json_str(root, "name").value_or("RoomLevel"));
    b.start_ball = std::string(btk::core::json_str(root, "start_ball").value_or("Wood"));
    if (auto st = btk::core::json_str(root, "start_tile")) b.start_tile = std::string(*st);
    b.start_dir = std::string(btk::core::json_str(root, "start_dir").value_or("+x"));
    if (auto gt = btk::core::json_str(root, "goal_tile")) b.goal_tile = std::string(*gt);
    b.goal_dir = std::string(btk::core::json_str(root, "goal_dir").value_or("+x"));
    b.waive_checkpoint = btk::core::json_bool(root, "waive_checkpoint").value_or(false);

    auto read_str_vec = [](yyjson_val* arr) {
        std::vector<std::string> out;
        if (!arr || !yyjson_is_arr(arr)) return out;
        std::size_t si = 0, sm = 0;
        yyjson_val* sv = nullptr;
        yyjson_arr_foreach(arr, si, sm, sv) {
            if (yyjson_is_str(sv)) out.emplace_back(yyjson_get_str(sv), yyjson_get_len(sv));
        }
        return out;
    };

    if (yyjson_val* tiles = yyjson_obj_get(root, "tiles"); tiles && yyjson_is_arr(tiles)) {
        std::size_t i = 0, m = 0;
        yyjson_val* tv = nullptr;
        yyjson_arr_foreach(tiles, i, m, tv) {
            TileNode t;
            t.id = std::string(btk::core::json_str(tv, "id").value_or("t_" + std::to_string(i)));
            if (yyjson_val* c = yyjson_obj_get(tv, "center"); c && yyjson_is_arr(c) && yyjson_arr_size(c) >= 3) {
                t.cx = yyjson_get_num(yyjson_arr_get(c, 0));
                t.cy = yyjson_get_num(yyjson_arr_get(c, 1));
                t.cz = yyjson_get_num(yyjson_arr_get(c, 2));
            } else {
                t.cx = btk::core::json_num(tv, "cx").value_or(0.0);
                t.cy = btk::core::json_num(tv, "cy").value_or(0.0);
                t.cz = btk::core::json_num(tv, "cz").value_or(0.0);
            }
            t.size = btk::core::json_num(tv, "size").value_or(kRoomTile);
            t.deck = static_cast<int>(btk::core::json_int(tv, "deck").value_or(0));
            t.sector = static_cast<int>(btk::core::json_int(tv, "sector").value_or(1));
            if (auto tr = btk::core::json_str(tv, "trafo")) t.trafo = std::string(*tr);
            t.top_mat = std::string(btk::core::json_str(tv, "top_mat").value_or("Floor_Top_Boderless"));
            t.has_fan_hole = btk::core::json_bool(tv, "has_fan_hole").value_or(false);
            t.is_chute_pad = btk::core::json_bool(tv, "is_chute_pad").value_or(false);
            t.can_fall = btk::core::json_bool(tv, "can_fall").value_or(false);
            t.no_walls = btk::core::json_bool(tv, "no_walls").value_or(false);
            t.bevel_entrances = btk::core::json_bool(tv, "bevel_entrances").value_or(false);
            if (auto gw = btk::core::json_num(tv, "guide_width")) t.guide_width = *gw;
            if (auto np = btk::core::json_str(tv, "native_pad")) t.native_pad = std::string(*np);
            if (auto cd = btk::core::json_str(tv, "checkpoint_dir")) t.checkpoint_dir = std::string(*cd);
            if (auto nt = btk::core::json_str(tv, "note")) t.note = std::string(*nt);
            auto read_set = [&](const char* k, std::set<std::string>& dst) {
                for (const auto& s : read_str_vec(yyjson_obj_get(tv, k))) dst.insert(s);
            };
            read_set("open_sides", t.open_sides);
            read_set("lintel_sides", t.lintel_sides);
            read_set("stopper_sides", t.stopper_sides);
            b.add_tile(std::move(t));
        }
    }
    if (yyjson_val* links = yyjson_obj_get(root, "links"); links && yyjson_is_arr(links)) {
        std::size_t i = 0, m = 0;
        yyjson_val* lv = nullptr;
        yyjson_arr_foreach(links, i, m, lv) {
            LinkSpec lk;
            lk.u = std::string(btk::core::json_str(lv, "u").value_or(""));
            lk.v = std::string(btk::core::json_str(lv, "v").value_or(""));
            lk.direction = std::string(btk::core::json_str(lv, "direction").value_or("+x"));
            lk.kind = std::string(btk::core::json_str(lv, "kind").value_or("open"));
            if (auto lid = btk::core::json_str(lv, "latch_id")) lk.latch_id = std::string(*lid);
            if (auto pid = btk::core::json_str(lv, "pit_id")) lk.pit_id = std::string(*pid);
            lk.pit_capacity = static_cast<int>(btk::core::json_int(lv, "pit_capacity").value_or(2));
            lk.slab_count = static_cast<int>(btk::core::json_int(lv, "slab_count").value_or(3));
            if (auto bba = btk::core::json_str(lv, "blocked_by_box_at")) lk.blocked_by_box_at = std::string(*bba);
            lk.switch_side = std::string(btk::core::json_str(lv, "switch_side").value_or("right"));
            if (auto sr = btk::core::json_str(lv, "switch_room")) lk.switch_room = std::string(*sr);
            if (yyjson_val* spb = yyjson_obj_get(lv, "switch_player_balls"); spb && yyjson_is_arr(spb)) {
                lk.switch_player_balls = read_str_vec(spb);
            }
            lk.sector = static_cast<int>(btk::core::json_int(lv, "sector").value_or(0));
            if (auto nt = btk::core::json_str(lv, "note")) lk.note = std::string(*nt);
            b.connect(std::move(lk));
        }
    }
    if (yyjson_val* chutes = yyjson_obj_get(root, "chutes"); chutes && yyjson_is_arr(chutes)) {
        std::size_t i = 0, m = 0;
        yyjson_val* cv = nullptr;
        yyjson_arr_foreach(chutes, i, m, cv) {
            ChuteSpec ch;
            ch.pusher_tile = std::string(btk::core::json_str(cv, "pusher_tile").value_or(""));
            ch.box_tile = std::string(btk::core::json_str(cv, "box_tile").value_or(""));
            ch.landing_tile = std::string(btk::core::json_str(cv, "landing_tile").value_or(""));
            ch.direction = std::string(btk::core::json_str(cv, "direction").value_or("+x"));
            ch.kind = std::string(btk::core::json_str(cv, "kind").value_or("box"));
            ch.sector = static_cast<int>(btk::core::json_int(cv, "sector").value_or(0));
            b.add_chute(std::move(ch));
        }
    }
    if (yyjson_val* cps = yyjson_obj_get(root, "checkpoints"); cps && yyjson_is_arr(cps)) {
        std::size_t i = 0, m = 0;
        yyjson_val* cv = nullptr;
        yyjson_arr_foreach(cps, i, m, cv) {
            auto tid = btk::core::json_str(cv, "tile");
            if (!tid) tid = btk::core::json_str(cv, "tile_id");
            b.checkpoints.push_back(CheckpointSpec{
                std::string(tid.value_or("")),
                std::string(btk::core::json_str(cv, "direction").value_or("+x")),
                static_cast<int>(btk::core::json_int(cv, "sector_before").value_or(1)),
                static_cast<int>(btk::core::json_int(cv, "sector_after").value_or(2)),
            });
        }
    }
    if (yyjson_val* boxes = yyjson_obj_get(root, "boxes"); boxes && yyjson_is_arr(boxes)) {
        std::size_t i = 0, m = 0;
        yyjson_val* bv = nullptr;
        yyjson_arr_foreach(boxes, i, m, bv) {
            if (yyjson_is_str(bv)) b.box_starts.emplace_back(yyjson_get_str(bv), yyjson_get_len(bv));
            else if (yyjson_is_obj(bv)) {
                auto st = btk::core::json_str(bv, "start_tile");
                if (!st) st = btk::core::json_str(bv, "tile");
                if (st) b.box_starts.emplace_back(*st);
            }
        }
    }
    if (yyjson_val* fbs = yyjson_obj_get(root, "free_balls"); fbs && yyjson_is_arr(fbs)) {
        std::size_t i = 0, m = 0;
        yyjson_val* fv = nullptr;
        yyjson_arr_foreach(fbs, i, m, fv) {
            FreeBallSpec fb;
            fb.id = std::string(btk::core::json_str(fv, "id").value_or("fb_" + std::to_string(i)));
            fb.kind = std::string(btk::core::json_str(fv, "kind").value_or("Stone"));
            auto sr = btk::core::json_str(fv, "start_room");
            if (!sr) sr = btk::core::json_str(fv, "start_tile");
            fb.start_room = std::string(sr.value_or(""));
            b.free_balls.push_back(std::move(fb));
        }
    }
    if (yyjson_val* sws = yyjson_obj_get(root, "switches"); sws && yyjson_is_arr(sws)) {
        std::size_t i = 0, m = 0;
        yyjson_val* sv = nullptr;
        yyjson_arr_foreach(sws, i, m, sv) {
            SwitchSpec sw;
            sw.id = std::string(btk::core::json_str(sv, "id").value_or("sw_" + std::to_string(i)));
            sw.latch_id = std::string(btk::core::json_str(sv, "latch_id").value_or(""));
            sw.room = std::string(btk::core::json_str(sv, "room").value_or(""));
            if (yyjson_val* pbs = yyjson_obj_get(sv, "player_balls"); pbs && yyjson_is_arr(pbs)) {
                sw.player_balls = read_str_vec(pbs);
            }
            if (auto nk = btk::core::json_str(sv, "needs_free_ball_kind")) sw.needs_free_ball_kind = std::string(*nk);
            if (auto fbr = btk::core::json_str(sv, "free_ball_room")) sw.free_ball_room = std::string(*fbr);
            if (auto v = btk::core::json_str(sv, "requires_latch")) sw.requires_latch = std::string(*v);
            if (auto v = btk::core::json_str(sv, "requires_pit")) sw.requires_pit = std::string(*v);
            auto existing = std::find_if(b.switches.begin(), b.switches.end(), [&](const SwitchSpec& prev) {
                return !sw.latch_id.empty() && prev.latch_id == sw.latch_id;
            });
            if (existing != b.switches.end()) *existing = std::move(sw);
            else b.switches.push_back(std::move(sw));
        }
    }
    auto parse_push_list = [&](const char* key, std::vector<PushRule>& dst) {
        if (yyjson_val* arr = yyjson_obj_get(root, key); arr && yyjson_is_arr(arr)) {
            std::size_t i = 0, m = 0;
            yyjson_val* pv = nullptr;
            yyjson_arr_foreach(arr, i, m, pv) {
                PushRule pr;
                pr.pusher_room = std::string(btk::core::json_str(pv, "pusher_room").value_or(""));
                pr.from_room = std::string(btk::core::json_str(pv, "from_room").value_or(""));
                pr.to_room = std::string(btk::core::json_str(pv, "to_room").value_or(""));
                if (yyjson_val* pbs = yyjson_obj_get(pv, "push_balls"); pbs && yyjson_is_arr(pbs)) {
                    pr.push_balls = read_str_vec(pbs);
                }
                if (auto rl = btk::core::json_str(pv, "requires_latch")) pr.requires_latch = std::string(*rl);
                if (auto rp = btk::core::json_str(pv, "requires_pit")) pr.requires_pit = std::string(*rp);
                pr.clear_rooms = read_str_vec(yyjson_obj_get(pv, "clear_rooms"));
                pr.player_follows = btk::core::json_bool(pv, "player_follows").value_or(true);
                dst.push_back(std::move(pr));
            }
        }
    };
    parse_push_list("manual_box_pushes", b.manual_box_pushes);
    parse_push_list("free_ball_pushes", b.free_ball_pushes);
    b.extra_points = read_str_vec(yyjson_obj_get(root, "extra_points"));
    b.extra_lives = read_str_vec(yyjson_obj_get(root, "extra_lives"));
    return b;
}

std::vector<std::string> check_board_runways(const BoardSpec& board, double max_pit_runway) {
    const auto& cat = RoomCatalog::instance();
    const auto adj = build_board_adjacency(board, cat);
    std::vector<std::string> warnings;
    for (const auto& lk : board.links) {
        if (lk.kind != "box_pit") continue;
        auto check_side = [&](const std::string& start_id, const std::string& back_dir) {
            const auto& st = board.tiles.at(start_id);
            const auto [bdx, bdz] = dir_vec(back_dir);
            const double lip_x = st.cx - bdx * (st.size * 0.5);
            const double lip_z = st.cz - bdz * (st.size * 0.5);
            std::string cur = start_id;
            std::set<std::string> visited{cur};
            while (true) {
                auto it = adj.find({cur, back_dir});
                if (it == adj.end() || !cat.require_link(it->second.second->kind).is_open_passage) break;
                if (!visited.insert(it->second.first).second) break;
                cur = it->second.first;
            }
            const auto& bt = board.tiles.at(cur);
            const double inset = bt.open_sides.contains(back_dir) ? 0.0 : tile_wall_t(bt);
            const double back_dist = bt.size * 0.5 - inset - 2.0;
            const double bx = bt.cx + bdx * back_dist;
            const double bz = bt.cz + bdz * back_dist;
            const double runway = std::abs((lip_x - bx) * bdx + (lip_z - bz) * bdz);
            if (runway > max_pit_runway) {
                warnings.push_back(
                    "JUMP-CHEESE RISK: box_pit " + lk.pit_id.value_or(lk.u) +
                    " side " + start_id + " has straight runway=" +
                    std::to_string(runway) + " > " + std::to_string(max_pit_runway) +
                    " (back tile=" + cur + "); add a 90-degree turn or wall!");
            }
        };
        check_side(lk.u, opp_dir(lk.direction));
        check_side(lk.v, lk.direction);
    }
    return warnings;
}

std::string derive_board_semantics_json(const BoardSpec& board, bool pretty) {
    return derive_board_semantics_json_impl(board, pretty, nullptr);
}

CompileBoardResult compile_board(
    const BoardSpec& board_in,
    const std::filesystem::path& out_dir,
    std::optional<std::filesystem::path> elements_dir) {
    if (!board_in.start_tile || !board_in.tiles.contains(*board_in.start_tile)) {
        throw std::invalid_argument("BoardSpec requires a valid start_tile");
    }
    if (!board_in.goal_tile || !board_in.tiles.contains(*board_in.goal_tile)) {
        throw std::invalid_argument("BoardSpec requires a valid goal_tile");
    }
    if (auto err = btk::game::finish_balloon_ball_error(board_in.start_ball); err.has_value()) {
        bool has_trafo = false;
        for (const auto& [_, t] : board_in.tiles) {
            if (t.trafo == "Wood" || t.trafo == "Paper") has_trafo = true;
        }
        if (!has_trafo) {
            throw std::invalid_argument(*err);
        }
    }

    // Work on a mutable copy of tiles so switch_bridge auto-open & checkpoint synthesis are clean.
    BoardSpec board = board_in;
    for (const auto& lk : board.links) {
        if (lk.kind == "switch_bridge" && lk.switch_room.has_value()) {
            if (auto sit = board.tiles.find(*lk.switch_room); sit != board.tiles.end()) {
                const auto [dx, dz] = dir_vec(lk.direction);
                const double sign = (lk.switch_side == "right") ? 1.0 : -1.0;
                const double ox = sign * dz, oz = sign * (-dx);
                sit->second.open_sides.insert(opp_dir(dir_name_of(ox, oz)));
            }
        }
    }

    const auto& cat = RoomCatalog::instance();
    const auto adj = build_board_adjacency(board, cat);

    std::error_code ec;
    std::filesystem::remove_all(out_dir, ec);
    std::filesystem::create_directories(out_dir);

    std::map<std::tuple<int, int, std::string>, btk::core::MeshBuilder> floor_buckets;
    std::map<std::tuple<int, int, std::string>, std::vector<SolidBox>> floor_solids;
    std::map<std::pair<int, int>, btk::core::MeshBuilder> wall_buckets;
    std::vector<std::pair<std::string, btk::core::MeshBuilder>> tagged_stoppers;
    std::vector<SolidBox> all_solids;
    std::vector<btk::route::Box6> pit_fall_zones;
    std::set<std::string> trafo_kinds_used;
    std::vector<std::pair<btk::core::Vec3d, int>> fan_housings;
    std::vector<const TileNode*> checkpoint_tiles_seen;

    struct PlacedObj {
        std::string kind;
        int sector = 1;
        btk::core::Vec3d pos{};
        double turn = 0.0;
        std::string bind_kind; // "", "box", "free_ball", "latch"
        std::size_t bind_idx = 0;
        std::string bind_key;
    };
    std::vector<PlacedObj> placed_elements;
    std::vector<PlacedObj> placed_modules;
    std::vector<PlacedObj> module_floors;

    auto record_floor_solids = [&](const std::tuple<int, int, std::string>& key, std::size_t start_idx) {
        auto& dst = floor_solids[key];
        for (std::size_t i = start_idx; i < all_solids.size(); ++i) {
            if (!ends_with(all_solids[i].label, ":wL") && !ends_with(all_solids[i].label, ":wR")) {
                dst.push_back(all_solids[i]);
            }
        }
    };

    // 1. Emit tiles (floors, walls, stoppers, fan holes, trafos)
    for (const auto& [tid, t] : board.tiles) {
        const double hx = tile_half_extent(t);
        const double hz = tile_half_extent(t);
        const double sx0 = t.cx - hx, sx1 = t.cx + hx;
        const double sz0 = t.cz - hz, sz1 = t.cz + hz;
        const double y = t.cy;

        for (const auto& sd : t.stopper_sides) {
            btk::core::MeshBuilder sm;
            if (sd == "-x") add_textured_box(sm, sx0, sx0 + kRoomStopperT, y + kRoomStopperYBot, y + kRoomStopperYTop, sz0, sz1, "Floor_Stopper_Wood", "Floor_Stopper_Wood");
            else if (sd == "+x") add_textured_box(sm, sx1 - kRoomStopperT, sx1, y + kRoomStopperYBot, y + kRoomStopperYTop, sz0, sz1, "Floor_Stopper_Wood", "Floor_Stopper_Wood");
            else if (sd == "-z") add_textured_box(sm, sx0, sx1, y + kRoomStopperYBot, y + kRoomStopperYTop, sz0, sz0 + kRoomStopperT, "Floor_Stopper_Wood", "Floor_Stopper_Wood");
            else if (sd == "+z") add_textured_box(sm, sx0, sx1, y + kRoomStopperYBot, y + kRoomStopperYTop, sz1 - kRoomStopperT, sz1, "Floor_Stopper_Wood", "Floor_Stopper_Wood");
            tagged_stoppers.emplace_back("board/stopper/" + tid + "/" + sd, std::move(sm));
        }

        if (t.native_pad == "Floor_Checkpoint") {
            checkpoint_tiles_seen.push_back(&t);
            continue;
        }
        if (t.native_pad == "Floor_Start") {
            continue;
        }

        const double hs = t.size * 0.5;
        const double x0 = t.cx - hs, x1 = t.cx + hs;
        const double z0 = t.cz - hs, z1 = t.cz + hs;
        const double wt = tile_wall_t(t);
        auto fkey = std::make_tuple(t.sector, t.deck, y_band_tag(y));
        auto& fm = floor_buckets[fkey];
        const std::size_t s0 = all_solids.size();

        const auto flush_open = flush_open_sides_of(t, board.tiles, adj);
        std::set<std::string> bordered;
        std::map<std::string, double> insets;
        for (const char* sd : {"+x", "-x", "+z", "-z"}) {
            if (!flush_open.contains(sd)) bordered.insert(sd);
            insets[sd] = (t.no_walls || t.open_sides.contains(sd)) ? 0.0 : wt;
        }

        if (t.has_fan_hole || t.trafo.has_value()) {
            const double hx0 = t.cx - 2.5, hx1 = t.cx + 2.5;
            const double hz0 = t.cz - 2.5, hz1 = t.cz + 2.5;
            auto without = [](std::set<std::string> s, const std::string& rem) {
                s.erase(rem);
                return s;
            };
            if (hx0 - x0 > 1e-4) {
                auto wi = insets;
                wi["+x"] = 0.0;
                add_bordered_floor_box(fm, x0, hx0, y - kRoomFloorD, y, z0, z1, without(bordered, "+x"), wi,
                                       t.top_mat, "Floor_Top_Border", "Floor_Top_Flat", "Floor_Side",
                                       0.2, 'x', &all_solids, "floor:" + tid + ":W");
            }
            if (x1 - hx1 > 1e-4) {
                auto wi = insets;
                wi["-x"] = 0.0;
                add_bordered_floor_box(fm, hx1, x1, y - kRoomFloorD, y, z0, z1, without(bordered, "-x"), wi,
                                       t.top_mat, "Floor_Top_Border", "Floor_Top_Flat", "Floor_Side",
                                       0.2, 'x', &all_solids, "floor:" + tid + ":E");
            }
            if (hz0 - z0 > 1e-4) {
                std::set<std::string> bs;
                if (bordered.contains("-z")) bs.insert("-z");
                std::map<std::string, double> wi{{"-z", insets["-z"]}};
                add_bordered_floor_box(fm, hx0, hx1, y - kRoomFloorD, y, z0, hz0, bs, wi,
                                       t.top_mat, "Floor_Top_Border", "Floor_Top_Flat", "Floor_Side",
                                       0.2, 'x', &all_solids, "floor:" + tid + ":S");
            }
            if (z1 - hz1 > 1e-4) {
                std::set<std::string> bs;
                if (bordered.contains("+z")) bs.insert("+z");
                std::map<std::string, double> wi{{"+z", insets["+z"]}};
                add_bordered_floor_box(fm, hx0, hx1, y - kRoomFloorD, y, hz1, z1, bs, wi,
                                       t.top_mat, "Floor_Top_Border", "Floor_Top_Flat", "Floor_Side",
                                       0.2, 'x', &all_solids, "floor:" + tid + ":N");
            }

            if (t.has_fan_hole) {
                record_floor_solids(fkey, s0);
                fan_housings.push_back({{t.cx, y, t.cz}, t.sector});
                placed_modules.push_back({"P_Modul_18", t.sector, {t.cx, y - btk::route::kFanBelow, t.cz}, 0.0, "", 0, ""});
                all_solids.push_back(SolidBox{hx0, hx1, y - 3.07, y + 0.35, hz0, hz1, "fan:" + tid});
            } else if (t.trafo.has_value()) {
                trafo_kinds_used.insert(*t.trafo);
                btk::kit::add_pad(fm, t.cx, t.cz, y, "Floor_Trafo_" + *t.trafo);
                const btk::core::Vec3d dn{0.0, -1.0, 0.0};
                fm.add_quad("Floor_Side", dn,
                            {{hx0, y - kRoomFloorD, hz0}, {0.0, 0.0}, dn},
                            {{hx1, y - kRoomFloorD, hz0}, {1.0, 0.0}, dn},
                            {{hx1, y - kRoomFloorD, hz1}, {1.0, 1.0}, dn},
                            {{hx0, y - kRoomFloorD, hz1}, {0.0, 1.0}, dn});
                all_solids.push_back(SolidBox{hx0, hx1, y - kRoomFloorD, y, hz0, hz1, "trafo_pad:" + tid});
                record_floor_solids(fkey, s0);
                placed_elements.push_back({"P_Trafo_" + *t.trafo, t.sector, {t.cx, y + trafo_lift(*t.trafo), t.cz}, 0.0, "", 0, ""});
            }
        } else if (t.top_mat == "Floor_Top_Flat") {
            const std::string ax(1, road_uv_axis(t));
            add_textured_box(fm, x0, x1, y - kRoomFloorD, y, z0, z1, t.top_mat, "Floor_Side", std::nullopt, 0.2, &all_solids, "floor:" + tid, ax);
            record_floor_solids(fkey, s0);
        } else {
            add_bordered_floor_box(fm, x0, x1, y - kRoomFloorD, y, z0, z1, bordered, insets,
                                   t.top_mat, "Floor_Top_Border", "Floor_Top_Flat", "Floor_Side",
                                   0.2, road_uv_axis(t), &all_solids, "floor:" + tid);
            record_floor_solids(fkey, s0);
        }

        if (!t.no_walls && wt > 1e-6) {
            auto& wm = wall_buckets[{t.sector, t.deck}];
            const double b_len = t.bevel_entrances ? 2.0 : 0.0;
            constexpr double kTipT = 0.08;
            const bool has_nx = !t.open_sides.contains("-x");
            const bool has_px = !t.open_sides.contains("+x");
            const double x_in0 = x0 + (has_nx ? wt : 0.0);
            const double x_in1 = x1 - (has_px ? wt : 0.0);

            auto is_open_nb = [&](std::string_view dir) {
                auto it = adj.find({tid, std::string(dir)});
                return it != adj.end() && it->second.second->kind == "open";
            };

            if (has_px) {
                const double bev_lo = (b_len > 0.0 && is_open_nb("-z")) ? b_len : 0.0;
                const double bev_hi = (b_len > 0.0 && is_open_nb("+z")) ? b_len : 0.0;
                const double za = z0 + bev_lo, zb = z1 - bev_hi;
                add_textured_box(wm, x1 - wt, x1, y, y + kRoomWallH, za, zb, "Floor_Top_Boderless", "Floor_Side", std::nullopt, 0.2, &all_solids, "wall:" + tid + ":+x");
                if (bev_lo > 0.0) {
                    add_convex_quad_prism(wm, {{{x1 - kTipT, z0}, {x1, z0}, {x1, za}, {x1 - wt, za}}},
                                          y, y + kRoomWallH, "Floor_Top_Boderless", "Floor_Side", 0.2, &all_solids, "bevel:" + tid + ":+x:-z");
                }
                if (bev_hi > 0.0) {
                    add_convex_quad_prism(wm, {{{x1 - wt, zb}, {x1, zb}, {x1, z1}, {x1 - kTipT, z1}}},
                                          y, y + kRoomWallH, "Floor_Top_Boderless", "Floor_Side", 0.2, &all_solids, "bevel:" + tid + ":+x:+z");
                }
            }
            if (has_nx) {
                const double bev_lo = (b_len > 0.0 && is_open_nb("-z")) ? b_len : 0.0;
                const double bev_hi = (b_len > 0.0 && is_open_nb("+z")) ? b_len : 0.0;
                const double za = z0 + bev_lo, zb = z1 - bev_hi;
                add_textured_box(wm, x0, x0 + wt, y, y + kRoomWallH, za, zb, "Floor_Top_Boderless", "Floor_Side", std::nullopt, 0.2, &all_solids, "wall:" + tid + ":-x");
                if (bev_lo > 0.0) {
                    add_convex_quad_prism(wm, {{{x0, z0}, {x0 + kTipT, z0}, {x0 + wt, za}, {x0, za}}},
                                          y, y + kRoomWallH, "Floor_Top_Boderless", "Floor_Side", 0.2, &all_solids, "bevel:" + tid + ":-x:-z");
                }
                if (bev_hi > 0.0) {
                    add_convex_quad_prism(wm, {{{x0, zb}, {x0 + wt, zb}, {x0 + kTipT, z1}, {x0, z1}}},
                                          y, y + kRoomWallH, "Floor_Top_Boderless", "Floor_Side", 0.2, &all_solids, "bevel:" + tid + ":-x:+z");
                }
            }
            if (!t.open_sides.contains("+z")) {
                const double bev_lo = (b_len > 0.0 && !has_nx && is_open_nb("-x")) ? b_len : 0.0;
                const double bev_hi = (b_len > 0.0 && !has_px && is_open_nb("+x")) ? b_len : 0.0;
                const double xa = x_in0 + bev_lo, xb = x_in1 - bev_hi;
                add_textured_box(wm, xa, xb, y, y + kRoomWallH, z1 - wt, z1, "Floor_Top_Boderless", "Floor_Side", std::nullopt, 0.2, &all_solids, "wall:" + tid + ":+z");
                if (bev_lo > 0.0) {
                    add_convex_quad_prism(wm, {{{x_in0, z1 - kTipT}, {xa, z1 - wt}, {xa, z1}, {x_in0, z1}}},
                                          y, y + kRoomWallH, "Floor_Top_Boderless", "Floor_Side", 0.2, &all_solids, "bevel:" + tid + ":+z:-x");
                }
                if (bev_hi > 0.0) {
                    add_convex_quad_prism(wm, {{{xb, z1 - wt}, {x_in1, z1 - kTipT}, {x_in1, z1}, {xb, z1}}},
                                          y, y + kRoomWallH, "Floor_Top_Boderless", "Floor_Side", 0.2, &all_solids, "bevel:" + tid + ":+z:+x");
                }
            }
            if (!t.open_sides.contains("-z")) {
                const double bev_lo = (b_len > 0.0 && !has_nx && is_open_nb("-x")) ? b_len : 0.0;
                const double bev_hi = (b_len > 0.0 && !has_px && is_open_nb("+x")) ? b_len : 0.0;
                const double xa = x_in0 + bev_lo, xb = x_in1 - bev_hi;
                add_textured_box(wm, xa, xb, y, y + kRoomWallH, z0, z0 + wt, "Floor_Top_Boderless", "Floor_Side", std::nullopt, 0.2, &all_solids, "wall:" + tid + ":-z");
                if (bev_lo > 0.0) {
                    add_convex_quad_prism(wm, {{{x_in0, z0}, {xa, z0}, {xa, z0 + wt}, {x_in0, z0 + kTipT}}},
                                          y, y + kRoomWallH, "Floor_Top_Boderless", "Floor_Side", 0.2, &all_solids, "bevel:" + tid + ":-z:-x");
                }
                if (bev_hi > 0.0) {
                    add_convex_quad_prism(wm, {{{xb, z0}, {x_in1, z0}, {x_in1, z0 + kTipT}, {xb, z0 + wt}}},
                                          y, y + kRoomWallH, "Floor_Top_Boderless", "Floor_Side", 0.2, &all_solids, "bevel:" + tid + ":-z:+x");
                }
            }
        }
    }

    // 2. Emit links
    int ramp_counter = 0;
    auto next_ramp_tag = [&]() {
        char rbuf[32];
        std::snprintf(rbuf, sizeof(rbuf), "ramp_%02d", ++ramp_counter);
        return std::string(rbuf);
    };

    for (const auto& lk : board.links) {
        (void)cat.require_link(lk.kind);
        const auto& tu = board.tiles.at(lk.u);
        const auto& tv = board.tiles.at(lk.v);
        const auto [dx, dz] = dir_vec(lk.direction);
        const double rx = dz, rz = -dx;
        const double u_ext = tile_half_extent(tu);
        const double v_ext = tile_half_extent(tv);
        const double ux = tu.cx + dx * u_ext, uz = tu.cz + dz * u_ext;
        const double vx = tv.cx - dx * v_ext, vz = tv.cz - dz * v_ext;
        const double gap = (vx - ux) * dx + (vz - uz) * dz;
        const double y = tu.cy;
        auto& wm = wall_buckets[{lk.sector, tu.deck}];

        auto emit_approach_pads = [&](double pad_each, const std::string& prefix, double width = 5.0) {
            if (pad_each <= 0.01) return;
            auto ukey = std::make_tuple(tu.sector, tu.deck, y_band_tag(y));
            std::size_t s0 = all_solids.size();
            add_bridge_corridor(floor_buckets[ukey], wm, ux, uz, dx, dz, pad_each, y, width, false,
                                "Floor_Top_Flat", &all_solids, prefix + "_u:" + lk.u);
            record_floor_solids(ukey, s0);

            auto vkey = std::make_tuple(tv.sector, tv.deck, y_band_tag(y));
            s0 = all_solids.size();
            add_bridge_corridor(floor_buckets[vkey], wm, vx - dx * pad_each, vz - dz * pad_each, dx, dz, pad_each, y, width, false,
                                "Floor_Top_Flat", &all_solids, prefix + "_v:" + lk.v);
            record_floor_solids(vkey, s0);
        };

        auto emit_open = [&]() {
            if (gap <= 0.01) return;
            const bool narrow = tu.native_pad.has_value() || tv.native_pad.has_value() || tu.no_walls || tv.no_walls;
            const double w = narrow ? 5.0 : 6.5;
            if (std::abs(tu.cy - tv.cy) > 1e-3) {
                auto fkey = std::make_tuple(lk.sector, std::min(tu.deck, tv.deck), next_ramp_tag());
                const std::size_t s0 = all_solids.size();
                add_sloped_corridor(floor_buckets[fkey], wm, ux, uz, dx, dz, gap, tu.cy, tv.cy, w, !narrow, kRoomWallH,
                                    "Floor_Top_Flat", &all_solids, "ramp:" + lk.u + "->" + lk.v);
                record_floor_solids(fkey, s0);
            } else {
                auto fkey = std::make_tuple(lk.sector, tu.deck, y_band_tag(y));
                const std::size_t s0 = all_solids.size();
                add_bridge_corridor(floor_buckets[fkey], wm, ux, uz, dx, dz, gap, y, w, !narrow,
                                    "Floor_Top_Flat", &all_solids, "corr:" + lk.u + "->" + lk.v);
                record_floor_solids(fkey, s0);
            }
        };

        if (lk.kind == "open") {
            emit_open();
        } else if (lk.kind == "lintel") {
            const double v_wt = tile_wall_t(tv);
            const std::string d_left = dir_name_of(-rx, -rz);
            const std::string d_right = dir_name_of(rx, rz);
            const double c_lo = -(tv.size * 0.5 - (!tv.open_sides.contains(d_left) ? v_wt : kRoomWallT));
            const double c_hi = +(tv.size * 0.5 - (!tv.open_sides.contains(d_right) ? v_wt : kRoomWallT));
            add_oriented_box(wall_buckets[{tv.sector, tv.deck}], vx, vz, dx, dz, 0.0, 0.7,
                             tv.cy + kRoomLintelBottom, tv.cy + kRoomWallH, c_lo, c_hi,
                             "Floor_Wood", "Floor_Wood", &all_solids, "lintel:" + lk.u + "->" + lk.v);
            emit_open();
        } else if (lk.kind == "box_pit") {
            const double pw = kRoomPitWidth * 0.5;
            const double pit_wt = std::max(kRoomWallT, (tu.size - kRoomPitWidth) * 0.5);
            const double depth = lk.pit_capacity * kRoomBoxSize + 0.08;
            const double mid_x = (ux + vx) * 0.5;
            const double mid_z = (uz + vz) * 0.5;
            const double hl = gap * 0.5;
            const std::string pid = lk.pit_id.value_or(lk.u);
            auto fkey = std::make_tuple(lk.sector, tu.deck, "pit_" + pid);
            const std::size_t s0 = all_solids.size();
            add_oriented_box(floor_buckets[fkey], mid_x, mid_z, dx, dz, -hl, hl, y - depth - 2.0, y - depth,
                             -pw - pit_wt, pw + pit_wt,
                             "Floor_Top_Boderless", "Floor_Side", &all_solids, "pit:" + pid + ":bottom");
            record_floor_solids(fkey, s0);
            if (depth > kRoomFloorD + 1e-3) {
                add_oriented_box(wm, mid_x, mid_z, dx, dz, -hl - 0.6, -hl, y - depth, y - kRoomFloorD, -pw, pw,
                                 "Floor_Top_Boderless", "Floor_Side", &all_solids, "pit:" + pid + ":front_low");
                add_oriented_box(wm, mid_x, mid_z, dx, dz, hl, hl + 0.6, y - depth, y - kRoomFloorD, -pw, pw,
                                 "Floor_Top_Boderless", "Floor_Side", &all_solids, "pit:" + pid + ":back_low");
            }
            add_oriented_box(wm, mid_x, mid_z, dx, dz, -hl, hl, y - depth, y + kRoomWallH, -pw - pit_wt, -pw,
                             "Floor_Top_Boderless", "Floor_Side", &all_solids, "pit:" + pid + ":left_wall");
            add_oriented_box(wm, mid_x, mid_z, dx, dz, -hl, hl, y - depth, y + kRoomWallH, pw, pw + pit_wt,
                             "Floor_Top_Boderless", "Floor_Side", &all_solids, "pit:" + pid + ":right_wall");
            const double ain = std::max(0.5, hl - 0.4);
            const double cin = std::max(0.5, pw - 0.4);
            double px0 = 1e30, px1 = -1e30, pz0 = 1e30, pz1 = -1e30;
            for (double a : {-ain, ain}) {
                for (double c : {-cin, cin}) {
                    const double qx = mid_x + dx * a + rx * c;
                    const double qz = mid_z + dz * a + rz * c;
                    px0 = std::min(px0, qx); px1 = std::max(px1, qx);
                    pz0 = std::min(pz0, qz); pz1 = std::max(pz1, qz);
                }
            }
            pit_fall_zones.push_back({px0, px1, y - depth - 0.5, y - 2.25, pz0, pz1});
        } else if (lk.kind == "plates") {
            const double pad = std::max(0.0, (gap - 15.33) * 0.5);
            emit_approach_pads(pad, "plates");
            placed_modules.push_back({"P_Modul_29", lk.sector, {ux + dx * (pad + 6.87), y - 0.17, uz + dz * (pad + 6.87)}, turn_deg_of(dx, dz), "", 0, ""});
        } else if (lk.kind == "paper_slabs") {
            const double need = 6.0 * lk.slab_count + 1.0;
            const double pad = std::max(0.0, (gap - need) * 0.5);
            emit_approach_pads(pad, "slabs");
            const double turn = turn_deg_of(-dx, -dz);
            for (int k = 0; k < lk.slab_count; ++k) {
                const double a = pad + 1.0 + 2.5 + 6.0 * k;
                placed_modules.push_back({"P_Modul_41", lk.sector, {ux + dx * a, y, uz + dz * a}, turn, "", 0, ""});
            }
        } else if (lk.kind == "drawbridge") {
            const double need_gap = cat.require_link("drawbridge").span.value_or(20.0);
            const double pad = std::max(0.0, (gap - need_gap) * 0.5);
            emit_approach_pads(pad, "db");
            const double mx = ux + dx * (pad + 5.0), mz = uz + dz * (pad + 5.0);
            const double turn = turn_deg_of(-dx, -dz);
            const std::string lkey = lk.latch_id.value_or("");
            placed_modules.push_back({"P_Modul_25", lk.sector, {mx, y, mz}, turn, lkey.empty() ? "" : "latch", 0, lkey});
            module_floors.push_back({"P_Modul_25", lk.sector, {mx, y, mz}, turn, "", 0, ""});
            const std::string d_left = dir_name_of(-rx, -rz);
            const std::string d_right = dir_name_of(rx, rz);
            struct EndSpec { const TileNode* end; double ex, ez, a0, a1; const char* lbl; };
            for (const auto& es : {EndSpec{&tu, ux, uz, -0.5, 0.0, "u"}, EndSpec{&tv, vx, vz, 0.0, 0.5, "v"}}) {
                const double twt = tile_wall_t(*es.end);
                auto& ewm = wall_buckets[{es.end->sector, es.end->deck}];
                for (const auto& [sign, side_d] : {std::make_pair(-1.0, d_left), std::make_pair(1.0, d_right)}) {
                    const double outer = es.end->size * 0.5 - (!es.end->open_sides.contains(side_d) ? twt : 0.0);
                    if (outer > 2.5 + 1e-3) {
                        const double c0 = std::min(sign * 2.5, sign * outer);
                        const double c1 = std::max(sign * 2.5, sign * outer);
                        add_oriented_box(ewm, es.ex, es.ez, dx, dz, es.a0, es.a1, y, y + kRoomWallH, c0, c1,
                                         "Floor_Top_Boderless", "Floor_Side", &all_solids,
                                         "db_jamb:" + lkey + ":" + es.lbl + ":" + side_d);
                    }
                }
            }
        } else if (lk.kind == "switch_bridge") {
            constexpr double kSwitchSpan = 10.0;
            constexpr double kSwitchModule = 13.77;
            const double pad = std::max(0.0, (gap - 2.0 * kSwitchSpan) * 0.5);
            emit_approach_pads(pad, "sb");
            const double sign = (lk.switch_side == "right") ? 1.0 : -1.0;
            const double out_dx = sign * rx, out_dz = sign * rz;
            const double mid_along = pad + kSwitchSpan;
            const double mx = ux + dx * mid_along + out_dx * kSwitchModule;
            const double mz = uz + dz * mid_along + out_dz * kSwitchModule;
            const double turn = turn_deg_of(out_dx, out_dz);
            const std::string lkey = lk.latch_id.value_or("");
            placed_modules.push_back({"P_Modul_37", lk.sector, {mx, y, mz}, turn, lkey.empty() ? "" : "latch", 0, lkey});
            module_floors.push_back({"P_Modul_37", lk.sector, {mx, y, mz}, turn, "", 0, ""});

            auto ckey = std::make_tuple(lk.sector, tu.deck, y_band_tag(y));
            auto& cmesh = floor_buckets[ckey];
            const std::size_t s0 = all_solids.size();
            add_bridge_corridor(cmesh, wm, ux + dx * pad, uz + dz * pad, dx, dz, 0.25, y, 5.0, false,
                                "Floor_Top_Flat", &all_solids, "sb_col_u:" + lkey);
            add_bridge_corridor(cmesh, wm, vx - dx * (pad + 0.25), vz - dz * (pad + 0.25), dx, dz, 0.25, y, 5.0, false,
                                "Floor_Top_Flat", &all_solids, "sb_col_v:" + lkey);
            record_floor_solids(ckey, s0);

            if (lk.switch_room.has_value() && board.tiles.contains(*lk.switch_room)) {
                const auto& sr = board.tiles.at(*lk.switch_room);
                const double pad_outer_x = mx + out_dx * 8.73;
                const double pad_outer_z = mz + out_dz * 8.73;
                const double sr_near_x = sr.cx - out_dx * (sr.size * 0.5);
                const double sr_near_z = sr.cz - out_dz * (sr.size * 0.5);
                const double conn_len = (sr_near_x - pad_outer_x) * out_dx + (sr_near_z - pad_outer_z) * out_dz;
                if (conn_len > 0.05) {
                    if (sr.cy - y >= 3.5) {
                        const double cliff_drop = 2.5;
                        const double y_top_ramp = sr.cy - cliff_drop;
                        auto rkey = std::make_tuple(lk.sector, tu.deck, next_ramp_tag());
                        const std::size_t rs0 = all_solids.size();
                        add_sloped_corridor(floor_buckets[rkey], wm, pad_outer_x, pad_outer_z, out_dx, out_dz,
                                            conn_len, y, y_top_ramp, 5.0, true, kRoomWallH + cliff_drop,
                                            "Floor_Top_Flat", &all_solids, "sb_pad_chute:" + lkey);
                        record_floor_solids(rkey, rs0);
                    } else if (std::abs(sr.cy - y) > 1e-3) {
                        auto rkey = std::make_tuple(lk.sector, tu.deck, next_ramp_tag());
                        const std::size_t rs0 = all_solids.size();
                        add_sloped_corridor(floor_buckets[rkey], wm, pad_outer_x, pad_outer_z, out_dx, out_dz,
                                            conn_len, y, sr.cy, 5.0, true, kRoomWallH,
                                            "Floor_Top_Flat", &all_solids, "sb_pad_ramp:" + lkey);
                        record_floor_solids(rkey, rs0);
                    } else {
                        const std::size_t cs0 = all_solids.size();
                        add_bridge_corridor(cmesh, wm, pad_outer_x, pad_outer_z, out_dx, out_dz,
                                            conn_len, y, 5.0, false,
                                            "Floor_Top_Flat", &all_solids, "sb_pad_conn:" + lkey);
                        record_floor_solids(ckey, cs0);
                    }
                }
            }
        } else if (lk.kind == "paper_lift") {
            const double sh = tu.size * 0.5 - kRoomWallT;
            for (const char* sdir : {"+x", "-x", "+z", "-z"}) {
                if (tu.open_sides.contains(sdir) && !tu.lintel_sides.contains(sdir)) {
                    const auto [sdx, sdz] = dir_vec(sdir);
                    auto ait = adj.find({tu.id, sdir});
                    const double c_lintel = (ait != adj.end() && ait->second.second->kind == "drawbridge") ? 2.5 : sh;
                    add_oriented_box(wm, tu.cx, tu.cz, sdx, sdz, sh, sh + kRoomWallT,
                                     tu.cy + 4.8, tu.cy + kRoomWallH, -c_lintel, c_lintel,
                                     "Floor_Top_Boderless", "Floor_Side", &all_solids,
                                     "fan_lintel:" + tu.id + ":" + sdir);
                }
            }
            auto& uwm = wall_buckets[{tv.sector, tv.deck}];
            for (const char* sdir : {"+x", "-x", "+z", "-z"}) {
                const auto [sdx, sdz] = dir_vec(sdir);
                const double bot = tu.cy + kRoomWallH;
                const double top = (lk.direction == sdir) ? tv.cy : (tv.cy + kRoomWallH);
                if (top > bot + 0.1) {
                    const double c_ext = (std::string_view(sdir) == "+x" || std::string_view(sdir) == "-x")
                        ? (sh + kRoomWallT)
                        : sh;
                    add_oriented_box(uwm, tu.cx, tu.cz, sdx, sdz, sh, sh + kRoomWallT, bot, top, -c_ext, c_ext,
                                     "Floor_Top_Boderless", "Floor_Side", &all_solids,
                                     "fan_tower:" + tu.id + ":" + sdir);
                }
            }
            const double lip_start_x = tu.cx + dx * (tu.size * 0.5);
            const double lip_start_z = tu.cz + dz * (tu.size * 0.5);
            const double lip_len = (vx - lip_start_x) * dx + (vz - lip_start_z) * dz;
            if (lip_len > 0.05) {
                auto fkey = std::make_tuple(tv.sector, tv.deck, y_band_tag(tv.cy));
                const std::size_t s0 = all_solids.size();
                add_bridge_corridor(floor_buckets[fkey], uwm, lip_start_x, lip_start_z, dx, dz, lip_len,
                                    tv.cy, 6.5, true, "Floor_Top_Flat", &all_solids,
                                    "fan_lip:" + lk.u + "->" + lk.v);
                record_floor_solids(fkey, s0);
            }
        } else if (lk.kind == "drop") {
            const double lip = std::max(0.0, gap - 4.5);
            if (lip > 0.05) {
                auto fkey = std::make_tuple(lk.sector, tu.deck, y_band_tag(y));
                const double cw = cat.require_link("drop").corridor_width.value_or(5.6);
                const std::size_t s0 = all_solids.size();
                add_bridge_corridor(floor_buckets[fkey], wm, ux, uz, dx, dz, lip, y, cw, true,
                                    "Floor_Top_Flat", &all_solids, "drop_lip:" + lk.u + "->" + lk.v);
                record_floor_solids(fkey, s0);
            }
        }
    }

    // 3. Emit chutes
    for (const auto& ch : board.chutes) {
        const auto& ch_spec = cat.require_chute(ch.kind);
        const auto& tb = board.tiles.at(ch.box_tile);
        const auto& tl = board.tiles.at(ch.landing_tile);
        const auto [dx, dz] = dir_vec(ch.direction);
        const double chute_t = ch_spec.wall_thickness;
        const double bot = tl.cy + kRoomWallH;
        const double top = tb.cy + ch_spec.top_height;
        auto& wm = wall_buckets[{ch.sector, tb.deck}];

        if (ch.kind == "ball") {
            const double sh_along = ch_spec.sh_along;
            const double sh_cross = tb.guide_width.has_value() ? (*tb.guide_width * 0.5) : sh_along;
            const std::string opp = opp_dir(ch.direction);
            for (const char* sdir : {"+x", "-x", "+z", "-z"}) {
                const auto [sdx, sdz] = dir_vec(sdir);
                const bool is_along = std::abs(sdx * dx + sdz * dz) > 0.5;
                const double sh_this = is_along ? sh_along : sh_cross;
                const double c_ext = is_along ? sh_cross : (sh_along + chute_t);
                const double s_top = (opp == sdir) ? tb.cy : top;
                if (s_top > bot + 0.1) {
                    add_oriented_box(wm, tl.cx, tl.cz, sdx, sdz, sh_this, sh_this + chute_t,
                                     bot, s_top, -c_ext, c_ext,
                                     "Floor_Top_Boderless", "Floor_Side", &all_solids,
                                     "chute:" + ch.box_tile + ":" + sdir);
                }
            }
        } else {
            const double sh_far = ch_spec.sh_far;
            const double sh_near = ch_spec.sh_far;
            const double sh_cross = tb.guide_width.has_value() ? (*tb.guide_width * 0.5) : ch_spec.sh_cross;
            add_oriented_box(wm, tl.cx, tl.cz, dx, dz, sh_far, sh_far + chute_t, bot, top,
                             -sh_cross, sh_cross, "Floor_Top_Boderless", "Floor_Side", &all_solids,
                             "chute:" + ch.box_tile + ":far");
            const double near_top = tb.cy - kRoomFloorD;
            if (near_top > bot + 0.1) {
                add_oriented_box(wm, tl.cx, tl.cz, dx, dz, -sh_near - chute_t, -sh_near, bot, near_top,
                                 -sh_cross, sh_cross, "Floor_Top_Boderless", "Floor_Side", &all_solids,
                                 "chute:" + ch.box_tile + ":near");
            }
            const double a_lo = -(kRoomTile - tb.size * 0.5);
            const double a_hi = sh_far + chute_t;
            add_oriented_box(wm, tl.cx, tl.cz, dx, dz, a_lo, a_hi, bot, top, -sh_cross - chute_t, -sh_cross,
                             "Floor_Top_Boderless", "Floor_Side", &all_solids,
                             "chute:" + ch.box_tile + ":left");
            add_oriented_box(wm, tl.cx, tl.cz, dx, dz, a_lo, a_hi, bot, top, sh_cross, sh_cross + chute_t,
                             "Floor_Top_Boderless", "Floor_Side", &all_solids,
                             "chute:" + ch.box_tile + ":right");
        }
    }

    // 4. Anti-Z-fighting, Shadow bleed & Checkpoint seal verification
    const auto overlaps = check_mesh_overlaps(all_solids);
    if (!overlaps.empty()) {
        std::ostringstream oss;
        oss << "Detected " << overlaps.size() << " overlapping solid mesh region(s) (Z-fighting risk):";
        const std::size_t n_show = std::min<std::size_t>(20, overlaps.size());
        for (std::size_t i = 0; i < n_show; ++i) {
            oss << "\n  OVERLAP (" << overlaps[i].ox << "x" << overlaps[i].oy << "x" << overlaps[i].oz
                << "): " << overlaps[i].a << " <-> " << overlaps[i].b;
        }
        throw std::runtime_error(oss.str());
    }

    std::vector<std::string> shadow_issues;
    struct BBox6 { double x0, x1, y0, y1, z0, z1; };
    std::map<std::tuple<int, int, std::string>, BBox6> chunk_bboxes;
    auto key_str = [](const std::tuple<int, int, std::string>& k) {
        return "(" + std::to_string(std::get<0>(k)) + "," + std::to_string(std::get<1>(k)) + "," + std::get<2>(k) + ")";
    };
    for (const auto& [fkey, csolids] : floor_solids) {
        if (csolids.empty()) continue;
        for (std::size_t i = 0; i < csolids.size(); ++i) {
            const auto& a = csolids[i];
            for (std::size_t j = i + 1; j < csolids.size(); ++j) {
                const auto& b = csolids[j];
                if (std::min(a.x1, b.x1) - std::max(a.x0, b.x0) > 0.1 &&
                    std::min(a.z1, b.z1) - std::max(a.z0, b.z0) > 0.1 &&
                    (std::abs(a.y1 - b.y1) > 2.5 || std::abs(a.y0 - b.y0) > 2.5)) {
                    shadow_issues.push_back("INTRA-CHUNK VERTICAL OVERLAP in " + key_str(fkey) + ": " + a.label + " <-> " + b.label);
                }
            }
        }
        BBox6 bb{1e30, -1e30, 1e30, -1e30, 1e30, -1e30};
        for (const auto& s : csolids) {
            bb.x0 = std::min(bb.x0, s.x0); bb.x1 = std::max(bb.x1, s.x1);
            bb.y0 = std::min(bb.y0, s.y0); bb.y1 = std::max(bb.y1, s.y1);
            bb.z0 = std::min(bb.z0, s.z0); bb.z1 = std::max(bb.z1, s.z1);
        }
        chunk_bboxes.emplace(fkey, bb);
    }
    std::vector<std::tuple<int, int, std::string>> chunk_keys;
    chunk_keys.reserve(chunk_bboxes.size());
    for (const auto& [k, _] : chunk_bboxes) chunk_keys.push_back(k);
    for (std::size_t i = 0; i < chunk_keys.size(); ++i) {
        const auto& ka = chunk_keys[i];
        const auto& ba = chunk_bboxes.at(ka);
        for (std::size_t j = i + 1; j < chunk_keys.size(); ++j) {
            const auto& kb = chunk_keys[j];
            const auto& bb = chunk_bboxes.at(kb);
            if (std::min(ba.x1, bb.x1) - std::max(ba.x0, bb.x0) <= 0.1 ||
                std::min(ba.z1, bb.z1) - std::max(ba.z0, bb.z0) <= 0.1) {
                continue;
            }
            for (const auto& sa : floor_solids.at(ka)) {
                for (const auto& sb : floor_solids.at(kb)) {
                    if (std::min(sa.x1, sb.x1) - std::max(sa.x0, sb.x0) <= 0.1 ||
                        std::min(sa.z1, sb.z1) - std::max(sa.z0, sb.z0) <= 0.1) {
                        continue;
                    }
                    if (sa.y1 > sb.y1 + 2.5 && ba.y0 <= sb.y1 + 4.0) {
                        shadow_issues.push_back("UPWARD SHADOW BLEED AABB: " + key_str(ka) + " (" + sa.label + ") over " + key_str(kb) + " (" + sb.label + ")");
                    }
                    if (sb.y1 > sa.y1 + 2.5 && bb.y0 <= sa.y1 + 4.0) {
                        shadow_issues.push_back("UPWARD SHADOW BLEED AABB: " + key_str(kb) + " (" + sb.label + ") over " + key_str(ka) + " (" + sa.label + ")");
                    }
                }
            }
        }
    }
    if (!shadow_issues.empty()) {
        std::ostringstream oss;
        oss << "Detected " << shadow_issues.size() << " Shadow-group floor overlap hazard(s):";
        for (std::size_t i = 0; i < std::min<std::size_t>(20, shadow_issues.size()); ++i) {
            oss << "\n  " << shadow_issues[i];
        }
        throw std::runtime_error(oss.str());
    }

    if (board.checkpoints.empty() && !checkpoint_tiles_seen.empty()) {
        std::sort(checkpoint_tiles_seen.begin(), checkpoint_tiles_seen.end(),
                  [](const TileNode* a, const TileNode* b) {
                      return std::tie(a->sector, a->id) < std::tie(b->sector, b->id);
                  });
        for (const TileNode* ct : checkpoint_tiles_seen) {
            board.checkpoints.push_back(CheckpointSpec{
                ct->id,
                ct->checkpoint_dir.value_or(board.goal_dir),
                std::max(1, ct->sector - 1),
                std::max(2, ct->sector),
            });
        }
    }
    std::vector<CheckpointSpec> sorted_cps = board.checkpoints;
    std::stable_sort(sorted_cps.begin(), sorted_cps.end(),
                     [](const CheckpointSpec& a, const CheckpointSpec& b) {
                         return a.sector_before < b.sector_before;
                     });
    std::vector<const TileNode*> checkpoint_tiles;
    for (const auto& cp : sorted_cps) {
        auto it = board.tiles.find(cp.tile_id);
        if (it == board.tiles.end()) {
            throw std::invalid_argument("checkpoint references unknown tile: " + cp.tile_id);
        }
        checkpoint_tiles.push_back(&it->second);
    }
    if (checkpoint_tiles.empty() && !board.waive_checkpoint) {
        throw std::invalid_argument(
            "Ballance levels require at least one Floor_Checkpoint (PC_Checkpoints >= 1); "
            "otherwise Gameplay_Events stalls in \"set first Checkpoint\" and disables the ESC pause menu.");
    }
    for (std::size_t i = 0; i < checkpoint_tiles.size(); ++i) {
        const auto* ct = checkpoint_tiles[i];
        const std::string cdir = ct->checkpoint_dir.value_or(sorted_cps[i].direction);
        auto in_it = adj.find({ct->id, opp_dir(cdir)});
        auto out_it = adj.find({ct->id, cdir});
        const std::string in_kind = (in_it != adj.end()) ? in_it->second.second->kind : "none";
        const std::string out_kind = (out_it != adj.end()) ? out_it->second.second->kind : "none";
        if (in_kind != "open" || out_kind != "open") {
            throw std::invalid_argument(
                "Floor_Checkpoint '" + ct->id + "' (dir=" + cdir + ") must connect to solid open stone roads on BOTH ends (got in=" +
                in_kind + ", out=" + out_kind + "); otherwise its 5x5 end openings show missing faces!");
        }
    }

    // 5. Entities (boxes, free balls, collectibles)
    for (std::size_t idx = 0; idx < board.box_starts.size(); ++idx) {
        const auto& tid = board.box_starts[idx];
        const auto& t = board.tiles.at(tid);
        placed_elements.push_back({"P_Box", t.sector, {t.cx, t.cy + elem_lift("P_Box"), t.cz}, 0.0, "box", idx, ""});
    }
    for (const auto& fb : board.free_balls) {
        const auto& t = board.tiles.at(fb.start_room);
        const std::string bkind = "P_Ball_" + fb.kind;
        placed_elements.push_back({bkind, t.sector, {t.cx, t.cy + elem_lift(bkind), t.cz}, 0.0, "free_ball", 0, fb.id});
    }
    for (const auto& tid : board.extra_points) {
        const auto& t = board.tiles.at(tid);
        placed_elements.push_back({"P_Extra_Point", t.sector, {t.cx, t.cy + elem_lift("P_Extra_Point"), t.cz}, 0.0, "", 0, ""});
    }
    for (const auto& tid : board.extra_lives) {
        const auto& t = board.tiles.at(tid);
        placed_elements.push_back({"P_Extra_Life", t.sector, {t.cx, t.cy + elem_lift("P_Extra_Life"), t.cz}, 0.0, "", 0, ""});
    }

    CompileBoardResult res;
    res.warnings = check_board_runways(board);
    if (checkpoint_tiles.empty() && board.waive_checkpoint) {
        res.warnings.push_back(
            "level has 0 checkpoints (waive_checkpoint=true); original Ballance needs at least one checkpoint for the ESC pause menu to work");
    }

    // 6. Resolve native / fallback meshes
    const auto mf_specs = load_module_floor_specs();
    std::set<std::string> native_present;
    std::set<std::string> fallback_written;
    auto copy_native_kind = [&](const std::string& kind) -> bool {
        if (!elements_dir.has_value()) return false;
        const auto src_obj = *elements_dir / (kind + ".obj");
        if (!std::filesystem::is_regular_file(src_obj)) return false;
        for (const char* ext : {".obj", ".mtl"}) {
            const auto src = *elements_dir / (kind + ext);
            const auto dst = out_dir / src.filename();
            if (std::filesystem::is_regular_file(src)) {
                std::filesystem::copy_file(src, dst, std::filesystem::copy_options::overwrite_existing);
            }
        }
        native_present.insert(kind);
        return true;
    };

    auto resolve_mesh = [&](const std::string& kind) -> std::string {
        if (copy_native_kind(kind)) return kind + ".obj";
        if (kind == "Floor_Start") {
            const std::string fname = "start_pad.obj";
            if (fallback_written.insert(fname).second) {
                btk::core::MeshBuilder mb;
                add_textured_box(mb,
                                 -btk::route::kStartOpening, btk::route::kStartOpening,
                                 btk::route::kRoadAboveMarker - kRoomFloorD, btk::route::kRoadAboveMarker,
                                 -btk::route::kStartOpening, btk::route::kStartOpening,
                                 "Floor_Top_Boderless", "Floor_Side");
                mb.write_obj(out_dir / fname);
            }
            return fname;
        }
        if (kind == "Floor_Checkpoint") {
            const std::string fname = "checkpoint_pad.obj";
            if (fallback_written.insert(fname).second) {
                btk::core::MeshBuilder mb;
                add_textured_box(mb,
                                 -btk::route::kCheckpointOpening, btk::route::kCheckpointOpening,
                                 btk::route::kRoadAboveMarker - kRoomFloorD, btk::route::kRoadAboveMarker,
                                 -btk::route::kCheckpointOpening, btk::route::kCheckpointOpening,
                                 "Floor_Top_Boderless", "Floor_Side");
                mb.write_obj(out_dir / fname);
            }
            return fname;
        }
        if (kind == "Floor_Modul_18") {
            const std::string fname = "fan_pad.obj";
            if (fallback_written.insert(fname).second) {
                btk::core::MeshBuilder mb;
                add_textured_box(mb, -2.5, 2.5, -3.07, 0.35, -2.5, 2.5, "Floor_Top_Boderless", "Floor_Side");
                mb.write_obj(out_dir / fname);
            }
            return fname;
        }
        for (const auto& [_, specs] : mf_specs) {
            for (const auto& sp : specs) {
                if (sp.name == kind && !sp.fallback_boxes.empty()) {
                    const std::string fname = kind + ".obj";
                    if (fallback_written.insert(fname).second) {
                        btk::core::write_boxes(out_dir / fname, sp.fallback_boxes);
                    }
                    return fname;
                }
            }
        }
        return {};
    };

    // 7. Write OBJs + manifest.json + gameplay_semantics.json + route_sectors.json
    const auto& gcat = btk::game::catalog();
    const auto stone_floor_groups = gcat.group_presets.contains("stone_floor")
        ? gcat.group_presets.at("stone_floor")
        : std::vector<std::string>{"Phys_Floors", "Sound_RollID_01", "Sound_HitID_01", "Shadow"};
    const auto wall_groups = gcat.group_presets.contains("stone_block")
        ? gcat.group_presets.at("stone_block")
        : std::vector<std::string>{"Phys_Floors", "Sound_RollID_01", "Sound_HitID_01"};
    const auto stopper_groups = gcat.group_presets.contains("stopper")
        ? gcat.group_presets.at("stopper")
        : std::vector<std::string>{"Phys_FloorStopper"};

    std::set<std::string> needed_materials(gcat.floor_materials.begin(), gcat.floor_materials.end());
    needed_materials.insert("Floor_Wood");
    needed_materials.insert("Floor_Stopper_Wood");
    for (const auto& tk : trafo_kinds_used) needed_materials.insert("Floor_Trafo_" + tk);

    btk::core::JsonMutDoc mdoc;
    yyjson_mut_val* root = yyjson_mut_obj(mdoc.get());
    yyjson_mut_doc_set_root(mdoc.get(), root);
    yyjson_mut_obj_add_int(mdoc.get(), root, "version", 1);
    yyjson_mut_val* doc_info = yyjson_mut_obj(mdoc.get());
    yyjson_mut_obj_add_strcpy(mdoc.get(), doc_info, "name", board.name.c_str());
    yyjson_mut_obj_add_str(mdoc.get(), doc_info, "kind", "objects");
    yyjson_mut_obj_add_val(mdoc.get(), root, "document", doc_info);

    yyjson_mut_val* objs = yyjson_mut_arr(mdoc.get());
    std::set<std::string> declared_groups;
    std::vector<std::string> group_order;
    auto declare_group = [&](const std::string& gname) {
        if (declared_groups.insert(gname).second) group_order.push_back(gname);
    };
    if (gcat.group_presets.contains("level_groups")) {
        for (const auto& g : gcat.group_presets.at("level_groups")) declare_group(g);
    }
    for (const char* base_g : {"PS_Levelstart", "PE_Levelende", "PC_Checkpoints", "PR_Resetpoints",
                               "Phys_Floors", "Phys_FloorRails", "Phys_FloorStopper",
                               "Shadow", "DepthTestCubes",
                               "Sound_RollID_01", "Sound_HitID_01",
                               "Sound_RollID_02", "Sound_HitID_02",
                               "Sound_RollID_03", "Sound_HitID_03"}) {
        declare_group(base_g);
    }
    const int n_sectors = static_cast<int>(checkpoint_tiles.size()) + 1;
    int max_sec = n_sectors;
    for (const auto& [_, t] : board.tiles) max_sec = std::max(max_sec, t.sector);
    for (int s = 1; s <= max_sec; ++s) {
        char sbuf[32];
        std::snprintf(sbuf, sizeof(sbuf), "Sector_%02d", s);
        declare_group(sbuf);
    }

    std::map<std::string, std::string> mesh_owners;
    std::vector<btk::core::Vec3d> all_pts;

    auto collect_obj_pts = [&](const std::string& obj_file, btk::core::Vec3d pos, double turn_deg) {
        if (obj_file.empty()) return;
        const auto p = out_dir / obj_file;
        if (!std::filesystem::is_regular_file(p)) return;
        for (const auto& m : scan_obj_materials(p)) needed_materials.insert(m);
        for (const auto& tri : btk::core::read_obj(p)) {
            for (const auto& pt : tri.points) {
                all_pts.push_back(btk::core::transform_point_vt(pt, 1.0, turn_deg, pos));
            }
        }
    };

    auto add_obj = [&](const std::string& nm, const std::string& obj_file,
                       btk::core::Vec3d pos, const std::vector<std::string>& groups,
                       bool visible = true, double turn = 0.0) {
        for (const auto& g : groups) declare_group(g);
        yyjson_mut_val* o = yyjson_mut_obj(mdoc.get());
        yyjson_mut_obj_add_strcpy(mdoc.get(), o, "name", nm.c_str());
        yyjson_mut_obj_add_str(mdoc.get(), o, "class", "CK3dObject");
        if (!obj_file.empty()) {
            const bool has_shadow = std::find(groups.begin(), groups.end(), "Shadow") != groups.end();
            yyjson_mut_val* mo = yyjson_mut_obj(mdoc.get());
            if (!has_shadow) {
                auto oit = mesh_owners.find(obj_file);
                if (oit != mesh_owners.end()) {
                    yyjson_mut_obj_add_strcpy(mdoc.get(), mo, "of", oit->second.c_str());
                } else {
                    mesh_owners.emplace(obj_file, nm);
                    yyjson_mut_obj_add_strcpy(mdoc.get(), mo, "obj", obj_file.c_str());
                }
            } else {
                yyjson_mut_obj_add_strcpy(mdoc.get(), mo, "obj", obj_file.c_str());
            }
            yyjson_mut_obj_add_val(mdoc.get(), o, "mesh", mo);
        }
        yyjson_mut_val* tr = yyjson_mut_obj(mdoc.get());
        yyjson_mut_val* pa = yyjson_mut_arr(mdoc.get());
        yyjson_mut_arr_add_real(mdoc.get(), pa, pos.x);
        yyjson_mut_arr_add_real(mdoc.get(), pa, pos.y);
        yyjson_mut_arr_add_real(mdoc.get(), pa, pos.z);
        yyjson_mut_obj_add_val(mdoc.get(), tr, "position", pa);
        const double nt = norm_deg(turn);
        if (nt > 1e-6 && std::abs(nt - 360.0) > 1e-6) {
            yyjson_mut_val* ra = yyjson_mut_arr(mdoc.get());
            yyjson_mut_arr_add_real(mdoc.get(), ra, 0.0);
            yyjson_mut_arr_add_real(mdoc.get(), ra, nt);
            yyjson_mut_arr_add_real(mdoc.get(), ra, 0.0);
            yyjson_mut_obj_add_val(mdoc.get(), tr, "rotation_euler_deg", ra);
        }
        yyjson_mut_obj_add_val(mdoc.get(), o, "transform", tr);
        yyjson_mut_val* ga = yyjson_mut_arr(mdoc.get());
        for (const auto& g : groups) yyjson_mut_arr_add_strcpy(mdoc.get(), ga, g.c_str());
        yyjson_mut_obj_add_val(mdoc.get(), o, "groups", ga);
        if (!visible) yyjson_mut_obj_add_bool(mdoc.get(), o, "visible", false);
        yyjson_mut_arr_append(objs, o);
        ++res.object_count;
        if (!obj_file.empty()) {
            const auto p = out_dir / obj_file;
            if (std::filesystem::is_regular_file(p)) {
                for (const auto& m : scan_obj_materials(p)) needed_materials.insert(m);
            }
        }
    };

    std::set<std::string> underside_built;
    auto add_underside = [&](const std::string& name, const std::string& file, btk::core::Vec3d pos, double yaw) {
        if (file.empty() || file == "Floor_Modul_18.obj") return;
        const std::string under = std::filesystem::path(file).stem().string() + "_Under.obj";
        if (!underside_built.contains(file)) {
            btk::core::MeshBuilder bottom;
            for (const auto& tri : btk::core::read_obj(out_dir / file)) {
                const auto mat = tri.material.value_or("");
                if (mat.rfind("Floor_Top", 0) != 0 && mat.rfind("Floor_Trafo", 0) != 0 &&
                    mat.rfind("Modul01_Floor", 0) != 0) {
                    continue;
                }
                const auto& p = tri.points;
                const auto normal = btk::core::v_cross(btk::core::v_sub(p[1], p[0]), btk::core::v_sub(p[2], p[0]));
                if (btk::core::v_dot(normal, normal) <= 1e-12) continue;
                const double up = tri.normals
                    ? ((*tri.normals)[0].y + (*tri.normals)[1].y + (*tri.normals)[2].y) / 3.0
                    : btk::core::obj_unit(normal).y;
                if (up <= 0.5) continue;
                auto corner = [](btk::core::Vec3d v) -> btk::core::MeshCorner {
                    return {{v.x, v.y - 5.0, v.z}, {v.x / 5.0, v.z / 5.0}, btk::core::Vec3d{0.0, -1.0, 0.0}};
                };
                bottom.add_triangle("Floor_Side", {0.0, -1.0, 0.0}, corner(p[0]), corner(p[2]), corner(p[1]));
            }
            if (bottom.face_count() == 0) return;
            bottom.write_obj(out_dir / under);
            underside_built.insert(file);
        }
        add_obj(name + "_Under", under, pos, {}, true, yaw);
        needed_materials.insert("Floor_Side");
    };

    NativeBindings native_bindings;

    // Start marker, resetpoint & pad
    const auto& st = board.tiles.at(*board.start_tile);
    const auto [sdx, sdz] = dir_vec(board.start_dir);
    const double s_heading = turn_deg_of(sdx, sdz);
    const btk::core::Vec3d s_pos{st.cx, st.cy - btk::route::kRoadAboveMarker, st.cz};
    add_obj("PS_FourFlames_01", resolve_mesh("PS_FourFlames"), s_pos, {"PS_Levelstart"}, true, s_heading - 90.0);
    add_obj("PR_Resetpoint_01", resolve_mesh("PR_Resetpoint"),
            {st.cx, st.cy - btk::route::kRoadAboveMarker + btk::route::kFirstResetAbove, st.cz},
            {"PR_Resetpoints"}, true, s_heading + 180.0);
    std::map<int, int> floor_idx_by_sec;
    if (st.native_pad == "Floor_Start") {
        const auto pad_mesh = resolve_mesh("Floor_Start");
        const double pad_turn = native_present.contains("Floor_Start") ? s_heading : 0.0;
        add_obj("A01_Floor_01", pad_mesh, s_pos, stone_floor_groups, true, pad_turn);
        collect_obj_pts(pad_mesh, s_pos, pad_turn);
        if (native_present.contains("Floor_Start")) {
            // Raised flame bowls must not be extruded as floating discs under native pads.
            needed_materials.insert("Floor_Top_Checkpoint");
        }
        floor_idx_by_sec[1] = 1;
    }

    // Checkpoints
    for (std::size_t i = 0; i < checkpoint_tiles.size(); ++i) {
        const auto* ct = checkpoint_tiles[i];
        const std::string cdir = ct->checkpoint_dir.value_or(sorted_cps[i].direction);
        const auto [cdx, cdz] = dir_vec(cdir);
        const double c_turn = turn_deg_of(cdx, cdz);
        const btk::core::Vec3d c_pos{ct->cx, ct->cy - btk::route::kRoadAboveMarker, ct->cz};
        char pc_nm[32], pr_nm[32], fl_nm[32];
        std::snprintf(pc_nm, sizeof(pc_nm), "PC_TwoFlames_%02zu", i + 1);
        std::snprintf(pr_nm, sizeof(pr_nm), "PR_Resetpoint_%02zu", i + 2);
        std::snprintf(fl_nm, sizeof(fl_nm), "A%02zu_Floor_01", i + 2);
        add_obj(pc_nm, resolve_mesh("PC_TwoFlames"), c_pos, {"PC_Checkpoints"}, true, c_turn);
        add_obj(pr_nm, resolve_mesh("PR_Resetpoint"),
                {ct->cx, ct->cy - btk::route::kRoadAboveMarker + btk::route::kResetAbove, ct->cz},
                {"PR_Resetpoints"}, true, c_turn + 180.0);
        const auto cp_mesh = resolve_mesh("Floor_Checkpoint");
        const double cp_turn = native_present.contains("Floor_Checkpoint") ? c_turn : 0.0;
        add_obj(fl_nm, cp_mesh, c_pos, stone_floor_groups, true, cp_turn);
        collect_obj_pts(cp_mesh, c_pos, cp_turn);
        if (native_present.contains("Floor_Checkpoint")) {
            needed_materials.insert("Floor_Top_Checkpoint");
        }
        native_bindings.checkpoints[ct->id] = {pc_nm, pr_nm, fl_nm};
        floor_idx_by_sec[static_cast<int>(i + 2)] = 1;
    }

    // Goal balloon (+180 deg so plank faces back toward track)
    const auto& gt = board.tiles.at(*board.goal_tile);
    const auto [gdx, gdz] = dir_vec(board.goal_dir);
    const double g_ext = tile_half_extent(gt);
    const double gx = gt.cx + gdx * (g_ext + btk::route::kBalloonReach);
    const double gz = gt.cz + gdz * (g_ext + btk::route::kBalloonReach);
    add_obj("PE_Balloon_01", resolve_mesh("PE_Balloon"), {gx, gt.cy - btk::route::kBalloonBelowRoad, gz},
            {"PE_Levelende"}, true, turn_deg_of(gdx, gdz) + 180.0);

    // Procedural floor chunks
    for (const auto& [key, mb] : floor_buckets) {
        if (mb.face_count() == 0) continue;
        const int sec = std::get<0>(key);
        for (const auto& t : btk::core::read_obj_text(mb.to_obj_text())) {
            for (const auto& p : t.points) all_pts.push_back(p);
        }
        for (const auto& chunk : mb.split()) {
            const int n = ++floor_idx_by_sec[sec];
            char fbuf[64], obuf[64];
            std::snprintf(fbuf, sizeof(fbuf), "floor_s%02d_%02d.obj", sec, n);
            std::snprintf(obuf, sizeof(obuf), "A%02d_Floor_%02d", sec, n);
            chunk.write_obj(out_dir / fbuf);
            add_obj(obuf, fbuf, {0, 0, 0}, stone_floor_groups);
            ++res.floor_chunks;
        }
    }

    // Procedural wall chunks
    std::map<int, int> wall_idx_by_sec;
    for (const auto& [key, mb] : wall_buckets) {
        if (mb.face_count() == 0) continue;
        const int sec = key.first;
        for (const auto& chunk : mb.split()) {
            const int n = ++wall_idx_by_sec[sec];
            char fbuf[64], obuf[64];
            std::snprintf(fbuf, sizeof(fbuf), "wall_s%02d_%02d.obj", sec, n);
            std::snprintf(obuf, sizeof(obuf), "A%02d_Wall_%02d", sec, n);
            chunk.write_obj(out_dir / fbuf);
            add_obj(obuf, fbuf, {0, 0, 0}, wall_groups);
            ++res.wall_chunks;
        }
    }

    // Tagged stoppers packed into <= kMaxMeshVertices chunks
    if (!tagged_stoppers.empty()) {
        std::vector<btk::core::TaggedMesh> items;
        items.reserve(tagged_stoppers.size());
        for (const auto& [oid, sm] : tagged_stoppers) {
            if (sm.face_count() > 0) items.push_back({{oid}, sm});
        }
        const auto packed = btk::core::pack_tagged_meshes(items, btk::core::kMaxMeshVertices);
        for (std::size_t sidx = 0; sidx < packed.size(); ++sidx) {
            char fbuf[64], obuf[64];
            if (sidx == 0) std::snprintf(fbuf, sizeof(fbuf), "puzzle_stoppers.obj");
            else std::snprintf(fbuf, sizeof(fbuf), "puzzle_stoppers_%02zu.obj", sidx + 1);
            std::snprintf(obuf, sizeof(obuf), "A01_Stopper_%02zu", sidx + 1);
            packed[sidx].mesh.write_obj(out_dir / fbuf);
            add_obj(obuf, fbuf, {0, 0, 0}, stopper_groups, false);
            for (const auto& oid : packed[sidx].owner_ids) {
                native_bindings.stoppers[oid].push_back(obuf);
            }
            ++res.stopper_chunks;
        }
    }

    // Fan housings (Floor_Modul_18, NO underside)
    for (std::size_t idx = 0; idx < fan_housings.size(); ++idx) {
        const auto& [pos, sec] = fan_housings[idx];
        char obuf[64];
        std::snprintf(obuf, sizeof(obuf), "A%02d_Floor_Modul_18_%02zu", sec, idx + 1);
        const auto fmesh = resolve_mesh("Floor_Modul_18");
        add_obj(obuf, fmesh, pos, stone_floor_groups);
        collect_obj_pts(fmesh, pos, 0.0);
    }
    if (!fan_housings.empty() && native_present.contains("Floor_Modul_18")) {
        needed_materials.insert("Modul18_Top");
        needed_materials.insert("Modul18_Gitter");
    }

    // Module floors (P_Modul_25, P_Modul_37)
    std::map<std::string, int> counts;
    for (const auto& mf : module_floors) {
        auto mit = mf_specs.find(mf.kind);
        if (mit == mf_specs.end()) continue;
        for (const auto& sp : mit->second) {
            if (sp.support) continue;
            const auto file = resolve_mesh(sp.name);
            if (file.empty()) continue;
            const int n = ++counts[sp.name];
            char obuf[96];
            std::snprintf(obuf, sizeof(obuf), "A%02d_%s_%02d", mf.sector, sp.name.c_str(), n);
            add_obj(obuf, file, mf.pos, sp.groups, sp.visible, mf.turn);
            if (sp.visible && std::find(sp.groups.begin(), sp.groups.end(), "Phys_Floors") != sp.groups.end()) {
                collect_obj_pts(file, mf.pos, mf.turn);
                add_underside(obuf, file, mf.pos, mf.turn);
            }
        }
    }

    // Placed elements & modules
    auto emit_placed = [&](const std::vector<PlacedObj>& list) {
        for (const auto& p : list) {
            const int n = ++counts[p.kind];
            char nm[64], sbuf[32];
            std::snprintf(nm, sizeof(nm), "%s_%02d", p.kind.c_str(), n);
            std::snprintf(sbuf, sizeof(sbuf), "Sector_%02d", p.sector);
            add_obj(nm, resolve_mesh(p.kind), p.pos, {p.kind, sbuf}, true, p.turn);
            if (p.bind_kind == "box") native_bindings.boxes[p.bind_idx] = nm;
            else if (p.bind_kind == "free_ball") native_bindings.free_balls[p.bind_key] = nm;
            else if (p.bind_kind == "latch" && !p.bind_key.empty()) native_bindings.latches[p.bind_key].push_back(nm);
        }
    };
    emit_placed(placed_elements);
    emit_placed(placed_modules);

    // Fall zones (floor surfaces + pit kill boxes)
    if (all_pts.empty()) {
        for (const auto& [_, t] : board.tiles) all_pts.push_back({t.cx, t.cy, t.cz});
    }
    auto fboxes = btk::route::compute_fall_boxes(all_pts);
    fboxes.insert(fboxes.end(), pit_fall_zones.begin(), pit_fall_zones.end());
    for (std::size_t fi = 0; fi < fboxes.size(); ++fi) {
        char fbuf[64], obuf[32];
        std::snprintf(fbuf, sizeof(fbuf), "Quader%02zu.obj", fi + 1);
        std::snprintf(obuf, sizeof(obuf), "Quader%02zu", fi + 1);
        btk::core::write_box(out_dir / fbuf, fboxes[fi]);
        add_obj(obuf, fbuf, {0, 0, 0}, {"DepthTestCubes"}, false);
    }

    // Hidden SkyLayer
    {
        double min_x = gx, max_x = gx, min_z = gz, max_z = gz, min_y = 1e30;
        for (const auto& [_, t] : board.tiles) {
            min_x = std::min(min_x, t.cx); max_x = std::max(max_x, t.cx);
            min_z = std::min(min_z, t.cz); max_z = std::max(max_z, t.cz);
            min_y = std::min(min_y, t.cy);
        }
        for (const auto& s : all_solids) min_y = std::min(min_y, s.y0);
        const auto sky_mesh = resolve_mesh("SkyLayer");
        add_obj("SkyLayer", sky_mesh, {0.5 * (min_x + max_x), min_y - btk::route::kSkyBelow, 0.5 * (min_z + max_z)},
                {}, false);
        if (native_present.contains("SkyLayer")) needed_materials.insert("SkyLayer");
    }

    // Materials (filtered to needed + FLAMES_TEXTURE rule + prune unused FLOOR_MATERIALS)
    yyjson_mut_val* mats_arr = yyjson_mut_arr(mdoc.get());
    if (auto txt = btk::core::load_asset_text("data/level_materials.json"); txt.has_value()) {
        try {
            auto pdoc = btk::core::JsonDoc::parse(*txt);
            yyjson_val* proot = pdoc.root();
            yyjson_val* preset_arr = (proot && yyjson_is_arr(proot))
                ? proot
                : (proot ? yyjson_obj_get(proot, "materials") : nullptr);
            if (preset_arr && yyjson_is_arr(preset_arr)) {
                std::size_t mi = 0, mm = 0;
                yyjson_val* mv = nullptr;
                yyjson_arr_foreach(preset_arr, mi, mm, mv) {
                    if (!yyjson_is_obj(mv)) continue;
                    auto mname = btk::core::json_str(mv, "name");
                    if (mname && needed_materials.contains(std::string(*mname))) {
                        yyjson_mut_arr_append(mats_arr, yyjson_val_mut_copy(mdoc.get(), mv));
                    }
                }
            }
        } catch (...) {
        }
    }
    if (checkpoint_tiles.empty()) {
        try {
            auto rdoc = btk::core::load_spec("game_rules");
            if (yyjson_val* mr = yyjson_obj_get(rdoc.root(), "material_roles")) {
                if (yyjson_val* ft = yyjson_obj_get(mr, "flames_texture"); ft && yyjson_is_obj(ft)) {
                    yyjson_mut_arr_append(mats_arr, yyjson_val_mut_copy(mdoc.get(), ft));
                }
            }
        } catch (...) {
        }
    }
    yyjson_mut_obj_add_val(mdoc.get(), root, "materials", mats_arr);

    yyjson_mut_val* groups_arr = yyjson_mut_arr(mdoc.get());
    for (const auto& gname : group_order) {
        yyjson_mut_val* go = yyjson_mut_obj(mdoc.get());
        yyjson_mut_obj_add_strcpy(mdoc.get(), go, "name", gname.c_str());
        yyjson_mut_arr_append(groups_arr, go);
    }
    yyjson_mut_obj_add_val(mdoc.get(), root, "groups", groups_arr);

    yyjson_mut_val* scenes = yyjson_mut_arr(mdoc.get());
    yyjson_mut_val* sc0 = yyjson_mut_obj(mdoc.get());
    yyjson_mut_obj_add_strcpy(mdoc.get(), sc0, "name", board.name.c_str());
    yyjson_mut_obj_add_val(mdoc.get(), sc0, "objects", objs);
    yyjson_mut_arr_append(scenes, sc0);
    yyjson_mut_obj_add_val(mdoc.get(), root, "scenes", scenes);

    prune_unused_floor_materials_doc(root, out_dir, gcat.floor_materials);

    res.solids_checked = all_solids.size();
    res.balloon_approach = {gx, gt.cy, gz};
    res.manifest_path = out_dir / "manifest.json";
    res.semantics_path = out_dir / "gameplay_semantics.json";
    {
        std::ofstream mf(res.manifest_path);
        mf << mdoc.dump(YYJSON_WRITE_PRETTY) << "\n";
        std::ofstream sf(res.semantics_path);
        sf << derive_board_semantics_json_impl(board, true, &native_bindings) << "\n";
        std::ofstream rsf(out_dir / "route_sectors.json");
        rsf << "[";
        for (int s = 1; s <= max_sec; ++s) {
            if (s > 1) rsf << ",";
            rsf << "{\"sector\":" << s << ",\"ball\":\"" << board.start_ball << "\"}";
        }
        rsf << "]\n";
    }
    return res;
}

} // namespace btk::rooms
