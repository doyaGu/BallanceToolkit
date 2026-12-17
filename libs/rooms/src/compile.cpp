#include "btk/rooms/compile.hpp"

#include "btk/core/embedded_assets.hpp"
#include "btk/core/geometry.hpp"
#include "btk/core/obj.hpp"
#include "btk/game/catalog.hpp"
#include "btk/kit/pieces.hpp"
#include "btk/rooms/catalog.hpp"
#include "btk/route/falls.hpp"
#include "btk/route/layout.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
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

bool is_directed_link(std::string_view kind) noexcept {
    return kind == "paper_lift" || kind == "drop";
}

bool is_open_passage(std::string_view kind) noexcept {
    return kind == "open" || kind == "lintel";
}

bool is_free_ball_passable(std::string_view kind) noexcept {
    return kind == "open" || kind == "lintel" || kind == "drawbridge" ||
           kind == "switch_bridge" || kind == "box_pit";
}

double elem_lift(std::string_view kind) noexcept {
    if (kind == "P_Box") return 2.5;
    if (kind == "P_Extra_Point") return 2.5;
    if (kind == "P_Extra_Life") return 2.56;
    if (kind.rfind("P_Ball_", 0) == 0) return 2.0;
    if (kind.rfind("P_Trafo_", 0) == 0) return 0.1;
    return 0.0;
}

} // namespace

TileNode& BoardSpec::add_tile(TileNode tile) {
    const std::string id = tile.id;
    auto [it, _] = tiles.insert_or_assign(id, std::move(tile));
    return it->second;
}

void BoardSpec::connect(LinkSpec link) {
    auto uit = tiles.find(link.u);
    auto vit = tiles.find(link.v);
    if (uit == tiles.end() || vit == tiles.end()) {
        throw std::invalid_argument("link references unknown tile: " + link.u + " -> " + link.v);
    }
    auto& tu = uit->second;
    auto& tv = vit->second;
    if (link.sector <= 0) link.sector = tu.sector;

    const std::string opp = opp_dir(link.direction);
    if (link.kind != "paper_lift") tu.open_sides.insert(link.direction);
    if (link.kind != "drop") tv.open_sides.insert(opp);
    if (link.kind == "lintel") {
        tu.lintel_sides.insert(link.direction);
        tv.lintel_sides.insert(opp);
    }
    if (link.kind == "paper_lift") tu.has_fan_hole = true;
    if (link.kind == "plates" || link.kind == "paper_slabs" || link.kind == "drawbridge" ||
        link.kind == "switch_bridge" || link.kind == "box_pit") {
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
    }
    links.push_back(std::move(link));
}

void BoardSpec::add_chute(ChuteSpec chute) {
    auto bit = tiles.find(chute.box_tile);
    if (bit == tiles.end()) throw std::invalid_argument("chute references unknown box_tile: " + chute.box_tile);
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
            t.no_walls = btk::core::json_bool(tv, "no_walls").value_or(false);
            t.bevel_entrances = btk::core::json_bool(tv, "bevel_entrances").value_or(false);
            if (auto gw = btk::core::json_num(tv, "guide_width")) t.guide_width = *gw;
            if (auto np = btk::core::json_str(tv, "native_pad")) t.native_pad = std::string(*np);
            if (auto cd = btk::core::json_str(tv, "checkpoint_dir")) t.checkpoint_dir = std::string(*cd);
            auto read_set = [&](const char* k, std::set<std::string>& dst) {
                if (yyjson_val* arr = yyjson_obj_get(tv, k); arr && yyjson_is_arr(arr)) {
                    std::size_t si = 0, sm = 0;
                    yyjson_val* sv = nullptr;
                    yyjson_arr_foreach(arr, si, sm, sv) {
                        if (yyjson_is_str(sv)) dst.insert(yyjson_get_str(sv));
                    }
                }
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
            lk.switch_side = std::string(btk::core::json_str(lv, "switch_side").value_or("right"));
            if (auto sr = btk::core::json_str(lv, "switch_room")) lk.switch_room = std::string(*sr);
            lk.sector = static_cast<int>(btk::core::json_int(lv, "sector").value_or(0));
            b.connect(std::move(lk));
        }
    }
    if (yyjson_val* cps = yyjson_obj_get(root, "checkpoints"); cps && yyjson_is_arr(cps)) {
        std::size_t i = 0, m = 0;
        yyjson_val* cv = nullptr;
        yyjson_arr_foreach(cps, i, m, cv) {
            b.checkpoints.push_back(CheckpointSpec{
                std::string(btk::core::json_str(cv, "tile").value_or("")),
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
            if (yyjson_is_str(bv)) b.box_starts.emplace_back(yyjson_get_str(bv));
            else if (yyjson_is_obj(bv)) {
                if (auto st = btk::core::json_str(bv, "start_tile")) b.box_starts.emplace_back(*st);
            }
        }
    }
    return b;
}

std::vector<std::string> check_board_runways(const BoardSpec& board, double max_pit_runway) {
    std::map<std::pair<std::string, std::string>, std::pair<std::string, const LinkSpec*>> adj;
    for (const auto& lk : board.links) {
        adj[{lk.u, lk.direction}] = {lk.v, &lk};
        if (!is_directed_link(lk.kind)) {
            adj[{lk.v, opp_dir(lk.direction)}] = {lk.u, &lk};
        }
    }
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
                if (it == adj.end() || !is_open_passage(it->second.second->kind)) break;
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
                    "pit runway from " + start_id + " (" + back_dir + ") is " +
                    std::to_string(runway) + "u > max " + std::to_string(max_pit_runway) + "u");
            }
        };
        check_side(lk.u, opp_dir(lk.direction));
        check_side(lk.v, lk.direction);
    }
    return warnings;
}

std::string derive_board_semantics_json(const BoardSpec& board, bool pretty) {
    std::map<std::pair<std::string, std::string>, std::pair<std::string, const LinkSpec*>> adj;
    for (const auto& lk : board.links) {
        adj[{lk.u, lk.direction}] = {lk.v, &lk};
        if (!is_directed_link(lk.kind)) {
            adj[{lk.v, opp_dir(lk.direction)}] = {lk.u, &lk};
        }
    }

    auto blocking_stoppers = [&](const std::string& mid, const std::string& target, std::string_view dir) {
        std::vector<std::string> out;
        const auto& tm = board.tiles.at(mid);
        const auto& tt = board.tiles.at(target);
        if (tm.stopper_sides.contains(std::string(dir))) {
            out.push_back("board/stopper/" + mid + "/" + std::string(dir));
        }
        const std::string opp = opp_dir(dir);
        if (tt.stopper_sides.contains(opp)) {
            out.push_back("board/stopper/" + target + "/" + opp);
        }
        std::sort(out.begin(), out.end());
        return out;
    };

    std::vector<PushRule> box_pushes, blocked_box_pushes, fb_pushes, blocked_fb_pushes;
    std::set<std::tuple<std::string, std::string, std::string>> seen_box;
    for (const auto& [mid, _] : board.tiles) {
        for (const char* d : {"+x", "-x", "+z", "-z"}) {
            auto pit = adj.find({mid, opp_dir(d)});
            auto nit = adj.find({mid, d});
            if (pit == adj.end() || nit == adj.end()) continue;
            const auto& [pusher, prev_lk] = pit->second;
            const auto& [target, next_lk] = nit->second;
            const auto blk = blocking_stoppers(mid, target, d);
            if (is_open_passage(prev_lk->kind) && next_lk->kind == "open") {
                if (seen_box.insert({pusher, mid, target}).second) {
                    PushRule pr{pusher, mid, target, {"Wood", "Stone"}, std::nullopt, std::nullopt, true, blk};
                    if (blk.empty()) box_pushes.push_back(std::move(pr));
                    else blocked_box_pushes.push_back(std::move(pr));
                }
            }
            if (is_free_ball_passable(prev_lk->kind) && is_free_ball_passable(next_lk->kind)) {
                PushRule pr{pusher, mid, target, {"Wood", "Stone"},
                            next_lk->latch_id ? next_lk->latch_id : prev_lk->latch_id,
                            next_lk->pit_id ? next_lk->pit_id : prev_lk->pit_id,
                            true, blk};
                if (blk.empty()) fb_pushes.push_back(std::move(pr));
                else blocked_fb_pushes.push_back(std::move(pr));
            }
        }
    }
    for (const auto& ch : board.chutes) {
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
    add_str_arr(root, "goal_allowed_balls", {"Wood", "Paper"});
    add_str_arr(root, "goal_forbidden_balls", {"Stone"});
    add_str_arr(root, "goal_preferred_balls", {"Wood"});

    // tiles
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
        yyjson_mut_arr_append(tarr, to);

        for (const auto& sd : t.stopper_sides) {
            yyjson_mut_val* so = yyjson_mut_obj(doc.get());
            const std::string seid = "board/stopper/" + tid + "/" + sd;
            yyjson_mut_obj_add_strcpy(doc.get(), so, "entity_id", seid.c_str());
            yyjson_mut_obj_add_strcpy(doc.get(), so, "tile", tid.c_str());
            yyjson_mut_obj_add_strcpy(doc.get(), so, "side", sd.c_str());
            yyjson_mut_obj_add_int(doc.get(), so, "sector", t.sector);
            yyjson_mut_arr_append(sarr, so);
        }
    }
    yyjson_mut_obj_add_val(doc.get(), root, "tiles", tarr);
    yyjson_mut_obj_add_val(doc.get(), root, "stoppers", sarr);

    // edges
    yyjson_mut_val* earr = yyjson_mut_arr(doc.get());
    for (const auto& lk : board.links) {
        yyjson_mut_val* eo = yyjson_mut_obj(doc.get());
        const std::string eid = "board/link/" + lk.u + "/" + lk.direction + "/" + lk.v;
        yyjson_mut_obj_add_strcpy(doc.get(), eo, "entity_id", eid.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), eo, "u", lk.u.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), eo, "v", lk.v.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), eo, "direction", lk.direction.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), eo, "kind", lk.kind.c_str());
        yyjson_mut_obj_add_bool(doc.get(), eo, "directed", is_directed_link(lk.kind));
        yyjson_mut_obj_add_bool(doc.get(), eo, "box_passable", lk.kind == "open");
        yyjson_mut_obj_add_bool(doc.get(), eo, "free_ball_passable", is_free_ball_passable(lk.kind));
        yyjson_mut_obj_add_int(doc.get(), eo, "sector", lk.sector);
        yyjson_mut_arr_append(earr, eo);
    }
    yyjson_mut_obj_add_val(doc.get(), root, "edges", earr);

    // boxes
    yyjson_mut_val* barr = yyjson_mut_arr(doc.get());
    for (std::size_t i = 0; i < board.box_starts.size(); ++i) {
        yyjson_mut_val* bo = yyjson_mut_obj(doc.get());
        char idb[32];
        std::snprintf(idb, sizeof(idb), "board/box/%02zu", i + 1);
        yyjson_mut_obj_add_strcpy(doc.get(), bo, "entity_id", idb);
        yyjson_mut_obj_add_strcpy(doc.get(), bo, "start_tile", board.box_starts[i].c_str());
        yyjson_mut_arr_append(barr, bo);
    }
    yyjson_mut_obj_add_val(doc.get(), root, "boxes", barr);

    // checkpoints
    yyjson_mut_val* cparr = yyjson_mut_arr(doc.get());
    for (std::size_t i = 0; i < board.checkpoints.size(); ++i) {
        const auto& cp = board.checkpoints[i];
        yyjson_mut_val* co = yyjson_mut_obj(doc.get());
        const std::string cid = "board/checkpoint/" + std::to_string(i + 1);
        yyjson_mut_obj_add_strcpy(doc.get(), co, "entity_id", cid.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), co, "tile", cp.tile_id.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), co, "direction", cp.direction.c_str());
        yyjson_mut_obj_add_int(doc.get(), co, "sector_before", cp.sector_before);
        yyjson_mut_obj_add_int(doc.get(), co, "sector_after", cp.sector_after);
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
            yyjson_mut_obj_add_bool(doc.get(), po, "player_follows", pr.player_follows);
            if (with_blk) add_str_arr(po, "blocked_by", pr.blocked_by);
            yyjson_mut_arr_append(arr, po);
        }
        yyjson_mut_obj_add_val(doc.get(), root, key, arr);
    };
    emit_pushes("box_pushes", box_pushes, false);
    emit_pushes("blocked_box_pushes", blocked_box_pushes, true);
    emit_pushes("free_ball_pushes", fb_pushes, false);
    emit_pushes("blocked_free_ball_pushes", blocked_fb_pushes, true);
    return doc.dump(pretty ? YYJSON_WRITE_PRETTY : 0);
}

CompileBoardResult compile_board(
    const BoardSpec& board,
    const std::filesystem::path& out_dir) {
    if (board.start_ball == "Stone") {
        bool has_trafo = false;
        for (const auto& [_, t] : board.tiles) {
            if (t.trafo == "Wood" || t.trafo == "Paper") has_trafo = true;
        }
        if (!has_trafo) {
            throw std::invalid_argument("Stone start_ball requires a Wood or Paper trafo before finish balloon");
        }
    }

    std::error_code ec;
    std::filesystem::remove_all(out_dir, ec);
    std::filesystem::create_directories(out_dir);

    std::map<std::tuple<int, int, std::string>, btk::core::MeshBuilder> floor_buckets;
    std::map<std::tuple<int, int, std::string>, std::vector<SolidBox>> floor_solids;
    std::map<std::pair<int, int>, btk::core::MeshBuilder> wall_buckets;
    std::vector<std::pair<std::string, btk::core::MeshBuilder>> tagged_stoppers;
    std::vector<SolidBox> all_solids;
    std::vector<btk::route::Box6> pit_fall_zones;

    struct PlacedObj {
        std::string kind;
        int sector = 1;
        btk::core::Vec3d pos{};
        double turn = 0.0;
    };
    std::vector<PlacedObj> placed_elements;
    std::vector<PlacedObj> placed_modules;

    // 1. Emit tiles (floors, walls, stoppers, fan holes, trafos)
    for (const auto& [tid, t] : board.tiles) {
        const double hs = t.size * 0.5;
        const double x0 = t.cx - hs, x1 = t.cx + hs;
        const double z0 = t.cz - hs, z1 = t.cz + hs;
        const double y = t.cy;
        const double wt = tile_wall_t(t);

        for (const auto& sd : t.stopper_sides) {
            btk::core::MeshBuilder sm;
            if (sd == "-x") add_textured_box(sm, x0, x0 + kRoomStopperT, y + kRoomStopperYBot, y + kRoomStopperYTop, z0, z1, "Floor_Stopper_Wood", "Floor_Stopper_Wood");
            else if (sd == "+x") add_textured_box(sm, x1 - kRoomStopperT, x1, y + kRoomStopperYBot, y + kRoomStopperYTop, z0, z1, "Floor_Stopper_Wood", "Floor_Stopper_Wood");
            else if (sd == "-z") add_textured_box(sm, x0, x1, y + kRoomStopperYBot, y + kRoomStopperYTop, z0, z0 + kRoomStopperT, "Floor_Stopper_Wood", "Floor_Stopper_Wood");
            else if (sd == "+z") add_textured_box(sm, x0, x1, y + kRoomStopperYBot, y + kRoomStopperYTop, z1 - kRoomStopperT, z1, "Floor_Stopper_Wood", "Floor_Stopper_Wood");
            tagged_stoppers.emplace_back("board/stopper/" + tid + "/" + sd, std::move(sm));
        }

        if (t.native_pad == "Floor_Start" || t.native_pad == "Floor_Checkpoint") continue;

        auto fkey = std::make_tuple(t.sector, t.deck, y_band_tag(y));
        auto& fm = floor_buckets[fkey];
        auto& fs = floor_solids[fkey];

        std::set<std::string> bordered;
        std::map<std::string, double> insets;
        for (const char* sd : {"+x", "-x", "+z", "-z"}) {
            if (!t.open_sides.contains(sd)) {
                bordered.insert(sd);
                insets[sd] = wt;
            }
        }

        if (t.has_fan_hole || t.trafo.has_value()) {
            const double hx0 = t.cx - 2.5, hx1 = t.cx + 2.5;
            const double hz0 = t.cz - 2.5, hz1 = t.cz + 2.5;
            add_textured_box(fm, x0, hx0, y - kRoomFloorD, y, z0, z1, t.top_mat, "Floor_Side", std::nullopt, 0.2, &fs, tid + ":W");
            add_textured_box(fm, hx1, x1, y - kRoomFloorD, y, z0, z1, t.top_mat, "Floor_Side", std::nullopt, 0.2, &fs, tid + ":E");
            add_textured_box(fm, hx0, hx1, y - kRoomFloorD, y, z0, hz0, t.top_mat, "Floor_Side", std::nullopt, 0.2, &fs, tid + ":S");
            add_textured_box(fm, hx0, hx1, y - kRoomFloorD, y, hz1, z1, t.top_mat, "Floor_Side", std::nullopt, 0.2, &fs, tid + ":N");
            if (t.has_fan_hole) {
                placed_modules.push_back({"P_Modul_18", t.sector, {t.cx, y - 0.35, t.cz}, 0.0});
            }
            if (t.trafo.has_value()) {
                btk::kit::add_pad(fm, t.cx, t.cz, y, "Floor_Trafo_" + *t.trafo);
                placed_elements.push_back({"P_Trafo_" + *t.trafo, t.sector, {t.cx, y + 0.1, t.cz}, 0.0});
            }
        } else if (t.top_mat == "Floor_Top_Flat") {
            const std::string ax(1, road_uv_axis(t));
            add_textured_box(fm, x0, x1, y - kRoomFloorD, y, z0, z1, t.top_mat, "Floor_Side", std::nullopt, 0.2, &fs, tid, ax);
        } else {
            add_bordered_floor_box(fm, x0, x1, y - kRoomFloorD, y, z0, z1, bordered, insets,
                                   t.top_mat, "Floor_Top_Border", "Floor_Top_Flat", "Floor_Side",
                                   0.2, road_uv_axis(t), &fs, tid);
        }

        if (!t.no_walls && wt > 1e-6) {
            auto& wm = wall_buckets[{t.sector, t.deck}];
            const bool has_nx = !t.open_sides.contains("-x");
            const bool has_px = !t.open_sides.contains("+x");
            if (has_nx) add_textured_box(wm, x0, x0 + wt, y, y + kRoomWallH, z0, z1, "Floor_Top_Boderless", "Floor_Side", std::nullopt, 0.2, &all_solids, tid + ":w-x");
            if (has_px) add_textured_box(wm, x1 - wt, x1, y, y + kRoomWallH, z0, z1, "Floor_Top_Boderless", "Floor_Side", std::nullopt, 0.2, &all_solids, tid + ":w+x");
            const double ix0 = x0 + (has_nx ? wt : 0.0);
            const double ix1 = x1 - (has_px ? wt : 0.0);
            if (!t.open_sides.contains("-z")) add_textured_box(wm, ix0, ix1, y, y + kRoomWallH, z0, z0 + wt, "Floor_Top_Boderless", "Floor_Side", std::nullopt, 0.2, &all_solids, tid + ":w-z");
            if (!t.open_sides.contains("+z")) add_textured_box(wm, ix0, ix1, y, y + kRoomWallH, z1 - wt, z1, "Floor_Top_Boderless", "Floor_Side", std::nullopt, 0.2, &all_solids, tid + ":w+z");
        }
    }

    // 2. Emit links
    int ramp_counter = 0;
    for (const auto& lk : board.links) {
        const auto& tu = board.tiles.at(lk.u);
        const auto& tv = board.tiles.at(lk.v);
        const auto [dx, dz] = dir_vec(lk.direction);
        const double u_ext = tile_half_extent(tu);
        const double v_ext = tile_half_extent(tv);
        const double ux = tu.cx + dx * u_ext, uz = tu.cz + dz * u_ext;
        const double vx = tv.cx - dx * v_ext, vz = tv.cz - dz * v_ext;
        const double gap = (vx - ux) * dx + (vz - uz) * dz;
        const double y = tu.cy;
        auto& wm = wall_buckets[{lk.sector, tu.deck}];

        auto emit_open = [&]() {
            if (gap <= 0.01) return;
            const bool narrow = tu.native_pad.has_value() || tv.native_pad.has_value() || tu.no_walls || tv.no_walls;
            const double w = narrow ? 5.0 : 6.5;
            if (std::abs(tu.cy - tv.cy) > 1e-3) {
                char rbuf[32];
                std::snprintf(rbuf, sizeof(rbuf), "ramp_%02d", ++ramp_counter);
                auto fkey = std::make_tuple(lk.sector, std::min(tu.deck, tv.deck), std::string(rbuf));
                add_sloped_corridor(floor_buckets[fkey], wm, ux, uz, dx, dz, gap, tu.cy, tv.cy, w, !narrow, kRoomWallH,
                                    "Floor_Top_Flat", &floor_solids[fkey], lk.u + "->" + lk.v);
            } else {
                auto fkey = std::make_tuple(lk.sector, tu.deck, y_band_tag(y));
                add_bridge_corridor(floor_buckets[fkey], wm, ux, uz, dx, dz, gap, y, w, !narrow,
                                    "Floor_Top_Flat", &floor_solids[fkey], lk.u + "->" + lk.v);
            }
        };

        if (lk.kind == "open") {
            emit_open();
        } else if (lk.kind == "lintel") {
            const double hw = tv.size * 0.5 - tile_wall_t(tv);
            add_oriented_box(wm, vx, vz, dx, dz, 0.0, 0.7, tv.cy + kRoomLintelBottom, tv.cy + kRoomWallH, -hw, hw,
                             "Floor_Wood", "Floor_Wood", &all_solids, "lintel:" + lk.u + "->" + lk.v);
            emit_open();
        } else if (lk.kind == "box_pit") {
            const double pw = kRoomPitWidth * 0.5;
            const double pit_wt = std::max(kRoomWallT, (tu.size - kRoomPitWidth) * 0.5);
            const double depth = lk.pit_capacity * kRoomBoxSize + 0.08;
            auto fkey = std::make_tuple(lk.sector, tu.deck, "pit_" + lk.pit_id.value_or(lk.u));
            add_oriented_box(floor_buckets[fkey], ux, uz, dx, dz, 0.0, gap, y - depth - 2.0, y - depth, -pw, pw,
                             "Floor_Top_Boderless", "Floor_Side", &floor_solids[fkey], "pit:" + lk.u);
            add_oriented_box(wm, ux, uz, dx, dz, 0.0, gap, y - depth, y + kRoomWallH, -pw - pit_wt, -pw,
                             "Floor_Top_Boderless", "Floor_Side", &all_solids, "pitL:" + lk.u);
            add_oriented_box(wm, ux, uz, dx, dz, 0.0, gap, y - depth, y + kRoomWallH, pw, pw + pit_wt,
                             "Floor_Top_Boderless", "Floor_Side", &all_solids, "pitR:" + lk.u);
            const double mx = ux + dx * (gap * 0.5), mz = uz + dz * (gap * 0.5);
            const double rx = dz, rz = -dx;
            const double ain = std::max(0.5, gap * 0.5 - 0.4);
            const double cin = std::max(0.5, pw - 0.4);
            double px0 = 1e30, px1 = -1e30, pz0 = 1e30, pz1 = -1e30;
            for (double a : {-ain, ain}) {
                for (double c : {-cin, cin}) {
                    const double qx = mx + dx * a + rx * c;
                    const double qz = mz + dz * a + rz * c;
                    px0 = std::min(px0, qx); px1 = std::max(px1, qx);
                    pz0 = std::min(pz0, qz); pz1 = std::max(pz1, qz);
                }
            }
            pit_fall_zones.push_back({px0, px1, y - depth - 0.5, y - 2.25, pz0, pz1});
        } else if (lk.kind == "plates") {
            const double pad = std::max(0.0, (gap - 15.33) * 0.5);
            auto fkey = std::make_tuple(lk.sector, tu.deck, y_band_tag(y));
            if (pad > 0.05) {
                add_bridge_corridor(floor_buckets[fkey], wm, ux, uz, dx, dz, pad, y, 5.0, false);
                add_bridge_corridor(floor_buckets[fkey], wm, vx - dx * pad, vz - dz * pad, dx, dz, pad, y, 5.0, false);
            }
            placed_modules.push_back({"P_Modul_29", lk.sector, {ux + dx * (pad + 6.87), y - 0.17, uz + dz * (pad + 6.87)}, turn_deg_of(dx, dz)});
        } else if (lk.kind == "paper_slabs") {
            const double need = 6.0 * lk.slab_count + 1.0;
            const double pad = std::max(0.0, (gap - need) * 0.5);
            auto fkey = std::make_tuple(lk.sector, tu.deck, y_band_tag(y));
            if (pad > 0.05) {
                add_bridge_corridor(floor_buckets[fkey], wm, ux, uz, dx, dz, pad, y, 5.0, false);
                add_bridge_corridor(floor_buckets[fkey], wm, vx - dx * pad, vz - dz * pad, dx, dz, pad, y, 5.0, false);
            }
            for (int k = 0; k < lk.slab_count; ++k) {
                const double a = pad + 1.0 + 2.5 + 6.0 * k;
                placed_modules.push_back({"P_Modul_41", lk.sector, {ux + dx * a, y, uz + dz * a}, turn_deg_of(-dx, -dz)});
            }
        } else if (lk.kind == "drawbridge") {
            const double pad = std::max(0.0, (gap - 20.0) * 0.5);
            auto fkey = std::make_tuple(lk.sector, tu.deck, y_band_tag(y));
            if (pad > 0.05) {
                add_bridge_corridor(floor_buckets[fkey], wm, ux, uz, dx, dz, pad, y, 5.0, false);
                add_bridge_corridor(floor_buckets[fkey], wm, vx - dx * pad, vz - dz * pad, dx, dz, pad, y, 5.0, false);
            }
            placed_modules.push_back({"P_Modul_25", lk.sector, {ux + dx * (pad + 5.0), y, uz + dz * (pad + 5.0)}, turn_deg_of(-dx, -dz)});
        } else if (lk.kind == "switch_bridge") {
            const double pad = std::max(0.0, (gap - 20.0) * 0.5);
            const double sign = (lk.switch_side == "right") ? 1.0 : -1.0;
            const double ox = sign * dz, oz = sign * (-dx);
            const double mx = ux + dx * (pad + 10.0), mz = uz + dz * (pad + 10.0);
            placed_modules.push_back({"P_Modul_37", lk.sector, {mx + ox * 13.77, y, mz + oz * 13.77}, turn_deg_of(ox, oz)});
        } else if (lk.kind == "paper_lift") {
            auto& uwm = wall_buckets[{tv.sector, tv.deck}];
            const double hs = tu.size * 0.5;
            const double wt = kRoomWallT;
            const double top_y = tv.cy + kRoomWallH;
            if (top_y > tu.cy + kRoomWallH + 0.05) {
                for (const char* sd : {"+x", "-x", "+z", "-z"}) {
                    const double y_hi = (lk.direction == sd) ? tv.cy : top_y;
                    if (y_hi <= tu.cy + kRoomWallH + 0.05) continue;
                    if (std::string_view(sd) == "-x") add_textured_box(uwm, tu.cx - hs, tu.cx - hs + wt, tu.cy + kRoomWallH, y_hi, tu.cz - hs, tu.cz + hs, "Floor_Top_Boderless", "Floor_Side");
                    else if (std::string_view(sd) == "+x") add_textured_box(uwm, tu.cx + hs - wt, tu.cx + hs, tu.cy + kRoomWallH, y_hi, tu.cz - hs, tu.cz + hs, "Floor_Top_Boderless", "Floor_Side");
                    else if (std::string_view(sd) == "-z") add_textured_box(uwm, tu.cx - hs + wt, tu.cx + hs - wt, tu.cy + kRoomWallH, y_hi, tu.cz - hs, tu.cz - hs + wt, "Floor_Top_Boderless", "Floor_Side");
                    else add_textured_box(uwm, tu.cx - hs + wt, tu.cx + hs - wt, tu.cy + kRoomWallH, y_hi, tu.cz + hs - wt, tu.cz + hs, "Floor_Top_Boderless", "Floor_Side");
                }
            }
            if (gap > 0.05) {
                auto fkey = std::make_tuple(tv.sector, tv.deck, y_band_tag(tv.cy));
                add_bridge_corridor(floor_buckets[fkey], uwm, ux, uz, dx, dz, gap, tv.cy, 6.5, true);
            }
        } else if (lk.kind == "drop") {
            const double lip = std::max(0.0, gap - 4.5);
            if (lip > 0.05) {
                auto fkey = std::make_tuple(lk.sector, tu.deck, y_band_tag(y));
                add_bridge_corridor(floor_buckets[fkey], wm, ux, uz, dx, dz, lip, y, 5.6, true);
            }
        }
    }

    // 3. Emit chutes
    for (const auto& ch : board.chutes) {
        const auto& tb = board.tiles.at(ch.box_tile);
        const auto& tl = board.tiles.at(ch.landing_tile);
        const auto [dx, dz] = dir_vec(ch.direction);
        const double bot = tl.cy + kRoomWallH;
        const double top = tb.cy + 4.5;
        auto& wm = wall_buckets[{ch.sector, tb.deck}];
        if (top > bot + 0.05) {
            add_oriented_box(wm, tl.cx, tl.cz, dx, dz, 3.55, 4.0, bot, top, -3.25, 3.25, "Floor_Top_Boderless", "Floor_Side");
        }
    }

    // 4. Entities (boxes, free balls, collectibles)
    for (const auto& tid : board.box_starts) {
        const auto& t = board.tiles.at(tid);
        placed_elements.push_back({"P_Box", t.sector, {t.cx, t.cy + elem_lift("P_Box"), t.cz}, 0.0});
    }
    for (const auto& fb : board.free_balls) {
        const auto& t = board.tiles.at(fb.start_room);
        placed_elements.push_back({"P_Ball_" + fb.kind, t.sector, {t.cx, t.cy + 2.0, t.cz}, 0.0});
    }
    for (const auto& tid : board.extra_points) {
        const auto& t = board.tiles.at(tid);
        placed_elements.push_back({"P_Extra_Point", t.sector, {t.cx, t.cy + elem_lift("P_Extra_Point"), t.cz}, 0.0});
    }
    for (const auto& tid : board.extra_lives) {
        const auto& t = board.tiles.at(tid);
        placed_elements.push_back({"P_Extra_Life", t.sector, {t.cx, t.cy + elem_lift("P_Extra_Life"), t.cz}, 0.0});
    }

    // 5. Anti-Z-fighting verification
    const auto overlaps = check_mesh_overlaps(all_solids);
    CompileBoardResult res;
    res.warnings = check_board_runways(board);
    for (const auto& ov : overlaps) {
        res.warnings.push_back("mesh overlap between " + ov.a + " and " + ov.b);
    }

    // 6. Write OBJs + manifest.json + gameplay_semantics.json + route_sectors.json
    btk::core::JsonMutDoc mdoc;
    yyjson_mut_val* root = yyjson_mut_obj(mdoc.get());
    yyjson_mut_doc_set_root(mdoc.get(), root);
    yyjson_mut_obj_add_int(mdoc.get(), root, "version", 1);
    yyjson_mut_val* doc_info = yyjson_mut_obj(mdoc.get());
    yyjson_mut_obj_add_strcpy(mdoc.get(), doc_info, "name", board.name.c_str());
    yyjson_mut_obj_add_str(mdoc.get(), doc_info, "kind", "objects");
    yyjson_mut_obj_add_val(mdoc.get(), root, "document", doc_info);

    yyjson_mut_val* mats_arr = yyjson_mut_arr(mdoc.get());
    if (auto txt = btk::core::load_asset_text("data/level_materials.json"); txt.has_value()) {
        try {
            auto pdoc = btk::core::JsonDoc::parse(*txt);
            if (yyjson_val* proot = pdoc.root(); proot && yyjson_is_arr(proot)) {
                std::size_t mi = 0, mm = 0;
                yyjson_val* mv = nullptr;
                yyjson_arr_foreach(proot, mi, mm, mv) {
                    yyjson_mut_arr_append(mats_arr, yyjson_val_mut_copy(mdoc.get(), mv));
                }
            }
        } catch (...) {
        }
    }
    yyjson_mut_obj_add_val(mdoc.get(), root, "materials", mats_arr);
    yyjson_mut_val* groups_arr = yyjson_mut_arr(mdoc.get());
    std::set<std::string> declared_groups;
    auto declare_group = [&](const std::string& gname) {
        if (declared_groups.insert(gname).second) {
            yyjson_mut_val* go = yyjson_mut_obj(mdoc.get());
            yyjson_mut_obj_add_strcpy(mdoc.get(), go, "name", gname.c_str());
            yyjson_mut_arr_append(groups_arr, go);
        }
    };
    for (const char* base_g : {"Phys_Floors", "Phys_FloorRails", "Phys_FloorStopper", "Shadow",
                               "DepthTestCubes", "PS_Levelstart", "PC_Checkpoints",
                               "PR_Resetpoints", "PE_Levelende", "Sound_RollID_01", "Sound_HitID_01"}) {
        declare_group(base_g);
    }
    yyjson_mut_obj_add_val(mdoc.get(), root, "groups", groups_arr);

    yyjson_mut_val* objs = yyjson_mut_arr(mdoc.get());
    std::vector<btk::core::Vec3d> all_pts;

    auto add_obj = [&](const std::string& nm, const std::string& obj_file,
                       btk::core::Vec3d pos, const std::vector<std::string>& groups,
                       bool visible = true, double turn = 0.0) {
        for (const auto& g : groups) declare_group(g);
        yyjson_mut_val* o = yyjson_mut_obj(mdoc.get());
        yyjson_mut_obj_add_strcpy(mdoc.get(), o, "name", nm.c_str());
        yyjson_mut_obj_add_str(mdoc.get(), o, "class", "CK3dObject");
        if (!obj_file.empty()) {
            yyjson_mut_val* mo = yyjson_mut_obj(mdoc.get());
            yyjson_mut_obj_add_strcpy(mdoc.get(), mo, "obj", obj_file.c_str());
            yyjson_mut_obj_add_val(mdoc.get(), o, "mesh", mo);
        }
        yyjson_mut_val* tr = yyjson_mut_obj(mdoc.get());
        yyjson_mut_val* pa = yyjson_mut_arr(mdoc.get());
        yyjson_mut_arr_add_real(mdoc.get(), pa, pos.x);
        yyjson_mut_arr_add_real(mdoc.get(), pa, pos.y);
        yyjson_mut_arr_add_real(mdoc.get(), pa, pos.z);
        yyjson_mut_obj_add_val(mdoc.get(), tr, "position", pa);
        if (std::abs(turn) > 1e-6) {
            yyjson_mut_val* ra = yyjson_mut_arr(mdoc.get());
            yyjson_mut_arr_add_real(mdoc.get(), ra, 0.0);
            yyjson_mut_arr_add_real(mdoc.get(), ra, turn);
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
    };

    std::map<int, int> floor_idx_by_sec;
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
            add_obj(obuf, fbuf, {0, 0, 0}, {"Phys_Floors", "Shadow", "Sound_RollID_01", "Sound_HitID_01"});
            ++res.floor_chunks;
        }
    }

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
            add_obj(obuf, fbuf, {0, 0, 0}, {"Phys_Floors", "Sound_RollID_01", "Sound_HitID_01"});
            ++res.wall_chunks;
        }
    }

    if (!tagged_stoppers.empty()) {
        int sidx = 0;
        for (const auto& [_, sm] : tagged_stoppers) {
            if (sm.face_count() == 0) continue;
            ++sidx;
            char fbuf[64], obuf[64];
            std::snprintf(fbuf, sizeof(fbuf), "puzzle_stoppers_%02d.obj", sidx);
            std::snprintf(obuf, sizeof(obuf), "A01_Stopper_%02d", sidx);
            sm.write_obj(out_dir / fbuf);
            add_obj(obuf, fbuf, {0, 0, 0}, {"Phys_FloorStopper"}, false);
            ++res.stopper_chunks;
        }
    }

    // Start, checkpoints, goal balloon (markers belong ONLY to their marker groups, NOT Sector_NN)
    if (board.start_tile && board.tiles.contains(*board.start_tile)) {
        const auto& st = board.tiles.at(*board.start_tile);
        const auto [dx, dz] = dir_vec(board.start_dir);
        const double hd = turn_deg_of(dx, dz);
        add_obj("PS_FourFlames_01", "", {st.cx, st.cy - btk::route::kRoadAboveMarker, st.cz},
                {"PS_Levelstart"}, true, std::fmod(hd + 270.0, 360.0));
        add_obj("PR_Resetpoint_01", "", {st.cx, st.cy - btk::route::kRoadAboveMarker + 3.65, st.cz},
                {"PR_Resetpoints"}, true, std::fmod(hd + 180.0, 360.0));
    }
    for (std::size_t i = 0; i < board.checkpoints.size(); ++i) {
        const auto& cp = board.checkpoints[i];
        if (!board.tiles.contains(cp.tile_id)) continue;
        const auto& ct = board.tiles.at(cp.tile_id);
        const auto [dx, dz] = dir_vec(cp.direction);
        const double hd = turn_deg_of(dx, dz);
        char cp_nm[32], rp_nm[32];
        std::snprintf(cp_nm, sizeof(cp_nm), "PC_TwoFlames_%02zu", i + 1);
        std::snprintf(rp_nm, sizeof(rp_nm), "PR_Resetpoint_%02zu", i + 2);
        add_obj(cp_nm, "", {ct.cx, ct.cy - btk::route::kRoadAboveMarker, ct.cz}, {"PC_Checkpoints"}, true, hd);
        add_obj(rp_nm, "", {ct.cx, ct.cy - btk::route::kRoadAboveMarker + 3.33, ct.cz}, {"PR_Resetpoints"}, true, std::fmod(hd + 180.0, 360.0));
    }
    if (board.goal_tile && board.tiles.contains(*board.goal_tile)) {
        const auto& gt = board.tiles.at(*board.goal_tile);
        const auto [dx, dz] = dir_vec(board.goal_dir);
        const double gx = gt.cx + dx * (gt.size * 0.5 + btk::route::kBalloonReach);
        const double gz = gt.cz + dz * (gt.size * 0.5 + btk::route::kBalloonReach);
        add_obj("PE_Balloon_01", "", {gx, gt.cy - btk::route::kBalloonBelowRoad, gz},
                {"PE_Levelende"}, true, turn_deg_of(dx, dz));
    }

    std::map<std::string, int> counts;
    auto emit_placed = [&](const std::vector<PlacedObj>& list) {
        for (const auto& p : list) {
            const int n = ++counts[p.kind];
            char nm[64], sbuf[32];
            std::snprintf(nm, sizeof(nm), "%s_%02d", p.kind.c_str(), n);
            std::snprintf(sbuf, sizeof(sbuf), "Sector_%02d", p.sector);
            add_obj(nm, "", p.pos, {p.kind, sbuf}, true, p.turn);
        }
    };
    emit_placed(placed_elements);
    emit_placed(placed_modules);

    // Fall zones (under-boxes + pit kill boxes)
    auto fboxes = btk::route::compute_fall_boxes(all_pts);
    fboxes.insert(fboxes.end(), pit_fall_zones.begin(), pit_fall_zones.end());
    for (std::size_t fi = 0; fi < fboxes.size(); ++fi) {
        char fbuf[64], obuf[32];
        std::snprintf(fbuf, sizeof(fbuf), "Quader%02zu.obj", fi + 1);
        std::snprintf(obuf, sizeof(obuf), "Quader%02zu", fi + 1);
        btk::route::write_box_obj(out_dir / fbuf, fboxes[fi]);
        add_obj(obuf, fbuf, {0, 0, 0}, {"DepthTestCubes"}, false);
    }

    yyjson_mut_val* scenes = yyjson_mut_arr(mdoc.get());
    yyjson_mut_val* sc0 = yyjson_mut_obj(mdoc.get());
    yyjson_mut_obj_add_strcpy(mdoc.get(), sc0, "name", board.name.c_str());
    yyjson_mut_obj_add_val(mdoc.get(), sc0, "objects", objs);
    yyjson_mut_arr_append(scenes, sc0);
    yyjson_mut_obj_add_val(mdoc.get(), root, "scenes", scenes);

    res.manifest_path = out_dir / "manifest.json";
    res.semantics_path = out_dir / "gameplay_semantics.json";
    {
        std::ofstream mf(res.manifest_path);
        mf << mdoc.dump(YYJSON_WRITE_PRETTY) << "\n";
        std::ofstream sf(res.semantics_path);
        sf << derive_board_semantics_json(board, true) << "\n";
        std::ofstream rsf(out_dir / "route_sectors.json");
        int max_sec = 1;
        for (const auto& [_, tile] : board.tiles) max_sec = std::max(max_sec, tile.sector);
        for (const auto& cp : board.checkpoints) max_sec = std::max(max_sec, cp.sector_after);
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
