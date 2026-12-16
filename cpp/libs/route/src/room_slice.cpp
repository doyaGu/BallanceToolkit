#include "layout_internal.hpp"

#include "btk/kit/pieces.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <queue>
#include <set>
#include <stdexcept>
#include <string>

namespace btk::route::detail {

namespace {

void add_box_mesh(
    btk::core::MeshBuilder& m,
    double x0, double x1,
    double y0, double y1,
    double z0, double z1,
    std::string_view top_mat,
    std::string_view side_mat) {
    if (x1 <= x0 + 1e-6 || y1 <= y0 + 1e-6 || z1 <= z0 + 1e-6) return;
    constexpr double R = btk::kit::kFloorRepeat;
    auto quad = [&](std::string_view mat,
                    btk::core::Vec3d a, btk::core::Vec3d b, btk::core::Vec3d c, btk::core::Vec3d d,
                    btk::core::Vec3d n,
                    btk::core::Vec2d ua, btk::core::Vec2d ub, btk::core::Vec2d uc, btk::core::Vec2d ud) {
        m.add_quad(mat, n, {a, ua, n}, {b, ub, n}, {c, uc, n}, {d, ud, n});
    };
    // Top (+Y, Virtools LH CCW looking down: (x0,z0),(x0,z1),(x1,z1),(x1,z0))
    quad(top_mat,
         {x0, y1, z0}, {x0, y1, z1}, {x1, y1, z1}, {x1, y1, z0}, {0, 1, 0},
         {x0 / R, z0 / R}, {x0 / R, z1 / R}, {x1 / R, z1 / R}, {x1 / R, z0 / R});
    // Bottom (-Y)
    quad(side_mat,
         {x0, y0, z0}, {x1, y0, z0}, {x1, y0, z1}, {x0, y0, z1}, {0, -1, 0},
         {x0 / R, z0 / R}, {x1 / R, z0 / R}, {x1 / R, z1 / R}, {x0 / R, z1 / R});
    // -X face
    quad(side_mat,
         {x0, y0, z1}, {x0, y1, z1}, {x0, y1, z0}, {x0, y0, z0}, {-1, 0, 0},
         {z1 / R, y0 / R}, {z1 / R, y1 / R}, {z0 / R, y1 / R}, {z0 / R, y0 / R});
    // +X face
    quad(side_mat,
         {x1, y0, z0}, {x1, y1, z0}, {x1, y1, z1}, {x1, y0, z1}, {1, 0, 0},
         {z0 / R, y0 / R}, {z0 / R, y1 / R}, {z1 / R, y1 / R}, {z1 / R, y0 / R});
    // -Z face
    quad(side_mat,
         {x0, y0, z0}, {x0, y1, z0}, {x1, y1, z0}, {x1, y0, z0}, {0, 0, -1},
         {x0 / R, y0 / R}, {x0 / R, y1 / R}, {x1 / R, y1 / R}, {x1 / R, y0 / R});
    // +Z face
    quad(side_mat,
         {x1, y0, z1}, {x1, y1, z1}, {x0, y1, z1}, {x0, y0, z1}, {0, 0, 1},
         {x1 / R, y0 / R}, {x1 / R, y1 / R}, {x0 / R, y1 / R}, {x0 / R, y0 / R});
}

std::string heading_str(btk::core::Heading2 d) {
    if (std::abs(d.x) >= std::abs(d.y)) return d.x >= 0.0 ? "+x" : "-x";
    return d.y >= 0.0 ? "+z" : "-z";
}

std::string opp_dir(std::string_view s) {
    if (s == "+x") return "-x";
    if (s == "-x") return "+x";
    if (s == "+z") return "-z";
    if (s == "-z") return "+z";
    throw std::invalid_argument("unknown room direction: " + std::string(s));
}

} // namespace

void lay_room(
    RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val* piece, TrackCursor& tr) {
    if (yyjson_obj_get(piece, "elements")) {
        throw std::invalid_argument("room piece does not accept top-level elements");
    }
    if (tr.active_run.has_value()) {
        throw std::invalid_argument("room cannot directly follow an active rail/beam");
    }
    yyjson_val* spec = yyjson_obj_get(piece, "room");
    if (!spec || !yyjson_is_obj(spec)) {
        throw std::invalid_argument("room value must be a JSON object");
    }

    const auto d_in = snap_cardinal(tr.d);
    const std::string in_dir = heading_str(d_in);
    if (!tr.free_port.has_value()) {
        open_grid_edge(sec.grids[tr.grid_idx], tr.x, tr.z, d_in, btk::kit::kFloorNarrow);
    }

    const double tile_size = btk::core::json_num(spec, "tile_size").value_or(7.5);
    const double wall_t = btk::core::json_num(spec, "wall_thickness").value_or(0.65);
    const double wall_h = btk::core::json_num(spec, "wall_height").value_or(6.5);
    if (tile_size < 5.0 - 1e-6) {
        throw std::invalid_argument("room tile_size must be >= 5.0");
    }
    if (tile_size - 2.0 * wall_t <= 4.5) {
        throw std::invalid_argument("room clear interior width (tile_size - 2*wall_thickness) must be > 4.5");
    }

    const std::string entry_id(btk::core::json_str(spec, "entry_tile").value_or(""));
    const std::string exit_id(btk::core::json_str(spec, "exit_tile").value_or(""));
    const std::string exit_dir_str(btk::core::json_str(spec, "exit_dir").value_or(in_dir));
    const auto exit_d = parse_heading_str(exit_dir_str);

    struct TileInfo {
        std::string id;
        int gx = 0;
        int gz = 0;
        std::string top_mat = "Floor_Top_Boderless";
        std::vector<std::string> stopper_sides;
        double cx = 0.0;
        double cz = 0.0;
    };
    std::map<std::string, TileInfo> tiles;
    yyjson_val* jtiles = yyjson_obj_get(spec, "tiles");
    if (!jtiles || !yyjson_is_arr(jtiles) || yyjson_arr_size(jtiles) == 0) {
        throw std::invalid_argument("room must contain at least one tile");
    }
    {
        std::size_t i = 0, m = 0;
        yyjson_val* tv = nullptr;
        yyjson_arr_foreach(jtiles, i, m, tv) {
            TileInfo ti;
            ti.id = std::string(btk::core::json_str(tv, "id").value_or("t_" + std::to_string(i)));
            ti.gx = static_cast<int>(btk::core::json_int(tv, "gx").value_or(0));
            ti.gz = static_cast<int>(btk::core::json_int(tv, "gz").value_or(0));
            ti.top_mat = std::string(btk::core::json_str(tv, "top_mat").value_or("Floor_Top_Boderless"));
            if (yyjson_val* ss = yyjson_obj_get(tv, "stopper_sides"); ss && yyjson_is_arr(ss)) {
                std::size_t si = 0, sm = 0;
                yyjson_val* sv = nullptr;
                yyjson_arr_foreach(ss, si, sm, sv) {
                    if (yyjson_is_str(sv)) ti.stopper_sides.emplace_back(yyjson_get_str(sv));
                }
            }
            tiles[ti.id] = std::move(ti);
        }
    }
    if (!tiles.contains(entry_id) || !tiles.contains(exit_id)) {
        throw std::invalid_argument("room entry_tile and exit_tile must exist in tiles");
    }

    const double edge = tr.h + btk::kit::kFloorRise;
    const double hs = tile_size * 0.5;
    const auto entry_face = at_local(tr.x, tr.z, d_in, kFunnelLength);
    const auto entry_center = at_local(entry_face.first, entry_face.second, d_in, hs);
    const int egx = tiles[entry_id].gx;
    const int egz = tiles[entry_id].gz;
    for (auto& [_, ti] : tiles) {
        ti.cx = entry_center.first + (ti.gx - egx) * tile_size;
        ti.cz = entry_center.second + (ti.gz - egz) * tile_size;
    }

    // Open sides & adjacency for shortest path length
    std::map<std::string, std::set<std::string>> open_sides;
    std::map<std::string, std::set<std::string>> portal_sides;
    std::map<std::string, std::vector<std::string>> adj;
    const std::string entry_side = opp_dir(in_dir);
    open_sides[entry_id].insert(entry_side);
    portal_sides[entry_id].insert(entry_side);
    open_sides[exit_id].insert(exit_dir_str);
    portal_sides[exit_id].insert(exit_dir_str);

    if (yyjson_val* links = yyjson_obj_get(spec, "links"); links && yyjson_is_arr(links)) {
        std::size_t li = 0, lm = 0;
        yyjson_val* lv = nullptr;
        yyjson_arr_foreach(links, li, lm, lv) {
            const std::string u(btk::core::json_str(lv, "u").value_or(""));
            const std::string v(btk::core::json_str(lv, "v").value_or(""));
            std::string dir(btk::core::json_str(lv, "dir").value_or(""));
            if (!tiles.contains(u) || !tiles.contains(v)) continue;
            if (dir.empty()) {
                const int dgx = tiles[v].gx - tiles[u].gx;
                const int dgz = tiles[v].gz - tiles[u].gz;
                if (dgx == 1) dir = "+x";
                else if (dgx == -1) dir = "-x";
                else if (dgz == 1) dir = "+z";
                else if (dgz == -1) dir = "-z";
            }
            if (!dir.empty()) {
                open_sides[u].insert(dir);
                open_sides[v].insert(opp_dir(dir));
                adj[u].push_back(v);
                adj[v].push_back(u);
            }
        }
    }

    // Entry & exit funnels
    btk::kit::add_funnel(sec.extras_mesh, entry_face.first, entry_face.second, heading_i(btk::core::back_of(d_in)), edge, std::nullopt, false);
    const auto& exit_tile = tiles.at(exit_id);
    const auto exit_face = at_local(exit_tile.cx, exit_tile.cz, exit_d, hs);
    btk::kit::add_funnel(sec.extras_mesh, exit_face.first, exit_face.second, heading_i(exit_d), edge, std::nullopt, false);

    // Emit tile floors, closed walls, and cheek jambs
    std::set<std::pair<std::string, std::string>> stoppers_seen;
    for (const auto& [tid, ti] : tiles) {
        const double x0 = ti.cx - hs, x1 = ti.cx + hs;
        const double z0 = ti.cz - hs, z1 = ti.cz + hs;
        add_box_mesh(sec.extras_mesh, x0, x1, edge - btk::kit::kFloorWall, edge, z0, z1, ti.top_mat, "Floor_Side");

        const auto& opens = open_sides[tid];
        const auto& portals = portal_sides[tid];
        const bool has_nx = !opens.contains("-x");
        const bool has_px = !opens.contains("+x");
        if (has_nx) add_box_mesh(sec.blocks_mesh, x0, x0 + wall_t, edge, edge + wall_h, z0, z1, "Floor_Top_Flat", "Floor_Side");
        if (has_px) add_box_mesh(sec.blocks_mesh, x1 - wall_t, x1, edge, edge + wall_h, z0, z1, "Floor_Top_Flat", "Floor_Side");

        const double zx0 = x0 + (has_nx ? wall_t : 0.0);
        const double zx1 = x1 - (has_px ? wall_t : 0.0);
        if (!opens.contains("-z")) add_box_mesh(sec.blocks_mesh, zx0, zx1, edge, edge + wall_h, z0, z0 + wall_t, "Floor_Top_Flat", "Floor_Side");
        if (!opens.contains("+z")) add_box_mesh(sec.blocks_mesh, zx0, zx1, edge, edge + wall_h, z1 - wall_t, z1, "Floor_Top_Flat", "Floor_Side");

        // Portal cheek jambs when tile_size > 5.0
        if (tile_size > 5.0 + 1e-6) {
            const double jamb = (tile_size - 5.0) * 0.5;
            for (const auto& ps : portals) {
                if (ps == "-x") {
                    add_box_mesh(sec.blocks_mesh, x0, x0 + wall_t, edge, edge + wall_h, z0, z0 + jamb, "Floor_Top_Flat", "Floor_Side");
                    add_box_mesh(sec.blocks_mesh, x0, x0 + wall_t, edge, edge + wall_h, z1 - jamb, z1, "Floor_Top_Flat", "Floor_Side");
                } else if (ps == "+x") {
                    add_box_mesh(sec.blocks_mesh, x1 - wall_t, x1, edge, edge + wall_h, z0, z0 + jamb, "Floor_Top_Flat", "Floor_Side");
                    add_box_mesh(sec.blocks_mesh, x1 - wall_t, x1, edge, edge + wall_h, z1 - jamb, z1, "Floor_Top_Flat", "Floor_Side");
                } else if (ps == "-z") {
                    add_box_mesh(sec.blocks_mesh, x0, x0 + jamb, edge, edge + wall_h, z0, z0 + wall_t, "Floor_Top_Flat", "Floor_Side");
                    add_box_mesh(sec.blocks_mesh, x1 - jamb, x1, edge, edge + wall_h, z0, z0 + wall_t, "Floor_Top_Flat", "Floor_Side");
                } else if (ps == "+z") {
                    add_box_mesh(sec.blocks_mesh, x0, x0 + jamb, edge, edge + wall_h, z1 - wall_t, z1, "Floor_Top_Flat", "Floor_Side");
                    add_box_mesh(sec.blocks_mesh, x1 - jamb, x1, edge, edge + wall_h, z1 - wall_t, z1, "Floor_Top_Flat", "Floor_Side");
                }
            }
        }

        for (const auto& sside : ti.stopper_sides) {
            stoppers_seen.insert({tid, sside});
        }
    }

    if (yyjson_val* jstop = yyjson_obj_get(spec, "stoppers"); jstop && yyjson_is_arr(jstop)) {
        std::size_t si = 0, sm = 0;
        yyjson_val* sv = nullptr;
        yyjson_arr_foreach(jstop, si, sm, sv) {
            const std::string tid(btk::core::json_str(sv, "tile").value_or(""));
            const std::string side(btk::core::json_str(sv, "side").value_or(""));
            if (tiles.contains(tid) && !side.empty()) stoppers_seen.insert({tid, side});
        }
    }

    for (const auto& [tid, side] : stoppers_seen) {
        const auto& ti = tiles.at(tid);
        const double x0 = ti.cx - hs, x1 = ti.cx + hs;
        const double z0 = ti.cz - hs, z1 = ti.cz + hs;
        constexpr double st = 0.3;
        if (side == "-x") add_box_mesh(sec.stopper_mesh, x0, x0 + st, edge + 0.1, edge + 4.5, z0, z1, "Floor_Stopper_Wood", "Floor_Stopper_Wood");
        else if (side == "+x") add_box_mesh(sec.stopper_mesh, x1 - st, x1, edge + 0.1, edge + 4.5, z0, z1, "Floor_Stopper_Wood", "Floor_Stopper_Wood");
        else if (side == "-z") add_box_mesh(sec.stopper_mesh, x0, x1, edge + 0.1, edge + 4.5, z0, z0 + st, "Floor_Stopper_Wood", "Floor_Stopper_Wood");
        else if (side == "+z") add_box_mesh(sec.stopper_mesh, x0, x1, edge + 0.1, edge + 4.5, z1 - st, z1, "Floor_Stopper_Wood", "Floor_Stopper_Wood");
    }

    if (yyjson_val* jboxes = yyjson_obj_get(spec, "boxes"); jboxes && yyjson_is_arr(jboxes)) {
        std::size_t bi = 0, bm = 0;
        yyjson_val* bv = nullptr;
        yyjson_arr_foreach(jboxes, bi, bm, bv) {
            const std::string tid(btk::core::json_str(bv, "tile").value_or(""));
            auto it = tiles.find(tid);
            if (it == tiles.end()) continue;
            layout.elements.push_back(PlacedElement{
                "P_Box", sec_idx, {it->second.cx, edge + 2.5, it->second.cz}, 0.0});
        }
    }

    // Save the same coordinates used for physical placement, including the room's global offset.
    btk::core::JsonMutDoc semantics;
    auto doc = semantics.get();
    auto room = yyjson_mut_obj(doc);
    yyjson_mut_doc_set_root(doc, room);
    std::string id(btk::core::json_str(piece, "id").value_or(""));
    if (id.empty()) id = "sector/" + std::to_string(sec_idx) + "/room/" + std::to_string(layout.room_semantics.size() + 1);
    yyjson_mut_obj_add_strcpy(doc, room, "entity_id", id.c_str());
    yyjson_mut_obj_add_int(doc, room, "sector", sec_idx);
    yyjson_mut_obj_add_strcpy(doc, room, "entry_tile", entry_id.c_str());
    yyjson_mut_obj_add_strcpy(doc, room, "exit_tile", exit_id.c_str());
    auto centres = yyjson_mut_obj_add_arr(doc, room, "tiles");
    auto edges = yyjson_mut_obj_add_arr(doc, room, "player_edges");
    auto pushes = yyjson_mut_obj_add_arr(doc, room, "legal_box_pushes");
    auto box_count = std::count_if(layout.elements.begin(),layout.elements.end(),[](const auto& e){return e.kind=="P_Box";});
    box_count -= static_cast<decltype(box_count)>(yyjson_arr_size(yyjson_obj_get(spec,"boxes")));
    auto boxes = yyjson_mut_obj_add_arr(doc, room, "boxes");
    auto position = [&](yyjson_mut_val* obj, const char* key, const TileInfo& t, double lift) {
        auto a = yyjson_mut_obj_add_arr(doc, obj, key);
        for (double v : {t.cx, edge + lift, t.cz}) yyjson_mut_arr_add_real(doc, a, v);
    };
    for (const auto& [tid, t] : tiles) {
        auto tile = yyjson_mut_arr_add_obj(doc, centres);
        yyjson_mut_obj_add_strcpy(doc, tile, "local_id", tid.c_str());
        position(tile, "center", t, 0);
        for (const auto& dest : adj[tid]) {
            auto e = yyjson_mut_arr_add_obj(doc, edges);
            yyjson_mut_obj_add_strcpy(doc, e, "from_tile", tid.c_str());
            yyjson_mut_obj_add_strcpy(doc, e, "to_tile", dest.c_str());
            for (const auto& stand : adj[tid]) {
                if (tiles.at(stand).gx + tiles.at(dest).gx != 2*t.gx ||
                    tiles.at(stand).gz + tiles.at(dest).gz != 2*t.gz) continue;
                auto push = yyjson_mut_arr_add_obj(doc, pushes);
                yyjson_mut_obj_add_strcpy(doc, push, "stand_tile", stand.c_str());
                yyjson_mut_obj_add_strcpy(doc, push, "from_tile", tid.c_str());
                yyjson_mut_obj_add_strcpy(doc, push, "to_tile", dest.c_str());
            }
        }
    }
    size_t index, count;
    yyjson_val* box;
    yyjson_arr_foreach(yyjson_obj_get(spec, "boxes"), index, count, box) {
        std::string tile(btk::core::json_str(box, "tile").value_or(""));
        auto b = yyjson_mut_arr_add_obj(doc, boxes);
        auto bid = id + "/box/" + std::string(btk::core::json_str(box, "id").value_or(std::to_string(index)));
        yyjson_mut_obj_add_strcpy(doc, b, "entity_id", bid.c_str());
        ++box_count;
        auto native = std::string(box_count<10?"P_Box_0":"P_Box_")+std::to_string(box_count);
        yyjson_mut_obj_add_strcpy(doc,b,"native_name",native.c_str());
        yyjson_mut_obj_add_strcpy(doc, b, "start_tile", tile.c_str());
        position(b, "spawn_position", tiles.at(tile), 2.5);
    }
    layout.room_semantics.push_back(semantics.dump(false));

    // BFS shortest path length in tiles for distance bookkeeping
    int shortest_steps = 1;
    {
        std::map<std::string, int> dist{{entry_id, 0}};
        std::queue<std::string> q;
        q.push(entry_id);
        while (!q.empty()) {
            auto u = q.front(); q.pop();
            if (u == exit_id) { shortest_steps = std::max(1, dist[u]); break; }
            for (const auto& v : adj[u]) {
                if (!dist.contains(v)) { dist[v] = dist[u] + 1; q.push(v); }
            }
        }
    }

    const double base_dist = tr.free_port.has_value() ? tr.free_port->distance : 0.0;
    const auto exit_p = at_local(exit_face.first, exit_face.second, exit_d, kFunnelLength);
    tr.x = exit_p.first;
    tr.z = exit_p.second;
    tr.d = exit_d;
    tr.h = edge - btk::kit::kFloorRise;
    tr.width = btk::kit::kFloorNarrow;
    tr.floor = FloorKind::Road;
    tr.slope = 0.0;
    Port p;
    p.role = "exit";
    p.position = {tr.x, tr.h, tr.z};
    p.heading = exit_d;
    p.section = PortSection{};
    p.distance = base_dist + 10.0 + shortest_steps * tile_size;
    p.slope = 0.0;
    tr.free_port = p;
    record_point(layout, entry_center.first, tr.h, entry_center.second);
    record_point(layout, tr.x, tr.h, tr.z);
}

} // namespace btk::route::detail
