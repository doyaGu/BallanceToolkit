#include "layout_internal.hpp"

#include "btk/kit/pieces.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <initializer_list>
#include <map>
#include <optional>
#include <queue>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace btk::route::detail {

namespace {

bool is_valid_room_id(std::string_view s) noexcept {
    if (s.empty()) return false;
    auto is_alnum = [](unsigned char c) {
        return std::isalnum(c) != 0;
    };
    if (!is_alnum(static_cast<unsigned char>(s.front()))) return false;
    for (std::size_t i = 1; i < s.size(); ++i) {
        const unsigned char c = static_cast<unsigned char>(s[i]);
        if (!is_alnum(c) && c != '_' && c != '.' && c != '-') return false;
    }
    return true;
}

std::string validate_id(yyjson_val* val, std::string_view label) {
    if (!val || !yyjson_is_str(val)) {
        throw std::invalid_argument(std::string(label) + " must be a non-empty stable identifier");
    }
    const std::string s(yyjson_get_str(val), yyjson_get_len(val));
    if (!is_valid_room_id(s)) {
        throw std::invalid_argument(std::string(label) + " must be a non-empty stable identifier, got '" + s + "'");
    }
    return s;
}

std::string validate_dir(yyjson_val* val, std::string_view label) {
    if (!val || !yyjson_is_str(val)) {
        throw std::invalid_argument(std::string(label) + " must be one of +x, -x, +z, -z");
    }
    const std::string s(yyjson_get_str(val), yyjson_get_len(val));
    if (s != "+x" && s != "-x" && s != "+z" && s != "-z") {
        throw std::invalid_argument(std::string(label) + " must be one of +x, -x, +z, -z, got '" + s + "'");
    }
    return s;
}

double validate_finite_positive(yyjson_val* val, std::string_view label) {
    if (!val || yyjson_is_bool(val) || !yyjson_is_num(val)) {
        throw std::invalid_argument(std::string(label) + " must be a finite number");
    }
    const double fv = yyjson_get_num(val);
    if (!std::isfinite(fv)) {
        throw std::invalid_argument(std::string(label) + " must be a finite number");
    }
    if (fv <= 0.0) {
        throw std::invalid_argument(std::string(label) + " must be positive");
    }
    return fv;
}

void check_allowed_keys(yyjson_val* obj, std::initializer_list<std::string_view> allowed, std::string_view label) {
    std::vector<std::string> unknown;
    yyjson_obj_iter it = yyjson_obj_iter_with(obj);
    yyjson_val* key = nullptr;
    while ((key = yyjson_obj_iter_next(&it)) != nullptr) {
        const std::string_view ks(yyjson_get_str(key), yyjson_get_len(key));
        bool ok = false;
        for (const auto ak : allowed) {
            if (ks == ak) {
                ok = true;
                break;
            }
        }
        if (!ok) unknown.emplace_back(ks);
    }
    if (!unknown.empty()) {
        std::sort(unknown.begin(), unknown.end());
        std::string msg = std::string(label) + " has unknown fields: ";
        for (std::size_t i = 0; i < unknown.size(); ++i) {
            if (i > 0) msg += ", ";
            msg += unknown[i];
        }
        throw std::invalid_argument(msg);
    }
}

std::pair<int, int> dir_vec(std::string_view s) {
    if (s == "+x") return {1, 0};
    if (s == "-x") return {-1, 0};
    if (s == "+z") return {0, 1};
    if (s == "-z") return {0, -1};
    throw std::invalid_argument("unknown room direction: " + std::string(s));
}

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

void write_port_json(yyjson_mut_doc* doc, yyjson_mut_val* parent, const char* key, const Port& port) {
    yyjson_mut_val* obj = yyjson_mut_obj_add_obj(doc, parent, key);
    yyjson_mut_obj_add_strcpy(doc, obj, "role", port.role.c_str());
    yyjson_mut_val* pos = yyjson_mut_obj_add_arr(doc, obj, "position");
    yyjson_mut_arr_add_real(doc, pos, port.position.x);
    yyjson_mut_arr_add_real(doc, pos, port.position.y);
    yyjson_mut_arr_add_real(doc, pos, port.position.z);
    yyjson_mut_val* hd = yyjson_mut_obj_add_arr(doc, obj, "heading");
    yyjson_mut_arr_add_real(doc, hd, port.heading.x);
    yyjson_mut_arr_add_real(doc, hd, port.heading.y);
    yyjson_mut_obj_add_real(doc, obj, "distance", port.distance);
    yyjson_mut_obj_add_real(doc, obj, "slope", port.slope);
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
    check_allowed_keys(
        spec,
        {"tile_size", "wall_thickness", "wall_height", "entry_tile", "exit_tile", "exit_dir", "tiles", "links", "boxes", "stoppers"},
        "room");

    std::string room_id(btk::core::json_str(piece, "id").value_or(""));
    if (room_id.empty()) {
        room_id = "sector/" + std::to_string(sec_idx) + "/room/" + std::to_string(layout.room_semantics.size() + 1);
    }

    const auto d_in = snap_cardinal(tr.d);
    const std::string in_dir = heading_str(d_in);
    if (tr.free_port.has_value()) {
        if (tr.free_port->section.kind != "floor") {
            throw std::invalid_argument("room must connect to a standard floor port, not a rail");
        }
    } else {
        if ((tr.floor != FloorKind::Road && tr.floor != FloorKind::Turn &&
             tr.floor != FloorKind::Module && tr.floor != FloorKind::Trafo) ||
            std::abs(tr.width - btk::kit::kFloorNarrow) > 1e-6) {
            throw std::invalid_argument("room must leave a narrow road or matching standard floor port");
        }
        open_grid_edge(sec.grids[tr.grid_idx], tr.x, tr.z, d_in, btk::kit::kFloorNarrow);
    }

    const double base_dist = tr.free_port.has_value() ? tr.free_port->distance : 0.0;
    Port entry_port;
    entry_port.role = "entry";
    entry_port.position = {tr.x, tr.h, tr.z};
    entry_port.heading = d_in;
    entry_port.section = PortSection{};
    entry_port.distance = base_dist;
    entry_port.slope = 0.0;

    yyjson_val* j_tile_size = yyjson_obj_get(spec, "tile_size");
    yyjson_val* j_wall_t = yyjson_obj_get(spec, "wall_thickness");
    yyjson_val* j_wall_h = yyjson_obj_get(spec, "wall_height");
    const double tile_size = j_tile_size ? validate_finite_positive(j_tile_size, "room.tile_size") : 7.5;
    const double wall_t = j_wall_t ? validate_finite_positive(j_wall_t, "room.wall_thickness") : 0.65;
    const double wall_h = j_wall_h ? validate_finite_positive(j_wall_h, "room.wall_height") : 6.5;
    if (tile_size < btk::kit::kFloorNarrow - 1e-6) {
        throw std::invalid_argument("room tile_size must be >= 5.0");
    }
    if (tile_size - 2.0 * wall_t <= 4.5) {
        throw std::invalid_argument("room clear interior width (tile_size - 2*wall_thickness) must be > 4.5");
    }

    yyjson_val* jtiles = yyjson_obj_get(spec, "tiles");
    if (!jtiles || !yyjson_is_arr(jtiles) || yyjson_arr_size(jtiles) == 0) {
        throw std::invalid_argument("room.tiles must be a non-empty list");
    }

    struct TileInfo {
        std::string local_id;
        std::string entity_id;
        int gx = 0;
        int gz = 0;
        std::string top_mat = "Floor_Top_Boderless";
        double cx = 0.0;
        double cz = 0.0;
        std::array<double, 6> bounds{};
        std::set<std::string> open_sides;
        std::set<std::string> portal_sides;
        std::set<std::string> stopper_sides;
    };

    struct StopperRecord {
        std::string entity_id;
        std::string local_id;
        std::string tile;
        std::string side;
        std::array<double, 6> bounds{};
    };

    struct LinkRecord {
        std::string entity_id;
        std::string local_id;
        std::string u;
        std::string v;
        std::string dir;
        std::string kind;
    };

    struct BoxRecord {
        std::string entity_id;
        std::string local_id;
        std::string start_tile;
        std::array<double, 3> spawn_position{};
        std::string native_name;
    };

    std::map<std::string, TileInfo> tiles;
    std::vector<std::string> tile_order;
    std::set<std::pair<int, int>> coords_used;
    std::vector<StopperRecord> stopper_records;
    std::set<std::string> seen_stopper_ids;

    std::size_t ti_idx = 0, ti_max = 0;
    yyjson_val* tv = nullptr;
    yyjson_arr_foreach(jtiles, ti_idx, ti_max, tv) {
        if (!yyjson_is_obj(tv)) {
            throw std::invalid_argument("room.tiles[" + std::to_string(ti_idx) + "] must be an object");
        }
        check_allowed_keys(tv, {"id", "gx", "gz", "stopper_sides", "top_mat"}, "room.tiles[" + std::to_string(ti_idx) + "]");
        const std::string tid = validate_id(yyjson_obj_get(tv, "id"), "room.tiles[" + std::to_string(ti_idx) + "].id");
        if (tiles.contains(tid)) {
            throw std::invalid_argument("duplicate room tile id: '" + tid + "'");
        }
        yyjson_val* jgx = yyjson_obj_get(tv, "gx");
        yyjson_val* jgz = yyjson_obj_get(tv, "gz");
        if (!jgx || !jgz || yyjson_is_bool(jgx) || yyjson_is_bool(jgz) || !yyjson_is_int(jgx) || !yyjson_is_int(jgz)) {
            throw std::invalid_argument("room.tiles[" + std::to_string(ti_idx) + "] gx and gz must be integers");
        }
        const int gx = static_cast<int>(yyjson_get_sint(jgx));
        const int gz = static_cast<int>(yyjson_get_sint(jgz));
        if (!coords_used.emplace(gx, gz).second) {
            throw std::invalid_argument("duplicate room tile coordinates (" + std::to_string(gx) + ", " + std::to_string(gz) + ")");
        }

        TileInfo info;
        info.local_id = tid;
        info.entity_id = room_id + "/tile/" + tid;
        info.gx = gx;
        info.gz = gz;
        if (yyjson_val* jtop = yyjson_obj_get(tv, "top_mat")) {
            if (!yyjson_is_str(jtop) || yyjson_get_len(jtop) == 0) {
                throw std::invalid_argument("room.tiles[" + std::to_string(ti_idx) + "].top_mat must be a non-empty string");
            }
            info.top_mat.assign(yyjson_get_str(jtop), yyjson_get_len(jtop));
        }

        if (yyjson_val* jss = yyjson_obj_get(tv, "stopper_sides")) {
            if (!yyjson_is_arr(jss)) {
                throw std::invalid_argument("room.tiles[" + std::to_string(ti_idx) + "].stopper_sides must be a list");
            }
            std::size_t si = 0, sm = 0;
            yyjson_val* sv = nullptr;
            yyjson_arr_foreach(jss, si, sm, sv) {
                const std::string sname = validate_dir(sv, "room.tiles[" + std::to_string(ti_idx) + "].stopper_sides");
                if (info.stopper_sides.insert(sname).second) {
                    const std::string local_sid = tid + ":" + sname;
                    seen_stopper_ids.insert(local_sid);
                    stopper_records.push_back(StopperRecord{
                        room_id + "/stopper/" + local_sid,
                        local_sid,
                        tid,
                        sname,
                        {},
                    });
                }
            }
        }
        tile_order.push_back(tid);
        tiles.emplace(tid, std::move(info));
    }

    const std::string entry_id = validate_id(yyjson_obj_get(spec, "entry_tile"), "room.entry_tile");
    const std::string exit_id = validate_id(yyjson_obj_get(spec, "exit_tile"), "room.exit_tile");
    if (!tiles.contains(entry_id)) {
        throw std::invalid_argument("room.entry_tile '" + entry_id + "' not found in room.tiles");
    }
    if (!tiles.contains(exit_id)) {
        throw std::invalid_argument("room.exit_tile '" + exit_id + "' not found in room.tiles");
    }

    std::string exit_dir_str = in_dir;
    if (yyjson_val* jexit_dir = yyjson_obj_get(spec, "exit_dir")) {
        exit_dir_str = validate_dir(jexit_dir, "room.exit_dir");
    }
    const auto exit_d = parse_heading_str(exit_dir_str);

    if (yyjson_val* jstop = yyjson_obj_get(spec, "stoppers")) {
        if (!yyjson_is_arr(jstop)) {
            throw std::invalid_argument("room.stoppers must be a list");
        }
        std::size_t si = 0, sm = 0;
        yyjson_val* sv = nullptr;
        yyjson_arr_foreach(jstop, si, sm, sv) {
            if (!yyjson_is_obj(sv)) {
                throw std::invalid_argument("room.stoppers[" + std::to_string(si) + "] must be an object");
            }
            check_allowed_keys(sv, {"id", "tile", "side"}, "room.stoppers[" + std::to_string(si) + "]");
            const std::string sid = validate_id(yyjson_obj_get(sv, "id"), "room.stoppers[" + std::to_string(si) + "].id");
            if (seen_stopper_ids.contains(sid)) {
                throw std::invalid_argument("duplicate room stopper id: '" + sid + "'");
            }
            const std::string tid = validate_id(yyjson_obj_get(sv, "tile"), "room.stoppers[" + std::to_string(si) + "].tile");
            if (!tiles.contains(tid)) {
                throw std::invalid_argument("room.stoppers[" + std::to_string(si) + "] references unknown tile '" + tid + "'");
            }
            const std::string sname = validate_dir(yyjson_obj_get(sv, "side"), "room.stoppers[" + std::to_string(si) + "].side");
            seen_stopper_ids.insert(sid);
            tiles.at(tid).stopper_sides.insert(sname);
            stopper_records.push_back(StopperRecord{
                room_id + "/stopper/" + sid,
                sid,
                tid,
                sname,
                {},
            });
        }
    }

    std::vector<LinkRecord> compiled_links;
    std::set<std::string> seen_link_ids;
    std::map<std::pair<std::string, std::string>, std::pair<std::string, std::size_t>> adj_dir;
    std::map<std::string, std::vector<std::string>> adj_graph;

    if (yyjson_val* links = yyjson_obj_get(spec, "links")) {
        if (!yyjson_is_arr(links)) {
            throw std::invalid_argument("room.links must be a list");
        }
        std::size_t li = 0, lm = 0;
        yyjson_val* lv = nullptr;
        yyjson_arr_foreach(links, li, lm, lv) {
            if (!yyjson_is_obj(lv)) {
                throw std::invalid_argument("room.links[" + std::to_string(li) + "] must be an object");
            }
            check_allowed_keys(lv, {"id", "u", "v", "dir", "kind"}, "room.links[" + std::to_string(li) + "]");
            const std::string u = validate_id(yyjson_obj_get(lv, "u"), "room.links[" + std::to_string(li) + "].u");
            const std::string v = validate_id(yyjson_obj_get(lv, "v"), "room.links[" + std::to_string(li) + "].v");
            if (!tiles.contains(u) || !tiles.contains(v)) {
                throw std::invalid_argument("room.links[" + std::to_string(li) + "] references unknown tile (" + u + ", " + v + ")");
            }
            const auto& tu = tiles.at(u);
            const auto& tv = tiles.at(v);
            std::string dname;
            if (yyjson_val* jdir = yyjson_obj_get(lv, "dir")) {
                dname = validate_dir(jdir, "room.links[" + std::to_string(li) + "].dir");
            } else {
                const int dgx = tv.gx - tu.gx;
                const int dgz = tv.gz - tu.gz;
                if (dgx == 1 && dgz == 0) dname = "+x";
                else if (dgx == -1 && dgz == 0) dname = "-x";
                else if (dgx == 0 && dgz == 1) dname = "+z";
                else if (dgx == 0 && dgz == -1) dname = "-z";
                else throw std::invalid_argument("room.links[" + std::to_string(li) + "].dir missing and endpoints are not cardinal neighbors");
            }
            const auto [dx, dz] = dir_vec(dname);
            if (tv.gx - tu.gx != dx || tv.gz - tu.gz != dz) {
                throw std::invalid_argument(
                    "room.links[" + std::to_string(li) + "] (" + u + " -> " + v + " dir=" + dname +
                    ") does not match grid coordinates");
            }
            std::string lkind = "push_opening";
            if (yyjson_val* jkind = yyjson_obj_get(lv, "kind")) {
                if (!yyjson_is_str(jkind)) {
                    throw std::invalid_argument("room.links[" + std::to_string(li) + "].kind must be a string");
                }
                lkind.assign(yyjson_get_str(jkind), yyjson_get_len(jkind));
                if (lkind != "open" && lkind != "push_opening") {
                    throw std::invalid_argument("room.links[" + std::to_string(li) + "].kind must be open or push_opening, got '" + lkind + "'");
                }
            }
            std::string local_lid;
            if (yyjson_val* jlid = yyjson_obj_get(lv, "id")) {
                local_lid = validate_id(jlid, "room.links[" + std::to_string(li) + "].id");
            } else {
                local_lid = u + "_to_" + v;
            }
            if (!seen_link_ids.insert(local_lid).second) {
                throw std::invalid_argument("duplicate room link id: '" + local_lid + "'");
            }
            const std::string opp = opp_dir(dname);
            if (adj_dir.contains({u, dname}) || adj_dir.contains({v, opp})) {
                throw std::invalid_argument("duplicate link on edge (" + u + ", " + dname + ") <-> (" + v + ", " + opp + ")");
            }

            const std::size_t rec_idx = compiled_links.size();
            compiled_links.push_back(LinkRecord{
                room_id + "/link/" + local_lid,
                local_lid,
                u,
                v,
                dname,
                lkind,
            });
            adj_dir[{u, dname}] = {v, rec_idx};
            adj_dir[{v, opp}] = {u, rec_idx};
            adj_graph[u].push_back(v);
            adj_graph[v].push_back(u);
            tiles.at(u).open_sides.insert(dname);
            tiles.at(v).open_sides.insert(opp);
        }
    }

    // Verify entry_tile can reach exit_tile through authored links before emitting geometry
    std::vector<std::string> tile_path;
    {
        if (entry_id == exit_id) {
            tile_path.push_back(entry_id);
        } else {
            std::map<std::string, std::string> parent;
            std::queue<std::string> q;
            parent[entry_id] = "";
            q.push(entry_id);
            bool found = false;
            while (!q.empty() && !found) {
                const auto u = q.front();
                q.pop();
                for (const auto& v : adj_graph[u]) {
                    if (!parent.contains(v)) {
                        parent[v] = u;
                        if (v == exit_id) {
                            found = true;
                            break;
                        }
                        q.push(v);
                    }
                }
            }
            if (!found) {
                throw std::invalid_argument(
                    "room " + room_id + ": exit_tile '" + exit_id + "' is unreachable from entry_tile '" + entry_id + "' via room.links");
            }
            for (std::string cur = exit_id; !cur.empty(); cur = parent[cur]) {
                tile_path.push_back(cur);
            }
            std::reverse(tile_path.begin(), tile_path.end());
        }
    }

    struct BoxSpec {
        std::string id;
        std::string tile;
    };
    std::vector<BoxSpec> box_specs;
    if (yyjson_val* jboxes = yyjson_obj_get(spec, "boxes")) {
        if (!yyjson_is_arr(jboxes)) {
            throw std::invalid_argument("room.boxes must be a list");
        }
        std::set<std::string> seen_box_ids;
        std::set<std::string> box_tiles_used;
        std::size_t bi = 0, bm = 0;
        yyjson_val* bv = nullptr;
        yyjson_arr_foreach(jboxes, bi, bm, bv) {
            if (!yyjson_is_obj(bv)) {
                throw std::invalid_argument("room.boxes[" + std::to_string(bi) + "] must be an object");
            }
            check_allowed_keys(bv, {"id", "tile"}, "room.boxes[" + std::to_string(bi) + "]");
            const std::string bid = validate_id(yyjson_obj_get(bv, "id"), "room.boxes[" + std::to_string(bi) + "].id");
            if (!seen_box_ids.insert(bid).second) {
                throw std::invalid_argument("duplicate room box id: '" + bid + "'");
            }
            const std::string btile = validate_id(yyjson_obj_get(bv, "tile"), "room.boxes[" + std::to_string(bi) + "].tile");
            if (!tiles.contains(btile)) {
                throw std::invalid_argument("room.boxes[" + std::to_string(bi) + "] references unknown tile '" + btile + "'");
            }
            if (!box_tiles_used.insert(btile).second) {
                throw std::invalid_argument("multiple boxes start on the same tile '" + btile + "'");
            }
            box_specs.push_back({bid, btile});
        }
    }

    // Open entry and exit portal sides (with 5-wide portal mouth cheek jambs)
    const std::string entry_side = opp_dir(in_dir);
    tiles.at(entry_id).open_sides.insert(entry_side);
    tiles.at(entry_id).portal_sides.insert(entry_side);
    tiles.at(exit_id).open_sides.insert(exit_dir_str);
    tiles.at(exit_id).portal_sides.insert(exit_dir_str);

    // Compute world coordinates
    const double edge = tr.h + btk::kit::kFloorRise;
    const double hs = tile_size * 0.5;
    const auto entry_face = at_local(tr.x, tr.z, d_in, kFunnelLength);
    const auto entry_center = at_local(entry_face.first, entry_face.second, d_in, hs);
    const int egx = tiles.at(entry_id).gx;
    const int egz = tiles.at(entry_id).gz;

    // Entry funnel
    btk::kit::add_funnel(sec.extras_mesh, entry_face.first, entry_face.second, heading_i(btk::core::back_of(d_in)), edge, std::nullopt, false);

    // Emit tile floors, closed walls, and cheek jambs
    for (const auto& tid : tile_order) {
        auto& ti = tiles.at(tid);
        ti.cx = entry_center.first + (ti.gx - egx) * tile_size;
        ti.cz = entry_center.second + (ti.gz - egz) * tile_size;
        const double x0 = ti.cx - hs, x1 = ti.cx + hs;
        const double z0 = ti.cz - hs, z1 = ti.cz + hs;
        ti.bounds = {x0, x1, edge - btk::kit::kFloorWall, edge, z0, z1};
        add_box_mesh(sec.extras_mesh, x0, x1, edge - btk::kit::kFloorWall, edge, z0, z1, ti.top_mat, "Floor_Side");

        const auto& opens = ti.open_sides;
        const auto& portals = ti.portal_sides;
        const bool has_nx = !opens.contains("-x");
        const bool has_px = !opens.contains("+x");
        if (has_nx) add_box_mesh(sec.blocks_mesh, x0, x0 + wall_t, edge, edge + wall_h, z0, z1, "Floor_Top_Flat", "Floor_Side");
        if (has_px) add_box_mesh(sec.blocks_mesh, x1 - wall_t, x1, edge, edge + wall_h, z0, z1, "Floor_Top_Flat", "Floor_Side");

        const double zx0 = x0 + (has_nx ? wall_t : 0.0);
        const double zx1 = x1 - (has_px ? wall_t : 0.0);
        if (!opens.contains("-z")) add_box_mesh(sec.blocks_mesh, zx0, zx1, edge, edge + wall_h, z0, z0 + wall_t, "Floor_Top_Flat", "Floor_Side");
        if (!opens.contains("+z")) add_box_mesh(sec.blocks_mesh, zx0, zx1, edge, edge + wall_h, z1 - wall_t, z1, "Floor_Top_Flat", "Floor_Side");

        // Portal cheek jambs when tile_size > 5.0
        if (tile_size > btk::kit::kFloorNarrow + 1e-4) {
            const double half_mouth = btk::kit::kFloorNarrow * 0.5;
            for (const auto& ps : portals) {
                if (ps == "-x") {
                    add_box_mesh(sec.blocks_mesh, x0, x0 + wall_t, edge, edge + wall_h, z0, ti.cz - half_mouth, "Floor_Top_Flat", "Floor_Side");
                    add_box_mesh(sec.blocks_mesh, x0, x0 + wall_t, edge, edge + wall_h, ti.cz + half_mouth, z1, "Floor_Top_Flat", "Floor_Side");
                } else if (ps == "+x") {
                    add_box_mesh(sec.blocks_mesh, x1 - wall_t, x1, edge, edge + wall_h, z0, ti.cz - half_mouth, "Floor_Top_Flat", "Floor_Side");
                    add_box_mesh(sec.blocks_mesh, x1 - wall_t, x1, edge, edge + wall_h, ti.cz + half_mouth, z1, "Floor_Top_Flat", "Floor_Side");
                } else if (ps == "-z") {
                    add_box_mesh(sec.blocks_mesh, zx0, ti.cx - half_mouth, edge, edge + wall_h, z0, z0 + wall_t, "Floor_Top_Flat", "Floor_Side");
                    add_box_mesh(sec.blocks_mesh, ti.cx + half_mouth, zx1, edge, edge + wall_h, z0, z0 + wall_t, "Floor_Top_Flat", "Floor_Side");
                } else if (ps == "+z") {
                    add_box_mesh(sec.blocks_mesh, zx0, ti.cx - half_mouth, edge, edge + wall_h, z1 - wall_t, z1, "Floor_Top_Flat", "Floor_Side");
                    add_box_mesh(sec.blocks_mesh, ti.cx + half_mouth, zx1, edge, edge + wall_h, z1 - wall_t, z1, "Floor_Top_Flat", "Floor_Side");
                }
            }
        }
    }

    // Emit physical stopper slabs (deduplicated per (tile, side), tagged with exact owner entity IDs)
    std::map<std::pair<std::string, std::string>, std::vector<std::size_t>> stoppers_by_edge_idx;
    std::map<std::pair<std::string, std::string>, std::vector<std::string>> stoppers_by_edge;
    for (std::size_t si = 0; si < stopper_records.size(); ++si) {
        auto& srec = stopper_records[si];
        const auto& ti = tiles.at(srec.tile);
        const double x0 = ti.bounds[0], x1 = ti.bounds[1], cy = ti.bounds[3], z0 = ti.bounds[4], z1 = ti.bounds[5];
        constexpr double st = 0.3;
        constexpr double sy0 = 0.1;
        constexpr double sy1 = 4.5;
        if (srec.side == "-x") srec.bounds = {x0, x0 + st, cy + sy0, cy + sy1, z0, z1};
        else if (srec.side == "+x") srec.bounds = {x1 - st, x1, cy + sy0, cy + sy1, z0, z1};
        else if (srec.side == "-z") srec.bounds = {x0, x1, cy + sy0, cy + sy1, z0, z0 + st};
        else if (srec.side == "+z") srec.bounds = {x0, x1, cy + sy0, cy + sy1, z1 - st, z1};
        stoppers_by_edge_idx[{srec.tile, srec.side}].push_back(si);
        stoppers_by_edge[{srec.tile, srec.side}].push_back(srec.entity_id);
    }

    for (const auto& [edge_key, rec_indices] : stoppers_by_edge_idx) {
        const auto& b = stopper_records[rec_indices.front()].bounds;
        std::vector<std::string> owner_ids;
        owner_ids.reserve(rec_indices.size());
        for (const auto idx : rec_indices) owner_ids.push_back(stopper_records[idx].entity_id);
        std::sort(owner_ids.begin(), owner_ids.end());
        owner_ids.erase(std::unique(owner_ids.begin(), owner_ids.end()), owner_ids.end());

        btk::core::MeshBuilder tagged_mesh;
        add_box_mesh(tagged_mesh, b[0], b[1], b[2], b[3], b[4], b[5], "Floor_Stopper_Wood", "Floor_Stopper_Wood");
        sec.tagged_stopper_meshes.emplace_back(std::move(owner_ids), std::move(tagged_mesh));
        add_box_mesh(sec.stopper_mesh, b[0], b[1], b[2], b[3], b[4], b[5], "Floor_Stopper_Wood", "Floor_Stopper_Wood");
    }

    // Place native P_Box elements
    auto existing_boxes = std::count_if(
        layout.elements.begin(), layout.elements.end(), [](const auto& e) { return e.kind == "P_Box"; });
    std::vector<BoxRecord> compiled_boxes;
    compiled_boxes.reserve(box_specs.size());
    for (const auto& bs : box_specs) {
        const auto& ti = tiles.at(bs.tile);
        const std::array<double, 3> pos{ti.cx, edge + 2.5, ti.cz};
        layout.elements.push_back(PlacedElement{"P_Box", sec_idx, {pos[0], pos[1], pos[2]}, 0.0});
        ++existing_boxes;
        const std::string native_name =
            (existing_boxes < 10 ? "P_Box_0" : "P_Box_") + std::to_string(existing_boxes);
        compiled_boxes.push_back(BoxRecord{
            room_id + "/box/" + bs.id,
            bs.id,
            bs.tile,
            pos,
            native_name,
        });
    }

    // Emit exit funnel, update route points, and publish exit Port
    const auto& exit_tile = tiles.at(exit_id);
    const auto exit_face = at_local(exit_tile.cx, exit_tile.cz, exit_d, hs);
    btk::kit::add_funnel(sec.extras_mesh, exit_face.first, exit_face.second, heading_i(exit_d), edge, std::nullopt, false);
    const auto exit_p = at_local(exit_face.first, exit_face.second, exit_d, kFunnelLength);

    tr.x = exit_p.first;
    tr.z = exit_p.second;
    tr.d = exit_d;
    tr.h = edge - btk::kit::kFloorRise;
    tr.width = btk::kit::kFloorNarrow;
    tr.floor = FloorKind::Road;
    tr.slope = 0.0;

    record_point(layout, entry_face.first, tr.h, entry_face.second);
    for (const auto& tid : tile_path) {
        const auto& ti = tiles.at(tid);
        record_point(layout, ti.cx, tr.h, ti.cz);
    }
    record_point(layout, exit_face.first, tr.h, exit_face.second);
    record_point(layout, tr.x, tr.h, tr.z);

    const int shortest_steps = std::max(1, static_cast<int>(tile_path.size()));
    Port exit_port;
    exit_port.role = "exit";
    exit_port.position = {tr.x, tr.h, tr.z};
    exit_port.heading = exit_d;
    exit_port.section = PortSection{};
    exit_port.distance = base_dist + kFunnelLength + shortest_steps * tile_size + kFunnelLength;
    exit_port.slope = 0.0;
    tr.free_port = exit_port;

    // Compile push-rule graph from stopper table
    struct PushRuleOut {
        std::string stand_tile;
        std::string from_tile;
        std::string to_tile;
        std::string dir;
        std::string link_id;
        std::vector<std::string> blocked_by;
    };
    std::vector<PushRuleOut> legal_pushes;
    std::vector<PushRuleOut> blocked_pushes;
    for (const auto& [box_tid, _unused] : tiles) {
        for (const char* dname_c : {"+x", "-x", "+z", "-z"}) {
            const std::string dname(dname_c);
            const std::string opp = opp_dir(dname);
            auto back_it = adj_dir.find({box_tid, opp});
            auto fwd_it = adj_dir.find({box_tid, dname});
            if (back_it == adj_dir.end() || fwd_it == adj_dir.end()) continue;
            const std::string& stand_tid = back_it->second.first;
            const std::string& dest_tid = fwd_it->second.first;
            const std::string& fwd_link_id = compiled_links[fwd_it->second.second].entity_id;

            std::set<std::string> blocker_set;
            if (auto it = stoppers_by_edge.find({box_tid, dname}); it != stoppers_by_edge.end()) {
                blocker_set.insert(it->second.begin(), it->second.end());
            }
            if (auto it = stoppers_by_edge.find({dest_tid, opp}); it != stoppers_by_edge.end()) {
                blocker_set.insert(it->second.begin(), it->second.end());
            }
            PushRuleOut pr{
                stand_tid,
                box_tid,
                dest_tid,
                dname,
                fwd_link_id,
                std::vector<std::string>(blocker_set.begin(), blocker_set.end()),
            };
            if (pr.blocked_by.empty()) legal_pushes.push_back(std::move(pr));
            else blocked_pushes.push_back(std::move(pr));
        }
    }

    // Serialize room semantics matching gameplay_semantics schema
    btk::core::JsonMutDoc semantics;
    auto* doc = semantics.get();
    auto* room = yyjson_mut_obj(doc);
    yyjson_mut_doc_set_root(doc, room);
    yyjson_mut_obj_add_strcpy(doc, room, "entity_id", room_id.c_str());
    yyjson_mut_obj_add_int(doc, room, "sector", sec_idx);
    yyjson_mut_obj_add_real(doc, room, "tile_size", tile_size);
    yyjson_mut_obj_add_strcpy(doc, room, "entry_tile", entry_id.c_str());
    yyjson_mut_obj_add_strcpy(doc, room, "exit_tile", exit_id.c_str());
    yyjson_mut_obj_add_strcpy(doc, room, "entry_dir", in_dir.c_str());
    yyjson_mut_obj_add_strcpy(doc, room, "exit_dir", exit_dir_str.c_str());

    auto* jports = yyjson_mut_obj_add_obj(doc, room, "ports");
    write_port_json(doc, jports, "entry", entry_port);
    write_port_json(doc, jports, "exit", exit_port);

    auto* jtiles_out = yyjson_mut_obj_add_arr(doc, room, "tiles");
    for (const auto& tid : tile_order) {
        const auto& ti = tiles.at(tid);
        auto* to = yyjson_mut_arr_add_obj(doc, jtiles_out);
        yyjson_mut_obj_add_strcpy(doc, to, "entity_id", ti.entity_id.c_str());
        yyjson_mut_obj_add_strcpy(doc, to, "local_id", ti.local_id.c_str());
        yyjson_mut_obj_add_int(doc, to, "gx", ti.gx);
        yyjson_mut_obj_add_int(doc, to, "gz", ti.gz);
        auto* cen = yyjson_mut_obj_add_arr(doc, to, "center");
        yyjson_mut_arr_add_real(doc, cen, ti.cx);
        yyjson_mut_arr_add_real(doc, cen, edge);
        yyjson_mut_arr_add_real(doc, cen, ti.cz);
        auto* bnd = yyjson_mut_obj_add_arr(doc, to, "bounds");
        for (double v : ti.bounds) yyjson_mut_arr_add_real(doc, bnd, v);
        auto* os = yyjson_mut_obj_add_arr(doc, to, "open_sides");
        for (const auto& s : ti.open_sides) yyjson_mut_arr_add_strcpy(doc, os, s.c_str());
        auto* ss = yyjson_mut_obj_add_arr(doc, to, "stopper_sides");
        for (const auto& s : ti.stopper_sides) yyjson_mut_arr_add_strcpy(doc, ss, s.c_str());
    }

    auto* jlinks_out = yyjson_mut_obj_add_arr(doc, room, "links");
    for (const auto& lk : compiled_links) {
        auto* lo = yyjson_mut_arr_add_obj(doc, jlinks_out);
        yyjson_mut_obj_add_strcpy(doc, lo, "entity_id", lk.entity_id.c_str());
        yyjson_mut_obj_add_strcpy(doc, lo, "local_id", lk.local_id.c_str());
        yyjson_mut_obj_add_strcpy(doc, lo, "u", lk.u.c_str());
        yyjson_mut_obj_add_strcpy(doc, lo, "v", lk.v.c_str());
        yyjson_mut_obj_add_strcpy(doc, lo, "dir", lk.dir.c_str());
        yyjson_mut_obj_add_strcpy(doc, lo, "kind", lk.kind.c_str());
    }

    auto* jstop_out = yyjson_mut_obj_add_arr(doc, room, "stoppers");
    for (const auto& sr : stopper_records) {
        auto* so = yyjson_mut_arr_add_obj(doc, jstop_out);
        yyjson_mut_obj_add_strcpy(doc, so, "entity_id", sr.entity_id.c_str());
        yyjson_mut_obj_add_strcpy(doc, so, "local_id", sr.local_id.c_str());
        yyjson_mut_obj_add_strcpy(doc, so, "tile", sr.tile.c_str());
        yyjson_mut_obj_add_strcpy(doc, so, "side", sr.side.c_str());
        auto* bnd = yyjson_mut_obj_add_arr(doc, so, "bounds");
        for (double v : sr.bounds) yyjson_mut_arr_add_real(doc, bnd, v);
    }

    auto* jboxes_out = yyjson_mut_obj_add_arr(doc, room, "boxes");
    for (const auto& br : compiled_boxes) {
        auto* bo = yyjson_mut_arr_add_obj(doc, jboxes_out);
        yyjson_mut_obj_add_strcpy(doc, bo, "entity_id", br.entity_id.c_str());
        yyjson_mut_obj_add_strcpy(doc, bo, "local_id", br.local_id.c_str());
        yyjson_mut_obj_add_strcpy(doc, bo, "native_name", br.native_name.c_str());
        yyjson_mut_obj_add_strcpy(doc, bo, "start_tile", br.start_tile.c_str());
        auto* sp = yyjson_mut_obj_add_arr(doc, bo, "spawn_position");
        for (double v : br.spawn_position) yyjson_mut_arr_add_real(doc, sp, v);
    }

    auto* jedges_out = yyjson_mut_obj_add_arr(doc, room, "player_edges");
    for (const auto& lk : compiled_links) {
        auto* e1 = yyjson_mut_arr_add_obj(doc, jedges_out);
        yyjson_mut_obj_add_strcpy(doc, e1, "from_tile", lk.u.c_str());
        yyjson_mut_obj_add_strcpy(doc, e1, "to_tile", lk.v.c_str());
        yyjson_mut_obj_add_strcpy(doc, e1, "dir", lk.dir.c_str());
        yyjson_mut_obj_add_strcpy(doc, e1, "link_id", lk.entity_id.c_str());
    }
    for (const auto& lk : compiled_links) {
        const std::string opp = opp_dir(lk.dir);
        auto* e2 = yyjson_mut_arr_add_obj(doc, jedges_out);
        yyjson_mut_obj_add_strcpy(doc, e2, "from_tile", lk.v.c_str());
        yyjson_mut_obj_add_strcpy(doc, e2, "to_tile", lk.u.c_str());
        yyjson_mut_obj_add_strcpy(doc, e2, "dir", opp.c_str());
        yyjson_mut_obj_add_strcpy(doc, e2, "link_id", lk.entity_id.c_str());
    }

    auto write_pushes = [&](const char* key, const std::vector<PushRuleOut>& list, bool with_blocked_by) {
        auto* arr = yyjson_mut_obj_add_arr(doc, room, key);
        for (const auto& pr : list) {
            auto* po = yyjson_mut_arr_add_obj(doc, arr);
            yyjson_mut_obj_add_strcpy(doc, po, "stand_tile", pr.stand_tile.c_str());
            yyjson_mut_obj_add_strcpy(doc, po, "from_tile", pr.from_tile.c_str());
            yyjson_mut_obj_add_strcpy(doc, po, "to_tile", pr.to_tile.c_str());
            yyjson_mut_obj_add_strcpy(doc, po, "dir", pr.dir.c_str());
            yyjson_mut_obj_add_strcpy(doc, po, "link_id", pr.link_id.c_str());
            if (with_blocked_by) {
                auto* bb = yyjson_mut_obj_add_arr(doc, po, "blocked_by");
                for (const auto& bid : pr.blocked_by) {
                    yyjson_mut_arr_add_strcpy(doc, bb, bid.c_str());
                }
            }
        }
    };
    write_pushes("legal_box_pushes", legal_pushes, false);
    write_pushes("blocked_box_pushes", blocked_pushes, true);

    layout.room_semantics.push_back(semantics.dump(false));
}

} // namespace btk::route::detail
