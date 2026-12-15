#include "btk/route/layout.hpp"

#include "btk/core/embedded_assets.hpp"
#include "btk/game/catalog.hpp"
#include "btk/kit/architecture.hpp"
#include "btk/kit/pieces.hpp"
#include "btk/kit/railings.hpp"
#include "btk/kit/sculpt.hpp"
#include "btk/kit/shapes.hpp"
#include "btk/route/progression.hpp"
#include "btk/route/shadow_split.hpp"
#include "btk/route/specs.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace btk::route {

namespace {

std::pair<double, double> step_pos(double x, double z, btk::core::Heading2 d, double dist) noexcept {
    return {x + d.x * dist, z + d.y * dist};
}

btk::core::Heading2 parse_heading_str(std::string_view s) {
    if (s == "+x") return {1.0, 0.0};
    if (s == "-x") return {-1.0, 0.0};
    if (s == "+z") return {0.0, 1.0};
    if (s == "-z") return {0.0, -1.0};
    throw std::invalid_argument("unknown heading: " + std::string(s));
}

btk::core::Heading2 turn_heading(btk::core::Heading2 d, std::string_view side) {
    if (side == "right") return btk::core::right_of(d);
    if (side == "left") return btk::core::left_of(d);
    if (side == "back") return btk::core::back_of(d);
    throw std::invalid_argument("unknown turn direction: " + std::string(side));
}

std::pair<int, int> heading_i(btk::core::Heading2 d) noexcept {
    return {static_cast<int>(std::llround(d.x)), static_cast<int>(std::llround(d.y))};
}

void open_grid_edge(
    btk::kit::Floors& grid,
    double x, double z,
    btk::core::Heading2 d,
    double half_w) {
    const double ax = std::abs(d.y) * half_w;
    const double az = std::abs(d.x) * half_w;
    grid.open_edge(x - ax, z - az, x + ax, z + az);
}

void dock_grid_edge(
    btk::kit::Floors& grid,
    double x, double z,
    btk::core::Heading2 d) {
    const double half = btk::kit::kFloorNarrow / 2.0;
    const double ax = std::abs(d.y) * half;
    const double az = std::abs(d.x) * half;
    grid.dock(x - ax, z - az, x + ax, z + az);
}

void flush_active_run(SectorData& sec, TrackCursor& tr) {
    if (tr.active_run.has_value()) {
        if (tr.active_run->size() >= 2) {
            sec.rails.runs.push_back(btk::kit::RailRun{std::move(*tr.active_run), tr.active_beam});
        }
        tr.active_run.reset();
        tr.active_beam = false;
    }
}

void lay_single_piece(
    RouteLayout& layout,
    int sec_idx,
    SectorData& sec,
    yyjson_val* piece,
    TrackCursor& tr) {
    if (!piece || !yyjson_is_obj(piece)) {
        throw std::invalid_argument("route piece must be a JSON object");
    }
    if (auto deck = btk::core::json_int(piece, "deck"); deck.has_value()) {
        tr.deck = static_cast<int>(*deck);
    }

    auto& grid = sec.grids[tr.grid_idx];
    const double half = tr.width / 2.0;

    if (auto road_len = btk::core::json_num(piece, "road"); road_len.has_value()) {
        flush_active_run(sec, tr);
        const double len = *road_len;
        const double drop = btk::core::json_num(piece, "drop").value_or(0.0);
        const double rise = btk::core::json_num(piece, "rise").value_or(0.0);
        const double w = btk::core::json_num(piece, "width").value_or(tr.width);
        const double hw = w / 2.0;
        const double y0 = tr.h;
        const double y1 = tr.h + rise - drop;
        const auto [nx, nz] = step_pos(tr.x, tr.z, tr.d, len);
        const double cx = std::abs(tr.d.y) * hw;
        const double cz = std::abs(tr.d.x) * hw;
        const char along = (tr.d.x != 0.0) ? 'x' : 'z';
        grid.road(tr.x - cx, tr.z - cz, nx + cx, nz + cz, y0, y1, along);
        tr.x = nx; tr.z = nz; tr.h = y1; tr.width = w;
        layout.points.push_back({tr.x, tr.z});
        return;
    }

    if (yyjson_val* av = yyjson_obj_get(piece, "area"); av) {
        flush_active_run(sec, tr);
        double len = 10.0, wid = 10.0;
        if (yyjson_is_num(av)) {
            len = wid = yyjson_get_num(av);
        } else if (yyjson_is_arr(av) && yyjson_arr_size(av) >= 2) {
            len = yyjson_get_num(yyjson_arr_get(av, 0));
            wid = yyjson_get_num(yyjson_arr_get(av, 1));
        }
        const double hw = wid / 2.0;
        const auto [nx, nz] = step_pos(tr.x, tr.z, tr.d, len);
        const double cx = std::abs(tr.d.y) * hw;
        const double cz = std::abs(tr.d.x) * hw;
        grid.area(tr.x - cx, tr.z - cz, nx + cx, nz + cz, tr.h);
        if (auto turn = btk::core::json_str(piece, "turn"); turn.has_value()) {
            const double mx = (tr.x + nx) / 2.0;
            const double mz = (tr.z + nz) / 2.0;
            tr.d = turn_heading(tr.d, *turn);
            const auto [ex, ez] = step_pos(mx, mz, tr.d, wid / 2.0);
            tr.x = ex; tr.z = ez;
        } else {
            tr.x = nx; tr.z = nz;
        }
        tr.width = btk::kit::kFloorNarrow;
        layout.points.push_back({tr.x, tr.z});
        return;
    }

    if (auto turn_dir = btk::core::json_str(piece, "turn"); turn_dir.has_value()) {
        if (tr.active_run.has_value()) {
            const auto side = turn_heading(tr.d, *turn_dir);
            const double drop = btk::core::json_num(piece, "drop").value_or(0.0);
            auto bend = btk::kit::rail_bend(tr.x, tr.h + btk::kit::kRailAboveV, tr.z, heading_i(tr.d), heading_i(side), drop);
            for (std::size_t i = 1; i < bend.size(); ++i) tr.active_run->push_back(bend[i]);
            const auto& last = bend.back();
            tr.x = last.x; tr.z = last.z; tr.h = last.y - btk::kit::kRailAboveV;
            tr.d = side;
            layout.points.push_back({tr.x, tr.z});
            return;
        }
        const double len = tr.width;
        const auto [nx, nz] = step_pos(tr.x, tr.z, tr.d, len);
        const double cx = std::abs(tr.d.y) * half;
        const double cz = std::abs(tr.d.x) * half;
        grid.area(tr.x - cx, tr.z - cz, nx + cx, nz + cz, tr.h);
        const double mx = (tr.x + nx) / 2.0;
        const double mz = (tr.z + nz) / 2.0;
        tr.d = turn_heading(tr.d, *turn_dir);
        const auto [ex, ez] = step_pos(mx, mz, tr.d, half);
        tr.x = ex; tr.z = ez;
        layout.points.push_back({tr.x, tr.z});
        return;
    }

    if (auto rail_len = btk::core::json_num(piece, "rail"); rail_len.has_value()) {
        const double len = *rail_len;
        const double drop = btk::core::json_num(piece, "drop").value_or(0.0);
        const double rise = btk::core::json_num(piece, "rise").value_or(0.0);
        const double bank = btk::core::json_num(piece, "bank").value_or(0.0);
        if (!tr.active_run.has_value()) {
            dock_grid_edge(grid, tr.x, tr.z, tr.d);
            tr.active_run = std::vector<btk::kit::Ring>{
                btk::kit::Ring{tr.x, tr.h + btk::kit::kRailAboveV, tr.z,
                               tr.d.x, tr.d.y, bank}};
            tr.active_beam = false;
        }
        const auto [nx, nz] = step_pos(tr.x, tr.z, tr.d, len);
        const double ny = tr.h + rise - drop;
        tr.active_run->push_back(btk::kit::Ring{
            nx, ny + btk::kit::kRailAboveV, nz,
            tr.d.x, tr.d.y, bank});
        if (auto rib_sp = btk::core::json_num(piece, "ribs"); rib_sp.has_value() && *rib_sp > 0.0) {
            btk::kit::add_rail_ribs(sec.decoration_mesh, *tr.active_run, *rib_sp, 2.5, false);
        }
        tr.x = nx; tr.z = nz; tr.h = ny;
        layout.points.push_back({tr.x, tr.z});
        if (btk::core::json_bool(piece, "land").value_or(true)) {
            flush_active_run(sec, tr);
            auto& ng = sec.add_grid(tr.x, tr.z);
            tr.grid_idx = sec.grids.size() - 1;
            dock_grid_edge(ng, tr.x, tr.z, tr.d);
        }
        return;
    }

    if (auto beam_len = btk::core::json_num(piece, "beam"); beam_len.has_value()) {
        const double len = *beam_len;
        const double drop = btk::core::json_num(piece, "drop").value_or(0.0);
        if (!tr.active_run.has_value()) {
            dock_grid_edge(grid, tr.x, tr.z, tr.d);
            tr.active_run = std::vector<btk::kit::Ring>{
                btk::kit::Ring{tr.x, tr.h + btk::kit::kRailAboveV, tr.z,
                               tr.d.x, tr.d.y}};
            tr.active_beam = true;
        }
        const auto [nx, nz] = step_pos(tr.x, tr.z, tr.d, len);
        const double ny = tr.h - drop;
        tr.active_run->push_back(btk::kit::Ring{
            nx, ny + btk::kit::kRailAboveV, nz,
            tr.d.x, tr.d.y});
        tr.x = nx; tr.z = nz; tr.h = ny;
        layout.points.push_back({tr.x, tr.z});
        flush_active_run(sec, tr);
        auto& ng = sec.add_grid(tr.x, tr.z);
        tr.grid_idx = sec.grids.size() - 1;
        dock_grid_edge(ng, tr.x, tr.z, tr.d);
        return;
    }

    if (auto trafo_ball = btk::core::json_str(piece, "trafo"); trafo_ball.has_value()) {
        flush_active_run(sec, tr);
        std::string ball(*trafo_ball);
        if (!ball.empty()) ball[0] = static_cast<char>(std::toupper(static_cast<unsigned char>(ball[0])));
        const double edge = tr.h + btk::kit::kFloorRise;
        open_grid_edge(grid, tr.x, tr.z, tr.d, half);
        const auto [f1x, f1z] = step_pos(tr.x, tr.z, tr.d, kFunnelLength);
        const auto [idx_d, idz_d] = heading_i(tr.d);
        btk::kit::add_funnel(sec.extras_mesh, f1x, f1z, {-idx_d, -idz_d}, edge, std::nullopt, false);
        const auto [px, pz] = step_pos(f1x, f1z, tr.d, btk::kit::kFloorNarrow / 2.0);
        const std::string mat = "Floor_Trafo_" + ball;
        btk::kit::add_pad(sec.extras_mesh, px, pz, edge, mat);
        layout.elements.push_back({"P_Trafo_" + ball, sec_idx, {px, edge, pz}, btk::core::turn_of(tr.d)});
        layout.trafos.insert(ball);
        layout.last_ball = ball;
        const auto [f2x, f2z] = step_pos(px, pz, tr.d, btk::kit::kFloorNarrow / 2.0);
        btk::kit::add_funnel(sec.extras_mesh, f2x, f2z, {idx_d, idz_d}, edge, std::nullopt, false);
        const auto [nx, nz] = step_pos(f2x, f2z, tr.d, kFunnelLength);
        auto& ng = sec.add_grid(nx, nz);
        tr.grid_idx = sec.grids.size() - 1;
        open_grid_edge(ng, nx, nz, tr.d, btk::kit::kFloorNarrow / 2.0);
        tr.x = nx; tr.z = nz; tr.width = btk::kit::kFloorNarrow;
        layout.points.push_back({px, pz});
        layout.points.push_back({tr.x, tr.z});
        return;
    }

    if (auto gap_len = btk::core::json_num(piece, "gap"); gap_len.has_value()) {
        flush_active_run(sec, tr);
        const double drop = btk::core::json_num(piece, "drop").value_or(0.0);
        const auto [nx, nz] = step_pos(tr.x, tr.z, tr.d, *gap_len);
        tr.x = nx; tr.z = nz; tr.h -= drop;
        sec.add_grid(tr.x, tr.z);
        tr.grid_idx = sec.grids.size() - 1;
        layout.points.push_back({tr.x, tr.z});
        return;
    }

    if (auto strip_len = btk::core::json_num(piece, "strip"); strip_len.has_value()) {
        flush_active_run(sec, tr);
        const double edge = tr.h + btk::kit::kFloorRise;
        btk::kit::add_strip(sec.extras_mesh, tr.x, tr.z, heading_i(tr.d), *strip_len, edge);
        const auto [nx, nz] = step_pos(tr.x, tr.z, tr.d, *strip_len);
        tr.x = nx; tr.z = nz;
        sec.add_grid(tr.x, tr.z);
        tr.grid_idx = sec.grids.size() - 1;
        layout.points.push_back({tr.x, tr.z});
        return;
    }

    if (auto mod_kind = btk::core::json_str(piece, "module"); mod_kind.has_value()) {
        flush_active_run(sec, tr);
        const double len = btk::core::json_num(piece, "length").value_or(10.0);
        const auto [mx, mz] = step_pos(tr.x, tr.z, tr.d, len / 2.0);
        layout.modules.push_back({std::string(*mod_kind), sec_idx, {mx, tr.h + btk::kit::kFloorRise, mz}, btk::core::turn_of(tr.d)});
        const auto [nx, nz] = step_pos(tr.x, tr.z, tr.d, len);
        tr.x = nx; tr.z = nz;
        sec.add_grid(tr.x, tr.z);
        tr.grid_idx = sec.grids.size() - 1;
        layout.points.push_back({tr.x, tr.z});
        return;
    }

    // Elements attached to any piece
    if (yyjson_val* elems = yyjson_obj_get(piece, "elements"); elems && yyjson_is_arr(elems)) {
        std::size_t ei, em;
        yyjson_val* ev;
        yyjson_arr_foreach(elems, ei, em, ev) {
            if (yyjson_is_obj(ev)) {
                const auto kind = btk::core::json_str(ev, "kind").value_or("");
                if (!kind.empty()) {
                    layout.elements.push_back({std::string(kind), sec_idx, {tr.x, tr.h + btk::kit::kFloorRise, tr.z}, btk::core::turn_of(tr.d)});
                }
            }
        }
    }
}

std::string fmt_sec(const char* prefix, int n) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%s_%02d", prefix, n);
    return std::string(buf);
}

} // namespace

std::array<double, 4> RouteLayout::bounds_xz() const noexcept {
    if (points.empty()) return {0.0, 0.0, 0.0, 0.0};
    double x0 = points[0][0], x1 = points[0][0];
    double z0 = points[0][1], z1 = points[0][1];
    for (const auto& p : points) {
        x0 = std::min(x0, p[0]); x1 = std::max(x1, p[0]);
        z0 = std::min(z0, p[1]); z1 = std::max(z1, p[1]);
    }
    return {x0, x1, z0, z1};
}

double RouteLayout::min_y() const noexcept {
    double my = marker_y;
    for (const auto& cp : checkpoints) my = std::min(my, cp.position.y);
    if (balloon.has_value()) my = std::min(my, balloon->position.y);
    for (const auto& e : elements) my = std::min(my, e.position.y);
    for (const auto& m : modules) my = std::min(my, m.position.y);
    return my;
}

std::string RouteLayout::plan_summary() const {
    std::ostringstream os;
    os << "Route: " << (name.empty() ? "Level" : name) << "\n";
    os << "Sectors: " << sectors.size() << "\n";
    os << "Start: (" << start.first << ", " << start.second << ") heading=(" << heading.x << "," << heading.y << ")\n";
    os << "Checkpoints: " << checkpoints.size() << ", Elements: " << elements.size()
       << ", Modules: " << modules.size() << "\n";
    if (balloon.has_value()) {
        os << "Balloon: (" << balloon->position.x << ", " << balloon->position.y << ", " << balloon->position.z << ")\n";
    }
    return os.str();
}

RouteLayout layout_route(yyjson_val* route_obj) {
    if (!route_obj || !yyjson_is_obj(route_obj)) {
        throw std::invalid_argument("route must be a JSON object");
    }
    RouteLayout layout;
    layout.name = std::string(btk::core::json_str(route_obj, "name").value_or("Level"));

    if (yyjson_val* st = yyjson_obj_get(route_obj, "start"); st && yyjson_is_obj(st)) {
        layout.start = {
            btk::core::json_num(st, "x").value_or(0.0),
            btk::core::json_num(st, "z").value_or(0.0),
        };
        if (auto h = btk::core::json_str(st, "heading"); h.has_value()) {
            layout.heading = parse_heading_str(*h);
        }
        if (auto y = btk::core::json_num(st, "y"); y.has_value()) {
            layout.marker_y = *y - kRoadAboveMarker;
        }
    }
    layout.points.push_back({layout.start.first, layout.start.second});

    yyjson_val* sectors_val = yyjson_obj_get(route_obj, "sectors");
    if (!sectors_val || !yyjson_is_arr(sectors_val) || yyjson_arr_size(sectors_val) == 0) {
        throw std::invalid_argument("route must contain at least one sector");
    }

    // Optional definitions map for "use" expansion
    yyjson_val* defs = yyjson_obj_get(route_obj, "definitions");

    btk::core::Heading2 d = layout.heading;
    std::pair<double, double> marker = layout.start;
    double edge = layout.marker_y + kRoadAboveMarker;
    const std::size_t n_sectors = yyjson_arr_size(sectors_val);

    for (std::size_t s = 0; s < n_sectors; ++s) {
        const int sec_idx = static_cast<int>(s + 1);
        yyjson_val* pieces = yyjson_arr_get(sectors_val, s);
        if (!pieces || !yyjson_is_arr(pieces)) {
            throw std::invalid_argument("sector " + std::to_string(sec_idx) + " must be a list of pieces");
        }
        const double opening = (sec_idx == 1) ? kStartOpening : kCheckpointOpening;
        const double gap = (sec_idx == 1) ? kStartGap : kCheckpointGap;
        const auto [px, pz] = step_pos(marker.first, marker.second, d, opening + kFunnelLength);

        layout.sectors.emplace_back();
        auto& sec = layout.sectors.back();
        layout.sector_starts.push_back(SectorStartInfo{layout.last_ball, layout.points.size() - 1});

        auto& grid = sec.add_grid(px, pz);
        const auto [fx, fz] = step_pos(marker.first, marker.second, d, opening);
        btk::kit::add_funnel(sec.extras_mesh, fx, fz, heading_i(d), edge, gap, false);
        open_grid_edge(grid, px, pz, d, btk::kit::kFloorNarrow / 2.0);
        layout.points.push_back({px, pz});

        TrackCursor tr;
        tr.x = px; tr.z = pz; tr.h = edge - btk::kit::kFloorRise; tr.d = d;
        tr.width = btk::kit::kFloorNarrow;
        tr.grid_idx = 0;

        std::size_t pi, pm;
        yyjson_val* piece;
        yyjson_arr_foreach(pieces, pi, pm, piece) {
            if (yyjson_is_obj(piece) && yyjson_obj_get(piece, "use") && defs && yyjson_is_obj(defs)) {
                const auto def_name = btk::core::json_str(piece, "use").value_or("");
                const int rep = static_cast<int>(btk::core::json_int(piece, "repeat").value_or(1));
                yyjson_val* def_entry = yyjson_obj_get(defs, std::string(def_name).c_str());
                yyjson_val* def_pieces = (def_entry && yyjson_is_obj(def_entry))
                    ? yyjson_obj_get(def_entry, "pieces")
                    : def_entry;
                if (def_pieces && yyjson_is_arr(def_pieces)) {
                    for (int r = 0; r < rep; ++r) {
                        std::size_t di, dm;
                        yyjson_val* dp;
                        yyjson_arr_foreach(def_pieces, di, dm, dp) {
                            lay_single_piece(layout, sec_idx, sec, dp, tr);
                        }
                    }
                    continue;
                }
            }
            lay_single_piece(layout, sec_idx, sec, piece, tr);
        }

        flush_active_run(sec, tr);
        d = tr.d;
        edge = tr.h + btk::kit::kFloorRise;
        open_grid_edge(sec.grids[tr.grid_idx], tr.x, tr.z, d, btk::kit::kFloorNarrow / 2.0);

        const bool is_last = (s + 1 == n_sectors);
        const auto [efx, efz] = step_pos(tr.x, tr.z, d, kFunnelLength);
        const auto [edx, edz] = heading_i(d);
        btk::kit::add_funnel(
            sec.extras_mesh, efx, efz, {-edx, -edz}, edge,
            is_last ? std::nullopt : std::optional<double>(kCheckpointGap),
            is_last);

        if (is_last) {
            const auto [bx, bz] = step_pos(tr.x, tr.z, d, kFunnelLength + kBalloonReach);
            layout.balloon = MarkerPlacement{{bx, edge - kBalloonBelowRoad, bz}, d};
            layout.points.push_back({bx, bz});
        } else {
            const auto [cx, cz] = step_pos(tr.x, tr.z, d, kFunnelLength + kCheckpointOpening);
            marker = {cx, cz};
            layout.checkpoints.push_back(MarkerPlacement{{cx, edge - kRoadAboveMarker, cz}, d});
            layout.points.push_back({cx, cz});
        }
    }

    if (layout.sectors.size() < 2) {
        layout.warnings.push_back(
            "level has 0 checkpoints (only 1 sector); original Ballance needs at least one checkpoint for the ESC pause menu to work");
    }
    if (auto err = btk::game::finish_balloon_ball_error(layout.last_ball); err.has_value()) {
        throw std::invalid_argument(*err);
    }
    if (yyjson_val* prog = yyjson_obj_get(route_obj, "progression"); prog && yyjson_is_obj(prog)) {
        const auto rep = analyze_progression(prog, static_cast<int>(layout.sectors.size()));
        if (rep.status != "passed") {
            throw std::invalid_argument("Puzzle progression failed: " + rep.to_json(false));
        }
    }
    return layout;
}

BuildRouteResult build_route_doc(
    yyjson_val* route_obj,
    const std::filesystem::path& out_dir,
    const BuildRouteOptions& opts) {
    std::filesystem::create_directories(out_dir);
    auto layout = layout_route(route_obj);
    if (!opts.name.empty()) layout.name = opts.name;

    std::vector<btk::core::Vec3d> all_floor_pts;
    for (std::size_t i = 0; i < layout.sectors.size(); ++i) {
        const int sec_idx = static_cast<int>(i + 1);
        auto& sec = layout.sectors[i];

        std::vector<btk::core::MeshBuilder> floor_meshes;
        for (const auto& grid : sec.grids) {
            btk::core::MeshBuilder gm;
            grid.build(gm);
            if (gm.face_count() > 0) floor_meshes.push_back(std::move(gm));
        }
        if (sec.extras_mesh.face_count() > 0) floor_meshes.push_back(sec.extras_mesh);

        // Split any mesh with intra-mesh vertical shadow overlap
        std::vector<btk::core::MeshBuilder> shadow_safe;
        for (auto& fm : floor_meshes) {
            const auto tris = btk::core::read_obj_text(fm.to_obj_text());
            for (const auto& t : tris) {
                for (const auto& p : t.points) all_floor_pts.push_back(p);
            }
            if (triangles_have_vertical_overlap(tris)) {
                auto split = split_overlapping_triangles(tris);
                for (auto& sm : split) shadow_safe.push_back(std::move(sm));
            } else {
                shadow_safe.push_back(std::move(fm));
            }
        }
        sec.floor_files = write_chunked_meshes(shadow_safe, "sector", sec_idx, out_dir);
        if (sec.blocks_mesh.face_count() > 0) {
            sec.block_files = write_chunked_meshes({sec.blocks_mesh}, "blocks", sec_idx, out_dir);
        }
        if (!sec.rails.runs.empty()) {
            const auto rm = sec.rails.build_mesh();
            for (const auto& t : btk::core::read_obj_text(rm.to_obj_text())) {
                for (const auto& p : t.points) all_floor_pts.push_back(p);
            }
            sec.rail_files = write_chunked_meshes({rm}, "rails", sec_idx, out_dir);
        }
        if (sec.decoration_mesh.face_count() > 0) {
            sec.rib_files = write_chunked_meshes({sec.decoration_mesh}, "ribs", sec_idx, out_dir);
        }
        if (!sec.railings.empty()) {
            btk::core::MeshBuilder rlm;
            for (const auto& path : sec.railings) btk::kit::add_railing(rlm, path);
            sec.railing_files = write_chunked_meshes({rlm}, "railings", sec_idx, out_dir);
        }
    }

    // Write fall zones
    std::vector<std::string> fall_files;
    if (!all_floor_pts.empty()) {
        const auto fboxes = compute_fall_boxes(all_floor_pts);
        for (std::size_t fi = 0; fi < fboxes.size(); ++fi) {
            char buf[64];
            std::snprintf(buf, sizeof(buf), "fall_%02zu.obj", fi + 1);
            write_box_obj(out_dir / buf, fboxes[fi]);
            fall_files.emplace_back(buf);
        }
    }

    // Build manifest.json
    btk::core::JsonMutDoc mdoc;
    yyjson_mut_val* root = yyjson_mut_obj(mdoc.get());
    yyjson_mut_doc_set_root(mdoc.get(), root);
    yyjson_mut_obj_add_int(mdoc.get(), root, "version", 1);

    yyjson_mut_val* doc_info = yyjson_mut_obj(mdoc.get());
    yyjson_mut_obj_add_strcpy(mdoc.get(), doc_info, "name", layout.name.c_str());
    yyjson_mut_obj_add_str(mdoc.get(), doc_info, "kind", "objects");
    yyjson_mut_obj_add_val(mdoc.get(), root, "document", doc_info);

    // Materials from embedded data/level_materials.json
    yyjson_mut_val* mats_arr = yyjson_mut_arr(mdoc.get());
    if (auto txt = btk::core::load_asset_text("data/level_materials.json"); txt.has_value()) {
        try {
            auto pdoc = btk::core::JsonDoc::parse(*txt);
            if (yyjson_val* proot = pdoc.root(); proot && yyjson_is_arr(proot)) {
                std::size_t mi, mm;
                yyjson_val* mv;
                yyjson_arr_foreach(proot, mi, mm, mv) {
                    yyjson_mut_arr_append(mats_arr, yyjson_val_mut_copy(mdoc.get(), mv));
                }
            }
        } catch (...) {
        }
    }
    yyjson_mut_obj_add_val(mdoc.get(), root, "materials", mats_arr);

    yyjson_mut_val* groups_arr = yyjson_mut_arr(mdoc.get());
    for (const char* g : {"Phys_Floors", "Phys_FloorRails", "Phys_FloorStopper",
                          "Shadow", "DepthTestCubes", "PS_Levelstart",
                          "PC_Checkpoints", "PE_Levelende"}) {
        yyjson_mut_val* go = yyjson_mut_obj(mdoc.get());
        yyjson_mut_obj_add_str(mdoc.get(), go, "name", g);
        yyjson_mut_arr_append(groups_arr, go);
    }
    for (std::size_t i = 0; i < layout.sectors.size(); ++i) {
        yyjson_mut_val* go = yyjson_mut_obj(mdoc.get());
        const auto sname = fmt_sec("Sector", static_cast<int>(i + 1));
        yyjson_mut_obj_add_strcpy(mdoc.get(), go, "name", sname.c_str());
        yyjson_mut_arr_append(groups_arr, go);
    }
    yyjson_mut_obj_add_val(mdoc.get(), root, "groups", groups_arr);

    yyjson_mut_val* objs_arr = yyjson_mut_arr(mdoc.get());
    std::size_t obj_count = 0;
    auto add_obj = [&](const std::string& obj_name, const std::string& mesh_file,
                       btk::core::Vec3d pos, const std::vector<std::string>& groups,
                       bool visible = true, double turn = 0.0) {
        yyjson_mut_val* o = yyjson_mut_obj(mdoc.get());
        yyjson_mut_obj_add_strcpy(mdoc.get(), o, "name", obj_name.c_str());
        yyjson_mut_obj_add_str(mdoc.get(), o, "class", "CK3dObject");
        if (!mesh_file.empty()) {
            yyjson_mut_val* mo = yyjson_mut_obj(mdoc.get());
            yyjson_mut_obj_add_strcpy(mdoc.get(), mo, "obj", mesh_file.c_str());
            yyjson_mut_obj_add_val(mdoc.get(), o, "mesh", mo);
        }
        yyjson_mut_val* tr = yyjson_mut_obj(mdoc.get());
        yyjson_mut_val* pa = yyjson_mut_arr(mdoc.get());
        yyjson_mut_arr_add_real(mdoc.get(), pa, pos.x);
        yyjson_mut_arr_add_real(mdoc.get(), pa, pos.y);
        yyjson_mut_arr_add_real(mdoc.get(), pa, pos.z);
        yyjson_mut_obj_add_val(mdoc.get(), tr, "position", pa);
        const double tmod = std::fmod(turn, 360.0);
        if (std::abs(tmod) > 1e-6) {
            yyjson_mut_val* ra = yyjson_mut_arr(mdoc.get());
            yyjson_mut_arr_add_real(mdoc.get(), ra, 0.0);
            yyjson_mut_arr_add_real(mdoc.get(), ra, tmod < 0.0 ? tmod + 360.0 : tmod);
            yyjson_mut_arr_add_real(mdoc.get(), ra, 0.0);
            yyjson_mut_obj_add_val(mdoc.get(), tr, "rotation_euler_deg", ra);
        }
        yyjson_mut_obj_add_val(mdoc.get(), o, "transform", tr);
        yyjson_mut_val* ga = yyjson_mut_arr(mdoc.get());
        for (const auto& g : groups) yyjson_mut_arr_add_strcpy(mdoc.get(), ga, g.c_str());
        yyjson_mut_obj_add_val(mdoc.get(), o, "groups", ga);
        if (!visible) yyjson_mut_obj_add_bool(mdoc.get(), o, "visible", false);
        yyjson_mut_arr_append(objs_arr, o);
        ++obj_count;
    };

    for (std::size_t i = 0; i < layout.sectors.size(); ++i) {
        const int sec_idx = static_cast<int>(i + 1);
        const auto& sec = layout.sectors[i];
        const auto sgrp = fmt_sec("Sector", sec_idx);
        for (std::size_t k = 0; k < sec.floor_files.size(); ++k) {
            add_obj(
                "A01_Floor_" + std::to_string(sec_idx) + "_" + std::to_string(k + 1),
                sec.floor_files[k], {0, 0, 0}, {"Phys_Floors", "Shadow", sgrp});
        }
        for (std::size_t k = 0; k < sec.block_files.size(); ++k) {
            add_obj(
                "A01_Block_" + std::to_string(sec_idx) + "_" + std::to_string(k + 1),
                sec.block_files[k], {0, 0, 0}, {"Phys_Floors", "Shadow", sgrp});
        }
        for (std::size_t k = 0; k < sec.rail_files.size(); ++k) {
            add_obj(
                "A01_Rail_" + std::to_string(sec_idx) + "_" + std::to_string(k + 1),
                sec.rail_files[k], {0, 0, 0}, {"Phys_FloorRails", sgrp});
        }
        for (std::size_t k = 0; k < sec.rib_files.size(); ++k) {
            add_obj(
                "A01_Rib_" + std::to_string(sec_idx) + "_" + std::to_string(k + 1),
                sec.rib_files[k], {0, 0, 0}, {sgrp});
        }
        for (std::size_t k = 0; k < sec.railing_files.size(); ++k) {
            add_obj(
                "A01_Railing_" + std::to_string(sec_idx) + "_" + std::to_string(k + 1),
                sec.railing_files[k], {0, 0, 0}, {"Phys_FloorStopper", sgrp});
        }
    }
    for (std::size_t fi = 0; fi < fall_files.size(); ++fi) {
        add_obj(fmt_sec("Quader", static_cast<int>(fi + 1)), fall_files[fi], {0, 0, 0}, {"DepthTestCubes"}, false);
    }

    // Start, checkpoint, and finish markers
    {
        const double start_turn = btk::core::turn_of(layout.heading);
        add_obj(
            "PS_FourFlames_01", "",
            {layout.start.first, layout.marker_y, layout.start.second},
            {"PS_Levelstart", "Sector_01"}, true, start_turn);
    }
    for (std::size_t ci = 0; ci < layout.checkpoints.size(); ++ci) {
        const auto& cp = layout.checkpoints[ci];
        add_obj(
            fmt_sec("PC_TwoFlames", static_cast<int>(ci + 1)), "",
            cp.position, {"PC_Checkpoints", fmt_sec("Sector", static_cast<int>(ci + 2))},
            true, btk::core::turn_of(cp.heading));
    }
    if (layout.balloon.has_value()) {
        const auto& b = *layout.balloon;
        const int last_sec = std::max(1, static_cast<int>(layout.sectors.size()));
        add_obj(
            "PE_Balloon_01", "",
            b.position, {"PE_Levelende", fmt_sec("Sector", last_sec)},
            true, btk::core::turn_of(b.heading));
    }

    // Placed native elements and modules (e.g., trafos, dynamic pieces)
    std::map<std::string, int> elem_counts;
    auto emit_placed = [&](const std::vector<PlacedElement>& list) {
        for (const auto& el : list) {
            const int num = ++elem_counts[el.kind];
            std::string mesh_file;
            if (opts.elements_dir.has_value()) {
                auto candidate = *opts.elements_dir / (el.kind + ".obj");
                if (std::filesystem::is_regular_file(candidate)) {
                    mesh_file = candidate.string();
                }
            }
            add_obj(
                fmt_sec(el.kind.c_str(), num), mesh_file, el.position,
                {fmt_sec("Sector", el.sector)}, true, el.turn);
        }
    };
    emit_placed(layout.elements);
    emit_placed(layout.modules);

    // Optional procedural props via SculptMesh
    if (yyjson_val* props_val = yyjson_obj_get(route_obj, "props"); props_val && yyjson_is_arr(props_val)) {
        std::size_t pi, pm;
        yyjson_val* pv;
        yyjson_arr_foreach(props_val, pi, pm, pv) {
            if (!yyjson_is_obj(pv)) continue;
            yyjson_val* parts = yyjson_obj_get(pv, "parts");
            if (!parts || !yyjson_is_arr(parts)) continue;
            const std::string pname = std::string(
                btk::core::json_str(pv, "name").value_or("Prop_" + std::to_string(pi + 1)));
            auto sculpt = btk::kit::build_sculpt_from_spec(parts);
            const std::string fname = "prop_" + std::to_string(pi + 1) + ".obj";
            sculpt.write(out_dir / fname);
            btk::core::Vec3d pos{0, 0, 0};
            if (yyjson_val* posv = yyjson_obj_get(pv, "position"); posv && yyjson_is_arr(posv) && yyjson_arr_size(posv) == 3) {
                pos = {yyjson_get_num(yyjson_arr_get(posv, 0)),
                       yyjson_get_num(yyjson_arr_get(posv, 1)),
                       yyjson_get_num(yyjson_arr_get(posv, 2))};
            }
            add_obj(pname, fname, pos, {}, true, btk::core::json_num(pv, "turn").value_or(0.0));
        }
    }

    yyjson_mut_val* scenes_arr = yyjson_mut_arr(mdoc.get());
    yyjson_mut_val* scene0 = yyjson_mut_obj(mdoc.get());
    yyjson_mut_obj_add_strcpy(mdoc.get(), scene0, "name", layout.name.c_str());
    yyjson_mut_obj_add_val(mdoc.get(), scene0, "objects", objs_arr);
    yyjson_mut_arr_append(scenes_arr, scene0);
    yyjson_mut_obj_add_val(mdoc.get(), root, "scenes", scenes_arr);

    const auto manifest_path = out_dir / "manifest.json";
    auto write_checked = [](const std::filesystem::path& p, const std::string& body) {
        std::ofstream f(p, std::ios::binary | std::ios::trunc);
        if (!f || !(f << body)) {
            throw std::runtime_error("failed to write output file: " + p.string());
        }
    };
    write_checked(manifest_path, mdoc.dump(true) + "\n");

    // route_points.json
    {
        btk::core::JsonMutDoc pdoc;
        yyjson_mut_val* parr = yyjson_mut_arr(pdoc.get());
        yyjson_mut_doc_set_root(pdoc.get(), parr);
        for (const auto& pt : layout.points) {
            yyjson_mut_val* p = yyjson_mut_arr(pdoc.get());
            yyjson_mut_arr_add_real(pdoc.get(), p, pt[0]);
            yyjson_mut_arr_add_real(pdoc.get(), p, pt[1]);
            yyjson_mut_arr_append(parr, p);
        }
        std::ofstream pf(out_dir / "route_points.json");
        pf << pdoc.dump(false) << "\n";
    }

    // route_sectors.json
    {
        btk::core::JsonMutDoc sdoc;
        yyjson_mut_val* sarr = yyjson_mut_arr(sdoc.get());
        yyjson_mut_doc_set_root(sdoc.get(), sarr);
        for (const auto& ss : layout.sector_starts) {
            yyjson_mut_val* so = yyjson_mut_obj(sdoc.get());
            yyjson_mut_obj_add_strcpy(sdoc.get(), so, "ball", ss.ball.c_str());
            yyjson_mut_obj_add_uint(sdoc.get(), so, "point", ss.point_index);
            yyjson_mut_arr_append(sarr, so);
        }
        std::ofstream sf(out_dir / "route_sectors.json");
        sf << sdoc.dump(false) << "\n";
    }

    // route_plan.txt
    {
        std::ofstream pl(out_dir / "route_plan.txt");
        pl << layout.plan_summary();
    }

    // build_warnings.json
    {
        btk::core::JsonMutDoc wdoc;
        yyjson_mut_val* warr = yyjson_mut_arr(wdoc.get());
        yyjson_mut_doc_set_root(wdoc.get(), warr);
        for (const auto& msg : layout.warnings) {
            yyjson_mut_val* wo = yyjson_mut_obj(wdoc.get());
            yyjson_mut_obj_add_strcpy(wdoc.get(), wo, "message", msg.c_str());
            yyjson_mut_obj_add_null(wdoc.get(), wo, "pointer");
            yyjson_mut_arr_append(warr, wo);
        }
        std::ofstream wf(out_dir / "build_warnings.json");
        wf << wdoc.dump(true) << "\n";
    }

    return BuildRouteResult{0, manifest_path, std::move(layout.warnings), layout.sectors.size(), obj_count};
}

BuildRouteResult build_route_file(
    const std::filesystem::path& route_json_path,
    const std::filesystem::path& out_dir,
    const BuildRouteOptions& opts) {
    std::ifstream in(route_json_path);
    if (!in) throw std::runtime_error("cannot open route file: " + route_json_path.string());
    std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    auto doc = btk::core::JsonDoc::parse(text);
    return build_route_doc(doc.root(), out_dir, opts);
}

} // namespace btk::route
