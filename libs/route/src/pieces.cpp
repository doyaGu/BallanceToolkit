#include "layout_internal.hpp"

#include "btk/kit/architecture.hpp"
#include "btk/kit/pieces.hpp"
#include "btk/kit/railings.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <stdexcept>
#include <string>

namespace btk::route::detail {

namespace {

constexpr double kPi = 3.14159265358979323846;

std::string capitalize_ball(std::string_view raw) {
    std::string out;
    out.reserve(raw.size());
    for (std::size_t i = 0; i < raw.size(); ++i) {
        unsigned char ch = static_cast<unsigned char>(raw[i]);
        out.push_back(i == 0 ? static_cast<char>(std::toupper(ch))
                             : static_cast<char>(std::tolower(ch)));
    }
    if (out != "Paper" && out != "Stone" && out != "Wood") {
        throw std::invalid_argument("unknown ball/trafo kind: " + std::string(raw));
    }
    return out;
}

double resolve_road_width(yyjson_val* piece) {
    yyjson_val* wv = yyjson_obj_get(piece, "width");
    if (!wv || yyjson_is_null(wv)) return btk::kit::kFloorNarrow;
    if (yyjson_is_str(wv)) {
        const std::string_view s(yyjson_get_str(wv), yyjson_get_len(wv));
        if (s == "narrow") return btk::kit::kFloorNarrow;
        if (s == "wide") return kFloorWide;
        throw std::invalid_argument("road width must be 'narrow' or 'wide': " + std::string(s));
    }
    if (yyjson_is_num(wv)) {
        const double w = yyjson_get_num(wv);
        if (std::abs(w - btk::kit::kFloorNarrow) < 1e-6) return btk::kit::kFloorNarrow;
        if (std::abs(w - kFloorWide) < 1e-6) return kFloorWide;
        return w;
    }
    throw std::invalid_argument("invalid road width");
}

void lay_run_common(
    RouteLayout& layout,
    int sec_idx,
    TrackCursor& tr,
    double len,
    double drop,
    double hump,
    bool sack,
    bool point,
    double bank) {
    const int steps = (std::abs(hump) > 1e-9)
        ? std::max(1, static_cast<int>(std::llround(len / kRailRingStep)))
        : 1;
    const double gauge = tr.active_beam ? 0.0 : btk::kit::kRailGauge;
    const double x0 = tr.x, z0 = tr.z, h0 = tr.h;
    for (int k = 1; k <= steps; ++k) {
        const double u = static_cast<double>(k) / static_cast<double>(steps);
        const auto [rx, rz] = at_local(x0, z0, tr.d, len * u);
        const double ry = h0 - drop * u + hump * (1.0 - std::cos(2.0 * kPi * u)) * 0.5;
        tr.active_run->push_back(btk::kit::Ring{
            rx, ry + btk::kit::kRailAboveV, rz,
            tr.d.x, tr.d.y, bank, gauge, btk::kit::kRailTube});
    }
    if (std::abs(hump) > 1e-9) {
        const auto [cx, cz] = at_local(x0, z0, tr.d, len * 0.5);
        const double crest = h0 - drop * 0.5 + hump + btk::kit::kRailAboveV;
        if (sack) {
            layout.modules.push_back(PlacedElement{
                "P_Modul_26", sec_idx, {cx, crest - 15.39, cz},
                btk::core::turn_of(btk::core::right_of(tr.d))});
        }
        if (point) {
            layout.elements.push_back(PlacedElement{
                "P_Extra_Point", sec_idx, {cx, crest + 2.75, cz}, 0.0});
        }
    }
    const auto [nx, nz] = at_local(x0, z0, tr.d, len);
    tr.x = nx;
    tr.z = nz;
    tr.h = h0 - drop;
    record_point(layout, tr.x, tr.h, tr.z);
}

} // namespace

std::optional<RampSpec> lay_road(
    RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val* piece, TrackCursor& tr) {
    const double len = btk::core::json_num(piece, "road").value_or(0.0);
    if (len <= 0.0) throw std::invalid_argument("road length must be > 0");
    const double drop = btk::core::json_num(piece, "drop").value_or(0.0);
    const double w = resolve_road_width(piece);

    if (tr.railed > 0.0) {
        if (std::abs(w - btk::kit::kFloorNarrow) > 1e-6 || len < tr.railed - 1e-6) {
            throw std::invalid_argument("railed rail must be followed by a narrow road of length >= 5.64");
        }
        tr.railed = 0.0;
    }

    auto& grid = sec.grids[tr.grid_idx];
    const double h0 = tr.h;
    const double h1 = h0 - drop;
    const auto r = rect_of(tr.x, tr.z, tr.d, len, w);
    grid.road(r[0], r[1], r[2], r[3], h0, h1, axis_of(tr.d));

    if (auto rail_sides = btk::core::json_str(piece, "railings"); rail_sides.has_value()) {
        lay_side_railings(
            layout, sec_idx, sec, {tr.x, tr.z}, tr.d, len, w,
            h0 + btk::kit::kFloorRise, h1 + btk::kit::kFloorRise, *rail_sides, kRailingInset);
    }

    const auto [nx, nz] = at_local(tr.x, tr.z, tr.d, len);
    tr.x = nx;
    tr.z = nz;
    tr.h = h1;
    tr.width = w;
    tr.floor = (std::abs(w - btk::kit::kFloorNarrow) < 1e-6) ? FloorKind::Road : FloorKind::Wide;
    tr.last_road_len = len;
    record_point(layout, tr.x, tr.h, tr.z);
    return RampSpec{h0, h1, len};
}

std::optional<RampSpec> lay_turn(
    RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val* piece, TrackCursor& tr) {
    const auto dir_str = btk::core::json_str(piece, "turn").value_or("");
    if (dir_str != "left" && dir_str != "right") {
        throw std::invalid_argument("turn must be 'left' or 'right'");
    }
    const double w = tr.width;
    const auto d0 = tr.d;
    const double x0 = tr.x, z0 = tr.z;
    const auto r = rect_of(x0, z0, d0, w, w);
    sec.grids[tr.grid_idx].road(r[0], r[1], r[2], r[3], tr.h, tr.h, axis_of(d0));

    if (btk::core::json_bool(piece, "railing").value_or(false)) {
        if (std::abs(w - btk::kit::kFloorNarrow) > 1e-6) {
            throw std::invalid_argument("turn railing is only supported on narrow roads");
        }
        const double outer_aside = (dir_str == "right") ? -2.5 : 2.5;
        const auto outer = at_local(x0, z0, d0, 5.0, outer_aside);
        lay_corner_railing(
            layout, sec_idx, sec, outer,
            btk::core::back_of(d0), side_of(d0, dir_str), tr.h + btk::kit::kFloorRise);
    }

    const auto [cx, cz] = at_local(x0, z0, d0, w * 0.5);
    tr.d = side_of(d0, dir_str);
    const auto [nx, nz] = at_local(cx, cz, tr.d, w * 0.5);
    tr.x = nx;
    tr.z = nz;
    tr.floor = FloorKind::Turn;
    record_point(layout, tr.x, tr.h, tr.z);
    return RampSpec{tr.h, tr.h, w};
}

std::optional<RampSpec> lay_area(
    RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val* piece, TrackCursor& tr, yyjson_val* defs) {
    yyjson_val* av = yyjson_obj_get(piece, "area");
    double along = 10.0, across = 10.0;
    if (yyjson_is_num(av)) {
        along = across = yyjson_get_num(av);
    } else if (yyjson_is_arr(av) && yyjson_arr_size(av) >= 2) {
        along = yyjson_get_num(yyjson_arr_get(av, 0));
        across = yyjson_get_num(yyjson_arr_get(av, 1));
    } else {
        throw std::invalid_argument("area must be [along, across] or a number");
    }

    if (tr.floor == FloorKind::Fall) {
        sec.add_grid(tr.x, tr.z);
        tr.grid_idx = sec.grids.size() - 1;
    }

    const double h0 = tr.h;
    const double x0 = tr.x, z0 = tr.z;
    const auto d0 = tr.d;
    const std::size_t base_grid_idx = tr.grid_idx;
    tr.element_grid_idx = base_grid_idx;

    const auto r = rect_of(x0, z0, d0, along, across);
    sec.grids[base_grid_idx].area(r[0], r[1], r[2], r[3], h0);

    if (btk::core::json_bool(piece, "railings").value_or(false)) {
        if (std::min(along, across) < 14.52 - 1e-6) {
            throw std::invalid_argument("area railings require min(along, across) >= 14.52");
        }
        const double rim = h0 + btk::kit::kFloorRise;
        const auto ld = btk::core::left_of(d0);
        const auto rd = btk::core::right_of(d0);
        const auto bd = btk::core::back_of(d0);
        lay_corner_railing(layout, sec_idx, sec, at_local(x0, z0, d0, 0.0, -across * 0.5), d0, rd, rim);
        lay_corner_railing(layout, sec_idx, sec, at_local(x0, z0, d0, 0.0, across * 0.5), d0, ld, rim);
        lay_corner_railing(layout, sec_idx, sec, at_local(x0, z0, d0, along, -across * 0.5), bd, rd, rim);
        lay_corner_railing(layout, sec_idx, sec, at_local(x0, z0, d0, along, across * 0.5), bd, ld, rim);
    }

    if (yyjson_val* blocks = yyjson_obj_get(piece, "blocks"); blocks && yyjson_is_arr(blocks)) {
        std::size_t bi = 0, bm = 0;
        yyjson_val* bv = nullptr;
        yyjson_arr_foreach(blocks, bi, bm, bv) {
            if (!yyjson_is_arr(bv) || yyjson_arr_size(bv) < 3) {
                throw std::invalid_argument("area block entry must be [along, across, height]");
            }
            const double ba = yyjson_get_num(yyjson_arr_get(bv, 0));
            const double bc = yyjson_get_num(yyjson_arr_get(bv, 1));
            const double bh = yyjson_get_num(yyjson_arr_get(bv, 2));
            if (ba < 5.0 - 1e-6 || ba > along - 5.0 + 1e-6 || std::abs(bc) > across * 0.5 - 5.0 + 1e-6) {
                throw std::invalid_argument("area block lies too close to area boundary");
            }
            const auto [bx, bz] = at_local(x0, z0, d0, ba, bc);
            btk::kit::add_block(sec.blocks_mesh, bx, bz, h0, h0 + bh);
        }
    }

    // 4 corner pillars
    const double pillar_y = h0 + btk::kit::kFloorRise - btk::kit::kFloorWall;
    for (double pa : {kPillarInset, along - kPillarInset}) {
        for (double pc : {-(across * 0.5 - kPillarInset), across * 0.5 - kPillarInset}) {
            const auto [px, pz] = at_local(x0, z0, d0, pa, pc);
            layout.pillars.push_back(PillarPlacement{sec_idx, {px, pillar_y, pz}});
        }
    }

    const auto mid = at_local(x0, z0, d0, along * 0.5);
    std::map<std::string, std::pair<std::pair<double, double>, btk::core::Heading2>> sides;
    sides["straight"] = {at_local(x0, z0, d0, along), d0};
    sides["left"] = {at_local(mid.first, mid.second, btk::core::left_of(d0), across * 0.5), btk::core::left_of(d0)};
    sides["right"] = {at_local(mid.first, mid.second, btk::core::right_of(d0), across * 0.5), btk::core::right_of(d0)};

    if (auto nm = btk::core::json_str(piece, "name"); nm.has_value() && !nm->empty()) {
        layout.named[std::string(*nm)] = NamedLocation{
            std::string(*nm), sec_idx, {mid.first, h0, mid.second}, d0, across, {}};
    }

    if (yyjson_val* branches = yyjson_obj_get(piece, "branches"); branches && yyjson_is_arr(branches)) {
        lay_branches(layout, sec_idx, sec, branches, sides, h0, defs);
    }

    std::string exit_side = std::string(btk::core::json_str(piece, "exit").value_or(""));
    if (exit_side.empty()) {
        exit_side = std::string(btk::core::json_str(piece, "turn").value_or("straight"));
    }
    auto sit = sides.find(exit_side);
    if (sit == sides.end()) {
        throw std::invalid_argument("unknown area exit side: " + exit_side);
    }

    const double rise = btk::core::json_num(piece, "rise").value_or(0.0);
    if (rise < 0.0 || rise > kFanReach + 1e-6) {
        throw std::invalid_argument("area rise must be in [0, 16]");
    }
    tr.x = sit->second.first.first;
    tr.z = sit->second.first.second;
    tr.d = sit->second.second;
    if (rise > 0.0) {
        tr.h = h0 + rise;
        sec.add_grid(tr.x, tr.z);
        tr.grid_idx = sec.grids.size() - 1;
    }
    tr.width = btk::kit::kFloorNarrow;
    tr.floor = FloorKind::Area;
    record_point(layout, tr.x, tr.h, tr.z);
    return RampSpec{h0, h0, along};
}

std::optional<RampSpec> lay_trafo(
    RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val* piece, TrackCursor& tr) {
    if (std::abs(tr.width - btk::kit::kFloorNarrow) > 1e-6) {
        throw std::invalid_argument("trafo requires narrow road (width == 5)");
    }
    const std::string kind = capitalize_ball(btk::core::json_str(piece, "trafo").value_or(""));
    const double edge = tr.h + btk::kit::kFloorRise;
    const auto d0 = tr.d;
    const double x0 = tr.x, z0 = tr.z;

    open_grid_edge(sec.grids[tr.grid_idx], x0, z0, d0, btk::kit::kFloorNarrow);
    const auto [f1x, f1z] = at_local(x0, z0, d0, kFunnelLength);
    btk::kit::add_funnel(sec.extras_mesh, f1x, f1z, heading_i(btk::core::back_of(d0)), edge, std::nullopt, false);
    const auto [mx, mz] = at_local(x0, z0, d0, 7.5);
    btk::kit::add_pad(sec.extras_mesh, mx, mz, edge, "Floor_Trafo_" + kind);
    const auto [f2x, f2z] = at_local(x0, z0, d0, 10.0);
    btk::kit::add_funnel(sec.extras_mesh, f2x, f2z, heading_i(d0), edge, std::nullopt, false);

    layout.elements.push_back(PlacedElement{
        "P_Trafo_" + kind, sec_idx, {mx, edge + 0.1, mz}, btk::core::turn_of(d0)});
    layout.trafos.insert(kind);
    layout.last_ball = kind;

    const auto [nx, nz] = at_local(x0, z0, d0, 15.0);
    open_grid_edge(sec.grids[tr.grid_idx], nx, nz, d0, btk::kit::kFloorNarrow);
    tr.x = nx;
    tr.z = nz;
    tr.floor = FloorKind::Trafo;
    record_point(layout, mx, tr.h, mz);
    record_point(layout, tr.x, tr.h, tr.z);
    return RampSpec{tr.h, tr.h, 15.0};
}

std::optional<RampSpec> lay_node(
    RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val* piece, TrackCursor& tr, yyjson_val* defs) {
    const std::string kind(btk::core::json_str(piece, "node").value_or(""));
    const std::string exit_side(btk::core::json_str(piece, "exit").value_or("straight"));
    const double edge = tr.h + btk::kit::kFloorRise;
    const auto d0 = tr.d;
    const double x0 = tr.x, z0 = tr.z;

    if (kind == "octagon") {
        if (std::abs(tr.width - btk::kit::kFloorNarrow) > 1e-6 || tr.floor != FloorKind::Road) {
            throw std::invalid_argument("octagon node requires narrow road");
        }
        open_grid_edge(sec.grids[tr.grid_idx], x0, z0, d0, btk::kit::kFloorNarrow);
        const auto centre = at_local(x0, z0, d0, 7.5);
        std::map<std::string, btk::core::Heading2> out_dirs{
            {"straight", d0},
            {"left", btk::core::left_of(d0)},
            {"right", btk::core::right_of(d0)},
        };
        if (!out_dirs.contains(exit_side)) {
            throw std::invalid_argument("invalid octagon exit side: " + exit_side);
        }
        std::string bside;
        yyjson_val* branches = yyjson_obj_get(piece, "branches");
        if (branches && yyjson_is_arr(branches) && yyjson_arr_size(branches) == 1) {
            yyjson_val* br = yyjson_arr_get(branches, 0);
            bside = std::string(btk::core::json_str(br, "side").value_or(""));
            if (!out_dirs.contains(bside) || bside == exit_side) {
                throw std::invalid_argument("octagon branch must be on a side different from exit");
            }
            const auto bd = out_dirs[bside];
            const auto bq = at_local(centre.first, centre.second, bd, 7.5);
            TrackCursor btr = tr;
            btr.x = bq.first; btr.z = bq.second; btr.d = bd;
            btr.width = btk::kit::kFloorNarrow;
            btr.floor = FloorKind::Node;
            sec.add_grid(bq.first, bq.second);
            btr.grid_idx = sec.grids.size() - 1;
            open_grid_edge(sec.grids[btr.grid_idx], bq.first, bq.second, bd, btk::kit::kFloorNarrow);
            yyjson_val* bpieces = yyjson_obj_get(br, "route");
            if (!bpieces) bpieces = yyjson_obj_get(br, "pieces");
            if (bpieces && yyjson_is_arr(bpieces)) {
                std::size_t pi = 0, pm = 0;
                yyjson_val* bp = nullptr;
                yyjson_arr_foreach(bpieces, pi, pm, bp) {
                    lay_piece_dispatch(layout, sec_idx, sec, bp, btr, defs);
                }
            }
            flush_active_run(sec, btr);
        }
        std::string shut_side = "straight";
        for (const char* s : {"straight", "left", "right"}) {
            if (exit_side != s && bside != s) { shut_side = s; break; }
        }
        layout.module_floors.push_back(PlacedModuleFloor{
            "Octagon", sec_idx, {centre.first, edge, centre.second},
            btk::core::turn_of(out_dirs[shut_side])});
        layout.pillars.push_back(PillarPlacement{sec_idx, {centre.first, edge - btk::kit::kFloorWall, centre.second}});

        tr.d = out_dirs[exit_side];
        const auto [nx, nz] = at_local(centre.first, centre.second, tr.d, 7.5);
        tr.x = nx; tr.z = nz;
        sec.add_grid(nx, nz);
        tr.grid_idx = sec.grids.size() - 1;
        open_grid_edge(sec.grids[tr.grid_idx], nx, nz, tr.d, btk::kit::kFloorNarrow);
        tr.floor = FloorKind::Node;
        record_point(layout, tr.x, tr.h, tr.z);
        return RampSpec{tr.h, tr.h, 15.0};
    }

    if (kind == "diamond") {
        if (tr.floor != FloorKind::Fall || tr.off_floor) {
            throw std::invalid_argument("diamond node must follow a rail/beam fall");
        }
        if (exit_side != "straight") {
            throw std::invalid_argument("diamond node only supports straight exit");
        }
        const auto end = at_local(x0, z0, d0, 5.0);
        const auto out = at_local(end.first, end.second, d0, 17.5);
        const auto centre = at_local(out.first, out.second, d0, -8.12);
        layout.module_floors.push_back(PlacedModuleFloor{
            "Diamond", sec_idx, {centre.first, edge, centre.second}, btk::core::turn_of(d0)});
        layout.pillars.push_back(PillarPlacement{sec_idx, {centre.first, edge - btk::kit::kFloorWall, centre.second}});

        tr.x = out.first; tr.z = out.second;
        sec.add_grid(tr.x, tr.z);
        tr.grid_idx = sec.grids.size() - 1;
        open_grid_edge(sec.grids[tr.grid_idx], tr.x, tr.z, d0, btk::kit::kFloorNarrow);
        tr.width = btk::kit::kFloorNarrow;
        tr.floor = FloorKind::Node;
        record_point(layout, tr.x, tr.h, tr.z);
        return RampSpec{tr.h, tr.h, 12.5};
    }

    throw std::invalid_argument("unknown node kind (expected octagon or diamond): " + kind);
}

std::optional<RampSpec> lay_fall(
    RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val* piece, TrackCursor& tr) {
    const double drop = btk::core::json_num(piece, "fall").value_or(0.0);
    if (drop <= 0.0 || drop > 15.0 + 1e-6) {
        throw std::invalid_argument("fall drop must be in (0, 15]");
    }
    const bool split = btk::core::json_bool(piece, "split").value_or(false);
    if (!tr.active_run.has_value()) {
        if (tr.floor != FloorKind::Log && tr.floor != FloorKind::Trough) {
            throw std::invalid_argument("fall requires an active rail/beam or log/trough");
        }
        tr.h -= drop;
        const auto [nx, nz] = at_local(tr.x, tr.z, tr.d, -5.0);
        tr.x = nx; tr.z = nz;
        tr.floor = FloorKind::Fall;
        tr.off_floor = true;
    } else {
        if (split && !tr.active_run->empty()) {
            const auto& last = tr.active_run->back();
            layout.module_floors.push_back(PlacedModuleFloor{
                "Rail_Split", sec_idx, {last.x, last.y, last.z},
                btk::core::turn_of(btk::core::back_of(tr.d))});
        }
        flush_active_run(sec, tr);
        tr.h -= drop;
        const auto [nx, nz] = at_local(tr.x, tr.z, tr.d, -5.0);
        tr.x = nx; tr.z = nz;
        tr.floor = FloorKind::Fall;
        tr.off_floor = false;
    }
    record_point(layout, tr.x, tr.h, tr.z);
    return std::nullopt;
}

std::optional<RampSpec> lay_rail(
    RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val* piece, TrackCursor& tr) {
    const double len = btk::core::json_num(piece, "rail").value_or(0.0);
    if (len <= 0.0) throw std::invalid_argument("rail length must be > 0");
    const double drop = btk::core::json_num(piece, "drop").value_or(0.0);
    const double hump = btk::core::json_num(piece, "hump").value_or(0.0);
    const double bank = btk::core::json_num(piece, "bank").value_or(0.0);
    const bool railings = btk::core::json_bool(piece, "railings").value_or(false);
    if (railings && std::abs(hump) > 1e-9) {
        throw std::invalid_argument("rail cannot combine railings with hump");
    }

    const double x0 = tr.x, z0 = tr.z, h0 = tr.h;
    if (tr.active_beam && tr.active_run.has_value()) {
        const auto old_beam = *tr.active_run;
        flush_active_run(sec, tr);
        const auto [bx, bz] = at_local(x0, z0, tr.d, -kBeamJoin);
        const double by = btk::kit::rail_height_back(old_beam, kBeamJoin) + kBeamBelow;
        tr.h += kBeamBelow;
        tr.active_run = std::vector<btk::kit::Ring>{
            btk::kit::Ring{bx, by, bz, tr.d.x, tr.d.y, 0.0, btk::kit::kRailGauge, btk::kit::kRailTube},
            btk::kit::Ring{x0, tr.h + btk::kit::kRailAboveV, z0, tr.d.x, tr.d.y, bank, btk::kit::kRailGauge, btk::kit::kRailTube},
        };
        tr.active_beam = false;
    }

    lay_run_common(layout, sec_idx, tr, len, drop, hump, false, false, bank);
    if (auto rib_sp = btk::core::json_num(piece, "ribs"); rib_sp.has_value() && *rib_sp > 0.0 && tr.active_run.has_value()) {
        btk::kit::add_rail_ribs(sec.decoration_mesh, *tr.active_run, *rib_sp, 2.5, false);
    }
    if (railings) {
        const auto [sx, sz] = at_local(x0, z0, tr.d, -kRailingBridge);
        lay_side_railings(
            layout, sec_idx, sec, {sx, sz}, tr.d, len + 2.0 * kRailingBridge, btk::kit::kFloorNarrow,
            h0 + btk::kit::kFloorRise, h0 - drop + btk::kit::kFloorRise, "both", 0.0);
        tr.railed = kRailingBridge;
    }
    tr.floor = FloorKind::Rail;
    return std::nullopt;
}

std::optional<RampSpec> lay_rail_turn(
    RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val* piece, TrackCursor& tr) {
    const std::string dir_str(btk::core::json_str(piece, "rail_turn").value_or(""));
    if (dir_str != "left" && dir_str != "right") {
        throw std::invalid_argument("rail_turn must be 'left' or 'right'");
    }
    const double drop = btk::core::json_num(piece, "drop").value_or(0.0);
    const bool hairpin = btk::core::json_bool(piece, "hairpin").value_or(false);
    const double sign = (dir_str == "right") ? 1.0 : -1.0;
    const auto d0 = tr.d;
    const auto side = side_of(d0, dir_str);
    const double arc = btk::kit::kRailBendRadius * (kPi * 0.5);
    const double x0 = tr.x, z0 = tr.z, h0 = tr.h;

    if (!hairpin) {
        const double straight = btk::kit::kRailBendStep - btk::kit::kRailBendRadius; // 1.9
        const double per = drop / (2.0 * straight + arc);
        const auto [ax, az] = at_local(x0, z0, d0, straight);
        auto bend = btk::kit::rail_bend(
            ax, h0 + btk::kit::kRailAboveV - per * straight, az,
            heading_i(d0), heading_i(side), per * arc);
        for (const auto& r : bend) tr.active_run->push_back(r);
        const auto [nx, nz] = at_local(x0, z0, d0, btk::kit::kRailBendStep, sign * btk::kit::kRailBendStep);
        const double nh = h0 - drop;
        tr.active_run->push_back(btk::kit::Ring{
            nx, nh + btk::kit::kRailAboveV, nz,
            side.x, side.y, 0.0, btk::kit::kRailGauge, btk::kit::kRailTube});
        tr.x = nx; tr.z = nz; tr.h = nh; tr.d = side;
    } else {
        const double per = drop / (2.0 * arc + kHairpinGap);
        auto first = btk::kit::rail_bend(
            x0, h0 + btk::kit::kRailAboveV, z0,
            heading_i(d0), heading_i(side), per * arc);
        const auto [qx, qz] = at_local(x0, z0, d0, btk::kit::kRailBendRadius, sign * (btk::kit::kRailBendRadius + kHairpinGap));
        auto second = btk::kit::rail_bend(
            qx, h0 + btk::kit::kRailAboveV - per * (arc + kHairpinGap), qz,
            heading_i(side), heading_i(btk::core::back_of(d0)), per * arc);
        const std::size_t start_i = tr.active_run->empty() ? 0 : 1;
        for (std::size_t i = start_i; i < first.size(); ++i) tr.active_run->push_back(first[i]);
        for (const auto& r : second) tr.active_run->push_back(r);
        const auto [nx, nz] = at_local(x0, z0, d0, 0.0, sign * (2.0 * btk::kit::kRailBendRadius + kHairpinGap));
        tr.x = nx; tr.z = nz; tr.h = h0 - drop; tr.d = btk::core::back_of(d0);
    }
    tr.floor = FloorKind::Rail;
    record_point(layout, tr.x, tr.h, tr.z);
    return std::nullopt;
}

std::optional<RampSpec> lay_beam(
    RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val* piece, TrackCursor& tr) {
    if (!tr.active_run.has_value()) {
        throw std::invalid_argument("beam requires an active rail or beam");
    }
    const double len = btk::core::json_num(piece, "beam").value_or(0.0);
    if (len <= 0.0) throw std::invalid_argument("beam length must be > 0");
    const double drop = btk::core::json_num(piece, "drop").value_or(0.0);
    const double hump = btk::core::json_num(piece, "hump").value_or(0.0);
    const bool sack = btk::core::json_bool(piece, "sack").value_or(false);
    const bool point = btk::core::json_bool(piece, "point").value_or(false);
    if ((sack || point) && std::abs(hump) < 1e-9) {
        throw std::invalid_argument("beam sack/point requires non-zero hump");
    }

    if (!tr.active_beam) {
        const auto old_rail = *tr.active_run;
        flush_active_run(sec, tr);
        const auto [bx, bz] = at_local(tr.x, tr.z, tr.d, -kBeamJoin);
        const double by = btk::kit::rail_height_back(old_rail, kBeamJoin) - kBeamBelow;
        tr.h -= kBeamBelow;
        tr.active_run = std::vector<btk::kit::Ring>{
            btk::kit::Ring{bx, by, bz, tr.d.x, tr.d.y, 0.0, 0.0, btk::kit::kRailTube},
            btk::kit::Ring{tr.x, tr.h + btk::kit::kRailAboveV, tr.z, tr.d.x, tr.d.y, 0.0, 0.0, btk::kit::kRailTube},
        };
        tr.active_beam = true;
    }

    lay_run_common(layout, sec_idx, tr, len, drop, hump, sack, point, 0.0);
    tr.floor = FloorKind::Beam;
    return std::nullopt;
}

std::optional<RampSpec> lay_beam_turn(
    RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val* piece, TrackCursor& tr) {
    if (!tr.active_run.has_value() || !tr.active_beam) {
        throw std::invalid_argument("beam_turn requires an active beam");
    }
    const std::string dir_str(btk::core::json_str(piece, "beam_turn").value_or(""));
    if (dir_str != "left" && dir_str != "right") {
        throw std::invalid_argument("beam_turn must be 'left' or 'right'");
    }
    const double gap = btk::core::json_num(piece, "gap").value_or(kBeamTurnGap);
    if (gap < 8.0 - 1e-6 || gap > 80.0 + 1e-6) {
        throw std::invalid_argument("beam_turn gap must be in [8, 80]");
    }
    const double sign = (dir_str == "right") ? 1.0 : -1.0;
    const auto d0 = tr.d;
    const auto side = side_of(d0, dir_str);
    const auto b = btk::core::back_of(d0);
    const auto old_beam = *tr.active_run;
    flush_active_run(sec, tr);

    const double y = tr.h + btk::kit::kRailAboveV + kBeamBelow;
    const double R = gap * 0.5;
    const auto [cx, cz] = at_local(tr.x, tr.z, d0, 0.0, sign * R);
    const auto [there_x, there_z] = at_local(tr.x, tr.z, d0, 0.0, sign * gap);

    std::vector<btk::kit::Ring> turn_rings;
    const auto [sx, sz] = at_local(tr.x, tr.z, d0, -kBeamTurnRun);
    const double y0 = btk::kit::rail_height_back(old_beam, kBeamTurnRun) + kBeamBelow;
    turn_rings.push_back(btk::kit::Ring{sx, y0, sz, d0.x, d0.y, 0.0, btk::kit::kRailGauge, btk::kit::kRailTube});
    for (int k = 0; k <= 18; ++k) {
        const double t = static_cast<double>(k) * (kPi / 18.0);
        const double ct = std::cos(t), st = std::sin(t);
        const double rx = cx - side.x * R * ct + d0.x * R * st;
        const double rz = cz - side.y * R * ct + d0.y * R * st;
        const double rdx = d0.x * ct + side.x * st;
        const double rdz = d0.y * ct + side.y * st;
        turn_rings.push_back(btk::kit::Ring{rx, y, rz, rdx, rdz, 0.0, btk::kit::kRailGauge, btk::kit::kRailTube});
    }
    const auto [ex, ez] = at_local(there_x, there_z, b, kBeamTurnRun);
    turn_rings.push_back(btk::kit::Ring{ex, y, ez, b.x, b.y, 0.0, btk::kit::kRailGauge, btk::kit::kRailTube});
    sec.rails.runs.push_back(btk::kit::RailRun{std::move(turn_rings), false});

    tr.x = there_x; tr.z = there_z; tr.d = b;
    tr.active_run = std::vector<btk::kit::Ring>{
        btk::kit::Ring{there_x, tr.h + btk::kit::kRailAboveV, there_z, b.x, b.y, 0.0, 0.0, btk::kit::kRailTube},
    };
    tr.active_beam = true;
    tr.floor = FloorKind::Beam;
    record_point(layout, tr.x, tr.h, tr.z);
    return std::nullopt;
}

std::optional<RampSpec> lay_module(
    RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val* piece, TrackCursor& tr) {
    const std::string kind(btk::core::json_str(piece, "module").value_or(""));
    const double edge = tr.h + btk::kit::kFloorRise;
    const auto d0 = tr.d;
    const double x0 = tr.x, z0 = tr.z, h0 = tr.h;

    // 1. Generic rows: P_Modul_25, P_Modul_26, P_Modul_41
    if (kind == "P_Modul_25" || kind == "P_Modul_26" || kind == "P_Modul_41") {
        const int count = static_cast<int>(btk::core::json_int(piece, "count").value_or(kind == "P_Modul_41" ? 2 : 1));
        double len = 20.0;
        bool end_wall = false;
        std::vector<double> offsets;
        if (kind == "P_Modul_25") {
            len = 20.0; offsets = {5.0};
        } else if (kind == "P_Modul_26") {
            len = 15.0 * count;
            for (int k = 0; k < count; ++k) offsets.push_back(15.0 * (k + 0.5));
            const auto [sx, sz] = at_local(x0, z0, d0, 5.0);
            btk::kit::add_strip(sec.extras_mesh, sx, sz, heading_i(d0), len, edge);
        } else {
            len = 6.0 * count + 1.0;
            end_wall = true;
            for (int k = 0; k < count; ++k) offsets.push_back(3.5 + 6.0 * k);
        }
        open_grid_edge(sec.grids[tr.grid_idx], x0, z0, d0, btk::kit::kFloorNarrow);
        const auto [f1x, f1z] = at_local(x0, z0, d0, 5.0);
        btk::kit::add_funnel(sec.extras_mesh, f1x, f1z, heading_i(btk::core::back_of(d0)), edge, std::nullopt, end_wall);
        const auto [f2x, f2z] = at_local(x0, z0, d0, 5.0 + len);
        btk::kit::add_funnel(sec.extras_mesh, f2x, f2z, heading_i(d0), edge, std::nullopt, end_wall);
        for (std::size_t k = 0; k < offsets.size(); ++k) {
            const auto [mx, mz] = at_local(x0, z0, d0, 5.0 + offsets[k]);
            const double my = (kind == "P_Modul_26") ? (edge + 2.68) : edge;
            const double mt = (kind == "P_Modul_26" && (k % 2 == 1))
                ? btk::core::turn_of(d0) : btk::core::turn_of(btk::core::back_of(d0));
            layout.modules.push_back(PlacedElement{kind, sec_idx, {mx, my, mz}, mt});
            layout.module_floors.push_back(PlacedModuleFloor{kind, sec_idx, {mx, my, mz}, mt});
        }
        const auto [nx, nz] = at_local(x0, z0, d0, 10.0 + len);
        tr.x = nx; tr.z = nz;
        sec.add_grid(nx, nz);
        tr.grid_idx = sec.grids.size() - 1;
        open_grid_edge(sec.grids[tr.grid_idx], nx, nz, d0, btk::kit::kFloorNarrow);
        tr.floor = FloorKind::Module;
        record_point(layout, tr.x, tr.h, tr.z);
        return RampSpec{h0, h0, 10.0 + len};
    }

    // 2 & 3. P_Modul_34 (StoneBox or Maze_34)
    if (kind == "P_Modul_34") {
        open_grid_edge(sec.grids[tr.grid_idx], x0, z0, d0, btk::kit::kFloorNarrow);
        const auto [f1x, f1z] = at_local(x0, z0, d0, 5.0);
        btk::kit::add_funnel(sec.extras_mesh, f1x, f1z, heading_i(btk::core::back_of(d0)), edge, std::nullopt, false);
        if (!btk::core::json_bool(piece, "maze").value_or(false)) {
            const auto [mx, mz] = at_local(x0, z0, d0, 5.0 + 24.6);
            const double mt = btk::core::turn_of(btk::core::back_of(d0));
            layout.modules.push_back(PlacedElement{kind, sec_idx, {mx, edge, mz}, mt});
            layout.module_floors.push_back(PlacedModuleFloor{kind, sec_idx, {mx, edge, mz}, mt});
            const auto [tx, tz] = at_local(x0, z0, d0, 5.0 + 2.5);
            layout.elements.push_back(PlacedElement{"P_Trafo_Stone", sec_idx, {tx, edge + 0.1, tz}, btk::core::turn_of(d0)});
            layout.last_ball = "Stone";
            layout.trafos.insert("Stone");
            const auto [nx, nz] = at_local(x0, z0, d0, 60.0);
            tr.x = nx; tr.z = nz; tr.h = edge + 2.1; tr.width = kFloorWide;
            sec.add_grid(nx, nz);
            tr.grid_idx = sec.grids.size() - 1;
            open_grid_edge(sec.grids[tr.grid_idx], nx, nz, d0, kFloorWide);
            tr.floor = FloorKind::Wide;
            record_point(layout, tr.x, tr.h, tr.z);
            return RampSpec{h0, h0, 60.0};
        } else {
            const auto origin = at_local(f1x, f1z, d0, 17.5, 7.67);
            const double top = edge + 5.0;
            const auto rd = btk::core::right_of(d0);
            const double turn = btk::core::turn_of(rd);
            auto place = [&](double fx, double fz) { return at_local(origin.first, origin.second, d0, fz, fx); };
            for (int k = 0; k < 3; ++k) {
                const auto [px, pz] = place(k * 15.4, 0.0);
                layout.modules.push_back(PlacedElement{kind, sec_idx, {px, top, pz}, turn});
            }
            layout.module_floors.push_back(PlacedModuleFloor{"Maze_34", sec_idx, {origin.first, top, origin.second}, turn});
            const auto [epx, epz] = place(15.68, 0.0);
            layout.elements.push_back(PlacedElement{"P_Extra_Point", sec_idx, {epx, top + 2.5, epz}, 0.0});
            const auto end = place(44.83, 0.0);
            btk::kit::add_funnel(sec.extras_mesh, end.first, end.second, heading_i(rd), top, std::nullopt, false);
            const auto [nx, nz] = at_local(end.first, end.second, rd, 5.0);
            tr.x = nx; tr.z = nz; tr.d = rd; tr.h = top - btk::kit::kFloorRise;
            sec.add_grid(nx, nz);
            tr.grid_idx = sec.grids.size() - 1;
            open_grid_edge(sec.grids[tr.grid_idx], nx, nz, rd, btk::kit::kFloorNarrow);
            tr.floor = FloorKind::Module;
            record_point(layout, tr.x, tr.h, tr.z);
            return RampSpec{h0, h0, 5.0};
        }
    }

    // 4. P_Modul_01 (Pushers)
    if (kind == "P_Modul_01") {
        open_grid_edge(sec.grids[tr.grid_idx], x0, z0, d0, btk::kit::kFloorNarrow);
        const auto [f1x, f1z] = at_local(x0, z0, d0, 5.0);
        btk::kit::add_funnel(sec.extras_mesh, f1x, f1z, heading_i(btk::core::back_of(d0)), edge, std::nullopt, false);
        const double lt = btk::core::turn_of(btk::core::left_of(d0));
        const auto [m1x, m1z] = at_local(x0, z0, d0, 5.0 + 28.15, 2.5);
        const auto [m2x, m2z] = at_local(x0, z0, d0, 5.0 + 38.15, 2.5);
        layout.modules.push_back(PlacedElement{kind, sec_idx, {m1x, edge, m1z}, lt});
        layout.modules.push_back(PlacedElement{kind, sec_idx, {m2x, edge, m2z}, lt});
        layout.module_floors.push_back(PlacedModuleFloor{kind, sec_idx, {m1x, edge, m1z}, lt});
        const auto [nx, nz] = at_local(x0, z0, d0, 57.5);
        tr.x = nx; tr.z = nz;
        sec.add_grid(nx, nz);
        tr.grid_idx = sec.grids.size() - 1;
        open_grid_edge(sec.grids[tr.grid_idx], nx, nz, d0, btk::kit::kFloorNarrow);
        tr.floor = FloorKind::Module;
        record_point(layout, tr.x, tr.h, tr.z);
        return RampSpec{h0, h0, 57.5};
    }

    // 5. P_Modul_29 / P_Modul_30 (Bridges)
    if (kind == "P_Modul_29" || kind == "P_Modul_30") {
        const double gap = (kind == "P_Modul_29") ? 15.33 : 14.8;
        const double along = (kind == "P_Modul_29") ? 6.87 : 7.4;
        const double below = (kind == "P_Modul_29") ? 0.17 : 0.5;
        dock_grid_edge(sec.grids[tr.grid_idx], x0, z0, d0);
        const auto [mx, mz] = at_local(x0, z0, d0, along);
        const double mt = btk::core::turn_of(d0);
        layout.modules.push_back(PlacedElement{kind, sec_idx, {mx, edge - below, mz}, mt});
        layout.module_floors.push_back(PlacedModuleFloor{kind, sec_idx, {mx, edge - below, mz}, mt});
        const auto [nx, nz] = at_local(x0, z0, d0, gap);
        tr.x = nx; tr.z = nz;
        sec.add_grid(nx, nz);
        tr.grid_idx = sec.grids.size() - 1;
        dock_grid_edge(sec.grids[tr.grid_idx], nx, nz, d0);
        tr.floor = FloorKind::Module;
        record_point(layout, tr.x, tr.h, tr.z);
        return std::nullopt;
    }

    // 6. P_Modul_17
    if (kind == "P_Modul_17") {
        open_grid_edge(sec.grids[tr.grid_idx], x0, z0, d0, btk::kit::kFloorNarrow);
        const auto [m1x, m1z] = at_local(x0, z0, d0, 24.61, -11.21);
        const double lt = btk::core::turn_of(btk::core::left_of(d0));
        layout.modules.push_back(PlacedElement{"P_Modul_17", sec_idx, {m1x, edge + 5.43, m1z}, lt});
        layout.module_floors.push_back(PlacedModuleFloor{"P_Modul_17", sec_idx, {m1x, edge + 5.43, m1z}, lt});
        const auto [m2x, m2z] = at_local(x0, z0, d0, 23.33);
        layout.modules.push_back(PlacedElement{"P_Modul_25", sec_idx, {m2x, edge, m2z}, btk::core::turn_of(d0)});
        const auto [nx, nz] = at_local(x0, z0, d0, 33.33);
        tr.x = nx; tr.z = nz;
        sec.add_grid(nx, nz);
        tr.grid_idx = sec.grids.size() - 1;
        open_grid_edge(sec.grids[tr.grid_idx], nx, nz, d0, btk::kit::kFloorNarrow);
        tr.floor = FloorKind::Module;
        record_point(layout, tr.x, tr.h, tr.z);
        return RampSpec{h0, h0, 33.33};
    }

    // 7. P_Modul_19
    if (kind == "P_Modul_19") {
        open_grid_edge(sec.grids[tr.grid_idx], x0, z0, d0, btk::kit::kFloorNarrow);
        const auto [f1x, f1z] = at_local(x0, z0, d0, 5.0);
        btk::kit::add_funnel(sec.extras_mesh, f1x, f1z, heading_i(btk::core::back_of(d0)), edge, std::nullopt, false);
        const auto [mx, mz] = at_local(x0, z0, d0, 5.0 + 7.53, -5.0);
        const double bt = btk::core::turn_of(btk::core::back_of(d0));
        layout.modules.push_back(PlacedElement{"P_Modul_19", sec_idx, {mx, edge, mz}, bt});
        layout.module_floors.push_back(PlacedModuleFloor{"P_Modul_19", sec_idx, {mx, edge, mz}, bt});
        const auto [bx, bz] = at_local(x0, z0, d0, 5.0 + 8.7, -14.85);
        layout.elements.push_back(PlacedElement{"P_Ball_Stone", sec_idx, {bx, edge + 3.13, bz}, 0.0});
        const auto [nx, nz] = at_local(x0, z0, d0, 26.65);
        tr.x = nx; tr.z = nz;
        sec.add_grid(nx, nz);
        tr.grid_idx = sec.grids.size() - 1;
        open_grid_edge(sec.grids[tr.grid_idx], nx, nz, d0, btk::kit::kFloorNarrow);
        tr.floor = FloorKind::Module;
        record_point(layout, tr.x, tr.h, tr.z);
        return RampSpec{h0, h0, 26.65};
    }

    // 8. P_Modul_03 (Lift)
    if (kind == "P_Modul_03") {
        open_grid_edge(sec.grids[tr.grid_idx], x0, z0, d0, btk::kit::kFloorNarrow);
        const auto [f1x, f1z] = at_local(x0, z0, d0, 5.0);
        btk::kit::add_funnel(sec.extras_mesh, f1x, f1z, heading_i(btk::core::back_of(d0)), edge, std::nullopt, true);
        const auto [mx, mz] = at_local(x0, z0, d0, 15.87);
        const double my = edge + 10.76;
        const double bt = btk::core::turn_of(btk::core::back_of(d0));
        layout.modules.push_back(PlacedElement{"P_Modul_03", sec_idx, {mx, my, mz}, bt});
        layout.module_floors.push_back(PlacedModuleFloor{"P_Modul_03", sec_idx, {mx, my, mz}, bt});
        const auto [ox, oz] = at_local(x0, z0, d0, 15.87 + 35.94);
        btk::kit::add_funnel(sec.extras_mesh, ox, oz, heading_i(d0), my + 6.884, std::nullopt, false);
        const auto [nx, nz] = at_local(x0, z0, d0, 56.81);
        tr.x = nx; tr.z = nz; tr.h = my + 6.884 - btk::kit::kFloorRise;
        sec.add_grid(ox, oz);
        tr.grid_idx = sec.grids.size() - 1;
        open_grid_edge(sec.grids[tr.grid_idx], nx, nz, d0, btk::kit::kFloorNarrow);
        tr.floor = FloorKind::Module;
        record_point(layout, tr.x, tr.h, tr.z);
        return RampSpec{h0, h0, 56.81};
    }

    // 9. P_Modul_08 (Swing)
    if (kind == "P_Modul_08") {
        open_grid_edge(sec.grids[tr.grid_idx], x0, z0, d0, btk::kit::kFloorNarrow);
        const auto [f1x, f1z] = at_local(x0, z0, d0, 5.0);
        btk::kit::add_funnel(sec.extras_mesh, f1x, f1z, heading_i(btk::core::back_of(d0)), edge, std::nullopt, false);
        const auto [mx, mz] = at_local(x0, z0, d0, 17.5);
        const double dt = btk::core::turn_of(d0);
        layout.modules.push_back(PlacedElement{"P_Modul_08", sec_idx, {mx, edge - 1.5, mz}, dt});
        layout.module_floors.push_back(PlacedModuleFloor{"P_Modul_08", sec_idx, {mx, edge - 1.5, mz}, dt});
        const auto [f2x, f2z] = at_local(x0, z0, d0, 30.0);
        btk::kit::add_funnel(sec.extras_mesh, f2x, f2z, heading_i(d0), edge, std::nullopt, false);
        const auto [nx, nz] = at_local(x0, z0, d0, 35.0);
        tr.x = nx; tr.z = nz;
        sec.add_grid(nx, nz);
        tr.grid_idx = sec.grids.size() - 1;
        open_grid_edge(sec.grids[tr.grid_idx], nx, nz, d0, btk::kit::kFloorNarrow);
        tr.floor = FloorKind::Module;
        record_point(layout, tr.x, tr.h, tr.z);
        return RampSpec{h0, h0, 35.0};
    }

    // 10. P_Modul_37 (Switch)
    if (kind == "P_Modul_37") {
        const std::string side(btk::core::json_str(piece, "side").value_or("right"));
        const std::string name(btk::core::json_str(piece, "name").value_or("switch"));
        open_grid_edge(sec.grids[tr.grid_idx], x0, z0, d0, btk::kit::kFloorNarrow);
        btk::kit::add_channel(sec.extras_mesh, x0, z0, heading_i(d0), 0.25, edge);
        const auto [c2x, c2z] = at_local(x0, z0, d0, 19.75);
        btk::kit::add_channel(sec.extras_mesh, c2x, c2z, heading_i(d0), 0.25, edge);
        const double sign = (side == "right") ? 1.0 : -1.0;
        const auto out = side_of(d0, side);
        const auto [mx, mz] = at_local(x0, z0, d0, 10.0, sign * 13.77);
        layout.modules.push_back(PlacedElement{"P_Modul_37", sec_idx, {mx, edge, mz}, btk::core::turn_of(out)});
        layout.module_floors.push_back(PlacedModuleFloor{"P_Modul_37", sec_idx, {mx, edge, mz}, btk::core::turn_of(out)});
        const auto [lx, lz] = at_local(x0, z0, d0, 10.0, sign * 22.5);
        layout.switches[name] = SwitchNode{name, sec_idx, {lx, h0, lz}, out, edge + 0.43};
        const auto [nx, nz] = at_local(x0, z0, d0, 20.0);
        tr.x = nx; tr.z = nz;
        sec.add_grid(nx, nz);
        tr.grid_idx = sec.grids.size() - 1;
        open_grid_edge(sec.grids[tr.grid_idx], nx, nz, d0, btk::kit::kFloorNarrow);
        tr.floor = FloorKind::Module;
        record_point(layout, tr.x, tr.h, tr.z);
        return RampSpec{h0, h0, 20.0};
    }

    // Generic fallback for any other module kind
    const double len = btk::core::json_num(piece, "length").value_or(10.0);
    const auto [mx, mz] = at_local(x0, z0, d0, len * 0.5);
    layout.modules.push_back(PlacedElement{kind, sec_idx, {mx, edge, mz}, btk::core::turn_of(d0)});
    const auto [nx, nz] = at_local(x0, z0, d0, len);
    tr.x = nx; tr.z = nz;
    sec.add_grid(nx, nz);
    tr.grid_idx = sec.grids.size() - 1;
    tr.floor = FloorKind::Module;
    record_point(layout, tr.x, tr.h, tr.z);
    return RampSpec{h0, h0, len};
}

std::optional<RampSpec> lay_fan(
    RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val* piece, TrackCursor& tr) {
    if (!tr.active_run.has_value() || tr.active_beam) {
        throw std::invalid_argument("fan requires an active rail");
    }
    const double rise = btk::core::json_num(piece, "fan").value_or(0.0);
    if (rise <= 0.0 || rise > kFanReach + 1e-6) {
        throw std::invalid_argument("fan rise must be in (0, 16]");
    }
    const auto end = tr.active_run->back();
    flush_active_run(sec, tr);
    const double bottom = end.y - 4.64;
    const double top = bottom + 5.0;
    const auto [mx, mz] = at_local(end.x, end.z, tr.d, 2.5);
    layout.module_floors.push_back(PlacedModuleFloor{
        "FanBlock", sec_idx, {mx, bottom, mz}, btk::core::turn_of(btk::core::left_of(tr.d))});
    layout.elements.push_back(PlacedElement{"P_Modul_18", sec_idx, {mx, bottom + 4.66, mz}, 0.0});

    const auto [nx, nz] = at_local(end.x, end.z, tr.d, 5.0);
    tr.x = nx; tr.z = nz;
    tr.h = top + rise - btk::kit::kFloorRise;
    sec.add_grid(nx, nz);
    tr.grid_idx = sec.grids.size() - 1;
    tr.floor = FloorKind::Area;
    record_point(layout, tr.x, tr.h, tr.z);
    return RampSpec{tr.h, tr.h, 5.0};
}

std::optional<RampSpec> lay_tower(
    RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val*, TrackCursor& tr) {
    if (!tr.active_run.has_value() || tr.active_beam) {
        throw std::invalid_argument("tower requires an active rail");
    }
    const auto d0 = tr.d;
    const auto end = tr.active_run->back();
    const auto [ex, ez] = at_local(end.x, end.z, d0, 15.0);
    tr.active_run->push_back(btk::kit::Ring{
        ex, end.y, ez, d0.x, d0.y, 0.0, btk::kit::kRailGauge, btk::kit::kRailTube});
    flush_active_run(sec, tr);

    const auto [fx, fz] = at_local(ex, ez, d0, 3.655, -0.283);
    const double above = end.y + 4.462;
    const auto [ox, oz] = at_local(fx, fz, d0, 0.48, -17.9);
    const auto d_out = btk::core::left_of(d0);

    layout.module_floors.push_back(PlacedModuleFloor{
        "FanTower", sec_idx, {fx, above, fz}, btk::core::turn_of(btk::core::right_of(d0))});
    layout.elements.push_back(PlacedElement{"P_Modul_18", sec_idx, {fx, above, fz}, 0.0});
    btk::kit::add_funnel(sec.extras_mesh, ox, oz, heading_i(d_out), above + 0.11, std::nullopt, false);

    const auto [nx, nz] = at_local(ox, oz, d_out, 5.0);
    tr.x = nx; tr.z = nz; tr.d = d_out;
    tr.h = above + 0.11 - btk::kit::kFloorRise;
    sec.add_grid(nx, nz);
    tr.grid_idx = sec.grids.size() - 1;
    open_grid_edge(sec.grids[tr.grid_idx], nx, nz, d_out, btk::kit::kFloorNarrow);
    tr.floor = FloorKind::Module;
    record_point(layout, tr.x, tr.h, tr.z);
    return RampSpec{tr.h, tr.h, 5.0};
}

std::optional<RampSpec> lay_cradle(
    RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val*, TrackCursor& tr) {
    if (!tr.active_run.has_value() || tr.active_beam) {
        throw std::invalid_argument("cradle requires an active rail");
    }
    const auto d0 = tr.d;
    const auto end = tr.active_run->back();
    flush_active_run(sec, tr);

    const auto left = btk::core::left_of(d0);
    const auto right = btk::core::right_of(d0);
    const double mx = end.x - (-0.05) * left.x + 3.838 * d0.x;
    const double mz = end.z - (-0.05) * left.y + 3.838 * d0.y;
    const double below = end.y - 9.0935;

    layout.elements.push_back(PlacedElement{
        "P_Ball_Wood", sec_idx,
        {end.x - 6.43 * d0.x, end.y + 2.08, end.z - 6.43 * d0.y}, 0.0});
    layout.module_floors.push_back(PlacedModuleFloor{
        "Cradle", sec_idx, {mx, below, mz}, btk::core::turn_of(left)});

    tr.x = mx + 7.5 * right.x;
    tr.z = mz + 7.5 * right.y;
    tr.d = right;
    tr.h = below + 2.5 - btk::kit::kFloorRise;
    sec.add_grid(tr.x, tr.z);
    tr.grid_idx = sec.grids.size() - 1;
    open_grid_edge(sec.grids[tr.grid_idx], tr.x, tr.z, right, btk::kit::kFloorNarrow);
    tr.floor = FloorKind::Road;
    record_point(layout, tr.x, tr.h, tr.z);
    return RampSpec{tr.h, tr.h, 0.0};
}

std::optional<RampSpec> lay_log(
    RouteLayout& layout, int sec_idx, SectorData&, yyjson_val* piece, TrackCursor& tr) {
    const double raw_len = btk::core::json_num(piece, "log").value_or(0.0);
    const int segs = static_cast<int>(std::llround(raw_len / 50.0));
    if (segs < 1 || segs > 8 || std::abs(raw_len - segs * 50.0) > 1e-4) {
        throw std::invalid_argument("log length must be 1..8 multiples of 50");
    }
    const bool climb = btk::core::json_bool(piece, "climb").value_or(false);

    btk::core::Heading2 d1 = tr.d;
    double top = tr.h;
    std::pair<double, double> start{};
    if (tr.floor == FloorKind::Fall) {
        const auto p5 = at_local(tr.x, tr.z, tr.d, 5.0);
        start = at_local(p5.first, p5.second, tr.d, -25.0);
    } else if (tr.floor == FloorKind::Trough) {
        start = at_local(tr.x, tr.z, tr.d, 0.5);
    } else if (tr.floor == FloorKind::Log) {
        const auto turn_s = btk::core::json_str(piece, "turn");
        const auto drop_v = btk::core::json_num(piece, "drop");
        if (!turn_s.has_value() || !drop_v.has_value()) {
            throw std::invalid_argument("consecutive log requires 'turn' and 'drop'");
        }
        const auto cross = at_local(tr.x, tr.z, tr.d, -25.0);
        d1 = side_of(tr.d, *turn_s);
        top = tr.h - *drop_v;
        start = at_local(cross.first, cross.second, d1, -25.0);
    } else {
        throw std::invalid_argument("log must follow fall, trough, or log");
    }

    const auto [mx, mz] = at_local(start.first, start.second, d1, raw_len * 0.5);
    layout.module_floors.push_back(PlacedModuleFloor{
        "Log_" + std::to_string(segs), sec_idx, {mx, top - 2.26, mz}, btk::core::turn_of(d1)});

    double total_len = raw_len;
    auto end = at_local(start.first, start.second, d1, raw_len);
    if (climb) {
        if (layout.last_ball != "Paper") {
            layout.warnings.push_back(
                "only a paper ball rides the climbing logs' fans; the ball reaches them as " + layout.last_ball);
        }
        const auto c0 = end;
        const double top0 = top;
        layout.module_floors.push_back(PlacedModuleFloor{
            "LogClimb", sec_idx, {c0.first, top0, c0.second}, btk::core::turn_of(btk::core::left_of(d1))});
        struct ClimbFan { double along; double up; double above; };
        for (const auto& cf : std::vector<ClimbFan>{
                 {77.66, -0.845, 11.0}, {127.70, 10.261, 21.0}, {177.69, 20.265, 31.0}}) {
            const auto [fx, fz] = at_local(c0.first, c0.second, d1, cf.along);
            layout.elements.push_back(PlacedElement{"P_Modul_18", sec_idx, {fx, top0 + cf.up, fz}, 0.0});
            record_point(layout, fx, top0, fz, top0 + cf.above + 2.0);
        }
        const auto [tx, tz] = at_local(c0.first, c0.second, d1, 158.6);
        layout.elements.push_back(PlacedElement{"P_Trafo_Wood", sec_idx, {tx, top0 + 31.057, tz}, btk::core::turn_of(d1)});
        layout.last_ball = "Wood";
        layout.trafos.insert("Wood");
        record_point(layout, tx, top0, tz);

        const auto [hx, hz] = at_local(c0.first, c0.second, d1, 272.30);
        layout.elements.push_back(PlacedElement{"P_Modul_18", sec_idx, {hx, top0 + 19.219, hz}, 0.0});
        record_point(layout, hx, top0, hz, std::nullopt, 30);

        end = at_local(end.first, end.second, d1, 333.3);
        top += 20.0;
        total_len += 333.3;
    }

    tr.x = end.first; tr.z = end.second; tr.d = d1; tr.h = top;
    tr.floor = FloorKind::Log;
    const auto [px, pz] = at_local(end.first, end.second, d1, -25.0);
    record_point(layout, px, top, pz);
    return RampSpec{top, top, total_len};
}

std::optional<RampSpec> lay_trough(
    RouteLayout& layout, int sec_idx, SectorData&, yyjson_val* piece, TrackCursor& tr) {
    const double len = btk::core::json_num(piece, "trough").value_or(0.0);
    const int segs = static_cast<int>(std::llround(len / 50.0));
    if (segs < 1 || segs > 8 || std::abs(len - segs * 50.0) > 1e-4) {
        throw std::invalid_argument("trough length must be 1..8 multiples of 50");
    }
    const bool holes = btk::core::json_bool(piece, "holes").value_or(false);
    if (holes && std::abs(len - 350.0) > 1e-4) {
        throw std::invalid_argument("trough with holes requires length == 350");
    }

    std::pair<double, double> start{};
    const double bottom = tr.h;
    if (tr.floor == FloorKind::Fall) {
        start = at_local(tr.x, tr.z, tr.d, 5.0 - (tr.off_floor ? 0.0 : 10.0));
    } else if (tr.floor == FloorKind::Trough) {
        const auto hop = btk::core::json_str(piece, "hop");
        if (!hop.has_value() || (*hop != "left" && *hop != "right")) {
            throw std::invalid_argument("consecutive trough requires 'hop': left|right");
        }
        if (tr.trough_len < 100.0 - 1e-4) {
            throw std::invalid_argument("trough hop requires previous trough length >= 100");
        }
        const double sign = (*hop == "right") ? 1.0 : -1.0;
        start = at_local(tr.x, tr.z, tr.d, -50.0, sign * 19.6);
    } else {
        throw std::invalid_argument("trough must follow fall or trough");
    }

    const auto [mx, mz] = at_local(start.first, start.second, tr.d, len * 0.5);
    const std::string kind = holes ? "Trough_Holes" : ("Trough_" + std::to_string(segs));
    layout.module_floors.push_back(PlacedModuleFloor{
        kind, sec_idx, {mx, bottom + 2.36, mz}, btk::core::turn_of(tr.d)});
    if (holes) {
        for (int k = 0; k < 4; ++k) {
            const double along = 75.0 + 50.0 * k;
            const double aside = (k % 2 == 0 ? 6.3 : -6.3);
            const auto [px, pz] = at_local(start.first, start.second, tr.d, along, aside);
            layout.elements.push_back(PlacedElement{"P_Extra_Point", sec_idx, {px, bottom + 2.36 + 4.5, pz}, 0.0});
        }
    }

    const auto [nx, nz] = at_local(start.first, start.second, tr.d, len);
    tr.x = nx; tr.z = nz; tr.h = bottom;
    tr.floor = FloorKind::Trough;
    tr.trough_len = len;
    record_point(layout, tr.x, tr.h, tr.z);
    return RampSpec{bottom, bottom, len};
}

std::optional<RampSpec> lay_walkway(
    RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val* piece, TrackCursor& tr) {
    if (std::abs(tr.width - btk::kit::kFloorNarrow) > 1e-6) {
        throw std::invalid_argument("walkway requires narrow road");
    }
    const bool is_long = btk::core::json_bool(piece, "long").value_or(false);
    const double wlen = is_long ? 130.09 : 70.32;
    const double edge = tr.h + btk::kit::kFloorRise;
    const auto d0 = tr.d;
    const double x0 = tr.x, z0 = tr.z, h0 = tr.h;

    open_grid_edge(sec.grids[tr.grid_idx], x0, z0, d0, btk::kit::kFloorNarrow);
    const auto [f1x, f1z] = at_local(x0, z0, d0, 5.0);
    btk::kit::add_funnel(sec.extras_mesh, f1x, f1z, heading_i(btk::core::back_of(d0)), edge, std::nullopt, true);
    const auto [mx, mz] = at_local(x0, z0, d0, 5.0 + wlen * 0.5);
    layout.module_floors.push_back(PlacedModuleFloor{
        is_long ? "Modul42_Long" : "Modul42", sec_idx, {mx, edge - 0.41, mz},
        is_long ? btk::core::turn_of(btk::core::right_of(d0)) : btk::core::turn_of(d0)});
    const auto [f2x, f2z] = at_local(x0, z0, d0, 5.0 + wlen);
    btk::kit::add_funnel(sec.extras_mesh, f2x, f2z, heading_i(d0), edge, std::nullopt, true);

    const auto [nx, nz] = at_local(x0, z0, d0, 10.0 + wlen);
    tr.x = nx; tr.z = nz;
    sec.add_grid(nx, nz);
    tr.grid_idx = sec.grids.size() - 1;
    open_grid_edge(sec.grids[tr.grid_idx], nx, nz, d0, btk::kit::kFloorNarrow);
    tr.floor = FloorKind::Road;
    record_point(layout, tr.x, tr.h, tr.z);
    return RampSpec{h0, h0, 10.0 + wlen};
}

std::optional<RampSpec> lay_plank(
    RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val*, TrackCursor& tr) {
    if (std::abs(tr.width - btk::kit::kFloorNarrow) > 1e-6) {
        throw std::invalid_argument("plank requires narrow road");
    }
    const double edge = tr.h + btk::kit::kFloorRise;
    const auto d0 = tr.d;
    const double x0 = tr.x, z0 = tr.z, h0 = tr.h;

    open_grid_edge(sec.grids[tr.grid_idx], x0, z0, d0, btk::kit::kFloorNarrow);
    const auto [f1x, f1z] = at_local(x0, z0, d0, 5.0);
    btk::kit::add_funnel(sec.extras_mesh, f1x, f1z, heading_i(btk::core::back_of(d0)), edge, std::nullopt, true);
    const auto [mx, mz] = at_local(x0, z0, d0, 10.0);
    layout.module_floors.push_back(PlacedModuleFloor{"Modul27", sec_idx, {mx, edge + 1.25, mz}, btk::core::turn_of(d0)});
    const auto [f2x, f2z] = at_local(x0, z0, d0, 15.0);
    btk::kit::add_funnel(sec.extras_mesh, f2x, f2z, heading_i(d0), edge, std::nullopt, true);

    const auto [nx, nz] = at_local(x0, z0, d0, 20.0);
    tr.x = nx; tr.z = nz;
    sec.add_grid(nx, nz);
    tr.grid_idx = sec.grids.size() - 1;
    open_grid_edge(sec.grids[tr.grid_idx], nx, nz, d0, btk::kit::kFloorNarrow);
    tr.floor = FloorKind::Road;
    record_point(layout, tr.x, tr.h, tr.z);
    return RampSpec{h0, h0, 20.0};
}

std::optional<RampSpec> lay_twist(
    RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val*, TrackCursor& tr) {
    if (std::abs(tr.width - btk::kit::kFloorNarrow) > 1e-6) {
        throw std::invalid_argument("twist requires narrow road");
    }
    const double tlen = 2.0 * 29.33;
    const double edge = tr.h + btk::kit::kFloorRise;
    const auto d0 = tr.d;
    const double x0 = tr.x, z0 = tr.z, h0 = tr.h;

    open_grid_edge(sec.grids[tr.grid_idx], x0, z0, d0, btk::kit::kFloorNarrow);
    const auto [f1x, f1z] = at_local(x0, z0, d0, 5.0);
    btk::kit::add_funnel(sec.extras_mesh, f1x, f1z, heading_i(btk::core::back_of(d0)), edge, std::nullopt, false);
    const auto [mx, mz] = at_local(x0, z0, d0, 5.0 + 29.33, -0.62);
    layout.module_floors.push_back(PlacedModuleFloor{
        "Modul11", sec_idx, {mx, edge + 3.19, mz}, btk::core::turn_of(btk::core::right_of(d0))});
    const auto [f2x, f2z] = at_local(x0, z0, d0, 5.0 + tlen);
    btk::kit::add_funnel(sec.extras_mesh, f2x, f2z, heading_i(d0), edge, std::nullopt, false);

    const auto [nx, nz] = at_local(x0, z0, d0, 10.0 + tlen);
    tr.x = nx; tr.z = nz;
    sec.add_grid(nx, nz);
    tr.grid_idx = sec.grids.size() - 1;
    open_grid_edge(sec.grids[tr.grid_idx], nx, nz, d0, btk::kit::kFloorNarrow);
    tr.floor = FloorKind::Road;
    record_point(layout, tr.x, tr.h, tr.z);
    return RampSpec{h0, h0, 10.0 + tlen};
}

std::optional<RampSpec> lay_jump(
    RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val*, TrackCursor& tr) {
    if (std::abs(tr.width - btk::kit::kFloorNarrow) > 1e-6) {
        throw std::invalid_argument("jump requires narrow road");
    }
    const double edge = tr.h + btk::kit::kFloorRise;
    const auto d0 = tr.d;
    const double x0 = tr.x, z0 = tr.z, h0 = tr.h;

    open_grid_edge(sec.grids[tr.grid_idx], x0, z0, d0, btk::kit::kFloorNarrow);
    const auto [f1x, f1z] = at_local(x0, z0, d0, 5.0);
    btk::kit::add_funnel(sec.extras_mesh, f1x, f1z, heading_i(btk::core::back_of(d0)), edge, std::nullopt, true);
    const auto [mx, mz] = at_local(x0, z0, d0, 33.2);
    layout.module_floors.push_back(PlacedModuleFloor{"Modul02", sec_idx, {mx, edge - 11.84, mz}, btk::core::turn_of(d0)});
    const auto [f2x, f2z] = at_local(x0, z0, d0, 90.69);
    btk::kit::add_funnel(sec.extras_mesh, f2x, f2z, heading_i(d0), edge - 25.02, std::nullopt, false);

    const auto [nx, nz] = at_local(x0, z0, d0, 95.69);
    tr.x = nx; tr.z = nz; tr.h = h0 - 25.02;
    sec.add_grid(nx, nz);
    tr.grid_idx = sec.grids.size() - 1;
    open_grid_edge(sec.grids[tr.grid_idx], nx, nz, d0, btk::kit::kFloorNarrow);
    tr.floor = FloorKind::Road;
    record_point(layout, tr.x, tr.h, tr.z);
    return RampSpec{h0, h0, 95.69};
}

std::optional<RampSpec> lay_spiral(
    RouteLayout& layout, int sec_idx, SectorData& sec, yyjson_val*, TrackCursor& tr) {
    if (tr.floor != FloorKind::Wide) {
        throw std::invalid_argument("the wood spiral leaves a wide road");
    }
    const auto d0 = tr.d;
    const double x0 = tr.x, z0 = tr.z, h0 = tr.h;
    open_grid_edge(sec.grids[tr.grid_idx], x0, z0, d0, kFloorWide);
    layout.module_floors.push_back(PlacedModuleFloor{"Spiral", sec_idx, {x0, h0, z0}, btk::core::turn_of(d0)});
    for (const auto [along, right] : std::vector<std::pair<double, double>>{
             {5.0, 0.0}, {5.0, 58.94}, {45.58, 58.94}, {45.58, 24.47}, {17.23, 24.47}, {17.23, 83.41}}) {
        const auto [spx, spz] = at_local(x0, z0, d0, along, right);
        record_point(layout, spx, h0, spz);
    }

    const auto [nx, nz] = at_local(x0, z0, d0, 52.82, 83.41);
    tr.x = nx; tr.z = nz; tr.h = h0 + 80.05;
    sec.add_grid(nx, nz);
    tr.grid_idx = sec.grids.size() - 1;
    tr.width = kFloorWide;
    tr.floor = FloorKind::Wide;
    record_point(layout, tr.x, tr.h, tr.z);
    return RampSpec{h0, h0, 52.82};
}

} // namespace btk::route::detail
