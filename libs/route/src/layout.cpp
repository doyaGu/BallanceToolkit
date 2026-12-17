#include <set>
#include "btk/route/layout.hpp"
#include "layout_internal.hpp"

#include "btk/core/obj.hpp"
#include "btk/core/embedded_assets.hpp"
#include "btk/core/project.hpp"
#include "btk/game/catalog.hpp"
#include "btk/kit/architecture.hpp"
#include "btk/kit/pieces.hpp"
#include "btk/kit/railings.hpp"
#include "btk/kit/sculpt.hpp"
#include "btk/kit/shapes.hpp"
#include "btk/route/analysis.hpp"
#include "btk/route/progression.hpp"
#include "btk/route/shadow_split.hpp"
#include "btk/route/specs.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <set>
#include <sstream>
#include <stdexcept>

namespace btk::route {

bool PortSection::is_standard_floor() const noexcept {
    return kind == "floor" &&
           std::abs(bank) <= 1e-4 &&
           std::abs(width - btk::kit::kFloorNarrow) <= 1e-4 &&
           profile == btk::kit::v_section();
}

bool PortSection::is_standard_rail() const noexcept {
    return kind == "rail" &&
           std::abs(bank) <= 1e-4 &&
           std::abs(gauge - btk::kit::kRailGauge) <= 1e-4 &&
           std::abs(radius - btk::kit::kRailTube) <= 1e-4;
}

namespace detail {

btk::core::Heading2 parse_heading_str(std::string_view s) {
    if (s == "+x") return {1.0, 0.0};
    if (s == "-x") return {-1.0, 0.0};
    if (s == "+z") return {0.0, 1.0};
    if (s == "-z") return {0.0, -1.0};
    throw std::invalid_argument("unknown heading: " + std::string(s));
}

double element_lift(std::string_view kind) {
    if (kind == "P_Modul_18") return -kFanBelow;
    if (kind == "P_Extra_Life") return 2.56;
    if (kind == "P_Extra_Point") return 2.5;
    if (kind == "P_Box") return 2.5;
    if (kind == "P_Dome") return 0.0;
    if (kind == "P_Ball_Paper" || kind == "P_Ball_Stone" || kind == "P_Ball_Wood") return kBallRadius;
    if (kind.rfind("P_Trafo_", 0) == 0) return 0.1;
    return 0.0;
}

void record_point(RouteLayout& layout, double x, double y, double z) {
    layout.points.push_back({x, z});
    layout.points3d.push_back({x, y, z});
}

void open_grid_edge(
    btk::kit::Floors& grid, double x, double z, btk::core::Heading2 d, double width) {
    const auto seg = across_of(x, z, d, width);
    grid.open_edge(seg[0], seg[1], seg[2], seg[3]);
}

void dock_grid_edge(btk::kit::Floors& grid, double x, double z, btk::core::Heading2 d) {
    const auto seg = across_of(x, z, d, btk::kit::kFloorNarrow);
    grid.dock(seg[0], seg[1], seg[2], seg[3]);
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

void prepare_grid(
    RouteLayout&, int, SectorData& sec, TrackCursor& tr, std::string_view incoming_kind) {
    if (!tr.free_port.has_value()) return;
    const auto d = snap_cardinal(tr.d);
    const auto& sec_info = tr.free_port->section;
    if (sec_info.kind == "floor") {
        if (!sec_info.is_standard_floor()) {
            throw std::invalid_argument("cannot transition from non-standard freeform floor section back to grid");
        }
        if (incoming_kind == "area") {
            throw std::invalid_argument("area cannot directly follow a freeform floor piece");
        }
        sec.add_grid(tr.x, tr.z);
        tr.grid_idx = sec.grids.size() - 1;
        open_grid_edge(sec.grids[tr.grid_idx], tr.x, tr.z, d, btk::kit::kFloorNarrow);
        tr.width = btk::kit::kFloorNarrow;
    } else if (sec_info.kind == "rail") {
        if (!sec_info.is_standard_rail()) {
            throw std::invalid_argument("cannot transition from non-standard freeform rail section back to grid");
        }
        sec.add_grid(tr.x, tr.z);
        tr.grid_idx = sec.grids.size() - 1;
    }
    tr.d = d;
    tr.free_port.reset();
}

void dock_wide_enter(RouteLayout& layout, int sec_idx, SectorData& sec, TrackCursor& tr) {
    open_grid_edge(sec.grids[tr.grid_idx], tr.x, tr.z, tr.d, kFloorWide);
    layout.module_floors.push_back(PlacedModuleFloor{
        "RailDock", sec_idx, {tr.x, tr.h, tr.z}, btk::core::turn_of(btk::core::left_of(tr.d))});
    const auto [nx, nz] = at_local(tr.x, tr.z, tr.d, 5.0);
    tr.x = nx;
    tr.z = nz;
    tr.h -= (0.58 + btk::kit::kRailAboveV);
    tr.active_run = std::vector<btk::kit::Ring>{
        btk::kit::Ring{tr.x, tr.h + btk::kit::kRailAboveV, tr.z,
                       tr.d.x, tr.d.y, 0.0, btk::kit::kRailGauge, btk::kit::kRailTube},
    };
    tr.active_beam = false;
}

void dock_wide_exit(RouteLayout& layout, int sec_idx, SectorData& sec, TrackCursor& tr) {
    const auto end = tr.active_run->back();
    flush_active_run(sec, tr);
    const auto [nx, nz] = at_local(end.x, end.z, tr.d, 5.0);
    tr.x = nx;
    tr.z = nz;
    tr.h = end.y + 0.58;
    layout.module_floors.push_back(PlacedModuleFloor{
        "RailDock", sec_idx, {tr.x, tr.h, tr.z}, btk::core::turn_of(btk::core::right_of(tr.d))});
    sec.add_grid(tr.x, tr.z);
    tr.grid_idx = sec.grids.size() - 1;
    open_grid_edge(sec.grids[tr.grid_idx], tr.x, tr.z, tr.d, kFloorWide);
    tr.width = kFloorWide;
    tr.floor = FloorKind::Wide;
}

void lay_railing(
    RouteLayout& layout,
    int sec_idx,
    SectorData& sec,
    const std::vector<std::pair<double, double>>& posts,
    const std::vector<double>& rims,
    btk::core::Heading2 in0,
    btk::core::Heading2 in1) {
    if (posts.size() < 2 || posts.size() != rims.size()) return;
    std::vector<btk::core::Vec3d> path;
    path.reserve(posts.size());
    for (std::size_t i = 0; i < posts.size(); ++i) {
        path.push_back({posts[i].first, rims[i], posts[i].second});
    }
    sec.railings.push_back(std::move(path));
    layout.module_floors.push_back(PlacedModuleFloor{
        "Clamp", sec_idx, {posts.front().first, rims.front(), posts.front().second},
        btk::core::turn_of(btk::core::right_of(in0))});
    layout.module_floors.push_back(PlacedModuleFloor{
        "Clamp", sec_idx, {posts.back().first, rims.back(), posts.back().second},
        btk::core::turn_of(btk::core::right_of(in1))});
}

void lay_corner_railing(
    RouteLayout& layout,
    int sec_idx,
    SectorData& sec,
    std::pair<double, double> corner,
    btk::core::Heading2 u,
    btk::core::Heading2 v,
    double rim) {
    const std::pair<double, double> p0{
        corner.first + kRailingArm * u.x - kRailingInset * v.x,
        corner.second + kRailingArm * u.y - kRailingInset * v.y};
    const std::pair<double, double> p1{
        corner.first - kRailingInset * u.x - kRailingInset * v.x,
        corner.second - kRailingInset * u.y - kRailingInset * v.y};
    const std::pair<double, double> p2{
        corner.first - kRailingInset * u.x + kRailingArm * v.x,
        corner.second - kRailingInset * u.y + kRailingArm * v.y};
    lay_railing(layout, sec_idx, sec, {p0, p1, p2}, {rim, rim, rim}, v, u);
}

void lay_side_railings(
    RouteLayout& layout,
    int sec_idx,
    SectorData& sec,
    std::pair<double, double> start,
    btk::core::Heading2 d,
    double len,
    double width,
    double rim0,
    double rim1,
    std::string_view sides,
    double inset) {
    auto emit_one = [&](double sign) {
        const double aside = sign * (width * 0.5 + kRailingInset);
        const auto p0 = at_local(start.first, start.second, d, inset, aside);
        const auto p1 = at_local(start.first, start.second, d, len - inset, aside);
        const auto inward = (sign > 0.0) ? btk::core::left_of(d) : btk::core::right_of(d);
        lay_railing(layout, sec_idx, sec, {p0, p1}, {rim0, rim1}, inward, inward);
    };
    if (sides == "right" || sides == "both") emit_one(1.0);
    if (sides == "left" || sides == "both") emit_one(-1.0);
}

void place_elements(
    RouteLayout& layout,
    int sec_idx,
    SectorData& sec,
    yyjson_val* elems,
    std::pair<double, double> start_p,
    btk::core::Heading2 start_d,
    const RampSpec& ramp,
    std::optional<std::size_t> area_grid_idx) {
    if (!elems || !yyjson_is_arr(elems)) return;
    std::size_t i = 0, m = 0;
    yyjson_val* ev = nullptr;
    yyjson_arr_foreach(elems, i, m, ev) {
        if (!yyjson_is_obj(ev)) continue;
        const std::string kind(btk::core::json_str(ev, "kind").value_or(""));
        if (kind.empty()) continue;
        double a = 0.0, c = 0.0;
        if (yyjson_val* atv = yyjson_obj_get(ev, "at"); atv && yyjson_is_arr(atv) && yyjson_arr_size(atv) >= 2) {
            a = yyjson_get_num(yyjson_arr_get(atv, 0));
            c = yyjson_get_num(yyjson_arr_get(atv, 1));
        }
        const double up = btk::core::json_num(ev, "up").value_or(0.0);
        const int pile = static_cast<int>(btk::core::json_int(ev, "pile").value_or(1));
        if (pile > 1 && kind != "P_Box") {
            throw std::invalid_argument("element pile > 1 is only allowed for P_Box");
        }
        const double frac = (ramp.len > 1e-9) ? std::clamp(a / ramp.len, 0.0, 1.0) : 0.0;
        const double floor_y = ramp.y0 + (ramp.y1 - ramp.y0) * frac;
        const auto [ex, ez] = at_local(start_p.first, start_p.second, start_d, a, c);
        if (kind == "P_Modul_18") {
            if (!area_grid_idx.has_value()) {
                throw std::invalid_argument("P_Modul_18 element is only allowed on an area piece");
            }
            sec.grids[*area_grid_idx].hole(ex - 2.5, ez - 2.5, ex + 2.5, ez + 2.5);
            layout.housings.push_back(HousingPlacement{sec_idx, {ex, floor_y - kFanBelow, ez}});
        }
        const double lift = element_lift(kind);
        for (int p = 0; p < pile; ++p) {
            layout.elements.push_back(PlacedElement{
                kind, sec_idx, {ex, floor_y + lift + up + p * kBoxPile, ez}, btk::core::turn_of(start_d)});
        }
    }
}

void lay_branches(
    RouteLayout& layout,
    int sec_idx,
    SectorData& sec,
    yyjson_val* branches,
    const std::map<std::string, std::pair<std::pair<double, double>, btk::core::Heading2>>& sides,
    double base_h,
    yyjson_val* defs) {
    std::size_t bi = 0, bm = 0;
    yyjson_val* br = nullptr;
    yyjson_arr_foreach(branches, bi, bm, br) {
        if (!yyjson_is_obj(br)) continue;
        const std::string side(btk::core::json_str(br, "side").value_or(""));
        auto sit = sides.find(side);
        if (sit == sides.end()) {
            throw std::invalid_argument("unknown branch side: " + side);
        }
        const double br_rise = btk::core::json_num(br, "rise").value_or(0.0);
        const auto [sp, sd] = sit->second;
        if (btk::core::json_bool(br, "push").value_or(false)) {
            const auto [bx, bz] = at_local(sp.first, sp.second, sd, -5.0);
            layout.elements.push_back(PlacedElement{"P_Ball_Stone", sec_idx, {bx, base_h + kBallRadius, bz}, 0.0});
        }
        TrackCursor btr;
        btr.x = sp.first;
        btr.z = sp.second;
        btr.h = base_h + br_rise;
        btr.d = sd;
        btr.width = btk::kit::kFloorNarrow;
        btr.floor = FloorKind::Area;
        if (br_rise > 0.0 || sec.grids.empty()) {
            sec.add_grid(btr.x, btr.z);
            btr.grid_idx = sec.grids.size() - 1;
        } else {
            btr.grid_idx = sec.grids.size() - 1;
        }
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
}

std::string detect_piece_kind(yyjson_val* piece) {
    static constexpr std::array<const char*, 31> kAllKinds = {
        "road", "area", "turn", "rail", "beam", "rail_turn", "beam_turn",
        "trafo", "node", "fall", "fan", "tower", "cradle", "log", "trough",
        "walkway", "plank", "twist", "jump", "spiral", "connector",
        "rail_path", "beam_path", "floor_path", "floor_polygon",
        "fan_shaft", "helix", "switchback", "drop_shaft", "room", "module",
    };
    const bool suppress_turn =
        yyjson_obj_get(piece, "log") != nullptr ||
        yyjson_obj_get(piece, "trough") != nullptr ||
        yyjson_obj_get(piece, "area") != nullptr;

    std::string matched;
    for (const char* k : kAllKinds) {
        if (suppress_turn && std::string_view(k) == "turn") continue;
        if (yyjson_obj_get(piece, k) != nullptr) {
            if (!matched.empty()) {
                throw std::invalid_argument(
                    "route piece cannot specify multiple kinds: '" + matched + "' and '" + k + "'");
            }
            matched = k;
        }
    }
    if (matched.empty()) {
        // Legacy convenience aliases
        if (yyjson_obj_get(piece, "gap")) return "gap";
        if (yyjson_obj_get(piece, "strip")) return "strip";
        if (yyjson_obj_get(piece, "use")) return "use";
    }
    return matched;
}

void lay_piece_dispatch(
    RouteLayout& layout,
    int sec_idx,
    SectorData& sec,
    yyjson_val* piece,
    TrackCursor& tr,
    yyjson_val* defs) {
    if (!piece || !yyjson_is_obj(piece)) {
        throw std::invalid_argument("route piece must be a JSON object");
    }

    // Macro / definition expansion ("use")
    if (yyjson_obj_get(piece, "use") && defs && yyjson_is_obj(defs)) {
        const auto def_name = btk::core::json_str(piece, "use").value_or("");
        const int rep = static_cast<int>(btk::core::json_int(piece, "repeat").value_or(1));
        yyjson_val* def_entry = yyjson_obj_get(defs, std::string(def_name).c_str());
        yyjson_val* def_pieces = (def_entry && yyjson_is_obj(def_entry))
            ? yyjson_obj_get(def_entry, "pieces")
            : def_entry;
        if (def_pieces && yyjson_is_arr(def_pieces)) {
            for (int r = 0; r < rep; ++r) {
                std::size_t di = 0, dm = 0;
                yyjson_val* dp = nullptr;
                yyjson_arr_foreach(def_pieces, di, dm, dp) {
                    lay_piece_dispatch(layout, sec_idx, sec, dp, tr, defs);
                }
            }
            return;
        }
    }

    const std::string kind = detect_piece_kind(piece);
    if (kind.empty()) {
        throw std::invalid_argument("route piece has no recognized piece kind");
    }

    // Optional deck change allocates a fresh Floors grid when on standard grid floors
    if (auto deck_v = btk::core::json_int(piece, "deck"); deck_v.has_value()) {
        const int new_deck = static_cast<int>(*deck_v);
        if (tr.deck.has_value() && *tr.deck != new_deck &&
            !tr.active_run.has_value() && !tr.free_port.has_value() &&
            (tr.floor == FloorKind::Road || tr.floor == FloorKind::Wide ||
             tr.floor == FloorKind::Area || tr.floor == FloorKind::Turn)) {
            open_grid_edge(sec.grids[tr.grid_idx], tr.x, tr.z, tr.d, tr.width);
            sec.add_grid(tr.x, tr.z);
            tr.grid_idx = sec.grids.size() - 1;
            open_grid_edge(sec.grids[tr.grid_idx], tr.x, tr.z, tr.d, tr.width);
        }
        tr.deck = new_deck;
    }

    // Freeform family (5 kinds)
    if (kind == "floor_path" || kind == "rail_path" || kind == "beam_path" ||
        kind == "connector" || kind == "floor_polygon") {
        lay_freeform(layout, sec_idx, sec, kind, piece, tr, defs);
        return;
    }

    // Room family (1 kind)
    if (kind == "room") {
        lay_room(layout, sec_idx, sec, piece, tr);
        return;
    }

    // Vertical family (4 kinds)
    if (kind == "fan_shaft" || kind == "helix" || kind == "switchback" || kind == "drop_shaft") {
        const std::pair<double, double> start_p{tr.x, tr.z};
        const auto start_d = tr.d;
        tr.element_grid_idx.reset();
        const auto ramp = lay_vertical(layout, sec_idx, sec, kind, piece, tr, defs);
        if (kind != "helix" && ramp.has_value()) {
            place_elements(layout, sec_idx, sec, yyjson_obj_get(piece, "elements"),
                           start_p, start_d, *ramp, tr.element_grid_idx);
        }
        return;
    }

    // Legacy gap / strip convenience pieces
    if (kind == "gap") {
        flush_active_run(sec, tr);
        const double len = btk::core::json_num(piece, "gap").value_or(0.0);
        const double drop = btk::core::json_num(piece, "drop").value_or(0.0);
        const auto [nx, nz] = at_local(tr.x, tr.z, tr.d, len);
        tr.x = nx; tr.z = nz; tr.h -= drop;
        sec.add_grid(tr.x, tr.z);
        tr.grid_idx = sec.grids.size() - 1;
        record_point(layout, tr.x, tr.h, tr.z);
        return;
    }
    if (kind == "strip") {
        flush_active_run(sec, tr);
        const double len = btk::core::json_num(piece, "strip").value_or(0.0);
        const double edge = tr.h + btk::kit::kFloorRise;
        btk::kit::add_strip(sec.extras_mesh, tr.x, tr.z, heading_i(tr.d), len, edge);
        const auto [nx, nz] = at_local(tr.x, tr.z, tr.d, len);
        tr.x = nx; tr.z = nz;
        sec.add_grid(tr.x, tr.z);
        tr.grid_idx = sec.grids.size() - 1;
        record_point(layout, tr.x, tr.h, tr.z);
        return;
    }

    // Grid / Rail / Beam / Native Module pre-checks & automatic rail docking
    prepare_grid(layout, sec_idx, sec, tr, kind);

    const bool is_rail_family = (kind == "rail" || kind == "rail_turn" ||
                                 kind == "beam" || kind == "beam_turn");
    const bool stays_on_run = is_rail_family || kind == "fall" ||
                              kind == "cradle" || kind == "fan" || kind == "tower";

    if (tr.active_beam && kind != "beam" && kind != "beam_turn" && kind != "rail" && kind != "fall") {
        throw std::invalid_argument("active beam can only transition to beam, beam_turn, rail, or fall");
    }

    // Auto-dock entering rail from grid floor
    if ((kind == "rail" || kind == "rail_turn") && !tr.active_run.has_value()) {
        if (tr.floor == FloorKind::Wide) {
            dock_wide_enter(layout, sec_idx, sec, tr);
        } else {
            dock_grid_edge(sec.grids[tr.grid_idx], tr.x, tr.z, tr.d);
            tr.active_run = std::vector<btk::kit::Ring>{
                btk::kit::Ring{tr.x, tr.h + btk::kit::kRailAboveV, tr.z,
                               tr.d.x, tr.d.y, 0.0, btk::kit::kRailGauge, btk::kit::kRailTube},
            };
            tr.active_beam = false;
        }
    }

    // Auto-dock leaving rail onto road or area
    if (!stays_on_run && tr.active_run.has_value()) {
        const bool wide_road = (kind == "road") &&
            (btk::core::json_str(piece, "width").value_or("") == "wide" ||
             std::abs(btk::core::json_num(piece, "width").value_or(0.0) - kFloorWide) < 1e-6);
        if (wide_road) {
            dock_wide_exit(layout, sec_idx, sec, tr);
        } else {
            flush_active_run(sec, tr);
            sec.add_grid(tr.x, tr.z);
            tr.grid_idx = sec.grids.size() - 1;
            dock_grid_edge(sec.grids[tr.grid_idx], tr.x, tr.z, tr.d);
        }
    }

    const std::pair<double, double> start_p{tr.x, tr.z};
    const auto start_d = tr.d;
    tr.element_grid_idx.reset();

    std::optional<RampSpec> ramp;
    if (kind == "road") ramp = lay_road(layout, sec_idx, sec, piece, tr);
    else if (kind == "turn") ramp = lay_turn(layout, sec_idx, sec, piece, tr);
    else if (kind == "area") ramp = lay_area(layout, sec_idx, sec, piece, tr, defs);
    else if (kind == "trafo") ramp = lay_trafo(layout, sec_idx, sec, piece, tr);
    else if (kind == "node") ramp = lay_node(layout, sec_idx, sec, piece, tr, defs);
    else if (kind == "fall") ramp = lay_fall(layout, sec_idx, sec, piece, tr);
    else if (kind == "rail") ramp = lay_rail(layout, sec_idx, sec, piece, tr);
    else if (kind == "rail_turn") ramp = lay_rail_turn(layout, sec_idx, sec, piece, tr);
    else if (kind == "beam") ramp = lay_beam(layout, sec_idx, sec, piece, tr);
    else if (kind == "beam_turn") ramp = lay_beam_turn(layout, sec_idx, sec, piece, tr);
    else if (kind == "module") ramp = lay_module(layout, sec_idx, sec, piece, tr);
    else if (kind == "fan") ramp = lay_fan(layout, sec_idx, sec, piece, tr);
    else if (kind == "tower") ramp = lay_tower(layout, sec_idx, sec, piece, tr);
    else if (kind == "cradle") ramp = lay_cradle(layout, sec_idx, sec, piece, tr);
    else if (kind == "log") ramp = lay_log(layout, sec_idx, sec, piece, tr);
    else if (kind == "trough") ramp = lay_trough(layout, sec_idx, sec, piece, tr);
    else if (kind == "walkway") ramp = lay_walkway(layout, sec_idx, sec, piece, tr);
    else if (kind == "plank") ramp = lay_plank(layout, sec_idx, sec, piece, tr);
    else if (kind == "twist") ramp = lay_twist(layout, sec_idx, sec, piece, tr);
    else if (kind == "jump") ramp = lay_jump(layout, sec_idx, sec, piece, tr);
    else if (kind == "spiral") ramp = lay_spiral(layout, sec_idx, sec, piece, tr);

    if (ramp.has_value()) {
        place_elements(layout, sec_idx, sec, yyjson_obj_get(piece, "elements"),
                       start_p, start_d, *ramp, tr.element_grid_idx);
    }
}

} // namespace detail

namespace {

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
    for (const auto& p : points3d) my = std::min(my, p.y);
    return my;
}

std::string RouteLayout::plan_summary() const {
    std::ostringstream os;
    os << "Route: " << (name.empty() ? "Level" : name) << "\n";
    os << "Sectors: " << sectors.size() << "\n";
    os << "Start: (" << start.first << ", " << start.second << ") heading=(" << heading.x << "," << heading.y << ")\n";
    os << "Checkpoints: " << checkpoints.size() << ", Elements: " << elements.size()
       << ", Modules: " << modules.size() << ", ModuleFloors: " << module_floors.size() << "\n";
    if (balloon.has_value()) {
        os << "Balloon: (" << balloon->position.x << ", " << balloon->position.y << ", " << balloon->position.z << ")\n";
    }
    return os.str();
}

RouteLayout layout_route(yyjson_val* route_obj) {
    using namespace detail;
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
    record_point(layout, layout.start.first, layout.marker_y, layout.start.second);

    yyjson_val* sectors_val = yyjson_obj_get(route_obj, "sectors");
    if (!sectors_val || !yyjson_is_arr(sectors_val) || yyjson_arr_size(sectors_val) == 0) {
        throw std::invalid_argument("route must contain at least one sector");
    }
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
        const auto [px, pz] = at_local(marker.first, marker.second, d, opening + kFunnelLength);

        layout.sectors.emplace_back();
        auto& sec = layout.sectors.back();
        layout.sector_starts.push_back(SectorStartInfo{layout.last_ball, layout.points.size() - 1});

        auto& grid = sec.add_grid(px, pz);
        const auto [fx, fz] = at_local(marker.first, marker.second, d, opening);
        btk::kit::add_funnel(sec.extras_mesh, fx, fz, heading_i(d), edge, gap, false);
        open_grid_edge(grid, px, pz, d, btk::kit::kFloorNarrow);
        record_point(layout, px, edge - btk::kit::kFloorRise, pz);

        TrackCursor tr;
        tr.x = px;
        tr.z = pz;
        tr.h = edge - btk::kit::kFloorRise;
        tr.d = d;
        tr.width = btk::kit::kFloorNarrow;
        tr.grid_idx = 0;

        std::size_t pi = 0, pm = 0;
        yyjson_val* piece = nullptr;
        yyjson_arr_foreach(pieces, pi, pm, piece) {
            NamedLocation pose;
            pose.name = "route/sectors/" + std::to_string(sec_idx-1) + "/" + std::to_string(pi);
            if (auto id = btk::core::json_str(piece, "id")) pose.name = "route/id/" + std::string(*id);
            pose.position = {tr.x,tr.h,tr.z};
            pose.heading = tr.d;
            pose.sector = sec_idx;
            pose.width = tr.width;
            layout.entry_poses.emplace(pose.name,pose);
            const auto before = layout.modules.size();
            const auto pts_before = layout.points3d.size();
            const btk::core::Vec3d entry_pt{tr.x, tr.h, tr.z};
            lay_piece_dispatch(layout, sec_idx, sec, piece, tr, defs);
            const btk::core::Vec3d exit_pt{tr.x, tr.h, tr.z};
            bool is_vert_piece = false;
            for (const char* vk : {"fan_shaft", "helix", "switchback", "drop_shaft"}) {
                if (yyjson_obj_get(piece, vk)) { is_vert_piece = true; break; }
            }
            if (is_vert_piece) {
                layout.has_vertical_pieces = true;
                double x0 = std::min(entry_pt.x, exit_pt.x), x1 = std::max(entry_pt.x, exit_pt.x);
                double y0 = std::min(entry_pt.y, exit_pt.y), y1 = std::max(entry_pt.y, exit_pt.y);
                double z0 = std::min(entry_pt.z, exit_pt.z), z1 = std::max(entry_pt.z, exit_pt.z);
                for (std::size_t k = pts_before; k < layout.points3d.size(); ++k) {
                    const auto& pt = layout.points3d[k];
                    x0 = std::min(x0, pt.x); x1 = std::max(x1, pt.x);
                    y0 = std::min(y0, pt.y); y1 = std::max(y1, pt.y);
                    z0 = std::min(z0, pt.z); z1 = std::max(z1, pt.z);
                }
                const double pad = 0.75 * std::sqrt(2.0 * std::max(1.0, y1 - y0) / 0.018) + 16.0;
                layout.vertical_corridors.push_back(Box6{x0 - pad, x1 + pad, y0 - 8.0, y1 + 12.0, z0 - pad, z1 + pad});
            }
            pose.position = {tr.x,tr.h,tr.z};
            pose.heading = tr.d;
            layout.exit_poses.emplace(pose.name,pose);
            {
                std::map<std::string, int> counts;
                for (auto j = before; j < layout.modules.size(); ++j) {
                    const auto& kind = layout.modules[j].kind;
                    auto key = pose.name + "/mechanism/" + kind + "/" +
                               std::to_string(counts[kind]++);
                    if (!layout.mechanism_ids.emplace(key, j).second)
                        throw std::invalid_argument("duplicate mechanism: " + key);
                }
            }
        }

        flush_active_run(sec, tr);
        const auto d_end = snap_cardinal(tr.d);
        d = d_end;
        edge = tr.h + btk::kit::kFloorRise;
        if (!tr.free_port.has_value()) {
            open_grid_edge(sec.grids[tr.grid_idx], tr.x, tr.z, d, btk::kit::kFloorNarrow);
        }

        const bool is_last = (s + 1 == n_sectors);
        const auto [efx, efz] = at_local(tr.x, tr.z, d, kFunnelLength);
        btk::kit::add_funnel(
            sec.extras_mesh, efx, efz, heading_i(btk::core::back_of(d)), edge,
            is_last ? std::nullopt : std::optional<double>(kCheckpointGap),
            is_last);

        if (is_last) {
            const auto [bx, bz] = at_local(tr.x, tr.z, d, kFunnelLength + kBalloonReach);
            layout.balloon = MarkerPlacement{{bx, edge - kBalloonBelowRoad, bz}, d};
            record_point(layout, bx, edge - kBalloonBelowRoad, bz);
        } else {
            const auto [cx, cz] = at_local(tr.x, tr.z, d, kFunnelLength + kCheckpointOpening);
            marker = {cx, cz};
            layout.checkpoints.push_back(MarkerPlacement{{cx, edge - kRoadAboveMarker, cz}, d});
            record_point(layout, cx, edge - kRoadAboveMarker, cz);
        }
    }

    // Top-level freeform placements (enforces heading contract matching test_architecture_boundaries.py)
    if (yyjson_val* pl = yyjson_obj_get(route_obj, "placements"); pl && yyjson_is_arr(pl)) {
        std::size_t pi = 0, pm = 0;
        yyjson_val* item = nullptr;
        yyjson_arr_foreach(pl, pi, pm, item) {
            if (!yyjson_is_obj(item)) continue;
            const std::string kind(btk::core::json_str(item, "kind").value_or(""));
            if (kind.empty()) throw std::invalid_argument("placement requires 'kind'");
            const int sec_num = static_cast<int>(btk::core::json_int(item, "sector").value_or(1));
            if (sec_num < 1 || sec_num > static_cast<int>(layout.sectors.size())) {
                throw std::invalid_argument("placement sector out of range: " + std::to_string(sec_num));
            }
            yyjson_val* posv = yyjson_obj_get(item, "position");
            if (!posv) posv = yyjson_obj_get(item, "at");
            if (!posv || !yyjson_is_arr(posv) || yyjson_arr_size(posv) < 3) {
                throw std::invalid_argument("placement '" + kind + "' requires 3-element position");
            }
            const btk::core::Vec3d pos{
                yyjson_get_num(yyjson_arr_get(posv, 0)),
                yyjson_get_num(yyjson_arr_get(posv, 1)),
                yyjson_get_num(yyjson_arr_get(posv, 2)),
            };
            double turn_deg = 0.0;
            yyjson_val* hv = yyjson_obj_get(item, "heading");
            if (kind == "beam" || kind == "rail" || kind == "road" || kind == "ramp") {
                if (!hv || yyjson_is_null(hv)) {
                    throw std::invalid_argument("freeform placement '" + kind + "' requires explicit 'heading'");
                }
            }
            if (hv && yyjson_is_str(hv)) {
                const std::string_view hs(yyjson_get_str(hv), yyjson_get_len(hv));
                auto hd = btk::core::Heading2{1.0, 0.0};
                if (hs == "+x") hd = {1.0, 0.0};
                else if (hs == "-x") hd = {-1.0, 0.0};
                else if (hs == "+z") hd = {0.0, 1.0};
                else if (hs == "-z") hd = {0.0, -1.0};
                else throw std::invalid_argument("unknown placement heading: " + std::string(hs));
                turn_deg = btk::core::turn_of(hd);
            } else if (hv && yyjson_is_num(hv)) {
                turn_deg = yyjson_get_num(hv);
            } else if (auto yv = btk::core::json_num(item, "yaw")) {
                turn_deg = *yv;
            } else if (auto tv = btk::core::json_num(item, "turn")) {
                turn_deg = *tv;
            }
            if (kind.rfind("P_Modul_", 0) == 0) {
                layout.modules.push_back(PlacedElement{kind, sec_num, pos, turn_deg});
            } else if (kind.rfind("P_", 0) == 0) {
                layout.elements.push_back(PlacedElement{kind, sec_num, pos, turn_deg});
            }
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

    // Archive existing manifest/route snapshot into .history/ before overwriting
    if (std::filesystem::is_regular_file(out_dir / "manifest.json")) {
        std::error_code hec;
        const auto ts = std::chrono::duration_cast<std::chrono::seconds>(
                            std::chrono::system_clock::now().time_since_epoch())
                            .count();
        const auto hdir = out_dir / ".history" / ("build_" + std::to_string(ts));
        if (!std::filesystem::exists(hdir, hec)) {
            std::filesystem::create_directories(hdir, hec);
            for (const char* snap : {"manifest.json", "route.json", "build_info.json"}) {
                const auto src = out_dir / snap;
                if (std::filesystem::is_regular_file(src, hec)) {
                    std::filesystem::copy_file(src, hdir / snap, std::filesystem::copy_options::overwrite_existing, hec);
                }
            }
        }
    }

    // 1. Expand templates (`definitions` / `use` / `${param}` / `mirror`) before layout
    const std::string expanded_json = expand_route_templates(route_obj);
    auto expanded_doc = btk::core::JsonDoc::parse(expanded_json);
    yyjson_val* eff_route = expanded_doc.root();

    auto layout = layout_route(eff_route);
    if (!opts.name.empty()) layout.name = opts.name;

    // 2. Geometry clash warnings
    for (const auto& cw : detect_clashes(layout)) {
        layout.warnings.push_back(cw.message);
    }

    // Load previous sector cache for --incremental builds
    struct PrevSecCache {
        std::string input_key;
        std::vector<std::string> floor_files;
        std::vector<std::string> block_files;
        std::vector<std::string> stopper_files;
        std::vector<std::string> rail_files;
        std::vector<std::string> rib_files;
        std::vector<std::string> railing_files;
    };
    std::map<int, PrevSecCache> prev_cache;
    if (opts.incremental && std::filesystem::is_regular_file(out_dir / "sector_cache.json")) {
        try {
            std::ifstream cf(out_dir / "sector_cache.json", std::ios::binary);
            std::ostringstream cbuf;
            cbuf << cf.rdbuf();
            auto pcdoc = btk::core::JsonDoc::parse(cbuf.str());
            if (yyjson_val* pr = pcdoc.root(); pr && yyjson_is_obj(pr)) {
                std::size_t ci = 0, cm = 0;
                yyjson_val* ck = nullptr;
                yyjson_val* cv = nullptr;
                yyjson_obj_foreach(pr, ci, cm, ck, cv) {
                    const int snum = std::stoi(std::string(yyjson_get_str(ck), yyjson_get_len(ck)));
                    PrevSecCache entry;
                    entry.input_key = std::string(btk::core::json_str(cv, "input_key").value_or(""));
                    if (yyjson_val* files = yyjson_obj_get(cv, "files"); files && yyjson_is_obj(files)) {
                        std::size_t fi = 0, fm = 0;
                        yyjson_val* fk = nullptr;
                        yyjson_val* fv = nullptr;
                        yyjson_obj_foreach(files, fi, fm, fk, fv) {
                            const std::string fn(yyjson_get_str(fk), yyjson_get_len(fk));
                            if (fn.rfind("sector", 0) == 0) entry.floor_files.push_back(fn);
                            else if (fn.rfind("blocks", 0) == 0) entry.block_files.push_back(fn);
                            else if (fn.rfind("stoppers", 0) == 0) entry.stopper_files.push_back(fn);
                            else if (fn.rfind("rails", 0) == 0) entry.rail_files.push_back(fn);
                            else if (fn.rfind("ribs", 0) == 0) entry.rib_files.push_back(fn);
                            else if (fn.rfind("railings", 0) == 0) entry.railing_files.push_back(fn);
                        }
                    }
                    prev_cache.emplace(snum, std::move(entry));
                }
            }
        } catch (...) {
        }
    }

    // 3. Sector mesh generation + incremental cache keys
    std::vector<SupportLayerInput> support_layers;
    btk::core::JsonMutDoc cache_doc;
    yyjson_mut_val* cache_root = yyjson_mut_obj(cache_doc.get());
    yyjson_mut_doc_set_root(cache_doc.get(), cache_root);
    std::vector<int> reused_sectors;
    std::vector<int> rebuilt_sectors;
    yyjson_val* raw_sectors = yyjson_obj_get(eff_route, "sectors");

    for (std::size_t i = 0; i < layout.sectors.size(); ++i) {
        const int sec_idx = static_cast<int>(i + 1);
        auto& sec = layout.sectors[i];

        std::string sec_input_key;
        if (raw_sectors && yyjson_is_arr(raw_sectors) && i < yyjson_arr_size(raw_sectors)) {
            char* raw = yyjson_val_write(yyjson_arr_get(raw_sectors, i), 0, nullptr);
            if (raw) {
                sec_input_key = btk::core::sha256_text(raw);
                std::free(raw);
            }
        }

        bool can_reuse = false;
        if (opts.incremental && !sec_input_key.empty()) {
            if (auto pit = prev_cache.find(sec_idx);
                pit != prev_cache.end() && pit->second.input_key == sec_input_key &&
                !pit->second.floor_files.empty()) {
                auto all_exist = [&](const std::vector<std::string>& fs) {
                    for (const auto& f : fs) {
                        if (!std::filesystem::is_regular_file(out_dir / f)) return false;
                    }
                    return true;
                };
                if (all_exist(pit->second.floor_files) && all_exist(pit->second.block_files) &&
                    all_exist(pit->second.stopper_files) && all_exist(pit->second.rail_files) &&
                    all_exist(pit->second.rib_files) && all_exist(pit->second.railing_files)) {
                    can_reuse = true;
                    sec.floor_files = pit->second.floor_files;
                    sec.block_files = pit->second.block_files;
                    sec.stopper_files = pit->second.stopper_files;
                    sec.rail_files = pit->second.rail_files;
                    sec.rib_files = pit->second.rib_files;
                    sec.railing_files = pit->second.railing_files;
                    SupportLayerInput fl{"sector_" + std::to_string(sec_idx), sec_idx, false, {}};
                    for (const auto& f : sec.floor_files) {
                        auto ts = btk::core::read_obj(out_dir / f);
                        fl.triangles.insert(fl.triangles.end(), ts.begin(), ts.end());
                    }
                    if (!fl.triangles.empty()) support_layers.push_back(std::move(fl));
                    if (!sec.rail_files.empty()) {
                        SupportLayerInput rl{"rails_" + std::to_string(sec_idx), sec_idx, true, {}};
                        for (const auto& f : sec.rail_files) {
                            auto ts = btk::core::read_obj(out_dir / f);
                            rl.triangles.insert(rl.triangles.end(), ts.begin(), ts.end());
                        }
                        if (!rl.triangles.empty()) support_layers.push_back(std::move(rl));
                    }
                    reused_sectors.push_back(sec_idx);
                }
            }
        }

        if (!can_reuse) {
            rebuilt_sectors.push_back(sec_idx);
            std::vector<btk::core::MeshBuilder> floor_meshes;
            for (const auto& grid : sec.grids) {
                btk::core::MeshBuilder gm;
                grid.build(gm);
                if (gm.face_count() > 0) floor_meshes.push_back(std::move(gm));
            }
            if (sec.extras_mesh.face_count() > 0) floor_meshes.push_back(sec.extras_mesh);

            std::vector<btk::core::MeshBuilder> shadow_safe;
            SupportLayerInput floor_layer{"sector_" + std::to_string(sec_idx), sec_idx, false, {}};
            for (auto& fm : floor_meshes) {
                const auto tris = btk::core::read_obj_text(fm.to_obj_text());
                floor_layer.triangles.insert(floor_layer.triangles.end(), tris.begin(), tris.end());
                if (triangles_have_vertical_overlap(tris)) {
                    auto split = split_overlapping_triangles(tris);
                    for (auto& sm : split) shadow_safe.push_back(std::move(sm));
                } else {
                    shadow_safe.push_back(std::move(fm));
                }
            }
            if (!floor_layer.triangles.empty()) support_layers.push_back(std::move(floor_layer));

            sec.floor_files = write_chunked_meshes(shadow_safe, "sector", sec_idx, out_dir);
            if (sec.blocks_mesh.face_count() > 0) {
                sec.block_files = write_chunked_meshes({sec.blocks_mesh}, "blocks", sec_idx, out_dir);
            }
            if (sec.stopper_mesh.face_count() > 0) {
                sec.stopper_files = write_chunked_meshes({sec.stopper_mesh}, "stoppers", sec_idx, out_dir);
            }
            if (!sec.rails.runs.empty()) {
                const auto rm = sec.rails.build_mesh();
                SupportLayerInput rail_layer{"rails_" + std::to_string(sec_idx), sec_idx, true,
                                             btk::core::read_obj_text(rm.to_obj_text())};
                if (!rail_layer.triangles.empty()) support_layers.push_back(std::move(rail_layer));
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

        // Record sector cache entry
        yyjson_mut_val* centry = yyjson_mut_obj(cache_doc.get());
        yyjson_mut_val* cfiles = yyjson_mut_obj(cache_doc.get());
        std::string key_seed = std::to_string(sec_idx);
        auto add_cached = [&](const std::vector<std::string>& files) {
            for (const auto& f : files) {
                const auto h = btk::core::sha256_file(out_dir / f);
                yyjson_mut_obj_add(cfiles, yyjson_mut_strcpy(cache_doc.get(), f.c_str()),
                                   yyjson_mut_strcpy(cache_doc.get(), h.c_str()));
                key_seed += ":" + f + "=" + h;
            }
        };
        add_cached(sec.floor_files);
        add_cached(sec.block_files);
        add_cached(sec.stopper_files);
        add_cached(sec.rail_files);
        add_cached(sec.rib_files);
        add_cached(sec.railing_files);
        const auto skey = btk::core::sha256_text(key_seed);
        yyjson_mut_obj_add_strcpy(cache_doc.get(), centry, "key", skey.c_str());
        if (!sec_input_key.empty()) {
            yyjson_mut_obj_add_strcpy(cache_doc.get(), centry, "input_key", sec_input_key.c_str());
        }
        yyjson_mut_obj_add_val(cache_doc.get(), centry, "files", cfiles);
        const std::string sk = std::to_string(sec_idx);
        yyjson_mut_obj_add(cache_root, yyjson_mut_strcpy(cache_doc.get(), sk.c_str()), centry);
    }

    // 4. Death zones (legacy or layered) — detect vertical pieces & build legal corridors
    const bool has_vertical_pieces = layout.has_vertical_pieces;
    std::vector<Box6> legal_corridors = layout.vertical_corridors;
    for (std::size_t pi = 1; pi < layout.points3d.size(); ++pi) {
        const auto& a = layout.points3d[pi - 1];
        const auto& b = layout.points3d[pi];
        if (std::abs(a.y - b.y) >= 1.0) {
            legal_corridors.push_back(Box6{
                std::min(a.x, b.x) - 10.0,
                std::max(a.x, b.x) + 10.0,
                std::min(a.y, b.y) - 2.0,
                std::max(a.y, b.y) + 8.0,
                std::min(a.z, b.z) - 10.0,
                std::max(a.z, b.z) + 10.0,
            });
        }
    }
    const auto fall_policy = parse_fall_policy(eff_route, has_vertical_pieces);
    const auto fall_res = compute_layered_fall_boxes(support_layers, legal_corridors, fall_policy);
    std::vector<std::string> fall_files;
    for (std::size_t fi = 0; fi < fall_res.boxes.size(); ++fi) {
        char buf[64];
        std::snprintf(buf, sizeof(buf), "fall_%02zu.obj", fi + 1);
        write_box_obj(out_dir / buf, fall_res.boxes[fi]);
        fall_files.emplace_back(buf);
    }

    // 5. Props, glTF imports, scripts & physics elevators
    const std::filesystem::path rdir = opts.route_dir.value_or(out_dir);
    const auto props_res = import_props_and_gltf(eff_route, rdir, out_dir);
    const auto scripts_res = compile_scripts_and_elevators(eff_route, out_dir);

    // 6. Proximity hazard scan & witness
    const auto prox = scan_proximity_hazards(layout, opts.fail_on_proximity_hazard);

    btk::core::JsonMutDoc mdoc;
    yyjson_mut_val* root = yyjson_mut_obj(mdoc.get());
    yyjson_mut_doc_set_root(mdoc.get(), root);
    yyjson_mut_obj_add_int(mdoc.get(), root, "version", 1);

    yyjson_mut_val* doc_info = yyjson_mut_obj(mdoc.get());
    yyjson_mut_obj_add_strcpy(mdoc.get(), doc_info, "name", layout.name.c_str());
    yyjson_mut_obj_add_str(mdoc.get(), doc_info, "kind", "objects");
    yyjson_mut_obj_add_val(mdoc.get(), root, "document", doc_info);

    yyjson_mut_val* mats_arr = yyjson_mut_arr(mdoc.get());
    {
        std::map<std::string, yyjson_mut_val*> mats_by_name;
        std::vector<std::string> mat_order;
        auto add_mat_list = [&](yyjson_val* list) {
            if (!list || !yyjson_is_arr(list)) return;
            std::size_t mi = 0, mm = 0;
            yyjson_val* mv = nullptr;
            yyjson_arr_foreach(list, mi, mm, mv) {
                if (!yyjson_is_obj(mv)) continue;
                auto mname = btk::core::json_str(mv, "name");
                if (!mname || mname->empty()) continue;
                std::string key(*mname);
                if (!mats_by_name.contains(key)) mat_order.push_back(key);
                mats_by_name[key] = yyjson_val_mut_copy(mdoc.get(), mv);
            }
        };
        if (auto txt = btk::core::load_asset_text("data/level_materials.json"); txt.has_value()) {
            try {
                auto pdoc = btk::core::JsonDoc::parse(*txt);
                yyjson_val* proot = pdoc.root();
                yyjson_val* preset_arr = (proot && yyjson_is_arr(proot))
                    ? proot
                    : (proot ? yyjson_obj_get(proot, "materials") : nullptr);
                add_mat_list(preset_arr);
            } catch (...) {
            }
        }
        add_mat_list(yyjson_obj_get(eff_route, "materials"));
        for (const auto& k : mat_order) {
            yyjson_mut_arr_append(mats_arr, mats_by_name[k]);
        }
    }
    yyjson_mut_obj_add_val(mdoc.get(), root, "materials", mats_arr);

    yyjson_mut_val* groups_arr = yyjson_mut_arr(mdoc.get());
    for (const char* g : {"Phys_Floors", "Phys_FloorRails", "Phys_FloorStopper",
                          "Shadow", "DepthTestCubes", "PS_Levelstart",
                          "PC_Checkpoints", "PR_Resetpoints", "PE_Levelende",
                          "Sound_RollID_01", "Sound_HitID_01",
                          "Sound_RollID_02", "Sound_HitID_02",
                          "Sound_RollID_03", "Sound_HitID_03"}) {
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
        yyjson_mut_val* tr_o = yyjson_mut_obj(mdoc.get());
        yyjson_mut_val* pa = yyjson_mut_arr(mdoc.get());
        yyjson_mut_arr_add_real(mdoc.get(), pa, pos.x);
        yyjson_mut_arr_add_real(mdoc.get(), pa, pos.y);
        yyjson_mut_arr_add_real(mdoc.get(), pa, pos.z);
        yyjson_mut_obj_add_val(mdoc.get(), tr_o, "position", pa);
        const double tmod = std::fmod(turn, 360.0);
        if (std::abs(tmod) > 1e-6) {
            yyjson_mut_val* ra = yyjson_mut_arr(mdoc.get());
            yyjson_mut_arr_add_real(mdoc.get(), ra, 0.0);
            yyjson_mut_arr_add_real(mdoc.get(), ra, tmod < 0.0 ? tmod + 360.0 : tmod);
            yyjson_mut_arr_add_real(mdoc.get(), ra, 0.0);
            yyjson_mut_obj_add_val(mdoc.get(), tr_o, "rotation_euler_deg", ra);
        }
        yyjson_mut_obj_add_val(mdoc.get(), o, "transform", tr_o);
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
        for (std::size_t k = 0; k < sec.floor_files.size(); ++k) {
            add_obj("A01_Floor_" + std::to_string(sec_idx) + "_" + std::to_string(k + 1),
                    sec.floor_files[k], {0, 0, 0}, {"Phys_Floors", "Shadow", "Sound_RollID_01", "Sound_HitID_01"});
        }
        for (std::size_t k = 0; k < sec.block_files.size(); ++k) {
            add_obj("A01_Block_" + std::to_string(sec_idx) + "_" + std::to_string(k + 1),
                    sec.block_files[k], {0, 0, 0}, {"Phys_Floors", "Sound_RollID_01", "Sound_HitID_01"});
        }
        for (std::size_t k = 0; k < sec.stopper_files.size(); ++k) {
            add_obj("A01_Stopper_" + std::to_string(sec_idx) + "_" + std::to_string(k + 1),
                    sec.stopper_files[k], {0, 0, 0}, {"Phys_FloorStopper"});
        }
        for (std::size_t k = 0; k < sec.rail_files.size(); ++k) {
            add_obj("A01_Rail_" + std::to_string(sec_idx) + "_" + std::to_string(k + 1),
                    sec.rail_files[k], {0, 0, 0}, {"Phys_FloorRails", "Sound_RollID_03", "Sound_HitID_03"});
        }
        for (std::size_t k = 0; k < sec.rib_files.size(); ++k) {
            add_obj("A01_Rib_" + std::to_string(sec_idx) + "_" + std::to_string(k + 1),
                    sec.rib_files[k], {0, 0, 0}, {});
        }
        for (std::size_t k = 0; k < sec.railing_files.size(); ++k) {
            add_obj("A01_Railing_" + std::to_string(sec_idx) + "_" + std::to_string(k + 1),
                    sec.railing_files[k], {0, 0, 0}, {"Phys_FloorStopper"});
        }
    }
    for (std::size_t fi = 0; fi < fall_files.size(); ++fi) {
        add_obj(fmt_sec("Quader", static_cast<int>(fi + 1)), fall_files[fi], {0, 0, 0}, {"DepthTestCubes"}, false);
    }

    // Keep each project self-contained, including imported marker meshes.
    auto mesh = [&](const std::string& kind) -> std::string {
        if (!opts.elements_dir) return {};
        const auto file = kind + ".obj";
        if (!std::filesystem::is_regular_file(*opts.elements_dir / file)) return {};
        for (const auto* ext : {".obj", ".mtl"}) {
            const auto src = *opts.elements_dir / (kind + ext);
            const auto dst = out_dir / src.filename();
            if (std::filesystem::is_regular_file(src) &&
                std::filesystem::weakly_canonical(src) != std::filesystem::weakly_canonical(dst))
                std::filesystem::copy_file(src, dst, std::filesystem::copy_options::overwrite_existing);
        }
        return file;
    };
    // Native floor tops are open from below. Supply a visual bottom without
    // registering a second collision surface (route/manifest.py: underside_mesh).
    std::set<std::string> bottoms;
    auto underside = [&](const std::string& name, const std::string& file, btk::core::Vec3d pos, double yaw) {
        if (file.empty() || file == "Floor_Modul_18.obj") return;
        const auto under = std::filesystem::path(file).stem().string() + "_Under.obj";
        if (!bottoms.contains(file)) {
            btk::core::MeshBuilder bottom;
            for (const auto& tri : btk::core::read_obj(out_dir / file)) {
                const auto mat = tri.material.value_or("");
                if (!mat.starts_with("Floor_Top") && !mat.starts_with("Floor_Trafo") &&
                    !mat.starts_with("Modul01_Floor")) continue;
                const auto& p = tri.points;
                const auto normal = v_cross(v_sub(p[1], p[0]), v_sub(p[2], p[0]));
                if (v_dot(normal,normal) <= 1e-12) continue;
                const auto up = tri.normals ? ((*tri.normals)[0].y + (*tri.normals)[1].y +
                                               (*tri.normals)[2].y) / 3 : btk::core::obj_unit(normal).y;
                if (up <= 0.5) continue;
                auto corner = [](btk::core::Vec3d v) -> btk::core::MeshCorner {
                    return {{v.x, v.y - 5, v.z}, {v.x/5, v.z/5}, btk::core::Vec3d{0,-1,0}};
                };
                bottom.add_triangle("Floor_Side", {0,-1,0}, corner(p[0]),corner(p[2]),corner(p[1]));
            }
            if (!bottom.face_count()) return;
            bottom.write_obj(out_dir / under);
            bottoms.insert(file);
        }
        add_obj(name + "_Under", under, pos, {}, true, yaw);
    };
    const auto reset_mesh = mesh("PR_Resetpoint");
    auto reset = [&](int index, btk::core::Vec3d pos, double yaw) {
        const bool first = index == 1;
        auto pad = mesh(first ? "Floor_Start" : "Floor_Checkpoint");
        const bool native = !pad.empty();
        if (!native) {
            const auto half = first ? kStartOpening : kCheckpointOpening;
            pad = first ? "start_pad.obj" : "checkpoint_pad.obj";
            write_box_obj(out_dir / pad, {-half, half, -btk::kit::kFloorWall, kRoadAboveMarker, -half, half});
        }
        add_obj(std::string("A") + (index < 10 ? "0" : "") + std::to_string(index) + "_Floor_01",
                pad, pos, {"Phys_Floors", "Sound_RollID_01", "Sound_HitID_01", "Shadow"}, true, native ? yaw : 0);
        if (native) underside(std::string("A") + (index < 10 ? "0" : "") +
                              std::to_string(index) + "_Floor_01", pad, pos, yaw);
        pos.y += index == 1 ? kFirstResetAbove : kResetAbove;
        add_obj(fmt_sec("PR_Resetpoint", index), reset_mesh, pos, {"PR_Resetpoints"}, true, yaw + 180);
    };
    const btk::core::Vec3d start_pos{layout.start.first, layout.marker_y, layout.start.second};
    const double start_yaw = btk::core::turn_of(layout.heading);
    add_obj("PS_FourFlames_01", mesh("PS_FourFlames"), start_pos, {"PS_Levelstart"}, true, start_yaw - 90);
    reset(1, start_pos, start_yaw);
    for (std::size_t ci = 0; ci < layout.checkpoints.size(); ++ci) {
        const auto& cp = layout.checkpoints[ci];
        const double yaw = btk::core::turn_of(cp.heading);
        add_obj(fmt_sec("PC_TwoFlames", static_cast<int>(ci + 1)), mesh("PC_TwoFlames"),
                cp.position, {"PC_Checkpoints"}, true, yaw);
        reset(static_cast<int>(ci + 2), cp.position, yaw);
    }
    if (layout.balloon) {
        const auto& b = *layout.balloon;
        add_obj("PE_Balloon_01", mesh("PE_Balloon"), b.position,
                {"PE_Levelende"}, true, btk::core::turn_of(b.heading) + 180);
    }

    if (auto sky = mesh("SkyLayer"); !sky.empty()) {
        const auto [x0, x1, z0, z1] = layout.bounds_xz();
        add_obj("SkyLayer", sky, {(x0 + x1) / 2, layout.min_y() - kSkyBelow, (z0 + z1) / 2}, {}, false);
    }
    std::set<std::string> kinds;
    std::map<std::string, int> elem_counts;
    auto emit_placed = [&](const std::vector<PlacedElement>& list) {
        for (const auto& el : list) {
            const int num = ++elem_counts[el.kind];
            const auto mesh_file = mesh(el.kind);
            if (kinds.insert(el.kind).second) {
                auto* group = yyjson_mut_obj(mdoc.get());
                yyjson_mut_obj_add_strcpy(mdoc.get(), group, "name", el.kind.c_str());
                yyjson_mut_arr_append(groups_arr, group);
            }
            add_obj(fmt_sec(el.kind.c_str(), num), mesh_file, el.position,
                    {el.kind, fmt_sec("Sector", el.sector)}, true, el.turn);
        }
    };
    emit_placed(layout.elements);
    emit_placed(layout.modules);

    // A placement marker and its stationary floor have different meshes and
    // different groups. A single resource can supply several floor/rail pieces.
    const auto catalog = btk::core::JsonDoc::parse(btk::core::load_asset_text("data/resource_catalog.json").value());
    std::map<std::string, yyjson_val*> floors;
    size_t ri, rn;
    yyjson_val *key, *resource;
    yyjson_obj_foreach(yyjson_obj_get(catalog.root(),"resources"), ri, rn, key, resource) {
        auto* placement = yyjson_obj_get(resource, "placement");
        auto kind = btk::core::json_str(placement, "module_floor");
        if (!kind) kind = btk::core::json_str(placement, "module");
        if (kind) floors.emplace(std::string(*kind), yyjson_obj_get(resource, "parts"));
    }
    for (const auto& mf : layout.module_floors) {
        auto it = floors.find(mf.kind);
        if (it == floors.end()) continue;
        size_t pi, pn;
        yyjson_val* part;
        yyjson_arr_foreach(it->second, pi, pn, part) {
            if (btk::core::json_str(part, "role") == "placement_marker" ||
                btk::core::json_bool(part, "support").value_or(false)) continue;
            const auto kind = std::string(btk::core::json_str(part,"name").value());
            const auto file = mesh(kind);
            if (file.empty()) continue;
            auto label = std::string("A") + (mf.sector < 10 ? "0" : "") + std::to_string(mf.sector) +
                         "_" + fmt_sec(kind.c_str(), ++elem_counts[kind]);
            std::vector<std::string> groups;
            size_t gi, gn;
            yyjson_val* group;
            yyjson_arr_foreach(yyjson_obj_get(part, "groups"), gi, gn, group) groups.emplace_back(yyjson_get_str(group));
            bool visible = btk::core::json_bool(part, "visible").value_or(true);
            add_obj(label, file, mf.position, groups, visible, mf.turn);
            if (visible && std::find(groups.begin(),groups.end(),"Phys_Floors") != groups.end())
                underside(label,file,mf.position,mf.turn);
        }
    }
    for (const auto& pillar : layout.pillars) {
        auto file = mesh("Pillar");
        if (!file.empty()) add_obj(fmt_sec("Pillar", ++elem_counts["Pillar"]),file,pillar.position,{});
    }
    for (const auto& housing : layout.housings) {
        auto file = mesh("P_Modul_18_Gehaeuse");
        if (file.empty()) file = mesh("FanHousing");
        if (!file.empty()) {
            add_obj(fmt_sec("FanHousing", ++elem_counts["FanHousing"]), file, housing.position,
                    {"Phys_Floors", "Shadow"});
        }
    }

    for (const auto& go : props_res.objects) {
        add_obj(go.name, go.mesh_file, go.position, go.groups, go.visible, go.turn);
    }
    for (const auto& go : scripts_res.generated_objects) {
        add_obj(go.name, go.mesh_file, go.position, go.groups, go.visible, go.turn);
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

    if (!layout.room_semantics.empty()) {
        std::string rooms = "{\"schema_version\":1,\"rooms\":[";
        for (const auto& room : layout.room_semantics) {
            if (rooms.back() != '[') rooms += ',';
            rooms += room;
        }
        write_checked(out_dir / "gameplay_semantics.json", rooms + "]}\n");
    }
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
        write_checked(out_dir / "route_points.json", pdoc.dump(false) + "\n");
    }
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
        write_checked(out_dir / "route_sectors.json", sdoc.dump(false) + "\n");
    }
    write_checked(out_dir / "route_plan.txt", layout.plan_summary());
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
        write_checked(out_dir / "build_warnings.json", wdoc.dump(true) + "\n");
    }

    // Side files matching ballance/route/build.py
    write_checked(out_dir / "death_zones.json", fall_res.death_zones_json + "\n");
    write_checked(out_dir / "source_map.json", compile_source_map_json(layout) + "\n");
    write_checked(out_dir / "connections.json", compile_connections_json(layout) + "\n");
    write_checked(out_dir / "gameplay_contracts.json", compile_gameplay_contracts_json(eff_route, layout) + "\n");
    write_checked(out_dir / "scenery_placement.json", compile_scenery_placement_json(eff_route, layout) + "\n");
    write_checked(out_dir / "spatial_constraints.json", compile_spatial_constraints_json(eff_route, layout) + "\n");
    write_checked(out_dir / "resources.json", compile_resources_json(layout, opts.elements_dir.has_value()) + "\n");
    write_checked(out_dir / "sector_cache.json", cache_doc.dump(true) + "\n");
    {
        btk::core::JsonMutDoc rdoc;
        yyjson_mut_val* rroot = yyjson_mut_obj(rdoc.get());
        yyjson_mut_doc_set_root(rdoc.get(), rroot);
        yyjson_mut_val* uarr = yyjson_mut_arr(rdoc.get());
        for (int s : reused_sectors) yyjson_mut_arr_add_int(rdoc.get(), uarr, s);
        yyjson_mut_obj_add_val(rdoc.get(), rroot, "reused_sectors", uarr);
        yyjson_mut_val* rarr = yyjson_mut_arr(rdoc.get());
        for (int s : rebuilt_sectors) yyjson_mut_arr_add_int(rdoc.get(), rarr, s);
        yyjson_mut_obj_add_val(rdoc.get(), rroot, "rebuilt_sectors", rarr);
        const char* reason = reused_sectors.empty() ? "full" : (rebuilt_sectors.empty() ? "cached" : "incremental");
        yyjson_mut_obj_add_str(rdoc.get(), rroot, "reason", reason);
        write_checked(out_dir / "rebuild.json", rdoc.dump(true) + "\n");
    }
    if (yyjson_val* mechs = yyjson_obj_get(eff_route, "mechanisms"); mechs && yyjson_is_arr(mechs) && yyjson_arr_size(mechs) > 0) {
        btk::core::JsonMutDoc ndoc;
        yyjson_mut_val* nroot = yyjson_mut_obj(ndoc.get());
        yyjson_mut_doc_set_root(ndoc.get(), nroot);
        yyjson_mut_obj_add_int(ndoc.get(), nroot, "schema_version", 1);
        yyjson_mut_obj_add_val(ndoc.get(), nroot, "mechanisms", yyjson_val_mut_copy(ndoc.get(), mechs));
        write_checked(out_dir / "native_dynamics.json", ndoc.dump(true) + "\n");
    }
    if (!props_res.props_json.empty()) {
        write_checked(out_dir / "props.json", props_res.props_json + "\n");
    }
    if (!props_res.gltf_anchors_json.empty()) {
        write_checked(out_dir / "gltf_anchors.json", props_res.gltf_anchors_json + "\n");
    }
    if (scripts_res.has_scripts) {
        write_checked(out_dir / "scripts.json", scripts_res.scripts_json + "\n");
        write_checked(out_dir / "script_keyframes.json", scripts_res.keyframes_json + "\n");
    }
    if (btk::core::json_bool(eff_route, "routes_witness").value_or(false) || !prox.hazards.empty()) {
        write_checked(out_dir / "routes_witness.json", compile_routes_witness_json(layout, prox) + "\n");
    }
    write_checked(out_dir / "route.json", expanded_json + "\n");
    btk::core::record_project_build(out_dir, expanded_json, layout.warnings, opts.elements_dir.has_value());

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
    BuildRouteOptions eff_opts = opts;
    if (!eff_opts.route_dir.has_value() && route_json_path.has_parent_path()) {
        eff_opts.route_dir = route_json_path.parent_path();
    }
    return build_route_doc(doc.root(), out_dir, eff_opts);
}

} // namespace btk::route
