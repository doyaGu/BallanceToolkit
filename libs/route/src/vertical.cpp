#include "layout_internal.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <stdexcept>
#include <string>

namespace btk::route::detail {

namespace {

double validate_grid_dim(double val, const char* name, double minimum = btk::kit::kFloorCell) {
    if (val < minimum - 1e-6) {
        throw std::invalid_argument(std::string(name) + " must be >= " + std::to_string(minimum));
    }
    if (std::abs(val / btk::kit::kFloorCell - std::round(val / btk::kit::kFloorCell)) > 1e-6) {
        throw std::invalid_argument(std::string(name) + " must be a multiple of 2.5");
    }
    return val;
}

} // namespace

std::optional<RampSpec> lay_vertical(
    RouteLayout& layout,
    int sec_idx,
    SectorData& sec,
    std::string_view kind,
    yyjson_val* piece,
    TrackCursor& tr,
    yyjson_val* defs) {
    layout.has_vertical_pieces = true;
    if (kind == "helix") {
        yyjson_val* hv = yyjson_obj_get(piece, "helix");
        if (!hv || !yyjson_is_obj(hv)) {
            throw std::invalid_argument("helix value must be an object");
        }
        const double radius = btk::core::json_num(hv, "radius").value_or(0.0);
        const double turns = btk::core::json_num(hv, "turns").value_or(1.0);
        if (radius <= 0.0) throw std::invalid_argument("helix radius must be > 0");
        if (turns < 0.25 - 1e-6 || turns > 4.0 + 1e-6) {
            throw std::invalid_argument("helix turns must be in [0.25, 4.0]");
        }
        const auto pitch_v = btk::core::json_num(hv, "pitch");
        const auto rise_v = btk::core::json_num(hv, "rise");
        if (pitch_v.has_value() == rise_v.has_value()) {
            throw std::invalid_argument("helix requires exactly one of 'pitch' or 'rise'");
        }
        const double pitch = pitch_v.has_value() ? *pitch_v : (*rise_v / turns);
        const double total_rise = rise_v.has_value() ? *rise_v : (*pitch_v * turns);
        const std::string dir(btk::core::json_str(hv, "direction").value_or("right"));
        if (dir != "left" && dir != "right") {
            throw std::invalid_argument("helix.direction must be 'left' or 'right'");
        }
        const std::string surface(btk::core::json_str(hv, "surface").value_or("floor"));
        if (surface != "floor" && surface != "rail") {
            throw std::invalid_argument("helix.surface must be 'floor' or 'rail'");
        }
        const double width = btk::core::json_num(hv, "width").value_or(btk::kit::kFloorNarrow);
        const std::string section(btk::core::json_str(hv, "section").value_or("v"));
        const double depth = btk::core::json_num(hv, "depth").value_or(btk::kit::kFloorWall);
        const double bank = btk::core::json_num(hv, "bank").value_or(0.0);
        const double gauge = btk::core::json_num(hv, "gauge").value_or(btk::kit::kRailGauge);
        const double tube_r = btk::core::json_num(hv, "tube_radius").value_or(btk::kit::kRailTube);
        const double step = btk::core::json_num(hv, "step").value_or(2.0);
        const double tol = btk::core::json_num(hv, "tolerance").value_or(0.025);
        const bool validate_pitch = btk::core::json_bool(hv, "validate_pitch").value_or(true);

        if (turns >= 0.75 - 1e-6 && validate_pitch) {
            if (surface == "floor") {
                const double min_p = depth + (section == "v" ? btk::kit::kFloorRise : 0.0) + kClashHeadroom;
                if (std::abs(pitch) < min_p - 1e-6) {
                    throw std::invalid_argument("helix floor pitch too small for vertical clearance");
                }
            } else {
                const double min_p = 2.0 * tube_r + kClashRailRoom;
                if (std::abs(pitch) < min_p - 1e-6) {
                    throw std::invalid_argument("helix rail pitch too small for vertical clearance");
                }
            }
        }

        const double start_x = tr.x, start_z = tr.z, start_h = tr.h;
        const auto start_d = tr.d;
        const double angle = turns * 360.0 * (dir == "right" ? 1.0 : -1.0);
        btk::core::JsonMutDoc jdoc;
        yyjson_mut_val* spec = yyjson_mut_obj(jdoc.get());
        yyjson_mut_doc_set_root(jdoc.get(), spec);
        yyjson_mut_val* segs = yyjson_mut_arr(jdoc.get());
        yyjson_mut_val* seg = yyjson_mut_obj(jdoc.get());
        yyjson_mut_val* arc = yyjson_mut_obj(jdoc.get());
        yyjson_mut_obj_add_real(jdoc.get(), arc, "radius", radius);
        yyjson_mut_obj_add_real(jdoc.get(), arc, "angle", angle);
        yyjson_mut_obj_add_real(jdoc.get(), arc, "rise", total_rise);
        yyjson_mut_obj_add_val(jdoc.get(), seg, "arc", arc);
        yyjson_mut_arr_append(segs, seg);
        yyjson_mut_obj_add_val(jdoc.get(), spec, "segments", segs);
        yyjson_mut_obj_add_real(jdoc.get(), spec, "step", step);
        yyjson_mut_obj_add_real(jdoc.get(), spec, "tolerance", tol);
        yyjson_mut_obj_add_real(jdoc.get(), spec, "bank", bank);
        if (surface == "floor") {
            yyjson_mut_obj_add_real(jdoc.get(), spec, "width", width);
            yyjson_mut_obj_add_strcpy(jdoc.get(), spec, "section", section.c_str());
            yyjson_mut_obj_add_real(jdoc.get(), spec, "depth", depth);
            auto pdoc = btk::core::JsonDoc::parse(jdoc.dump(false));
            lay_floor_path_spec(layout, sec_idx, sec, pdoc.root(), yyjson_obj_get(piece, "elements"), tr);
        } else {
            yyjson_mut_obj_add_real(jdoc.get(), spec, "gauge", gauge);
            yyjson_mut_obj_add_real(jdoc.get(), spec, "radius", tube_r);
            auto pdoc = btk::core::JsonDoc::parse(jdoc.dump(false));
            lay_rail_path_spec(layout, sec_idx, sec, pdoc.root(), yyjson_obj_get(piece, "elements"), tr);
        }
        const double sign = (dir == "right") ? 1.0 : -1.0;
        const auto rv = btk::core::right_of(start_d);
        const double cx = start_x + sign * radius * rv.x;
        const double cz = start_z + sign * radius * rv.y;
        const double pad = radius + (surface == "floor" ? width * 0.5 : gauge * 0.5) + kBallRadius;
        layout.vertical_corridors.push_back(Box6{
            cx - pad, cx + pad,
            std::min(start_h, tr.h) - 1.0,
            std::max(start_h, tr.h) + btk::kit::kFloorRise + 2.0 * kBallRadius + 2.0,
            cz - pad, cz + pad});
        return std::nullopt;
    }

    // Non-helix vertical pieces run on grid coordinates
    prepare_grid(layout, sec_idx, sec, tr, kind);

    if (kind == "fan_shaft") {
        yyjson_val* fv = yyjson_obj_get(piece, "fan_shaft");
        double along = 15.0, across = 15.0;
        double exit_rise = 0.0;
        double fa = 7.5, fc = 0.0;
        bool railings = false;
        if (yyjson_is_num(fv)) {
            exit_rise = yyjson_get_num(fv);
        } else if (yyjson_is_obj(fv)) {
            if (yyjson_val* av = yyjson_obj_get(fv, "area"); av && yyjson_is_arr(av) && yyjson_arr_size(av) >= 2) {
                along = yyjson_get_num(yyjson_arr_get(av, 0));
                across = yyjson_get_num(yyjson_arr_get(av, 1));
            }
            exit_rise = btk::core::json_num(fv, "rise").value_or(0.0);
            fa = along * 0.5;
            fc = 0.0;
            if (yyjson_val* fan_at = yyjson_obj_get(fv, "fan_at"); fan_at && yyjson_is_arr(fan_at) && yyjson_arr_size(fan_at) >= 2) {
                fa = yyjson_get_num(yyjson_arr_get(fan_at, 0));
                fc = yyjson_get_num(yyjson_arr_get(fan_at, 1));
            }
            railings = btk::core::json_bool(fv, "railings").value_or(false);
        } else {
            throw std::invalid_argument("fan_shaft value must be a rise number or object");
        }
        validate_grid_dim(along, "fan_shaft.area[0]", 10.0);
        validate_grid_dim(across, "fan_shaft.area[1]", 10.0);
        if (exit_rise < 0.0 || exit_rise > kFanReach + 1e-6) {
            throw std::invalid_argument("fan_shaft rise must be in [0, 16]");
        }
        if (fa < 5.0 - 1e-6 || fa > along - 5.0 + 1e-6 || std::abs(fc) > across * 0.5 - 5.0 + 1e-6) {
            throw std::invalid_argument("fan_shaft fan_at must be inset >= 5 from edges");
        }

        if (tr.floor == FloorKind::Fall) {
            sec.add_grid(tr.x, tr.z);
            tr.grid_idx = sec.grids.size() - 1;
        }
        const double h0 = tr.h;
        const double x0 = tr.x, z0 = tr.z;
        const auto d0 = tr.d;
        const std::size_t base_idx = tr.grid_idx;
        tr.element_grid_idx = base_idx;

        const auto r = rect_of(x0, z0, d0, along, across);
        sec.grids[base_idx].area(r[0], r[1], r[2], r[3], h0);

        // Fan hole + housing + P_Modul_18
        const auto [fx, fz] = at_local(x0, z0, d0, fa, fc);
        sec.grids[base_idx].hole(fx - 2.5, fz - 2.5, fx + 2.5, fz + 2.5);
        layout.housings.push_back(HousingPlacement{sec_idx, {fx, h0 - kFanBelow, fz}});
        layout.elements.push_back(PlacedElement{"P_Modul_18", sec_idx, {fx, h0 - kFanBelow, fz}, 0.0});

        if (railings) {
            if (std::min(along, across) < 14.52 - 1e-6) {
                throw std::invalid_argument("fan_shaft railings require min(along, across) >= 14.52");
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

        const double py = h0 + btk::kit::kFloorRise - btk::kit::kFloorWall;
        for (double pa : {kPillarInset, along - kPillarInset}) {
            for (double pc : {-(across * 0.5 - kPillarInset), across * 0.5 - kPillarInset}) {
                const auto [px, pz] = at_local(x0, z0, d0, pa, pc);
                layout.pillars.push_back(PillarPlacement{sec_idx, {px, py, pz}});
            }
        }

        const auto mid = at_local(x0, z0, d0, along * 0.5);
        std::map<std::string, std::pair<std::pair<double, double>, btk::core::Heading2>> sides;
        sides["straight"] = {at_local(x0, z0, d0, along), d0};
        sides["left"] = {at_local(mid.first, mid.second, btk::core::left_of(d0), across * 0.5), btk::core::left_of(d0)};
        sides["right"] = {at_local(mid.first, mid.second, btk::core::right_of(d0), across * 0.5), btk::core::right_of(d0)};

        const std::string exit_side(btk::core::json_str(piece, "exit").value_or("straight"));
        auto sit = sides.find(exit_side);
        if (sit == sides.end()) throw std::invalid_argument("unknown fan_shaft exit: " + exit_side);

        std::map<std::string, std::vector<double>> side_heights;
        side_heights[exit_side].push_back(exit_rise);
        double max_rise = exit_rise;
        const double min_outlet_sep = btk::kit::kFloorWall + kClashHeadroom; // 9.5u

        yyjson_val* branches = yyjson_obj_get(piece, "branches");
        if (branches && yyjson_is_arr(branches)) {
            std::size_t bi = 0, bm = 0;
            yyjson_val* br = nullptr;
            yyjson_arr_foreach(branches, bi, bm, br) {
                if (!yyjson_is_obj(br)) continue;
                const std::string bside(btk::core::json_str(br, "side").value_or(""));
                if (!sides.contains(bside)) {
                    throw std::invalid_argument("fan_shaft branch side must be straight, left or right");
                }
                const auto br_rise_v = btk::core::json_num(br, "rise");
                if (!br_rise_v.has_value() && (exit_rise > 0.0 || bside == exit_side)) {
                    throw std::invalid_argument("fan_shaft branch must specify explicit 'rise' in [0, 16]");
                }
                const double br_rise = br_rise_v.value_or(0.0);
                if (br_rise < 0.0 || br_rise > kFanReach + 1e-6) {
                    throw std::invalid_argument("fan_shaft branch rise must be in [0, 16]");
                }
                for (double existing_h : side_heights[bside]) {
                    if (std::abs(br_rise - existing_h) < min_outlet_sep - 1e-6) {
                        throw std::invalid_argument(
                            "fan_shaft same-side outlets closer than required 9.5u vertical clearance");
                    }
                }
                side_heights[bside].push_back(br_rise);
                max_rise = std::max(max_rise, br_rise);
                if (br_rise > 0.0) {
                    if (auto req_ball = btk::core::json_str(br, "ball_kind"); req_ball.has_value()) {
                        std::string lower;
                        for (char c : *req_ball) lower.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
                        if (lower != "paper") {
                            throw std::invalid_argument("fan_shaft upward branch requires Paper ball");
                        }
                    }
                }
            }
        }
        if (max_rise <= 1e-6) {
            throw std::invalid_argument("fan_shaft requires at least one outlet (main or branch) with rise > 0");
        }
        if (exit_rise > 0.0 && layout.last_ball != "Paper") {
            layout.warnings.push_back(
                "only a paper ball rides a fan_shaft's wind; the ball reaches it as " + layout.last_ball);
        }

        if (auto nm = btk::core::json_str(piece, "name"); nm.has_value() && !nm->empty()) {
            layout.named[std::string(*nm)] = NamedLocation{
                std::string(*nm), sec_idx, {mid.first, h0, mid.second}, d0, across, {}};
        }

        if (branches && yyjson_is_arr(branches)) {
            lay_branches(layout, sec_idx, sec, branches, sides, h0, defs);
        }

        layout.vertical_corridors.push_back(Box6{
            std::min(r[0], r[2]) - kBallRadius,
            std::max(r[0], r[2]) + kBallRadius,
            h0 - 1.0,
            h0 + max_rise + btk::kit::kFloorRise + 2.0 * kBallRadius + 2.0,
            std::min(r[1], r[3]) - kBallRadius,
            std::max(r[1], r[3]) + kBallRadius});

        tr.x = sit->second.first.first;
        tr.z = sit->second.first.second;
        tr.d = sit->second.second;
        if (exit_rise > 0.0) {
            record_point(layout, fx, h0, fz, h0 + exit_rise + btk::kit::kFloorRise + 1.0);
            tr.h = h0 + exit_rise;
            sec.add_grid(tr.x, tr.z);
            tr.grid_idx = sec.grids.size() - 1;
        } else {
            record_point(layout, mid.first, h0, mid.second);
        }
        tr.width = btk::kit::kFloorNarrow;
        tr.floor = FloorKind::Area;
        record_point(layout, tr.x, tr.h, tr.z);
        return RampSpec{h0, h0, along};
    }

    if (kind == "switchback") {
        yyjson_val* sv = yyjson_obj_get(piece, "switchback");
        if (!sv || !yyjson_is_obj(sv)) {
            throw std::invalid_argument("switchback value must be an object");
        }
        const int legs = static_cast<int>(btk::core::json_int(sv, "legs").value_or(2));
        const double leg_len = validate_grid_dim(
            btk::core::json_num(sv, "leg_length").value_or(25.0), "switchback.leg_length", 10.0);
        const double leg_rise = btk::core::json_num(sv, "leg_rise").value_or(0.0);
        const std::string turn(btk::core::json_str(sv, "turn").value_or("right"));
        if (turn != "left" && turn != "right") {
            throw std::invalid_argument("switchback.turn must be 'left' or 'right'");
        }
        const double gap = validate_grid_dim(
            btk::core::json_num(sv, "gap").value_or(5.0), "switchback.gap", 0.0);
        const std::string width_s(btk::core::json_str(sv, "width").value_or("narrow"));
        if (width_s != "narrow" && width_s != "wide") {
            throw std::invalid_argument("switchback.width must be 'narrow' or 'wide'");
        }
        const bool railings = btk::core::json_bool(sv, "railings").value_or(false);
        const bool validate = btk::core::json_bool(sv, "validate_clearance").value_or(true);

        if (legs < 2 || legs > 8) throw std::invalid_argument("switchback legs must be in 2..8");
        if (std::abs(leg_rise) < 1e-6) throw std::invalid_argument("switchback leg_rise must be non-zero");
        if (legs >= 3 && validate && 2.0 * std::abs(leg_rise) < (btk::kit::kFloorWall + btk::kit::kFloorRise + kClashHeadroom) - 1e-6) {
            throw std::invalid_argument("switchback 3+ legs require 2*|leg_rise| >= 10.2");
        }
        const double w = (width_s == "wide") ? kFloorWide : btk::kit::kFloorNarrow;
        if (std::abs(tr.width - w) > 1e-6) {
            throw std::invalid_argument("switchback width must match incoming track width");
        }
        const bool narrow = (std::abs(w - btk::kit::kFloorNarrow) < 1e-6);
        const double h0 = tr.h;
        double min_x = tr.x, max_x = tr.x;
        double min_z = tr.z, max_z = tr.z;
        double min_y = tr.h, max_y = tr.h;
        auto track_pt = [&]() {
            min_x = std::min(min_x, tr.x);
            max_x = std::max(max_x, tr.x);
            min_z = std::min(min_z, tr.z);
            max_z = std::max(max_z, tr.z);
            min_y = std::min(min_y, tr.h);
            max_y = std::max(max_y, tr.h);
        };

        auto make_road_piece = [&](double len, double drop_val) {
            btk::core::JsonMutDoc j;
            yyjson_mut_val* o = yyjson_mut_obj(j.get());
            yyjson_mut_doc_set_root(j.get(), o);
            yyjson_mut_obj_add_real(j.get(), o, "road", len);
            yyjson_mut_obj_add_strcpy(j.get(), o, "width", width_s.c_str());
            yyjson_mut_obj_add_real(j.get(), o, "drop", drop_val);
            if (railings && narrow) yyjson_mut_obj_add_str(j.get(), o, "railings", "both");
            return btk::core::JsonDoc::parse(j.dump(false));
        };
        auto make_turn_piece = [&]() {
            btk::core::JsonMutDoc j;
            yyjson_mut_val* o = yyjson_mut_obj(j.get());
            yyjson_mut_doc_set_root(j.get(), o);
            yyjson_mut_obj_add_strcpy(j.get(), o, "turn", turn.c_str());
            if (railings && narrow) yyjson_mut_obj_add_bool(j.get(), o, "railing", true);
            return btk::core::JsonDoc::parse(j.dump(false));
        };

        for (int k = 0; k < legs; ++k) {
            if (k >= 1) {
                sec.add_grid(tr.x, tr.z);
                tr.grid_idx = sec.grids.size() - 1;
                open_grid_edge(sec.grids[tr.grid_idx], tr.x, tr.z, tr.d, w);
            }
            auto rd = make_road_piece(leg_len, -leg_rise);
            lay_road(layout, sec_idx, sec, rd.root(), tr);
            track_pt();
            if (k + 1 < legs) {
                auto t1 = make_turn_piece();
                lay_turn(layout, sec_idx, sec, t1.root(), tr);
                track_pt();
                if (gap > 1e-6) {
                    auto gp = make_road_piece(gap, 0.0);
                    lay_road(layout, sec_idx, sec, gp.root(), tr);
                    track_pt();
                }
                auto t2 = make_turn_piece();
                lay_turn(layout, sec_idx, sec, t2.root(), tr);
                track_pt();
                open_grid_edge(sec.grids[tr.grid_idx], tr.x, tr.z, tr.d, w);
            }
        }
        const double pad = w * 0.5 + kBallRadius;
        layout.vertical_corridors.push_back(Box6{
            min_x - pad, max_x + pad,
            min_y - 1.0, max_y + btk::kit::kFloorRise + 2.0 * kBallRadius + 2.0,
            min_z - pad, max_z + pad});
        return RampSpec{h0, tr.h, leg_len};
    }

    if (kind == "drop_shaft") {
        if (tr.active_run.has_value()) {
            throw std::invalid_argument("drop_shaft cannot follow an active rail/beam");
        }
        yyjson_val* dv = yyjson_obj_get(piece, "drop_shaft");
        if (!dv || !yyjson_is_obj(dv)) {
            throw std::invalid_argument("drop_shaft value must be an object");
        }
        const double drop = btk::core::json_num(dv, "drop").value_or(0.0);
        const double lip = validate_grid_dim(
            btk::core::json_num(dv, "lip").value_or(
                btk::core::json_num(dv, "lip_length").value_or(5.0)),
            "drop_shaft.lip", 2.5);
        const double gap = btk::core::json_num(dv, "gap").value_or(0.0);
        if (gap < -1e-6) throw std::invalid_argument("drop_shaft gap must be >= 0");
        double land_a = 15.0, land_c = 15.0;
        if (yyjson_val* lv = yyjson_obj_get(dv, "landing"); lv && yyjson_is_arr(lv) && yyjson_arr_size(lv) >= 2) {
            land_a = yyjson_get_num(yyjson_arr_get(lv, 0));
            land_c = yyjson_get_num(yyjson_arr_get(lv, 1));
        }
        validate_grid_dim(land_a, "drop_shaft.landing[0]", 10.0);
        validate_grid_dim(land_c, "drop_shaft.landing[1]", 10.0);
        const double landing_radius = btk::core::json_num(dv, "landing_radius").value_or(4.5);
        if (landing_radius < 1.0 - 1e-6 || landing_radius > std::min(land_a, land_c) * 0.5 + 1e-6) {
            throw std::invalid_argument("drop_shaft.landing_radius must fit inside landing area");
        }
        const std::string shaft_walls(btk::core::json_str(dv, "shaft_walls").value_or("none"));
        if (shaft_walls != "none" && shaft_walls != "sides") {
            throw std::invalid_argument("drop_shaft.shaft_walls must be 'none' or 'sides'");
        }
        if (drop < 3.0 - 1e-6 || drop > 60.0 + 1e-6) {
            throw std::invalid_argument("drop_shaft drop must be in [3, 60]");
        }

        const double entry_h = tr.h;
        const auto entry_d = tr.d;
        const double entry_w = tr.width;
        const bool narrow = (std::abs(entry_w - btk::kit::kFloorNarrow) < 1e-6);
        {
            btk::core::JsonMutDoc j;
            yyjson_mut_val* o = yyjson_mut_obj(j.get());
            yyjson_mut_doc_set_root(j.get(), o);
            yyjson_mut_obj_add_real(j.get(), o, "road", lip);
            yyjson_mut_obj_add_str(j.get(), o, "width", narrow ? "narrow" : "wide");
            if (shaft_walls == "sides" && narrow) yyjson_mut_obj_add_str(j.get(), o, "railings", "both");
            auto lip_doc = btk::core::JsonDoc::parse(j.dump(false));
            lay_road(layout, sec_idx, sec, lip_doc.root(), tr);
        }
        const double lip_x = tr.x, lip_z = tr.z;
        open_grid_edge(sec.grids[tr.grid_idx], tr.x, tr.z, tr.d, entry_w);

        // Jump across gap & drop
        const auto [lx, lz] = at_local(tr.x, tr.z, tr.d, gap);
        const double lh = entry_h - drop;
        tr.x = lx; tr.z = lz; tr.h = lh;
        sec.add_grid(lx, lz);
        tr.grid_idx = sec.grids.size() - 1;
        tr.floor = FloorKind::Area;

        const auto [dtx, dtz] = at_local(lx, lz, entry_d, land_a * 0.65);
        record_point(layout, dtx, lh, dtz);

        btk::core::JsonMutDoc ja;
        yyjson_mut_val* ao = yyjson_mut_obj(ja.get());
        yyjson_mut_doc_set_root(ja.get(), ao);
        yyjson_mut_val* aarr = yyjson_mut_arr(ja.get());
        yyjson_mut_arr_add_real(ja.get(), aarr, land_a);
        yyjson_mut_arr_add_real(ja.get(), aarr, land_c);
        yyjson_mut_obj_add_val(ja.get(), ao, "area", aarr);
        if (auto ex = btk::core::json_str(piece, "exit"); ex.has_value()) {
            yyjson_mut_obj_add_strn(ja.get(), ao, "exit", ex->data(), ex->size());
        }
        if (auto nm = btk::core::json_str(piece, "name"); nm.has_value()) {
            yyjson_mut_obj_add_strn(ja.get(), ao, "name", nm->data(), nm->size());
        }
        if (yyjson_val* br = yyjson_obj_get(piece, "branches"); br) {
            yyjson_mut_obj_add_val(ja.get(), ao, "branches", yyjson_val_mut_copy(ja.get(), br));
        }
        auto adoc = btk::core::JsonDoc::parse(ja.dump(false));
        auto res_spec = lay_area(layout, sec_idx, sec, adoc.root(), tr, defs);

        const auto [land_cx, land_cz] = at_local(lx, lz, entry_d, land_a * 0.5);
        const double pad = std::max(entry_w * 0.5, landing_radius) + 4.0;
        layout.vertical_corridors.push_back(Box6{
            std::min(lip_x, land_cx) - pad,
            std::max(lip_x, land_cx) + pad,
            lh - 1.0,
            entry_h + btk::kit::kFloorRise + 2.0 * kBallRadius + 1.5,
            std::min(lip_z, land_cz) - pad,
            std::max(lip_z, land_cz) + pad});
        return res_spec;
    }

    throw std::invalid_argument("unknown vertical piece kind: " + std::string(kind));
}

} // namespace btk::route::detail
