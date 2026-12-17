#include "layout_internal.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace btk::route::detail {

std::optional<RampSpec> lay_vertical(
    RouteLayout& layout,
    int sec_idx,
    SectorData& sec,
    std::string_view kind,
    yyjson_val* piece,
    TrackCursor& tr,
    yyjson_val* defs) {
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
        const std::string surface(btk::core::json_str(hv, "surface").value_or("floor"));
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
        if (along < 10.0 - 1e-6 || across < 10.0 - 1e-6) {
            throw std::invalid_argument("fan_shaft area must be at least [10, 10]");
        }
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

        if (auto nm = btk::core::json_str(piece, "name"); nm.has_value() && !nm->empty()) {
            layout.named[std::string(*nm)] = NamedLocation{
                std::string(*nm), sec_idx, {mid.first, h0, mid.second}, d0, across, {}};
        }

        if (yyjson_val* branches = yyjson_obj_get(piece, "branches"); branches && yyjson_is_arr(branches)) {
            lay_branches(layout, sec_idx, sec, branches, sides, h0, defs);
        }

        const std::string exit_side(btk::core::json_str(piece, "exit").value_or("straight"));
        auto sit = sides.find(exit_side);
        if (sit == sides.end()) throw std::invalid_argument("unknown fan_shaft exit: " + exit_side);
        tr.x = sit->second.first.first;
        tr.z = sit->second.first.second;
        tr.d = sit->second.second;
        if (exit_rise > 0.0) {
            tr.h = h0 + exit_rise;
            sec.add_grid(tr.x, tr.z);
            tr.grid_idx = sec.grids.size() - 1;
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
        const double leg_len = btk::core::json_num(sv, "leg_length").value_or(25.0);
        const double leg_rise = btk::core::json_num(sv, "leg_rise").value_or(0.0);
        const std::string turn(btk::core::json_str(sv, "turn").value_or("right"));
        const double gap = btk::core::json_num(sv, "gap").value_or(5.0);
        const std::string width_s(btk::core::json_str(sv, "width").value_or("narrow"));
        const bool railings = btk::core::json_bool(sv, "railings").value_or(false);
        const bool validate = btk::core::json_bool(sv, "validate_clearance").value_or(true);

        if (legs < 2 || legs > 8) throw std::invalid_argument("switchback legs must be in 2..8");
        if (leg_len < 10.0 - 1e-6) throw std::invalid_argument("switchback leg_length must be >= 10");
        if (std::abs(leg_rise) < 1e-6) throw std::invalid_argument("switchback leg_rise must be non-zero");
        if (legs >= 3 && validate && 2.0 * std::abs(leg_rise) < (btk::kit::kFloorWall + btk::kit::kFloorRise + kClashHeadroom) - 1e-6) {
            throw std::invalid_argument("switchback 3+ legs require 2*|leg_rise| >= 10.2");
        }
        const double w = (width_s == "wide") ? kFloorWide : btk::kit::kFloorNarrow;
        const bool narrow = (std::abs(w - btk::kit::kFloorNarrow) < 1e-6);
        const double h0 = tr.h;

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
            if (k + 1 < legs) {
                auto t1 = make_turn_piece();
                lay_turn(layout, sec_idx, sec, t1.root(), tr);
                if (gap > 1e-6) {
                    auto gp = make_road_piece(gap, 0.0);
                    lay_road(layout, sec_idx, sec, gp.root(), tr);
                }
                auto t2 = make_turn_piece();
                lay_turn(layout, sec_idx, sec, t2.root(), tr);
                open_grid_edge(sec.grids[tr.grid_idx], tr.x, tr.z, tr.d, w);
            }
        }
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
        const double lip = btk::core::json_num(dv, "lip").value_or(5.0);
        const double gap = btk::core::json_num(dv, "gap").value_or(0.0);
        double land_a = 15.0, land_c = 15.0;
        if (yyjson_val* lv = yyjson_obj_get(dv, "landing"); lv && yyjson_is_arr(lv) && yyjson_arr_size(lv) >= 2) {
            land_a = yyjson_get_num(yyjson_arr_get(lv, 0));
            land_c = yyjson_get_num(yyjson_arr_get(lv, 1));
        }
        const std::string shaft_walls(btk::core::json_str(dv, "shaft_walls").value_or("none"));
        if (drop < 3.0 - 1e-6 || drop > 60.0 + 1e-6) {
            throw std::invalid_argument("drop_shaft drop must be in [3, 60]");
        }
        if (lip < 2.5 - 1e-6) throw std::invalid_argument("drop_shaft lip must be >= 2.5");
        if (land_a < 10.0 - 1e-6 || land_c < 10.0 - 1e-6) {
            throw std::invalid_argument("drop_shaft landing must be >= [10, 10]");
        }

        const bool narrow = (std::abs(tr.width - btk::kit::kFloorNarrow) < 1e-6);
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
        open_grid_edge(sec.grids[tr.grid_idx], tr.x, tr.z, tr.d, tr.width);

        // Jump across gap & drop
        const auto [lx, lz] = at_local(tr.x, tr.z, tr.d, gap);
        const double lh = tr.h - drop;
        tr.x = lx; tr.z = lz; tr.h = lh;
        sec.add_grid(lx, lz);
        tr.grid_idx = sec.grids.size() - 1;
        tr.floor = FloorKind::Area;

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
        return lay_area(layout, sec_idx, sec, adoc.root(), tr, defs);
    }

    throw std::invalid_argument("unknown vertical piece kind: " + std::string(kind));
}

} // namespace btk::route::detail
