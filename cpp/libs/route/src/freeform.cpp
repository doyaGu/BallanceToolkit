#include "layout_internal.hpp"

#include "btk/core/path.hpp"
#include "btk/kit/architecture.hpp"
#include "btk/kit/polygons.hpp"
#include "btk/kit/shapes.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

namespace btk::route::detail {

namespace {

btk::kit::SectionProfile parse_section_val(yyjson_val* v, const btk::kit::SectionProfile& fallback) {
    if (!v || yyjson_is_null(v)) return fallback;
    if (yyjson_is_str(v)) {
        return btk::kit::section_by_name(std::string_view(yyjson_get_str(v), yyjson_get_len(v)));
    }
    if (yyjson_is_arr(v)) {
        btk::kit::SectionProfile prof;
        std::size_t i = 0, m = 0;
        yyjson_val* item = nullptr;
        yyjson_arr_foreach(v, i, m, item) {
            if (!yyjson_is_arr(item) || yyjson_arr_size(item) < 2) {
                throw std::invalid_argument("section profile point must be [u, y]");
            }
            prof.emplace_back(
                yyjson_get_num(yyjson_arr_get(item, 0)),
                yyjson_get_num(yyjson_arr_get(item, 1)));
        }
        return btk::kit::validate_section_points(prof);
    }
    throw std::invalid_argument("section must be 'v', 'flat', or [[u, y], ...]");
}

btk::kit::SectionProfile blend_profiles(
    const btk::kit::SectionProfile& a,
    const btk::kit::SectionProfile& b,
    double u) {
    if (a == b) return a;
    if (a.size() == b.size()) {
        btk::kit::SectionProfile out;
        out.reserve(a.size());
        for (std::size_t i = 0; i < a.size(); ++i) {
            out.emplace_back(
                a[i].first + (b[i].first - a[i].first) * u,
                a[i].second + (b[i].second - a[i].second) * u);
        }
        return out;
    }
    // Sample both at unified u-coordinates
    std::vector<double> us;
    us.reserve(a.size() + b.size());
    for (const auto& [pu, _] : a) us.push_back(pu);
    for (const auto& [pu, _] : b) us.push_back(pu);
    std::sort(us.begin(), us.end());
    us.erase(std::unique(us.begin(), us.end(), [](double x, double y) { return std::abs(x - y) < 1e-6; }), us.end());
    auto eval = [](const btk::kit::SectionProfile& p, double s) {
        if (s <= p.front().first) return p.front().second;
        if (s >= p.back().first) return p.back().second;
        for (std::size_t i = 0; i + 1 < p.size(); ++i) {
            if (s <= p[i + 1].first + 1e-9) {
                const double t = (s - p[i].first) / std::max(1e-9, p[i + 1].first - p[i].first);
                return p[i].second + (p[i + 1].second - p[i].second) * t;
            }
        }
        return p.back().second;
    };
    btk::kit::SectionProfile out;
    out.reserve(us.size());
    for (double s : us) {
        out.emplace_back(s, eval(a, s) * (1.0 - u) + eval(b, s) * u);
    }
    return out;
}

btk::kit::SectionProfile tilted_profile(
    const btk::kit::SectionProfile& base, double width, double cross_slope) {
    if (std::abs(cross_slope) < 1e-9) return base;
    btk::kit::SectionProfile out;
    out.reserve(base.size());
    for (const auto& [u, y] : base) {
        out.emplace_back(u, y + u * (width * 0.5) * cross_slope);
    }
    return out;
}

btk::core::Heading2 dir_world(btk::core::Heading2 d0, double ldx, double ldz) noexcept {
    // Local (fwd=ldx, right=ldz) to world (dx, dz) where right(d0) = (d0.y, -d0.x)
    const double wx = d0.x * ldx + d0.y * ldz;
    const double wz = d0.y * ldx - d0.x * ldz;
    const double len = std::hypot(wx, wz);
    if (len <= 1e-12) return d0;
    return {wx / len, wz / len};
}

void place_freeform_elements(
    RouteLayout& layout,
    int sec_idx,
    yyjson_val* elems,
    const std::vector<btk::core::PathSample>& samples,
    double x0, double z0, double h0,
    btk::core::Heading2 d0) {
    if (!elems || !yyjson_is_arr(elems)) return;
    std::size_t i = 0, m = 0;
    yyjson_val* ev = nullptr;
    yyjson_arr_foreach(elems, i, m, ev) {
        if (!yyjson_is_obj(ev)) continue;
        const std::string kind(btk::core::json_str(ev, "kind").value_or(""));
        if (kind.empty()) continue;
        if (kind == "P_Modul_18") {
            throw std::invalid_argument("P_Modul_18 fan cannot be placed on a freeform path");
        }
        const int pile = static_cast<int>(btk::core::json_int(ev, "pile").value_or(1));
        if (pile < 1 || pile > 100) throw std::invalid_argument("element pile must be in 1..100");
        if (pile > 1 && kind != "P_Box") throw std::invalid_argument("pile > 1 is only valid for P_Box");
        const double up = btk::core::json_num(ev, "up").value_or(0.0);
        double along = 0.0, aside = 0.0;
        if (yyjson_val* atv = yyjson_obj_get(ev, "at"); atv && yyjson_is_arr(atv) && yyjson_arr_size(atv) >= 2) {
            along = yyjson_get_num(yyjson_arr_get(atv, 0));
            aside = yyjson_get_num(yyjson_arr_get(atv, 1));
        }
        // Locate sample by distance
        const double total = samples.back().distance;
        const double target = std::clamp(along, 0.0, total);
        btk::core::PathSample s = samples.back();
        for (std::size_t k = 0; k + 1 < samples.size(); ++k) {
            if (target <= samples[k + 1].distance + 1e-9) {
                const double span = std::max(1e-9, samples[k + 1].distance - samples[k].distance);
                const double t = std::clamp((target - samples[k].distance) / span, 0.0, 1.0);
                s.fwd = samples[k].fwd + (samples[k + 1].fwd - samples[k].fwd) * t;
                s.right = samples[k].right + (samples[k + 1].right - samples[k].right) * t;
                s.up = samples[k].up + (samples[k + 1].up - samples[k].up) * t;
                s.dx = samples[k].dx;
                s.dz = samples[k].dz;
                break;
            }
        }
        const auto [px, pz] = at_local(x0, z0, d0, s.fwd, s.right);
        const auto wd = dir_world(d0, s.dx, s.dz);
        const auto [ex, ez] = at_local(px, pz, wd, 0.0, aside);
        const double lift = element_lift(kind);
        for (int p = 0; p < pile; ++p) {
            layout.elements.push_back(PlacedElement{
                kind, sec_idx, {ex, h0 + s.up + lift + up + p * kBoxPile, ez}, btk::core::turn_of(wd)});
        }
    }
}

bool open_freeform_entry(
    SectorData& sec,
    TrackCursor& tr,
    std::string_view target_kind) {
    bool cap_entry = false;
    if (target_kind == "floor") {
        if (!tr.free_port.has_value() && !tr.active_run.has_value()) {
            open_grid_edge(sec.grids[tr.grid_idx], tr.x, tr.z, snap_cardinal(tr.d), btk::kit::kFloorNarrow);
        } else if (tr.active_run.has_value()) {
            if (tr.active_beam) {
                throw std::invalid_argument("floor_path cannot directly follow an active beam");
            }
            flush_active_run(sec, tr);
            cap_entry = true;
        }
    } else if (target_kind == "rail") {
        if (!tr.free_port.has_value() && !tr.active_run.has_value()) {
            dock_grid_edge(sec.grids[tr.grid_idx], tr.x, tr.z, snap_cardinal(tr.d));
        }
    }
    return cap_entry;
}

std::vector<double> parse_stops(yyjson_val* spec) {
    std::vector<double> out;
    if (yyjson_val* sv = yyjson_obj_get(spec, "stops"); sv && yyjson_is_arr(sv)) {
        std::size_t i = 0, m = 0;
        yyjson_val* v = nullptr;
        yyjson_arr_foreach(sv, i, m, v) {
            if (yyjson_is_num(v)) out.push_back(yyjson_get_num(v));
        }
    }
    return out;
}

void emit_platform_mouth(
    btk::core::MeshBuilder& mesh,
    btk::core::Vec3d outer_pt,
    btk::core::Heading2 d_into_platform,
    double width,
    double depth,
    double along_slope,
    double cross_slope,
    bool is_entry,
    double uv_start) {
    // 2 x 2.5-unit segments transitioning V_SECTION <-> FLAT_SECTION
    const auto v_prof = tilted_profile(btk::kit::v_section(), width, cross_slope);
    const auto f_prof = tilted_profile(btk::kit::flat_section(), width, cross_slope);
    const double seg_len = 2.5;
    const double dy_step = seg_len * along_slope;
    const double dv = seg_len * std::hypot(1.0, along_slope) / btk::kit::kFloorRepeat;

    auto make_ring = [&](double step_i) {
        const auto [rx, rz] = at_local(outer_pt.x, outer_pt.z, d_into_platform, step_i * seg_len);
        return btk::kit::Ring{
            rx, outer_pt.y + step_i * dy_step, rz,
            d_into_platform.x, d_into_platform.y, 0.0, btk::kit::kRailGauge, btk::kit::kRailTube};
    };
    const auto r0 = make_ring(0.0);
    const auto r1 = make_ring(1.0);
    const auto r2 = make_ring(2.0);
    if (is_entry) {
        btk::kit::add_sweep(mesh, r0, r1, width, width, v_prof, v_prof, uv_start, uv_start + dv, depth);
        btk::kit::add_sweep(mesh, r1, r2, width, width, v_prof, f_prof, uv_start + dv, uv_start + 2.0 * dv, depth);
    } else {
        btk::kit::add_sweep(mesh, r0, r1, width, width, f_prof, v_prof, uv_start, uv_start + dv, depth);
        btk::kit::add_sweep(mesh, r1, r2, width, width, v_prof, v_prof, uv_start + dv, uv_start + 2.0 * dv, depth);
    }
}

} // namespace

void lay_floor_path_spec(
    RouteLayout& layout,
    int sec_idx,
    SectorData& sec,
    yyjson_val* spec,
    yyjson_val* elems,
    TrackCursor& tr) {
    if (!spec || !yyjson_is_obj(spec)) {
        throw std::invalid_argument("floor_path spec must be an object");
    }
    const bool cap_entry = open_freeform_entry(sec, tr, "floor");
    const double step = btk::core::json_num(spec, "step").value_or(2.0);
    const double tol = btk::core::json_num(spec, "tolerance").value_or(0.025);

    const double default_w = tr.free_port.has_value() ? tr.free_port->section.width : tr.width;
    const double default_d = tr.free_port.has_value() ? tr.free_port->section.depth : btk::kit::kFloorWall;
    const double default_b = tr.free_port.has_value() ? tr.free_port->section.bank : 0.0;
    const auto default_prof = tr.free_port.has_value() ? tr.free_port->section.profile : btk::kit::v_section();

    const auto widths = btk::core::StationSeries::parse(yyjson_obj_get(spec, "width"), default_w);
    const auto depths = btk::core::StationSeries::parse(yyjson_obj_get(spec, "depth"), default_d);
    const auto banks = btk::core::StationSeries::parse(yyjson_obj_get(spec, "bank"), default_b);
    const auto start_prof = parse_section_val(yyjson_obj_get(spec, "section"), default_prof);
    const auto end_prof = parse_section_val(yyjson_obj_get(spec, "end_section"), start_prof);

    std::vector<double> stations = parse_stops(spec);
    for (double u : widths.station_us()) stations.push_back(u);
    for (double u : depths.station_us()) stations.push_back(u);
    for (double u : banks.station_us()) stations.push_back(u);

    const auto samples = btk::core::sample_path(yyjson_obj_get(spec, "segments"), step, tol, stations);
    const double x0 = tr.x, z0 = tr.z, h0 = tr.h;
    const auto d0 = tr.d;
    const double uv_start = tr.free_port.has_value() ? tr.free_port->distance : 0.0;

    std::vector<btk::kit::Ring> rings;
    rings.reserve(samples.size());
    for (const auto& s : samples) {
        const auto [wx, wz] = at_local(x0, z0, d0, s.fwd, s.right);
        const auto wd = dir_world(d0, s.dx, s.dz);
        rings.push_back(btk::kit::Ring{
            wx, h0 + s.up, wz, wd.x, wd.y, banks.at(s.u), btk::kit::kRailGauge, btk::kit::kRailTube});
    }

    for (std::size_t i = 0; i + 1 < samples.size(); ++i) {
        const double ua = samples[i].u;
        const double ub = samples[i + 1].u;
        const double wa = widths.at(ua);
        const double wb = widths.at(ub);
        const double da = depths.at(ua);
        const double db = depths.at(ub);
        if (wa < 0.5 || wa > 100.0 || wb < 0.5 || wb > 100.0) {
            throw std::invalid_argument("floor_path width must be in [0.5, 100]");
        }
        if (da < 0.1 || da > 100.0 || db < 0.1 || db > 100.0) {
            throw std::invalid_argument("floor_path depth must be in [0.1, 100]");
        }
        const auto pa = blend_profiles(start_prof, end_prof, ua);
        const auto pb = blend_profiles(start_prof, end_prof, ub);
        btk::kit::add_sweep(
            sec.extras_mesh, rings[i], rings[i + 1],
            wa, wb, pa, pb,
            (uv_start + samples[i].distance) / btk::kit::kFloorRepeat,
            (uv_start + samples[i + 1].distance) / btk::kit::kFloorRepeat,
            da, cap_entry && (i == 0), false, db);
    }

    place_freeform_elements(layout, sec_idx, elems, samples, x0, z0, h0, d0);

    const auto& last_r = rings.back();
    const auto& last_s = samples.back();
    tr.x = last_r.x;
    tr.z = last_r.z;
    tr.h = h0 + last_s.up;
    tr.d = {last_r.dx, last_r.dz};
    tr.width = widths.end();
    tr.floor = FloorKind::Road;
    tr.slope = last_s.slope;
    Port exit_p;
    exit_p.role = "exit";
    exit_p.position = {tr.x, tr.h, tr.z};
    exit_p.heading = tr.d;
    exit_p.section.kind = "floor";
    exit_p.section.bank = banks.end();
    exit_p.section.width = widths.end();
    exit_p.section.profile = end_prof;
    exit_p.section.depth = depths.end();
    exit_p.distance = uv_start + last_s.distance;
    exit_p.slope = last_s.slope;
    tr.free_port = exit_p;
    record_point(layout, tr.x, tr.h, tr.z);
}

void lay_rail_path_spec(
    RouteLayout& layout,
    int sec_idx,
    SectorData& sec,
    yyjson_val* spec,
    yyjson_val* elems,
    TrackCursor& tr) {
    if (!spec || !yyjson_is_obj(spec)) {
        throw std::invalid_argument("rail_path spec must be an object");
    }
    open_freeform_entry(sec, tr, "rail");
    const double step = btk::core::json_num(spec, "step").value_or(2.0);
    const double tol = btk::core::json_num(spec, "tolerance").value_or(0.025);
    const auto gauges = btk::core::StationSeries::parse(yyjson_obj_get(spec, "gauge"), btk::kit::kRailGauge);
    const auto radii = btk::core::StationSeries::parse(yyjson_obj_get(spec, "radius"), btk::kit::kRailTube);
    const auto banks = btk::core::StationSeries::parse(yyjson_obj_get(spec, "bank"), 0.0);

    std::vector<double> stations = parse_stops(spec);
    for (double u : gauges.station_us()) stations.push_back(u);
    for (double u : radii.station_us()) stations.push_back(u);
    for (double u : banks.station_us()) stations.push_back(u);

    const auto samples = btk::core::sample_path(yyjson_obj_get(spec, "segments"), step, tol, stations);
    const double x0 = tr.x, z0 = tr.z, h0 = tr.h;
    const auto d0 = tr.d;

    std::vector<btk::kit::Ring> rings;
    rings.reserve(samples.size());
    for (const auto& s : samples) {
        const double g = gauges.at(s.u);
        const double rad = radii.at(s.u);
        if (g <= 2.0 * rad) {
            throw std::invalid_argument("rail_path requires gauge > 2 * radius");
        }
        const auto [wx, wz] = at_local(x0, z0, d0, s.fwd, s.right);
        const auto wd = dir_world(d0, s.dx, s.dz);
        rings.push_back(btk::kit::Ring{
            wx, h0 + btk::kit::kRailAboveV + s.up, wz,
            wd.x, wd.y, banks.at(s.u), g, rad});
    }

    if (!tr.active_run.has_value()) {
        tr.active_run = rings;
    } else {
        for (std::size_t i = 1; i < rings.size(); ++i) tr.active_run->push_back(rings[i]);
    }
    tr.active_beam = false;

    if (yyjson_val* ribs = yyjson_obj_get(spec, "ribs"); ribs && yyjson_is_obj(ribs)) {
        const double spacing = btk::core::json_num(ribs, "spacing").value_or(24.0);
        const double depth = btk::core::json_num(ribs, "depth").value_or(3.0);
        const bool keel = btk::core::json_bool(ribs, "keel").value_or(false);
        btk::kit::add_rail_ribs(sec.decoration_mesh, rings, spacing, depth, keel);
    }

    place_freeform_elements(layout, sec_idx, elems, samples, x0, z0, h0, d0);

    const auto& last_r = rings.back();
    const auto& last_s = samples.back();
    tr.x = last_r.x;
    tr.z = last_r.z;
    tr.h = h0 + last_s.up;
    tr.d = {last_r.dx, last_r.dz};
    tr.floor = FloorKind::Rail;
    tr.slope = last_s.slope;
    Port exit_p;
    exit_p.role = "exit";
    exit_p.position = {tr.x, tr.h, tr.z};
    exit_p.heading = tr.d;
    exit_p.section.kind = "rail";
    exit_p.section.bank = banks.end();
    exit_p.section.gauge = gauges.end();
    exit_p.section.radius = radii.end();
    exit_p.distance = 0.0;
    exit_p.slope = last_s.slope;
    tr.free_port = exit_p;
    record_point(layout, tr.x, tr.h, tr.z);
}

void lay_beam_path_spec(
    RouteLayout& layout,
    int sec_idx,
    SectorData& sec,
    yyjson_val* spec,
    TrackCursor& tr) {
    if (!spec || !yyjson_is_obj(spec)) {
        throw std::invalid_argument("beam_path spec must be an object");
    }
    prepare_grid(layout, sec_idx, sec, tr, "beam_path");
    if (!tr.active_run.has_value() || tr.railed > 0.0) {
        throw std::invalid_argument("beam_path requires an active unguarded rail or beam");
    }
    const double step = btk::core::json_num(spec, "step").value_or(2.0);
    const double tol = btk::core::json_num(spec, "tolerance").value_or(0.025);
    const auto radii = btk::core::StationSeries::parse(yyjson_obj_get(spec, "radius"), btk::kit::kRailTube);
    const auto banks = btk::core::StationSeries::parse(yyjson_obj_get(spec, "bank"), 0.0);
    if (std::abs(radii.start() - btk::kit::kRailTube) > 1e-4 || std::abs(radii.end() - btk::kit::kRailTube) > 1e-4) {
        throw std::invalid_argument("beam_path start and end radius must equal 0.35");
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

    std::vector<double> stations = parse_stops(spec);
    for (double u : radii.station_us()) stations.push_back(u);
    for (double u : banks.station_us()) stations.push_back(u);
    const auto samples = btk::core::sample_path(yyjson_obj_get(spec, "segments"), step, tol, stations);

    const double x0 = tr.x, z0 = tr.z, h0 = tr.h;
    const auto d0 = snap_cardinal(tr.d);
    for (std::size_t i = 1; i < samples.size(); ++i) {
        const auto& s = samples[i];
        const auto [wx, wz] = at_local(x0, z0, d0, s.fwd, s.right);
        const auto wd = dir_world(d0, s.dx, s.dz);
        tr.active_run->push_back(btk::kit::Ring{
            wx, h0 + btk::kit::kRailAboveV + s.up, wz,
            wd.x, wd.y, banks.at(s.u), 0.0, radii.at(s.u)});
    }
    const auto& last_s = samples.back();
    const auto [nx, nz] = at_local(x0, z0, d0, last_s.fwd, last_s.right);
    tr.x = nx; tr.z = nz; tr.h = h0 + last_s.up;
    tr.d = snap_cardinal(dir_world(d0, last_s.dx, last_s.dz));
    tr.floor = FloorKind::Beam;
    tr.free_port.reset();
    record_point(layout, tr.x, tr.h, tr.z);
}

void lay_connector_spec(
    RouteLayout& layout,
    int sec_idx,
    SectorData& sec,
    yyjson_val* spec,
    yyjson_val* elems,
    TrackCursor& tr) {
    if (!spec || !yyjson_is_obj(spec)) {
        throw std::invalid_argument("connector spec must be an object");
    }
    const std::string before_kind = tr.active_run.has_value()
        ? "rail"
        : (tr.free_port.has_value() ? tr.free_port->section.kind : "floor");
    yyjson_val* to_v = yyjson_obj_get(spec, "to");
    const std::string to_kind = (to_v && yyjson_is_obj(to_v))
        ? std::string(btk::core::json_str(to_v, "kind").value_or(before_kind))
        : before_kind;

    const double step = btk::core::json_num(spec, "step").value_or(2.0);
    const double tol = btk::core::json_num(spec, "tolerance").value_or(0.025);
    const double start_slope = btk::core::json_num(spec, "start_slope")
        .value_or(tr.free_port.has_value() ? tr.free_port->slope : tr.slope.value_or(0.0));

    btk::core::JsonMutDoc jdoc;
    yyjson_mut_val* path_spec = yyjson_mut_obj(jdoc.get());
    yyjson_mut_doc_set_root(jdoc.get(), path_spec);
    yyjson_mut_obj_add_real(jdoc.get(), path_spec, "step", step);
    yyjson_mut_obj_add_real(jdoc.get(), path_spec, "tolerance", tol);

    bool has_endpoint = false;
    bool rail_to_floor_split = false;
    double end_slope = 0.0;

    if (yyjson_val* ep = yyjson_obj_get(spec, "endpoint"); ep && yyjson_is_obj(ep)) {
        has_endpoint = true;
        end_slope = btk::core::json_num(ep, "slope").value_or(0.0);
        const double min_r = btk::core::json_num(spec, "min_radius").value_or(8.0);
        const double max_g = btk::core::json_num(spec, "max_grade").value_or(1.0);
        std::optional<std::pair<double, double>> handles;
        if (yyjson_val* hv = yyjson_obj_get(spec, "handles"); hv && yyjson_is_arr(hv) && yyjson_arr_size(hv) >= 2) {
            handles = {yyjson_get_num(yyjson_arr_get(hv, 0)), yyjson_get_num(yyjson_arr_get(hv, 1))};
        }

        std::array<double, 3> target_local{20.0, 0.0, 0.0};
        std::pair<double, double> end_dir_local{1.0, 0.0};
        if (yyjson_val* off = yyjson_obj_get(ep, "offset"); off && yyjson_is_arr(off) && yyjson_arr_size(off) >= 3) {
            target_local = {
                yyjson_get_num(yyjson_arr_get(off, 0)),
                yyjson_get_num(yyjson_arr_get(off, 1)),
                yyjson_get_num(yyjson_arr_get(off, 2))};
            if (yyjson_val* hd = yyjson_obj_get(ep, "heading"); hd && yyjson_is_arr(hd) && yyjson_arr_size(hd) >= 2) {
                end_dir_local = {yyjson_get_num(yyjson_arr_get(hd, 0)), yyjson_get_num(yyjson_arr_get(hd, 1))};
            }
        } else if (auto pname = btk::core::json_str(ep, "platform"); pname.has_value()) {
            auto it = layout.named.find(std::string(*pname));
            if (it == layout.named.end()) {
                throw std::invalid_argument("unknown connector endpoint platform: " + std::string(*pname));
            }
            btk::core::Vec3d wpos = it->second.position;
            btk::core::Heading2 wh = it->second.heading;
            if (auto port_nm = btk::core::json_str(ep, "port"); port_nm.has_value()) {
                auto pit = it->second.ports.find(std::string(*port_nm));
                if (pit != it->second.ports.end()) {
                    wpos = pit->second.position;
                    wh = pit->second.heading;
                }
            }
            const double dx = wpos.x - tr.x, dz = wpos.z - tr.z;
            const auto rd = btk::core::right_of(tr.d);
            target_local = {dx * tr.d.x + dz * tr.d.y, dx * rd.x + dz * rd.y, wpos.y - tr.h};
            end_dir_local = {wh.x * tr.d.x + wh.y * tr.d.y, wh.x * rd.x + wh.y * rd.y};
        }

        rail_to_floor_split = (before_kind == "rail" && to_kind == "floor");
        std::array<double, 3> bez_target = target_local;
        if (rail_to_floor_split) {
            if (elems && yyjson_is_arr(elems) && yyjson_arr_size(elems) > 0) {
                throw std::invalid_argument("rail->floor endpoint connector does not accept elements");
            }
            const double el = std::hypot(end_dir_local.first, end_dir_local.second);
            const double edx = el > 1e-9 ? end_dir_local.first / el : 1.0;
            const double edz = el > 1e-9 ? end_dir_local.second / el : 0.0;
            bez_target[0] -= 5.0 * edx;
            bez_target[1] -= 5.0 * edz;
            bez_target[2] -= 5.0 * end_slope;
        }

        const auto solved = btk::core::solve_connector_bezier(
            bez_target, end_dir_local, start_slope, end_slope, min_r, max_g, handles);
        yyjson_mut_val* segs = yyjson_mut_arr(jdoc.get());
        yyjson_mut_val* seg = yyjson_mut_obj(jdoc.get());
        yyjson_mut_val* bez = yyjson_mut_arr(jdoc.get());
        auto push_pt = [&](const std::array<double, 3>& pt) {
            yyjson_mut_val* a = yyjson_mut_arr(jdoc.get());
            for (double v : pt) yyjson_mut_arr_add_real(jdoc.get(), a, v);
            yyjson_mut_arr_append(bez, a);
        };
        push_pt(solved.p1);
        push_pt(solved.p2);
        push_pt(solved.end);
        yyjson_mut_obj_add_val(jdoc.get(), seg, "bezier", bez);
        yyjson_mut_arr_append(segs, seg);
        yyjson_mut_obj_add_val(jdoc.get(), path_spec, "segments", segs);
    } else if (yyjson_val* segs = yyjson_obj_get(spec, "segments"); segs && yyjson_is_arr(segs)) {
        yyjson_mut_obj_add_val(jdoc.get(), path_spec, "segments", yyjson_val_mut_copy(jdoc.get(), segs));
    } else if (auto len = btk::core::json_num(spec, "length"); len.has_value() && *len > 0.0) {
        yyjson_mut_val* segs = yyjson_mut_arr(jdoc.get());
        yyjson_mut_val* seg = yyjson_mut_obj(jdoc.get());
        yyjson_mut_val* ln = yyjson_mut_arr(jdoc.get());
        yyjson_mut_arr_add_real(jdoc.get(), ln, *len);
        yyjson_mut_arr_add_real(jdoc.get(), ln, 0.0);
        yyjson_mut_arr_add_real(jdoc.get(), ln, (*len) * start_slope);
        yyjson_mut_obj_add_val(jdoc.get(), seg, "line", ln);
        yyjson_mut_arr_append(segs, seg);
        yyjson_mut_obj_add_val(jdoc.get(), path_spec, "segments", segs);
    } else {
        throw std::invalid_argument("connector requires 'length', 'segments', or 'endpoint'");
    }

    auto add_transition = [&](yyjson_mut_val* obj, const char* key, double from_v, yyjson_val* to_obj) {
        if (!to_obj || !yyjson_is_obj(to_obj)) return;
        if (auto tv = btk::core::json_num(to_obj, key); tv.has_value()) {
            yyjson_mut_val* arr = yyjson_mut_arr(jdoc.get());
            yyjson_mut_val* k0 = yyjson_mut_arr(jdoc.get());
            yyjson_mut_arr_add_real(jdoc.get(), k0, 0.0);
            yyjson_mut_arr_add_real(jdoc.get(), k0, from_v);
            yyjson_mut_val* k1 = yyjson_mut_arr(jdoc.get());
            yyjson_mut_arr_add_real(jdoc.get(), k1, 1.0);
            yyjson_mut_arr_add_real(jdoc.get(), k1, *tv);
            yyjson_mut_arr_append(arr, k0);
            yyjson_mut_arr_append(arr, k1);
            yyjson_mut_obj_add_val(jdoc.get(), obj, key, arr);
        }
    };

    if (yyjson_val* stops = yyjson_obj_get(spec, "stops"); stops) {
        yyjson_mut_obj_add_val(jdoc.get(), path_spec, "stops", yyjson_val_mut_copy(jdoc.get(), stops));
    }
    if (yyjson_val* ribs = yyjson_obj_get(spec, "ribs"); ribs) {
        yyjson_mut_obj_add_val(jdoc.get(), path_spec, "ribs", yyjson_val_mut_copy(jdoc.get(), ribs));
    }

    if (rail_to_floor_split) {
        // Part 1: rail_path ending 5 units before destination
        auto p1_str = jdoc.dump(false);
        auto p1_doc = btk::core::JsonDoc::parse(p1_str);
        lay_rail_path_spec(layout, sec_idx, sec, p1_doc.root(), nullptr, tr);

        // Part 2: 5-unit straight floor_path to destination
        btk::core::JsonMutDoc j2;
        yyjson_mut_val* f2 = yyjson_mut_obj(j2.get());
        yyjson_mut_doc_set_root(j2.get(), f2);
        yyjson_mut_val* segs2 = yyjson_mut_arr(j2.get());
        yyjson_mut_val* seg2 = yyjson_mut_obj(j2.get());
        yyjson_mut_val* ln2 = yyjson_mut_arr(j2.get());
        yyjson_mut_arr_add_real(j2.get(), ln2, 5.0);
        yyjson_mut_arr_add_real(j2.get(), ln2, 0.0);
        yyjson_mut_arr_add_real(j2.get(), ln2, 5.0 * end_slope);
        yyjson_mut_obj_add_val(j2.get(), seg2, "line", ln2);
        yyjson_mut_arr_append(segs2, seg2);
        yyjson_mut_obj_add_val(j2.get(), f2, "segments", segs2);
        if (to_v && yyjson_is_obj(to_v)) {
            if (auto w = btk::core::json_num(to_v, "width"); w.has_value()) yyjson_mut_obj_add_real(j2.get(), f2, "width", *w);
            if (auto dp = btk::core::json_num(to_v, "depth"); dp.has_value()) yyjson_mut_obj_add_real(j2.get(), f2, "depth", *dp);
            if (auto bk = btk::core::json_num(to_v, "bank"); bk.has_value()) yyjson_mut_obj_add_real(j2.get(), f2, "bank", *bk);
            if (yyjson_val* sv = yyjson_obj_get(to_v, "section"); sv) {
                yyjson_mut_obj_add_val(j2.get(), f2, "end_section", yyjson_val_mut_copy(j2.get(), sv));
            }
        }
        auto p2_doc = btk::core::JsonDoc::parse(j2.dump(false));
        lay_floor_path_spec(layout, sec_idx, sec, p2_doc.root(), nullptr, tr);
    } else if (to_kind == "rail") {
        add_transition(path_spec, "bank", tr.free_port ? tr.free_port->section.bank : 0.0, to_v);
        add_transition(path_spec, "gauge", tr.free_port ? tr.free_port->section.gauge : btk::kit::kRailGauge, to_v);
        add_transition(path_spec, "radius", tr.free_port ? tr.free_port->section.radius : btk::kit::kRailTube, to_v);
        auto pdoc = btk::core::JsonDoc::parse(jdoc.dump(false));
        lay_rail_path_spec(layout, sec_idx, sec, pdoc.root(), elems, tr);
    } else {
        add_transition(path_spec, "bank", tr.free_port ? tr.free_port->section.bank : 0.0, to_v);
        add_transition(path_spec, "width", tr.free_port ? tr.free_port->section.width : tr.width, to_v);
        add_transition(path_spec, "depth", tr.free_port ? tr.free_port->section.depth : btk::kit::kFloorWall, to_v);
        if (to_v && yyjson_is_obj(to_v)) {
            if (yyjson_val* sv = yyjson_obj_get(to_v, "section"); sv) {
                yyjson_mut_obj_add_val(jdoc.get(), path_spec, "end_section", yyjson_val_mut_copy(jdoc.get(), sv));
            }
        }
        auto pdoc = btk::core::JsonDoc::parse(jdoc.dump(false));
        lay_floor_path_spec(layout, sec_idx, sec, pdoc.root(), elems, tr);
    }

    if (has_endpoint && tr.free_port.has_value()) {
        tr.free_port->smooth = true;
    }
}

void lay_floor_polygon_spec(
    RouteLayout& layout,
    int sec_idx,
    SectorData& sec,
    yyjson_val* piece,
    TrackCursor& tr,
    yyjson_val* defs) {
    yyjson_val* spec = yyjson_obj_get(piece, "floor_polygon");
    if (!spec || !yyjson_is_obj(spec)) {
        throw std::invalid_argument("floor_polygon spec must be an object");
    }
    open_freeform_entry(sec, tr, "floor");

    auto parse_poly2 = [](yyjson_val* arr) {
        btk::kit::Polygon2D poly;
        if (!arr || !yyjson_is_arr(arr)) return poly;
        std::size_t i = 0, m = 0;
        yyjson_val* v = nullptr;
        yyjson_arr_foreach(arr, i, m, v) {
            if (yyjson_is_arr(v) && yyjson_arr_size(v) >= 2) {
                poly.push_back({yyjson_get_num(yyjson_arr_get(v, 0)), yyjson_get_num(yyjson_arr_get(v, 1))});
            }
        }
        return poly;
    };

    const auto outline = btk::kit::validate_polygon(parse_poly2(yyjson_obj_get(spec, "outline")));
    std::vector<btk::kit::Polygon2D> raw_holes;
    if (yyjson_val* hv = yyjson_obj_get(spec, "holes"); hv && yyjson_is_arr(hv)) {
        std::size_t i = 0, m = 0;
        yyjson_val* h = nullptr;
        yyjson_arr_foreach(hv, i, m, h) raw_holes.push_back(parse_poly2(h));
    }
    const auto holes = raw_holes.empty()
        ? std::vector<btk::kit::Polygon2D>{}
        : btk::kit::validate_domain_holes(outline, raw_holes);

    const double depth = btk::core::json_num(spec, "depth").value_or(btk::kit::kFloorWall);
    const double border = btk::core::json_num(spec, "border").value_or(0.75);
    double grad_f = 0.0, grad_r = 0.0;
    if (yyjson_val* sl = yyjson_obj_get(spec, "slope"); sl) {
        if (yyjson_is_num(sl)) grad_f = yyjson_get_num(sl);
        else if (yyjson_is_arr(sl) && yyjson_arr_size(sl) >= 2) {
            grad_f = yyjson_get_num(yyjson_arr_get(sl, 0));
            grad_r = yyjson_get_num(yyjson_arr_get(sl, 1));
        }
    }
    if (std::hypot(grad_f, grad_r) > 4.0 + 1e-6) {
        throw std::invalid_argument("floor_polygon slope magnitude must be <= 4");
    }

    struct EdgePort {
        std::size_t edge = 0;
        double at = 0.5;
        double width = btk::kit::kFloorNarrow;
        btk::core::Vec2d mid{};
        btk::core::Vec2d out{}; // outward unit normal in (fwd, right)
        double t0 = 0.0;
        double t1 = 0.0;
    };
    auto parse_port = [&](yyjson_val* pv) -> EdgePort {
        EdgePort ep;
        ep.edge = static_cast<std::size_t>(btk::core::json_int(pv, "edge").value_or(0));
        ep.at = btk::core::json_num(pv, "at").value_or(0.5);
        ep.width = btk::core::json_num(pv, "width").value_or(btk::kit::kFloorNarrow);
        if (ep.edge >= outline.size()) throw std::invalid_argument("floor_polygon port edge out of range");
        const auto a = outline[ep.edge];
        const auto b = outline[(ep.edge + 1) % outline.size()];
        const double ex = b.x - a.x, ey = b.y - a.y;
        const double elen = std::hypot(ex, ey);
        if (elen < ep.width - 1e-6) throw std::invalid_argument("floor_polygon edge shorter than port width");
        ep.mid = {a.x + ex * ep.at, a.y + ey * ep.at};
        // outline is CCW in (fwd, right), so outward normal is (+ey/elen, -ex/elen)
        ep.out = {ey / elen, -ex / elen};
        const double half_t = (ep.width * 0.5) / elen;
        ep.t0 = std::clamp(ep.at - half_t, 0.0, 1.0);
        ep.t1 = std::clamp(ep.at + half_t, 0.0, 1.0);
        return ep;
    };

    const auto entry_p = parse_port(yyjson_obj_get(spec, "entry"));
    const auto exit_p = parse_port(yyjson_obj_get(spec, "exit"));
    std::map<std::string, EdgePort> named_ports;
    std::map<std::size_t, std::pair<double, double>> openings;
    openings[entry_p.edge] = {entry_p.t0, entry_p.t1};
    openings[exit_p.edge] = {exit_p.t0, exit_p.t1};
    if (yyjson_val* pv = yyjson_obj_get(spec, "ports"); pv && yyjson_is_obj(pv)) {
        std::size_t i = 0, m = 0;
        yyjson_val* k = nullptr;
        yyjson_val* v = nullptr;
        yyjson_obj_foreach(pv, i, m, k, v) {
            auto ep = parse_port(v);
            openings[ep.edge] = {ep.t0, ep.t1};
            named_ports[yyjson_get_str(k)] = ep;
        }
    }

    const double x0 = tr.x, z0 = tr.z, h0 = tr.h;
    const auto d0 = tr.d;
    const auto origin = at_local(x0, z0, d0, kFunnelLength);
    const double base = h0 + kFunnelLength * grad_f + btk::kit::kFloorRise;

    auto world_pt = [&](btk::core::Vec2d v) -> btk::core::Vec3d {
        const auto [wx, wz] = at_local(origin.first, origin.second, d0, v.x, v.y);
        return {wx, base + grad_f * v.x + grad_r * v.y, wz};
    };

    // Entry mouth sweep
    emit_platform_mouth(
        sec.extras_mesh, {x0, h0, z0}, d0, entry_p.width, depth,
        grad_f, grad_r, true, tr.free_port ? tr.free_port->distance / btk::kit::kFloorRepeat : 0.0);

    // Top surface & border patches
    const auto [inner_outline, outer_patches] = btk::kit::bordered_outline(outline, border, openings);
    const auto [expanded_holes, hole_patches] = holes.empty()
        ? std::pair<std::vector<btk::kit::Polygon2D>, std::vector<btk::kit::BorderPatch>>{}
        : btk::kit::hole_borders(holes, border);

    if (expanded_holes.empty()) {
        const auto tris = btk::kit::triangulate_polygon(inner_outline);
        for (const auto& t : tris) {
            btk::kit::add_platform_triangle(
                sec.extras_mesh,
                {world_pt(inner_outline[t[0]]), world_pt(inner_outline[t[1]]), world_pt(inner_outline[t[2]])},
                depth, "Floor_Top_Boderless");
        }
    } else {
        const auto tris = btk::kit::tessellate_domain(inner_outline, expanded_holes);
        for (const auto& t : tris) {
            btk::kit::add_platform_triangle(
                sec.extras_mesh, {world_pt(t[0]), world_pt(t[1]), world_pt(t[2])},
                depth, "Floor_Top_Boderless");
        }
    }
    for (const auto& patch : outer_patches) {
        btk::kit::add_platform_triangle(
            sec.extras_mesh,
            {world_pt(patch.points[0]), world_pt(patch.points[1]), world_pt(patch.points[2])},
            depth, "Floor_Top_Border", patch.uvs);
    }
    for (const auto& patch : hole_patches) {
        btk::kit::add_platform_triangle(
            sec.extras_mesh,
            {world_pt(patch.points[0]), world_pt(patch.points[1]), world_pt(patch.points[2])},
            depth, "Floor_Top_Border", patch.uvs);
    }

    // Outer walls (split around port openings)
    for (std::size_t ei = 0; ei < outline.size(); ++ei) {
        const auto a = outline[ei];
        const auto b = outline[(ei + 1) % outline.size()];
        const double ex = b.x - a.x, ey = b.y - a.y;
        const double elen = std::hypot(ex, ey);
        const auto out_d = dir_world(d0, ey / elen, -ex / elen);
        const btk::core::Vec3d out_w{out_d.x, 0.0, out_d.y};
        auto oit = openings.find(ei);
        if (oit == openings.end()) {
            btk::kit::add_platform_wall(sec.extras_mesh, world_pt(a), world_pt(b), out_w, depth);
        } else {
            const auto [t0, t1] = oit->second;
            if (t0 > 1e-5) {
                btk::kit::add_platform_wall(
                    sec.extras_mesh, world_pt(a), world_pt({a.x + ex * t0, a.y + ey * t0}), out_w, depth);
            }
            if (t1 < 1.0 - 1e-5) {
                btk::kit::add_platform_wall(
                    sec.extras_mesh, world_pt({a.x + ex * t1, a.y + ey * t1}), world_pt(b), out_w, depth);
            }
        }
    }
    // Hole walls
    for (const auto& hole : holes) {
        for (std::size_t hi = 0; hi < hole.size(); ++hi) {
            const auto a = hole[hi];
            const auto b = hole[(hi + 1) % hole.size()];
            const double ex = b.x - a.x, ey = b.y - a.y;
            const double elen = std::hypot(ex, ey);
            const auto out_d = dir_world(d0, ey / elen, -ex / elen);
            btk::kit::add_platform_wall(sec.extras_mesh, world_pt(a), world_pt(b), {out_d.x, 0.0, out_d.y}, depth);
        }
    }

    // Supports -> pillars
    if (yyjson_val* sup = yyjson_obj_get(spec, "supports"); sup && yyjson_is_arr(sup)) {
        for (const auto& sp : parse_poly2(sup)) {
            const auto wp = world_pt(sp);
            layout.pillars.push_back(PillarPlacement{sec_idx, {wp.x, wp.y - depth, wp.z}});
        }
    }

    auto grades = [&](btk::core::Vec2d out_local) -> std::pair<double, double> {
        const double along_s = grad_f * out_local.x + grad_r * out_local.y;
        const double cross_s = grad_f * (-out_local.y) + grad_r * out_local.x;
        return {along_s, cross_s};
    };

    // Named location & branch ports
    NamedLocation loc;
    loc.sector = sec_idx;
    loc.position = world_pt({0.0, 0.0});
    loc.heading = d0;
    for (const auto& [pname, ep] : named_ports) {
        const auto [as, cs] = grades(ep.out);
        const auto wp = world_pt(ep.mid);
        const auto ed = dir_world(d0, ep.out.x, ep.out.y);
        emit_platform_mouth(sec.extras_mesh, {wp.x, wp.y - btk::kit::kFloorRise, wp.z}, ed, ep.width, depth, as, cs, false, 0.0);
        const auto [ex, ez] = at_local(wp.x, wp.z, ed, kFunnelLength);
        Port pt;
        pt.role = pname;
        pt.position = {ex, wp.y - btk::kit::kFloorRise + kFunnelLength * as, ez};
        pt.heading = ed;
        pt.section.kind = "floor";
        pt.section.width = ep.width;
        pt.section.depth = depth;
        pt.section.profile = tilted_profile(btk::kit::v_section(), ep.width, cs);
        pt.slope = as;
        loc.ports[pname] = pt;
    }
    if (auto nm = btk::core::json_str(piece, "name"); nm.has_value() && !nm->empty()) {
        loc.name = std::string(*nm);
        layout.named[loc.name] = loc;
    }

    // Branches attached to named ports
    if (yyjson_val* branches = yyjson_obj_get(piece, "branches"); branches && yyjson_is_arr(branches)) {
        std::size_t bi = 0, bm = 0;
        yyjson_val* br = nullptr;
        yyjson_arr_foreach(branches, bi, bm, br) {
            const std::string pnm(btk::core::json_str(br, "port").value_or(btk::core::json_str(br, "side").value_or("")));
            auto pit = loc.ports.find(pnm);
            if (pit == loc.ports.end()) continue;
            TrackCursor btr;
            btr.x = pit->second.position.x;
            btr.z = pit->second.position.z;
            btr.h = pit->second.position.y;
            btr.d = pit->second.heading;
            btr.width = pit->second.section.width;
            btr.free_port = pit->second;
            sec.add_grid(btr.x, btr.z);
            btr.grid_idx = sec.grids.size() - 1;
            yyjson_val* bpieces = yyjson_obj_get(br, "pieces");
            if (!bpieces) bpieces = yyjson_obj_get(br, "route");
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

    // Elements placed on polygon
    if (yyjson_val* elems = yyjson_obj_get(piece, "elements"); elems && yyjson_is_arr(elems)) {
        std::size_t ei = 0, em = 0;
        yyjson_val* ev = nullptr;
        yyjson_arr_foreach(elems, ei, em, ev) {
            const std::string kind(btk::core::json_str(ev, "kind").value_or(""));
            if (kind.empty() || kind == "P_Modul_18") continue;
            double f = 0.0, r = 0.0;
            if (yyjson_val* atv = yyjson_obj_get(ev, "at"); atv && yyjson_is_arr(atv) && yyjson_arr_size(atv) >= 2) {
                f = yyjson_get_num(yyjson_arr_get(atv, 0));
                r = yyjson_get_num(yyjson_arr_get(atv, 1));
            }
            const double up = btk::core::json_num(ev, "up").value_or(0.0);
            const int pile = static_cast<int>(btk::core::json_int(ev, "pile").value_or(1));
            const auto wp = world_pt({f, r});
            const double lift = element_lift(kind);
            for (int p = 0; p < pile; ++p) {
                layout.elements.push_back(PlacedElement{
                    kind, sec_idx, {wp.x, wp.y - btk::kit::kFloorRise + lift + up + p * kBoxPile, wp.z}, btk::core::turn_of(d0)});
            }
        }
    }

    // Exit mouth & cursor advance
    const auto [ex_as, ex_cs] = grades(exit_p.out);
    const auto ex_wp = world_pt(exit_p.mid);
    const auto ex_d = dir_world(d0, exit_p.out.x, exit_p.out.y);
    emit_platform_mouth(sec.extras_mesh, {ex_wp.x, ex_wp.y - btk::kit::kFloorRise, ex_wp.z}, ex_d, exit_p.width, depth, ex_as, ex_cs, false, 0.0);
    const auto [nx, nz] = at_local(ex_wp.x, ex_wp.z, ex_d, kFunnelLength);
    tr.x = nx;
    tr.z = nz;
    tr.d = ex_d;
    tr.h = ex_wp.y - btk::kit::kFloorRise + kFunnelLength * ex_as;
    tr.width = exit_p.width;
    tr.floor = FloorKind::Road;
    tr.slope = ex_as;
    Port out_p;
    out_p.role = "exit";
    out_p.position = {tr.x, tr.h, tr.z};
    out_p.heading = ex_d;
    out_p.section.kind = "floor";
    out_p.section.width = exit_p.width;
    out_p.section.depth = depth;
    out_p.section.profile = tilted_profile(btk::kit::v_section(), exit_p.width, ex_cs);
    out_p.slope = ex_as;
    out_p.distance = (std::abs(ex_cs) > 1e-9 ? 5.0 : 2.5) * std::hypot(1.0, ex_as);
    tr.free_port = out_p;
    record_point(layout, tr.x, tr.h, tr.z);
}

void lay_freeform(
    RouteLayout& layout,
    int sec_idx,
    SectorData& sec,
    std::string_view kind,
    yyjson_val* piece,
    TrackCursor& tr,
    yyjson_val* defs) {
    yyjson_val* elems = yyjson_obj_get(piece, "elements");
    if (kind == "floor_path") {
        lay_floor_path_spec(layout, sec_idx, sec, yyjson_obj_get(piece, "floor_path"), elems, tr);
    } else if (kind == "rail_path") {
        lay_rail_path_spec(layout, sec_idx, sec, yyjson_obj_get(piece, "rail_path"), elems, tr);
    } else if (kind == "beam_path") {
        lay_beam_path_spec(layout, sec_idx, sec, yyjson_obj_get(piece, "beam_path"), tr);
    } else if (kind == "connector") {
        lay_connector_spec(layout, sec_idx, sec, yyjson_obj_get(piece, "connector"), elems, tr);
    } else if (kind == "floor_polygon") {
        lay_floor_polygon_spec(layout, sec_idx, sec, piece, tr, defs);
    } else {
        throw std::invalid_argument("unknown freeform piece kind: " + std::string(kind));
    }
}

} // namespace btk::route::detail
