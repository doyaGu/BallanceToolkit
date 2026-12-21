#include "layout_internal.hpp"

#include "btk/core/path.hpp"
#include "btk/kit/architecture.hpp"
#include "btk/kit/polygons.hpp"
#include "btk/kit/shapes.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

namespace btk::route::detail {

namespace {

constexpr double kFreeformEps = 1e-4;
constexpr double kPi = std::numbers::pi;

bool profiles_match(
    const btk::kit::SectionProfile& a,
    const btk::kit::SectionProfile& b) {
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
    for (const auto& [u, _] : a) {
        if (std::abs(eval(a, u) - eval(b, u)) > kFreeformEps) return false;
    }
    for (const auto& [u, _] : b) {
        if (std::abs(eval(a, u) - eval(b, u)) > kFreeformEps) return false;
    }
    return true;
}

double eval_profile_at(const btk::kit::SectionProfile& p, double fraction) noexcept {
    if (p.empty()) return 0.0;
    if (fraction <= p.front().first) return p.front().second;
    if (fraction >= p.back().first) return p.back().second;
    for (std::size_t i = 0; i + 1 < p.size(); ++i) {
        if (fraction <= p[i + 1].first + 1e-12) {
            const double span = p[i + 1].first - p[i].first;
            if (std::abs(span) <= 1e-12) return p[i].second;
            return p[i].second + (p[i + 1].second - p[i].second) * (fraction - p[i].first) / span;
        }
    }
    return p.back().second;
}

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
        out.emplace_back(u, y + u * width * cross_slope);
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
    const std::vector<btk::kit::Ring>& rings,
    const btk::core::StationSeries& widths_or_gauges,
    const btk::core::StationSeries& radii,
    const btk::core::StationSeries& banks,
    const btk::kit::SectionProfile& start_prof,
    const btk::kit::SectionProfile& end_prof,
    bool is_rail,
    bool is_beam) {
    if (!elems || !yyjson_is_arr(elems)) return;
    if (samples.size() < 2 || rings.size() != samples.size()) return;
    const double total = samples.back().distance;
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
        if (along < -1e-9 || along > total + 1e-9) {
            throw std::invalid_argument("element distance must lie on its path");
        }
        const double clamped_along = std::clamp(along, 0.0, total);
        std::size_t k = 1;
        while (k + 1 < samples.size() && samples[k].distance < clamped_along - 1e-9) {
            ++k;
        }
        const double span = std::max(1e-9, samples[k].distance - samples[k - 1].distance);
        const double f = std::clamp((clamped_along - samples[k - 1].distance) / span, 0.0, 1.0);
        const auto& ra = rings[k - 1];
        const auto& rb = rings[k];
        double dx = ra.dx + (rb.dx - ra.dx) * f;
        double dz = ra.dz + (rb.dz - ra.dz) * f;
        const double norm = std::hypot(dx, dz);
        if (norm > 1e-12) {
            dx /= norm;
            dz /= norm;
        } else {
            dx = ra.dx;
            dz = ra.dz;
        }
        const double t = (total > 1e-12) ? (clamped_along / total) : 0.0;
        const double width = is_beam ? (2.0 * radii.at(t)) : widths_or_gauges.at(t);
        if (std::abs(aside) > width * 0.5 + 1e-6) {
            throw std::invalid_argument("element offset is outside its path");
        }
        double profile_height = 0.0;
        if (!is_rail && width > 1e-9) {
            const auto prof = blend_profiles(start_prof, end_prof, t);
            profile_height = eval_profile_at(prof, aside / width);
        }
        const double bank_rad = banks.at(t) * (kPi / 180.0);
        const double cos_b = std::cos(bank_rad);
        const double sin_b = std::sin(bank_rad);
        const double offset = aside * cos_b - profile_height * sin_b;
        const double ex = ra.x + (rb.x - ra.x) * f + dz * offset;
        const double ey = ra.y + (rb.y - ra.y) * f + aside * sin_b + profile_height * cos_b -
                          (is_rail ? btk::kit::kRailAboveV : 0.0);
        const double ez = ra.z + (rb.z - ra.z) * f - dx * offset;
        const double lift = element_lift(kind);
        const double yaw = btk::core::turn_of({dx, dz});
        for (int p = 0; p < pile; ++p) {
            layout.elements.push_back(PlacedElement{
                kind, sec_idx, {ex, ey + lift + up + p * kBoxPile, ez}, yaw});
        }
    }
}

void validate_freeform_port_continuity(
    const TrackCursor& tr,
    std::string_view target_kind,
    double entry_slope,
    double entry_bank,
    double entry_width,
    double entry_depth,
    const btk::kit::SectionProfile& entry_profile,
    double entry_gauge,
    double entry_radius,
    bool allow_wide = false) {
    if (tr.railed > 0.0 ||
        tr.floor == FloorKind::Fall || tr.floor == FloorKind::Node ||
        tr.floor == FloorKind::Log || tr.floor == FloorKind::Trough) {
        throw std::invalid_argument("a free piece connects to a road or another path");
    }
    if (tr.active_beam) {
        throw std::invalid_argument("connect a beam to a free path through a standard rail");
    }
    if (tr.free_port.has_value()) {
        const auto& bp = *tr.free_port;
        if (std::hypot(bp.position.x - tr.x, bp.position.y - tr.h, bp.position.z - tr.z) > kFreeformEps) {
            throw std::invalid_argument("freeform port position gap");
        }
        if (std::hypot(bp.heading.x - tr.d.x, bp.heading.y - tr.d.y) > kFreeformEps) {
            throw std::invalid_argument("freeform port heading mismatch");
        }
        if (bp.smooth && std::abs(bp.slope - entry_slope) > kFreeformEps) {
            throw std::invalid_argument("freeform endpoint slope mismatch with next piece");
        }
        if (bp.section.kind != target_kind) {
            if (bp.section.kind == "floor" && !bp.section.is_standard_floor()) {
                throw std::invalid_argument("rail/floor transition requires a standard floor port");
            }
            if (bp.section.kind == "rail" && !bp.section.is_standard_rail()) {
                throw std::invalid_argument("rail/floor transition requires a standard rail port");
            }
            if (target_kind == "floor") {
                if (std::abs(entry_bank) > kFreeformEps ||
                    std::abs(entry_width - btk::kit::kFloorNarrow) > kFreeformEps ||
                    std::abs(entry_depth - btk::kit::kFloorWall) > kFreeformEps ||
                    !profiles_match(entry_profile, btk::kit::v_section())) {
                    throw std::invalid_argument("rail->floor transition requires standard floor entry");
                }
            } else {
                if (std::abs(entry_bank) > kFreeformEps ||
                    std::abs(entry_gauge - btk::kit::kRailGauge) > kFreeformEps ||
                    std::abs(entry_radius - btk::kit::kRailTube) > kFreeformEps) {
                    throw std::invalid_argument("floor->rail transition requires standard rail entry");
                }
            }
        } else if (target_kind == "floor") {
            if (std::abs(bp.section.bank - entry_bank) > kFreeformEps ||
                std::abs(bp.section.width - entry_width) > kFreeformEps ||
                std::abs(bp.section.depth - entry_depth) > kFreeformEps ||
                !profiles_match(bp.section.profile, entry_profile)) {
                throw std::invalid_argument("mismatched floor port section/width/bank/depth");
            }
        } else {
            if (std::abs(bp.section.bank - entry_bank) > kFreeformEps ||
                std::abs(bp.section.gauge - entry_gauge) > kFreeformEps ||
                std::abs(bp.section.radius - entry_radius) > kFreeformEps) {
                throw std::invalid_argument("mismatched rail port bank/gauge/radius");
            }
        }
    } else if (!tr.active_run.has_value()) {
        const bool valid_floor =
            (tr.floor == FloorKind::Road || tr.floor == FloorKind::Turn ||
             tr.floor == FloorKind::Area || tr.floor == FloorKind::Module ||
             tr.floor == FloorKind::Trafo || (allow_wide && tr.floor == FloorKind::Wide));
        const bool valid_width = allow_wide
            ? (std::abs(tr.width - entry_width) <= kFreeformEps)
            : (std::abs(tr.width - btk::kit::kFloorNarrow) <= kFreeformEps);
        if (!valid_floor || !valid_width) {
            throw std::invalid_argument(
                allow_wide
                    ? "floor_polygon entry width/surface must match incoming track"
                    : "a free piece leaves a narrow road or a matching free port");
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
        } else if (tr.free_port.has_value() && tr.free_port->section.kind == "rail") {
            cap_entry = true;
        }
    } else if (target_kind == "rail") {
        if (!tr.free_port.has_value() && !tr.active_run.has_value()) {
            dock_grid_edge(sec.grids[tr.grid_idx], tr.x, tr.z, snap_cardinal(tr.d));
        }
    }
    return cap_entry;
}

std::map<double, int> parse_stops(yyjson_val* spec) {
    std::map<double, int> out;
    yyjson_val* sv = yyjson_obj_get(spec, "stops");
    if (!sv || yyjson_is_null(sv)) return out;
    if (!yyjson_is_arr(sv)) {
        throw std::invalid_argument("path stops must be an array of [distance_fraction, frames]");
    }
    std::size_t i = 0, m = 0;
    yyjson_val* v = nullptr;
    yyjson_arr_foreach(sv, i, m, v) {
        if (!yyjson_is_arr(v) || yyjson_arr_size(v) != 2) {
            throw std::invalid_argument("path stops need [distance fraction, frames]");
        }
        yyjson_val* fv = yyjson_arr_get(v, 0);
        yyjson_val* frv = yyjson_arr_get(v, 1);
        if (!yyjson_is_num(fv) || yyjson_is_bool(fv)) {
            throw std::invalid_argument("stop fraction must be a finite number in (0, 1]");
        }
        const double fraction = yyjson_get_num(fv);
        if (!std::isfinite(fraction) || fraction <= 0.0 || fraction > 1.0) {
            throw std::invalid_argument("stop fraction must be in (0, 1]");
        }
        if (!yyjson_is_int(frv) || yyjson_is_bool(frv)) {
            throw std::invalid_argument("stop frames must be an integer in 1..10000");
        }
        const int64_t frames = yyjson_get_sint(frv);
        if (frames < 1 || frames > 10000) {
            throw std::invalid_argument("stop frames must be an integer in 1..10000");
        }
        for (const auto& [existing_f, _] : out) {
            if (std::abs(existing_f - fraction) <= 1e-12) {
                throw std::invalid_argument("duplicate path stop fraction");
            }
        }
        out.emplace(fraction, static_cast<int>(frames));
    }
    return out;
}

void record_path_waypoints(
    RouteLayout& layout,
    const std::vector<btk::core::PathSample>& samples,
    const std::vector<btk::kit::Ring>& rings,
    double h0,
    const std::map<double, int>& stops,
    bool is_beam) {
    if (samples.size() < 2 || rings.size() != samples.size()) return;
    const double total = samples.back().distance;
    const double cos10 = std::cos(10.0 * kPi / 180.0);
    std::size_t prev_idx = 0;
    for (std::size_t i = 1; i < samples.size(); ++i) {
        const auto& sample = samples[i];
        const auto& ring = rings[i];
        const auto& previous = samples[prev_idx];
        const double dot = previous.dx * sample.dx + previous.dz * sample.dz;
        const double u = (total > 1e-12) ? (sample.distance / total) : sample.u;
        int hold = 0;
        for (const auto& [t, frames] : stops) {
            if (std::abs(u - t) < 1e-10) {
                hold = frames;
                break;
            }
        }
        if (hold > 0 ||
            (sample.distance - previous.distance) >= 3.0 ||
            dot < cos10 ||
            (i + 1 == samples.size())) {
            const double wy = h0 + sample.up;
            if (hold > 0) {
                record_point(layout, ring.x, wy, ring.z, std::nullopt, hold);
            } else if (is_beam) {
                record_point(layout, ring.x, wy, ring.z, std::nullopt, std::string("precision"));
            } else {
                record_point(layout, ring.x, wy, ring.z);
            }
            prev_idx = i;
        }
    }
}

void check_rail_bend_fold(const std::vector<btk::kit::Ring>& rings) {
    for (std::size_t i = 0; i + 1 < rings.size(); ++i) {
        const auto& a = rings[i];
        const auto& b = rings[i + 1];
        const double dx = b.x - a.x;
        const double dz = b.z - a.z;
        if (dx * dx + dz * dz <= 1e-12) continue;
        const auto a_right = a.axes().first;
        const auto b_right = b.axes().first;
        for (double sign : {-1.0, 1.0}) {
            const double ax = a.x + sign * a_right.x * (a.gauge * 0.5 + a.radius);
            const double az = a.z + sign * a_right.z * (a.gauge * 0.5 + a.radius);
            const double bx = b.x + sign * b_right.x * (b.gauge * 0.5 + b.radius);
            const double bz = b.z + sign * b_right.z * (b.gauge * 0.5 + b.radius);
            if ((bx - ax) * dx + (bz - az) * dz <= 1e-9) {
                throw std::invalid_argument("rail folds inside a bend; reduce gauge or increase the turn radius");
            }
        }
    }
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
    double distance) {
    const bool leaving = !is_entry;
    const auto v_prof = tilted_profile(btk::kit::v_section(), width, cross_slope);
    const auto f_prof = tilted_profile(btk::kit::flat_section(), width, cross_slope);
    const double seg_len = 2.5;
    const double run = seg_len * std::hypot(1.0, along_slope);

    const auto mid_pt = at_local(outer_pt.x, outer_pt.z, d_into_platform, 2.5);
    const auto end_pt = at_local(outer_pt.x, outer_pt.z, d_into_platform, 5.0);

    const btk::kit::Ring a{
        outer_pt.x, outer_pt.y + (leaving ? btk::kit::kFloorRise : 0.0), outer_pt.z,
        d_into_platform.x, d_into_platform.y, 0.0, btk::kit::kRailGauge, btk::kit::kRailTube};
    const btk::kit::Ring b{
        mid_pt.first, outer_pt.y + 2.5 * along_slope, mid_pt.second,
        d_into_platform.x, d_into_platform.y, 0.0, btk::kit::kRailGauge, btk::kit::kRailTube};
    const btk::kit::Ring c{
        end_pt.first, outer_pt.y + 5.0 * along_slope + (leaving ? 0.0 : btk::kit::kFloorRise), end_pt.second,
        d_into_platform.x, d_into_platform.y, 0.0, btk::kit::kRailGauge, btk::kit::kRailTube};

    double va0 = 0.0, vb0 = 1.0, va1 = 0.0, vb1 = run / 5.0;
    if (!leaving) {
        va0 = distance / 5.0;
        vb0 = (distance + run) / 5.0;
        va1 = 0.0;
        vb1 = 1.0;
    }
    if (std::abs(cross_slope) > 1e-9) {
        va0 = distance / 5.0;
        vb0 = (distance + run) / 5.0;
        va1 = (distance + run) / 5.0;
        vb1 = (distance + 2.0 * run) / 5.0;
    }

    if (leaving) {
        btk::kit::add_sweep(mesh, a, b, width, width, f_prof, v_prof, va0, vb0, depth);
        btk::kit::add_sweep(mesh, b, c, width, width, v_prof, v_prof, va1, vb1, depth);
    } else {
        btk::kit::add_sweep(mesh, a, b, width, width, v_prof, v_prof, va0, vb0, depth);
        btk::kit::add_sweep(mesh, b, c, width, width, v_prof, f_prof, va1, vb1, depth);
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

    const auto stops = parse_stops(spec);
    std::vector<double> stations;
    stations.reserve(stops.size() + 8);
    for (const auto& [u, _] : stops) stations.push_back(u);
    for (double u : widths.station_us()) stations.push_back(u);
    for (double u : depths.station_us()) stations.push_back(u);
    for (double u : banks.station_us()) stations.push_back(u);

    const auto samples = btk::core::sample_path(yyjson_obj_get(spec, "segments"), step, tol, stations,
                                                yyjson_obj_get(spec, "elevation"));
    validate_freeform_port_continuity(
        tr, "floor", samples.front().slope,
        banks.start(), widths.start(), depths.start(), start_prof,
        btk::kit::kRailGauge, btk::kit::kRailTube);

    const bool cap_entry = open_freeform_entry(sec, tr, "floor");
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
        const double dx = rings[i + 1].x - rings[i].x;
        const double dz = rings[i + 1].z - rings[i].z;
        if (dx * dx + dz * dz > 1e-12) {
            const auto aa = btk::kit::section_points(rings[i], wa, pa);
            const auto bb = btk::kit::section_points(rings[i + 1], wb, pb);
            if (aa.size() == bb.size()) {
                for (std::size_t pi = 0; pi < aa.size(); ++pi) {
                    if ((bb[pi].x - aa[pi].x) * dx + (bb[pi].z - aa[pi].z) * dz <= 1e-9) {
                        throw std::invalid_argument(
                            "floor folds inside a bend; reduce width or increase the turn radius");
                    }
                }
            }
        }
        btk::kit::add_sweep(
            sec.extras_mesh, rings[i], rings[i + 1],
            wa, wb, pa, pb,
            (uv_start + samples[i].distance) / btk::kit::kFloorRepeat,
            (uv_start + samples[i + 1].distance) / btk::kit::kFloorRepeat,
            da, cap_entry && (i == 0), false, db);
    }

    const auto const_zero = btk::core::StationSeries::constant(0.0);
    place_freeform_elements(
        layout, sec_idx, elems, samples, rings, widths, const_zero, banks,
        start_prof, end_prof, false, false);
    record_path_waypoints(layout, samples, rings, h0, stops, false);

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
    const double step = btk::core::json_num(spec, "step").value_or(2.0);
    const double tol = btk::core::json_num(spec, "tolerance").value_or(0.025);
    const double default_g = (tr.free_port && tr.free_port->section.kind == "rail")
        ? tr.free_port->section.gauge : btk::kit::kRailGauge;
    const double default_r = (tr.free_port && tr.free_port->section.kind == "rail")
        ? tr.free_port->section.radius : btk::kit::kRailTube;
    const double default_b = (tr.free_port && tr.free_port->section.kind == "rail")
        ? tr.free_port->section.bank : 0.0;
    const auto gauges = btk::core::StationSeries::parse(yyjson_obj_get(spec, "gauge"), default_g);
    const auto radii = btk::core::StationSeries::parse(yyjson_obj_get(spec, "radius"), default_r);
    const auto banks = btk::core::StationSeries::parse(yyjson_obj_get(spec, "bank"), default_b);

    const auto stops = parse_stops(spec);
    std::vector<double> stations;
    stations.reserve(stops.size() + 8);
    for (const auto& [u, _] : stops) stations.push_back(u);
    for (double u : gauges.station_us()) stations.push_back(u);
    for (double u : radii.station_us()) stations.push_back(u);
    for (double u : banks.station_us()) stations.push_back(u);

    const auto samples = btk::core::sample_path(yyjson_obj_get(spec, "segments"), step, tol, stations,
                                                yyjson_obj_get(spec, "elevation"));
    validate_freeform_port_continuity(
        tr, "rail", samples.front().slope,
        banks.start(), btk::kit::kFloorNarrow, btk::kit::kFloorWall, btk::kit::v_section(),
        gauges.start(), radii.start());

    open_freeform_entry(sec, tr, "rail");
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
    check_rail_bend_fold(rings);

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
        if (spacing < 8.0 - 1e-6 || spacing > 100.0 + 1e-6 || depth < 1.0 - 1e-6 || depth > 8.0 + 1e-6) {
            throw std::invalid_argument("rib spacing must be in 8..100 and depth in 1..8");
        }
        btk::kit::add_rail_ribs(sec.decoration_mesh, rings, spacing, depth, keel);
    }

    place_freeform_elements(
        layout, sec_idx, elems, samples, rings, gauges, radii, banks,
        btk::kit::v_section(), btk::kit::v_section(), true, false);
    record_path_waypoints(layout, samples, rings, h0, stops, false);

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
}

void lay_beam_path_spec(
    RouteLayout& layout,
    int sec_idx,
    SectorData& sec,
    yyjson_val* spec,
    yyjson_val* elems,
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

    const auto stops = parse_stops(spec);
    std::vector<double> stations;
    stations.reserve(stops.size() + 8);
    for (const auto& [u, _] : stops) stations.push_back(u);
    for (double u : radii.station_us()) stations.push_back(u);
    for (double u : banks.station_us()) stations.push_back(u);
    const auto samples = btk::core::sample_path(yyjson_obj_get(spec, "segments"), step, tol, stations,
                                                yyjson_obj_get(spec, "elevation"));

    const double x0 = tr.x, z0 = tr.z, h0 = tr.h;
    const auto d0 = snap_cardinal(tr.d);
    std::vector<btk::kit::Ring> rings;
    rings.reserve(samples.size());
    for (std::size_t i = 0; i < samples.size(); ++i) {
        const auto& s = samples[i];
        const auto [wx, wz] = at_local(x0, z0, d0, s.fwd, s.right);
        const auto wd = dir_world(d0, s.dx, s.dz);
        rings.push_back(btk::kit::Ring{
            wx, h0 + btk::kit::kRailAboveV + s.up, wz,
            wd.x, wd.y, banks.at(s.u), 0.0, radii.at(s.u)});
    }
    check_rail_bend_fold(rings);
    for (std::size_t i = 1; i < rings.size(); ++i) {
        tr.active_run->push_back(rings[i]);
    }

    const auto const_zero = btk::core::StationSeries::constant(0.0);
    place_freeform_elements(
        layout, sec_idx, elems, samples, rings, const_zero, radii, banks,
        btk::kit::v_section(), btk::kit::v_section(), true, true);
    record_path_waypoints(layout, samples, rings, h0, stops, true);

    const auto& last_s = samples.back();
    const auto [nx, nz] = at_local(x0, z0, d0, last_s.fwd, last_s.right);
    tr.x = nx; tr.z = nz; tr.h = h0 + last_s.up;
    tr.d = snap_cardinal(dir_world(d0, last_s.dx, last_s.dz));
    tr.floor = FloorKind::Beam;
    tr.free_port.reset();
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

    if (auto* elevation = yyjson_obj_get(spec, "elevation")) {
        if (yyjson_obj_get(spec, "endpoint"))
            throw std::invalid_argument("endpoint connector already specifies its grade");
        yyjson_mut_obj_add_val(jdoc.get(), path_spec, "elevation", yyjson_val_mut_copy(jdoc.get(), elevation));
    }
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
            auto add_tr2 = [&](const char* key, double from_v) {
                if (auto tv = btk::core::json_num(to_v, key); tv.has_value()) {
                    yyjson_mut_val* arr = yyjson_mut_arr(j2.get());
                    yyjson_mut_val* k0 = yyjson_mut_arr(j2.get());
                    yyjson_mut_arr_add_real(j2.get(), k0, 0.0);
                    yyjson_mut_arr_add_real(j2.get(), k0, from_v);
                    yyjson_mut_val* k1 = yyjson_mut_arr(j2.get());
                    yyjson_mut_arr_add_real(j2.get(), k1, 1.0);
                    yyjson_mut_arr_add_real(j2.get(), k1, *tv);
                    yyjson_mut_arr_append(arr, k0);
                    yyjson_mut_arr_append(arr, k1);
                    yyjson_mut_obj_add_val(j2.get(), f2, key, arr);
                }
            };
            add_tr2("width", btk::kit::kFloorNarrow);
            add_tr2("depth", btk::kit::kFloorWall);
            add_tr2("bank", 0.0);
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

    double outline_signed_area = 0.0;
    for (std::size_t oi = 0; oi < outline.size(); ++oi) {
        const auto a = outline[oi];
        const auto b = outline[(oi + 1) % outline.size()];
        outline_signed_area += a.x * b.y - b.x * a.y;
    }
    const double outline_sign = (outline_signed_area > 0.0) ? 1.0 : -1.0;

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
        ep.out = {outline_sign * ey / elen, -outline_sign * ex / elen};
        const double half_t = (ep.width * 0.5) / elen;
        ep.t0 = std::clamp(ep.at - half_t, 0.0, 1.0);
        ep.t1 = std::clamp(ep.at + half_t, 0.0, 1.0);
        return ep;
    };

    const auto entry_p = parse_port(yyjson_obj_get(spec, "entry"));
    const auto exit_p = parse_port(yyjson_obj_get(spec, "exit"));
    if (entry_p.edge == exit_p.edge) {
        throw std::invalid_argument("floor_polygon entry and exit must use different edges");
    }
    if (std::hypot(entry_p.mid.x, entry_p.mid.y) > 1e-4 ||
        std::hypot(entry_p.out.x + 1.0, entry_p.out.y) > 1e-4) {
        throw std::invalid_argument("floor_polygon entry must be centred at [0,0], facing backward");
    }
    validate_freeform_port_continuity(
        tr, "floor", grad_f,
        0.0, entry_p.width, depth, tilted_profile(btk::kit::v_section(), entry_p.width, grad_r),
        btk::kit::kRailGauge, btk::kit::kRailTube, /*allow_wide=*/true);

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
            if (openings.contains(ep.edge)) {
                throw std::invalid_argument("floor_polygon ports currently require distinct outline edges");
            }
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
        grad_f, grad_r, true, tr.free_port ? tr.free_port->distance : 0.0);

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
        const auto out_d = dir_world(d0, outline_sign * ey / elen, -outline_sign * ex / elen);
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
    // Hole walls (always point INTO the hole interior regardless of CW/CCW hole winding)
    for (const auto& hole : holes) {
        double hole_signed_area = 0.0;
        for (std::size_t hi = 0; hi < hole.size(); ++hi) {
            const auto a = hole[hi];
            const auto b = hole[(hi + 1) % hole.size()];
            hole_signed_area += a.x * b.y - b.x * a.y;
        }
        const double winding = (hole_signed_area > 0.0) ? 1.0 : -1.0;
        for (std::size_t hi = 0; hi < hole.size(); ++hi) {
            const auto a = hole[hi];
            const auto b = hole[(hi + 1) % hole.size()];
            const double ex = b.x - a.x, ey = b.y - a.y;
            const double elen = std::hypot(ex, ey);
            const auto out_d = dir_world(d0, -winding * (ey / elen), winding * (ex / elen));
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
        lay_beam_path_spec(layout, sec_idx, sec, yyjson_obj_get(piece, "beam_path"), elems, tr);
    } else if (kind == "connector") {
        lay_connector_spec(layout, sec_idx, sec, yyjson_obj_get(piece, "connector"), elems, tr);
    } else if (kind == "floor_polygon") {
        lay_floor_polygon_spec(layout, sec_idx, sec, piece, tr, defs);
    } else {
        throw std::invalid_argument("unknown freeform piece kind: " + std::string(kind));
    }
}

} // namespace btk::route::detail
