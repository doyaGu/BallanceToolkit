#include "scene_tracks.hpp"

#include "btk/core/obj.hpp"
#include "btk/core/path.hpp"
#include "btk/kit/rails.hpp"
#include "btk/kit/shapes.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <numbers>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace btk::route::detail {
namespace {

using core::Vec3d;
using core::StationSeries;
using kit::Ring;

struct Station {
    Ring ring;
    double length, slope, width, depth;
};

struct Track {
    std::string kind;
    std::vector<Station> cuts;
    kit::SectionProfile section;
    kit::Polygon2D outline;
    std::string material;
    bool cap_start = true, cap_end = true;
};

double number(yyjson_val* obj, const char* key, double fallback) {
    auto* v = yyjson_obj_get(obj, key);
    if (!v) return fallback;
    if (!yyjson_is_num(v) || !std::isfinite(yyjson_get_num(v)))
        throw std::invalid_argument(std::string(key) + " must be numeric");
    return yyjson_get_num(v);
}

double coord(yyjson_val* point, int index, std::size_t size) {
    auto* v = yyjson_arr_get(point, index);
    if (yyjson_arr_size(point) != size || !yyjson_is_num(v) || !std::isfinite(yyjson_get_num(v)))
        throw std::invalid_argument("expected a numeric point with " + std::to_string(size) + " coordinates");
    return yyjson_get_num(v);
}

Vec3d centre(const Ring& r) { return {r.x, r.y, r.z}; }

void check_span(Vec3d p, Vec3d q, const Ring& a, const Ring& b) {
    const auto delta = v_sub(q, p);
    if (v_dot(delta, {a.dx + b.dx, 0, a.dz + b.dz}) <= 1e-8)
        throw std::invalid_argument("sweep folds back on itself; increase bend radius or reduce width");
}

Track read_sweep(yyjson_val* spec) {
    Track track;
    track.kind = core::json_str(spec, "kind").value_or("");
    const bool loft = track.kind == "loft", floor = track.kind == "floor";
    if (!loft && !floor && track.kind != "rail" && track.kind != "beam")
        throw std::invalid_argument("sweep kind must be loft, floor, rail or beam");
    std::set<std::string_view> keys{"kind","origin","yaw","segments","step","tolerance","bank"};
    if (loft) keys.insert({"section","scale_x","scale_y","material"});
    if (floor) keys.insert({"section","width","depth"});
    if (track.kind == "rail") keys.insert({"gauge","radius"});
    if (track.kind == "beam") keys.insert("radius");
    std::size_t field, count;
    yyjson_val *key, *value;
    yyjson_obj_foreach(spec, field, count, key, value) {
        std::string name(yyjson_get_str(key), yyjson_get_len(key));
        if (!keys.erase(name) || yyjson_is_null(value))
            throw std::invalid_argument("invalid or duplicate " + track.kind + " sweep field: " + name);
    }
    auto* profile = yyjson_obj_get(spec, "section");
    if (loft) {
        if (auto* m = yyjson_obj_get(spec, "material"); m && !yyjson_is_str(m))
            throw std::invalid_argument("expected loft material name");
        track.material = core::json_str(spec, "material").value_or("Floor_Side");
        if (track.material.empty() || track.material.find_first_of("\r\n\0", 0, 3) != std::string::npos)
            throw std::invalid_argument("invalid loft material");
        std::size_t i, n;
        yyjson_val* p;
        yyjson_arr_foreach(profile, i, n, p)
            track.outline.push_back({coord(p, 0, 2), coord(p, 1, 2)});
        kit::validate_polygon(track.outline);
    } else if (floor) {
        if (yyjson_is_arr(profile)) {
            std::size_t i, n;
            yyjson_val* p;
            yyjson_arr_foreach(profile, i, n, p)
                track.section.emplace_back(coord(p, 0, 2), coord(p, 1, 2));
            track.section = kit::validate_section_points(track.section);
        } else {
            if (profile && !yyjson_is_str(profile)) throw std::invalid_argument("invalid floor section");
            track.section = kit::section_by_name(core::json_str(spec, "section").value_or("flat"));
        }
    }

    Vec3d origin{};
    if (auto* p = yyjson_obj_get(spec, "origin")) origin = {coord(p, 0, 3), coord(p, 1, 3), coord(p, 2, 3)};
    const double yaw = number(spec, "yaw", 0) * std::numbers::pi / 180;
    const double dx = std::cos(yaw), dz = -std::sin(yaw);
    std::vector<double> knots;
    auto series = [&](const char* key, double value) {
        auto s = StationSeries::parse(yyjson_obj_get(spec, key), value);
        for (const auto& [u, _] : s.knots) knots.push_back(u);
        return s;
    };
    const auto bank = series("bank", 0);
    const auto width = series(loft ? "scale_x" : "width", loft ? 1 : kit::kFloorNarrow);
    const auto depth = series(loft ? "scale_y" : "depth", loft ? 1 : kit::kFloorWall);
    const auto gauge = series("gauge", kit::kRailGauge);
    const auto radius = series("radius", kit::kRailTube);
    const auto samples = core::sample_path(yyjson_obj_get(spec, "segments"), number(spec, "step", 2),
                                           number(spec, "tolerance", 0.025), knots);
    const auto edges = std::max(track.outline.size(), track.section.size());
    if (edges > 512 || edges * samples.size() > core::kMaxMeshVertices)
        throw std::invalid_argument("too many sweep samples or section points");
    for (const auto& s : samples) {
        Ring r{origin.x + dx * s.fwd + dz * s.right, origin.y + s.up,
               origin.z + dz * s.fwd - dx * s.right, dx * s.dx + dz * s.dz,
               dz * s.dx - dx * s.dz, bank.at(s.u), gauge.at(s.u), radius.at(s.u)};
        const auto w = width.at(s.u), d = depth.at(s.u);
        if (w < 0.001 || d < 0.001 || r.radius < 0.001 || (track.kind == "rail" && r.gauge <= 2*r.radius))
            throw std::invalid_argument("invalid sweep dimensions or intersecting rails");
        track.cuts.push_back({r, s.distance, s.slope, w, d});
    }
    return track;
}

// Sweep a closed, possibly concave polygon in the banked right/up plane.
void loft(core::MeshBuilder& mesh, const Track& track) {
    const auto& shape = track.outline;
    const auto caps = kit::triangulate_polygon(shape);
    double area = 0;
    std::vector<double> perimeter{0};
    for (std::size_t i = 0; i < shape.size(); ++i) {
        const auto a = shape[i], b = shape[(i+1) % shape.size()];
        area += a.x*b.y - a.y*b.x;
        perimeter.push_back(perimeter.back() + std::hypot(b.x-a.x, b.y-a.y));
    }
    std::vector<Vec3d> prev;
    for (std::size_t k = 0; k < track.cuts.size(); ++k) {
        const auto& s = track.cuts[k];
        const auto& r = s.ring;
        const auto [right, up] = r.axes();
        std::vector<Vec3d> row;
        for (auto p : shape)
            row.push_back(v_add(centre(r), v_add(v_scale(right, p.x*s.width), v_scale(up, p.y*s.depth))));
        if (k) {
            const auto& last = track.cuts[k-1];
            for (std::size_t i = 0; i < row.size(); ++i) {
                check_span(prev[i], row[i], last.ring, r);
                const auto j = (i+1) % row.size();
                const auto edge = v_sub(row[j], row[i]);
                const auto out = v_scale(v_cross(edge, {r.dx, 0, r.dz}), area > 0 ? 1 : -1);
                const double u = perimeter[i]/5, w = perimeter[i+1]/5;
                const double a = last.length/5, b = s.length/5;
                mesh.add_quad(track.material, out, {prev[i], {u,a}, {}}, {prev[j], {w,a}, {}},
                              {row[j], {w,b}, {}}, {row[i], {u,b}, {}});
            }
        }
        if ((k == 0 && track.cap_start) || (k+1 == track.cuts.size() && track.cap_end)) {
            auto corner = [&](std::size_t i) -> core::MeshCorner {
                return {row[i], {shape[i].x*s.width/5, shape[i].y*s.depth/5}, {}};
            };
            for (const auto& [a,b,c] : caps)
                mesh.add_triangle(track.material, core::v_scale({r.dx,0,r.dz}, k ? 1 : -1),
                                  corner(a), corner(b), corner(c));
        }
        prev = std::move(row);
    }
}

core::MeshBuilder render(const Track& track) {
    core::MeshBuilder mesh;
    if (track.kind == "loft") {
        loft(mesh, track);
    } else if (track.kind == "floor") {
        for (std::size_t k = 1; k < track.cuts.size(); ++k) {
            const auto& a = track.cuts[k-1];
            const auto& b = track.cuts[k];
            const auto p = kit::section_points(a.ring, a.width, track.section);
            const auto q = kit::section_points(b.ring, b.width, track.section);
            for (std::size_t j = 0; j < p.size(); ++j) check_span(p[j], q[j], a.ring, b.ring);
            kit::add_sweep(mesh, a.ring, b.ring, a.width, b.width, track.section, track.section,
                           a.length/5, b.length/5, a.depth, k == 1 && track.cap_start,
                           k+1 == track.cuts.size() && track.cap_end, b.depth);
        }
    } else {
        kit::Rails rails;
        auto& run = rails.runs.emplace_back();
        run.is_beam = track.kind == "beam";
        for (const auto& cut : track.cuts) {
            auto side = [&](const Ring& r, double sign) {
                return v_add(centre(r), v_scale(r.axes().first, sign*(r.radius + (run.is_beam ? 0 : r.gauge/2))));
            };
            if (!run.rings.empty()) {
                const auto& prev = run.rings.back();
                for (double sign : {-1.,1.})
                    check_span(side(prev, sign), side(cut.ring, sign), prev, cut.ring);
            }
            run.rings.push_back(cut.ring);
        }
        mesh = rails.build_mesh();
    }
    if (!mesh.face_count() || mesh.vertex_count() > core::kMaxMeshVertices)
        throw std::invalid_argument("empty or oversized sweep; split the path into pieces");
    return mesh;
}

} // namespace

void build_scene_tracks(yyjson_val* meshes, const std::filesystem::path& stage) {
    std::size_t i, n;
    yyjson_val *key, *spec;
    yyjson_obj_foreach(meshes, i, n, key, spec) {
        auto* sweep = yyjson_obj_get(spec, "sweep");
        if (!sweep) continue;
        const std::string name(yyjson_get_str(key), yyjson_get_len(key));
        if (yyjson_obj_size(spec) != 1) throw std::invalid_argument(name + ": expected only sweep");
        try {
            render(read_sweep(sweep)).write_obj(stage / name);
        } catch (const std::exception& e) {
            throw std::invalid_argument("meshes." + name + ": " + e.what());
        }
    }
}

} // namespace btk::route::detail
