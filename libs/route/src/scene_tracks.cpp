#include "scene_tracks.hpp"
#include "scene_deck.hpp"
#include "scene_transaction.hpp"
#include <fstream>

#include "btk/core/obj.hpp"
#include "btk/core/gltf.hpp"
#include "btk/core/path.hpp"
#include "btk/game/ballistics.hpp"
#include "btk/kit/rails.hpp"
#include "btk/kit/shapes.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <numbers>
#include <set>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

namespace btk::route::detail {
namespace {

using core::Vec3d;
using core::StationSeries;
using kit::Ring;

struct Station {
    Ring ring;
    double length, slope, width, depth;
    bool gap_before = false;
    kit::SectionProfile section;
};

struct Track {
    std::string kind;
    std::vector<Station> cuts;
    kit::SectionProfile section;
    kit::Polygon2D outline;
    std::string material;
    double offset = 0, repeat_scale = 1;
    bool cap_start = true, cap_end = true;
    bool auto_paving = false;
    bool smooth = false;
    double paving_columns = 0;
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

kit::Polygon2D polygon(yyjson_val* points) {
    kit::Polygon2D result;
    std::size_t i, n;
    yyjson_val* v;
    yyjson_arr_foreach(points, i, n, v) result.push_back({coord(v, 0, 2), coord(v, 1, 2)});
    return kit::validate_polygon(result);
}

kit::Polygon2D opening(yyjson_val* spec, double tolerance) {
    if (yyjson_obj_size(spec) != 1) throw std::invalid_argument("expected one opening contour");
    if (auto* poly = yyjson_obj_get(spec, "polygon")) return polygon(poly);
    auto* ellipse = yyjson_obj_get(spec, "ellipse");
    auto* v = ellipse ? ellipse : yyjson_obj_get(spec, "rounded_rect");
    const auto n = ellipse ? 4 : 5;
    const double x = coord(v, 0, n), z = coord(v, 1, n);
    const double rx = coord(v, 2, n) / (ellipse ? 1 : 2), rz = coord(v, 3, n) / (ellipse ? 1 : 2);
    const double r = ellipse ? std::max(rx, rz) : coord(v, 4, n);
    if (std::min(rx, rz) <= 0 || r <= 0 || (!ellipse && r > std::min(rx, rz)))
        throw std::invalid_argument("invalid opening dimensions");
    const double step = 2 * std::acos(std::clamp(1 - tolerance / r, 0., 1.));
    if (step < std::numbers::pi / 248) throw std::invalid_argument("opening exceeds contour budget");
    const int cuts = std::max(3, static_cast<int>(std::ceil(std::numbers::pi / (2 * step))));
    kit::Polygon2D points;
    for (int quadrant = 0; quadrant < 4; ++quadrant) {
        const double cx = ellipse ? x : x + (quadrant == 0 || quadrant == 3 ? rx - r : r - rx);
        const double cz = ellipse ? z : z + (quadrant < 2 ? rz - r : r - rz);
        for (int j = 0; j <= cuts; ++j) {
            const double angle = (quadrant + double(j) / cuts) * std::numbers::pi / 2;
            core::Vec2d p{cx + (ellipse ? rx : r) * std::cos(angle), cz + (ellipse ? rz : r) * std::sin(angle)};
            if (std::abs(p.x - cx) < 1e-10) p.x = cx;
            if (std::abs(p.y - cz) < 1e-10) p.y = cz;
            auto near = [&](core::Vec2d a) { return std::hypot(a.x - p.x, a.y - p.y) < 1e-8; };
            if (points.empty() || (!near(points.back()) && !near(points.front()))) points.push_back(p);
        }
    }
    return kit::validate_polygon(points);
}

void read_openings(Deck& deck, yyjson_val* spec) {
    auto* holes = yyjson_obj_get(spec, "openings");
    if (!holes) return;
    if (!yyjson_is_arr(holes) || yyjson_arr_size(holes) > 32)
        throw std::invalid_argument("expected at most 32 deck openings");
    std::size_t i, n, total = 0;
    yyjson_val* v;
    yyjson_arr_foreach(holes, i, n, v) {
        deck.openings.push_back(opening(v, deck.tolerance));
        total += deck.openings.back().size();
        if (total > 512) throw std::invalid_argument("excessive opening complexity");
    }
}

void read_surface(Deck& deck, yyjson_val* spec) {
    auto* surf = yyjson_obj_get(spec, "surface");
    if (!surf) return;
    if (!yyjson_is_obj(surf)) throw std::invalid_argument("platform surface must be an object");
    deck.surface.enabled = true;
    std::set<std::string_view> allowed{"step", "origin", "grade", "features", "points", "smoothness", "grid"};
    std::size_t idx, cnt;
    yyjson_val *k, *v;
    yyjson_obj_foreach(surf, idx, cnt, k, v) {
        if (!allowed.erase({yyjson_get_str(k), yyjson_get_len(k)}) || yyjson_is_null(v))
            throw std::invalid_argument("unknown or duplicate platform surface field");
    }
    if (yyjson_obj_get(surf, "step")) {
        deck.surface.step = number(surf, "step", 2.0);
        if (deck.surface.step < 0.25 || deck.surface.step > 20.0)
            throw std::invalid_argument("surface.step must be in [0.25, 20]");
    }
    if (yyjson_obj_get(surf, "smoothness")) {
        deck.surface.smoothness = number(surf, "smoothness", 0.0);
        if (deck.surface.smoothness < 0.0 || deck.surface.smoothness > 1e6)
            throw std::invalid_argument("surface.smoothness must be in [0, 1e6]");
    }
    if (auto* orig = yyjson_obj_get(surf, "origin"))
        deck.surface.origin = {coord(orig, 0, 2), coord(orig, 1, 2)};
    if (auto* gr = yyjson_obj_get(surf, "grade"))
        deck.surface.grade = {coord(gr, 0, 2), coord(gr, 1, 2)};
    if (auto* pts = yyjson_obj_get(surf, "points")) {
        if (!yyjson_is_arr(pts) || yyjson_arr_size(pts) < 1 || yyjson_arr_size(pts) > 64)
            throw std::invalid_argument("surface.points must list 1 to 64 [x, z, y] control points");
        std::size_t pi, pn;
        yyjson_val* pv;
        yyjson_arr_foreach(pts, pi, pn, pv) {
            deck.surface.points.push_back({coord(pv, 0, 3), coord(pv, 2, 3), coord(pv, 1, 3)});
        }
    }
    if (auto* grid = yyjson_obj_get(surf, "grid")) {
        if (!yyjson_is_obj(grid)) throw std::invalid_argument("surface.grid must be an object");
        std::set<std::string_view> gkeys{"min", "max", "heights"};
        yyjson_obj_foreach(grid, idx, cnt, k, v) {
            if (!gkeys.erase({yyjson_get_str(k), yyjson_get_len(k)}) || yyjson_is_null(v))
                throw std::invalid_argument("surface.grid has unknown or duplicate field");
        }
        auto* gmin = yyjson_obj_get(grid, "min");
        auto* gmax = yyjson_obj_get(grid, "max");
        auto* heights = yyjson_obj_get(grid, "heights");
        if (!gmin || !gmax || !heights || !yyjson_is_arr(heights))
            throw std::invalid_argument("surface.grid requires min, max and heights matrix");
        deck.surface.grid.min = {coord(gmin, 0, 2), coord(gmin, 1, 2)};
        deck.surface.grid.max = {coord(gmax, 0, 2), coord(gmax, 1, 2)};
        if (deck.surface.grid.max.x <= deck.surface.grid.min.x + 1e-4 ||
            deck.surface.grid.max.y <= deck.surface.grid.min.y + 1e-4)
            throw std::invalid_argument("surface.grid max must exceed min");
        const std::size_t rows = yyjson_arr_size(heights);
        if (rows < 2 || rows > 65)
            throw std::invalid_argument("surface.grid.heights needs 2 to 65 rows");
        std::size_t cols = 0;
        std::size_t ri, rn;
        yyjson_val* row;
        yyjson_arr_foreach(heights, ri, rn, row) {
            if (!yyjson_is_arr(row))
                throw std::invalid_argument("surface.grid.heights[" + std::to_string(ri) + "] must be an array");
            const std::size_t rc = yyjson_arr_size(row);
            if (ri == 0) {
                cols = rc;
                if (cols < 2 || cols > 65)
                    throw std::invalid_argument("surface.grid.heights needs 2 to 65 columns");
                deck.surface.grid.heights.reserve(rows * cols);
            } else if (rc != cols) {
                throw std::invalid_argument("surface.grid.heights must be rectangular");
            }
            std::size_t ci, cn;
            yyjson_val* cell;
            yyjson_arr_foreach(row, ci, cn, cell) {
                if (!yyjson_is_num(cell) || !std::isfinite(yyjson_get_num(cell)))
                    throw std::invalid_argument("surface.grid.heights entries must be finite numbers");
                deck.surface.grid.heights.push_back(yyjson_get_num(cell));
            }
        }
        deck.surface.grid.enabled = true;
        deck.surface.grid.rows = rows;
        deck.surface.grid.cols = cols;
    }
    if (auto* feats = yyjson_obj_get(surf, "features")) {
        if (!yyjson_is_arr(feats) || yyjson_arr_size(feats) > 32)
            throw std::invalid_argument("surface.features must be an array of at most 32 items");
        std::size_t fi, fn;
        yyjson_val* item;
        yyjson_arr_foreach(feats, fi, fn, item) {
            if (!yyjson_is_obj(item) || yyjson_obj_size(item) != 1)
                throw std::invalid_argument("surface.features[" + std::to_string(fi) + "] requires one feature key");
            SurfaceFeature f;
            const std::string prefix = "surface.features[" + std::to_string(fi) + "]";
            if (auto* b = yyjson_obj_get(item, "bowl")) {
                if (!yyjson_is_obj(b)) throw std::invalid_argument(prefix + ".bowl must be an object");
                std::set<std::string_view> bkeys{"center", "radius", "depth", "profile"};
                yyjson_obj_foreach(b, idx, cnt, k, v) {
                    if (!bkeys.erase({yyjson_get_str(k), yyjson_get_len(k)}) || yyjson_is_null(v))
                        throw std::invalid_argument(prefix + ".bowl has unknown or duplicate field");
                }
                auto* c = yyjson_obj_get(b, "center");
                auto* r = yyjson_obj_get(b, "radius");
                if (!c || !r || !yyjson_obj_get(b, "depth"))
                    throw std::invalid_argument(prefix + ".bowl requires center, radius and depth");
                f.kind = SurfaceFeature::Kind::Bowl;
                f.a = {coord(c, 0, 2), coord(c, 1, 2)};
                if (yyjson_is_num(r)) {
                    const double rad = yyjson_get_num(r);
                    if (!std::isfinite(rad) || rad <= 0.0)
                        throw std::invalid_argument(prefix + ".bowl.radius must be positive");
                    f.b = {rad, rad};
                } else if (yyjson_is_arr(r)) {
                    f.b = {coord(r, 0, 2), coord(r, 1, 2)};
                    if (f.b.x <= 0.0 || f.b.y <= 0.0)
                        throw std::invalid_argument(prefix + ".bowl.radius components must be positive");
                } else {
                    throw std::invalid_argument(prefix + ".bowl.radius must be a number or [rx, rz]");
                }
                f.value = number(b, "depth", 0.0);
                if (yyjson_obj_get(b, "profile")) {
                    const auto ps = core::json_str(b, "profile");
                    if (ps == "smooth") f.parabolic = false;
                    else if (ps == "parabolic") f.parabolic = true;
                    else throw std::invalid_argument(prefix + ".bowl.profile must be smooth or parabolic");
                }
            } else if (auto* t = yyjson_obj_get(item, "trough")) {
                if (!yyjson_is_obj(t)) throw std::invalid_argument(prefix + ".trough must be an object");
                std::set<std::string_view> tkeys{"from", "to", "width", "depth"};
                yyjson_obj_foreach(t, idx, cnt, k, v) {
                    if (!tkeys.erase({yyjson_get_str(k), yyjson_get_len(k)}) || yyjson_is_null(v))
                        throw std::invalid_argument(prefix + ".trough has unknown or duplicate field");
                }
                auto* from = yyjson_obj_get(t, "from");
                auto* to = yyjson_obj_get(t, "to");
                if (!from || !to || !yyjson_obj_get(t, "width") || !yyjson_obj_get(t, "depth"))
                    throw std::invalid_argument(prefix + ".trough requires from, to, width and depth");
                f.kind = SurfaceFeature::Kind::Trough;
                f.a = {coord(from, 0, 2), coord(from, 1, 2)};
                f.b = {coord(to, 0, 2), coord(to, 1, 2)};
                f.width = number(t, "width", 0.0);
                f.value = number(t, "depth", 0.0);
                if (std::hypot(f.b.x - f.a.x, f.b.y - f.a.y) <= 1e-4 || f.width <= 0.0)
                    throw std::invalid_argument(prefix + ".trough requires distinct endpoints and positive width");
            } else if (auto* rp = yyjson_obj_get(item, "ramp")) {
                if (!yyjson_is_obj(rp)) throw std::invalid_argument(prefix + ".ramp must be an object");
                std::set<std::string_view> rkeys{"from", "to", "rise"};
                yyjson_obj_foreach(rp, idx, cnt, k, v) {
                    if (!rkeys.erase({yyjson_get_str(k), yyjson_get_len(k)}) || yyjson_is_null(v))
                        throw std::invalid_argument(prefix + ".ramp has unknown or duplicate field");
                }
                auto* from = yyjson_obj_get(rp, "from");
                auto* to = yyjson_obj_get(rp, "to");
                if (!from || !to || !yyjson_obj_get(rp, "rise"))
                    throw std::invalid_argument(prefix + ".ramp requires from, to and rise");
                f.kind = SurfaceFeature::Kind::Ramp;
                f.a = {coord(from, 0, 2), coord(from, 1, 2)};
                f.b = {coord(to, 0, 2), coord(to, 1, 2)};
                f.value = number(rp, "rise", 0.0);
                if (std::hypot(f.b.x - f.a.x, f.b.y - f.a.y) <= 1e-4)
                    throw std::invalid_argument(prefix + ".ramp requires distinct endpoints");
            } else {
                throw std::invalid_argument(prefix + " must be bowl, trough or ramp");
            }
            deck.surface.features.push_back(f);
        }
    }
}

Vec3d centre(const Ring& r) { return {r.x, r.y, r.z}; }

void check_span(Vec3d p, Vec3d q, const Ring& a, const Ring& b) {
    const auto delta = v_sub(q, p);
    if (v_dot(delta, {a.dx + b.dx, a.frame_slope + b.frame_slope, a.dz + b.dz}) <= 1e-8)
        throw std::invalid_argument("sweep folds back on itself; increase bend radius or reduce width");
}

// A scalar twist is the total turn. Station values are unwrapped angles,
// so a full turn survives interpolation even with identical end frames.
StationSeries twist_profile(yyjson_val* value, std::vector<double>& cuts) {
    auto angles = StationSeries::parse(value, 0);
    if (!value) return angles;
    if (yyjson_is_num(value)) angles.knots.front().second = 0;
    for (std::size_t i = 1; i < angles.knots.size(); ++i) {
        auto [a, start] = angles.knots[i-1];
        auto [b, end] = angles.knots[i];
        // Smoothstep has peak derivative 1.5. Limit rotation per span to 6 degrees.
        const double count = std::max(1., std::ceil(std::abs(end-start)/4));
        if (std::abs(start) > 36000 || std::abs(end) > 36000 ||
            cuts.size()+count > 20000 || b-a <= count*1e-5)
            throw std::invalid_argument("excessive or unresolved sweep twist");
        for (int j = 1; j <= count; ++j) cuts.push_back(std::lerp(a,b,j/count));
    }
    return angles;
}

double twist_at(const StationSeries& angles, double u) {
    for (std::size_t i = 1; i < angles.knots.size(); ++i) {
        const auto [a, start] = angles.knots[i-1];
        const auto [b, end] = angles.knots[i];
        if (u <= b) {
            const double t = (u-a)/(b-a);
            return std::lerp(start, end, t*t*(3-2*t));
        }
    }
    return angles.end();
}

kit::SectionProfile parse_floor_section(yyjson_val* profile) {
    if (!profile) return kit::flat_section();
    if (yyjson_is_str(profile)) {
        return kit::section_by_name({yyjson_get_str(profile), yyjson_get_len(profile)});
    }
    if (yyjson_is_arr(profile)) {
        kit::SectionProfile sec;
        std::size_t i, n;
        yyjson_val* p;
        yyjson_arr_foreach(profile, i, n, p) sec.emplace_back(coord(p, 0, 2), coord(p, 1, 2));
        return kit::validate_section_points(sec);
    }
    if (yyjson_is_obj(profile) && yyjson_obj_size(profile) == 1) {
        if (auto* tr = yyjson_obj_get(profile, "trough"); tr && yyjson_is_obj(tr)) {
            std::set<std::string_view> tkeys{"depth", "segments", "bias"};
            std::size_t ti, tn;
            yyjson_val *tk, *tv;
            yyjson_obj_foreach(tr, ti, tn, tk, tv) {
                if (!tkeys.erase({yyjson_get_str(tk), yyjson_get_len(tk)}) || yyjson_is_null(tv))
                    throw std::invalid_argument("unknown or duplicate trough section field");
            }
            if (!yyjson_obj_get(tr, "depth"))
                throw std::invalid_argument("trough section requires depth");
            const double depth = number(tr, "depth", 1.2);
            const double segs_d = number(tr, "segments", 8);
            const double bias = number(tr, "bias", 0.0);
            if (std::floor(segs_d) != segs_d)
                throw std::invalid_argument("trough segments must be an integer");
            return kit::trough_section(depth, static_cast<int>(segs_d), bias);
        }
    }
    throw std::invalid_argument("invalid floor section");
}

Track read_sweep(yyjson_val* spec) {
    Track track;
    track.kind = core::json_str(spec, "kind").value_or("");
    const bool loft = track.kind == "loft", floor = track.kind == "floor";
    if (!loft && !floor && track.kind != "rail" && track.kind != "beam")
        throw std::invalid_argument("sweep kind must be loft, floor, rail or beam");
    std::set<std::string_view> keys{"kind","origin","yaw","segments","step","tolerance","bank","twist","elevation"};
    if (loft) keys.insert({"section","scale_x","scale_y","material","smooth"});
    if (floor) keys.insert({"section","sections","width","depth","paving","gaps","edges","smooth"});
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
    std::vector<std::pair<double, kit::SectionProfile>> section_knots;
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
        if (yyjson_obj_get(spec, "paving")) {
            const auto style = core::json_str(spec, "paving");
            if (style == "stone") track.material = "Floor_Top_Flat";
            else if (style == "wood") track.material = "Floor_Wood";
            else if (style == "plain") track.material = "Floor_Top_Boderless";
            else if (style == "auto") track.auto_paving = true;
            else throw std::invalid_argument("paving must be stone, wood, plain or auto");
        }
        if (auto* secs = yyjson_obj_get(spec, "sections")) {
            if (profile || !yyjson_is_arr(secs) || yyjson_arr_size(secs) < 2 || yyjson_arr_size(secs) > 64)
                throw std::invalid_argument("use either section or 2 to 64 [station, section] pairs");
            std::size_t si, sn;
            yyjson_val* entry;
            yyjson_arr_foreach(secs, si, sn, entry) {
                if (!yyjson_is_arr(entry) || yyjson_arr_size(entry) != 2)
                    throw std::invalid_argument("each sections entry must be [station, section]");
                auto* uv = yyjson_arr_get(entry, 0);
                if (!yyjson_is_num(uv) || !std::isfinite(yyjson_get_num(uv)))
                    throw std::invalid_argument("section station must be numeric");
                const double u = yyjson_get_num(uv);
                if ((!si && u != 0) || (si && u - section_knots.back().first <= 2e-5) || (si + 1 == sn && u != 1))
                    throw std::invalid_argument("sections stations must increase from 0 to 1");
                section_knots.emplace_back(u, parse_floor_section(yyjson_arr_get(entry, 1)));
            }
            track.section = section_knots.front().second;
        } else {
            track.section = parse_floor_section(profile);
        }
    }

    if (auto* sm = yyjson_obj_get(spec, "smooth")) {
        if (!yyjson_is_bool(sm)) throw std::invalid_argument("smooth must be a boolean");
        track.smooth = yyjson_get_bool(sm);
    }
    if (track.auto_paving && (!section_knots.empty() || track.section != kit::flat_section()))
        throw std::invalid_argument("automatic paving requires a flat section");
    Vec3d origin{};
    if (auto* p = yyjson_obj_get(spec, "origin")) origin = {coord(p, 0, 3), coord(p, 1, 3), coord(p, 2, 3)};
    const double yaw = number(spec, "yaw", 0) * std::numbers::pi / 180;
    const double dx = std::cos(yaw), dz = -std::sin(yaw);
    std::vector<double> knots;
    for (const auto& [u, _] : section_knots) knots.push_back(u);
    auto series = [&](const char* key, double value) {
        auto s = StationSeries::parse(yyjson_obj_get(spec, key), value);
        for (const auto& [u, _] : s.knots) knots.push_back(u);
        return s;
    };
    const auto bank = series("bank", 0);
    auto* twist = yyjson_obj_get(spec, "twist");
    const auto angles = twist_profile(twist, knots);
    auto width = series(loft ? "scale_x" : "width", loft ? 1 : kit::kFloorNarrow);
    auto lateral = StationSeries::constant(0);
    if (auto edges = yyjson_obj_get(spec, "edges")) {
        if (yyjson_obj_get(spec, "width") || yyjson_arr_size(edges) < 2 || yyjson_arr_size(edges) > 1024)
            throw std::invalid_argument("use either width or a list of [station, left, right] offsets");
        width.knots.clear();
        lateral.knots.clear();
        size_t i, n;
        yyjson_val* point;
        yyjson_arr_foreach(edges, i, n, point) {
            auto u = coord(point,0,3), left = coord(point,1,3), right = coord(point,2,3);
            if ((!i && u != 0) || (i && u - width.knots.back().first <= 2e-5) || (i+1 == n && u != 1) ||
                right-left < .001 || std::max(std::abs(left),std::abs(right)) > 10000)
                throw std::invalid_argument("expected ordered stations from 0 to 1 and left < right");
            width.knots.emplace_back(u, right-left);
            lateral.knots.emplace_back(u, (right+left)*.5);
            knots.push_back(u);
        }
    }
    const auto depth = series(loft ? "scale_y" : "depth", loft ? 1 : kit::kFloorWall);
    const auto gauge = series("gauge", kit::kRailGauge);
    const auto radius = series("radius", kit::kRailTube);
    std::vector<std::pair<double,double>> gaps;
    if (auto list = yyjson_obj_get(spec, "gaps")) {
        if (!yyjson_is_arr(list) || yyjson_arr_size(list) > 128)
            throw std::invalid_argument("expected at most 128 floor gaps");
        size_t i, n;
        yyjson_val* interval;
        yyjson_arr_foreach(list, i, n, interval) {
            double from = coord(interval, 0, 2), to = coord(interval, 1, 2);
            if (from - (gaps.empty() ? 0 : gaps.back().second) <= 2e-5 ||
                to - from <= 2e-5 || to >= 1 - 2e-5)
                throw std::invalid_argument("floor gaps need ordered, separate interior intervals");
            gaps.emplace_back(from, to);
            knots.push_back(from);
            knots.push_back(to);
        }
    }
    const auto samples = core::sample_path(yyjson_obj_get(spec, "segments"), number(spec, "step", 2),
                                           number(spec, "tolerance", 0.025), knots, yyjson_obj_get(spec, "elevation"));
    std::size_t max_section_pts = track.section.size();
    for (const auto& [_, prof] : section_knots) max_section_pts = std::max(max_section_pts, prof.size());
    const auto edges = std::max(track.outline.size(), max_section_pts);
    if (edges > 512 || edges * samples.size() > core::kMaxMeshVertices)
        throw std::invalid_argument("too many sweep samples or section points");
    auto section_at = [&](double u) -> kit::SectionProfile {
        if (section_knots.empty()) return track.section;
        for (std::size_t k = 1; k < section_knots.size(); ++k) {
            const auto& [u0, p0] = section_knots[k - 1];
            const auto& [u1, p1] = section_knots[k];
            if (u <= u1 + 1e-12) {
                return kit::interpolate_section(p0, p1, (u - u0) / (u1 - u0));
            }
        }
        return section_knots.back().second;
    };
    // Unify lateral fractions across all interior varying sections so consecutive spans share identical
    // ring vertices with zero T-junctions, while keeping flat endpoints matched to flat_section() for ports.
    if (section_knots.size() >= 2) {
        std::vector<double> all_u;
        for (const auto& [_, prof] : section_knots)
            for (const auto& [f, __] : prof) all_u.push_back(f);
        std::sort(all_u.begin(), all_u.end());
        kit::SectionProfile common;
        for (double f : all_u) {
            if (common.empty() || std::abs(f - common.back().first) > 1e-9) common.emplace_back(f, 0.0);
        }
        for (auto& [_, prof] : section_knots) {
            kit::SectionProfile resampled;
            resampled.reserve(common.size());
            for (const auto& [f, __] : common) {
                double h = prof.front().second;
                if (f >= prof.back().first) {
                    h = prof.back().second;
                } else {
                    for (std::size_t k = 0; k + 1 < prof.size(); ++k) {
                        if (f <= prof[k + 1].first) {
                            const double span = prof[k + 1].first - prof[k].first;
                            const double alpha = (std::abs(span) > 1e-12) ? (f - prof[k].first) / span : 0.0;
                            h = prof[k].second + alpha * (prof[k + 1].second - prof[k].second);
                            break;
                        }
                    }
                }
                resampled.emplace_back(f, h);
            }
            prof = std::move(resampled);
        }
    }
    // Use the same snapped stations as the path sampler, even next to an existing width knot.
    std::vector<std::pair<size_t, size_t>> missing;
    auto index = [&](double u) {
        auto it = std::lower_bound(samples.begin(), samples.end(), u,
                                   [](const auto& sample, double t) { return sample.u < t; });
        if (it != samples.begin() && (it == samples.end() || u - (it-1)->u < it->u - u)) --it;
        if (std::abs(it->u - u) > 1e-5) throw std::invalid_argument("unresolved floor gap");
        return static_cast<size_t>(it - samples.begin());
    };
    for (auto [a,b] : gaps) missing.emplace_back(index(a), index(b));
    size_t gap = 0;
    for (size_t i = 0; i < samples.size(); ++i) {
        bool gap_before = gap < missing.size() && i > missing[gap].first;
        if (gap_before) {
            i = missing[gap++].second;
        }
        const auto& s = samples[i];
        Ring r{origin.x + dx * s.fwd + dz * s.right, origin.y + s.up,
               origin.z + dz * s.fwd - dx * s.right, dx * s.dx + dz * s.dz,
               dz * s.dx - dx * s.dz, bank.at(s.u) + twist_at(angles, s.u),
               gauge.at(s.u), radius.at(s.u), twist ? s.slope : 0};
        // Both boundaries are measured in the banked cross-section, not world XZ.
        if (auto offset = lateral.at(s.u); offset != 0) {
            auto p = v_add(centre(r), v_scale(r.axes().first, offset));
            r.x = p.x;
            r.y = p.y;
            r.z = p.z;
        }
        const auto w = width.at(s.u), d = depth.at(s.u);
        if (w < 0.001 || d < 0.001 || r.radius < 0.001 || (track.kind == "rail" && r.gauge <= 2 * r.radius + 1e-6))
            throw std::invalid_argument("invalid sweep dimensions or intersecting rails");
        track.cuts.push_back({r, s.distance, s.slope, w, d, gap_before, floor ? section_at(s.u) : kit::SectionProfile{}});
    }
    auto& first = track.cuts.front();
    auto& last = track.cuts.back();
    if (v_dist(centre(first.ring), centre(last.ring)) < 1e-6) {
        auto same = [](double a, double b) { return std::abs(a - b) < 1e-6; };
        if (!same(first.ring.dx,last.ring.dx) || !same(first.ring.dz,last.ring.dz) ||
            !same(first.slope,last.slope) || !same(std::remainder(first.ring.bank-last.ring.bank, 360.),0) ||
            !same(first.width,last.width) || !same(first.depth,last.depth) ||
            !same(first.ring.gauge,last.ring.gauge) || !same(first.ring.radius,last.ring.radius) ||
            first.section != last.section)
            throw std::invalid_argument("closed sweep requires matching end frames and dimensions");
        last.ring = first.ring;
        track.cap_start = track.cap_end = false;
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
                const auto out = v_scale(v_cross(edge, {r.dx, r.frame_slope, r.dz}), area > 0 ? 1 : -1);
                const double u = perimeter[i]/5, w = perimeter[i+1]/5;
                const double a = last.length * track.repeat_scale / kit::kFloorRepeat;
                const double b = s.length * track.repeat_scale / kit::kFloorRepeat;
                mesh.add_quad(track.material, out, {prev[i], {u,a}, {}}, {prev[j], {w,a}, {}},
                              {row[j], {w,b}, {}}, {row[i], {u,b}, {}});
            }
        }
        if ((k == 0 && track.cap_start) || (k+1 == track.cuts.size() && track.cap_end)) {
            auto corner = [&](std::size_t i) -> core::MeshCorner {
                return {row[i], {shape[i].x*s.width/5, shape[i].y*s.depth/5}, {}};
            };
            for (const auto& [a,b,c] : caps)
                mesh.add_triangle(track.material, core::v_scale({r.dx,r.frame_slope,r.dz}, k ? 1 : -1),
                                  corner(a), corner(b), corner(c));
        }
        prev = std::move(row);
    }
}

// Computes arc-length-windowed parametric top normals along a smooth floor sweep
// so uneven station spacing (e.g. merged arc + elevation cuts) never produces normal
// oscillations across sliver quads, while preserving sharp side walls and section creases.
core::MeshBuilder apply_smooth_floor_normals(const core::MeshBuilder& src, const Track& track) {
    constexpr double kCreaseCos = 0.75;
    std::unordered_map<std::string, Vec3d> top_normals;

    auto format_v = [](const Vec3d& p) {
        return "v " + core::obj_decimal(p.x) + " " + core::obj_decimal(p.y) + " " + core::obj_decimal(p.z);
    };
    auto round6 = [](double v) noexcept { return std::round(v * 1e6) / 1e6; };

    const bool closed_loop = !track.cap_start && !track.cap_end && track.cuts.size() >= 3 &&
                             v_dist(centre(track.cuts.front().ring), centre(track.cuts.back().ring)) < 1e-6;

    std::size_t span_begin = 0;
    while (span_begin < track.cuts.size()) {
        std::size_t span_end = span_begin + 1;
        while (span_end < track.cuts.size() && !track.cuts[span_end].gap_before) {
            ++span_end;
        }
        const std::size_t count = span_end - span_begin;
        if (count >= 2) {
            std::vector<std::vector<Vec3d>> rows;
            std::vector<double> arc_s;
            rows.reserve(count);
            arc_s.reserve(count);
            std::size_t common_m = 0;
            bool uniform_m = true;
            for (std::size_t i = span_begin; i < span_end; ++i) {
                const auto& cut = track.cuts[i];
                const auto& sec = cut.section.empty() ? track.section : cut.section;
                auto pts = kit::section_points(cut.ring, cut.width, sec);
                if (rows.empty()) common_m = pts.size();
                else if (pts.size() != common_m) uniform_m = false;
                rows.push_back(std::move(pts));
                arc_s.push_back(cut.length);
            }
            const double span_len = arc_s.back() - arc_s.front();
            const bool is_loop_span = closed_loop && span_begin == 0 && span_end == track.cuts.size();
            if (uniform_m && common_m >= 2 && span_len > 1e-6) {
                auto sample_rail = [&](std::size_t rail, double target_s) -> Vec3d {
                    if (is_loop_span) {
                        while (target_s < arc_s.front()) target_s += span_len;
                        while (target_s > arc_s.back()) target_s -= span_len;
                    }
                    if (target_s <= arc_s.front()) return rows.front()[rail];
                    if (target_s >= arc_s.back()) return rows.back()[rail];
                    auto it = std::lower_bound(arc_s.begin(), arc_s.end(), target_s);
                    if (it == arc_s.begin()) return rows.front()[rail];
                    const std::size_t hi = static_cast<std::size_t>(it - arc_s.begin());
                    const std::size_t lo = hi - 1;
                    const double ds = arc_s[hi] - arc_s[lo];
                    const double t = (ds > 1e-12) ? (target_s - arc_s[lo]) / ds : 0.0;
                    return v_lerp(rows[lo][rail], rows[hi][rail], t);
                };

                const double win = std::min(0.75, 0.25 * span_len);
                for (std::size_t k = 0; k < count; ++k) {
                    const auto& cut = track.cuts[span_begin + k];
                    const Vec3d up = cut.ring.axes().second;
                    const double sk = arc_s[k];
                    double s_lo = sk - win;
                    double s_hi = sk + win;
                    if (!is_loop_span) {
                        const double avail_lo = sk - arc_s.front();
                        const double avail_hi = arc_s.back() - sk;
                        if (avail_lo > 1e-6 && avail_hi > 1e-6) {
                            const double sym = std::min({win, avail_lo, avail_hi});
                            const double h = std::max(sym, std::min(0.25, std::max(avail_lo, avail_hi)));
                            s_lo = std::max(arc_s.front(), sk - h);
                            s_hi = std::min(arc_s.back(), sk + h);
                        } else {
                            s_lo = std::max(arc_s.front(), sk - win);
                            s_hi = std::min(arc_s.back(), sk + win);
                        }
                    }
                    for (std::size_t j = 0; j < common_m; ++j) {
                        const Vec3d t_long = v_sub(sample_rail(j, s_hi), sample_rail(j, s_lo));
                        if (v_len(t_long) <= 1e-9) continue;
                        Vec3d t_lat{};
                        if (j == 0) {
                            t_lat = v_sub(rows[k][1], rows[k][0]);
                        } else if (j + 1 == common_m) {
                            t_lat = v_sub(rows[k][j], rows[k][j - 1]);
                        } else {
                            const Vec3d lat_l = v_sub(rows[k][j], rows[k][j - 1]);
                            const Vec3d lat_r = v_sub(rows[k][j + 1], rows[k][j]);
                            Vec3d nl = core::obj_unit(v_cross(lat_l, t_long), up);
                            Vec3d nr = core::obj_unit(v_cross(lat_r, t_long), up);
                            if (v_dot(nl, up) < 0.0) nl = v_scale(nl, -1.0);
                            if (v_dot(nr, up) < 0.0) nr = v_scale(nr, -1.0);
                            if (v_dot(nl, nr) < kCreaseCos) continue;
                            t_lat = v_add(core::obj_unit(lat_l, {1.0, 0.0, 0.0}),
                                          core::obj_unit(lat_r, {1.0, 0.0, 0.0}));
                        }
                        if (v_len(t_lat) <= 1e-9) continue;
                        Vec3d n = core::obj_unit(v_cross(t_lat, t_long), up);
                        if (v_dot(n, up) < 0.0) n = v_scale(n, -1.0);
                        top_normals[format_v(rows[k][j])] = n;
                    }
                }
            }
        }
        span_begin = span_end;
    }

    if (top_normals.empty()) return src;

    auto faces = core::extract_faces(src);
    for (auto& face : faces) {
        if (face.points.size() < 3) continue;
        const Vec3d area_n = v_cross(v_sub(face.points[1], face.points[0]),
                                     v_sub(face.points[2], face.points[0]));
        const double len = v_len(area_n);
        if (len <= 1e-12) continue;
        const Vec3d fn = v_scale(area_n, 1.0 / len);
        for (auto& key : face.keys) {
            auto it = top_normals.find(key.v_line);
            if (it == top_normals.end()) continue;
            if (v_dot(fn, it->second) >= kCreaseCos) {
                const Vec3d rn{round6(it->second.x), round6(it->second.y), round6(it->second.z)};
                key.vn_line = "vn " + core::obj_decimal(rn.x) + " " +
                              core::obj_decimal(rn.y) + " " + core::obj_decimal(rn.z);
            }
        }
    }
    core::MeshBuilder out;
    core::append_faces(out, faces);
    return out;
}

core::MeshBuilder render(const Track& track) {
    core::MeshBuilder mesh;
    if (track.kind == "loft") {
        loft(mesh, track);
    } else if (track.kind == "floor") {
        for (std::size_t k = 1; k < track.cuts.size(); ++k) {
            const auto& a = track.cuts[k-1];
            const auto& b = track.cuts[k];
            if (b.gap_before) continue;
            const auto& sa = a.section.empty() ? track.section : a.section;
            const auto& sb = b.section.empty() ? track.section : b.section;
            const auto pa = kit::interpolate_section(sa, sb, 0.0);
            const auto pb = kit::interpolate_section(sa, sb, 1.0);
            const auto p = kit::section_points(a.ring, a.width, pa.size() == pb.size() ? pa : sa);
            const auto q = kit::section_points(b.ring, b.width, pa.size() == pb.size() ? pb : sb);
            const std::size_t m = std::min(p.size(), q.size());
            for (std::size_t j = 0; j < m; ++j) {
                check_span(p[j], q[j], a.ring, b.ring);
                if (a.ring.frame_slope || b.ring.frame_slope)
                    check_span(v_sub(p[j], v_scale(a.ring.axes().second, a.depth)),
                               v_sub(q[j], v_scale(b.ring.axes().second, b.depth)), a.ring, b.ring);
            }
            kit::add_sweep(mesh, a.ring, b.ring, a.width, b.width, sa, sb,
                           (track.offset + a.length * track.repeat_scale) / kit::kFloorRepeat,
                           (track.offset + b.length * track.repeat_scale) / kit::kFloorRepeat,
                           a.depth, a.gap_before || (k == 1 && track.cap_start),
                           k+1 == track.cuts.size() ? track.cap_end : track.cuts[k+1].gap_before,
                           b.depth, track.material, track.paving_columns);
        }
    } else {
        kit::Rails rails;
        auto& run = rails.runs.emplace_back();
        run.distance_offset = track.offset;
        run.distance_scale = track.repeat_scale;
        run.cap_start = track.cap_start;
        run.cap_end = track.cap_end;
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
    if (track.smooth) {
        mesh = mesh.smooth_normals();
        if (track.kind == "floor") {
            mesh = apply_smooth_floor_normals(mesh, track);
        }
    }
    if (!mesh.face_count() || mesh.vertex_count() > core::kMaxMeshVertices)
        throw std::invalid_argument("empty or oversized sweep; split the path into pieces");
    return mesh;
}

struct Placement {
    Vec3d position{};
    double yaw = 0;
    yyjson_val* scene = nullptr;
    std::string name;
};

Placement placement(yyjson_val* scenes, std::string_view name) {
    Placement result;
    std::size_t i,n,j,m;
    yyjson_val *scene, *obj;
    yyjson_arr_foreach(scenes,i,n,scene) {
        yyjson_arr_foreach(yyjson_obj_get(scene, "objects"),j,m,obj) {
            if (core::json_str(yyjson_obj_get(obj, "mesh"), "obj") != name) continue;
            if (result.scene) throw std::invalid_argument("ambiguous connector mesh: " + std::string(name));
            result.scene = scene;
            result.name = core::json_str(obj, "name").value_or("");
            if (result.name.empty()) throw std::invalid_argument("connector requires named objects");
            auto* tr = yyjson_obj_get(obj, "transform");
            if (!tr) continue;
            if (!yyjson_is_obj(tr)) throw std::invalid_argument("invalid track transform");
            std::size_t k, count;
            yyjson_val *key, *v;
            yyjson_obj_foreach(tr,k,count,key,v) {
                std::string_view field(yyjson_get_str(key), yyjson_get_len(key));
                const Vec3d vec{coord(v,0,3), coord(v,1,3), coord(v,2,3)};
                if (field == "position") result.position = vec;
                else if (field == "rotation_euler_deg" && vec.x == 0 && vec.z == 0) result.yaw = vec.y;
                else if (field != "scale" || vec != Vec3d{1,1,1})
                    throw std::invalid_argument("connector placements support translation and yaw only");
            }
        }
    }
    if (!result.scene) throw std::invalid_argument("missing connector placement");
    return result;
}

Station relative_to(Station s, const Placement& src, const Placement& dest) {
    if (src.scene != dest.scene) throw std::invalid_argument("connector crosses scene boundaries");
    auto& r = s.ring;
    const auto offset = core::transform_point_vt(v_sub(src.position, dest.position), 1, -dest.yaw, {});
    const auto pos = core::transform_point_vt(centre(r), 1, src.yaw - dest.yaw, offset);
    const auto dir = core::transform_point_vt({r.dx,0,r.dz}, 1, src.yaw - dest.yaw, {});
    r = {pos.x, pos.y, pos.z, dir.x, dir.z, r.bank, r.gauge, r.radius, r.frame_slope};
    return s;
}

// Record the expected full ring in world space, before mesh tessellation or
// export. A single long edge may be covered by several shorter texture bands.
void add_joint(SceneTracks& result, const Track& track, const Station& cut,
               const Placement& source, const Placement& join) {
    const auto& r = cut.ring;
    const auto [right, up] = r.axes();
    auto world = [&](Vec3d p) {
        return core::transform_point_vt(p, 1, source.yaw, source.position);
    };
    auto loop = [&](const std::vector<Vec3d>& points) {
        for (std::size_t k = 0; k < points.size(); ++k)
            result.joints.push_back({source.name, join.name, world(points[k]), world(points[(k+1)%points.size()])});
    };
    if (track.kind == "floor") {
        const auto& sec = cut.section.empty() ? track.section : cut.section;
        auto ring = kit::section_points(r, cut.width, sec);
        for (auto k = ring.size(); k > 0; --k)
            ring.push_back(v_sub(ring[k-1], v_scale(up, cut.depth)));
        loop(ring);
    } else {
        const bool beam = track.kind == "beam";
        for (int side : {1, -1}) {
            if (beam && side < 0) break;
            std::vector<Vec3d> points;
            const auto axis = v_add(centre(r), v_scale(right, beam ? 0 : side*r.gauge/2));
            for (int i = 0; i < 8; ++i) {
                const double a = (i + (beam ? 0.5 : 0)) * std::numbers::pi / 4;
                points.push_back(v_add(axis, v_add(v_scale(right, r.radius*std::cos(a)),
                                                    v_scale(up, r.radius*std::sin(a)))));
            }
            loop(points);
        }
    }
}

// Solve in the outgoing frame. Use the actual two attachment rings at the ends
// so tessellation and the connector's sampling interval cannot open a seam.
Track connect(yyjson_val* spec, const Station& start, const Station& end, const Track& source) {
    const auto& a = start.ring;
    const auto& b = end.ring;
    auto delta = v_sub(centre(b), centre(a));
    const auto solved = core::solve_connector_bezier(
        {delta.x*a.dx + delta.z*a.dz, delta.x*a.dz - delta.z*a.dx, delta.y},
        {b.dx*a.dx + b.dz*a.dz, b.dx*a.dz - b.dz*a.dx}, start.slope, end.slope,
        number(spec, "min_radius", 8), number(spec, "max_grade", 1));
    core::JsonMutDoc doc;
    auto* segments = yyjson_mut_arr(doc.get());
    yyjson_mut_doc_set_root(doc.get(), segments);
    auto* bezier = yyjson_mut_obj_add_arr(doc.get(), yyjson_mut_arr_add_obj(doc.get(), segments), "bezier");
    for (const auto& p : {solved.p1, solved.p2, solved.end}) {
        auto* point = yyjson_mut_arr_add_arr(doc.get(), bezier);
        for (double v : p) yyjson_mut_arr_add_real(doc.get(), point, v);
    }
    auto json = core::JsonDoc::parse(doc.dump());
    const double turn = std::remainder(b.bank-a.bank, 360.);
    if (!std::isfinite(turn)) throw std::invalid_argument("invalid connector turn");
    std::vector<double> cuts;
    const int steps = std::max(1, static_cast<int>(std::ceil(std::abs(turn)/4)));
    for (int j = 1; j < steps; ++j) cuts.push_back(double(j)/steps);
    const auto samples = core::sample_path(json.root(), number(spec, "step", 1), number(spec, "tolerance", 0.01), cuts);
    Track track;
    track.kind = source.kind;
    track.section = start.section.empty() ? source.section : start.section;
    track.material = source.material;
    track.auto_paving = source.auto_paving;
    track.smooth = source.smooth;
    if (auto* sm = yyjson_obj_get(spec, "smooth")) {
        if (!yyjson_is_bool(sm)) throw std::invalid_argument("smooth must be a boolean");
        track.smooth = yyjson_get_bool(sm);
    }
    track.cap_start = track.cap_end = false;
    const auto& sec_a = start.section.empty() ? source.section : start.section;
    const auto& sec_b = end.section.empty() ? source.section : end.section;
    for (const auto& s : samples) {
        const double u = s.u*s.u*(3-2*s.u);
        Ring r{a.x + a.dx*s.fwd + a.dz*s.right, a.y + s.up, a.z + a.dz*s.fwd - a.dx*s.right,
               a.dx*s.dx + a.dz*s.dz, a.dz*s.dx - a.dx*s.dz,
               a.bank + turn*u, std::lerp(a.gauge,b.gauge,u), std::lerp(a.radius,b.radius,u),
               std::lerp(a.frame_slope, b.frame_slope, u)};
        track.cuts.push_back({r, s.distance, s.slope, std::lerp(start.width,end.width,u),
                              std::lerp(start.depth,end.depth,u), false,
                              track.kind == "floor" ? kit::interpolate_section(sec_a, sec_b, s.u) : kit::SectionProfile{}});
    }
    track.cuts.front().ring = a;
    track.cuts.back().ring = b;
    return track;
}

// Each port has at most one neighbour. Start at an open end, then visit
// remaining cycles in lexical order and fit a whole number of repeats.
void phase_tracks(std::map<std::string, Track>& tracks, const std::map<std::string, std::string>& next) {
    std::set<std::string> seen;
    auto flow = [&](std::string name, bool loop) {
        std::vector<Track*> chain;
        double length = 0;
        while (seen.insert(name).second) {
            auto& track = tracks.at(name);
            track.offset = length;
            chain.push_back(&track);
            length += track.cuts.back().length;
            if (!next.contains(name)) break;
            name = next.at(name);
        }
        if (chain.empty()) return;
        if (chain.front()->auto_paving) {
            // Select the number of columns once for the entire chain.
            // Integrate width over distance so denser bends carry no extra weight.
            double area = 0;
            for (const auto* track : chain) {
                for (std::size_t k = 1; k < track->cuts.size(); ++k) {
                    const auto& a = track->cuts[k-1];
                    const auto& b = track->cuts[k];
                    area += (b.length-a.length)*(a.width+b.width)/2;
                }
            }
            const double width = area/length;
            for (auto* track : chain) {
                if (width <= 1.5*kit::kFloorRepeat) track->material = "Floor_Top_Flat";
                else track->paving_columns = std::max(1.,std::round((width-1.5)/kit::kFloorRepeat));
            }
        }
        if ((loop || chain.front()->auto_paving) && length > 0) {
            const double count = std::max(1., std::round(length / kit::kFloorRepeat));
            const double scale = count * kit::kFloorRepeat / length;
            for (auto* track : chain) {
                track->offset *= scale;
                track->repeat_scale = scale;
            }
        }
    };
    for (const auto& [name, track] : tracks) if (track.cap_start) flow(name, false);
    for (const auto& [name, _] : tracks) if (!seen.contains(name)) flow(name, true);
}

std::vector<game::WindColumn> parse_jump_winds(yyjson_val* arr) {
    std::vector<game::WindColumn> out;
    if (!arr) return out;
    if (!yyjson_is_arr(arr) || yyjson_arr_size(arr) > 16)
        throw std::invalid_argument("jump.wind must be an array of at most 16 wind columns");
    std::size_t i = 0, n = 0;
    yyjson_val* item = nullptr;
    yyjson_arr_foreach(arr, i, n, item) {
        if (!yyjson_is_obj(item))
            throw std::invalid_argument("jump.wind[" + std::to_string(i) + "] must be an object");
        std::set<std::string_view> allowed{"center", "half_width", "height", "min", "max", "accel", "max_up_speed", "ball"};
        std::size_t fi = 0, fn = 0;
        yyjson_val *fk = nullptr, *fv = nullptr;
        yyjson_obj_foreach(item, fi, fn, fk, fv) {
            if (!allowed.erase({yyjson_get_str(fk), yyjson_get_len(fk)}) || yyjson_is_null(fv))
                throw std::invalid_argument("jump.wind[" + std::to_string(i) + "] has unknown or duplicate field");
        }
        game::WindColumn col;
        auto* center_v = yyjson_obj_get(item, "center");
        auto* min_v = yyjson_obj_get(item, "min");
        auto* max_v = yyjson_obj_get(item, "max");
        if (center_v && (min_v || max_v))
            throw std::invalid_argument("jump.wind entry cannot specify both center and min/max");
        if (center_v) {
            const Vec3d c{coord(center_v, 0, 3), coord(center_v, 1, 3), coord(center_v, 2, 3)};
            const double hw = number(item, "half_width", 4.5);
            const double h = number(item, "height", 18.0);
            if (hw <= 0.1 || h <= 0.1) throw std::invalid_argument("jump.wind half_width and height must be positive");
            col = game::make_fan_column(c, hw, h);
        } else if (min_v && max_v) {
            col.min = {coord(min_v, 0, 3), coord(min_v, 1, 3), coord(min_v, 2, 3)};
            col.max = {coord(max_v, 0, 3), coord(max_v, 1, 3), coord(max_v, 2, 3)};
            if (col.max.x <= col.min.x || col.max.y <= col.min.y || col.max.z <= col.min.z)
                throw std::invalid_argument("jump.wind max must exceed min");
        } else {
            throw std::invalid_argument("jump.wind entry requires center or min/max");
        }
        if (auto* acc = yyjson_obj_get(item, "accel")) {
            col.accel = {coord(acc, 0, 3), coord(acc, 1, 3), coord(acc, 2, 3)};
        }
        if (yyjson_obj_get(item, "max_up_speed")) {
            col.max_up_speed = number(item, "max_up_speed", 0.28);
        }
        if (auto b = core::json_str(item, "ball")) {
            if (*b == "all") col.affected_ball.clear();
            else if (*b == "Wood" || *b == "Stone" || *b == "Paper") col.affected_ball = std::string(*b);
            else throw std::invalid_argument("jump.wind ball must be Wood, Stone, Paper or all");
        }
        out.push_back(std::move(col));
    }
    return out;
}

std::vector<game::BounceSurface> parse_jump_bounces(yyjson_val* arr) {
    std::vector<game::BounceSurface> out;
    if (!arr) return out;
    if (!yyjson_is_arr(arr) || yyjson_arr_size(arr) > 8)
        throw std::invalid_argument("jump.bounce must be an array of at most 8 surfaces");
    std::size_t i = 0, n = 0;
    yyjson_val* item = nullptr;
    yyjson_arr_foreach(arr, i, n, item) {
        if (!yyjson_is_obj(item))
            throw std::invalid_argument("jump.bounce[" + std::to_string(i) + "] must be an object");
        std::set<std::string_view> allowed{"point", "normal", "radius", "restitution", "tangential_retain"};
        std::size_t fi = 0, fn = 0;
        yyjson_val *fk = nullptr, *fv = nullptr;
        yyjson_obj_foreach(item, fi, fn, fk, fv) {
            if (!allowed.erase({yyjson_get_str(fk), yyjson_get_len(fk)}) || yyjson_is_null(fv))
                throw std::invalid_argument("jump.bounce[" + std::to_string(i) + "] has unknown or duplicate field");
        }
        auto* pt = yyjson_obj_get(item, "point");
        auto* nm = yyjson_obj_get(item, "normal");
        if (!pt || !nm) throw std::invalid_argument("jump.bounce requires point and normal");
        game::BounceSurface s;
        s.point = {coord(pt, 0, 3), coord(pt, 1, 3), coord(pt, 2, 3)};
        s.normal = {coord(nm, 0, 3), coord(nm, 1, 3), coord(nm, 2, 3)};
        if (std::hypot(s.normal.x, s.normal.y, s.normal.z) < 1e-6)
            throw std::invalid_argument("jump.bounce normal cannot be zero");
        s.radius = number(item, "radius", 6.0);
        s.restitution = number(item, "restitution", 0.55);
        s.tangential_retain = number(item, "tangential_retain", 0.90);
        if (s.restitution < 0.0 || s.restitution > 1.0 || s.tangential_retain < 0.0 || s.tangential_retain > 1.0)
            throw std::invalid_argument("jump.bounce restitution and tangential_retain must be in [0, 1]");
        out.push_back(s);
    }
    return out;
}

std::set<std::string> parse_ball_list(yyjson_val* arr, const char* field) {
    std::set<std::string> out;
    if (!arr) return out;
    if (!yyjson_is_arr(arr)) throw std::invalid_argument(std::string(field) + " must be an array of ball names");
    std::size_t i = 0, n = 0;
    yyjson_val* v = nullptr;
    yyjson_arr_foreach(arr, i, n, v) {
        if (!yyjson_is_str(v)) throw std::invalid_argument(std::string(field) + " entries must be strings");
        const std::string_view b(yyjson_get_str(v), yyjson_get_len(v));
        if (b != "Wood" && b != "Stone" && b != "Paper")
            throw std::invalid_argument(std::string(field) + " entry must be Wood, Stone or Paper");
        out.emplace(b);
    }
    return out;
}

} // namespace

std::vector<DetailFrame> detail_frames(yyjson_val* scene, yyjson_val* detail) {
    std::string name(core::json_str(detail, "along").value_or(""));
    auto spec = yyjson_obj_get(yyjson_obj_get(yyjson_obj_get(scene, "meshes"), name.c_str()), "sweep");
    if (!spec) throw std::invalid_argument("expected a sweep for detail path " + name);
    auto scenes = yyjson_obj_get(yyjson_obj_get(scene, "manifest"), "scenes");
    auto src = placement(scenes, name);
    if (src.scene != yyjson_arr_get_first(scenes))
        throw std::invalid_argument("detail path outside first scene");
    auto track = read_sweep(spec);
    auto side = core::json_str(detail, "edge").value_or("center");
    if (side != "center" && side != "left" && side != "right")
        throw std::invalid_argument("invalid detail edge");
    if (side != "center" && track.kind != "floor")
        throw std::invalid_argument("only floors have placement edges");
    auto upright = core::json_bool(detail, "upright").value_or(false);
    // Use the length of the actual 3D polyline, including banking and taper at the chosen edge.
    std::vector<DetailFrame> frames;
    std::vector<double> distance;
    for (auto& cut : track.cuts) {
        auto ring = cut.ring;
        auto [right, up] = ring.axes();
        auto p = centre(ring);
        if (side != "center") p = v_add(p, v_scale(right, (side == "right" ? .5 : -.5) * cut.width));
        p = core::transform_point_vt(p, 1, src.yaw, src.position);
        ring.frame_slope = upright ? 0 : cut.slope;
        if (upright) ring.bank = 0;
        auto [lateral, vertical] = ring.axes();
        auto forward = v_cross(lateral, vertical);
        distance.push_back(frames.empty() ? 0 : distance.back() + v_dist(p, frames.back().at));
        frames.push_back({p, v_turn_y(forward, src.yaw), v_turn_y(vertical, src.yaw)});
    }
    double total = distance.back();
    double start = number(detail, "start", 0), end = number(detail, "end", 0),
           spacing = number(detail, "spacing", 0);
    if (start < 0 || end < 0 || start + end > total || spacing < .01 ||
        (total - start - end) / spacing >= 2048)
        throw std::invalid_argument("invalid detail spacing, margins or instance count");
    bool loop = v_dist(frames.front().at, frames.back().at) < 1e-6;
    std::vector<DetailFrame> result;
    for (size_t i = 0; i < 2048; ++i) {
        double target = start + i * spacing;
        if (target > total - end + 1e-8 || (loop && start == 0 && target >= total - 1e-8)) break;
        auto it = std::lower_bound(distance.begin() + 1, distance.end(), std::min(target, total));
        size_t j = it - distance.begin();
        if (track.cuts[j].gap_before && target > distance[j-1] + 1e-8 && target < distance[j] - 1e-8)
            continue;
        double span = distance[j] - distance[j - 1];
        if (span < 1e-8) throw std::invalid_argument("degenerate detail path");
        double t = std::clamp((target - distance[j - 1]) / span, 0., 1.);
        const auto& a = frames[j - 1];
        const auto& b = frames[j];
        auto f = v_unit(v_lerp(a.forward, b.forward, t));
        auto r = v_unit(v_cross(v_lerp(a.up, b.up, t), f));
        if (v_len(r) < .99) throw std::invalid_argument("ambiguous detail orientation");
        result.push_back({v_lerp(a.at, b.at, t), f, v_cross(f, r)});
    }
    return result;
}

SceneTracks build_scene_tracks(yyjson_val* meshes, yyjson_val* scenes, const std::filesystem::path& stage,
                               SceneEvidence& evidence, SceneTransaction& transaction) {
    std::map<std::string, Track> tracks;
    std::map<std::string, std::string> next;
    SceneTracks result;
    std::map<std::string, yyjson_val*> joins, junctions, jumps;
    std::size_t i, n;
    yyjson_val *key, *spec;
    yyjson_obj_foreach(meshes, i, n, key, spec) {
        auto* sweep = yyjson_obj_get(spec, "sweep");
        auto* join = yyjson_obj_get(spec, "connect");
        auto* jump = yyjson_obj_get(spec, "jump");
        auto* deck = yyjson_obj_get(spec, "junction");
        if (!deck) deck = yyjson_obj_get(spec, "platform");
        if (!sweep && !join && !jump && !deck) continue;
        const std::string name(yyjson_get_str(key), yyjson_get_len(key));
        if (yyjson_obj_size(spec) != 1) throw std::invalid_argument(name + ": expected one mesh generator");
        try {
            if (deck) junctions.emplace(name, deck);
            else if (join) joins.emplace(name, join);
            else if (jump) jumps.emplace(name, jump);
            else tracks.emplace(name, read_sweep(sweep));
        } catch (const std::exception& e) {
            throw std::invalid_argument("meshes." + name + ": " + e.what());
        }
    }
    for (const auto& [name, join] : joins) {
        try {
            std::set<std::string_view> allowed{"from","to","min_radius","max_grade","step","tolerance","smooth"};
            std::size_t index, count;
            yyjson_val *field, *value;
            yyjson_obj_foreach(join, index, count, field, value) {
                if (!allowed.erase({yyjson_get_str(field), yyjson_get_len(field)}))
                    throw std::invalid_argument("unknown or duplicate connector field");
            }
            auto endpoint = [&](const char* field) -> Track& {
                const std::string id(core::json_str(join, field).value_or(""));
                if (!tracks.contains(id) || joins.contains(id))
                    throw std::invalid_argument(std::string(field) + " must name a sweep mesh");
                return tracks.at(id);
            };
            auto& from = endpoint("from");
            auto& to = endpoint("to");
            if (!from.cap_end || !to.cap_start) throw std::invalid_argument("connector port already occupied");
            if (from.kind == "loft" || from.kind != to.kind)
                throw std::invalid_argument("connector needs matching rail, beam or floor kinds");
            if (from.kind == "floor") {
                const auto& fa = from.cuts.back().section.empty() ? from.section : from.cuts.back().section;
                const auto& tb = to.cuts.front().section.empty() ? to.section : to.cuts.front().section;
                if (from.auto_paving && (fa != kit::flat_section() || tb != kit::flat_section()))
                    throw std::invalid_argument("auto-paved connector requires flat floor sections");
            }
            if (from.material != to.material || from.auto_paving != to.auto_paving) throw std::invalid_argument("connector paving mismatch");
            next.emplace(*core::json_str(join, "from"), name);
            next.emplace(name, *core::json_str(join, "to"));
            const auto dest = placement(scenes, name);
            const auto a = placement(scenes, *core::json_str(join, "from"));
            const auto b = placement(scenes, *core::json_str(join, "to"));
            auto start = relative_to(from.cuts.back(), a, dest);
            auto end = relative_to(to.cuts.front(), b, dest);
            add_joint(result, from, from.cuts.back(), a, dest);
            add_joint(result, to, to.cuts.front(), b, dest);
            tracks.emplace(name, connect(join, start, end, from));
            from.cap_end = to.cap_start = false;
        } catch (const std::exception& e) {
            throw std::invalid_argument("meshes." + name + ": " + e.what());
        }
    }
    for (const auto& [name, jspec] : jumps) {
        try {
            if (!yyjson_is_obj(jspec)) throw std::invalid_argument("jump spec must be an object");
            std::set<std::string_view> allowed{
                "ball", "from", "origin", "yaw", "target", "length", "width", "depth", "step",
                "paving", "section", "smooth", "entry_speed", "entry_grade", "min_grade", "max_grade",
                "thrust_scale", "sag", "target_radius", "drive_compensation",
                "wind", "bounce", "require_wind", "require_bounce", "allow_balls", "reject_balls"};
            std::size_t idx = 0, cnt = 0;
            yyjson_val *fk = nullptr, *fv = nullptr;
            yyjson_obj_foreach(jspec, idx, cnt, fk, fv) {
                if (!allowed.erase({yyjson_get_str(fk), yyjson_get_len(fk)}) || yyjson_is_null(fv))
                    throw std::invalid_argument("unknown or duplicate jump field");
            }
            const auto ball_opt = core::json_str(jspec, "ball");
            if (!ball_opt || (*ball_opt != "Wood" && *ball_opt != "Stone" && *ball_opt != "Paper"))
                throw std::invalid_argument("jump.ball must be Wood, Stone or Paper");
            auto* target_v = yyjson_obj_get(jspec, "target");
            if (!target_v) throw std::invalid_argument("jump requires world-space target [x, y, z]");
            const Vec3d target{coord(target_v, 0, 3), coord(target_v, 1, 3), coord(target_v, 2, 3)};

            const auto dest = placement(scenes, name);
            const auto from_opt = core::json_str(jspec, "from");
            if (from_opt && (yyjson_obj_get(jspec, "origin") || yyjson_obj_get(jspec, "yaw")))
                throw std::invalid_argument("jump cannot combine from with origin or yaw");

            Track track;
            track.kind = "floor";
            track.section = kit::flat_section();
            track.cap_start = true;
            track.cap_end = true;

            Vec3d local_origin{};
            double local_dx = 1.0, local_dz = 0.0;
            double width = kit::kFloorNarrow;
            double depth = kit::kFloorWall;
            double entry_grade = 0.0;
            double bank = 0.0;

            if (from_opt) {
                const std::string from_id(*from_opt);
                if (!tracks.contains(from_id) || joins.contains(from_id) || jumps.contains(from_id))
                    throw std::invalid_argument("jump.from must name a floor sweep mesh");
                auto& from = tracks.at(from_id);
                if (from.kind != "floor") throw std::invalid_argument("jump.from must be a floor sweep");
                if (!from.cap_end) throw std::invalid_argument("jump.from end port already occupied");
                const auto src = placement(scenes, from_id);
                const Station start = relative_to(from.cuts.back(), src, dest);
                local_origin = centre(start.ring);
                local_dx = start.ring.dx;
                local_dz = start.ring.dz;
                bank = start.ring.bank;
                width = start.width;
                depth = start.depth;
                entry_grade = start.slope;
                track.section = start.section.empty() ? from.section : start.section;
                track.material = from.material;
                track.auto_paving = from.auto_paving;
                track.smooth = from.smooth;
                track.cap_start = false;
                from.cap_end = false;
                next.emplace(from_id, name);
                add_joint(result, from, from.cuts.back(), src, dest);
            } else {
                if (auto* orig = yyjson_obj_get(jspec, "origin"))
                    local_origin = {coord(orig, 0, 3), coord(orig, 1, 3), coord(orig, 2, 3)};
                const double yaw = number(jspec, "yaw", 0.0) * std::numbers::pi / 180.0;
                local_dx = std::cos(yaw);
                local_dz = -std::sin(yaw);
            }

            if (yyjson_obj_get(jspec, "width")) {
                if (from_opt) throw std::invalid_argument("jump width is inherited when using from");
                width = number(jspec, "width", kit::kFloorNarrow);
            }
            if (yyjson_obj_get(jspec, "depth")) {
                if (from_opt) throw std::invalid_argument("jump depth is inherited when using from");
                depth = number(jspec, "depth", kit::kFloorWall);
            }
            if (yyjson_obj_get(jspec, "entry_grade")) {
                entry_grade = number(jspec, "entry_grade", entry_grade);
            }
            if (yyjson_obj_get(jspec, "paving")) {
                const auto style = core::json_str(jspec, "paving");
                track.auto_paving = false;
                if (style == "stone") track.material = "Floor_Top_Flat";
                else if (style == "wood") track.material = "Floor_Wood";
                else if (style == "plain") track.material = "Floor_Top_Boderless";
                else if (style == "auto") track.auto_paving = true;
                else throw std::invalid_argument("jump.paving must be stone, wood, plain or auto");
            }
            if (auto* sec = yyjson_obj_get(jspec, "section")) {
                if (from_opt) throw std::invalid_argument("jump section is inherited when using from");
                track.section = parse_floor_section(sec);
            }
            if (auto* sm = yyjson_obj_get(jspec, "smooth")) {
                if (!yyjson_is_bool(sm)) throw std::invalid_argument("jump.smooth must be a boolean");
                track.smooth = yyjson_get_bool(sm);
            }
            if (track.auto_paving && track.section != kit::flat_section())
                throw std::invalid_argument("automatic paving requires a flat jump section");
            if (width < 0.001 || depth < 0.001) throw std::invalid_argument("invalid jump width or depth");

            const double ramp_length = number(jspec, "length", 10.0);
            const double step = number(jspec, "step", 1.0);
            if (step < 0.25 || step > 5.0) throw std::invalid_argument("jump.step must be in [0.25, 5]");

            game::JumpRampQuery q;
            q.ball = std::string(*ball_opt);
            q.origin = core::transform_point_vt(local_origin, 1.0, dest.yaw, dest.position);
            q.forward = core::transform_point_vt({local_dx, 0.0, local_dz}, 1.0, dest.yaw, {});
            q.target = target;
            q.ramp_length = ramp_length;
            q.entry_speed = number(jspec, "entry_speed", 0.0);
            q.entry_grade = entry_grade;
            q.min_lip_grade = number(jspec, "min_grade", -0.35);
            q.max_lip_grade = number(jspec, "max_grade", 0.55);
            q.thrust_scale = number(jspec, "thrust_scale", game::kDefaultAirThrustScale);
            q.sag = number(jspec, "sag", 0.0);
            q.target_radius = number(jspec, "target_radius", 2.5);
            q.drive_compensation = number(jspec, "drive_compensation", 0.55);
            q.winds = parse_jump_winds(yyjson_obj_get(jspec, "wind"));
            q.bounces = parse_jump_bounces(yyjson_obj_get(jspec, "bounce"));
            q.require_wind = core::json_bool(jspec, "require_wind").value_or(false);
            q.require_bounce = core::json_bool(jspec, "require_bounce").value_or(false);
            if (q.thrust_scale < 0.0 || q.thrust_scale > 1.0)
                throw std::invalid_argument("jump.thrust_scale must be in [0, 1]");

            const auto sol = game::solve_jump_ramp(q);
            if (!sol.feasible) {
                throw std::invalid_argument("infeasible jump ramp: " + sol.reason +
                                            " (miss=" + std::to_string(sol.miss_distance) + ")");
            }

            const auto allow = parse_ball_list(yyjson_obj_get(jspec, "allow_balls"), "jump.allow_balls");
            const auto reject = parse_ball_list(yyjson_obj_get(jspec, "reject_balls"), "jump.reject_balls");
            for (const auto& b : allow) {
                if (reject.contains(b)) throw std::invalid_argument("ball cannot appear in both allow_balls and reject_balls");
            }
            for (const auto& chk : sol.ball_checks) {
                if (allow.contains(chk.ball) && !chk.feasible) {
                    throw std::invalid_argument("jump allow_balls check failed for " + chk.ball +
                                                " (miss=" + std::to_string(chk.miss_distance) + ")");
                }
                if (reject.contains(chk.ball) && chk.feasible) {
                    throw std::invalid_argument("jump reject_balls check failed: " + chk.ball + " cleared gap");
                }
            }

            const int segs = std::max(4, static_cast<int>(std::ceil(ramp_length / step)));
            double arc_len = 0.0;
            double prev_s = 0.0, prev_y = 0.0;
            for (int k = 0; k <= segs; ++k) {
                const double u = static_cast<double>(k) / static_cast<double>(segs);
                const double s = u * ramp_length;
                const double y_off = entry_grade * s + 0.5 * (sol.lip_grade - entry_grade) * s * u;
                const double slope = entry_grade + (sol.lip_grade - entry_grade) * u;
                if (k > 0) arc_len += std::hypot(s - prev_s, y_off - prev_y);
                prev_s = s;
                prev_y = y_off;
                Ring r{local_origin.x + local_dx * s, local_origin.y + y_off, local_origin.z + local_dz * s,
                       local_dx, local_dz, bank, kit::kRailGauge, kit::kRailTube, 0.0};
                track.cuts.push_back({r, arc_len, slope, width, depth, false, track.section});
            }

            const std::string jump_id = dest.name + "/jump_0";
            result.gaps.push_back({jump_id, dest.name, sol.lip_pos, target, width});
            result.jumps.push_back({
                jump_id, dest.name, sol.ball, sol.lip_pos, target, sol.landing_pos,
                sol.ramp_length, sol.entry_grade, sol.lip_grade,
                sol.entry_speed, sol.takeoff_speed, sol.flight_frames, sol.apex_y,
                sol.miss_distance, sol.speed_min, sol.speed_max,
                sol.bounces, sol.wind_steps, sol.ball_checks,
            });
            tracks.emplace(name, std::move(track));
        } catch (const std::exception& e) {
            throw std::invalid_argument("meshes." + name + ": " + e.what());
        }
    }
    for (const auto& [name, track] : tracks) {
        if (track.kind != "floor") continue;
        std::size_t gap_idx = 0;
        for (std::size_t k = 1; k < track.cuts.size(); ++k) {
            if (!track.cuts[k].gap_before) continue;
            const auto src = placement(scenes, name);
            auto world = [&](Vec3d p) { return core::transform_point_vt(p, 1, src.yaw, src.position); };
            const auto& a = track.cuts[k - 1];
            const auto& b = track.cuts[k];
            result.gaps.push_back({
                src.name + "/gap_" + std::to_string(gap_idx++),
                src.name,
                world(centre(a.ring)),
                world(centre(b.ring)),
                0.5 * (a.width + b.width),
            });
        }
    }
    phase_tracks(tracks, next);
    // Caps, connector frames and paving phase depend on the entire connected run.
    std::map<std::string, std::set<std::string>> adjacent;
    for (const auto& [from, to] : next) {
        adjacent[from].insert(to);
        adjacent[to].insert(from);
    }
    std::map<std::string, Deck> decks;
    for (const auto& [name, spec] : junctions) {
        try {
            const bool platform = yyjson_obj_get(yyjson_obj_get(meshes, name.c_str()), "platform");
            std::set<std::string_view> fields{"depth", "tolerance", "openings", "max_grade"};
            if (platform)
                fields.insert({"outline", "height", "surface", "ports", "port_blend", "paving", "flare", "cuts", "uv", "smooth", "border"});
            else
                fields.insert({"center", "ports", "core_ratio", "smooth"});
            std::size_t index, count;
            yyjson_val *field, *value;
            yyjson_obj_foreach(spec, index, count, field, value) {
                if (!fields.erase({yyjson_get_str(field), yyjson_get_len(field)}) || yyjson_is_null(value))
                    throw std::invalid_argument(platform ? "unknown or duplicate platform field"
                                                         : "unknown or duplicate junction field");
            }
            auto* center = yyjson_obj_get(spec, "center");
            auto* ports = yyjson_obj_get(spec, "ports");
            auto& deck = decks[name];
            deck.is_platform = platform;

            deck.core_ratio = number(spec, "core_ratio", 0.5);
            deck.depth = number(spec, "depth", kit::kFloorWall);
            deck.max_grade = number(spec, "max_grade", 1);
            deck.tolerance = number(spec, "tolerance", 0.025);
            const bool has_outline = yyjson_obj_get(spec, "outline") != nullptr;
            deck.port_blend = number(spec, "port_blend", (platform && !has_outline) ? 12.0 : 6.0);
            deck.flare = number(spec, "flare", 0.35);
            if (deck.tolerance < 0.001 || deck.tolerance > 0.5 || deck.depth < 0.001 ||
                deck.max_grade <= 0 || deck.max_grade > 4.0 ||
                deck.port_blend <= 0 || deck.port_blend > 200.0 ||
                deck.flare < 0.0 || deck.flare > 0.8)
                throw std::invalid_argument("invalid deck dimensions, grade, flare or tolerance");
            if (auto* sm = yyjson_obj_get(spec, "smooth")) {
                if (!yyjson_is_bool(sm)) throw std::invalid_argument("smooth must be a boolean");
                deck.smooth = yyjson_get_bool(sm);
            }
            if (platform && yyjson_obj_get(spec, "border")) {
                auto* bv = yyjson_obj_get(spec, "border");
                if (yyjson_is_bool(bv)) {
                    deck.border = yyjson_get_bool(bv) ? 0.75 : 0.0;
                } else if (yyjson_is_num(bv)) {
                    const double bw = yyjson_get_num(bv);
                    if (!std::isfinite(bw) || bw < 0.0 || bw > 5.0)
                        throw std::invalid_argument("platform border width must be in [0, 5]");
                    deck.border = bw;
                } else {
                    throw std::invalid_argument("platform border must be a boolean or width number");
                }
            }
            if (platform && yyjson_obj_get(spec, "paving")) {
                const auto style = core::json_str(spec, "paving");
                if (style == "stone") deck.material = "Floor_Top_Flat";
                else if (style == "wood") deck.material = "Floor_Wood";
                else if (style == "plain") deck.material = "Floor_Top_Boderless";
                else throw std::invalid_argument("platform paving must be stone, wood or plain");
            }
            if (platform && yyjson_obj_get(spec, "uv")) {
                auto* uv_v = yyjson_obj_get(spec, "uv");
                if (yyjson_is_str(uv_v)) {
                    const std::string_view s(yyjson_get_str(uv_v), yyjson_get_len(uv_v));
                    if (s == "world") deck.uv.mode = DeckUv::Mode::World;
                    else if (s == "port") deck.uv.mode = DeckUv::Mode::Port;
                    else throw std::invalid_argument("platform uv string must be world or port");
                } else if (yyjson_is_obj(uv_v)) {
                    std::set<std::string_view> ukeys{"align", "angle", "offset", "scale"};
                    std::size_t uk = 0, um = 0;
                    yyjson_val *kf = nullptr, *vf = nullptr;
                    yyjson_obj_foreach(uv_v, uk, um, kf, vf) {
                        if (!ukeys.erase({yyjson_get_str(kf), yyjson_get_len(kf)}) || yyjson_is_null(vf))
                            throw std::invalid_argument("unknown or duplicate platform uv field");
                    }
                    if (auto align = core::json_str(uv_v, "align")) {
                        if (align->empty()) throw std::invalid_argument("platform uv.align cannot be empty");
                        if (yyjson_obj_get(uv_v, "angle") || yyjson_obj_get(uv_v, "offset"))
                            throw std::invalid_argument("platform uv.align cannot combine with angle or offset");
                        deck.uv.mode = DeckUv::Mode::Port;
                        deck.uv.align_port = std::string(*align);
                    } else {
                        deck.uv.mode = DeckUv::Mode::Custom;
                        deck.uv.angle_deg = number(uv_v, "angle", 0.0);
                        if (auto* off = yyjson_obj_get(uv_v, "offset"))
                            deck.uv.offset = {coord(off, 0, 2), coord(off, 1, 2)};
                    }
                    if (auto* sc = yyjson_obj_get(uv_v, "scale")) {
                        if (yyjson_is_num(sc)) {
                            const double s = yyjson_get_num(sc);
                            if (!std::isfinite(s) || s <= 0.0) throw std::invalid_argument("platform uv.scale must be positive");
                            deck.uv.scale = {s, s};
                        } else if (yyjson_is_arr(sc)) {
                            deck.uv.scale = {coord(sc, 0, 2), coord(sc, 1, 2)};
                            if (deck.uv.scale.x <= 0.0 || deck.uv.scale.y <= 0.0)
                                throw std::invalid_argument("platform uv.scale components must be positive");
                        } else {
                            throw std::invalid_argument("platform uv.scale must be a number or [su, sv]");
                        }
                    }
                } else {
                    throw std::invalid_argument("platform uv must be a string or object");
                }
            }
            read_openings(deck, spec);
            if (platform) {
                auto* out = yyjson_obj_get(spec, "outline");
                if (out) {
                    if (!yyjson_is_arr(out))
                        throw std::invalid_argument("platform outline must be a polygon array");
                    deck.outline = polygon(out);
                } else if (!ports || !yyjson_is_arr(ports) || yyjson_arr_size(ports) < 2) {
                    throw std::invalid_argument("platform requires an outline polygon or at least 2 ports");
                }
                deck.auto_height = yyjson_obj_get(spec, "height") == nullptr;
                deck.center = {0, number(spec, "height", 0), 0};
                read_surface(deck, spec);
                if (auto* cuts = yyjson_obj_get(spec, "cuts")) {
                    if (!yyjson_is_arr(cuts) || yyjson_arr_size(cuts) < 1 || yyjson_arr_size(cuts) > 16)
                        throw std::invalid_argument("platform cuts must list 1 to 16 cut bands");
                    std::size_t ci = 0, cn = 0;
                    yyjson_val* cv = nullptr;
                    yyjson_arr_foreach(cuts, ci, cn, cv) {
                        if (!yyjson_is_obj(cv))
                            throw std::invalid_argument("platform cuts[" + std::to_string(ci) + "] must be an object");
                        std::set<std::string_view> ckeys{"from", "to", "width", "drop"};
                        std::size_t ck = 0, cm = 0;
                        yyjson_val *kf = nullptr, *vf = nullptr;
                        yyjson_obj_foreach(cv, ck, cm, kf, vf) {
                            if (!ckeys.erase({yyjson_get_str(kf), yyjson_get_len(kf)}) || yyjson_is_null(vf))
                                throw std::invalid_argument("platform cuts[" + std::to_string(ci) + "] has unknown field");
                        }
                        auto* from = yyjson_obj_get(cv, "from");
                        auto* to = yyjson_obj_get(cv, "to");
                        if (!from || !to || !yyjson_obj_get(cv, "width"))
                            throw std::invalid_argument("platform cuts[" + std::to_string(ci) + "] requires from, to and width");
                        DeckCut dc;
                        dc.from = {coord(from, 0, 2), coord(from, 1, 2)};
                        dc.to = {coord(to, 0, 2), coord(to, 1, 2)};
                        dc.width = number(cv, "width", 0.0);
                        dc.drop = number(cv, "drop", 0.0);
                        if (std::hypot(dc.to.x - dc.from.x, dc.to.y - dc.from.y) <= 1e-4 || dc.width <= 1e-4)
                            throw std::invalid_argument("platform cuts[" + std::to_string(ci) + "] requires distinct endpoints and positive width");
                        deck.cuts.push_back(dc);
                    }
                }
                if (!ports) {
                    if (!deck.cuts.empty()) {
                        auto dest = placement(scenes, name);
                        auto world = [&](Vec3d p) { return core::transform_point_vt(p, 1, dest.yaw, dest.position); };
                        for (std::size_t ci = 0; ci < deck.cuts.size(); ++ci) {
                            const auto [a, b] = deck_cut_gap(deck, ci);
                            const auto& c = deck.cuts[ci];
                            result.gaps.push_back({
                                dest.name + "/cut_" + std::to_string(ci),
                                dest.name,
                                world(a),
                                world(b),
                                std::hypot(c.to.x - c.from.x, c.to.y - c.from.y),
                            });
                        }
                    }
                    continue;
                }
                if (!yyjson_is_arr(ports) || yyjson_arr_size(ports) < 1 || yyjson_arr_size(ports) > 32)
                    throw std::invalid_argument("platform ports must list 1 to 32 sweep ends");
            } else {
                deck.center = {coord(center, 0, 3), coord(center, 1, 3), coord(center, 2, 3)};
                if (deck.core_ratio < 0.05 || deck.core_ratio > 0.95 ||
                    yyjson_arr_size(ports) < 3 || yyjson_arr_size(ports) > 32)
                    throw std::invalid_argument("junction needs 3 to 32 ports and valid dimensions");
            }
            auto dest = placement(scenes, name);
            yyjson_arr_foreach(ports, index, count, value) {
                const bool start = yyjson_obj_get(value, "start");
                const std::string id(core::json_str(value, start ? "start" : "end").value_or(""));
                if (yyjson_obj_size(value) != 1 || !tracks.contains(id) || joins.contains(id))
                    throw std::invalid_argument("deck port must name a sweep start or end");
                auto& track = tracks.at(id);
                auto& cap = start ? track.cap_start : track.cap_end;
                const auto& cut = start ? track.cuts.front() : track.cuts.back();
                const auto& cut_sec = cut.section.empty() ? track.section : cut.section;
                const bool flat_end = !cut_sec.empty() &&
                    std::all_of(cut_sec.begin(), cut_sec.end(), [](const auto& p) { return std::abs(p.second) <= 1e-9; });
                if (!cap || track.kind != "floor" || !flat_end)
                    throw std::invalid_argument("deck requires an unoccupied flat floor port");
                auto src = placement(scenes, id);
                auto r = relative_to(cut, src, dest).ring;
                if (std::abs(std::remainder(r.bank, 360.)) > 1e-7 || std::abs(r.frame_slope) > 1e-7)
                    throw std::invalid_argument("deck requires upright port rims");
                const auto [road_right3, road_up3] = r.axes();
                const core::Vec2d road_fwd{r.dx, r.dz};
                const core::Vec2d road_right{road_right3.x, road_right3.z};
                const double uv_v = (track.offset + cut.length * track.repeat_scale) / kit::kFloorRepeat;
                if (!start) {
                    r.dx = -r.dx;
                    r.dz = -r.dz;
                }
                deck.ports.push_back({r, start ? cut.slope : -cut.slope, cut.width, cut.depth,
                                      id, road_fwd, road_right, uv_v});
                add_joint(result, track, cut, src, dest);
                cap = false;
                adjacent[id].insert(name);
                adjacent[name].insert(id);
            }
            if (platform && !deck.cuts.empty()) {
                auto world = [&](Vec3d p) { return core::transform_point_vt(p, 1, dest.yaw, dest.position); };
                for (std::size_t ci = 0; ci < deck.cuts.size(); ++ci) {
                    const auto [a, b] = deck_cut_gap(deck, ci);
                    const auto& c = deck.cuts[ci];
                    result.gaps.push_back({
                        dest.name + "/cut_" + std::to_string(ci),
                        dest.name,
                        world(a),
                        world(b),
                        std::hypot(c.to.x - c.from.x, c.to.y - c.from.y),
                    });
                }
            }
        } catch (const std::exception& e) {
            throw std::invalid_argument("meshes." + name + ": " + e.what());
        }
    }
    std::map<std::string, std::string> inputs, keys;
    for (const auto& [name, deck] : decks)
        inputs[name] = core::canonical_json_sha256(yyjson_obj_get(meshes, name.c_str()));
    for (const auto& [name, track] : tracks)
        inputs[name] = core::canonical_json_sha256(yyjson_obj_get(meshes, name.c_str()));
    yyjson_val* scene;
    yyjson_arr_foreach(scenes, i, n, scene) {
        size_t j, count;
        yyjson_val* obj;
        yyjson_arr_foreach(yyjson_obj_get(scene, "objects"), j, count, obj) {
            auto name = core::json_str(yyjson_obj_get(obj, "mesh"), "obj");
            if (name && inputs.contains(std::string(*name)))
                inputs[std::string(*name)] += core::canonical_json_sha256(obj);
        }
    }
    for (const auto& [name, input] : inputs) {
        if (keys.contains(name)) continue;
        std::set<std::string> component;
        std::vector<std::string> pending{name};
        while (!pending.empty()) {
            auto id = pending.back();
            pending.pop_back();
            if (!component.insert(id).second) continue;
            for (const auto& neighbor : adjacent[id]) pending.push_back(neighbor);
        }
        std::string run = "tracks-v2";
        for (const auto& id : component) run += core::sha256_text(id) + core::sha256_text(inputs.at(id));
        auto key = core::sha256_text(run);
        for (const auto& id : component) keys[id] = key;
    }
    for (const auto& [name, input] : inputs) {
        try {
            evidence.mesh_key(name, keys.at(name));
            if (decks.contains(name)) {
                result.group_presets[name] = decks.at(name).material == "Floor_Wood" ? "wood_floor" : "stone_floor";
            } else {
                const auto& track = tracks.at(name);
                if (track.kind == "floor")
                    result.group_presets[name] = track.material == "Floor_Wood" ? "wood_floor" : "stone_floor";
                else if (track.kind == "beam" || track.kind == "rail")
                    result.group_presets[name] = "rail";
            }
            if (transaction.reuse(name, keys.at(name))) {
                std::ifstream file(stage / name);
                std::string line;
                while (std::getline(file, line))
                    if (line.starts_with("usemtl ")) result.materials.insert(line.substr(7));
                if (!file.eof()) throw std::runtime_error("cannot read cached materials");
            } else {
                auto mesh = decks.contains(name) ? build_deck(decks.at(name)) : render(tracks.at(name));
                if (decks.contains(name) && decks.at(name).smooth) {
                    mesh = mesh.smooth_normals();
                }
                if (!mesh.face_count() || mesh.vertex_count() > core::kMaxMeshVertices)
                    throw std::invalid_argument("empty or oversized track mesh");
                for (const auto& face : core::extract_faces(mesh))
                    if (face.material) result.materials.insert(*face.material);
                mesh.write_obj(stage / name);
            }
        } catch (const std::exception& e) {
            throw std::invalid_argument("meshes." + name + ": " + e.what());
        }
    }
    return result;
}

} // namespace btk::route::detail
