#include "btk/verify/geometry.hpp"

#include "btk/core/embedded_assets.hpp"
#include "btk/core/json_util.hpp"
#include "btk/core/project.hpp"
#include "btk/core/shadow.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <queue>
#include <set>
#include <tuple>

namespace btk::verify {

namespace {

bool is_decorative_tower(std::string_view name) noexcept {
    auto has_tok = [&](std::string_view tok) {
        auto pos = name.find(tok);
        while (pos != std::string_view::npos) {
            const bool start_ok = (pos == 0 || name[pos - 1] == '_');
            const std::size_t end = pos + tok.size();
            bool end_ok = (end == name.size());
            if (!end_ok && name[end] == '_') {
                end_ok = true;
                for (std::size_t k = end + 1; k < name.size(); ++k) {
                    if (name[k] < '0' || name[k] > '9') { end_ok = false; break; }
                }
            } else if (!end_ok) {
                end_ok = true;
                for (std::size_t k = end; k < name.size(); ++k) {
                    if (name[k] < '0' || name[k] > '9') { end_ok = false; break; }
                }
            }
            if (start_ok && end_ok) return true;
            pos = name.find(tok, pos + 1);
        }
        return false;
    };
    return has_tok("Tower") || has_tok("Floor_Columns_Top");
}

bool has_group(const btk::extract::SceneObject& obj, std::string_view grp) noexcept {
    return std::find(obj.groups.begin(), obj.groups.end(), grp) != obj.groups.end();
}

double point_to_tri_dist(
    btk::core::Vec3d p,
    btk::core::Vec3d a,
    btk::core::Vec3d b,
    btk::core::Vec3d c) noexcept {
    // Closest point on triangle ABC to P (Ericson, Real-Time Collision Detection)
    auto sub = [](btk::core::Vec3d u, btk::core::Vec3d v) { return btk::core::Vec3d{u.x - v.x, u.y - v.y, u.z - v.z}; };
    auto dot = [](btk::core::Vec3d u, btk::core::Vec3d v) { return u.x * v.x + u.y * v.y + u.z * v.z; };
    auto len = [&](btk::core::Vec3d u) { return std::sqrt(dot(u, u)); };

    const auto ab = sub(b, a);
    const auto ac = sub(c, a);
    const auto ap = sub(p, a);
    const double d1 = dot(ab, ap), d2 = dot(ac, ap);
    if (d1 <= 0.0 && d2 <= 0.0) return len(ap);

    const auto bp = sub(p, b);
    const double d3 = dot(ab, bp), d4 = dot(ac, bp);
    if (d3 >= 0.0 && d4 <= d3) return len(bp);

    const double vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
        const double v = d1 / (d1 - d3);
        return len(sub(p, {a.x + v * ab.x, a.y + v * ab.y, a.z + v * ab.z}));
    }

    const auto cp = sub(p, c);
    const double d5 = dot(ab, cp), d6 = dot(ac, cp);
    if (d6 >= 0.0 && d5 <= d6) return len(cp);

    const double vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
        const double w = d2 / (d2 - d6);
        return len(sub(p, {a.x + w * ac.x, a.y + w * ac.y, a.z + w * ac.z}));
    }

    const double va = d3 * d6 - d5 * d4;
    if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
        const double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return len(sub(p, {b.x + w * (c.x - b.x), b.y + w * (c.y - b.y), b.z + w * (c.z - b.z)}));
    }

    const double denom = 1.0 / (va + vb + vc);
    const double v = vb * denom;
    const double w = vc * denom;
    return len(sub(p, {a.x + ab.x * v + ac.x * w, a.y + ab.y * v + ac.y * w, a.z + ab.z * v + ac.z * w}));
}

} // namespace

std::string GeometryReport::to_json(bool pretty) const {
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_strcpy(doc.get(), root, "status", status.c_str());
    yyjson_mut_val* arr = yyjson_mut_arr(doc.get());
    for (const auto& f : findings) {
        yyjson_mut_val* o = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_strcpy(doc.get(), o, "kind", f.kind.c_str());
        yyjson_mut_val* w = yyjson_mut_arr(doc.get());
        yyjson_mut_arr_add_real(doc.get(), w, f.where.x);
        yyjson_mut_arr_add_real(doc.get(), w, f.where.y);
        yyjson_mut_arr_add_real(doc.get(), w, f.where.z);
        yyjson_mut_obj_add_val(doc.get(), o, "where", w);
        yyjson_mut_obj_add_strcpy(doc.get(), o, "what", f.what.c_str());
        yyjson_mut_arr_append(arr, o);
    }
    yyjson_mut_obj_add_val(doc.get(), root, "findings", arr);
    return doc.dump(pretty ? YYJSON_WRITE_PRETTY : 0);
}

GeometryReport check_geometry(const std::vector<btk::extract::SceneObject>& scene, bool strict) {
    GeometryReport rep;
    constexpr double kUpright = 0.3;
    constexpr double kEdgeRise = 1.0;
    constexpr double kSameSpot = 0.05;
    constexpr double kCovered = 0.8;
    constexpr double kCell = 0.25;
    constexpr int kHoleReach = 12;
    constexpr double kHoleLevel = 1.5;
    constexpr double kOverlap = 0.3;

    using Point = btk::core::Vec3d;
    struct Wall { Point a, b, c; };
    std::vector<Wall> walls;
    struct UprightEdge {
        std::size_t face;
        Point lo, hi;
        double y0, y1;
        double x, z;
        std::string obj;
    };
    std::map<std::pair<int64_t, int64_t>, std::vector<UprightEdge>> wall_cols;
    // Keep the face reference: two objects can own the exact same cell
    // centre on a diagonal seam without sharing any floor area.
    struct Sample { double y; const std::string* name; std::size_t face; };
    std::vector<btk::core::ShadowTri3> faces;
    std::map<std::pair<int64_t, int64_t>, std::vector<Sample>> tops;
    int64_t min_ix = std::numeric_limits<int64_t>::max(), max_ix = std::numeric_limits<int64_t>::min();
    int64_t min_iz = std::numeric_limits<int64_t>::max(), max_iz = std::numeric_limits<int64_t>::min();

    for (const auto& obj : scene) {
        if (!has_group(obj, "Phys_Floors") || obj.packed.empty() || is_decorative_tower(obj.name)) continue;
        const auto& pos = obj.packed.positions;
        const std::size_t n_tris = pos.size() / 9;
        for (std::size_t t = 0; t < n_tris; ++t) {
            const float* p = pos.data() + t * 9;
            const btk::core::Vec3d a{p[0], p[1], p[2]};
            const btk::core::Vec3d b{p[3], p[4], p[5]};
            const btk::core::Vec3d c{p[6], p[7], p[8]};
            const double ux = b.x - a.x, uy = b.y - a.y, uz = b.z - a.z;
            const double vx = c.x - a.x, vy = c.y - a.y, vz = c.z - a.z;
            const double nx = uy * vz - uz * vy;
            const double ny = uz * vx - ux * vz;
            const double nz = ux * vy - uy * vx;
            const double nlen = std::sqrt(nx * nx + ny * ny + nz * nz);
            if (nlen <= 1e-9) continue;
            double uny = ny / nlen;
            if (obj.packed.normals.size() == pos.size()) {
                const float* ns = obj.packed.normals.data() + t * 9;
                if (nx * (ns[0]+ns[3]+ns[6]) + ny * (ns[1]+ns[4]+ns[7]) + nz * (ns[2]+ns[5]+ns[8]) < 0)
                    uny = -uny;
            }

            if (std::abs(uny) <= kUpright) {
                walls.push_back({a, b, c});
                const std::array<std::pair<btk::core::Vec3d, btk::core::Vec3d>, 3> edges = {{
                    {a, b}, {b, c}, {c, a},
                }};
                for (const auto& [e0, e1] : edges) {
                    if (std::abs(e1.y - e0.y) > kEdgeRise &&
                        std::hypot(e1.x - e0.x, e1.z - e0.z) < kSameSpot) {
                        const double mx = 0.5 * (e0.x + e1.x);
                        const double mz = 0.5 * (e0.z + e1.z);
                        const int64_t cx = static_cast<int64_t>(std::llround(mx / kSameSpot));
                        const int64_t cz = static_cast<int64_t>(std::llround(mz / kSameSpot));
                        wall_cols[{cx, cz}].push_back({walls.size() - 1, e0.y < e1.y ? e0 : e1, e0.y < e1.y ? e1 : e0, std::min(e0.y, e1.y), std::max(e0.y, e1.y), mx, mz, obj.name});
                    }
                }
            } else if (uny >= kUpright) {
                // Upward/horizontal floor face: rasterize onto 0.25u XZ cells (cap huge tris)
                const double x0 = std::min({a.x, b.x, c.x}), x1 = std::max({a.x, b.x, c.x});
                const double z0 = std::min({a.z, b.z, c.z}), z1 = std::max({a.z, b.z, c.z});
                const int64_t ix0 = static_cast<int64_t>(std::floor(x0 / kCell));
                const int64_t ix1 = static_cast<int64_t>(std::floor(x1 / kCell));
                const int64_t iz0 = static_cast<int64_t>(std::floor(z0 / kCell));
                const int64_t iz1 = static_cast<int64_t>(std::floor(z1 / kCell));
                if ((ix1 - ix0 + 1) * (iz1 - iz0 + 1) > 40000) continue;
                const double denom = (b.z - c.z) * (a.x - c.x) + (c.x - b.x) * (a.z - c.z);
                if (std::abs(denom) <= 1e-12) continue;
                const double inv = 1.0 / denom;
                faces.push_back({a, b, c});
                for (int64_t ix = ix0; ix <= ix1; ++ix) {
                    const double px = (static_cast<double>(ix) + 0.5) * kCell;
                    for (int64_t iz = iz0; iz <= iz1; ++iz) {
                        const double pz = (static_cast<double>(iz) + 0.5) * kCell;
                        const double l1 = ((b.z - c.z) * (px - c.x) + (c.x - b.x) * (pz - c.z)) * inv;
                        const double l2 = ((c.z - a.z) * (px - c.x) + (a.x - c.x) * (pz - c.z)) * inv;
                        const double l3 = 1.0 - l1 - l2;
                        if (l1 >= -1e-5 && l2 >= -1e-5 && l3 >= -1e-5) {
                            const double py = l1 * a.y + l2 * b.y + l3 * c.y;
                            tops[{ix, iz}].push_back({py, &obj.name, faces.size() - 1});
                            min_ix = std::min(min_ix, ix); max_ix = std::max(max_ix, ix);
                            min_iz = std::min(min_iz, iz); max_iz = std::max(max_iz, iz);
                        }
                    }
                }
            }
        }
    }

    // A wall may meet the middle of a wider face at a T-junction. Clip the
    // upright segment against the other faces, as in verify/geometry.py.
    using Intervals = std::vector<std::pair<double, double>>;
    auto covered = [](Intervals& spans) {
        std::sort(spans.begin(), spans.end());
        double total = 0, end = -std::numeric_limits<double>::infinity();
        for (auto [lo, hi] : spans) {
            total += std::max(0.0, hi - std::max(lo, end));
            end = std::max(end, hi);
        }
        return total;
    };
    auto sub = [](Point a, Point b) { return Point{a.x-b.x, a.y-b.y, a.z-b.z}; };
    auto dot = [](Point a, Point b) { return a.x*b.x + a.y*b.y + a.z*b.z; };
    for (const auto& [_, edges] : wall_cols) {
        for (const auto& e : edges) {
            Intervals spans;
            bool stacked = false;
            for (const auto& other : edges) {
                if (&other == &e) continue;
                if (std::abs(other.y1 - e.y0) < kSameSpot || std::abs(other.y0 - e.y1) < kSameSpot) stacked = true;
                const auto lo = std::max(e.y0, other.y0), hi = std::min(e.y1, other.y1);
                if (lo < hi) spans.emplace_back(lo, hi);
            }
            if (stacked || covered(spans) > kCovered * (e.y1 - e.y0)) continue;
            spans.clear();
            for (const auto& f : walls) {
                if (&f == &walls[e.face]) continue;
                const auto [a, b, c] = f;
                if (std::min({a.x,b.x,c.x}) > e.x + 2*kSameSpot || std::max({a.x,b.x,c.x}) < e.x - 2*kSameSpot ||
                    std::min({a.z,b.z,c.z}) > e.z + 2*kSameSpot || std::max({a.z,b.z,c.z}) < e.z - 2*kSameSpot ||
                    std::min({a.y,b.y,c.y}) > e.y1 || std::max({a.y,b.y,c.y}) < e.y0) continue;
                const auto u = sub(b,a), v = sub(c,a);
                const Point n{u.y*v.z-u.z*v.y, u.z*v.x-u.x*v.z, u.x*v.y-u.y*v.x};
                const double uu = dot(u,u), uv = dot(u,v), vv = dot(v,v);
                const double den = uu*vv - uv*uv;
                if (den <= 1e-12) continue;
                const double distance = kSameSpot * std::sqrt(dot(n,n));
                auto limits = [&](Point p) {
                    const auto w = sub(p,a);
                    const double s = (dot(w,u)*vv-dot(w,v)*uv)/den;
                    const double r = (dot(w,v)*uu-dot(w,u)*uv)/den;
                    return std::array{s+1e-7, r+1e-7, 1-s-r+1e-7, distance-dot(w,n), distance+dot(w,n)};
                };
                const auto l = limits(e.lo), h = limits(e.hi);
                double lo = 0, hi = 1;
                for (std::size_t k = 0; k < l.size(); ++k) {
                    if (l[k] < 0 && h[k] < 0) { hi = 0; break; }
                    if (l[k] < 0) lo = std::max(lo, -l[k] / (h[k] - l[k]));
                    else if (h[k] < 0) hi = std::min(hi, l[k] / (l[k] - h[k]));
                }
                if (lo < hi) spans.emplace_back(lo,hi);
            }
            if (covered(spans) > kCovered) continue;
            rep.findings.push_back({"open wall", {e.x, 0.5*(e.y0+e.y1), e.z}, e.obj});
            break;
        }
    }

    // 2. Overlaps check (distinct objects sharing 0.25u cell with |y1 - y2| < 0.3)
    std::set<std::pair<std::string, std::string>> reported_pairs;
    for (const auto& [cell, list] : tops) {
        if (list.size() < 2) continue;
        for (std::size_t i = 0; i < list.size(); ++i) {
            for (std::size_t j = i + 1; j < list.size(); ++j) {
                if (*list[i].name == *list[j].name) continue;
                if (std::abs(list[i].y - list[j].y) < kOverlap) {
                    auto pair = std::minmax(*list[i].name, *list[j].name);
                    if (reported_pairs.contains(pair)) continue;
                    auto poly = btk::core::xz_tri_intersection(faces[list[i].face], faces[list[j].face]);
                    if (btk::core::xz_poly_area(poly) <= 1e-8) continue;
                    if (reported_pairs.insert(pair).second) {
                        rep.findings.push_back(GeometryFinding{
                            "overlap",
                            {(static_cast<double>(cell.first) + 0.5) * kCell,
                             0.5 * (list[i].y + list[j].y),
                             (static_cast<double>(cell.second) + 0.5) * kCell},
                            pair.first + " / " + pair.second});
                    }
                }
            }
        }
    }

    // 3. Holes check (small enclosed empty cells bounded on all 4 cardinal dirs within 12 cells & 1.5u)
    if (!tops.empty() && (max_ix - min_ix) <= 1000 && (max_iz - min_iz) <= 1000) {
        std::set<std::pair<int64_t, int64_t>> hole_cells;
        auto cell_max_y = [&](int64_t ix, int64_t iz) -> std::optional<double> {
            auto it = tops.find({ix, iz});
            if (it == tops.end() || it->second.empty()) return std::nullopt;
            double my = it->second[0].y;
            for (const auto& sample : it->second) my = std::max(my, sample.y);
            return my;
        };
        for (const auto& [cell, _] : tops) {
            for (auto [dx, dz] : std::array<std::pair<int64_t, int64_t>, 4>{{{1, 0}, {-1, 0}, {0, 1}, {0, -1}}}) {
                const int64_t nx = cell.first + dx, nz = cell.second + dz;
                if (tops.contains({nx, nz}) || hole_cells.contains({nx, nz})) continue;
                double ys[4]{};
                bool all4 = true;
                const std::array<std::pair<int64_t, int64_t>, 4> dirs{{{1, 0}, {-1, 0}, {0, 1}, {0, -1}}};
                for (int d = 0; d < 4; ++d) {
                    bool hit = false;
                    for (int s = 1; s <= kHoleReach; ++s) {
                        if (auto yv = cell_max_y(nx + dirs[d].first * s, nz + dirs[d].second * s); yv.has_value()) {
                            ys[d] = *yv;
                            hit = true;
                            break;
                        }
                    }
                    if (!hit) { all4 = false; break; }
                }
                if (all4) {
                    const double ylo = std::min({ys[0], ys[1], ys[2], ys[3]});
                    const double yhi = std::max({ys[0], ys[1], ys[2], ys[3]});
                    if (yhi - ylo <= kHoleLevel) hole_cells.insert({nx, nz});
                }
            }
        }
        std::set<std::pair<int64_t, int64_t>> visited;
        for (const auto& start : hole_cells) {
            if (!visited.insert(start).second) continue;
            std::queue<std::pair<int64_t, int64_t>> q;
            q.push(start);
            double sx = 0.0, sz = 0.0;
            int cnt = 0;
            while (!q.empty()) {
                auto c = q.front(); q.pop();
                sx += (static_cast<double>(c.first) + 0.5) * kCell;
                sz += (static_cast<double>(c.second) + 0.5) * kCell;
                ++cnt;
                for (auto [dx, dz] : std::array<std::pair<int64_t, int64_t>, 4>{{{1, 0}, {-1, 0}, {0, 1}, {0, -1}}}) {
                    std::pair<int64_t, int64_t> nb{c.first + dx, c.second + dz};
                    if (hole_cells.contains(nb) && visited.insert(nb).second) q.push(nb);
                }
            }
            rep.findings.push_back(GeometryFinding{
                "hole", {sx / cnt, 0.0, sz / cnt},
                "enclosed floor gap (" + std::to_string(cnt) + " cells)"});
        }
    }

    if (!rep.findings.empty()) rep.status = strict ? "failed" : "review";
    return rep;
}

std::string ClearanceReport::to_json(bool pretty) const {
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_strcpy(doc.get(), root, "status", status.c_str());
    yyjson_mut_obj_add_uint(doc.get(), root, "rail_segments", rail_segments);
    yyjson_mut_obj_add_uint(doc.get(), root, "floor_passages", floor_passages);
    yyjson_mut_val* farr = yyjson_mut_arr(doc.get());
    for (const auto& f : findings) {
        yyjson_mut_val* o = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_strcpy(doc.get(), o, "owner", f.owner.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), o, "rule", f.rule.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), o, "obstacle", f.obstacle.c_str());
        yyjson_mut_obj_add_real(doc.get(), o, "penetration", f.penetration);
        yyjson_mut_obj_add_strcpy(doc.get(), o, "severity", f.severity.c_str());
        yyjson_mut_arr_append(farr, o);
    }
    yyjson_mut_obj_add_val(doc.get(), root, "findings", farr);
    return doc.dump(pretty ? YYJSON_WRITE_PRETTY : 0);
}

ClearanceReport check_clearance(
    const std::vector<btk::extract::SceneObject>& scene,
    const btk::route::RouteLayout& layout) {
    ClearanceReport rep;
    constexpr double kBallR = 2.0;
    constexpr double kTol = 0.05;

    // Collect solid stopper/block triangles
    struct SolidTri {
        btk::core::Vec3d a, b, c;
        std::string obj;
    };
    std::vector<SolidTri> solids;
    for (const auto& obj : scene) {
        if (!has_group(obj, "Phys_FloorStopper")) continue;
        const auto& pos = obj.packed.positions;
        for (std::size_t t = 0; t + 8 < pos.size(); t += 9) {
            solids.push_back({{pos[t], pos[t + 1], pos[t + 2]},
                              {pos[t + 3], pos[t + 4], pos[t + 5]},
                              {pos[t + 6], pos[t + 7], pos[t + 8]},
                              obj.name});
        }
    }

    for (std::size_t si = 0; si < layout.sectors.size(); ++si) {
        for (const auto& run : layout.sectors[si].rails.runs) {
            for (std::size_t k = 0; k + 1 < run.rings.size(); ++k) {
                ++rep.rail_segments;
                const auto& r0 = run.rings[k];
                const auto& r1 = run.rings[k + 1];
                const btk::core::Vec3d mid{0.5 * (r0.x + r1.x), 0.5 * (r0.y + r1.y) + kBallR, 0.5 * (r0.z + r1.z)};
                for (const auto& st : solids) {
                    const double d = point_to_tri_dist(mid, st.a, st.b, st.c);
                    if (d < kBallR - kTol) {
                        rep.findings.push_back(ClearanceFinding{
                            "sector_" + std::to_string(si + 1) + "/rail",
                            "ball clearance", st.obj, kBallR - d, "review", mid});
                        break;
                    }
                }
            }
        }
    }
    rep.floor_passages = layout.points3d.size();

    bool has_err = false;
    for (const auto& f : rep.findings) {
        if (f.severity == "error") has_err = true;
    }
    if (has_err) rep.status = "failed";
    else if (!rep.findings.empty()) rep.status = "review";
    return rep;
}

std::string ResourceReport::to_json(bool pretty) const {
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_strcpy(doc.get(), root, "status", status.c_str());
    yyjson_mut_obj_add_uint(doc.get(), root, "count", resource_count);
    yyjson_mut_obj_add_uint(doc.get(), root, "instances", instance_count);
    yyjson_mut_obj_add_bool(doc.get(), root, "native_sources_checked", native_sources_checked);
    if (!scope.empty()) yyjson_mut_obj_add_strcpy(doc.get(), root, "scope", scope.c_str());
    yyjson_mut_val* farr = yyjson_mut_arr(doc.get());
    for (const auto& f : findings) {
        yyjson_mut_val* o = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_strcpy(doc.get(), o, "kind", f.kind.c_str());
        if (!f.resource.empty()) yyjson_mut_obj_add_strcpy(doc.get(), o, "resource", f.resource.c_str());
        if (!f.object.empty()) yyjson_mut_obj_add_strcpy(doc.get(), o, "object", f.object.c_str());
        if (!f.instance.empty()) yyjson_mut_obj_add_strcpy(doc.get(), o, "instance", f.instance.c_str());
        if (!f.part.empty()) yyjson_mut_obj_add_strcpy(doc.get(), o, "part", f.part.c_str());
        if (!f.file.empty()) yyjson_mut_obj_add_strcpy(doc.get(), o, "file", f.file.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), o, "reason", f.reason.c_str());
        yyjson_mut_arr_append(farr, o);
    }
    yyjson_mut_obj_add_val(doc.get(), root, "findings", farr);
    return doc.dump(pretty ? YYJSON_WRITE_PRETTY : 0);
}

ResourceReport check_resources(
    const std::filesystem::path& project_dir,
    const std::optional<std::filesystem::path>& game_dir) {
    ResourceReport rep;
    rep.native_sources_checked = game_dir.has_value();
    const auto res_path = project_dir / "resources.json";
    if (!std::filesystem::is_regular_file(res_path)) {
        rep.status = "unavailable";
        return rep;
    }

    bool native_assets = false;
    bool any_runtime_variant = false;
    auto push_finding = [&](std::string kind, std::string file, std::string reason,
                            std::string resource = {}, std::string object = {},
                            std::string instance = {}, std::string part = {}) {
        rep.findings.push_back(ResourceFinding{
            std::move(kind), std::move(file), std::move(reason),
            std::move(resource), std::move(object), std::move(instance), std::move(part)});
    };

    try {
        auto doc = btk::core::JsonDoc::parse_file(res_path);
        yyjson_val* root = doc.root();
        if (btk::core::json_int(root, "schema_version").value_or(0) != 1) {
            push_finding("schema", "resources.json", "expected schema_version == 1");
        }
        native_assets = btk::core::json_bool(root, "native_assets").value_or(false);
        if (auto sc = btk::core::json_str(root, "scope"); sc.has_value()) {
            rep.scope = std::string(*sc);
        }

        if (yyjson_val* unb = yyjson_obj_get(root, "unbound_native_objects"); unb && yyjson_is_arr(unb)) {
            std::size_t ui = 0, um = 0;
            yyjson_val* uv = nullptr;
            yyjson_arr_foreach(unb, ui, um, uv) {
                const std::string obj_name = yyjson_is_str(uv)
                    ? std::string(yyjson_get_str(uv), yyjson_get_len(uv))
                    : std::string();
                push_finding("unbound native object", "", "unbound native object: " + obj_name, "", obj_name);
            }
        }

        if (yyjson_val* res_map = yyjson_obj_get(root, "resources"); res_map && yyjson_is_obj(res_map)) {
            rep.resource_count = yyjson_obj_size(res_map);
            std::optional<btk::core::JsonDoc> cat_doc;
            yyjson_val* cat_resources = nullptr;
            if (auto cat_txt = btk::core::load_asset_text("data/resource_catalog.json"); cat_txt.has_value()) {
                cat_doc.emplace(btk::core::JsonDoc::parse(*cat_txt));
                cat_resources = yyjson_obj_get(cat_doc->root(), "resources");
            }

            std::size_t ri = 0, rm = 0;
            yyjson_val *rk = nullptr, *rv = nullptr;
            yyjson_obj_foreach(res_map, ri, rm, rk, rv) {
                const std::string rname(yyjson_get_str(rk), yyjson_get_len(rk));
                yyjson_val* native = yyjson_obj_get(rv, "native");
                if (!native || yyjson_is_null(native)) {
                    if (native_assets) {
                        push_finding("missing native provenance", "", rname + ": missing native provenance", rname);
                    }
                    continue;
                }
                if (!yyjson_is_obj(native)) {
                    push_finding("extracted assets", "", rname + ": invalid native provenance object", rname);
                    continue;
                }

                // check_export parity (`ballance/game/resources.py`)
                yyjson_val* desc = cat_resources ? yyjson_obj_getn(cat_resources, rname.data(), rname.size()) : nullptr;
                if (!desc || !yyjson_is_obj(desc)) {
                    push_finding("extracted assets", "", rname + ": unknown resource in catalog", rname);
                } else {
                    const std::string desc_sha = btk::core::canonical_json_sha256(desc);
                    const auto rec_sha = btk::core::json_str(native, "description_sha256").value_or("");
                    if (rec_sha != desc_sha) {
                        push_finding("extracted assets", "",
                                     rname + ": resource description changed; refresh the extracted resources", rname);
                    } else {
                        std::set<std::string> expected_assets;
                        std::set<std::string> expected_sources;
                        if (yyjson_val* parts = yyjson_obj_get(desc, "parts"); parts && yyjson_is_arr(parts)) {
                            std::size_t pi = 0, pm = 0;
                            yyjson_val* pv = nullptr;
                            yyjson_arr_foreach(parts, pi, pm, pv) {
                                if (auto pnm = btk::core::json_str(pv, "name"); pnm.has_value()) {
                                    expected_assets.insert(std::string(*pnm) + ".obj");
                                    expected_assets.insert(std::string(*pnm) + ".mtl");
                                }
                                if (yyjson_val* ext = yyjson_obj_get(pv, "extract"); ext && yyjson_is_obj(ext)) {
                                    if (auto ef = btk::core::json_str(ext, "file"); ef.has_value()) {
                                        expected_sources.emplace(*ef);
                                    }
                                }
                            }
                        }
                        if (yyjson_val* rt = yyjson_obj_get(desc, "runtime"); rt && yyjson_is_obj(rt)) {
                            if (auto tpl = btk::core::json_str(rt, "template"); tpl.has_value()) {
                                expected_sources.emplace(*tpl);
                            }
                            if (yyjson_val* deps = yyjson_obj_get(rt, "dependencies"); deps && yyjson_is_arr(deps)) {
                                std::size_t di = 0, dm = 0;
                                yyjson_val* dv = nullptr;
                                yyjson_arr_foreach(deps, di, dm, dv) {
                                    if (yyjson_is_str(dv)) {
                                        expected_sources.emplace(yyjson_get_str(dv), yyjson_get_len(dv));
                                    }
                                }
                            }
                        }

                        std::set<std::string> actual_assets;
                        if (yyjson_val* assets_obj = yyjson_obj_get(native, "assets"); assets_obj && yyjson_is_obj(assets_obj)) {
                            std::size_t ai = 0, am = 0;
                            yyjson_val *ak = nullptr, *av = nullptr;
                            yyjson_obj_foreach(assets_obj, ai, am, ak, av) {
                                actual_assets.emplace(yyjson_get_str(ak), yyjson_get_len(ak));
                            }
                        }
                        std::set<std::string> actual_sources;
                        if (yyjson_val* src_obj = yyjson_obj_get(native, "sources"); src_obj && yyjson_is_obj(src_obj)) {
                            std::size_t si = 0, sm = 0;
                            yyjson_val *sk = nullptr, *sv = nullptr;
                            yyjson_obj_foreach(src_obj, si, sm, sk, sv) {
                                actual_sources.emplace(yyjson_get_str(sk), yyjson_get_len(sk));
                            }
                        }

                        if (actual_assets != expected_assets || actual_sources != expected_sources) {
                            push_finding("extracted assets", "",
                                         rname + ": incomplete resource extraction record; refresh resources", rname);
                        } else if (yyjson_val* assets_obj = yyjson_obj_get(native, "assets");
                                   assets_obj && yyjson_is_obj(assets_obj)) {
                            std::size_t ai = 0, am = 0;
                            yyjson_val *ak = nullptr, *av = nullptr;
                            yyjson_obj_foreach(assets_obj, ai, am, ak, av) {
                                const std::string fname(yyjson_get_str(ak), yyjson_get_len(ak));
                                const std::string want = yyjson_is_str(av)
                                    ? std::string(yyjson_get_str(av), yyjson_get_len(av))
                                    : std::string();
                                const auto fpath = project_dir / fname;
                                if (!std::filesystem::is_regular_file(fpath) ||
                                    btk::core::sha256_file(fpath) != want) {
                                    push_finding("extracted assets", fname,
                                                 rname + ": extracted asset changed or missing: " + fname + "; refresh resources",
                                                 rname);
                                }
                            }
                        }
                    }
                }

                if (game_dir.has_value()) {
                    if (yyjson_val* sources = yyjson_obj_get(native, "sources"); sources && yyjson_is_obj(sources)) {
                        std::size_t si = 0, sm = 0;
                        yyjson_val *sk = nullptr, *sv = nullptr;
                        yyjson_obj_foreach(sources, si, sm, sk, sv) {
                            const std::string fname(yyjson_get_str(sk), yyjson_get_len(sk));
                            const std::string want = yyjson_is_str(sv)
                                ? std::string(yyjson_get_str(sv), yyjson_get_len(sv))
                                : std::string();
                            const auto src_path = *game_dir / fname;
                            if (!std::filesystem::is_regular_file(src_path) ||
                                btk::core::sha256_file(src_path) != want) {
                                push_finding("native source changed or missing", fname,
                                             rname + ": native source changed or missing: " + fname, rname);
                            }
                        }
                    }
                }
            }
        }

        if (yyjson_val* inst = yyjson_obj_get(root, "instances"); inst && yyjson_is_arr(inst)) {
            rep.instance_count = yyjson_arr_size(inst);
            std::size_t ii = 0, im = 0;
            yyjson_val* iv = nullptr;
            yyjson_arr_foreach(inst, ii, im, iv) {
                const std::string rname(btk::core::json_str(iv, "resource").value_or(""));
                const std::string iid(btk::core::json_str(iv, "id").value_or(""));
                if (yyjson_val* rv = yyjson_obj_get(iv, "runtime_variant"); rv && !yyjson_is_null(rv)) {
                    if (yyjson_is_str(rv) ? (yyjson_get_len(rv) > 0) : (!yyjson_is_bool(rv) || yyjson_get_bool(rv))) {
                        any_runtime_variant = true;
                    }
                }
                if (yyjson_val* comps = yyjson_obj_get(iv, "components"); comps && yyjson_is_arr(comps)) {
                    std::size_t ci = 0, cm = 0;
                    yyjson_val* cv = nullptr;
                    yyjson_arr_foreach(comps, ci, cm, cv) {
                        if (btk::core::json_str(cv, "status") == "missing") {
                            const std::string part(btk::core::json_str(cv, "part").value_or(""));
                            push_finding("missing component", "", rname + ": missing component " + part,
                                         rname, "", iid, part);
                        }
                    }
                }
            }
        }
    } catch (const std::exception& ex) {
        push_finding("parse_error", "resources.json", ex.what());
    }

    const auto dyn_path = project_dir / "native_dynamics.json";
    if (any_runtime_variant && !std::filesystem::is_regular_file(dyn_path)) {
        push_finding("missing native dynamics bundle", "native_dynamics.json", "missing native dynamics bundle");
    }
    if (std::filesystem::is_regular_file(dyn_path)) {
        try {
            auto ddoc = btk::core::JsonDoc::parse_file(dyn_path);
            if (yyjson_val* files = yyjson_obj_get(ddoc.root(), "files"); files && yyjson_is_obj(files)) {
                std::size_t i = 0, m = 0;
                yyjson_val* k = nullptr;
                yyjson_val* v = nullptr;
                yyjson_obj_foreach(files, i, m, k, v) {
                    const std::string rel(yyjson_get_str(k), yyjson_get_len(k));
                    const std::string want = yyjson_is_str(v)
                        ? std::string(yyjson_get_str(v), yyjson_get_len(v))
                        : std::string();
                    const auto full = project_dir / rel;
                    if (!std::filesystem::is_regular_file(full) || btk::core::sha256_file(full) != want) {
                        push_finding("native dynamics changed or missing", rel, "referenced by native_dynamics.json");
                    }
                }
            }
            if (game_dir.has_value()) {
                if (yyjson_val* sources = yyjson_obj_get(ddoc.root(), "sources"); sources && yyjson_is_obj(sources)) {
                    std::size_t i = 0, m = 0;
                    yyjson_val* k = nullptr;
                    yyjson_val* v = nullptr;
                    yyjson_obj_foreach(sources, i, m, k, v) {
                        const std::string rel(yyjson_get_str(k), yyjson_get_len(k));
                        const std::string want = yyjson_is_str(v)
                            ? std::string(yyjson_get_str(v), yyjson_get_len(v))
                            : std::string();
                        const auto full = *game_dir / rel;
                        if (!std::filesystem::is_regular_file(full) || btk::core::sha256_file(full) != want) {
                            push_finding("native dynamics source changed", rel,
                                         "native dynamics source changed or missing: " + rel);
                        }
                    }
                }
            }
        } catch (const std::exception& ex) {
            push_finding("parse_error", "native_dynamics.json", ex.what());
        }
    }

    if (!rep.findings.empty()) {
        rep.status = "failed";
    } else if (!native_assets || !game_dir.has_value()) {
        rep.status = "review";
    } else {
        rep.status = "passed";
    }
    return rep;
}

} // namespace btk::verify
