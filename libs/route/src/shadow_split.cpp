#include "btk/route/shadow_split.hpp"

#include "btk/core/embedded_assets.hpp"
#include "btk/core/json_util.hpp"
#include "btk/game/catalog.hpp"
#include "btk/route/layout.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <limits>
#include <map>
#include <set>

namespace btk::route {

namespace {

ShadowRules load_shadow_rules() noexcept {
    ShadowRules r;
    try {
        const auto& sr = btk::game::catalog().shadow_rules;
        if (auto it = sr.find("pad"); it != sr.end()) r.pad = it->second;
        if (auto it = sr.find("vertical_gap"); it != sr.end()) r.vertical_gap = it->second;
        if (auto it = sr.find("height_band"); it != sr.end()) r.height_band = it->second;
        if (auto it = sr.find("ball_height"); it != sr.end()) r.ball_height = it->second;
        if (auto it = sr.find("tall_slab_height"); it != sr.end()) r.tall_slab_height = it->second;
        if (auto it = sr.find("clip_eps"); it != sr.end()) r.clip_eps = it->second;
    } catch (...) {
    }
    return r;
}

bool xz_overlap(const Box6& a, const Box6& b, double pad) noexcept {
    return (std::min(a[1], b[1]) - std::max(a[0], b[0]) > -pad) &&
           (std::min(a[5], b[5]) - std::max(a[4], b[4]) > -pad);
}

bool vertical_overlap_boxes(const Box6& a, const Box6& b, const ShadowRules& r) noexcept {
    return xz_overlap(a, b, r.pad) &&
           (std::abs(a[3] - b[3]) > r.vertical_gap || std::abs(a[2] - b[2]) > r.vertical_gap);
}

Box6 union_box(const Box6& a, const Box6& b) noexcept {
    return {
        std::min(a[0], b[0]),
        std::max(a[1], b[1]),
        std::min(a[2], b[2]),
        std::max(a[3], b[3]),
        std::min(a[4], b[4]),
        std::max(a[5], b[5]),
    };
}

std::optional<Box6> triangles_bbox(const std::vector<btk::core::Triangle>& tris) noexcept {
    if (tris.empty()) return std::nullopt;
    Box6 bb{
        std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity(),
        std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity(),
        std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity(),
    };
    for (const auto& t : tris) {
        for (const auto& p : t.points) {
            bb[0] = std::min(bb[0], p.x);
            bb[1] = std::max(bb[1], p.x);
            bb[2] = std::min(bb[2], p.y);
            bb[3] = std::max(bb[3], p.y);
            bb[4] = std::min(bb[4], p.z);
            bb[5] = std::max(bb[5], p.z);
        }
    }
    return bb;
}

bool is_upward_tri(const btk::core::ShadowTri3& t) noexcept {
    const auto cr = btk::core::v_cross(
        btk::core::v_sub(t[1], t[0]),
        btk::core::v_sub(t[2], t[0]));
    const double ln = btk::core::v_len(cr);
    return ln > 1e-6 && (cr.y / ln) > 0.5;
}

void append_tri(btk::core::MeshBuilder& mesh, const btk::core::Triangle& tri) {
    const auto mat = tri.material.value_or("Floor_Top_Boderless");
    const auto cr = btk::core::v_cross(
        btk::core::v_sub(tri.points[1], tri.points[0]),
        btk::core::v_sub(tri.points[2], tri.points[0]));
    const auto facing = btk::core::obj_unit(cr);
    auto make_c = [&](std::size_t i) -> btk::core::MeshCorner {
        return {
            tri.points[i],
            tri.uvs.has_value() ? (*tri.uvs)[i] : btk::core::Vec2d{0.0, 0.0},
            tri.normals.has_value() ? std::optional<btk::core::Vec3d>((*tri.normals)[i]) : std::nullopt,
        };
    };
    mesh.add_triangle(mat, facing, make_c(0), make_c(1), make_c(2));
}

btk::core::MeshBuilder build_mesh_from_tris(const std::vector<btk::core::Triangle>& tris) {
    btk::core::MeshBuilder mb;
    for (const auto& t : tris) append_tri(mb, t);
    return mb;
}

std::pair<std::vector<btk::core::Triangle>, std::vector<btk::core::Triangle>>
clip_triangle_by_plane(const btk::core::Triangle& tri, int axis, double cut) {
    const double ds[3] = {
        tri.points[0][static_cast<std::size_t>(axis)] - cut,
        tri.points[1][static_cast<std::size_t>(axis)] - cut,
        tri.points[2][static_cast<std::size_t>(axis)] - cut,
    };
    if (ds[0] <= 1e-6 && ds[1] <= 1e-6 && ds[2] <= 1e-6) {
        return {{tri}, {}};
    }
    if (ds[0] >= -1e-6 && ds[1] >= -1e-6 && ds[2] >= -1e-6) {
        return {{}, {tri}};
    }

    struct Corner {
        btk::core::Vec3d p{};
        btk::core::Vec2d uv{};
        btk::core::Vec3d n{};
        bool has_n = false;
    };
    Corner corners[3];
    for (int i = 0; i < 3; ++i) {
        corners[i].p = tri.points[static_cast<std::size_t>(i)];
        corners[i].uv = tri.uvs ? (*tri.uvs)[static_cast<std::size_t>(i)] : btk::core::Vec2d{0.0, 0.0};
        if (tri.normals) {
            corners[i].n = (*tri.normals)[static_cast<std::size_t>(i)];
            corners[i].has_n = true;
        }
    }

    auto interp = [&](const Corner& a, const Corner& b, double t) -> Corner {
        Corner c;
        c.p = {
            a.p.x + t * (b.p.x - a.p.x),
            a.p.y + t * (b.p.y - a.p.y),
            a.p.z + t * (b.p.z - a.p.z),
        };
        c.p[static_cast<std::size_t>(axis)] = cut;
        c.uv = {a.uv.x + t * (b.uv.x - a.uv.x), a.uv.y + t * (b.uv.y - a.uv.y)};
        if (a.has_n && b.has_n) {
            c.n = btk::core::obj_unit({
                a.n.x + t * (b.n.x - a.n.x),
                a.n.y + t * (b.n.y - a.n.y),
                a.n.z + t * (b.n.z - a.n.z),
            }, a.n);
            c.has_n = true;
        }
        return c;
    };

    std::vector<Corner> low_poly, high_poly;
    for (int i = 0; i < 3; ++i) {
        const int nxt = (i + 1) % 3;
        const double dc = ds[i];
        const double dn = ds[nxt];
        if (dc <= 1e-6) low_poly.push_back(corners[i]);
        if (dc >= -1e-6) high_poly.push_back(corners[i]);
        if ((dc < -1e-6 && dn > 1e-6) || (dc > 1e-6 && dn < -1e-6)) {
            const double t = dc / (dc - dn);
            const Corner mid = interp(corners[i], corners[nxt], t);
            low_poly.push_back(mid);
            high_poly.push_back(mid);
        }
    }

    auto fan = [&](const std::vector<Corner>& poly) -> std::vector<btk::core::Triangle> {
        std::vector<Corner> dedup;
        for (const auto& c : poly) {
            if (dedup.empty() ||
                std::abs(c.p.x - dedup.back().p.x) > 1e-7 ||
                std::abs(c.p.y - dedup.back().p.y) > 1e-7 ||
                std::abs(c.p.z - dedup.back().p.z) > 1e-7) {
                dedup.push_back(c);
            }
        }
        if (dedup.size() > 1 &&
            std::abs(dedup.front().p.x - dedup.back().p.x) <= 1e-7 &&
            std::abs(dedup.front().p.y - dedup.back().p.y) <= 1e-7 &&
            std::abs(dedup.front().p.z - dedup.back().p.z) <= 1e-7) {
            dedup.pop_back();
        }
        std::vector<btk::core::Triangle> out;
        if (dedup.size() < 3) return out;
        const auto& c0 = dedup[0];
        for (std::size_t k = 1; k + 1 < dedup.size(); ++k) {
            const auto& c1 = dedup[k];
            const auto& c2 = dedup[k + 1];
            const auto cr = btk::core::v_cross(
                btk::core::v_sub(c1.p, c0.p),
                btk::core::v_sub(c2.p, c0.p));
            if (btk::core::v_dot(cr, cr) <= 1e-12) continue;
            btk::core::Triangle nt;
            nt.material = tri.material;
            nt.points = {c0.p, c1.p, c2.p};
            if (tri.uvs) nt.uvs = std::array<btk::core::Vec2d, 3>{c0.uv, c1.uv, c2.uv};
            if (c0.has_n && c1.has_n && c2.has_n) {
                nt.normals = std::array<btk::core::Vec3d, 3>{c0.n, c1.n, c2.n};
            }
            out.push_back(std::move(nt));
        }
        return out;
    };

    return {fan(low_poly), fan(high_poly)};
}

std::pair<std::vector<btk::core::Triangle>, std::vector<btk::core::Triangle>>
clip_group_by_plane(const std::vector<btk::core::Triangle>& tris, int axis, double cut) {
    std::vector<btk::core::Triangle> low, high;
    for (const auto& t : tris) {
        auto [lf, hf] = clip_triangle_by_plane(t, axis, cut);
        low.insert(low.end(), std::make_move_iterator(lf.begin()), std::make_move_iterator(lf.end()));
        high.insert(high.end(), std::make_move_iterator(hf.begin()), std::make_move_iterator(hf.end()));
    }
    return {std::move(low), std::move(high)};
}

std::vector<std::vector<btk::core::Triangle>>
clip_group_split_pair(const std::vector<btk::core::Triangle>& tris, int axis, double cut) {
    auto [low, high] = clip_group_by_plane(tris, axis, cut);
    if (low.empty() || high.empty()) return {tris};
    return {std::move(low), std::move(high)};
}

std::optional<std::pair<double, double>>
upward_y_range(const std::vector<btk::core::Triangle>& tris) noexcept {
    double lo = std::numeric_limits<double>::infinity();
    double hi = -std::numeric_limits<double>::infinity();
    bool found = false;
    for (const auto& t : tris) {
        if (!is_upward_tri(t.points)) continue;
        for (const auto& p : t.points) {
            lo = std::min(lo, p.y);
            hi = std::max(hi, p.y);
            found = true;
        }
    }
    if (!found) return std::nullopt;
    return std::make_pair(lo, hi);
}

std::vector<std::vector<btk::core::Triangle>> clip_sloped_hazards(
    std::vector<std::vector<btk::core::Triangle>> groups,
    const std::vector<Box6>& opposing_bbs,
    const ShadowRules& rules) {
    if (opposing_bbs.empty()) return groups;
    for (const auto& obb : opposing_bbs) {
        const double y_cut = obb[3] + rules.ball_height + rules.clip_eps;
        std::vector<std::vector<btk::core::Triangle>> next;
        for (const auto& sm : groups) {
            const auto sbb = triangles_bbox(sm);
            if (!sbb.has_value() || !aabb_shadow_hazard(*sbb, obb) ||
                !((*sbb)[3] > obb[3] + rules.vertical_gap && (*sbb)[2] <= obb[3] + rules.ball_height)) {
                next.push_back(sm);
                continue;
            }
            const auto ur = upward_y_range(sm);
            if (ur.has_value() && (ur->second - ur->first > 1.0) &&
                ur->first < y_cut - rules.clip_eps && ur->second > y_cut + rules.clip_eps) {
                auto parts = clip_group_split_pair(sm, 1, y_cut);
                next.insert(next.end(), std::make_move_iterator(parts.begin()), std::make_move_iterator(parts.end()));
            } else if (((*sbb)[3] - (*sbb)[2] > rules.tall_slab_height) &&
                       (*sbb)[2] < y_cut - rules.clip_eps && (*sbb)[3] > y_cut + rules.clip_eps) {
                std::vector<std::vector<btk::core::Triangle>> pieces{sm};
                const std::array<std::pair<int, double>, 4> cuts = {{
                    {0, obb[0]}, {0, obb[1]}, {2, obb[4]}, {2, obb[5]}
                }};
                for (const auto& [axis, edge] : cuts) {
                    std::vector<std::vector<btk::core::Triangle>> step;
                    for (const auto& piece : pieces) {
                        const auto pbb = triangles_bbox(piece);
                        if (pbb.has_value() && aabb_shadow_hazard(*pbb, obb)) {
                            auto sub = clip_group_split_pair(piece, axis, edge);
                            step.insert(step.end(), std::make_move_iterator(sub.begin()), std::make_move_iterator(sub.end()));
                        } else {
                            step.push_back(piece);
                        }
                    }
                    pieces = std::move(step);
                }
                for (const auto& piece : pieces) {
                    const auto pbb = triangles_bbox(piece);
                    if (pbb.has_value() && aabb_shadow_hazard(*pbb, obb) &&
                        (*pbb)[2] < y_cut - rules.clip_eps && (*pbb)[3] > y_cut + rules.clip_eps) {
                        auto sub = clip_group_split_pair(piece, 1, y_cut);
                        next.insert(next.end(), std::make_move_iterator(sub.begin()), std::make_move_iterator(sub.end()));
                    } else {
                        next.push_back(piece);
                    }
                }
            } else {
                next.push_back(sm);
            }
        }
        groups = std::move(next);
    }
    return groups;
}

void split_oversized_triangle(
    const btk::core::Triangle& tri,
    double xz_cell,
    int depth,
    std::vector<btk::core::Triangle>& out) {
    const double xmin = std::min({tri.points[0].x, tri.points[1].x, tri.points[2].x});
    const double xmax = std::max({tri.points[0].x, tri.points[1].x, tri.points[2].x});
    const double zmin = std::min({tri.points[0].z, tri.points[1].z, tri.points[2].z});
    const double zmax = std::max({tri.points[0].z, tri.points[1].z, tri.points[2].z});
    const double dx = xmax - xmin;
    const double dz = zmax - zmin;
    if (depth >= 8 || (dx <= xz_cell + 1e-6 && dz <= xz_cell + 1e-6)) {
        out.push_back(tri);
        return;
    }
    const int axis = (dx >= dz) ? 0 : 2;
    const double lo = (axis == 0) ? xmin : zmin;
    const double hi = (axis == 0) ? xmax : zmax;
    // Prefer grid-aligned cut when one falls cleanly inside (lo, hi); else bisect.
    double cut = std::floor(lo / xz_cell + 1.0) * xz_cell;
    if (cut <= lo + 1e-4 || cut >= hi - 1e-4) {
        cut = 0.5 * (lo + hi);
    }
    auto [low, high] = clip_triangle_by_plane(tri, axis, cut);
    if (low.empty() || high.empty()) {
        out.push_back(tri);
        return;
    }
    for (const auto& t : low) split_oversized_triangle(t, xz_cell, depth + 1, out);
    for (const auto& t : high) split_oversized_triangle(t, xz_cell, depth + 1, out);
}

std::vector<std::vector<btk::core::Triangle>> subdivide_triangle_group(
    const std::vector<btk::core::Triangle>& tris,
    double xz_cell,
    double vertical_gap) {
    if (tris.empty()) return {};
    std::vector<btk::core::Triangle> clipped;
    clipped.reserve(tris.size());
    for (const auto& t : tris) {
        split_oversized_triangle(t, xz_cell, 0, clipped);
    }
    if (clipped.size() <= 1) return {std::move(clipped)};

    std::map<std::pair<int, int>, std::vector<btk::core::Triangle>> by_xz;
    for (const auto& t : clipped) {
        const double cx = (t.points[0].x + t.points[1].x + t.points[2].x) / 3.0;
        const double cz = (t.points[0].z + t.points[1].z + t.points[2].z) / 3.0;
        by_xz[{static_cast<int>(std::floor(cx / xz_cell)),
               static_cast<int>(std::floor(cz / xz_cell))}].push_back(t);
    }

    std::vector<std::vector<btk::core::Triangle>> out;
    for (auto& [_, cell_tris] : by_xz) {
        if (triangles_have_vertical_overlap(cell_tris, vertical_gap)) {
            for (const auto& mb : split_overlapping_triangles(cell_tris, vertical_gap)) {
                auto sub = btk::core::read_obj_text(mb.to_obj_text());
                if (!sub.empty()) out.push_back(std::move(sub));
            }
        } else {
            out.push_back(std::move(cell_tris));
        }
    }
    if (out.size() <= 1) return {std::move(clipped)};
    return out;
}

std::vector<std::pair<int, int>> grid_cells_for_box(
    const Box6& box, double cell_size, double pad) {
    const int ix0 = static_cast<int>(std::floor((box[0] - pad) / cell_size));
    const int ix1 = static_cast<int>(std::floor((box[1] + pad) / cell_size));
    const int iz0 = static_cast<int>(std::floor((box[4] - pad) / cell_size));
    const int iz1 = static_cast<int>(std::floor((box[5] + pad) / cell_size));
    std::vector<std::pair<int, int>> cells;
    const int64_t nx = static_cast<int64_t>(ix1) - ix0 + 1;
    const int64_t nz = static_cast<int64_t>(iz1) - iz0 + 1;
    if (nx <= 0 || nz <= 0 || nx * nz > 16384) return cells;
    cells.reserve(static_cast<std::size_t>(nx * nz));
    for (int ix = ix0; ix <= ix1; ++ix) {
        for (int iz = iz0; iz <= iz1; ++iz) {
            cells.emplace_back(ix, iz);
        }
    }
    return cells;
}

struct BoxGrid {
    std::map<std::pair<int, int>, std::vector<std::size_t>> cells;
    std::vector<std::size_t> oversized;
};

BoxGrid index_boxes(const std::vector<Box6>& boxes, double cell_size, double pad) {
    BoxGrid g;
    for (std::size_t i = 0; i < boxes.size(); ++i) {
        auto cs = grid_cells_for_box(boxes[i], cell_size, pad);
        if (cs.empty()) {
            g.oversized.push_back(i);
        } else {
            for (const auto& c : cs) g.cells[c].push_back(i);
        }
    }
    return g;
}

std::set<std::size_t> query_box_grid(
    const BoxGrid& g, const Box6& box, double cell_size, double pad) {
    std::set<std::size_t> out(g.oversized.begin(), g.oversized.end());
    for (const auto& c : grid_cells_for_box(box, cell_size, pad)) {
        if (auto it = g.cells.find(c); it != g.cells.end()) {
            out.insert(it->second.begin(), it->second.end());
        }
    }
    return out;
}

bool introduces_hazard(
    const Box6& cand_box, const Box6& chunk_box, const Box6& frag_box, const Box6& other_box) noexcept {
    return aabb_shadow_hazard(cand_box, other_box) &&
           !(aabb_shadow_hazard(chunk_box, other_box) && aabb_shadow_hazard(frag_box, other_box));
}

struct FragmentItem {
    std::vector<btk::core::Triangle> tris;
    Box6 box{};
    uint32_t vertex_count = 0;
};

struct FloorChunk {
    std::vector<std::size_t> indices;
    Box6 box{};
    double top_lo = 0.0;
    double top_hi = 0.0;
    double bot_lo = 0.0;
    double bot_hi = 0.0;
    uint32_t vertex_count = 0;
};

std::vector<FloorChunk> pack_shadow_chunks(
    const std::vector<FragmentItem>& fragments,
    const BoxGrid& frag_grid,
    const std::vector<Box6>& ext_boxes,
    const BoxGrid& ext_grid,
    double cell_size,
    uint32_t max_vertices,
    const ShadowRules& rules) {
    std::vector<FloorChunk> chunks;
    std::map<std::size_t, std::size_t> chunk_of;

    for (std::size_t fi = 0; fi < fragments.size(); ++fi) {
        const auto& frag_box = fragments[fi].box;
        const uint32_t frag_verts = fragments[fi].vertex_count;
        bool placed = false;

        for (std::size_t ci = 0; ci < chunks.size(); ++ci) {
            auto& chunk = chunks[ci];
            if (chunk.vertex_count + frag_verts > max_vertices) continue;
            const double next_top_lo = std::min(chunk.top_lo, frag_box[3]);
            const double next_top_hi = std::max(chunk.top_hi, frag_box[3]);
            const double next_bot_lo = std::min(chunk.bot_lo, frag_box[2]);
            const double next_bot_hi = std::max(chunk.bot_hi, frag_box[2]);
            if ((next_top_hi - next_top_lo) > rules.height_band ||
                (next_bot_hi - next_bot_lo) > rules.height_band) {
                continue;
            }
            bool inner_overlap = false;
            for (std::size_t idx : chunk.indices) {
                if (vertical_overlap_boxes(frag_box, fragments[idx].box, rules)) {
                    inner_overlap = true;
                    break;
                }
            }
            if (inner_overlap) continue;

            const Box6 cand_box = union_box(chunk.box, frag_box);
            std::set<std::size_t> checked_chunks{ci};
            bool hazard = false;

            for (std::size_t oi = 0; oi < chunks.size(); ++oi) {
                if (oi == ci) continue;
                if (introduces_hazard(cand_box, chunk.box, frag_box, chunks[oi].box)) {
                    hazard = true;
                    break;
                }
                checked_chunks.insert(oi);
            }
            if (!hazard) {
                for (std::size_t other_frag : query_box_grid(frag_grid, cand_box, cell_size, rules.pad)) {
                    if (other_frag == fi) continue;
                    auto cit = chunk_of.find(other_frag);
                    if (cit != chunk_of.end() && checked_chunks.contains(cit->second)) continue;
                    if (introduces_hazard(cand_box, chunk.box, frag_box, fragments[other_frag].box)) {
                        hazard = true;
                        break;
                    }
                }
            }
            if (!hazard) {
                for (std::size_t ext_idx : query_box_grid(ext_grid, cand_box, cell_size, rules.pad)) {
                    if (introduces_hazard(cand_box, chunk.box, frag_box, ext_boxes[ext_idx])) {
                        hazard = true;
                        break;
                    }
                }
            }
            if (hazard) continue;

            chunk.indices.push_back(fi);
            chunk.box = cand_box;
            chunk.top_lo = next_top_lo;
            chunk.top_hi = next_top_hi;
            chunk.bot_lo = next_bot_lo;
            chunk.bot_hi = next_bot_hi;
            chunk.vertex_count += frag_verts;
            chunk_of[fi] = ci;
            placed = true;
            break;
        }
        if (!placed) {
            chunk_of[fi] = chunks.size();
            chunks.push_back(FloorChunk{
                {fi},
                frag_box,
                frag_box[3],
                frag_box[3],
                frag_box[2],
                frag_box[2],
                frag_verts,
            });
        }
    }
    return chunks;
}

std::optional<std::filesystem::path> resolve_mesh_path(
    const std::string& filename,
    const std::filesystem::path& out_dir,
    const std::optional<std::filesystem::path>& elements_dir) {
    if (!out_dir.empty() && std::filesystem::is_regular_file(out_dir / filename)) {
        return out_dir / filename;
    }
    if (elements_dir.has_value() && std::filesystem::is_regular_file(*elements_dir / filename)) {
        return *elements_dir / filename;
    }
    return std::nullopt;
}

} // namespace

const ShadowRules& shadow_rules() {
    static const ShadowRules kRules = load_shadow_rules();
    return kRules;
}

bool aabb_shadow_hazard(const Box6& a, const Box6& b) noexcept {
    const auto& r = shadow_rules();
    if (!xz_overlap(a, b, r.pad)) return false;
    if (a[3] > b[3] + r.vertical_gap && a[2] <= b[3] + r.ball_height) return true;
    if (b[3] > a[3] + r.vertical_gap && b[2] <= a[3] + r.ball_height) return true;
    return false;
}

bool triangles_have_vertical_overlap(
    const std::vector<btk::core::Triangle>& tris,
    double gap) {
    if (tris.size() < 2) return false;
    std::vector<btk::core::ShadowTri3> raw;
    raw.reserve(tris.size());
    for (const auto& t : tris) raw.push_back(t.points);
    const auto index = btk::core::index_upward_triangles(raw);
    return btk::core::has_intra_vertical_overlap(index, btk::core::kShadowDefaultCellSize, gap);
}

std::vector<btk::core::MeshBuilder> split_overlapping_triangles(
    const std::vector<btk::core::Triangle>& tris,
    double gap) {
    std::map<int, std::vector<const btk::core::Triangle*>> by_y;
    for (const auto& t : tris) {
        const double y_mean = (t.points[0].y + t.points[1].y + t.points[2].y) / 3.0;
        by_y[static_cast<int>(std::floor(y_mean / gap))].push_back(&t);
    }

    std::vector<btk::core::MeshBuilder> out;
    for (const auto& [_, group] : by_y) {
        std::vector<btk::core::Triangle> group_tris;
        group_tris.reserve(group.size());
        for (const auto* tp : group) group_tris.push_back(*tp);
        if (!triangles_have_vertical_overlap(group_tris, gap)) {
            btk::core::MeshBuilder ym;
            for (const auto& t : group_tris) append_tri(ym, t);
            if (ym.face_count() > 0) out.push_back(std::move(ym));
            continue;
        }
        struct LayerState {
            std::vector<const btk::core::Triangle*> faces;
            std::vector<btk::core::ShadowTri3> up_tris;
            std::map<std::pair<int, int>, std::vector<std::size_t>> grid;
            std::vector<std::size_t> oversized;
        };
        constexpr double kCell = btk::core::kShadowDefaultCellSize;
        std::vector<LayerState> layers;
        for (const auto* tp : group) {
            const bool up = is_upward_tri(tp->points);
            int ix0 = 0, ix1 = 0, iz0 = 0, iz1 = 0;
            bool is_oversized = false;
            if (up) {
                const double xmin = std::min({tp->points[0].x, tp->points[1].x, tp->points[2].x});
                const double xmax = std::max({tp->points[0].x, tp->points[1].x, tp->points[2].x});
                const double zmin = std::min({tp->points[0].z, tp->points[1].z, tp->points[2].z});
                const double zmax = std::max({tp->points[0].z, tp->points[1].z, tp->points[2].z});
                ix0 = static_cast<int>(std::floor(xmin / kCell));
                ix1 = static_cast<int>(std::floor(xmax / kCell));
                iz0 = static_cast<int>(std::floor(zmin / kCell));
                iz1 = static_cast<int>(std::floor(zmax / kCell));
                const int64_t sx = static_cast<int64_t>(ix1) - ix0 + 1;
                const int64_t sz = static_cast<int64_t>(iz1) - iz0 + 1;
                is_oversized = (sx <= 0 || sz <= 0 || sx > 64 || sz > 64 || sx * sz > 64);
            }
            bool placed = false;
            for (auto& layer : layers) {
                bool conflict = false;
                if (up) {
                    if (is_oversized) {
                        for (const auto& other : layer.up_tris) {
                            if (btk::core::tris_vertical_overlap(tp->points, other, gap)) {
                                conflict = true;
                                break;
                            }
                        }
                    } else {
                        for (std::size_t oi : layer.oversized) {
                            if (btk::core::tris_vertical_overlap(tp->points, layer.up_tris[oi], gap)) {
                                conflict = true;
                                break;
                            }
                        }
                        for (int ix = ix0; !conflict && ix <= ix1; ++ix) {
                            for (int iz = iz0; !conflict && iz <= iz1; ++iz) {
                                auto it = layer.grid.find({ix, iz});
                                if (it == layer.grid.end()) continue;
                                for (std::size_t oi : it->second) {
                                    if (btk::core::tris_vertical_overlap(tp->points, layer.up_tris[oi], gap)) {
                                        conflict = true;
                                        break;
                                    }
                                }
                            }
                        }
                    }
                }
                if (!conflict) {
                    layer.faces.push_back(tp);
                    if (up) {
                        const std::size_t ui = layer.up_tris.size();
                        layer.up_tris.push_back(tp->points);
                        if (is_oversized) {
                            layer.oversized.push_back(ui);
                        } else {
                            for (int ix = ix0; ix <= ix1; ++ix) {
                                for (int iz = iz0; iz <= iz1; ++iz) {
                                    layer.grid[{ix, iz}].push_back(ui);
                                }
                            }
                        }
                    }
                    placed = true;
                    break;
                }
            }
            if (!placed) {
                LayerState nl;
                nl.faces.push_back(tp);
                if (up) {
                    nl.up_tris.push_back(tp->points);
                    if (is_oversized) {
                        nl.oversized.push_back(0);
                    } else {
                        for (int ix = ix0; ix <= ix1; ++ix) {
                            for (int iz = iz0; iz <= iz1; ++iz) {
                                nl.grid[{ix, iz}].push_back(0);
                            }
                        }
                    }
                }
                layers.push_back(std::move(nl));
            }
        }
        for (const auto& layer : layers) {
            btk::core::MeshBuilder lm;
            for (const auto* tp : layer.faces) append_tri(lm, *tp);
            if (lm.face_count() > 0) out.push_back(std::move(lm));
        }
    }
    return out;
}

std::vector<btk::core::MeshBuilder> split_shadow_fragments(
    const std::vector<std::vector<btk::core::Triangle>>& raw_fragments,
    const std::vector<Box6>& external_receivers,
    uint32_t max_vertices) {
    const auto& rules = shadow_rules();
    std::vector<FragmentItem> initial;
    initial.reserve(raw_fragments.size());
    for (const auto& rf : raw_fragments) {
        if (rf.empty()) continue;
        auto bb = triangles_bbox(rf);
        if (!bb.has_value()) continue;
        const auto mb = build_mesh_from_tris(rf);
        initial.push_back(FragmentItem{rf, *bb, mb.vertex_count()});
    }
    if (initial.empty()) return {};

    std::vector<FragmentItem> fragments;
    for (std::size_t fi = 0; fi < initial.size(); ++fi) {
        bool needs_subdivide = triangles_have_vertical_overlap(initial[fi].tris, rules.vertical_gap);
        if (!needs_subdivide) {
            for (std::size_t oi = 0; oi < initial.size(); ++oi) {
                if (oi != fi && aabb_shadow_hazard(initial[fi].box, initial[oi].box)) {
                    needs_subdivide = true;
                    break;
                }
            }
        }
        if (!needs_subdivide) {
            for (const auto& ext_box : external_receivers) {
                if (aabb_shadow_hazard(initial[fi].box, ext_box)) {
                    needs_subdivide = true;
                    break;
                }
            }
        }
        if (!needs_subdivide) {
            fragments.push_back(initial[fi]);
            continue;
        }

        std::vector<Box6> opposing;
        opposing.reserve(initial.size() + external_receivers.size());
        for (std::size_t oi = 0; oi < initial.size(); ++oi) {
            if (oi != fi) opposing.push_back(initial[oi].box);
        }
        opposing.insert(opposing.end(), external_receivers.begin(), external_receivers.end());

        auto sub_groups = subdivide_triangle_group(initial[fi].tris, 5.0, rules.vertical_gap);
        std::vector<std::vector<btk::core::Triangle>> refined;
        for (auto& sg : sub_groups) {
            const auto sbb = triangles_bbox(sg);
            if (!sbb.has_value()) continue;
            bool opp_haz = false;
            if ((*sbb)[3] - (*sbb)[2] > rules.tall_slab_height) {
                for (const auto& obb : opposing) {
                    if (aabb_shadow_hazard(*sbb, obb)) {
                        opp_haz = true;
                        break;
                    }
                }
            }
            if (opp_haz) {
                auto fine = subdivide_triangle_group(sg, 2.5, rules.vertical_gap);
                refined.insert(refined.end(), std::make_move_iterator(fine.begin()), std::make_move_iterator(fine.end()));
            } else {
                refined.push_back(std::move(sg));
            }
        }
        for (auto& clipped_group : clip_sloped_hazards(std::move(refined), opposing, rules)) {
            auto bb = triangles_bbox(clipped_group);
            if (!bb.has_value()) continue;
            const auto mb = build_mesh_from_tris(clipped_group);
            if (mb.face_count() > 0) {
                fragments.push_back(FragmentItem{std::move(clipped_group), *bb, mb.vertex_count()});
            }
        }
    }
    if (fragments.empty()) return {};

    constexpr double kGridCell = 20.0;
    std::vector<Box6> frag_boxes;
    frag_boxes.reserve(fragments.size());
    double top_lo = fragments[0].box[3], top_hi = fragments[0].box[3];
    double bot_lo = fragments[0].box[2], bot_hi = fragments[0].box[2];
    uint64_t total_verts = 0;
    Box6 whole_box = fragments[0].box;
    for (const auto& f : fragments) {
        frag_boxes.push_back(f.box);
        top_lo = std::min(top_lo, f.box[3]);
        top_hi = std::max(top_hi, f.box[3]);
        bot_lo = std::min(bot_lo, f.box[2]);
        bot_hi = std::max(bot_hi, f.box[2]);
        total_verts += f.vertex_count;
        whole_box = union_box(whole_box, f.box);
    }
    const auto frag_grid = index_boxes(frag_boxes, kGridCell, rules.pad);
    const auto ext_grid = index_boxes(external_receivers, kGridCell, rules.pad);

    if (total_verts <= max_vertices &&
        (top_hi - top_lo) <= rules.height_band &&
        (bot_hi - bot_lo) <= rules.height_band) {
        bool any_hazard = false;
        for (std::size_t ext_idx : query_box_grid(ext_grid, whole_box, kGridCell, rules.pad)) {
            if (aabb_shadow_hazard(whole_box, external_receivers[ext_idx])) {
                any_hazard = true;
                break;
            }
        }
        if (!any_hazard) {
            for (std::size_t i = 0; i < fragments.size() && !any_hazard; ++i) {
                for (std::size_t j : query_box_grid(frag_grid, fragments[i].box, kGridCell, rules.pad)) {
                    if (j > i && vertical_overlap_boxes(fragments[i].box, fragments[j].box, rules)) {
                        any_hazard = true;
                        break;
                    }
                }
            }
        }
        if (!any_hazard) {
            std::vector<btk::core::Triangle> all_tris;
            for (const auto& f : fragments) {
                all_tris.insert(all_tris.end(), f.tris.begin(), f.tris.end());
            }
            if (!triangles_have_vertical_overlap(all_tris, rules.vertical_gap)) {
                auto mb = build_mesh_from_tris(all_tris);
                if (mb.vertex_count() <= max_vertices) {
                    return {std::move(mb)};
                }
            }
        }
    }

    const auto chunks = pack_shadow_chunks(
        fragments, frag_grid, external_receivers, ext_grid, kGridCell, max_vertices, rules);
    std::vector<btk::core::MeshBuilder> emitted;
    for (const auto& ch : chunks) {
        std::vector<btk::core::Triangle> combined;
        for (std::size_t idx : ch.indices) {
            combined.insert(combined.end(), fragments[idx].tris.begin(), fragments[idx].tris.end());
        }
        if (triangles_have_vertical_overlap(combined, rules.vertical_gap)) {
            for (auto& sm : split_overlapping_triangles(combined, rules.vertical_gap)) {
                for (auto& sp : sm.split(max_vertices)) {
                    if (sp.face_count() > 0) emitted.push_back(std::move(sp));
                }
            }
        } else {
            auto mb = build_mesh_from_tris(combined);
            for (auto& sp : mb.split(max_vertices)) {
                if (sp.face_count() > 0) emitted.push_back(std::move(sp));
            }
        }
    }
    return emitted;
}

std::vector<btk::core::MeshBuilder> split_shadow_triangles(
    const std::vector<btk::core::Triangle>& tris,
    const std::vector<Box6>& external_receivers,
    uint32_t max_vertices) {
    if (tris.empty()) return {};
    return split_shadow_fragments({tris}, external_receivers, max_vertices);
}

ShadowReceiverSet collect_level_shadow_receivers(
    const RouteLayout& layout,
    const std::filesystem::path& out_dir,
    const std::optional<std::filesystem::path>& elements_dir,
    const std::vector<Box6>& extra_shadow_boxes) {
    const auto& rules = shadow_rules();
    ShadowReceiverSet out;
    const std::size_t nsec = layout.sectors.size();
    std::vector<std::vector<Box6>> sector_bbs(nsec);

    for (std::size_t si = 0; si < nsec; ++si) {
        const auto& sec = layout.sectors[si];
        for (const auto& grid : sec.grids) {
            btk::core::MeshBuilder gm;
            grid.build(gm);
            if (gm.face_count() > 0) {
                if (auto bb = triangles_bbox(btk::core::read_obj_text(gm.to_obj_text())); bb.has_value()) {
                    sector_bbs[si].push_back(*bb);
                }
            }
        }
        if (sec.extras_mesh.face_count() > 0) {
            if (auto bb = triangles_bbox(btk::core::read_obj_text(sec.extras_mesh.to_obj_text())); bb.has_value()) {
                sector_bbs[si].push_back(*bb);
            }
        }
    }

    std::vector<Box6> module_bbs;
    // Load resource_catalog.json for module_floors parts that have "Shadow" in groups
    std::map<std::string, std::vector<std::string>> shadow_parts_by_module;
    if (auto txt = btk::core::load_asset_text("data/resource_catalog.json"); txt.has_value()) {
        try {
            auto doc = btk::core::JsonDoc::parse(*txt);
            yyjson_val* resources = yyjson_obj_get(doc.root(), "resources");
            if (resources && yyjson_is_obj(resources)) {
                std::size_t ri = 0, rm = 0;
                yyjson_val *rk = nullptr, *rv = nullptr;
                yyjson_obj_foreach(resources, ri, rm, rk, rv) {
                    yyjson_val* pl = yyjson_obj_get(rv, "placement");
                    auto mkind = btk::core::json_str(pl, "module_floor");
                    if (!mkind) mkind = btk::core::json_str(pl, "module");
                    if (!mkind) continue;
                    yyjson_val* parts = yyjson_obj_get(rv, "parts");
                    if (!parts || !yyjson_is_arr(parts)) continue;
                    std::size_t pi = 0, pm = 0;
                    yyjson_val* part = nullptr;
                    yyjson_arr_foreach(parts, pi, pm, part) {
                        if (btk::core::json_str(part, "role") == "placement_marker") continue;
                        if (!btk::core::json_bool(part, "visible").value_or(true)) continue;
                        bool has_shadow = false;
                        if (yyjson_val* gs = yyjson_obj_get(part, "groups"); gs && yyjson_is_arr(gs)) {
                            std::size_t gi = 0, gm = 0;
                            yyjson_val* g = nullptr;
                            yyjson_arr_foreach(gs, gi, gm, g) {
                                if (yyjson_is_str(g) && std::string_view(yyjson_get_str(g), yyjson_get_len(g)) == "Shadow") {
                                    has_shadow = true;
                                    break;
                                }
                            }
                        }
                        if (has_shadow) {
                            if (auto pnm = btk::core::json_str(part, "name"); pnm.has_value()) {
                                shadow_parts_by_module[std::string(*mkind)].emplace_back(*pnm);
                            }
                        }
                    }
                }
            }
        } catch (...) {
        }
    }

    std::map<std::string, std::vector<btk::core::Triangle>> mesh_cache;
    auto load_tris = [&](const std::string& filename) -> const std::vector<btk::core::Triangle>& {
        auto it = mesh_cache.find(filename);
        if (it != mesh_cache.end()) return it->second;
        std::vector<btk::core::Triangle> loaded;
        if (auto p = resolve_mesh_path(filename, out_dir, elements_dir); p.has_value()) {
            loaded = btk::core::read_obj(*p);
        }
        return mesh_cache.emplace(filename, std::move(loaded)).first->second;
    };

    for (const auto& mf : layout.module_floors) {
        auto it = shadow_parts_by_module.find(mf.kind);
        if (it == shadow_parts_by_module.end()) continue;
        for (const auto& pname : it->second) {
            const auto& local_tris = load_tris(pname + ".obj");
            if (local_tris.empty()) continue;
            auto wtris = transform_triangles(local_tris, mf.position, mf.turn);
            if (auto bb = triangles_bbox(wtris); bb.has_value()) {
                module_bbs.push_back(*bb);
            }
        }
    }

    auto add_pad = [&](const std::string& kind, const std::string& standin,
                       btk::core::Vec3d pos, double turn) {
        if (auto p = resolve_mesh_path(kind + ".obj", out_dir, elements_dir); p.has_value()) {
            auto wtris = transform_triangles(load_tris(kind + ".obj"), pos, turn);
            if (auto bb = triangles_bbox(wtris); bb.has_value()) module_bbs.push_back(*bb);
        } else if (auto ps = resolve_mesh_path(standin, out_dir, elements_dir); ps.has_value()) {
            auto wtris = transform_triangles(load_tris(standin), pos, 0.0);
            if (auto bb = triangles_bbox(wtris); bb.has_value()) module_bbs.push_back(*bb);
        }
    };
    add_pad("Floor_Start", "start_pad.obj",
            {layout.start.first, layout.marker_y, layout.start.second},
            btk::core::turn_of(layout.heading));
    for (const auto& cp : layout.checkpoints) {
        add_pad("Floor_Checkpoint", "checkpoint_pad.obj",
                cp.position, btk::core::turn_of(cp.heading));
    }
    module_bbs.insert(module_bbs.end(), extra_shadow_boxes.begin(), extra_shadow_boxes.end());

    out.all_receivers = module_bbs;
    for (const auto& sb : sector_bbs) {
        out.all_receivers.insert(out.all_receivers.end(), sb.begin(), sb.end());
    }

    out.external_per_sector.resize(nsec);
    for (std::size_t idx = 0; idx < nsec; ++idx) {
        if (sector_bbs[idx].empty()) continue;
        Box6 sec_bb = sector_bbs[idx][0];
        for (std::size_t k = 1; k < sector_bbs[idx].size(); ++k) {
            sec_bb = union_box(sec_bb, sector_bbs[idx][k]);
        }
        std::vector<Box6> others = module_bbs;
        for (std::size_t oidx = 0; oidx < nsec; ++oidx) {
            if (oidx == idx) continue;
            others.insert(others.end(), sector_bbs[oidx].begin(), sector_bbs[oidx].end());
        }
        for (const auto& bb : others) {
            if (xz_overlap(sec_bb, bb, rules.pad)) {
                out.external_per_sector[idx].push_back(bb);
            }
        }
    }
    return out;
}

std::vector<std::string> write_chunked_meshes(
    const std::vector<btk::core::MeshBuilder>& meshes,
    std::string_view stem,
    int sector_index,
    const std::filesystem::path& out_dir,
    uint32_t max_vertices) {
    std::vector<btk::core::MeshBuilder> flattened;
    for (const auto& m : meshes) {
        if (m.face_count() == 0) continue;
        auto parts = m.split(max_vertices);
        for (auto& p : parts) {
            if (p.face_count() > 0) flattened.push_back(std::move(p));
        }
    }
    std::vector<std::string> files;
    files.reserve(flattened.size());
    for (std::size_t i = 0; i < flattened.size(); ++i) {
        char buf[128];
        if (flattened.size() == 1) {
            std::snprintf(buf, sizeof(buf), "%.*s%02d.obj",
                static_cast<int>(stem.size()), stem.data(), sector_index);
        } else {
            std::snprintf(buf, sizeof(buf), "%.*s%02d_%02zu.obj",
                static_cast<int>(stem.size()), stem.data(), sector_index, i + 1);
        }
        const std::string fname(buf);
        flattened[i].write_obj(out_dir / fname);
        files.push_back(fname);
    }
    return files;
}

} // namespace btk::route
