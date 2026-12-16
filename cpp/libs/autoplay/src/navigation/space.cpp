#include "btk/autoplay/space.hpp"
#include "btk/game/catalog.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace btk::autoplay {

struct SpanSample {
    uint64_t sort_key = 0; // signed-order packed (i, j)
    double under = 0.0;
    double top = 0.0;
    double facing = 0.0;
    uint32_t seq = 0;      // preserves original order on exact ties without stable_sort buffer
    uint8_t railed = 0;
};

struct GroundCache {
    double radius = kSpaceRadius;
    CellTable<double> raw_layers;
    std::vector<double> raw_faces;
    std::vector<SpanRange> raw_spans;
    std::vector<int8_t> holds;
    std::vector<RailNode> beams;
    std::vector<SpanSample> scene_spans;
    std::map<std::string, btk::core::Vec3d> marks;
};

namespace {

constexpr std::array<std::pair<int32_t, int32_t>, 8> kSteps = {{
    {-1, -1}, {-1, 0}, {-1, 1}, {0, -1}, {0, 1}, {1, -1}, {1, 0}, {1, 1},
}};
// ACROSS[idx] = index of (-dj, di) in kSteps for idx in 0..3:
// (-1,-1)->(1,-1)=5; (-1,0)->(0,-1)=3; (-1,1)->(-1,-1)=0; (0,-1)->(1,0)=6
constexpr std::array<int, 4> kAcross = {5, 3, 0, 6};

inline constexpr Cell unpack_sort_key(uint64_t sk) noexcept {
    const uint32_t ui = static_cast<uint32_t>(sk >> 32) ^ 0x80000000u;
    const uint32_t uj = static_cast<uint32_t>(sk & 0xFFFFFFFFu) ^ 0x80000000u;
    return Cell{static_cast<int32_t>(ui), static_cast<int32_t>(uj)};
}

struct MergedRest {
    int32_t i = 0;
    int32_t j = 0;
    double top = 0.0;
    double under = 0.0;
    double on = 0.0;
};

void append_triangle_spans(
    const RawTri3d& tri,
    bool is_rail,
    double radius,
    std::vector<SpanSample>& out) {
    const double min_x = std::min({tri.a.x, tri.b.x, tri.c.x});
    const double max_x = std::max({tri.a.x, tri.b.x, tri.c.x});
    const double min_z = std::min({tri.a.z, tri.b.z, tri.c.z});
    const double max_z = std::max({tri.a.z, tri.b.z, tri.c.z});

    const int32_t i0 = static_cast<int32_t>(std::ceil((min_x - radius) / kCellSize - 0.5));
    const int32_t i1 = static_cast<int32_t>(std::floor((max_x + radius) / kCellSize - 0.5));
    const int32_t j0 = static_cast<int32_t>(std::ceil((min_z - radius) / kCellSize - 0.5));
    const int32_t j1 = static_cast<int32_t>(std::floor((max_z + radius) / kCellSize - 0.5));
    if (i1 < i0 || j1 < j0) return;

    const btk::core::Vec3d ab = btk::core::v_sub(tri.b, tri.a);
    const btk::core::Vec3d ac = btk::core::v_sub(tri.c, tri.a);
    btk::core::Vec3d n = btk::core::v_cross(ab, ac);
    const double len = btk::core::v_len(n);
    bool valid_face = false;
    double rnx = 0.0, rny = 0.0, rnz = 0.0, ny = 0.0, d = 0.0;
    if (len > 1e-9) {
        n.x /= len;
        n.y /= len;
        n.z /= len;
        if (n.y < 0.0) {
            n.x = -n.x;
            n.y = -n.y;
            n.z = -n.z;
        }
        if (n.y > 1e-3) {
            d = ab.x * ac.z - ac.x * ab.z;
            if (std::abs(d) > 1e-18) {
                valid_face = true;
                ny = n.y;
                rnx = radius * n.x;
                rny = radius * n.y;
                rnz = radius * n.z;
            }
        }
    }

    struct EdgePre {
        btk::core::Vec3d p;
        btk::core::Vec3d e;
        double l2;
        double k2;
        double two_k2;
        bool valid;
    };
    const btk::core::Vec3d pts[3] = {tri.a, tri.b, tri.c};
    EdgePre edges[3];
    for (int ei = 0; ei < 3; ++ei) {
        const auto& p = pts[ei];
        const auto& q = pts[(ei + 1) % 3];
        const auto e = btk::core::v_sub(q, p);
        const double l2 = e.x * e.x + e.y * e.y + e.z * e.z;
        const double k2 = (l2 > 1e-12) ? (1.0 - (e.y * e.y) / l2) : 0.0;
        const bool ok = (l2 > 1e-12) && (k2 > 1e-9);
        edges[ei] = EdgePre{p, e, l2, k2, 2.0 * k2, ok};
    }

    // Precompute exact 2D XZ outward half-planes expanded by (radius + eps) to tighten [cj_lo, cj_hi]
    // per row `ci` without ever altering any reachable (x, z) cell.
    struct HalfPlaneXZ {
        double nx = 0.0;
        double nz = 0.0;
        double rhs = 0.0; // active region satisfies: x*nx + z*nz <= rhs
    };
    HalfPlaneXZ hplanes[3];
    int n_hplanes = 0;
    const double area2 = ab.x * ac.z - ac.x * ab.z;
    if (std::abs(area2) > 1e-12) {
        const double orient = area2 > 0.0 ? 1.0 : -1.0;
        const double pad = radius + 1e-5;
        for (int ei = 0; ei < 3; ++ei) {
            const auto& p = pts[ei];
            const auto& q = pts[(ei + 1) % 3];
            const double ex = q.x - p.x;
            const double ez = q.z - p.z;
            const double elen = std::hypot(ex, ez);
            if (elen > 1e-9) {
                // For CCW (area2 > 0) in (x, z): interior is to the left of p->q,
                // so outward normal is (+ez, -ex) / elen; flip sign when area2 < 0.
                const double nx = orient * ez / elen;
                const double nz = -orient * ex / elen;
                hplanes[n_hplanes++] = HalfPlaneXZ{nx, nz, p.x * nx + p.z * nz + pad};
            }
        }
    }

    const double r2 = radius * radius;
    const uint8_t rail_flag = is_rail ? 1u : 0u;
    constexpr double kInf = std::numeric_limits<double>::infinity();

    for (int32_t ci = i0; ci <= i1; ++ci) {
        const double x = (static_cast<double>(ci) + 0.5) * kCellSize;

        // Tighten [cj_lo, cj_hi] for this row using exact 2D half-planes.
        int32_t cj_lo = j0;
        int32_t cj_hi = j1;
        if (n_hplanes > 0) {
            double z_min = (static_cast<double>(cj_lo) + 0.5) * kCellSize;
            double z_max = (static_cast<double>(cj_hi) + 0.5) * kCellSize;
            bool empty_row = false;
            for (int hi = 0; hi < n_hplanes; ++hi) {
                const auto& hp = hplanes[hi];
                const double rem = hp.rhs - x * hp.nx;
                if (std::abs(hp.nz) <= 1e-12) {
                    if (rem < 0.0) {
                        empty_row = true;
                        break;
                    }
                } else if (hp.nz > 0.0) {
                    const double bound = rem / hp.nz;
                    if (bound < z_max) z_max = bound;
                } else {
                    const double bound = rem / hp.nz;
                    if (bound > z_min) z_min = bound;
                }
            }
            if (empty_row || z_min > z_max) continue;
            cj_lo = std::max(j0, static_cast<int32_t>(std::ceil(z_min / kCellSize - 0.5)));
            cj_hi = std::min(j1, static_cast<int32_t>(std::floor(z_max / kCellSize - 0.5)));
            if (cj_lo > cj_hi) continue;
        }

        const double qx_hi = x - rnx - tri.a.x;
        const double qx_lo = x + rnx - tri.a.x;
        const double qx_hi_acz = qx_hi * ac.z;
        const double qx_hi_abz = qx_hi * ab.z;
        const double qx_lo_acz = qx_lo * ac.z;
        const double qx_lo_abz = qx_lo * ab.z;

        double edge_wx[3], edge_wx2[3], edge_wx_ex[3];
        for (int ei = 0; ei < 3; ++ei) {
            edge_wx[ei] = x - edges[ei].p.x;
            edge_wx2[ei] = edge_wx[ei] * edge_wx[ei];
            edge_wx_ex[ei] = edge_wx[ei] * edges[ei].e.x;
        }
        double vert_dx2[3];
        for (int vi = 0; vi < 3; ++vi) {
            const double dx = x - pts[vi].x;
            vert_dx2[vi] = dx * dx;
        }

        const uint64_t row_prefix = static_cast<uint64_t>(static_cast<uint32_t>(ci) ^ 0x80000000u) << 32;

        for (int32_t cj = cj_lo; cj <= cj_hi; ++cj) {
            const double z = (static_cast<double>(cj) + 0.5) * kCellSize;
            double top = -kInf;
            double under = kInf;
            double facing = 0.0;

            if (valid_face) {
                {
                    const double qz = z - rnz - tri.a.z;
                    const double u = (qx_hi_acz - ac.x * qz) / d;
                    const double v = (ab.x * qz - qx_hi_abz) / d;
                    if (u >= -1e-6 && v >= -1e-6 && u + v <= 1.0 + 1e-6) {
                        top = tri.a.y + u * ab.y + v * ac.y + rny;
                        facing = ny;
                    }
                }
                {
                    const double qz = z + rnz - tri.a.z;
                    const double u = (qx_lo_acz - ac.x * qz) / d;
                    const double v = (ab.x * qz - qx_lo_abz) / d;
                    if (u >= -1e-6 && v >= -1e-6 && u + v <= 1.0 + 1e-6) {
                        under = tri.a.y + u * ab.y + v * ac.y - rny;
                    }
                }
            }

            for (int ei = 0; ei < 3; ++ei) {
                const auto& ep = edges[ei];
                if (!ep.valid) continue;
                const double wz = z - ep.p.z;
                const double along = edge_wx_ex[ei] + wz * ep.e.z;
                const double k1 = -2.0 * along * ep.e.y / ep.l2;
                const double k0 = edge_wx2[ei] + wz * wz - along * along / ep.l2 - r2;
                const double root = k1 * k1 - 4.0 * ep.k2 * k0;
                if (root < 0.0) continue;
                const double sq = std::sqrt(root);

                const double up = (-k1 + sq) / ep.two_k2;
                const double t = (along + up * ep.e.y) / ep.l2;
                if (t >= 0.0 && t <= 1.0) {
                    const double yt = ep.p.y + up;
                    if (yt > top) {
                        top = yt;
                        facing = 0.0;
                    }
                }

                const double up_m = (k1 + sq) / ep.two_k2;
                const double tu = (along - up_m * ep.e.y) / ep.l2;
                if (tu >= 0.0 && tu <= 1.0) {
                    const double yu = ep.p.y - up_m;
                    if (yu < under) {
                        under = yu;
                    }
                }
            }

            for (int vi = 0; vi < 3; ++vi) {
                const double dz = z - pts[vi].z;
                const double d2 = vert_dx2[vi] + dz * dz;
                if (d2 <= r2) {
                    const double s = std::sqrt(r2 - d2);
                    const double yt = pts[vi].y + s;
                    if (yt > top) {
                        top = yt;
                        facing = 0.0;
                    }
                    const double yu = pts[vi].y - s;
                    if (yu < under) {
                        under = yu;
                    }
                }
            }

            if (std::isfinite(top) && std::isfinite(under)) {
                const uint64_t sk = row_prefix | (static_cast<uint32_t>(cj) ^ 0x80000000u);
                const uint32_t seq = static_cast<uint32_t>(out.size());
                out.push_back(SpanSample{sk, under, top, facing, seq, rail_flag});
            }
        }
    }
}

void collect_object_spans(
    const btk::extract::SceneObject& obj,
    bool is_rail,
    double radius,
    std::vector<SpanSample>& samples) {
    const auto& pos = obj.packed.positions;
    const std::size_t n_tris = pos.size() / 9;
    for (std::size_t t = 0; t < n_tris; ++t) {
        const std::size_t b = t * 9;
        RawTri3d tri{
            {static_cast<double>(pos[b + 0]), static_cast<double>(pos[b + 1]), static_cast<double>(pos[b + 2])},
            {static_cast<double>(pos[b + 3]), static_cast<double>(pos[b + 4]), static_cast<double>(pos[b + 5])},
            {static_cast<double>(pos[b + 6]), static_cast<double>(pos[b + 7]), static_cast<double>(pos[b + 8])},
        };
        append_triangle_spans(tri, is_rail, radius, samples);
    }
}

std::vector<MergedRest> merge_spans(std::vector<SpanSample>& samples, bool has_rail) {
    std::vector<MergedRest> out;
    if (samples.empty()) return out;

    // Sort by (sort_key, under, seq) — deterministic, tie-preserving, zero auxiliary buffer.
    std::sort(samples.begin(), samples.end(), [](const SpanSample& a, const SpanSample& b) {
        if (a.sort_key != b.sort_key) return a.sort_key < b.sort_key;
        if (a.under != b.under) return a.under < b.under;
        return a.seq < b.seq;
    });

    out.reserve(samples.size() / 4 + 16);
    std::size_t idx = 0;
    const std::size_t n = samples.size();
    while (idx < n) {
        const uint64_t sk = samples[idx].sort_key;
        const Cell c = unpack_sort_key(sk);
        std::size_t col_end = idx + 1;
        while (col_end < n && samples[col_end].sort_key == sk) {
            ++col_end;
        }

        double col_reach = -std::numeric_limits<double>::infinity();
        std::size_t r0 = idx;
        while (r0 < col_end) {
            const double run_under = samples[r0].under;
            if (samples[r0].top > col_reach) col_reach = samples[r0].top;
            std::size_t r1 = r0 + 1;
            while (r1 < col_end && samples[r1].under <= col_reach - kSpaceSqueeze) {
                if (samples[r1].top > col_reach) col_reach = samples[r1].top;
                ++r1;
            }
            const double run_height = col_reach;
            double max_face = 0.0;
            bool all_rail = true;
            const double hi_thresh = run_height - 1e-3;
            for (std::size_t k = r0; k < r1; ++k) {
                if (samples[k].top >= hi_thresh) {
                    if (samples[k].facing > max_face) max_face = samples[k].facing;
                    if (!samples[k].railed) all_rail = false;
                }
            }
            const double on = (all_rail && has_rail) ? -1.0 : max_face;
            out.push_back(MergedRest{c.i, c.j, run_height, run_under, on});
            r0 = r1;
        }
        idx = col_end;
    }
    return out;
}

struct FlatNeighHit {
    bool valid = false;
    int32_t ci = 0;
    int32_t cj = 0;
    int32_t flat_idx = -1; // >= 0 for standable raw layer, -1 for wall/span only
    double h = 0.0;
};

/// Populates raw CSR arrays in `cache` from sorted `merged` entries.
void build_raw_grid(
    const std::vector<MergedRest>& merged,
    double radius,
    CellTable<double>& raw_layers,
    std::vector<double>& raw_faces,
    std::vector<SpanRange>& raw_spans) {
    raw_layers.clear();
    raw_faces.clear();
    raw_spans.clear();
    if (merged.empty()) return;

    // Count unique cells first for exact reserve.
    std::size_t n_cells = 1;
    for (std::size_t k = 1; k < merged.size(); ++k) {
        if (merged[k].i != merged[k - 1].i || merged[k].j != merged[k - 1].j) {
            ++n_cells;
        }
    }
    raw_layers.reserve(n_cells, merged.size());
    raw_faces.reserve(merged.size());
    raw_spans.reserve(merged.size());

    std::size_t pos = 0;
    const std::size_t n = merged.size();
    while (pos < n) {
        const int32_t ci = merged[pos].i;
        const int32_t cj = merged[pos].j;
        const uint64_t key = pack_cell(ci, cj);
        const uint32_t col = static_cast<uint32_t>(raw_layers.cell_keys.size());
        raw_layers.cell_keys.push_back(key);
        raw_layers.index.insert_or_assign(key, col);

        while (pos < n && merged[pos].i == ci && merged[pos].j == cj) {
            const double top_h = merged[pos].top - radius;
            const double low_h = merged[pos].under - radius;
            raw_layers.values.push_back(top_h);
            raw_faces.push_back(merged[pos].on);
            raw_spans.push_back(SpanRange{low_h, top_h});
            ++pos;
        }
        raw_layers.offsets.push_back(static_cast<uint32_t>(raw_layers.values.size()));
    }
}

/// High-performance flat-array holding pass: zero per-cell allocations, flat int8_t holds array.
void compute_holding_flat(
    const CellTable<double>& raw_layers,
    const std::vector<double>& raw_faces,
    const std::vector<SpanRange>& raw_spans,
    std::vector<int8_t>& holds_out,
    CellTable<double>& kept_out,
    std::vector<RailNode>& beams_out,
    const std::vector<uint8_t>* dirty_col_mask = nullptr,
    const std::vector<int8_t>* reuse_holds = nullptr,
    const std::vector<RailNode>* reuse_beams = nullptr,
    const btk::core::FlatU64Map<uint32_t>* dirty_cell_set = nullptr) {
    const std::size_t n_cols = raw_layers.cell_count();
    const std::size_t n_nodes = raw_layers.value_count();

    holds_out.assign(n_nodes, static_cast<int8_t>(-1));
    beams_out.clear();

    // Map each flat node index -> its cell coordinates for O(1) lookup inside trail.
    std::vector<uint32_t> node_col(n_nodes);
    for (uint32_t col = 0; col < n_cols; ++col) {
        const uint32_t a = raw_layers.offsets[col];
        const uint32_t b = raw_layers.offsets[col + 1];
        for (uint32_t f = a; f < b; ++f) node_col[f] = col;
    }

    auto beside = [&](int32_t cx, int32_t cz, double h, std::array<FlatNeighHit, 8>& out) {
        for (int idx = 0; idx < 8; ++idx) {
            out[idx] = FlatNeighHit{};
            const int32_t ox = cx + kSteps[idx].first;
            const int32_t oz = cz + kSteps[idx].second;
            const uint32_t* col_ptr = raw_layers.index.find(pack_cell(ox, oz));
            if (!col_ptr) continue;
            const uint32_t ocol = *col_ptr;
            const uint32_t a = raw_layers.offsets[ocol];
            const uint32_t b = raw_layers.offsets[ocol + 1];
            if (a < b) {
                double best_d = 1e30;
                int32_t best_flat = -1;
                double best_hh = 0.0;
                bool has_wall_h = false;
                for (uint32_t f = a; f < b; ++f) {
                    const double hh = raw_layers.values[f];
                    const double dh = hh - h;
                    if (dh >= kSpaceNearLo && dh <= kSpaceNearHi) {
                        const double ad = dh < 0.0 ? -dh : dh;
                        if (ad < best_d) {
                            best_d = ad;
                            best_flat = static_cast<int32_t>(f);
                            best_hh = hh;
                        }
                    } else if (dh > kSpaceNearHi && dh <= kSpaceWall) {
                        has_wall_h = true;
                    }
                }
                if (best_flat >= 0) {
                    out[idx] = FlatNeighHit{true, ox, oz, best_flat, best_hh};
                    continue;
                }
                double tall_max = -1e30;
                for (uint32_t f = a; f < b; ++f) {
                    const auto& sp = raw_spans[f];
                    if (sp.under <= h && sp.top > h + kSpaceWall && sp.top > tall_max) {
                        tall_max = sp.top;
                    }
                }
                if (tall_max > -1e29) {
                    out[idx] = FlatNeighHit{true, ox, oz, -1, tall_max};
                } else if (has_wall_h) {
                    out[idx] = FlatNeighHit{true, ox, oz, -1, h + kSpaceWall};
                }
            }
        }
    };

    std::vector<uint32_t> trail;
    trail.reserve(kSpaceFlow + 2);
    std::array<FlatNeighHit, 8> round_it{};

    auto settle = [&](uint32_t flat_node) -> bool {
        trail.clear();
        uint32_t cur = flat_node;
        for (int step = 0; step < kSpaceFlow; ++step) {
            if (holds_out[cur] >= 0) break;
            const double face_val = raw_faces[cur];
            if (face_val >= kSpaceFlat) {
                holds_out[cur] = 1;
                break;
            }
            const Cell cell = unpack_cell(raw_layers.cell_keys[node_col[cur]]);
            const double h = raw_layers.values[cur];
            beside(cell.i, cell.j, h, round_it);
            const bool on_rail = face_val < 0.0;

            bool cradled = false;
            const double h_plus_side = h + kSpaceSide;
            const double h_minus_cradle = h - kSpaceCradle;
            for (int idx = 0; idx < 8; ++idx) {
                const auto& a = round_it[idx];
                if (a.valid && a.h > h_plus_side) {
                    const auto& b = round_it[7 - idx];
                    if (b.valid && b.h >= h_minus_cradle) {
                        cradled = true;
                        break;
                    }
                }
            }
            if (cradled) {
                holds_out[cur] = 1;
                break;
            }

            bool is_ridge = false;
            const double h_minus_slide = h - kSpaceSlide;
            const double h_plus_wall = h + kSpaceWall;
            for (int idx = 0; idx < 4; ++idx) {
                const auto& a = round_it[idx];
                const auto& b = round_it[7 - idx];
                if (a.valid && b.valid &&
                    std::abs(a.h - h) <= kSpaceAlong &&
                    std::abs(b.h - h) <= kSpaceAlong) {
                    const int x = kAcross[idx];
                    const auto& c1 = round_it[x];
                    const auto& c2 = round_it[7 - x];
                    bool drop1 = !c1.valid || c1.flat_idx < 0 || c1.h < h_minus_slide;
                    bool drop2 = !c2.valid || c2.flat_idx < 0 || c2.h < h_minus_slide;
                    if (on_rail && !(drop1 && drop2)) {
                        const bool peak1 = drop1 || c1.h <= h + 1e-3;
                        const bool peak2 = drop2 || c2.h <= h + 1e-3;
                        if (peak1 && peak2) {
                            const int32_t adi = kSteps[x].first;
                            const int32_t adj = kSteps[x].second;
                            const double far_th = h_minus_slide - 0.15;
                            auto check_far = [&](int32_t sgn) -> bool {
                                const auto fhs = raw_layers.at(cell.i + 2 * sgn * adi, cell.j + 2 * sgn * adj);
                                if (fhs.empty()) return true;
                                for (double hh : fhs) {
                                    if (!(hh < far_th || hh > h + kSpaceNearHi)) return false;
                                }
                                return true;
                            };
                            if (!drop1) drop1 = check_far(+1);
                            if (!drop2) drop2 = check_far(-1);
                        }
                    }
                    if (drop1 && drop2) {
                        bool outer_flank =
                            (!c1.valid && c2.valid && c2.flat_idx < 0 && c2.h > h_plus_wall) ||
                            (!c2.valid && c1.valid && c1.flat_idx < 0 && c1.h > h_plus_wall);
                        if (!outer_flank && on_rail) {
                            const int32_t adi = kSteps[x].first;
                            const int32_t adj = kSteps[x].second;
                            auto check_flank = [&](int32_t sgn) -> bool {
                                const auto mhs = raw_layers.at(cell.i + sgn * adi, cell.j + sgn * adj);
                                if (mhs.empty()) return false;
                                double m_lo = 1e30;
                                bool has_mid = false;
                                for (double hh : mhs) {
                                    if (hh > h + 0.5 && hh <= h + 2.5) {
                                        if (hh < m_lo) m_lo = hh;
                                        has_mid = true;
                                    }
                                }
                                if (!has_mid) return false;
                                const auto fhs = raw_layers.at(cell.i + 2 * sgn * adi, cell.j + 2 * sgn * adj);
                                for (double hh : fhs) {
                                    if (hh > m_lo + 0.1 && hh <= h + 3.0) return true;
                                }
                                return false;
                            };
                            if (!c1.valid && c2.valid && c2.flat_idx < 0 && c2.h > h + 0.5) {
                                outer_flank = check_flank(-1);
                            } else if (!c2.valid && c1.valid && c1.flat_idx < 0 && c1.h > h + 0.5) {
                                outer_flank = check_flank(+1);
                            }
                        }
                        if (!outer_flank) {
                            is_ridge = true;
                            break;
                        }
                    }
                }
            }
            if (is_ridge) {
                holds_out[cur] = 1;
                beams_out.push_back(RailNode{cell.i, cell.j, h});
                break;
            }
            if (on_rail) {
                holds_out[cur] = 0;
                break;
            }

            FlatNeighHit lowest{};
            bool has_none = false;
            for (const auto& b : round_it) {
                if (!b.valid) {
                    has_none = true;
                } else if (b.h < h_minus_slide) {
                    if (!lowest.valid || b.h < lowest.h) {
                        lowest = b;
                    }
                }
            }
            if (!lowest.valid || lowest.flat_idx < 0) {
                holds_out[cur] = has_none ? 0 : 1;
                break;
            }
            trail.push_back(cur);
            cur = static_cast<uint32_t>(lowest.flat_idx);
        }
        const int8_t held = (holds_out[cur] >= 0) ? holds_out[cur] : 1;
        for (uint32_t passed : trail) {
            holds_out[passed] = held;
        }
        return held != 0;
    };

    if (reuse_beams && dirty_cell_set) {
        beams_out.reserve(reuse_beams->size());
        for (const auto& rn : *reuse_beams) {
            if (!dirty_cell_set->contains(pack_cell(rn.i, rn.j))) {
                beams_out.push_back(rn);
            }
        }
    }

    kept_out.clear();
    kept_out.reserve(n_cols, n_nodes);
    std::vector<double> keep_buf;
    keep_buf.reserve(8);

    for (std::size_t col = 0; col < n_cols; ++col) {
        const uint32_t a = raw_layers.offsets[col];
        const uint32_t b = raw_layers.offsets[col + 1];
        keep_buf.clear();
        if (dirty_col_mask && reuse_holds && !(*dirty_col_mask)[col]) {
            for (uint32_t f = a; f < b; ++f) {
                holds_out[f] = (*reuse_holds)[f];
                if (holds_out[f] > 0) {
                    keep_buf.push_back(raw_layers.values[f]);
                }
            }
        } else {
            for (uint32_t f = a; f < b; ++f) {
                if (raw_faces[f] >= kSpaceFlat) {
                    holds_out[f] = 1;
                    keep_buf.push_back(raw_layers.values[f]);
                } else if (settle(f)) {
                    keep_buf.push_back(raw_layers.values[f]);
                }
            }
        }
        if (!keep_buf.empty()) {
            kept_out.push_cell(raw_layers.cell_keys[col], keep_buf);
        }
    }

    std::sort(beams_out.begin(), beams_out.end());
    beams_out.erase(std::unique(beams_out.begin(), beams_out.end()), beams_out.end());
}

void copy_spans_table(
    const CellTable<double>& raw_layers,
    const std::vector<SpanRange>& raw_spans,
    CellTable<SpanRange>& spans_out) {
    spans_out.cell_keys = raw_layers.cell_keys;
    spans_out.offsets = raw_layers.offsets;
    spans_out.values = raw_spans;
    spans_out.index = raw_layers.index;
}

struct PartBox {
    btk::core::Vec3d low{};
    btk::core::Vec3d high{};
    std::string name;
};

std::optional<PartBox> object_bbox(const btk::extract::SceneObject& obj) {
    const auto& pos = obj.packed.positions;
    if (pos.size() < 9) return std::nullopt;
    btk::core::Vec3d lo{pos[0], pos[1], pos[2]};
    btk::core::Vec3d hi = lo;
    for (std::size_t k = 3; k + 2 < pos.size(); k += 3) {
        lo.x = std::min(lo.x, static_cast<double>(pos[k + 0]));
        lo.y = std::min(lo.y, static_cast<double>(pos[k + 1]));
        lo.z = std::min(lo.z, static_cast<double>(pos[k + 2]));
        hi.x = std::max(hi.x, static_cast<double>(pos[k + 0]));
        hi.y = std::max(hi.y, static_cast<double>(pos[k + 1]));
        hi.z = std::max(hi.z, static_cast<double>(pos[k + 2]));
    }
    return PartBox{lo, hi, obj.name};
}

} // namespace

RestSpanHit eval_rest_span(const RawTri3d& tri, double x, double z, double r) noexcept {
    const btk::core::Vec3d ab = btk::core::v_sub(tri.b, tri.a);
    const btk::core::Vec3d ac = btk::core::v_sub(tri.c, tri.a);
    btk::core::Vec3d n = btk::core::v_cross(ab, ac);
    const double len = btk::core::v_len(n);
    RestSpanHit hit;
    if (len > 1e-9) {
        n.x /= len;
        n.y /= len;
        n.z /= len;
        if (n.y < 0.0) {
            n.x = -n.x;
            n.y = -n.y;
            n.z = -n.z;
        }
        if (n.y > 1e-3) {
            const double d = ab.x * ac.z - ac.x * ab.z;
            if (std::abs(d) > 1e-18) {
                const double rnx = r * n.x, rny = r * n.y, rnz = r * n.z;
                {
                    const double qx = x - rnx - tri.a.x;
                    const double qz = z - rnz - tri.a.z;
                    const double u = (qx * ac.z - ac.x * qz) / d;
                    const double v = (ab.x * qz - qx * ab.z) / d;
                    if (u >= -1e-6 && v >= -1e-6 && u + v <= 1.0 + 1e-6) {
                        hit.top = tri.a.y + u * ab.y + v * ac.y + rny;
                        hit.facing = n.y;
                    }
                }
                {
                    const double qx = x + rnx - tri.a.x;
                    const double qz = z + rnz - tri.a.z;
                    const double u = (qx * ac.z - ac.x * qz) / d;
                    const double v = (ab.x * qz - qx * ab.z) / d;
                    if (u >= -1e-6 && v >= -1e-6 && u + v <= 1.0 + 1e-6) {
                        hit.under = tri.a.y + u * ab.y + v * ac.y - rny;
                    }
                }
            }
        }
    }
    const double r2 = r * r;
    const btk::core::Vec3d pts[3] = {tri.a, tri.b, tri.c};
    for (int ei = 0; ei < 3; ++ei) {
        const auto& p = pts[ei];
        const auto& q = pts[(ei + 1) % 3];
        const auto e = btk::core::v_sub(q, p);
        const double l2 = e.x * e.x + e.y * e.y + e.z * e.z;
        if (l2 <= 1e-12) continue;
        const double k2 = 1.0 - (e.y * e.y) / l2;
        if (k2 <= 1e-9) continue;
        const double wx = x - p.x;
        const double wz = z - p.z;
        const double along = wx * e.x + wz * e.z;
        const double k1 = -2.0 * along * e.y / l2;
        const double k0 = wx * wx + wz * wz - along * along / l2 - r2;
        const double root = k1 * k1 - 4.0 * k2 * k0;
        if (root < 0.0) continue;
        const double sq = std::sqrt(root);
        const double two_k2 = 2.0 * k2;

        const double up = (-k1 + sq) / two_k2;
        const double t = (along + up * e.y) / l2;
        if (t >= 0.0 && t <= 1.0) {
            const double yt = p.y + up;
            if (yt > hit.top) {
                hit.top = yt;
                hit.facing = 0.0;
            }
        }
        const double up_m = (k1 + sq) / two_k2;
        const double tu = (along - up_m * e.y) / l2;
        if (tu >= 0.0 && tu <= 1.0) {
            const double yu = p.y - up_m;
            if (yu < hit.under) hit.under = yu;
        }
    }
    for (int vi = 0; vi < 3; ++vi) {
        const auto& p = pts[vi];
        const double d2 = (x - p.x) * (x - p.x) + (z - p.z) * (z - p.z);
        if (d2 <= r2) {
            const double s = std::sqrt(r2 - d2);
            if (p.y + s > hit.top) {
                hit.top = p.y + s;
                hit.facing = 0.0;
            }
            if (p.y - s < hit.under) hit.under = p.y - s;
        }
    }
    return hit;
}

RoomAndTops room_and_tops(std::span<const RawTri3d> triangles, double radius) {
    RoomAndTops res;
    if (triangles.empty()) return res;

    std::vector<SpanSample> samples;
    samples.reserve(triangles.size() * 16);
    for (const auto& tri : triangles) {
        append_triangle_spans(tri, false, radius, samples);
    }
    if (samples.empty()) return res;

    res.room.reserve(samples.size() / 4 + 16);
    for (const auto& s : samples) {
        const Cell c = unpack_sort_key(s.sort_key);
        const uint64_t key = pack_cell(c.i, c.j);
        auto [ptr, inserted] = res.room.try_emplace(key, SpanRange{s.under - radius, s.top - radius});
        if (!inserted) {
            ptr->under = std::min(ptr->under, s.under - radius);
            ptr->top = std::max(ptr->top, s.top - radius);
        }
    }

    auto merged = merge_spans(samples, false);
    res.tops.reserve(merged.size());
    for (const auto& m : merged) {
        if (m.on >= kSpaceFlat) {
            res.tops.emplace_back(Cell{m.i, m.j}, m.top - radius);
        }
    }
    return res;
}

Terrain build_ground(
    const std::vector<btk::extract::SceneObject>& scene,
    const std::vector<btk::extract::SceneObject>& parts,
    double radius) {
    Terrain terrain;
    const auto& cat = btk::game::catalog();

    auto cache = std::make_shared<GroundCache>();
    cache->radius = radius;

    std::vector<SpanSample> scene_samples;
    scene_samples.reserve(250000);

    for (const auto& obj : scene) {
        bool is_marker = false;
        for (const auto& mk : cat.markers) {
            if (obj.name.starts_with(mk)) {
                is_marker = true;
                break;
            }
        }
        if (is_marker || btk::game::element_kind(obj.name).has_value()) {
            terrain.marks[obj.name] = obj.at;
        }

        bool is_phys = false;
        bool is_rail = false;
        for (const auto& g : obj.groups) {
            if (g.starts_with("Phys_")) is_phys = true;
            if (g == "Phys_FloorRails") is_rail = true;
        }
        if (is_phys) {
            collect_object_spans(obj, is_rail, radius, scene_samples);
        }
    }
    cache->marks = terrain.marks;
    if (parts.empty()) {
        if (scene_samples.empty()) {
            terrain.cache = std::move(cache);
            return terrain;
        }
        auto merged = merge_spans(scene_samples, true);
        cache->scene_spans = std::move(scene_samples);
        build_raw_grid(merged, radius, cache->raw_layers, cache->raw_faces, cache->raw_spans);
        compute_holding_flat(
            cache->raw_layers, cache->raw_faces, cache->raw_spans,
            cache->holds, terrain.layers, terrain.rails);
        cache->beams = terrain.rails;
        copy_spans_table(cache->raw_layers, cache->raw_spans, terrain.spans);
        terrain.cache = std::move(cache);
        return terrain;
    }

    cache->scene_spans = scene_samples;
    std::vector<SpanSample> all_samples = std::move(scene_samples);
    for (const auto& part : parts) {
        const bool is_rail = part.has_group("Phys_FloorRails");
        collect_object_spans(part, is_rail, radius, all_samples);
    }
    if (all_samples.empty()) {
        terrain.cache = std::move(cache);
        return terrain;
    }

    auto merged = merge_spans(all_samples, true);
    build_raw_grid(merged, radius, cache->raw_layers, cache->raw_faces, cache->raw_spans);
    compute_holding_flat(
        cache->raw_layers, cache->raw_faces, cache->raw_spans,
        cache->holds, terrain.layers, terrain.rails);
    cache->beams = terrain.rails;
    copy_spans_table(cache->raw_layers, cache->raw_spans, terrain.spans);
    terrain.cache = std::move(cache);
    return terrain;
}

GroundWithResult ground_with(
    const std::vector<btk::extract::SceneObject>& scene,
    const std::vector<btk::extract::SceneObject>& fixed,
    const std::vector<btk::extract::SceneObject>& loose,
    double radius,
    const Terrain* full_opt) {
    GroundWithResult res;

    std::vector<PartBox> boxes;
    boxes.reserve(loose.size());
    for (const auto& obj : loose) {
        if (auto b = object_bbox(obj); b.has_value()) {
            boxes.push_back(std::move(*b));
        }
    }

    if (full_opt != nullptr && boxes.empty()) {
        res.terrain = *full_opt;
        return res;
    }

    Terrain owned_full;
    const Terrain* full = full_opt;
    if (full == nullptr) {
        std::vector<btk::extract::SceneObject> all_parts;
        all_parts.reserve(fixed.size() + loose.size());
        all_parts.insert(all_parts.end(), fixed.begin(), fixed.end());
        all_parts.insert(all_parts.end(), loose.begin(), loose.end());
        owned_full = build_ground(scene, all_parts, radius);
        full = &owned_full;
    }

    // Compute bare terrain (scene + fixed, without loose).
    // Fast incremental path when full->cache is available and matches radius.
    Terrain bare;
    if (full->cache && full->cache->radius == radius) {
        const auto& fc = *full->cache;
        // Collect dirty cell keys touched by loose parts.
        std::vector<SpanSample> loose_samples;
        for (const auto& obj : loose) {
            collect_object_spans(obj, obj.has_group("Phys_FloorRails"), radius, loose_samples);
        }
        btk::core::FlatU64Map<uint8_t> dirty_raw(loose_samples.size() / 4 + 16);
        int32_t dmin_i = std::numeric_limits<int32_t>::max();
        int32_t dmax_i = std::numeric_limits<int32_t>::min();
        int32_t dmin_j = std::numeric_limits<int32_t>::max();
        int32_t dmax_j = std::numeric_limits<int32_t>::min();
        for (const auto& s : loose_samples) {
            const Cell c = unpack_sort_key(s.sort_key);
            if (dirty_raw.insert_or_assign(pack_cell(c.i, c.j), 1)) {
                dmin_i = std::min(dmin_i, c.i);
                dmax_i = std::max(dmax_i, c.i);
                dmin_j = std::min(dmin_j, c.j);
                dmax_j = std::max(dmax_j, c.j);
            }
        }

        if (dirty_raw.empty()) {
            bare = *full;
        } else {
            // Re-merge ONLY dirty cells from cached scene_spans + fixed spans.
            std::vector<SpanSample> filtered;
            filtered.reserve(dirty_raw.size() * 8 + 64);
            for (const auto& s : fc.scene_spans) {
                const Cell c = unpack_sort_key(s.sort_key);
                if (c.i >= dmin_i && c.i <= dmax_i && c.j >= dmin_j && c.j <= dmax_j &&
                    dirty_raw.contains(pack_cell(c.i, c.j))) {
                    filtered.push_back(s);
                }
            }
            for (const auto& obj : fixed) {
                if (auto b = object_bbox(obj); b.has_value()) {
                    const int32_t bi0 = static_cast<int32_t>(std::ceil((b->low.x - radius) / kCellSize - 0.5));
                    const int32_t bi1 = static_cast<int32_t>(std::floor((b->high.x + radius) / kCellSize - 0.5));
                    const int32_t bj0 = static_cast<int32_t>(std::ceil((b->low.z - radius) / kCellSize - 0.5));
                    const int32_t bj1 = static_cast<int32_t>(std::floor((b->high.z + radius) / kCellSize - 0.5));
                    if (bi1 < dmin_i || bi0 > dmax_i || bj1 < dmin_j || bj0 > dmax_j) continue;
                }
                std::vector<SpanSample> tmp;
                collect_object_spans(obj, obj.has_group("Phys_FloorRails"), radius, tmp);
                for (const auto& s : tmp) {
                    const Cell c = unpack_sort_key(s.sort_key);
                    if (dirty_raw.contains(pack_cell(c.i, c.j))) {
                        filtered.push_back(s);
                    }
                }
            }
            auto remerged = merge_spans(filtered, true);
            CellTable<double> dirty_layers;
            std::vector<double> dirty_faces;
            std::vector<SpanRange> dirty_spans;
            build_raw_grid(remerged, radius, dirty_layers, dirty_faces, dirty_spans);

            // Build updated raw grid by copying untouched columns from fc and replacing dirty ones,
            // tracking which cells actually changed.
            CellTable<double> new_raw_layers;
            std::vector<double> new_raw_faces;
            std::vector<SpanRange> new_raw_spans;
            std::vector<int8_t> reuse_holds;
            new_raw_layers.reserve(fc.raw_layers.cell_count(), fc.raw_layers.value_count());
            new_raw_faces.reserve(fc.raw_faces.size());
            new_raw_spans.reserve(fc.raw_spans.size());
            reuse_holds.reserve(fc.holds.size());

            std::vector<Cell> changed_cells;
            for (std::size_t col = 0; col < fc.raw_layers.cell_count(); ++col) {
                const uint64_t key = fc.raw_layers.cell_keys[col];
                const uint32_t a = fc.raw_layers.offsets[col];
                const uint32_t b = fc.raw_layers.offsets[col + 1];
                if (!dirty_raw.contains(key)) {
                    const uint32_t ncol = static_cast<uint32_t>(new_raw_layers.cell_keys.size());
                    new_raw_layers.cell_keys.push_back(key);
                    new_raw_layers.index.insert_or_assign(key, ncol);
                    for (uint32_t f = a; f < b; ++f) {
                        new_raw_layers.values.push_back(fc.raw_layers.values[f]);
                        new_raw_faces.push_back(fc.raw_faces[f]);
                        new_raw_spans.push_back(fc.raw_spans[f]);
                        reuse_holds.push_back(fc.holds[f]);
                    }
                    new_raw_layers.offsets.push_back(static_cast<uint32_t>(new_raw_layers.values.size()));
                } else {
                    const uint32_t* dcol = dirty_layers.index.find(key);
                    bool same = false;
                    if (dcol) {
                        const uint32_t da = dirty_layers.offsets[*dcol];
                        const uint32_t db = dirty_layers.offsets[*dcol + 1];
                        if ((db - da) == (b - a)) {
                            same = true;
                            for (uint32_t k = 0; k < (b - a); ++k) {
                                if (dirty_layers.values[da + k] != fc.raw_layers.values[a + k] ||
                                    dirty_faces[da + k] != fc.raw_faces[a + k] ||
                                    dirty_spans[da + k] != fc.raw_spans[a + k]) {
                                    same = false;
                                    break;
                                }
                            }
                        }
                        const uint32_t ncol = static_cast<uint32_t>(new_raw_layers.cell_keys.size());
                        new_raw_layers.cell_keys.push_back(key);
                        new_raw_layers.index.insert_or_assign(key, ncol);
                        for (uint32_t f = da; f < db; ++f) {
                            new_raw_layers.values.push_back(dirty_layers.values[f]);
                            new_raw_faces.push_back(dirty_faces[f]);
                            new_raw_spans.push_back(dirty_spans[f]);
                            reuse_holds.push_back(same ? fc.holds[a + (f - da)] : static_cast<int8_t>(-1));
                        }
                        new_raw_layers.offsets.push_back(static_cast<uint32_t>(new_raw_layers.values.size()));
                    }
                    if (!same) {
                        changed_cells.push_back(unpack_cell(key));
                    }
                }
            }

            // Dilate changed_cells by pad = kSpaceFlow + 2.
            const int32_t pad = kSpaceFlow + 2;
            btk::core::FlatU64Map<uint32_t> halo_set(changed_cells.size() * 16 + 16);
            for (const auto& cc : changed_cells) {
                for (int32_t di = -pad; di <= pad; ++di) {
                    for (int32_t dj = -pad; dj <= pad; ++dj) {
                        halo_set.insert_or_assign(pack_cell(cc.i + di, cc.j + dj), 1);
                    }
                }
            }
            std::vector<uint8_t> dirty_col_mask(new_raw_layers.cell_count(), 0);
            for (std::size_t col = 0; col < new_raw_layers.cell_count(); ++col) {
                if (halo_set.contains(new_raw_layers.cell_keys[col])) {
                    dirty_col_mask[col] = 1;
                }
            }

            std::vector<int8_t> new_holds;
            compute_holding_flat(
                new_raw_layers, new_raw_faces, new_raw_spans,
                new_holds, bare.layers, bare.rails,
                &dirty_col_mask, &reuse_holds, &fc.beams, &halo_set);
            copy_spans_table(new_raw_layers, new_raw_spans, bare.spans);
            bare.marks = fc.marks;
        }
    } else {
        bare = build_ground(scene, fixed, radius);
    }

    auto find_part = [&](Cell cell, double h) -> const std::string* {
        const double x = cell_centre(cell.i);
        const double z = cell_centre(cell.j);
        double best_off = 1e30;
        const std::string* best_name = nullptr;
        for (const auto& b : boxes) {
            const double off = std::max({b.low.x - x, x - b.high.x, b.low.z - z, z - b.high.z, 0.0});
            if (off <= radius + 1.0 &&
                h >= b.low.y - 2.0 * radius - 1.0 &&
                h <= b.high.y + 1.0) {
                if (!best_name || off < best_off) {
                    best_off = off;
                    best_name = &b.name;
                }
            }
        }
        return best_name;
    };

    auto missing = [](double h, std::span<const double> hs) noexcept -> bool {
        for (double other : hs) {
            if (std::abs(h - other) < kSpaceSame) return false;
        }
        return true;
    };

    // Merge bare.layers + on_top heights from full->layers.
    struct PendingTag {
        Cell cell;
        double h;
        std::string name;
    };
    std::vector<PendingTag> on_top_raw;
    std::vector<PendingTag> in_way_raw;

    // Collect extra heights per cell from full->layers that are missing in bare.layers.
    std::map<uint64_t, std::vector<double>> added_heights;
    for (std::size_t col = 0; col < full->layers.cell_count(); ++col) {
        const uint64_t key = full->layers.cell_keys[col];
        const auto fhs = full->layers.col_values(col);
        const auto bhs = bare.layers.at_key(key);
        if (fhs.size() == bhs.size() && std::equal(fhs.begin(), fhs.end(), bhs.begin())) {
            continue;
        }
        const Cell c = unpack_cell(key);
        for (double h : fhs) {
            if (missing(h, bhs)) {
                if (const auto* pname = find_part(c, h)) {
                    added_heights[key].push_back(h);
                    on_top_raw.push_back(PendingTag{c, h, *pname});
                }
            }
        }
    }

    for (std::size_t col = 0; col < bare.layers.cell_count(); ++col) {
        const uint64_t key = bare.layers.cell_keys[col];
        const auto bhs = bare.layers.col_values(col);
        const auto fhs = full->layers.at_key(key);
        if (fhs.size() == bhs.size() && std::equal(fhs.begin(), fhs.end(), bhs.begin())) {
            continue;
        }
        const Cell c = unpack_cell(key);
        for (double h : bhs) {
            if (missing(h, fhs)) {
                if (const auto* pname = find_part(c, h)) {
                    in_way_raw.push_back(PendingTag{c, h, *pname});
                }
            }
        }
    }

    // Build merged Terrain::layers.
    Terrain merged;
    merged.marks = bare.marks;
    merged.spans = bare.spans;
    merged.layers.reserve(bare.layers.cell_count() + added_heights.size(),
                          bare.layers.value_count() + on_top_raw.size());
    std::vector<double> buf;
    for (std::size_t col = 0; col < bare.layers.cell_count(); ++col) {
        const uint64_t key = bare.layers.cell_keys[col];
        const auto bhs = bare.layers.col_values(col);
        auto it = added_heights.find(key);
        if (it == added_heights.end()) {
            merged.layers.push_cell(key, bhs);
        } else {
            buf.assign(bhs.begin(), bhs.end());
            buf.insert(buf.end(), it->second.begin(), it->second.end());
            std::sort(buf.begin(), buf.end());
            merged.layers.push_cell(key, buf);
            added_heights.erase(it);
        }
    }
    for (auto& [key, hs] : added_heights) {
        std::sort(hs.begin(), hs.end());
        merged.layers.push_cell(key, hs);
    }

    // Union rails.
    merged.rails.reserve(bare.rails.size() + full->rails.size());
    std::set_union(
        bare.rails.begin(), bare.rails.end(),
        full->rails.begin(), full->rails.end(),
        std::back_inserter(merged.rails));

    auto find_layer_idx = [&](Cell c, double h) -> int32_t {
        const auto hs = merged.layers_at(c.i, c.j);
        for (std::size_t k = 0; k < hs.size(); ++k) {
            if (hs[k] == h) return static_cast<int32_t>(k);
        }
        return -1;
    };

    for (const auto& t : in_way_raw) {
        const int32_t k = find_layer_idx(t.cell, t.h);
        if (k >= 0) res.in_way[Node{t.cell.i, t.cell.j, k}] = t.name;
    }
    for (const auto& t : on_top_raw) {
        const int32_t k = find_layer_idx(t.cell, t.h);
        if (k >= 0) res.on_top[Node{t.cell.i, t.cell.j, k}] = t.name;
    }
    res.terrain = std::move(merged);
    return res;
}

} // namespace btk::autoplay
