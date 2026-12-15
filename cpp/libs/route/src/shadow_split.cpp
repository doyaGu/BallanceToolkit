#include "btk/route/shadow_split.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>

namespace btk::route {

namespace {

bool xz_overlap(const Box6& a, const Box6& b, double pad = kShadowPad) noexcept {
    return (std::min(a[1], b[1]) - std::max(a[0], b[0]) > -pad) &&
           (std::min(a[5], b[5]) - std::max(a[4], b[4]) > -pad);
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

} // namespace

bool aabb_shadow_hazard(const Box6& a, const Box6& b) noexcept {
    if (!xz_overlap(a, b)) return false;
    if (a[3] > b[3] + kShadowVerticalGap && a[2] <= b[3] + kShadowBallHeight) return true;
    if (b[3] > a[3] + kShadowVerticalGap && b[2] <= a[3] + kShadowBallHeight) return true;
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
