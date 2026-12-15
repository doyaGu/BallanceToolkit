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
        std::vector<std::vector<const btk::core::Triangle*>> layers_faces;
        std::vector<std::vector<btk::core::ShadowTri3>> layers_up;
        for (const auto* tp : group) {
            const bool up = is_upward_tri(tp->points);
            bool placed = false;
            for (std::size_t li = 0; li < layers_faces.size(); ++li) {
                bool conflict = false;
                if (up) {
                    for (const auto& other : layers_up[li]) {
                        if (btk::core::tris_vertical_overlap(tp->points, other, gap)) {
                            conflict = true;
                            break;
                        }
                    }
                }
                if (!conflict) {
                    layers_faces[li].push_back(tp);
                    if (up) layers_up[li].push_back(tp->points);
                    placed = true;
                    break;
                }
            }
            if (!placed) {
                layers_faces.push_back({tp});
                layers_up.emplace_back();
                if (up) layers_up.back().push_back(tp->points);
            }
        }
        for (const auto& lf : layers_faces) {
            btk::core::MeshBuilder lm;
            for (const auto* tp : lf) append_tri(lm, *tp);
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
