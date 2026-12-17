#include "btk/view/render.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

namespace btk::view {

namespace {

Rgba base_color_for_object(const btk::extract::SceneObject& obj) noexcept {
    for (const auto& g : obj.groups) {
        if (g == "Phys_FloorRails") return {210, 175, 95, 255};
        if (g == "Phys_FloorStopper") return {160, 110, 85, 255};
        if (g == "PS_Levelstart") return {80, 210, 120, 255};
        if (g == "PC_Checkpoints") return {90, 180, 250, 255};
        if (g == "PE_Levelende") return {245, 115, 90, 255};
        if (g == "DepthTestCubes") return {200, 50, 50, 100};
    }
    return {150, 165, 180, 255};
}

Rgba shade_tri(Rgba base, const btk::core::Vec3d& normal) noexcept {
    const double len = btk::core::v_len(normal);
    const btk::core::Vec3d n = (len > 1e-8) ? btk::core::v_scale(normal, 1.0 / len) : btk::core::Vec3d{0, 1, 0};
    const btk::core::Vec3d light{0.35, 0.85, 0.39};
    const double ndl = std::clamp(std::abs(btk::core::v_dot(n, light)), 0.0, 1.0);
    const double k = 0.38 + 0.62 * ndl;
    return {
        static_cast<uint8_t>(std::clamp(base.r * k, 0.0, 255.0)),
        static_cast<uint8_t>(std::clamp(base.g * k, 0.0, 255.0)),
        static_cast<uint8_t>(std::clamp(base.b * k, 0.0, 255.0)),
        base.a,
    };
}

std::pair<btk::core::Vec3d, btk::core::Vec3d> scene_bounds(
    const std::vector<btk::extract::SceneObject>& scene) noexcept {
    btk::core::Vec3d lo{1e18, 1e18, 1e18};
    btk::core::Vec3d hi{-1e18, -1e18, -1e18};
    bool any = false;
    for (const auto& obj : scene) {
        if (!obj.visible || obj.packed.empty()) continue;
        any = true;
        lo.x = std::min(lo.x, obj.packed.bbox_min.x);
        lo.y = std::min(lo.y, obj.packed.bbox_min.y);
        lo.z = std::min(lo.z, obj.packed.bbox_min.z);
        hi.x = std::max(hi.x, obj.packed.bbox_max.x);
        hi.y = std::max(hi.y, obj.packed.bbox_max.y);
        hi.z = std::max(hi.z, obj.packed.bbox_max.z);
    }
    if (!any) return {{-10, -10, -10}, {10, 10, 10}};
    return {lo, hi};
}

} // namespace

Canvas render_scene_ortho(
    const std::vector<btk::extract::SceneObject>& scene,
    const RenderOptions& opts) {
    Canvas canvas(opts.width, opts.height, opts.background);
    canvas.enable_depth();
    const auto [lo, hi] = scene_bounds(scene);
    const double span_x = std::max(1.0, hi.x - lo.x);
    const double span_z = std::max(1.0, hi.z - lo.z);
    const double usable_w = opts.width * (1.0 - 2.0 * opts.margin);
    const double usable_h = opts.height * (1.0 - 2.0 * opts.margin);
    const double scale = std::min(usable_w / span_x, usable_h / span_z);
    const double cx = 0.5 * (lo.x + hi.x);
    const double cz = 0.5 * (lo.z + hi.z);

    auto project = [&](float x, float y, float z) -> std::array<float, 3> {
        const float sx = static_cast<float>(opts.width * 0.5 + (x - cx) * scale);
        const float sy = static_cast<float>(opts.height * 0.5 - (z - cz) * scale);
        const float sz = static_cast<float>(hi.y - y); // smaller depth = higher Y
        return {sx, sy, sz};
    };

    for (const auto& obj : scene) {
        if (!obj.visible || obj.packed.empty()) continue;
        const auto base = base_color_for_object(obj);
        const auto& pos = obj.packed.positions;
        const std::size_t n_tris = pos.size() / 9;
        for (std::size_t t = 0; t < n_tris; ++t) {
            const float* p = pos.data() + t * 9;
            const btk::core::Vec3d a{p[0], p[1], p[2]};
            const btk::core::Vec3d b{p[3], p[4], p[5]};
            const btk::core::Vec3d c{p[6], p[7], p[8]};
            const auto n = btk::core::v_cross(btk::core::v_sub(b, a), btk::core::v_sub(c, a));
            const auto col = shade_tri(base, n);
            const auto s0 = project(p[0], p[1], p[2]);
            const auto s1 = project(p[3], p[4], p[5]);
            const auto s2 = project(p[6], p[7], p[8]);
            canvas.fill_triangle_z(s0[0], s0[1], s0[2], s1[0], s1[1], s1[2], s2[0], s2[1], s2[2], col);
        }
    }
    return canvas;
}

Canvas render_scene_perspective(
    const std::vector<btk::extract::SceneObject>& scene,
    btk::core::Vec3d eye,
    btk::core::Vec3d target,
    double fov_deg,
    const RenderOptions& opts) {
    Canvas canvas(opts.width, opts.height, opts.background);
    canvas.enable_depth();

    auto fwd = btk::core::v_sub(target, eye);
    const double fl = btk::core::v_len(fwd);
    if (fl < 1e-6) return canvas;
    fwd = btk::core::v_scale(fwd, 1.0 / fl);
    const btk::core::Vec3d world_up = (std::abs(fwd.y) < 0.98)
        ? btk::core::Vec3d{0, 1, 0}
        : btk::core::Vec3d{0, 0, 1};
    auto right = btk::core::v_cross(world_up, fwd);
    right = btk::core::v_scale(right, 1.0 / std::max(1e-8, btk::core::v_len(right)));
    const auto up = btk::core::v_cross(fwd, right);

    const double f = (opts.height * 0.5) / std::tan(fov_deg * 0.5 * std::numbers::pi / 180.0);
    const double cx = opts.width * 0.5;
    const double cy = opts.height * 0.5;

    auto project = [&](const btk::core::Vec3d& p, float& sx, float& sy, float& sz) -> bool {
        const auto rel = btk::core::v_sub(p, eye);
        const double vz = btk::core::v_dot(rel, fwd);
        if (vz <= 0.25) return false;
        const double vx = btk::core::v_dot(rel, right);
        const double vy = btk::core::v_dot(rel, up);
        sx = static_cast<float>(cx + (vx / vz) * f);
        sy = static_cast<float>(cy - (vy / vz) * f);
        sz = static_cast<float>(vz);
        return true;
    };

    for (const auto& obj : scene) {
        if (!obj.visible || obj.packed.empty()) continue;
        const auto base = base_color_for_object(obj);
        const auto& pos = obj.packed.positions;
        const std::size_t n_tris = pos.size() / 9;
        for (std::size_t t = 0; t < n_tris; ++t) {
            const float* p = pos.data() + t * 9;
            const btk::core::Vec3d a{p[0], p[1], p[2]};
            const btk::core::Vec3d b{p[3], p[4], p[5]};
            const btk::core::Vec3d c{p[6], p[7], p[8]};
            float x0, y0, z0, x1, y1, z1, x2, y2, z2;
            if (!project(a, x0, y0, z0) || !project(b, x1, y1, z1) || !project(c, x2, y2, z2)) continue;
            const auto n = btk::core::v_cross(btk::core::v_sub(b, a), btk::core::v_sub(c, a));
            const auto col = shade_tri(base, n);
            canvas.fill_triangle_z(x0, y0, z0, x1, y1, z1, x2, y2, z2, col);
        }
    }
    return canvas;
}

std::vector<std::filesystem::path> render_preview_bundle(
    const std::vector<btk::extract::SceneObject>& scene,
    const std::filesystem::path& out_dir,
    const RenderOptions& opts) {
    std::filesystem::create_directories(out_dir);
    const auto top = render_scene_ortho(scene, opts);
    const auto [lo, hi] = scene_bounds(scene);
    const btk::core::Vec3d mid{0.5 * (lo.x + hi.x), 0.5 * (lo.y + hi.y), 0.5 * (lo.z + hi.z)};
    const double radius = std::max(25.0, btk::core::v_dist(lo, hi) * 0.75);
    const btk::core::Vec3d iso_eye{mid.x + radius * 0.65, mid.y + radius * 0.55, mid.z + radius * 0.65};
    const auto iso = render_scene_perspective(scene, iso_eye, mid, 50.0, opts);

    const auto top_path = out_dir / "preview_top.png";
    const auto iso_path = out_dir / "preview_iso.png";
    const auto sheet_path = out_dir / "preview_sheet.png";
    top.write_png(top_path);
    iso.write_png(iso_path);
    const auto sheet = build_contact_sheet({{"TOP", top}, {"ISO", iso}}, 2, 12);
    sheet.write_png(sheet_path);
    return {top_path, iso_path, sheet_path};
}

} // namespace btk::view
