#include "btk/view/preview.hpp"

#include "btk/core/json_util.hpp"
#include "btk/core/project.hpp"
#include "btk/view/render.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <numbers>
#include <sstream>

namespace btk::view {

namespace {

std::pair<btk::core::Vec3d, btk::core::Vec3d> compute_bounds(
    const std::vector<btk::extract::SceneObject>& scene) {
    btk::core::Vec3d lo{1e30, 1e30, 1e30}, hi{-1e30, -1e30, -1e30};
    bool any = false;
    for (const auto& obj : scene) {
        if (!obj.visible || obj.packed.empty()) continue;
        lo.x = std::min(lo.x, obj.packed.bbox_min.x);
        lo.y = std::min(lo.y, obj.packed.bbox_min.y);
        lo.z = std::min(lo.z, obj.packed.bbox_min.z);
        hi.x = std::max(hi.x, obj.packed.bbox_max.x);
        hi.y = std::max(hi.y, obj.packed.bbox_max.y);
        hi.z = std::max(hi.z, obj.packed.bbox_max.z);
        any = true;
    }
    if (!any) return {{-10.0, -5.0, -10.0}, {10.0, 5.0, 10.0}};
    return {lo, hi};
}

std::vector<TraceSample> load_trace_samples(const std::filesystem::path& path) {
    std::vector<TraceSample> out;
    std::ifstream in(path);
    if (!in) return out;
    std::string line;
    int col_f = 0, col_x = 1, col_y = 2, col_z = 3, col_sp = -1;
    bool hdr = false;
    while (std::getline(in, line)) {
        if (line.empty()) continue;
        std::vector<std::string> cols;
        std::size_t s = 0;
        while (s <= line.size()) {
            auto c = line.find(',', s);
            if (c == std::string::npos) { cols.push_back(line.substr(s)); break; }
            cols.push_back(line.substr(s, c - s));
            s = c + 1;
        }
        if (!hdr) {
            hdr = true;
            for (std::size_t i = 0; i < cols.size(); ++i) {
                auto& c = cols[i];
                while (!c.empty() && (c.back() == '\r' || c.back() == ' ')) c.pop_back();
                if (c == "frame") col_f = static_cast<int>(i);
                else if (c == "x" || c == "ball_x") col_x = static_cast<int>(i);
                else if (c == "y" || c == "ball_y") col_y = static_cast<int>(i);
                else if (c == "z" || c == "ball_z") col_z = static_cast<int>(i);
                else if (c == "speed") col_sp = static_cast<int>(i);
            }
            if (cols.size() >= 18 && col_x == 1) { col_x = 15; col_y = 16; col_z = 17; }
            continue;
        }
        const std::size_t need = static_cast<std::size_t>(std::max({col_f, col_x, col_y, col_z})) + 1;
        if (cols.size() < need) continue;
        try {
            TraceSample ts;
            ts.frame = std::stoi(cols[static_cast<std::size_t>(col_f)]);
            ts.pos = {
                std::stod(cols[static_cast<std::size_t>(col_x)]),
                std::stod(cols[static_cast<std::size_t>(col_y)]),
                std::stod(cols[static_cast<std::size_t>(col_z)]),
            };
            if (col_sp >= 0 && static_cast<std::size_t>(col_sp) < cols.size()) {
                ts.speed = std::stod(cols[static_cast<std::size_t>(col_sp)]);
            } else if (!out.empty()) {
                ts.speed = btk::core::v_dist(out.back().pos, ts.pos);
            }
            out.push_back(ts);
        } catch (...) {}
    }
    return out;
}

ProjectFn make_perspective_projector(
    btk::core::Vec3d eye,
    btk::core::Vec3d target,
    double fov_deg,
    int width,
    int height) {
    auto fwd = btk::core::v_sub(target, eye);
    const double fl = std::max(1e-6, btk::core::v_len(fwd));
    fwd = btk::core::v_scale(fwd, 1.0 / fl);
    const btk::core::Vec3d world_up = (std::abs(fwd.y) < 0.98)
        ? btk::core::Vec3d{0, 1, 0} : btk::core::Vec3d{0, 0, 1};
    auto right = btk::core::v_cross(world_up, fwd);
    right = btk::core::v_scale(right, 1.0 / std::max(1e-8, btk::core::v_len(right)));
    const auto up = btk::core::v_cross(fwd, right);
    const double f = (height * 0.5) / std::tan(fov_deg * 0.5 * std::numbers::pi / 180.0);
    const double cx = width * 0.5, cy = height * 0.5;
    return [eye, fwd, right, up, f, cx, cy](btk::core::Vec3d p) -> std::array<double, 3> {
        const auto rel = btk::core::v_sub(p, eye);
        const double vz = btk::core::v_dot(rel, fwd);
        if (vz <= 0.25) return {0.0, 0.0, 0.0};
        return {cx + (btk::core::v_dot(rel, right) / vz) * f,
                cy - (btk::core::v_dot(rel, up) / vz) * f,
                1.0};
    };
}

} // namespace

std::string PreviewBundleManifest::to_json(bool pretty) const {
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_int(doc.get(), root, "schema_version", 1);
    yyjson_mut_obj_add_uint(doc.get(), root, "scene_objects", scene_objects);
    yyjson_mut_obj_add_uint(doc.get(), root, "trace_frames", trace_frames);
    yyjson_mut_val* mp = yyjson_mut_obj(doc.get());
    for (const auto& [k, v] : mechanisms_present) {
        yyjson_mut_obj_add(mp, yyjson_mut_strcpy(doc.get(), k.c_str()), yyjson_mut_int(doc.get(), v));
    }
    yyjson_mut_obj_add_val(doc.get(), root, "mechanisms_present", mp);
    yyjson_mut_val* fm = yyjson_mut_obj(doc.get());
    for (const auto& [k, p] : files) {
        auto ps = p.string();
        yyjson_mut_obj_add(fm, yyjson_mut_strcpy(doc.get(), k.c_str()), yyjson_mut_strcpy(doc.get(), ps.c_str()));
    }
    yyjson_mut_obj_add_val(doc.get(), root, "files", fm);
    return doc.dump(pretty);
}

PreviewBundleManifest render_review_bundle(
    const std::vector<btk::extract::SceneObject>& scene,
    const std::filesystem::path& out_dir,
    const PreviewBundleOptions& opts) {
    std::filesystem::create_directories(out_dir);
    PreviewBundleManifest man;
    man.scene_objects = scene.size();

    const auto [lo, hi] = compute_bounds(scene);
    const btk::core::Vec3d mid{0.5 * (lo.x + hi.x), 0.5 * (lo.y + hi.y), 0.5 * (lo.z + hi.z)};
    if (opts.width <= 0 || opts.height <= 0 || opts.width > 16384 || opts.height > 16384)
        throw std::invalid_argument("preview dimensions must be in 1..16384");
    // At the centre plane an object of unit length projects to focal_length / radius pixels.
    const double focal = 0.5 * opts.height / std::tan(25.0 * std::numbers::pi / 180.0);
    const double radius = opts.scale ? focal / *opts.scale : std::max(30.0, btk::core::v_dist(lo, hi) * 0.80);
    const double yaw_rad = opts.yaw * std::numbers::pi / 180.0;
    const double pitch_rad = opts.pitch * std::numbers::pi / 180.0;
    const btk::core::Vec3d eye{
        mid.x + radius * std::cos(pitch_rad) * std::sin(yaw_rad),
        mid.y + radius * std::sin(pitch_rad),
        mid.z + radius * std::cos(pitch_rad) * std::cos(yaw_rad),
    };

    RenderOptions ropts;
    ropts.width = opts.width;
    ropts.height = opts.height;
    ropts.textures_dir = opts.textures_dir;
    ropts.game_dir = opts.game_dir;

    // 1. Clean panorama
    auto pano = render_scene_perspective(scene, eye, mid, 50.0, ropts);
    const auto pano_path = out_dir / "panorama.png";
    pano.write_png(pano_path);
    man.files["panorama"] = pano_path;

    // 2. Annotated overview
    auto [labels, present] = mechanism_labels(scene, {lo.x - 5.0, hi.x + 5.0, lo.z - 5.0, hi.z + 5.0});
    man.mechanisms_present = std::move(present);
    std::vector<OverlayItem> overlays = std::move(labels);
    if (!opts.partial_occlusion_points.empty() || !opts.blind_spot_points.empty()) {
        auto occ = occlusion_overlays(opts.partial_occlusion_points, opts.blind_spot_points);
        overlays.insert(overlays.end(), occ.begin(), occ.end());
    }
    if (opts.trace_csv.has_value() && std::filesystem::is_regular_file(*opts.trace_csv)) {
        auto ts = load_trace_samples(*opts.trace_csv);
        man.trace_frames = ts.size();
        auto to = trace_overlays(ts);
        overlays.insert(overlays.end(), to.begin(), to.end());
    }
    if (opts.include_overview) {
        auto over = pano;
        draw_overlays(over, overlays, make_perspective_projector(eye, mid, 50.0, ropts.width, ropts.height));
        const auto over_path = out_dir / "overview.png";
        over.write_png(over_path);
        man.files["overview"] = over_path;
    }

    // 3. Optional 4-way isometric contact sheet (45/135/225/315 deg)
    if (opts.include_iso_4way) {
        RenderOptions iopts;
        iopts.width = std::max(320, opts.width / 2);
        iopts.height = std::max(240, opts.height / 2);
        iopts.textures_dir = opts.textures_dir;
        iopts.game_dir = opts.game_dir;
        std::vector<std::pair<std::string, Canvas>> panels;
        for (double ydeg : {45.0, 135.0, 225.0, 315.0}) {
            const double yr = ydeg * std::numbers::pi / 180.0;
            const double pr = 35.0 * std::numbers::pi / 180.0;
            btk::core::Vec3d ieye{
                mid.x + radius * std::cos(pr) * std::sin(yr),
                mid.y + radius * std::sin(pr),
                mid.z + radius * std::cos(pr) * std::cos(yr),
            };
            auto c = render_scene_perspective(scene, ieye, mid, 50.0, iopts);
            draw_overlays(c, overlays, make_perspective_projector(ieye, mid, 50.0, iopts.width, iopts.height));
            panels.emplace_back("ISO " + std::to_string(static_cast<int>(ydeg)), std::move(c));
        }
        auto sheet = build_contact_sheet(panels, 2, 8);
        const auto iso_path = out_dir / "iso_4way.png";
        sheet.write_png(iso_path);
        man.files["iso_4way"] = iso_path;
    }

    man.manifest_path = out_dir / "preview_manifest.json";
    btk::core::write_text_atomic(man.manifest_path, man.to_json(true) + "\n");
    return man;
}

std::filesystem::path render_camera_pov_sheet(
    const std::vector<btk::extract::SceneObject>& scene,
    btk::core::Vec3d target_position,
    const std::filesystem::path& out_path,
    std::string_view label,
    std::string_view kind,
    const std::map<std::string, CameraPovDirDetail>& details,
    int panel_w,
    int panel_h,
    std::optional<std::filesystem::path> game_dir,
    std::optional<std::filesystem::path> textures_dir) {
    const int banner_h = 28;
    const int header_h = 22;
    const int gap = 4;
    Canvas sheet(panel_w * 2 + gap, banner_h + (panel_h + header_h) * 2 + gap, Rgba{18, 20, 26, 255});

    const btk::core::Vec3d ball_pos{target_position.x, target_position.y + 1.0, target_position.z};
    std::ostringstream title;
    title << kind << " | " << (label.empty() ? "sample" : label) << " @ ("
          << std::fixed << std::setprecision(1) << target_position.x << ", "
          << target_position.y << ", " << target_position.z << ") | InGameCam 58deg (+22/+35)";
    const Rgba title_col = (kind == "blind_spot" || kind == "forced_switch")
        ? Rgba{255, 95, 95, 255} : Rgba{255, 200, 80, 255};
    sheet.draw_text(8, 8, title.str(), title_col, 1);

    const std::array<std::pair<std::string, btk::core::Vec3d>, 4> dirs = {{
        {"+X", {22.0, 35.0, 0.0}},
        {"+Z", {0.0, 35.0, 22.0}},
        {"-X", {-22.0, 35.0, 0.0}},
        {"-Z", {0.0, 35.0, -22.0}},
    }};

    RenderOptions ropts;
    ropts.width = panel_w;
    ropts.height = panel_h;
    ropts.textures_dir = textures_dir;
    ropts.game_dir = game_dir;
    ropts.horizontal_fov = true;
    ropts.skip_pov_ignored_groups = true;
    const std::size_t max_chars = static_cast<std::size_t>(std::max(8, (panel_w - 12) / 6));

    for (std::size_t idx = 0; idx < 4; ++idx) {
        const auto& [dname, off] = dirs[idx];
        const btk::core::Vec3d eye{ball_pos.x + off.x, ball_pos.y + off.y, ball_pos.z + off.z};
        auto panel = render_scene_perspective(scene, eye, ball_pos, 58.0, ropts);

        // Depth-aware POV target ball marker: green ring when clear, red ring + crosshair when occluded.
        const int pcx = panel_w / 2;
        const int pcy = panel_h / 2;
        const float ball_dist = static_cast<float>(btk::core::v_dist(eye, ball_pos));
        const float t_inv_z = (ball_dist > 1e-6f) ? (1.0f / ball_dist) : 0.0f;
        const bool occluded_pix = panel.is_inv_depth() && (panel.depth_at(pcx, pcy) > t_inv_z + 1e-4f);
        const Rgba marker_col = occluded_pix ? Rgba{255, 70, 70, 255} : Rgba{80, 255, 110, 255};
        const int r = 10;
        panel.draw_circle(pcx, pcy, r, marker_col, 2);
        if (occluded_pix) {
            panel.draw_line(pcx - r - 4, pcy, pcx + r + 4, pcy, marker_col, 2);
            panel.draw_line(pcx, pcy - r - 4, pcx, pcy + r + 4, marker_col, 2);
        }

        const int col_i = static_cast<int>(idx % 2);
        const int row_i = static_cast<int>(idx / 2);
        const int x0 = col_i * (panel_w + gap);
        const int y0 = banner_h + row_i * (panel_h + header_h + gap);

        auto dit = details.find(dname);
        if (dit != details.end()) {
            const bool is_blocked = dit->second.blocked &&
                                    (dit->second.occluded_fraction > 0.0 || !dit->second.primary_occluder.empty());
            if (is_blocked) {
                const int pct = static_cast<int>(std::lround(dit->second.occluded_fraction * 100.0));
                const std::string occ_name = dit->second.primary_occluder.empty()
                    ? std::string("?")
                    : dit->second.primary_occluder;
                const Rgba bar_col = (pct >= 80) ? Rgba{110, 28, 28, 255} : Rgba{120, 80, 20, 255};
                std::string bar_txt = dname + ": BLOCKED " + std::to_string(pct) + "% (" + occ_name + ")";
                if (bar_txt.size() > max_chars) bar_txt.resize(max_chars);
                sheet.fill_rect(x0, y0, x0 + panel_w - 1, y0 + header_h - 1, bar_col);
                sheet.draw_text(x0 + 6, y0 + 6, bar_txt, Rgba{255, 220, 220, 255}, 1);
            } else {
                sheet.fill_rect(x0, y0, x0 + panel_w - 1, y0 + header_h - 1, Rgba{24, 78, 42, 255});
                sheet.draw_text(x0 + 6, y0 + 6, dname + ": CLEAR", Rgba{210, 255, 220, 255}, 1);
            }
        } else if (occluded_pix) {
            std::string bar_txt = dname + ": BLOCKED";
            if (bar_txt.size() > max_chars) bar_txt.resize(max_chars);
            sheet.fill_rect(x0, y0, x0 + panel_w - 1, y0 + header_h - 1, Rgba{110, 28, 28, 255});
            sheet.draw_text(x0 + 6, y0 + 6, bar_txt, Rgba{255, 220, 220, 255}, 1);
        } else {
            sheet.fill_rect(x0, y0, x0 + panel_w - 1, y0 + header_h - 1, Rgba{24, 78, 42, 255});
            sheet.draw_text(x0 + 6, y0 + 6, dname + ": CLEAR", Rgba{210, 255, 220, 255}, 1);
        }
        sheet.blit(panel, x0, y0 + header_h);
    }

    sheet.write_png(out_path);
    return out_path;
}

} // namespace btk::view
