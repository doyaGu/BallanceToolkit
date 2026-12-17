#include "btk/view/sheet.hpp"

#include "btk/game/catalog.hpp"
#include "btk/view/render.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace btk::view {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr int kGap = 8;
constexpr int kTitleH = 18;
constexpr int kLegendLineH = 16;
constexpr Rgba kSheetBg{12, 12, 16, 255};
constexpr Rgba kPanelBg{24, 26, 32, 255};
constexpr Rgba kTitleText{220, 220, 220, 255};
constexpr std::array<float, 3> kLightDir{0.34815531f, 0.79578357f, -0.49736473f};

struct OrthoCam {
    double yaw_deg = 0.0;
    double pitch_deg = 90.0;
    btk::core::Vec3d right{};
    btk::core::Vec3d up{};
    btk::core::Vec3d forward{}; // toward viewer
    double min_u = 0.0;
    double max_u = 1.0;
    double min_v = 0.0;
    double max_v = 1.0;
    double scale = 8.0;
    int width = 128;
    int height = 128;

    OrthoCam(double yaw, double pitch, const std::array<double, 6>& bounds, double req_scale, int max_dim)
        : yaw_deg(yaw), pitch_deg(pitch), scale(std::max(0.5, req_scale)) {
        const double yr = yaw * kPi / 180.0;
        const double pr = pitch * kPi / 180.0;
        const double cy = std::cos(yr), sy = std::sin(yr);
        const double cp = std::cos(pr), sp = std::sin(pr);
        // Exact match to ballance/view/render.py:109-115:
        // yaw=0 looks along +Z, pitch>0 looks down; right=(cos y, 0, -sin y)
        const btk::core::Vec3d look{sy * cp, -sp, cy * cp};
        right = {cy, 0.0, -sy};
        up = btk::core::v_cross(look, right);
        if (up.y < 0.0 || (std::abs(up.y) < 1e-9 && (up.x * sy + up.z * cy) < 0.0)) {
            up = {-up.x, -up.y, -up.z};
        }
        forward = {-look.x, -look.y, -look.z}; // toward viewer

        min_u = std::numeric_limits<double>::infinity();
        max_u = -std::numeric_limits<double>::infinity();
        min_v = std::numeric_limits<double>::infinity();
        max_v = -std::numeric_limits<double>::infinity();
        for (int ix : {0, 1}) {
            for (int iy : {2, 3}) {
                for (int iz : {4, 5}) {
                    const btk::core::Vec3d p{bounds[ix], bounds[iy], bounds[iz]};
                    const double u = p.x * right.x + p.y * right.y + p.z * right.z;
                    const double v = p.x * up.x + p.y * up.y + p.z * up.z;
                    min_u = std::min(min_u, u);
                    max_u = std::max(max_u, u);
                    min_v = std::min(min_v, v);
                    max_v = std::max(max_v, v);
                }
            }
        }
        const double span_u = std::max(1.0, max_u - min_u);
        const double span_v = std::max(1.0, max_v - min_v);
        if (max_dim > 0) {
            const double max_s = static_cast<double>(max_dim - 16) / std::max(span_u, span_v);
            if (scale > max_s) scale = std::max(0.5, max_s);
        }
        width = std::clamp(static_cast<int>(std::ceil(span_u * scale)) + 16, 96, std::max(96, max_dim));
        height = std::clamp(static_cast<int>(std::ceil(span_v * scale)) + 16, 96, std::max(96, max_dim));
    }

    std::array<double, 3> project(btk::core::Vec3d p) const noexcept {
        const double u = p.x * right.x + p.y * right.y + p.z * right.z;
        const double v = p.x * up.x + p.y * up.y + p.z * up.z;
        const double d = p.x * forward.x + p.y * forward.y + p.z * forward.z;
        const double px = (u - min_u) * scale + 8.0;
        const double py = static_cast<double>(height) - 8.0 - (v - min_v) * scale;
        return {px, py, -d}; // smaller depth is closer to viewer
    }

    std::string axes_label() const {
        auto axis_name = [](btk::core::Vec3d v) -> std::string {
            const double ax = std::abs(v.x), ay = std::abs(v.y), az = std::abs(v.z);
            if (ax >= ay && ax >= az) return v.x >= 0 ? "+X" : "-X";
            if (ay >= ax && ay >= az) return v.y >= 0 ? "+Y" : "-Y";
            return v.z >= 0 ? "+Z" : "-Z";
        };
        return "right=" + axis_name(right) + " up=" + axis_name(up);
    }
};

std::string_view material_name_for_tri(const btk::core::PackedGeometry& packed, std::size_t t) noexcept {
    if (t >= packed.tri_material_id.size()) return {};
    const uint32_t mid = packed.tri_material_id[t];
    if (mid == 0) return {};
    auto it = packed.material_names_by_id.find(mid);
    if (it == packed.material_names_by_id.end()) return {};
    return it->second;
}

Canvas render_ortho_panel(
    const std::vector<btk::extract::SceneObject>& scene,
    const TextureBank& textures,
    const OrthoCam& cam,
    const std::array<double, 6>& bounds,
    const std::vector<OverlayItem>& overlays) {
    Canvas canvas(cam.width, cam.height, kPanelBg);
    canvas.enable_depth();

    for (const auto& obj : scene) {
        if (!obj.visible || obj.packed.empty()) continue;
        if (obj.name.rfind("SkyLayer", 0) == 0 || obj.has_group("SkyLayer")) continue;
        const auto& pos = obj.packed.positions;
        const std::size_t n_tris = pos.size() / 9;
        const bool has_norm = obj.packed.normals.size() == n_tris * 9;
        const bool has_uv = obj.packed.uvs.size() == n_tris * 6;

        for (std::size_t t = 0; t < n_tris; ++t) {
            const float* p = pos.data() + t * 9;
            const btk::core::Vec3d a{p[0], p[1], p[2]};
            const btk::core::Vec3d b{p[3], p[4], p[5]};
            const btk::core::Vec3d c{p[6], p[7], p[8]};

            const double t_min_x = std::min({a.x, b.x, c.x});
            const double t_max_x = std::max({a.x, b.x, c.x});
            const double t_min_y = std::min({a.y, b.y, c.y});
            const double t_max_y = std::max({a.y, b.y, c.y});
            const double t_min_z = std::min({a.z, b.z, c.z});
            const double t_max_z = std::max({a.z, b.z, c.z});
            if (t_max_x < bounds[0] || t_min_x > bounds[1] ||
                t_max_z < bounds[4] || t_min_z > bounds[5] ||
                t_max_y < bounds[2] - 50.0 || t_min_y > bounds[3] + 50.0) {
                continue;
            }

            const auto fn = btk::core::v_cross(btk::core::v_sub(b, a), btk::core::v_sub(c, a));
            const double flen = btk::core::v_len(fn);
            if (flen < 1e-9) continue;
            const btk::core::Vec3d ufn = btk::core::v_scale(fn, 1.0 / flen);

            const std::string_view mat = material_name_for_tri(obj.packed, t);
            const bool rail = is_rail_material(obj, mat);

            TriangleShading shading;
            shading.base_color = rail ? Rgba{175, 185, 210, 255} : colour_of_object(obj, mat);
            shading.is_rail = rail;
            shading.perspective = false;
            shading.flat_normal = {static_cast<float>(ufn.x), static_cast<float>(ufn.y), static_cast<float>(ufn.z)};
            shading.light_dir = kLightDir;
            shading.view_dir = {
                static_cast<float>(cam.forward.x),
                static_cast<float>(cam.forward.y),
                static_cast<float>(cam.forward.z),
            };
            if (!rail && has_uv) {
                shading.texture = textures.get(mat);
            }

            std::array<std::array<float, 3>, 3> vnorms{};
            if (has_norm) {
                const float* np = obj.packed.normals.data() + t * 9;
                bool all_ok = true;
                bool differs = false;
                for (int k = 0; k < 3; ++k) {
                    const float nx = np[k * 3 + 0];
                    const float ny = np[k * 3 + 1];
                    const float nz = np[k * 3 + 2];
                    const float nl = std::sqrt(nx * nx + ny * ny + nz * nz);
                    if (nl < 1e-6f) {
                        all_ok = false;
                        break;
                    }
                    vnorms[static_cast<std::size_t>(k)] = {nx / nl, ny / nl, nz / nl};
                    const float dot = vnorms[static_cast<std::size_t>(k)][0] * shading.flat_normal[0] +
                                      vnorms[static_cast<std::size_t>(k)][1] * shading.flat_normal[1] +
                                      vnorms[static_cast<std::size_t>(k)][2] * shading.flat_normal[2];
                    if (dot < 0.999f) differs = true;
                }
                if (all_ok && differs) {
                    shading.smooth_normals = true;
                }
            }

            const float* uvp = has_uv ? (obj.packed.uvs.data() + t * 6) : nullptr;
            const auto pa = cam.project(a);
            const auto pb = cam.project(b);
            const auto pc = cam.project(c);
            const LitVertex lv0{
                static_cast<float>(pa[0]), static_cast<float>(pa[1]), static_cast<float>(pa[2]),
                uvp ? uvp[0] : 0.0f, uvp ? uvp[1] : 0.0f,
                vnorms[0][0], vnorms[0][1], vnorms[0][2],
            };
            const LitVertex lv1{
                static_cast<float>(pb[0]), static_cast<float>(pb[1]), static_cast<float>(pb[2]),
                uvp ? uvp[2] : 0.0f, uvp ? uvp[3] : 0.0f,
                vnorms[1][0], vnorms[1][1], vnorms[1][2],
            };
            const LitVertex lv2{
                static_cast<float>(pc[0]), static_cast<float>(pc[1]), static_cast<float>(pc[2]),
                uvp ? uvp[4] : 0.0f, uvp ? uvp[5] : 0.0f,
                vnorms[2][0], vnorms[2][1], vnorms[2][2],
            };
            canvas.fill_triangle_lit(lv0, lv1, lv2, shading);
        }
    }

    auto inside_bounds = [&](btk::core::Vec3d pt) noexcept {
        return pt.x >= bounds[0] - 1e-3 && pt.x <= bounds[1] + 1e-3 &&
               pt.z >= bounds[4] - 1e-3 && pt.z <= bounds[5] + 1e-3;
    };
    draw_overlays(canvas, overlays, [&](btk::core::Vec3d pt) {
        if (!inside_bounds(pt)) return std::array<double, 3>{-1e6, -1e6, -1.0};
        const auto p = cam.project(pt);
        return std::array<double, 3>{p[0], p[1], 1.0};
    });
    return canvas;
}

} // namespace

double ViewFrame::floor_y(double x, double z) const noexcept {
    bool found = false;
    double best = -std::numeric_limits<double>::infinity();
    for (const auto& p : floor_points) {
        if (std::abs(p.x - x) < 3.0 && std::abs(p.z - z) < 3.0) {
            best = std::max(best, p.y);
            found = true;
        }
    }
    return (found ? best : (y0 + y1) * 0.5) + 0.3;
}

std::optional<std::array<double, 4>> around_box(
    const std::vector<btk::extract::SceneObject>& scene,
    std::string_view name,
    double reach) {
    for (const auto& obj : scene) {
        if (obj.name == name) {
            return std::array<double, 4>{obj.at.x - reach, obj.at.x + reach, obj.at.z - reach, obj.at.z + reach};
        }
    }
    return std::nullopt;
}

ViewFrame compute_view_frame(
    const std::vector<btk::extract::SceneObject>& scene,
    const std::vector<RoutePointEntry>& route_points,
    const std::optional<std::array<double, 4>>& box,
    const std::optional<std::array<double, 2>>& heights) {
    std::vector<btk::core::Vec3d> floors;
    std::vector<btk::core::Vec3d> all_pts;
    for (const auto& obj : scene) {
        if (!obj.visible || obj.packed.empty()) continue;
        if (obj.name.rfind("SkyLayer", 0) == 0 || obj.has_group("SkyLayer")) continue;
        const bool is_floor = std::find(obj.groups.begin(), obj.groups.end(), "Phys_Floors") != obj.groups.end();
        const auto& pos = obj.packed.positions;
        for (std::size_t i = 0; i + 2 < pos.size(); i += 3) {
            const btk::core::Vec3d pt{pos[i], pos[i + 1], pos[i + 2]};
            if (is_floor) floors.push_back(pt);
            all_pts.push_back(pt);
        }
    }

    ViewFrame out;
    if (box.has_value()) {
        out.x0 = (*box)[0];
        out.x1 = (*box)[1];
        out.z0 = (*box)[2];
        out.z1 = (*box)[3];
    } else {
        double min_x = std::numeric_limits<double>::infinity();
        double max_x = -std::numeric_limits<double>::infinity();
        double min_z = std::numeric_limits<double>::infinity();
        double max_z = -std::numeric_limits<double>::infinity();
        auto expand_xz = [&](double x, double z) {
            min_x = std::min(min_x, x);
            max_x = std::max(max_x, x);
            min_z = std::min(min_z, z);
            max_z = std::max(max_z, z);
        };
        if (!floors.empty()) {
            for (const auto& p : floors) expand_xz(p.x, p.z);
            for (const auto& rp : route_points) expand_xz(rp.x, rp.z);
        } else if (!route_points.empty()) {
            for (const auto& rp : route_points) expand_xz(rp.x, rp.z);
        } else {
            for (const auto& p : all_pts) expand_xz(p.x, p.z);
        }
        if (!std::isfinite(min_x)) {
            throw std::runtime_error("scene contains no geometry or route points to frame");
        }
        out.x0 = min_x - 5.0;
        out.x1 = max_x + 5.0;
        out.z0 = min_z - 5.0;
        out.z1 = max_z + 5.0;
    }

    for (const auto& p : floors) {
        if (p.x >= out.x0 && p.x <= out.x1 && p.z >= out.z0 && p.z <= out.z1) {
            out.floor_points.push_back(p);
        }
    }
    if (heights.has_value()) {
        out.y0 = (*heights)[0];
        out.y1 = (*heights)[1];
    } else if (!out.floor_points.empty()) {
        double min_y = std::numeric_limits<double>::infinity();
        double max_y = -std::numeric_limits<double>::infinity();
        for (const auto& p : out.floor_points) {
            min_y = std::min(min_y, p.y);
            max_y = std::max(max_y, p.y);
        }
        out.y0 = min_y - 8.0;
        out.y1 = max_y + 12.0;
    } else {
        out.y0 = -8.0;
        out.y1 = 12.0;
    }
    return out;
}

std::vector<OverlayItem> route_overlays(
    const std::vector<RoutePointEntry>& route_points,
    const ViewFrame& frame) {
    std::vector<OverlayItem> out;
    if (route_points.empty()) return out;

    OverlayItem poly;
    poly.kind = OverlayItem::Kind::Line;
    poly.colour = Rgba{90, 210, 255, 255};
    poly.width_or_radius = 2;
    for (const auto& rp : route_points) {
        poly.points.push_back({rp.x, frame.floor_y(rp.x, rp.z), rp.z});
    }
    if (poly.points.size() >= 2) out.push_back(std::move(poly));

    for (std::size_t i = 0; i < route_points.size(); ++i) {
        const auto& rp = route_points[i];
        const btk::core::Vec3d pt{rp.x, frame.floor_y(rp.x, rp.z), rp.z};
        const bool is_stop = rp.lift_y.has_value() || (rp.hold_frames.has_value() && *rp.hold_frames > 0);
        out.push_back(OverlayItem{
            OverlayItem::Kind::Dot,
            {pt},
            is_stop ? Rgba{255, 140, 40, 255} : Rgba{90, 210, 255, 255},
            is_stop ? 5 : 3,
            "",
        });
        if (i == 0 || i + 1 == route_points.size() || is_stop || i % 5 == 0) {
            out.push_back(OverlayItem{
                OverlayItem::Kind::Text,
                {pt},
                Rgba{235, 245, 255, 255},
                1,
                std::to_string(i),
            });
        }
    }
    return out;
}

MapViewResult render_map_view_sheet(
    const std::vector<btk::extract::SceneObject>& scene,
    const MapViewOptions& opts) {
    std::optional<std::array<double, 4>> eff_box = opts.box;
    if (opts.around_name.has_value()) {
        eff_box = around_box(scene, *opts.around_name, opts.around_reach);
        if (!eff_box.has_value()) {
            throw std::runtime_error("no object " + *opts.around_name);
        }
    }
    const ViewFrame framed = compute_view_frame(scene, opts.route_points, eff_box, opts.heights);
    auto [labels, present] = mechanism_labels(scene, framed.box());
    const auto textures = TextureBank::load(opts.textures_dir, opts.game_dir);

    std::vector<OverlayItem> overlays = route_overlays(opts.route_points, framed);
    auto traces = trace_overlays(opts.trace_samples);
    overlays.insert(overlays.end(), traces.begin(), traces.end());
    overlays.insert(overlays.end(), labels.begin(), labels.end());

    struct Preset {
        std::string title;
        double yaw = 0.0;
        double pitch = 90.0;
    };
    struct PanelEntry {
        std::string title;
        Canvas img;
        bool single = true;
    };

    std::vector<std::vector<PanelEntry>> rows;
    std::size_t panel_count = 0;

    for (const auto& vname : opts.views) {
        std::vector<Preset> presets;
        if (vname == "top") {
            presets.push_back({"top", 0.0, 90.0});
        } else if (vname == "front") {
            presets.push_back({"front", 0.0, 0.0});
        } else if (vname == "side") {
            presets.push_back({"side", 90.0, 0.0});
        } else if (vname == "iso") {
            for (double y : {45.0, 135.0, 225.0, 315.0}) {
                presets.push_back({"iso " + std::to_string(static_cast<int>(y)), y, 35.0});
            }
        } else if (vname == "view") {
            std::ostringstream oss;
            oss << "view " << opts.yaw << "/" << opts.pitch;
            presets.push_back({oss.str(), opts.yaw, opts.pitch});
        } else {
            throw std::invalid_argument("unknown view " + vname);
        }

        std::vector<PanelEntry> drawn;
        for (const auto& pr : presets) {
            OrthoCam cam(pr.yaw, pr.pitch, framed.bounds(), opts.scale, opts.max_panel_dim);
            Canvas img = render_ortho_panel(scene, textures, cam, framed.bounds(), overlays);
            drawn.push_back(PanelEntry{pr.title + "  (" + cam.axes_label() + ")", std::move(img), presets.size() == 1});
            ++panel_count;
        }
        if (drawn.size() == 1 && !rows.empty() && rows.back().front().single) {
            rows.back().push_back(std::move(drawn.front()));
        } else {
            rows.push_back(std::move(drawn));
        }
    }

    if (rows.empty()) {
        throw std::invalid_argument("views list must not be empty");
    }

    // Build ordered legend entries matching MECHANISMS catalog order
    struct LegendRow {
        std::string label;
        Rgba colour;
    };
    std::vector<LegendRow> legend;
    int max_legend_w = 0;
    for (const auto& mech : btk::game::mechanisms()) {
        auto it = present.find(mech.key);
        if (it == present.end() || it->second <= 0) continue;
        std::string key_disp = mech.key;
        while (!key_disp.empty() && key_disp.back() == '_') key_disp.pop_back();
        std::string label = mech.name + " (" + key_disp + ") x" + std::to_string(it->second) + ": " + mech.note;
        max_legend_w = std::max(max_legend_w, kGap + 16 + static_cast<int>(label.size()) * 6 + kGap);
        legend.push_back({
            std::move(label),
            Rgba{mech.colour[0], mech.colour[1], mech.colour[2], 255},
        });
    }

    const int legend_h = legend.empty() ? 0 : (static_cast<int>(legend.size()) * kLegendLineH + kGap * 2);
    int total_w = legend.empty() ? 0 : std::max(560, max_legend_w);
    int total_h = kGap + legend_h;
    for (const auto& row : rows) {
        int row_w = kGap;
        int row_h = 0;
        for (const auto& p : row) {
            row_w += p.img.width() + kGap;
            row_h = std::max(row_h, p.img.height());
        }
        total_w = std::max(total_w, row_w);
        total_h += row_h + kTitleH + kGap;
    }

    Canvas sheet_img(total_w, total_h, kSheetBg);
    int y = kGap;
    for (const auto& row : rows) {
        int x = kGap;
        int row_h = 0;
        for (const auto& p : row) {
            sheet_img.draw_text(x, y + 3, p.title, kTitleText, 1);
            sheet_img.blit(p.img, x, y + kTitleH);
            x += p.img.width() + kGap;
            row_h = std::max(row_h, p.img.height());
        }
        y += row_h + kTitleH + kGap;
    }
    for (const auto& leg : legend) {
        sheet_img.fill_rect(kGap, y + 2, kGap + 10, y + 12, leg.colour);
        sheet_img.draw_text(kGap + 16, y + 3, leg.label, kTitleText, 1);
        y += kLegendLineH;
    }

    return MapViewResult{std::move(sheet_img), framed, std::move(present), panel_count};
}

} // namespace btk::view
