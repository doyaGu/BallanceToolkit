#include "btk/view/overlays.hpp"

#include "btk/game/catalog.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <tuple>

namespace btk::view {

namespace {

std::vector<btk::core::Vec3d> cluster_points(const std::vector<btk::core::Vec3d>& pts, double cell) {
    if (cell <= 0.0 || pts.empty()) return pts;
    const double inv = 1.0 / cell;
    std::map<std::tuple<int64_t, int64_t, int64_t>, std::vector<btk::core::Vec3d>> buckets;
    for (const auto& p : pts) {
        buckets[{
            static_cast<int64_t>(std::llround(p.x * inv)),
            static_cast<int64_t>(std::llround(p.y * inv)),
            static_cast<int64_t>(std::llround(p.z * inv)),
        }].push_back(p);
    }
    std::vector<btk::core::Vec3d> out;
    out.reserve(buckets.size());
    for (const auto& [_, list] : buckets) {
        double sx = 0.0, sy = 0.0, sz = 0.0;
        for (const auto& p : list) { sx += p.x; sy += p.y; sz += p.z; }
        const double inv_n = 1.0 / static_cast<double>(list.size());
        out.push_back({sx * inv_n, sy * inv_n, sz * inv_n});
    }
    return out;
}

std::string sector_tag(const btk::extract::SceneObject& obj) {
    for (const auto& g : obj.groups) {
        if (g.rfind("Sector_", 0) == 0) {
            std::string n = g.substr(7);
            while (n.size() > 1 && n.front() == '0') n.erase(n.begin());
            return "S" + n;
        }
    }
    return {};
}

} // namespace

void draw_overlays(
    Canvas& canvas,
    const std::vector<OverlayItem>& items,
    const ProjectFn& project) {
    for (const auto& it : items) {
        if (it.kind == OverlayItem::Kind::Line) {
            for (std::size_t i = 0; i + 1 < it.points.size(); ++i) {
                auto a = project(it.points[i]);
                auto b = project(it.points[i + 1]);
                if (a[2] > 0.5 && b[2] > 0.5) {
                    canvas.draw_line(
                        static_cast<int>(std::lround(a[0])), static_cast<int>(std::lround(a[1])),
                        static_cast<int>(std::lround(b[0])), static_cast<int>(std::lround(b[1])),
                        it.colour, std::max(1, it.width_or_radius));
                }
            }
        } else if (it.kind == OverlayItem::Kind::Dot && !it.points.empty()) {
            auto p = project(it.points[0]);
            if (p[2] > 0.5) {
                canvas.fill_circle(
                    static_cast<int>(std::lround(p[0])),
                    static_cast<int>(std::lround(p[1])),
                    std::max(1, it.width_or_radius),
                    it.colour);
            }
        } else if (it.kind == OverlayItem::Kind::Text && !it.points.empty()) {
            auto p = project(it.points[0]);
            if (p[2] > 0.5) {
                canvas.draw_text(
                    static_cast<int>(std::lround(p[0])) + 4,
                    static_cast<int>(std::lround(p[1])) - 10,
                    it.text, it.colour, 1);
            }
        } else if (it.kind == OverlayItem::Kind::Label && !it.points.empty()) {
            auto p = project(it.points[0]);
            if (p[2] > 0.5) {
                const int px = static_cast<int>(std::lround(p[0]));
                const int py = static_cast<int>(std::lround(p[1]));
                const int bw = static_cast<int>(it.text.size()) * 6 + 4;
                canvas.fill_rect(px + 4, py - 14, px + 4 + bw, py - 4, Rgba{10, 10, 14, 220});
                canvas.draw_line(px, py, px + 4, py - 4, it.colour);
                canvas.draw_text(px + 6, py - 12, it.text, it.colour, 1);
            }
        }
    }
}

std::vector<OverlayItem> trace_overlays(const std::vector<TraceSample>& samples) {
    std::vector<OverlayItem> out;
    if (samples.empty()) return out;
    double top = 1e-6;
    for (const auto& s : samples) top = std::max(top, s.speed);
    for (std::size_t i = 0; i + 1 < samples.size(); ++i) {
        const double t = std::clamp(samples[i].speed / top, 0.0, 1.0);
        Rgba col{
            static_cast<uint8_t>(60.0 + 195.0 * t),
            static_cast<uint8_t>(90.0 * (1.0 - t) + 40.0),
            static_cast<uint8_t>(255.0 * (1.0 - t)),
            255,
        };
        out.push_back(OverlayItem{OverlayItem::Kind::Line, {samples[i].pos, samples[i + 1].pos}, col, 3, ""});
    }
    for (const auto& s : samples) {
        if (s.frame % 100 == 0) {
            out.push_back(OverlayItem{OverlayItem::Kind::Dot, {s.pos}, Rgba{255, 255, 255, 255}, 2, ""});
            out.push_back(OverlayItem{OverlayItem::Kind::Text, {s.pos}, Rgba{200, 220, 255, 255}, 1, std::to_string(s.frame)});
        }
    }
    return out;
}

std::vector<OverlayItem> occlusion_overlays(
    const std::vector<btk::core::Vec3d>& partial_points,
    const std::vector<btk::core::Vec3d>& blind_spot_points,
    double partial_cluster_cell,
    double blind_cluster_cell) {
    std::vector<OverlayItem> out;
    for (const auto& p : cluster_points(partial_points, partial_cluster_cell)) {
        out.push_back(OverlayItem{OverlayItem::Kind::Dot, {{p.x, p.y + 1.0, p.z}}, Rgba{255, 180, 40, 255}, 3, ""});
    }
    for (const auto& p : cluster_points(blind_spot_points, blind_cluster_cell)) {
        const btk::core::Vec3d q{p.x, p.y + 1.0, p.z};
        out.push_back(OverlayItem{OverlayItem::Kind::Dot, {q}, Rgba{255, 48, 48, 255}, 5, ""});
        out.push_back(OverlayItem{OverlayItem::Kind::Text, {q}, Rgba{255, 80, 80, 255}, 1, "BLIND"});
    }
    return out;
}

std::pair<std::vector<OverlayItem>, std::map<std::string, int>> mechanism_labels(
    const std::vector<btk::extract::SceneObject>& scene,
    std::array<double, 4> box_xz) {
    std::vector<OverlayItem> labels;
    std::map<std::string, int> present;
    for (const auto& obj : scene) {
        auto mech = btk::game::mechanism_of(obj.name, obj.groups);
        if (!mech.has_value()) {
            if (auto ek = btk::game::element_kind(obj.name); ek.has_value()) {
                mech = btk::game::mechanism_of(obj.name, {*ek});
            }
        }
        if (!mech.has_value()) continue;

        double cx = obj.at.x, cy = obj.at.y + 0.5, cz = obj.at.z;
        if (!obj.packed.empty()) {
            const auto& pos = obj.packed.positions;
            const std::size_t n_verts = pos.size() / 3;
            if (n_verts > 0) {
                double sx = 0.0, sz = 0.0;
                double max_y = -1e30;
                for (std::size_t i = 0; i < n_verts; ++i) {
                    sx += pos[i * 3 + 0];
                    max_y = std::max(max_y, static_cast<double>(pos[i * 3 + 1]));
                    sz += pos[i * 3 + 2];
                }
                cx = sx / static_cast<double>(n_verts);
                cy = max_y + 0.5;
                cz = sz / static_cast<double>(n_verts);
            }
        }
        if (cx < box_xz[0] || cx > box_xz[1] || cz < box_xz[2] || cz > box_xz[3]) continue;
        const std::string stag = sector_tag(obj);
        const std::string text = mech->name + (stag.empty() ? "" : (" " + stag));
        const Rgba col{mech->colour[0], mech->colour[1], mech->colour[2], 255};
        labels.push_back(OverlayItem{OverlayItem::Kind::Label, {{cx, cy, cz}}, col, 1, text});
        present[mech->key]++;
    }
    return {std::move(labels), std::move(present)};
}

} // namespace btk::view
