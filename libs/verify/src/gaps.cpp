#include "btk/verify/gaps.hpp"
#include "btk/core/shadow.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace btk::verify {
namespace {
constexpr double reach = 2.12; // stock ball radius and contact tolerance
struct Support {
    bool below = false;
    bool near = false;
};

Support support_at(const core::UpwardTriIndex& index, core::Vec3d p) {
    Support state;
    auto test = [&](size_t id) {
        if (state.below && state.near) return;
        const auto& tri = index.up_tris[id].tri;
        auto normal = v_unit(v_cross(v_sub(tri[1], tri[0]), v_sub(tri[2], tri[0])));
        double height = v_dot(normal, v_sub(p, tri[0]));
        if (height < 0) return;
        bool above = true, inside = true;
        double distance = reach + 1;
        // A ball can keep rolling on a rim with its centre outside the footprint.
        // Check the orthogonal projection and all three finite edges in 3D.
        for (int j = 0; j < 3; ++j) {
            auto a = tri[j], edge = v_sub(tri[(j + 1) % 3], a), v = v_sub(p, a);
            auto side = v_cross(edge, v);
            above &= side.y >= -1e-7;
            inside &= v_dot(side, normal) >= -1e-7;
            auto closest = v_scale(edge, std::clamp(v_dot(edge, v) / v_dot(edge, edge), 0., 1.));
            distance = std::min(distance, v_dist(v, closest));
        }
        state.below |= above;
        if (inside) distance = height;
        state.near |= distance >= 1.8 && distance <= reach;
    };
    auto cell = [](double x) { return static_cast<int>(std::floor(x / core::kShadowDefaultCellSize)); };
    for (int x = cell(p.x - reach); x <= cell(p.x + reach); ++x)
        for (int z = cell(p.z - reach); z <= cell(p.z + reach); ++z) {
            auto it = index.tri_grid.find({x, z});
            if (it != index.tri_grid.end())
                for (auto id : it->second) test(id);
        }
    for (auto id : index.oversized) test(id);
    return state;
}
} // namespace

GapReport inspect_floor_gaps(const std::vector<extract::SceneObject>& scene,
                             const std::vector<TraceRow>& rows, int minimum,
                             const std::vector<DeclaredGap>& declared) {
    if (minimum < 0 || rows.empty())
        throw std::invalid_argument("expected ball samples and a nonnegative crossing count");
    std::vector<core::ShadowTri3> triangles;
    for (const auto& obj : scene) {
        if (!obj.has_group("Phys_Floors")) continue;
        const auto& data = obj.packed.positions;
        for (size_t i = 0; i + 9 <= data.size(); i += 9) {
            auto pt = [&](size_t k) { return core::Vec3d{data[i + k], data[i + k + 1], data[i + k + 2]}; };
            triangles.push_back({pt(0), pt(3), pt(6)});
        }
    }
    auto index = core::index_upward_triangles(triangles);
    if (index.up_tris.empty()) throw std::invalid_argument("no static floor geometry for gap trace");
    std::vector<Support> samples;
    for (size_t i = 0; i < rows.size(); ++i) {
        auto p = rows[i].pos;
        if (!(v_len(p) < 1e8) || (i && static_cast<long long>(rows[i].frame) - rows[i - 1].frame != 1))
            throw std::invalid_argument("gap trace needs one finite ball position per consecutive frame");
        samples.push_back(support_at(index, p));
    }
    GapReport report;
    report.declared_gaps.reserve(declared.size());
    for (const auto& g : declared) {
        report.declared_gaps.push_back({g.id, "unchecked", 0});
    }
    auto match_gap = [&](core::Vec3d void_mid) -> std::optional<size_t> {
        if (declared.empty()) return std::nullopt;
        std::optional<size_t> best;
        double best_dist = 1e30;
        for (size_t gi = 0; gi < declared.size(); ++gi) {
            const auto& g = declared[gi];
            const double dx = g.end.x - g.start.x;
            const double dz = g.end.z - g.start.z;
            const double len2 = dx * dx + dz * dz;
            const double t = len2 > 1e-12
                ? std::clamp(((void_mid.x - g.start.x) * dx + (void_mid.z - g.start.z) * dz) / len2, 0.0, 1.0)
                : 0.0;
            const double cx = g.start.x + dx * t;
            const double cy = g.start.y + (g.end.y - g.start.y) * t;
            const double cz = g.start.z + dz * t;
            const double horiz = std::hypot(void_mid.x - cx, void_mid.z - cz);
            const double vert = std::abs(void_mid.y - cy);
            const double horiz_limit = std::max(g.width * 0.5 + 2.5, 4.0);
            const double vert_limit = std::max(4.0, std::abs(g.end.y - g.start.y) + 4.0);
            if (horiz <= horiz_limit && vert <= vert_limit) {
                const double dist = std::hypot(horiz, vert);
                if (dist < best_dist) {
                    best_dist = dist;
                    best = gi;
                }
            }
        }
        return best;
    };
    for (size_t i = 0; i < rows.size();) {
        if (samples[i].below || samples[i].near) {
            ++i;
            continue;
        }
        const size_t start = i;
        while (i < rows.size() && !samples[i].below && !samples[i].near) ++i;
        if (start == 0 || i == rows.size() || i - start < 2) continue;
        // A flight can start before the lip and continue over the landing deck.
        size_t a = start - 1, b = i;
        while (a && start - a < 90 && !samples[a].near) --a;
        while (b + 1 < rows.size() && b - i < 90 && !samples[b].near) ++b;
        if (!samples[a].near || !samples[b].near) continue;
        auto delta = v_sub(rows[i - 1].pos, rows[start].pos);
        double span = std::hypot(delta.x, delta.z);
        if (span < 1.) continue;
        bool continuous = true;
        for (size_t k = a + 1; k <= b; ++k)
            if (v_dist(rows[k - 1].pos, rows[k].pos) > 2.) continuous = false;
        if (continuous) {
            const auto void_mid = v_scale(v_add(rows[start].pos, rows[i - 1].pos), 0.5);
            std::string matched_id;
            if (!declared.empty()) {
                if (auto gi = match_gap(void_mid)) {
                    matched_id = declared[*gi].id;
                    ++report.declared_gaps[*gi].crossings;
                    report.declared_gaps[*gi].status = "checked";
                } else {
                    ++report.undeclared_crossings;
                }
            }
            report.crossings.push_back({rows[a].frame, rows[start].frame, rows[i - 1].frame, rows[b].frame,
                                        span, rows[a].pos.y - rows[b].pos.y, std::move(matched_id)});
        }
    }
    for (const auto& g : report.declared_gaps) {
        if (g.crossings == 0) report.missed_gaps.push_back(g.id);
    }
    const bool count_ok = report.crossings.size() >= static_cast<size_t>(minimum);
    report.status = (count_ok && report.missed_gaps.empty()) ? "passed" : "failed";
    return report;
}
std::string GapReport::to_json() const {
    core::JsonMutDoc doc;
    auto d = doc.get();
    auto root = yyjson_mut_obj(d);
    yyjson_mut_doc_set_root(d, root);
    yyjson_mut_obj_add_str(d, root, "status", status.c_str());
    yyjson_mut_obj_add_str(d, root, "scope",
                           "static Phys_Floors, empty vertical projection and separated from rims");
    yyjson_mut_obj_add_uint(d, root, "count", crossings.size());
    auto cov = yyjson_mut_obj_add_obj(d, root, "coverage");
    const size_t total = declared_gaps.size();
    const size_t checked = total - missed_gaps.size();
    yyjson_mut_obj_add_uint(d, cov, "declared", total);
    yyjson_mut_obj_add_uint(d, cov, "checked", checked);
    yyjson_mut_obj_add_int(d, cov, "undeclared_crossings", undeclared_crossings);
    yyjson_mut_obj_add_str(d, cov, "status",
                           total == 0 ? "not_applicable"
                           : checked == 0 ? "unchecked"
                           : checked < total ? "incomplete"
                                             : "checked");
    if (!declared_gaps.empty()) {
        auto decl = yyjson_mut_obj_add_arr(d, root, "declared_gaps");
        for (const auto& g : declared_gaps) {
            auto item = yyjson_mut_arr_add_obj(d, decl);
            yyjson_mut_obj_add_strcpy(d, item, "id", g.id.c_str());
            yyjson_mut_obj_add_strcpy(d, item, "status", g.status.c_str());
            yyjson_mut_obj_add_int(d, item, "crossings", g.crossings);
        }
        auto missed = yyjson_mut_obj_add_arr(d, root, "missed_gaps");
        for (const auto& id : missed_gaps) yyjson_mut_arr_add_strcpy(d, missed, id.c_str());
    }
    auto events = yyjson_mut_obj_add_arr(d, root, "crossings");
    for (auto& c : crossings) {
        auto event = yyjson_mut_arr_add_obj(d, events);
        yyjson_mut_obj_add_int(d, event, "last_near_floor", c.departure);
        yyjson_mut_obj_add_int(d, event, "first_void", c.first_void);
        yyjson_mut_obj_add_int(d, event, "last_void", c.last_void);
        yyjson_mut_obj_add_int(d, event, "next_near_floor", c.landing);
        yyjson_mut_obj_add_real(d, event, "sampled_span", c.span);
        yyjson_mut_obj_add_real(d, event, "drop", c.drop);
        if (!c.gap_id.empty()) yyjson_mut_obj_add_strcpy(d, event, "gap_id", c.gap_id.c_str());
    }
    return doc.dump(true);
}
} // namespace btk::verify
