#include "btk/verify/camera_occlusion.hpp"

#include "btk/core/json_util.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <set>
#include <thread>
#include <tuple>

namespace btk::verify {

namespace {

// Retail Virtools names can contain single-byte Western characters. Keep
// valid UTF-8 intact, decoding individual legacy bytes only for presentation.
std::string display_name(std::string_view name) {
    std::string result;
    for (std::size_t i = 0; i < name.size();) {
        const auto c = static_cast<unsigned char>(name[i]);
        if (c < 0x80) {
            result.push_back(name[i++]);
            continue;
        }
        const std::size_t width = c < 0xc2 ? 0 : c < 0xe0 ? 2 : c < 0xf0 ? 3 : c < 0xf5 ? 4 : 0;
        bool valid = width && i + width <= name.size();
        for (std::size_t j = 1; valid && j < width; ++j)
            valid = (name[i+j] & 0xc0) == 0x80;
        if (valid) {
            const auto b = static_cast<unsigned char>(name[i+1]);
            valid = !(c == 0xe0 && b < 0xa0) && !(c == 0xed && b >= 0xa0) &&
                    !(c == 0xf0 && b < 0x90) && !(c == 0xf4 && b >= 0x90);
        }
        if (valid) {
            result.append(name.substr(i, width));
            i += width;
        } else {
            result.push_back(static_cast<char>(0xc0 | (c >> 6)));
            result.push_back(static_cast<char>(0x80 | (c & 0x3f)));
            ++i;
        }
    }
    return result;
}

bool ray_aabb_hit(
    btk::core::Vec3d orig,
    btk::core::Vec3d inv_dir,
    double t_max,
    btk::core::Vec3d bmin,
    btk::core::Vec3d bmax) noexcept {
    double tmin = 0.0;
    double tmax = t_max;
    auto slab = [&](double o, double inv, double mn, double mx) noexcept {
        double t0 = (mn - o) * inv;
        double t1 = (mx - o) * inv;
        if (t0 > t1) std::swap(t0, t1);
        tmin = std::max(tmin, t0);
        tmax = std::min(tmax, t1);
    };
    slab(orig.x, inv_dir.x, bmin.x, bmax.x);
    slab(orig.y, inv_dir.y, bmin.y, bmax.y);
    slab(orig.z, inv_dir.z, bmin.z, bmax.z);
    return tmax >= tmin;
}

bool ray_tri_hit(
    btk::core::Vec3d orig,
    btk::core::Vec3d dir,
    btk::core::Vec3d a,
    btk::core::Vec3d b,
    btk::core::Vec3d c,
    double t_min,
    double t_max,
    double& out_t) noexcept {
    const auto e1 = btk::core::v_sub(b, a);
    const auto e2 = btk::core::v_sub(c, a);
    const auto pvec = btk::core::v_cross(dir, e2);
    const double det = btk::core::v_dot(e1, pvec);
    if (std::abs(det) < 1e-8) return false;
    const double inv_det = 1.0 / det;
    const auto tvec = btk::core::v_sub(orig, a);
    const double u = btk::core::v_dot(tvec, pvec) * inv_det;
    if (u < 0.0 || u > 1.0) return false;
    const auto qvec = btk::core::v_cross(tvec, e1);
    const double v = btk::core::v_dot(dir, qvec) * inv_det;
    if (v < 0.0 || u + v > 1.0) return false;
    const double t = btk::core::v_dot(e2, qvec) * inv_det;
    if (t > t_min && t < t_max) {
        out_t = t;
        return true;
    }
    return false;
}

struct TriRef {
    const std::string* obj_name = nullptr;
    btk::core::Vec3d a{};
    btk::core::Vec3d b{};
    btk::core::Vec3d c{};
    btk::core::Vec3d bmin{};
    btk::core::Vec3d bmax{};
    btk::core::Vec3d centroid{};
};

struct BvhNode {
    btk::core::Vec3d bmin{};
    btk::core::Vec3d bmax{};
    int left = -1;
    int right = -1;
    std::size_t first = 0;
    std::size_t count = 0;
};

int build_bvh(std::vector<TriRef>& tris, std::vector<BvhNode>& nodes, std::size_t first, std::size_t count) {
    const int idx = static_cast<int>(nodes.size());
    nodes.emplace_back();
    btk::core::Vec3d bmin{1e30, 1e30, 1e30};
    btk::core::Vec3d bmax{-1e30, -1e30, -1e30};
    btk::core::Vec3d cmin{1e30, 1e30, 1e30};
    btk::core::Vec3d cmax{-1e30, -1e30, -1e30};
    for (std::size_t i = first; i < first + count; ++i) {
        const auto& t = tris[i];
        bmin.x = std::min(bmin.x, t.bmin.x); bmin.y = std::min(bmin.y, t.bmin.y); bmin.z = std::min(bmin.z, t.bmin.z);
        bmax.x = std::max(bmax.x, t.bmax.x); bmax.y = std::max(bmax.y, t.bmax.y); bmax.z = std::max(bmax.z, t.bmax.z);
        cmin.x = std::min(cmin.x, t.centroid.x); cmin.y = std::min(cmin.y, t.centroid.y); cmin.z = std::min(cmin.z, t.centroid.z);
        cmax.x = std::max(cmax.x, t.centroid.x); cmax.y = std::max(cmax.y, t.centroid.y); cmax.z = std::max(cmax.z, t.centroid.z);
    }
    nodes[static_cast<std::size_t>(idx)].bmin = bmin;
    nodes[static_cast<std::size_t>(idx)].bmax = bmax;
    if (count <= 8) {
        nodes[static_cast<std::size_t>(idx)].first = first;
        nodes[static_cast<std::size_t>(idx)].count = count;
        return idx;
    }
    const double dx = cmax.x - cmin.x, dy = cmax.y - cmin.y, dz = cmax.z - cmin.z;
    int axis = (dx >= dy && dx >= dz) ? 0 : (dy >= dz ? 1 : 2);
    const std::size_t mid = first + count / 2;
    std::nth_element(
        tris.begin() + static_cast<std::ptrdiff_t>(first),
        tris.begin() + static_cast<std::ptrdiff_t>(mid),
        tris.begin() + static_cast<std::ptrdiff_t>(first + count),
        [axis](const TriRef& u, const TriRef& v) {
            if (axis == 0) return u.centroid.x < v.centroid.x;
            if (axis == 1) return u.centroid.y < v.centroid.y;
            return u.centroid.z < v.centroid.z;
        });
    const int left = build_bvh(tris, nodes, first, mid - first);
    const int right = build_bvh(tris, nodes, mid, first + count - mid);
    nodes[static_cast<std::size_t>(idx)].left = left;
    nodes[static_cast<std::size_t>(idx)].right = right;
    return idx;
}

} // namespace

CameraOcclusionReport analyze_camera_occlusion(
    const std::vector<btk::extract::SceneObject>& scene,
    const std::vector<CameraSample>& samples,
    double ball_margin,
    double max_occluded_fraction) {
    CameraOcclusionReport rep;
    rep.total_samples = samples.size();
    if (samples.empty()) { rep.status = "unavailable"; return rep; }

    std::vector<TriRef> tris;
    for (const auto& obj : scene) {
        if (!obj.visible || obj.packed.empty()) continue;
        if (obj.name.starts_with("Ball_")) continue;
        const auto& pos = obj.packed.positions;
        const std::size_t n_tris = pos.size() / 9;
        tris.reserve(tris.size() + n_tris);
        for (std::size_t ti = 0; ti < n_tris; ++ti) {
            const float* p = pos.data() + ti * 9;
            TriRef r;
            r.obj_name = &obj.name;
            r.a = {p[0], p[1], p[2]};
            r.b = {p[3], p[4], p[5]};
            r.c = {p[6], p[7], p[8]};
            r.bmin = {std::min({r.a.x, r.b.x, r.c.x}), std::min({r.a.y, r.b.y, r.c.y}), std::min({r.a.z, r.b.z, r.c.z})};
            r.bmax = {std::max({r.a.x, r.b.x, r.c.x}), std::max({r.a.y, r.b.y, r.c.y}), std::max({r.a.z, r.b.z, r.c.z})};
            r.centroid = {(r.a.x + r.b.x + r.c.x) / 3.0, (r.a.y + r.b.y + r.c.y) / 3.0, (r.a.z + r.b.z + r.c.z) / 3.0};
            tris.push_back(r);
        }
    }

    std::vector<BvhNode> nodes;
    int root = -1;
    if (!tris.empty()) {
        nodes.reserve(tris.size() / 2 + 16);
        root = build_bvh(tris, nodes, 0, tris.size());
    }

    std::vector<int> stack;
    stack.reserve(64);
    for (std::size_t si = 0; si < samples.size(); ++si) {
        const auto& s = samples[si];
        const auto delta = btk::core::v_sub(s.ball_pos, s.camera_pos);
        const double dist = btk::core::v_len(delta);
        if (dist <= ball_margin + 0.5 || root < 0) continue;
        const auto dir = btk::core::v_scale(delta, 1.0 / dist);
        const btk::core::Vec3d inv_dir{
            std::abs(dir.x) > 1e-12 ? (1.0 / dir.x) : 1e30,
            std::abs(dir.y) > 1e-12 ? (1.0 / dir.y) : 1e30,
            std::abs(dir.z) > 1e-12 ? (1.0 / dir.z) : 1e30,
        };
        const double t_limit = dist - ball_margin;

        double best_t = t_limit;
        const std::string* hit_name = nullptr;

        stack.clear();
        stack.push_back(root);
        while (!stack.empty()) {
            const BvhNode& node = nodes[static_cast<std::size_t>(stack.back())];
            stack.pop_back();
            if (!ray_aabb_hit(s.camera_pos, inv_dir, best_t, node.bmin, node.bmax)) continue;
            if (node.count > 0) {
                for (std::size_t i = node.first; i < node.first + node.count; ++i) {
                    const auto& tr = tris[i];
                    double t = 0.0;
                    if (ray_tri_hit(s.camera_pos, dir, tr.a, tr.b, tr.c, 0.5, best_t, t)) {
                        best_t = t;
                        hit_name = tr.obj_name;
                    }
                }
            } else {
                if (node.left >= 0) stack.push_back(node.left);
                if (node.right >= 0) stack.push_back(node.right);
            }
        }
        if (hit_name != nullptr) {
            ++rep.occluded_samples;
            rep.hits.push_back(OcclusionHit{
                static_cast<int>(si), s.frame, display_name(*hit_name), best_t, dist});
        }
    }

    rep.occluded_fraction = static_cast<double>(rep.occluded_samples) / static_cast<double>(rep.total_samples);
    rep.status = (rep.occluded_fraction <= max_occluded_fraction) ? "passed" : "failed";
    return rep;
}

std::string CameraOcclusionReport::to_json(bool pretty) const {
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_strcpy(doc.get(), root, "status", status.c_str());
    yyjson_mut_obj_add_str(doc.get(), root, "evidence", estimated_camera ? "static_offset" : "supplied_rays");
    yyjson_mut_obj_add_uint(doc.get(), root, "total_samples", total_samples);
    yyjson_mut_obj_add_uint(doc.get(), root, "occluded_samples", occluded_samples);
    yyjson_mut_obj_add_real(doc.get(), root, "occluded_fraction", occluded_fraction);
    yyjson_mut_val* ha = yyjson_mut_arr(doc.get());
    for (const auto& h : hits) {
        yyjson_mut_val* ho = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_int(doc.get(), ho, "sample_index", h.sample_index);
        yyjson_mut_obj_add_int(doc.get(), ho, "frame", h.frame);
        yyjson_mut_obj_add_strcpy(doc.get(), ho, "blocker_object", h.blocker_object.c_str());
        yyjson_mut_obj_add_real(doc.get(), ho, "hit_distance", h.hit_distance);
        yyjson_mut_obj_add_real(doc.get(), ho, "ray_length", h.ray_length);
        yyjson_mut_arr_append(ha, ho);
    }
    yyjson_mut_obj_add_val(doc.get(), root, "hits", ha);
    return doc.dump(pretty ? YYJSON_WRITE_PRETTY : 0);
}

std::vector<TrackCameraSample> sample_camera_path(const std::vector<btk::core::Vec3d>& points, double step) {
    if (!std::isfinite(step) || step <= 0) throw std::invalid_argument("invalid camera step");
    std::vector<TrackCameraSample> samples;
    for (std::size_t i = 1; i < points.size(); ++i) {
        const auto a = points[i-1], b = points[i];
        const double dx = b.x - a.x, dy = b.y - a.y, dz = b.z - a.z;
        const double len = std::hypot(dx,dz);
        if (len < 1e-6) continue;
        const double steps = std::ceil(len / step);
        if (!std::isfinite(steps) || steps > 1000000) throw std::invalid_argument("camera sample count exceeds limit");
        const int count = static_cast<int>(steps);
        for (int j = (samples.empty() ? 0 : 1); j <= count; ++j) {
            const double f = static_cast<double>(j) / count;
            samples.push_back({{a.x + f*dx, a.y + f*dy, a.z + f*dz}, "segment " + std::to_string(i),
                               "main", btk::core::Vec2d{dx/len, dz/len}, dy/len});
        }
    }
    return samples;
}

std::vector<TrackCameraSample> extract_camera_samples(
    const std::vector<btk::extract::SceneObject>& scene,
    double sample_step) {
    std::vector<TrackCameraSample> out;
    const double cell = std::max(2.0, sample_step);
    std::set<std::tuple<int64_t, int64_t, int64_t>> seen;

    auto has_any = [](const std::vector<std::string>& groups, std::initializer_list<const char*> targets) {
        for (const auto& g : groups) {
            for (const char* t : targets) {
                if (g == t) return true;
            }
        }
        return false;
    };
    auto is_drivable = [](const std::vector<std::string>& groups) {
        for (const auto& g : groups) {
            if (g == "Shadow" || g.rfind("Sound_RollID_", 0) == 0) return true;
        }
        return false;
    };

    for (const auto& obj : scene) {
        if (has_any(obj.groups, {"PS_Levelstart", "PC_Checkpoints", "PR_Resetpoints", "PE_Levelende"})) {
            const auto key = std::make_tuple(
                static_cast<int64_t>(std::llround(obj.at.x / cell)),
                static_cast<int64_t>(std::llround(obj.at.y / cell)),
                static_cast<int64_t>(std::llround(obj.at.z / cell)));
            if (seen.insert(key).second) {
                out.push_back(TrackCameraSample{obj.at, obj.name, "track", std::nullopt, 0.0});
            }
        }
    }

    bool has_drivable_tags = false;
    for (const auto& obj : scene) {
        if (obj.visible && has_any(obj.groups, {"Phys_Floors", "Phys_FloorRails"}) && is_drivable(obj.groups)) {
            has_drivable_tags = true;
            break;
        }
    }

    for (const auto& obj : scene) {
        if (!obj.visible || obj.packed.empty()) continue;
        const bool is_track = has_any(obj.groups, {"Phys_Floors", "Phys_FloorRails"});
        if (!is_track) continue;
        if (has_drivable_tags && !is_drivable(obj.groups)) continue;
        const auto& pos = obj.packed.positions;
        for (std::size_t t = 0; t + 8 < pos.size(); t += 9) {
            const btk::core::Vec3d a{pos[t], pos[t + 1], pos[t + 2]};
            const btk::core::Vec3d b{pos[t + 3], pos[t + 4], pos[t + 5]};
            const btk::core::Vec3d c{pos[t + 6], pos[t + 7], pos[t + 8]};
            const double ux = b.x - a.x, uy = b.y - a.y, uz = b.z - a.z;
            const double vx = c.x - a.x, vy = c.y - a.y, vz = c.z - a.z;
            const double nx = uy * vz - uz * vy;
            const double ny = uz * vx - ux * vz;
            const double nz = ux * vy - uy * vx;
            const double nlen = std::sqrt(nx * nx + ny * ny + nz * nz);
            if (nlen * 0.5 < 0.35 || (ny / std::max(1e-9, nlen)) <= 0.5) continue;
            const btk::core::Vec3d ctr{(a.x + b.x + c.x) / 3.0, (a.y + b.y + c.y) / 3.0, (a.z + b.z + c.z) / 3.0};
            const auto key = std::make_tuple(
                static_cast<int64_t>(std::llround(ctr.x / cell)),
                static_cast<int64_t>(std::llround(ctr.y / cell)),
                static_cast<int64_t>(std::llround(ctr.z / cell)));
            if (seen.insert(key).second) {
                out.push_back(TrackCameraSample{ctr, obj.name, "track", std::nullopt, 0.0});
            }
        }
    }
    return out;
}

CameraOcclusion4WayReport analyze_camera_occlusion_4way(
    const std::vector<btk::extract::SceneObject>& scene,
    const std::vector<TrackCameraSample>& input_samples,
    const CameraOcclusion4WayOptions& opts) {
    CameraOcclusion4WayReport rep;
    const auto samples = input_samples.empty() ? extract_camera_samples(scene, opts.sample_step) : input_samples;
    rep.samples_tested = samples.size();
    rep.ordered_path = !input_samples.empty();
    if (samples.empty()) {
        rep.status = "unavailable";
        return rep;
    }

    struct TriF {
        float ax, ay, az;
        float e1x, e1y, e1z;
        float e2x, e2y, e2z;
        uint32_t obj_idx;
    };
    struct TriBuild {
        float minx, miny, minz, maxx, maxy, maxz;
        float cx, cy, cz;
        TriF tri;
    };
    struct BvhNodeF {
        float minx, miny, minz, maxx, maxy, maxz;
        int left = -1;
        int right = -1;
        uint32_t first = 0;
        uint32_t count = 0;
    };

    std::vector<const std::string*> obj_names;
    std::vector<TriBuild> builds;
    for (const auto& obj : scene) {
        if (!obj.visible || obj.packed.empty()) continue;
        if (obj.name.rfind("SkyLayer", 0) == 0 || obj.name.rfind("DepthTestCube", 0) == 0 ||
            obj.name.rfind("PS_", 0) == 0 || obj.name.rfind("PC_", 0) == 0 ||
            obj.name.rfind("PR_", 0) == 0 || obj.name.rfind("PE_", 0) == 0) {
            continue;
        }
        bool is_ignored_grp = false;
        bool is_track_grp = false;
        for (const auto& g : obj.groups) {
            if (g == "DepthTestCubes" || g == "Phys_FloorStopper" || g == "SkyLayer" || g == "PS_Levelstart" ||
                g == "PC_Checkpoints" || g == "PR_Resetpoints" || g == "PE_Levelende" || g == "P_Box" ||
                g == "P_Ball_Wood" || g == "P_Ball_Stone" || g == "P_Ball_Paper" ||
                g == "P_Extra_Life" || g == "P_Extra_Point") is_ignored_grp = true;
            if (g == "Phys_Floors" || g == "Phys_FloorRails") is_track_grp = true;
        }
        if (is_ignored_grp && !is_track_grp) continue;
        const uint32_t oidx = static_cast<uint32_t>(obj_names.size());
        obj_names.push_back(&obj.name);
        const auto& pos = obj.packed.positions;
        builds.reserve(builds.size() + pos.size() / 9);
        for (std::size_t t = 0; t + 8 < pos.size(); t += 9) {
            const float ax = pos[t], ay = pos[t + 1], az = pos[t + 2];
            const float bx = pos[t + 3], by = pos[t + 4], bz = pos[t + 5];
            const float cx = pos[t + 6], cy = pos[t + 7], cz = pos[t + 8];
            TriBuild tb;
            tb.minx = std::min({ax, bx, cx});
            tb.miny = std::min({ay, by, cy});
            tb.minz = std::min({az, bz, cz});
            tb.maxx = std::max({ax, bx, cx});
            tb.maxy = std::max({ay, by, cy});
            tb.maxz = std::max({az, bz, cz});
            tb.cx = (ax + bx + cx) * (1.0f / 3.0f);
            tb.cy = (ay + by + cy) * (1.0f / 3.0f);
            tb.cz = (az + bz + cz) * (1.0f / 3.0f);
            tb.tri = TriF{ax, ay, az, bx - ax, by - ay, bz - az, cx - ax, cy - ay, cz - az, oidx};
            builds.push_back(tb);
        }
    }
    if (builds.empty()) return rep;

    std::vector<BvhNodeF> nodes;
    nodes.reserve(builds.size() / 2 + 16);
    auto build_f = [&](auto& self, std::size_t first, std::size_t count) -> int {
        const int idx = static_cast<int>(nodes.size());
        nodes.emplace_back();
        float bminx = 1e30f, bminy = 1e30f, bminz = 1e30f;
        float bmaxx = -1e30f, bmaxy = -1e30f, bmaxz = -1e30f;
        float cminx = 1e30f, cminy = 1e30f, cminz = 1e30f;
        float cmaxx = -1e30f, cmaxy = -1e30f, cmaxz = -1e30f;
        for (std::size_t i = first; i < first + count; ++i) {
            const auto& tb = builds[i];
            bminx = std::min(bminx, tb.minx); bminy = std::min(bminy, tb.miny); bminz = std::min(bminz, tb.minz);
            bmaxx = std::max(bmaxx, tb.maxx); bmaxy = std::max(bmaxy, tb.maxy); bmaxz = std::max(bmaxz, tb.maxz);
            cminx = std::min(cminx, tb.cx); cminy = std::min(cminy, tb.cy); cminz = std::min(cminz, tb.cz);
            cmaxx = std::max(cmaxx, tb.cx); cmaxy = std::max(cmaxy, tb.cy); cmaxz = std::max(cmaxz, tb.cz);
        }
        nodes[static_cast<std::size_t>(idx)].minx = bminx;
        nodes[static_cast<std::size_t>(idx)].miny = bminy;
        nodes[static_cast<std::size_t>(idx)].minz = bminz;
        nodes[static_cast<std::size_t>(idx)].maxx = bmaxx;
        nodes[static_cast<std::size_t>(idx)].maxy = bmaxy;
        nodes[static_cast<std::size_t>(idx)].maxz = bmaxz;

        if (count <= 8) {
            nodes[static_cast<std::size_t>(idx)].first = static_cast<uint32_t>(first);
            nodes[static_cast<std::size_t>(idx)].count = static_cast<uint32_t>(count);
            return idx;
        }
        const float ex = cmaxx - cminx, ey = cmaxy - cminy, ez = cmaxz - cminz;
        int axis = 0;
        if (ey > ex && ey >= ez) axis = 1;
        else if (ez > ex && ez > ey) axis = 2;
        const std::size_t mid = first + count / 2;
        std::nth_element(
            builds.begin() + static_cast<std::ptrdiff_t>(first),
            builds.begin() + static_cast<std::ptrdiff_t>(mid),
            builds.begin() + static_cast<std::ptrdiff_t>(first + count),
            [axis](const TriBuild& a, const TriBuild& b) {
                if (axis == 0) return a.cx < b.cx;
                if (axis == 1) return a.cy < b.cy;
                return a.cz < b.cz;
            });
        const int left = self(self, first, mid - first);
        const int right = self(self, mid, first + count - mid);
        nodes[static_cast<std::size_t>(idx)].left = left;
        nodes[static_cast<std::size_t>(idx)].right = right;
        return idx;
    };
    const int root = build_f(build_f, 0, builds.size());

    std::vector<TriF> tris(builds.size());
    for (std::size_t i = 0; i < builds.size(); ++i) tris[i] = builds[i].tri;
    builds.clear();
    builds.shrink_to_fit();

    auto cast_ray_any = [&](btk::core::Vec3d orig, btk::core::Vec3d target, double t_max_margin,
                            std::vector<int>& stack) -> const std::string* {
        const float dx = static_cast<float>(target.x - orig.x);
        const float dy = static_cast<float>(target.y - orig.y);
        const float dz = static_cast<float>(target.z - orig.z);
        const float dist = std::sqrt(dx * dx + dy * dy + dz * dz);
        const float margin = static_cast<float>(t_max_margin);
        if (dist <= margin + 0.1f) return nullptr;
        const float inv_dist = 1.0f / dist;
        const float dirx = dx * inv_dist, diry = dy * inv_dist, dirz = dz * inv_dist;
        const float invx = std::abs(dirx) > 1e-8f ? (1.0f / dirx) : 1e30f;
        const float invy = std::abs(diry) > 1e-8f ? (1.0f / diry) : 1e30f;
        const float invz = std::abs(dirz) > 1e-8f ? (1.0f / dirz) : 1e30f;
        const float ox = static_cast<float>(orig.x);
        const float oy = static_cast<float>(orig.y);
        const float oz = static_cast<float>(orig.z);
        float best_t = dist - margin;
        int32_t hit_obj = -1;

        stack.clear();
        stack.push_back(root);
        while (!stack.empty()) {
            const BvhNodeF& node = nodes[static_cast<std::size_t>(stack.back())];
            stack.pop_back();
            float tx1 = (node.minx - ox) * invx, tx2 = (node.maxx - ox) * invx;
            float tmin = std::min(tx1, tx2), tmax = std::max(tx1, tx2);
            float ty1 = (node.miny - oy) * invy, ty2 = (node.maxy - oy) * invy;
            tmin = std::max(tmin, std::min(ty1, ty2));
            tmax = std::min(tmax, std::max(ty1, ty2));
            float tz1 = (node.minz - oz) * invz, tz2 = (node.maxz - oz) * invz;
            tmin = std::max(tmin, std::min(tz1, tz2));
            tmax = std::min(tmax, std::max(tz1, tz2));
            if (tmax < std::max(0.05f, tmin) || tmin > best_t) continue;

            if (node.count > 0) {
                const uint32_t end = node.first + node.count;
                for (uint32_t i = node.first; i < end; ++i) {
                    const TriF& tr = tris[i];
                    const float px = diry * tr.e2z - dirz * tr.e2y;
                    const float py = dirz * tr.e2x - dirx * tr.e2z;
                    const float pz = dirx * tr.e2y - diry * tr.e2x;
                    const float det = tr.e1x * px + tr.e1y * py + tr.e1z * pz;
                    if (std::abs(det) < 1e-7f) continue;
                    const float inv_det = 1.0f / det;
                    const float tx = ox - tr.ax, ty = oy - tr.ay, tz = oz - tr.az;
                    const float u = (tx * px + ty * py + tz * pz) * inv_det;
                    if (u < -1e-4f || u > 1.0001f) continue;
                    const float qx = ty * tr.e1z - tz * tr.e1y;
                    const float qy = tz * tr.e1x - tx * tr.e1z;
                    const float qz = tx * tr.e1y - ty * tr.e1x;
                    const float v = (dirx * qx + diry * qy + dirz * qz) * inv_det;
                    if (v < -1e-4f || u + v > 1.0001f) continue;
                    const float t = (tr.e2x * qx + tr.e2y * qy + tr.e2z * qz) * inv_det;
                    if (t >= 0.05f && t < best_t) {
                        best_t = t;
                        hit_obj = static_cast<int32_t>(tr.obj_idx);
                    }
                }
            } else {
                if (node.left >= 0) stack.push_back(node.left);
                if (node.right >= 0) stack.push_back(node.right);
            }
        }
        return hit_obj >= 0 ? obj_names[static_cast<std::size_t>(hit_obj)] : nullptr;
    };

    static constexpr std::array<btk::core::Vec3d, 4> kDirOffsets = {{
        {22.0, 35.0, 0.0},
        {0.0, 35.0, 22.0},
        {-22.0, 35.0, 0.0},
        {0.0, 35.0, -22.0},
    }};
    static constexpr std::array<const char*, 4> kDirNames = {{"+X", "+Z", "-X", "-Z"}};
    const double ray_r = 2.0 * opts.ball_ray_radius_scale; // 1.4u

    struct PerSampleRes {
        uint8_t clear_mask = 0;
        uint8_t occ_dirs = 0;
        bool lookahead_blocked = false;
        std::string primary_occ;
        std::vector<std::string> blocked_dirs;
        std::vector<std::string> la_blocked_dirs;
    };
    std::vector<PerSampleRes> per_sample(samples.size());

    auto eval_range = [&](std::size_t begin, std::size_t end) {
        std::vector<int> stack;
        stack.reserve(64);
        for (std::size_t si = begin; si < end; ++si) {
            const auto& s = samples[si];
            const btk::core::Vec3d ball{s.position.x, s.position.y + 2.0, s.position.z};
            int occ_dirs = 0;
            uint8_t mask = 0;
            std::string primary_occ;
            std::vector<std::string> blocked_dirs;
            std::vector<std::string> la_blocked_dirs;

            for (int di = 0; di < 4; ++di) {
                const btk::core::Vec3d cam{ball.x + kDirOffsets[di].x, ball.y + kDirOffsets[di].y, ball.z + kDirOffsets[di].z};
                const double hl = std::hypot(kDirOffsets[di].x, kDirOffsets[di].z);
                const btk::core::Vec3d rx{-kDirOffsets[di].z / hl * ray_r, 0.0, kDirOffsets[di].x / hl * ray_r};
                const std::array<btk::core::Vec3d, 5> targets = {{
                    ball,
                    {ball.x + rx.x, ball.y, ball.z + rx.z},
                    {ball.x - rx.x, ball.y, ball.z - rx.z},
                    {ball.x, ball.y + ray_r, ball.z},
                    {ball.x, ball.y - ray_r, ball.z},
                }};
                int blocked = 0;
                bool center_blocked = false;
                for (int r = 0; r < 5; ++r) {
                    if (const std::string* h = cast_ray_any(cam, targets[r], opts.self_clearance, stack)) {
                        ++blocked;
                        if (r == 0) center_blocked = true;
                        if (primary_occ.empty()) primary_occ = *h;
                    }
                }
                const bool dir_occ = (static_cast<double>(blocked) / 5.0 >= opts.occluded_ray_fraction) ||
                                     (center_blocked && blocked >= 2);
                if (dir_occ) {
                    ++occ_dirs;
                    blocked_dirs.emplace_back(kDirNames[di]);
                } else {
                    mask |= static_cast<uint8_t>(1u << di);
                }
            }

            bool la_blocked = false;
            if (s.heading.has_value() && mask != 0) {
                const btk::core::Vec3d ahead{
                    ball.x + s.heading->x * opts.lookahead_distance,
                    ball.y + s.slope * opts.lookahead_distance,
                    ball.z + s.heading->y * opts.lookahead_distance};
                bool any_clear_lookahead = false;
                for (int di = 0; di < 4; ++di) {
                    if (!(mask & (1u << di))) continue;
                    const btk::core::Vec3d cam{ball.x + kDirOffsets[di].x, ball.y + kDirOffsets[di].y, ball.z + kDirOffsets[di].z};
                    if (const std::string* lh = cast_ray_any(cam, ahead, opts.self_clearance, stack)) {
                        la_blocked_dirs.emplace_back(kDirNames[di]);
                        if (primary_occ.empty()) primary_occ = *lh;
                    } else {
                        any_clear_lookahead = true;
                        break;
                    }
                }
                la_blocked = !any_clear_lookahead;
            }
            per_sample[si] = PerSampleRes{
                mask, static_cast<uint8_t>(occ_dirs), la_blocked,
                std::move(primary_occ), std::move(blocked_dirs), std::move(la_blocked_dirs)};
        }
    };

    const unsigned hw = std::max(1u, std::thread::hardware_concurrency());
    const unsigned n_threads = (samples.size() >= 256) ? std::min<unsigned>(4u, hw) : 1u;
    if (n_threads <= 1) {
        eval_range(0, samples.size());
    } else {
        std::vector<std::thread> workers;
        workers.reserve(n_threads - 1);
        const std::size_t chunk = (samples.size() + n_threads - 1) / n_threads;
        for (unsigned t = 1; t < n_threads; ++t) {
            const std::size_t b = std::min(samples.size(), static_cast<std::size_t>(t) * chunk);
            const std::size_t e = std::min(samples.size(), b + chunk);
            workers.emplace_back([&, b, e]() { eval_range(b, e); });
        }
        eval_range(0, std::min(samples.size(), chunk));
        for (auto& w : workers) w.join();
    }

    // Screen future entrances against the same BVH and player visibility masks.
    // A conservative cone fits inside the stock 4:3 projection (vertical scale 2.4054).
    std::vector<int> stack;
    // Unlike a distant overlook, a puzzle cue may be on the same deck.
    // Keep only headings that can also see the player in the stock 4:3 frame.
    for (const auto& cue : opts.cues) {
        for (std::size_t i = 0; i < samples.size(); ++i) {
            const auto& s = samples[i];
            if (s.frame < cue.first || s.frame > cue.last) continue;
            CameraOverlook view{cue.target, s.frame, {}};
            for (int di = 0; di < 4; ++di) {
                if (!(per_sample[i].clear_mask & (1u << di))) continue;
                const auto off = kDirOffsets[di];
                const auto cam = v_add(v_add(s.position, {0, 2, 0}), off);
                const auto ray = v_sub(cam, cue.target.position);
                const auto forward = v_unit(off);
                const auto right = v_unit(v_cross(forward, {0, 1, 0}));
                const auto up = v_cross(right, forward);
                const double half = v_dot(ray, forward) / 2.4054;
                if (half <= 0 || std::abs(v_dot(ray, right)) > half * 4 / 3 ||
                    std::abs(v_dot(ray, up)) > half) continue;
                auto hit = cast_ray_any(cam, cue.target.position, 0.05, stack);
                if (!hit || (!cue.object.empty() && *hit == cue.object))
                    view.directions.emplace_back(kDirNames[di]);
            }
            if (!view.directions.empty()) rep.cue_views.push_back(std::move(view));
        }
    }

    for (const auto& target : opts.destinations) {
        for (std::size_t i = 0; i < samples.size(); ++i) {
            const auto& s = samples[i];
            if (s.frame < 0 || (double(target.frame) - s.frame) * opts.frame_ms < 2000) continue;
            const auto ball = v_add(s.position, {0, 2, 0});
            const auto delta = v_sub(ball, target.position);
            if (delta.y < 6 || std::hypot(delta.x, delta.z) < 5) continue;
            CameraOverlook view{target, s.frame, {}};
            for (int di = 0; di < 4; ++di) {
                if (!(per_sample[i].clear_mask & (1u << di))) continue;
                const auto cam = v_add(ball, kDirOffsets[di]);
                const auto ray = v_sub(cam, target.position);
                const auto depth = v_dot(ray, v_unit(kDirOffsets[di]));
                if (depth <= 0 || v_dot(ray, ray) > depth * depth * (1 + 1 / (2.4054 * 2.4054))) continue;
                if (!cast_ray_any(cam, target.position, 0.1, stack))
                    view.directions.emplace_back(kDirNames[di]);
            }
            if (!view.directions.empty()) {
                rep.overlooks.push_back(std::move(view));
                break;
            }
        }
    }

    std::vector<uint8_t> clear_masks(samples.size(), 0);
    for (std::size_t si = 0; si < samples.size(); ++si) {
        const auto& s = samples[si];
        const auto& ps = per_sample[si];
        clear_masks[si] = ps.clear_mask;
        if (ps.occ_dirs == 4) {
            ++rep.blind_spots;
            ++rep.occluded_samples;
            rep.blind_spot_positions.push_back(s.position);
            rep.all_findings.push_back(CameraHotspot{
                "blind_spot", s.position, s.label, ps.primary_occ, 1.0, ps.blocked_dirs});
        } else if (ps.occ_dirs > 0) {
            ++rep.occluded_samples;
            rep.partial_occlusion_positions.push_back(s.position);
            rep.all_findings.push_back(CameraHotspot{
                "partial_occlusion", s.position, s.label, ps.primary_occ,
                static_cast<double>(ps.occ_dirs) / 4.0, ps.blocked_dirs});
        }
        if (ps.lookahead_blocked) {
            ++rep.lookahead_blocked_samples;
            rep.all_findings.push_back(CameraHotspot{
                "lookahead_blocked", s.position, s.label, ps.primary_occ, 1.0,
                ps.blocked_dirs.empty() ? ps.la_blocked_dirs : ps.blocked_dirs});
        }
    }

    for (auto& f : rep.all_findings) {
        f.label = display_name(f.label);
        f.primary_occluder = display_name(f.primary_occluder);
    }
    // Triangle order is not a path. Only ordered, contiguous samples can
    // establish a camera transition. A blind point also breaks the chain.
    auto connected = [&](std::size_t i) {
        return rep.ordered_path && i > 0 && samples[i].chain_id == samples[i - 1].chain_id &&
               clear_masks[i - 1] && clear_masks[i] &&
               btk::core::v_dist(samples[i].position, samples[i - 1].position) <= opts.max_chain_gap;
    };
    for (std::size_t i = 1; i < samples.size(); ++i) {
        if (!connected(i)) continue;
        ++rep.transitions_tested;
        if ((clear_masks[i - 1] & clear_masks[i]) == 0) {
            ++rep.forced_switches;
            rep.all_findings.push_back(CameraHotspot{
                "forced_switch", samples[i].position, display_name(samples[i].label),
                display_name(per_sample[i].primary_occ), 1.0, per_sample[i].blocked_dirs});
        }
    }

    std::array<int, 4> dp{0, 0, 0, 0};
    constexpr int kInf = 1000000000;
    for (std::size_t i = 0; i < samples.size(); ++i) {
        if (!connected(i)) {
            rep.min_switches += *std::min_element(dp.begin(), dp.end());
            dp.fill(0);
        }
        if (clear_masks[i] == 0) continue;
        std::array<int, 4> next{kInf, kInf, kInf, kInf};
        for (int d = 0; d < 4; ++d) {
            if (!(clear_masks[i] & (1u << d))) continue;
            for (int pd = 0; pd < 4; ++pd) {
                if (dp[pd] < kInf) next[d] = std::min(next[d], dp[pd] + (d == pd ? 0 : 1));
            }
        }
        dp = next;
    }
    rep.min_switches += *std::min_element(dp.begin(), dp.end());
    if (rep.occluded_samples || rep.lookahead_blocked_samples || rep.forced_switches)
        rep.status = opts.strict ? "failed" : "review";
    return rep;
}

std::vector<CameraHotspot> hotspot_points(
    const CameraOcclusion4WayReport& report,
    std::size_t limit,
    double min_separation) {
    auto rank_of = [](const std::string& k) {
        if (k == "blind_spot") return 0;
        if (k == "forced_switch" || k == "lookahead_blocked" || k == "head_on_only") return 1;
        return 2;
    };
    auto sorted = report.all_findings;
    std::stable_sort(sorted.begin(), sorted.end(), [&](const CameraHotspot& a, const CameraHotspot& b) {
        return rank_of(a.kind) < rank_of(b.kind);
    });
    std::vector<CameraHotspot> out;
    for (const auto& h : sorted) {
        if (out.size() >= limit) break;
        bool too_close = false;
        for (const auto& prev : out) {
            if (btk::core::v_dist(h.position, prev.position) < min_separation) {
                too_close = true;
                break;
            }
        }
        if (!too_close) out.push_back(h);
    }
    return out;
}

std::string CameraOcclusion4WayReport::to_json(bool pretty) const {
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_strcpy(doc.get(), root, "status", status.c_str());
    yyjson_mut_obj_add_str(doc.get(), root, "evidence", "static_four_way");
    yyjson_mut_obj_add_str(doc.get(), root, "sampling", ordered_path ? "path" : "scene");
    yyjson_mut_obj_add_bool(doc.get(), root, "switches_checked", transitions_tested > 0);
    yyjson_mut_obj_add_uint(doc.get(), root, "transitions_tested", transitions_tested);
    yyjson_mut_obj_add_uint(doc.get(), root, "samples_tested", samples_tested);
    yyjson_mut_obj_add_uint(doc.get(), root, "occluded_samples", occluded_samples);
    yyjson_mut_obj_add_uint(doc.get(), root, "blind_spots", blind_spots);
    auto* views = yyjson_mut_obj_add_arr(doc.get(), root, "overlooks");
    for (const auto& view : overlooks) {
        auto* item = yyjson_mut_arr_add_obj(doc.get(), views);
        yyjson_mut_obj_add_int(doc.get(), item, "frame", view.frame);
        yyjson_mut_obj_add_int(doc.get(), item, "arrival", view.target.frame);
        yyjson_mut_obj_add_strcpy(doc.get(), item, "area", view.target.area.c_str());
        auto* dirs = yyjson_mut_obj_add_arr(doc.get(), item, "camera_offsets");
        for (const auto& d : view.directions) yyjson_mut_arr_add_strcpy(doc.get(), dirs, d.c_str());
    }
    auto* findings = yyjson_mut_arr(doc.get());
    for (const auto& f : all_findings) {
        auto* item = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_strcpy(doc.get(), item, "kind", f.kind.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), item, "label", f.label.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), item, "primary_occluder", f.primary_occluder.c_str());
        auto* blk = yyjson_mut_arr(doc.get());
        for (const auto& d : f.blocked) yyjson_mut_arr_add_strcpy(doc.get(), blk, d.c_str());
        yyjson_mut_obj_add_val(doc.get(), item, "blocked", blk);
        auto* pos = yyjson_mut_arr(doc.get());
        for (auto v : {f.position.x,f.position.y,f.position.z}) yyjson_mut_arr_add_real(doc.get(), pos, v);
        yyjson_mut_obj_add_val(doc.get(), item, "position", pos);
        yyjson_mut_arr_append(findings,item);
    }
    yyjson_mut_obj_add_val(doc.get(),root,"findings",findings);
    yyjson_mut_obj_add_uint(doc.get(), root, "forced_switches", forced_switches);
    yyjson_mut_obj_add_uint(doc.get(), root, "lookahead_blocked_samples", lookahead_blocked_samples);
    yyjson_mut_obj_add_int(doc.get(), root, "min_switches", min_switches);
    return doc.dump(pretty ? YYJSON_WRITE_PRETTY : 0);
}

} // namespace btk::verify
