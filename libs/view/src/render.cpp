#include "btk/view/render.hpp"

#include "btk/core/embedded_assets.hpp"
#include "btk/core/json_util.hpp"
#include "btk/game/catalog.hpp"

#include <stb_image.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstring>
#include <limits>
#include <memory>
#include <numbers>

namespace btk::view {

namespace {

constexpr Rgba kFloorCol{205, 190, 155, 255};
constexpr Rgba kWallCol{140, 120, 95, 255};
constexpr Rgba kRailCol{175, 185, 210, 255};
constexpr Rgba kStopperCol{150, 100, 55, 255};
constexpr Rgba kOtherCol{130, 130, 130, 255};
constexpr std::array<float, 3> kLightDir{0.34815531f, 0.79578357f, -0.49736473f}; // normalize(0.35, 0.8, -0.5)

std::string to_lower_str(std::string_view s) {
    std::string out(s);
    for (char& c : out) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return out;
}

std::string_view material_name_for_tri(const btk::core::PackedGeometry& packed, std::size_t t) noexcept {
    if (t >= packed.tri_material_id.size()) return {};
    const uint32_t mid = packed.tri_material_id[t];
    if (mid == 0) return {};
    auto it = packed.material_names_by_id.find(mid);
    if (it == packed.material_names_by_id.end()) return {};
    return it->second;
}

bool is_sky_or_skipped(const btk::extract::SceneObject& obj, bool skip_pov_ignored) noexcept {
    if (!obj.visible || obj.packed.empty()) return true;
    if (obj.name.rfind("SkyLayer", 0) == 0 || obj.has_group("SkyLayer")) return true;
    if (skip_pov_ignored) {
        if (obj.has_group("DepthTestCubes") || obj.has_group("Phys_FloorStopper")) return true;
    }
    return false;
}

void index_texture_dir(
    const std::filesystem::path& dir,
    std::map<std::string, std::filesystem::path>& by_name,
    std::map<std::string, std::filesystem::path>& by_stem) {
    std::error_code ec;
    if (!std::filesystem::is_directory(dir, ec)) return;
    for (const auto& ent : std::filesystem::directory_iterator(dir, ec)) {
        if (!ent.is_regular_file(ec)) continue;
        const auto& p = ent.path();
        by_name.try_emplace(to_lower_str(p.filename().string()), p);
        by_stem.try_emplace(to_lower_str(p.stem().string()), p);
    }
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

struct ClipVertex {
    btk::core::Vec3d cam{};
    float u = 0.0f;
    float v = 0.0f;
    float nx = 0.0f;
    float ny = 0.0f;
    float nz = 0.0f;
};

ClipVertex lerp_clip_vertex(const ClipVertex& a, const ClipVertex& b, double t) noexcept {
    const float tf = static_cast<float>(t);
    return {
        {
            a.cam.x + t * (b.cam.x - a.cam.x),
            a.cam.y + t * (b.cam.y - a.cam.y),
            a.cam.z + t * (b.cam.z - a.cam.z),
        },
        a.u + tf * (b.u - a.u),
        a.v + tf * (b.v - a.v),
        a.nx + tf * (b.nx - a.nx),
        a.ny + tf * (b.ny - a.ny),
        a.nz + tf * (b.nz - a.nz),
    };
}

// Sutherland-Hodgman polygon clipping against cam.z >= near_z; emits 0..2 triangles.
int clip_triangle_near(
    const ClipVertex tri[3],
    double near_z,
    std::array<std::array<ClipVertex, 3>, 2>& out_tris) noexcept {
    const bool in0 = tri[0].cam.z >= near_z;
    const bool in1 = tri[1].cam.z >= near_z;
    const bool in2 = tri[2].cam.z >= near_z;
    const int n_in = (in0 ? 1 : 0) + (in1 ? 1 : 0) + (in2 ? 1 : 0);
    if (n_in == 0) return 0;
    if (n_in == 3) {
        out_tris[0] = {tri[0], tri[1], tri[2]};
        return 1;
    }

    std::array<ClipVertex, 4> poly{};
    int count = 0;
    for (int i = 0; i < 3; ++i) {
        const ClipVertex& a = tri[i];
        const ClipVertex& b = tri[(i + 1) % 3];
        const bool a_in = a.cam.z >= near_z;
        const bool b_in = b.cam.z >= near_z;
        if (a_in && count < 4) {
            poly[static_cast<std::size_t>(count++)] = a;
        }
        if (a_in != b_in && count < 4) {
            const double dz = b.cam.z - a.cam.z;
            const double t = (std::abs(dz) > 1e-12) ? ((near_z - a.cam.z) / dz) : 0.0;
            ClipVertex clipped = lerp_clip_vertex(a, b, std::clamp(t, 0.0, 1.0));
            clipped.cam.z = near_z;
            poly[static_cast<std::size_t>(count++)] = clipped;
        }
    }
    if (count == 3) {
        out_tris[0] = {poly[0], poly[1], poly[2]};
        return 1;
    }
    if (count == 4) {
        out_tris[0] = {poly[0], poly[1], poly[2]};
        out_tris[1] = {poly[0], poly[2], poly[3]};
        return 2;
    }
    return 0;
}

} // namespace

TextureBank TextureBank::load(
    const std::optional<std::filesystem::path>& textures_dir,
    const std::optional<std::filesystem::path>& game_dir) {
    TextureBank bank;
    if (auto txt = btk::core::load_asset_text("data/level_materials.json"); txt.has_value()) {
        try {
            auto doc = btk::core::JsonDoc::parse(*txt);
            if (yyjson_val* mats = yyjson_obj_get(doc.root(), "materials"); mats && yyjson_is_arr(mats)) {
                std::size_t i = 0, m = 0;
                yyjson_val* item = nullptr;
                yyjson_arr_foreach(mats, i, m, item) {
                    auto name = btk::core::json_str(item, "name");
                    auto tex = btk::core::json_str(item, "texture");
                    if (name && tex && !name->empty() && !tex->empty()) {
                        bank.material_to_file_[std::string(*name)] = to_lower_str(*tex);
                    }
                }
            }
        } catch (...) {
        }
    }

    std::error_code ec;
    if (textures_dir.has_value() && std::filesystem::exists(*textures_dir, ec)) {
        index_texture_dir(*textures_dir, bank.files_by_name_, bank.files_by_stem_);
        index_texture_dir(*textures_dir / "Textures", bank.files_by_name_, bank.files_by_stem_);
        index_texture_dir(*textures_dir / "textures", bank.files_by_name_, bank.files_by_stem_);

        const auto man_path = *textures_dir / "manifest.json";
        if (std::filesystem::is_regular_file(man_path, ec)) {
            try {
                auto mdoc = btk::core::JsonDoc::parse_file(man_path);
                if (yyjson_val* mats = yyjson_obj_get(mdoc.root(), "materials"); mats && yyjson_is_arr(mats)) {
                    std::size_t i = 0, m = 0;
                    yyjson_val* item = nullptr;
                    yyjson_arr_foreach(mats, i, m, item) {
                        auto name = btk::core::json_str(item, "name");
                        auto tex = btk::core::json_str(item, "texture");
                        if (!name || !tex || name->empty() || tex->empty()) continue;
                        std::string tex_rel(*tex);
                        std::replace(tex_rel.begin(), tex_rel.end(), '\\', '/');
                        const std::filesystem::path candidate = *textures_dir / tex_rel;
                        if (std::filesystem::is_regular_file(candidate, ec)) {
                            bank.direct_paths_[std::string(*name)] = candidate;
                        } else {
                            const auto leaf = std::filesystem::path(tex_rel).filename().string();
                            bank.material_to_file_[std::string(*name)] = to_lower_str(leaf);
                        }
                    }
                }
            } catch (...) {
            }
        }
    } else if (game_dir.has_value() && std::filesystem::exists(*game_dir, ec)) {
        if (std::filesystem::is_directory(*game_dir / "Textures", ec)) {
            index_texture_dir(*game_dir / "Textures", bank.files_by_name_, bank.files_by_stem_);
        } else if (std::filesystem::is_directory(*game_dir / "textures", ec)) {
            index_texture_dir(*game_dir / "textures", bank.files_by_name_, bank.files_by_stem_);
        } else {
            index_texture_dir(*game_dir, bank.files_by_name_, bank.files_by_stem_);
        }
    }

    return bank;
}

TextureView TextureBank::get(std::string_view material) const {
    if (material.empty() || empty()) return {};
    const std::string key(material);
    if (auto cit = cache_.find(key); cit != cache_.end()) {
        if (!cit->second.has_value()) return {};
        const auto& dt = *cit->second;
        return TextureView{dt.pixels.data(), dt.width, dt.height, dt.channels};
    }

    std::filesystem::path resolved;
    if (auto dit = direct_paths_.find(key); dit != direct_paths_.end()) {
        resolved = dit->second;
    } else {
        auto mit = material_to_file_.find(key);
        if (mit != material_to_file_.end()) {
            const std::string& fname = mit->second;
            if (auto fit = files_by_name_.find(fname); fit != files_by_name_.end()) {
                resolved = fit->second;
            } else {
                const std::string stem = to_lower_str(std::filesystem::path(fname).stem().string());
                if (auto sit = files_by_stem_.find(stem); sit != files_by_stem_.end()) {
                    resolved = sit->second;
                }
            }
        } else {
            const std::string lo = to_lower_str(key);
            if (auto fit = files_by_name_.find(lo); fit != files_by_name_.end()) {
                resolved = fit->second;
            } else if (auto sit = files_by_stem_.find(lo); sit != files_by_stem_.end()) {
                resolved = sit->second;
            }
        }
    }

    if (resolved.empty()) {
        cache_.emplace(key, std::nullopt);
        return {};
    }

    int w = 0, h = 0, comp = 0;
    std::unique_ptr<unsigned char, decltype(&stbi_image_free)> raw(
        stbi_load(resolved.string().c_str(), &w, &h, &comp, 3),
        &stbi_image_free);
    if (!raw || w <= 0 || h <= 0) {
        cache_.emplace(key, std::nullopt);
        return {};
    }

    DecodedTexture dt;
    dt.width = w;
    dt.height = h;
    dt.channels = 3;
    const std::size_t nbytes = static_cast<std::size_t>(w) * static_cast<std::size_t>(h) * 3u;
    dt.pixels.assign(raw.get(), raw.get() + nbytes);
    auto [it, _] = cache_.emplace(key, std::move(dt));
    return TextureView{it->second->pixels.data(), it->second->width, it->second->height, it->second->channels};
}

Rgba colour_of_object(const btk::extract::SceneObject& obj, std::string_view material) {
    auto mech = btk::game::mechanism_of(obj.name, obj.groups);
    if (!mech.has_value()) {
        if (auto ek = btk::game::element_kind(obj.name); ek.has_value()) {
            mech = btk::game::mechanism_of(obj.name, {*ek});
        }
    }
    if (mech.has_value()) {
        return {mech->colour[0], mech->colour[1], mech->colour[2], 255};
    }
    if (obj.has_group("Phys_FloorRails") || material.rfind("Rail", 0) == 0) {
        return kRailCol;
    }
    if (obj.has_group("Phys_FloorStopper")) {
        return kStopperCol;
    }
    if (obj.has_group("Phys_Floors")) {
        return (material == "Floor_Side") ? kWallCol : kFloorCol;
    }
    if (obj.has_group("DepthTestCubes")) {
        return {200, 50, 50, 100};
    }
    return kOtherCol;
}

bool is_rail_material(const btk::extract::SceneObject& obj, std::string_view material) {
    return obj.has_group("Phys_FloorRails") || material.rfind("Rail", 0) == 0;
}

Canvas render_scene_ortho(
    const std::vector<btk::extract::SceneObject>& scene,
    const RenderOptions& opts) {
    Canvas canvas(opts.width, opts.height, opts.background);
    canvas.enable_depth();
    const auto textures = TextureBank::load(opts.textures_dir, opts.game_dir);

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
        if (is_sky_or_skipped(obj, opts.skip_pov_ignored_groups)) continue;
        const auto& pos = obj.packed.positions;
        const std::size_t n_tris = pos.size() / 9;
        const bool has_norm = obj.packed.normals.size() == n_tris * 9;
        const bool has_uv = obj.packed.uvs.size() == n_tris * 6;

        for (std::size_t t = 0; t < n_tris; ++t) {
            const float* p = pos.data() + t * 9;
            const btk::core::Vec3d a{p[0], p[1], p[2]};
            const btk::core::Vec3d b{p[3], p[4], p[5]};
            const btk::core::Vec3d c{p[6], p[7], p[8]};
            const auto fn = btk::core::v_cross(btk::core::v_sub(b, a), btk::core::v_sub(c, a));
            const double flen = btk::core::v_len(fn);
            if (flen < 1e-9) continue;
            const btk::core::Vec3d ufn = btk::core::v_scale(fn, 1.0 / flen);

            const std::string_view mat = material_name_for_tri(obj.packed, t);
            const bool rail = is_rail_material(obj, mat);

            TriangleShading shading;
            shading.base_color = rail ? kRailCol : colour_of_object(obj, mat);
            shading.is_rail = rail;
            shading.perspective = false;
            shading.flat_normal = {static_cast<float>(ufn.x), static_cast<float>(ufn.y), static_cast<float>(ufn.z)};
            shading.light_dir = kLightDir;
            shading.view_dir = {0.0f, 1.0f, 0.0f};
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
            const auto s0 = project(p[0], p[1], p[2]);
            const auto s1 = project(p[3], p[4], p[5]);
            const auto s2 = project(p[6], p[7], p[8]);

            const LitVertex lv0{s0[0], s0[1], s0[2], uvp ? uvp[0] : 0.0f, uvp ? uvp[1] : 0.0f,
                                vnorms[0][0], vnorms[0][1], vnorms[0][2]};
            const LitVertex lv1{s1[0], s1[1], s1[2], uvp ? uvp[2] : 0.0f, uvp ? uvp[3] : 0.0f,
                                vnorms[1][0], vnorms[1][1], vnorms[1][2]};
            const LitVertex lv2{s2[0], s2[1], s2[2], uvp ? uvp[4] : 0.0f, uvp ? uvp[5] : 0.0f,
                                vnorms[2][0], vnorms[2][1], vnorms[2][2]};
            canvas.fill_triangle_lit(lv0, lv1, lv2, shading);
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
    canvas.enable_inv_depth();
    const auto textures = TextureBank::load(opts.textures_dir, opts.game_dir);

    auto fwd = btk::core::v_sub(target, eye);
    const double fl = btk::core::v_len(fwd);
    if (fl < 1e-6) return canvas;
    fwd = btk::core::v_scale(fwd, 1.0 / fl);
    const btk::core::Vec3d world_up = (std::abs(fwd.y) < 0.99)
        ? btk::core::Vec3d{0, 1, 0}
        : btk::core::Vec3d{1, 0, 0};
    auto right = btk::core::v_cross(world_up, fwd);
    right = btk::core::v_scale(right, 1.0 / std::max(1e-8, btk::core::v_len(right)));
    const auto up = btk::core::v_cross(fwd, right);

    const double half_dim = opts.horizontal_fov ? (opts.width * 0.5) : (opts.height * 0.5);
    const double f = half_dim / std::tan(fov_deg * 0.5 * std::numbers::pi / 180.0);
    const double cx = opts.width * 0.5;
    const double cy = opts.height * 0.5;
    const double near_z = std::max(1e-4, opts.near_plane);
    const double far_z = std::max(near_z + 1.0, opts.far_plane);

    auto to_camera = [&](const btk::core::Vec3d& p) noexcept -> btk::core::Vec3d {
        const auto rel = btk::core::v_sub(p, eye);
        return {
            btk::core::v_dot(rel, right),
            btk::core::v_dot(rel, up),
            btk::core::v_dot(rel, fwd),
        };
    };

    for (const auto& obj : scene) {
        if (is_sky_or_skipped(obj, opts.skip_pov_ignored_groups)) continue;
        const auto& pos = obj.packed.positions;
        const std::size_t n_tris = pos.size() / 9;
        const bool has_norm = obj.packed.normals.size() == n_tris * 9;
        const bool has_uv = obj.packed.uvs.size() == n_tris * 6;

        for (std::size_t t = 0; t < n_tris; ++t) {
            const float* p = pos.data() + t * 9;
            const btk::core::Vec3d a{p[0], p[1], p[2]};
            const btk::core::Vec3d b{p[3], p[4], p[5]};
            const btk::core::Vec3d c{p[6], p[7], p[8]};

            const auto ca = to_camera(a);
            const auto cb = to_camera(b);
            const auto cc = to_camera(c);
            if (std::max({ca.z, cb.z, cc.z}) < near_z || std::min({ca.z, cb.z, cc.z}) > far_z) {
                continue;
            }

            const auto fn = btk::core::v_cross(btk::core::v_sub(b, a), btk::core::v_sub(c, a));
            const double flen = btk::core::v_len(fn);
            if (flen < 1e-9) continue;
            const btk::core::Vec3d ufn = btk::core::v_scale(fn, 1.0 / flen);

            const std::string_view mat = material_name_for_tri(obj.packed, t);
            const bool rail = is_rail_material(obj, mat);

            TriangleShading shading;
            shading.base_color = rail ? kRailCol : colour_of_object(obj, mat);
            shading.is_rail = rail;
            shading.perspective = true;
            shading.flat_normal = {static_cast<float>(ufn.x), static_cast<float>(ufn.y), static_cast<float>(ufn.z)};
            shading.light_dir = kLightDir;
            shading.view_dir = {static_cast<float>(-fwd.x), static_cast<float>(-fwd.y), static_cast<float>(-fwd.z)};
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
            const ClipVertex in_tri[3] = {
                {ca, uvp ? uvp[0] : 0.0f, uvp ? uvp[1] : 0.0f, vnorms[0][0], vnorms[0][1], vnorms[0][2]},
                {cb, uvp ? uvp[2] : 0.0f, uvp ? uvp[3] : 0.0f, vnorms[1][0], vnorms[1][1], vnorms[1][2]},
                {cc, uvp ? uvp[4] : 0.0f, uvp ? uvp[5] : 0.0f, vnorms[2][0], vnorms[2][1], vnorms[2][2]},
            };

            std::array<std::array<ClipVertex, 3>, 2> clipped{};
            const int n_clipped = clip_triangle_near(in_tri, near_z, clipped);
            for (int ci = 0; ci < n_clipped; ++ci) {
                std::array<LitVertex, 3> lvs{};
                for (int k = 0; k < 3; ++k) {
                    const auto& cv = clipped[static_cast<std::size_t>(ci)][static_cast<std::size_t>(k)];
                    const float inv_z = static_cast<float>(1.0 / cv.cam.z);
                    lvs[static_cast<std::size_t>(k)] = LitVertex{
                        static_cast<float>(cx + (cv.cam.x * inv_z) * f),
                        static_cast<float>(cy - (cv.cam.y * inv_z) * f),
                        inv_z,
                        cv.u,
                        cv.v,
                        cv.nx,
                        cv.ny,
                        cv.nz,
                    };
                }
                canvas.fill_triangle_lit(lvs[0], lvs[1], lvs[2], shading);
            }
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
