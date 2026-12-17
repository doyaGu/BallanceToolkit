#include "btk/verify/shadow_render.hpp"

#include "btk/core/json_util.hpp"
#include "btk/core/process.hpp"
#include "btk/core/shadow.hpp"

#include <algorithm>
#include <random>
#include "btk/runtime/harness.hpp"
#include <cmath>
#include <stdexcept>

namespace btk::verify {

ShadowVerifyReport verify_shadow_geometry(
    const std::vector<btk::extract::SceneObject>& scene,
    double vertical_gap,
    double ball_height) {
    ShadowVerifyReport rep;

    struct IndexedShadow {
        const btk::extract::SceneObject* obj = nullptr;
        btk::core::UpwardTriIndex idx;
        double ymin = 0.0;
        double ymax = 0.0;
    };
    std::vector<IndexedShadow> shadows;
    for (const auto& obj : scene) {
        if (!obj.visible || obj.packed.empty()) continue;
        if (std::find(obj.groups.begin(), obj.groups.end(), "Shadow") == obj.groups.end()) continue;
        const auto& pos = obj.packed.positions;
        const std::size_t n_tris = pos.size() / 9;
        std::vector<btk::core::ShadowTri3> tris;
        tris.reserve(n_tris);
        for (std::size_t t = 0; t < n_tris; ++t) {
            const float* p = pos.data() + t * 9;
            tris.push_back({{
                {p[0], p[1], p[2]},
                {p[3], p[4], p[5]},
                {p[6], p[7], p[8]},
            }});
        }
        auto up_idx = btk::core::index_upward_triangles(tris);
        if (btk::core::has_intra_vertical_overlap(up_idx, btk::core::kShadowDefaultCellSize, vertical_gap)) {
            rep.findings.push_back(ShadowFinding{"intra_vertical_overlap", obj.name, ""});
        }
        shadows.push_back(IndexedShadow{&obj, std::move(up_idx), obj.packed.bbox_min.y, obj.packed.bbox_max.y});
    }
    rep.shadow_objects = shadows.size();

    // Cross-mesh upward bleed check
    for (std::size_t i = 0; i < shadows.size(); ++i) {
        for (std::size_t j = 0; j < shadows.size(); ++j) {
            if (i == j) continue;
            const auto& hi = shadows[i];
            const auto& lo = shadows[j];
            if (hi.ymax <= lo.ymin + vertical_gap) continue;
            if (hi.ymin > lo.ymax + ball_height) continue;
            if (std::min(hi.obj->packed.bbox_max.x, lo.obj->packed.bbox_max.x) -
                std::max(hi.obj->packed.bbox_min.x, lo.obj->packed.bbox_min.x) <= 1e-4 ||
                std::min(hi.obj->packed.bbox_max.z, lo.obj->packed.bbox_max.z) -
                std::max(hi.obj->packed.bbox_min.z, lo.obj->packed.bbox_min.z) <= 1e-4) {
                continue;
            }
            bool bleeds = false;
            auto check_pair = [&](const btk::core::ShadowTriEntry& ut, const btk::core::ShadowTriEntry& lt) -> bool {
                if (ut.bbox[3] <= lt.bbox[2] + vertical_gap) return false;
                if (std::min(ut.bbox[1], lt.bbox[1]) - std::max(ut.bbox[0], lt.bbox[0]) <= 1e-4 ||
                    std::min(ut.bbox[5], lt.bbox[5]) - std::max(ut.bbox[4], lt.bbox[4]) <= 1e-4) {
                    return false;
                }
                const auto poly = btk::core::xz_tri_intersection(ut.tri, lt.tri);
                return !poly.empty() &&
                       btk::core::tris_bleed_upward(poly, ut.tri, lt.tri, hi.ymin, vertical_gap, ball_height);
            };
            // Use spatial grid intersection between hi.idx and lo.idx instead of O(T1 * T2)
            for (const auto& [cell, hi_list] : hi.idx.tri_grid) {
                auto lit = lo.idx.tri_grid.find(cell);
                if (lit == lo.idx.tri_grid.end()) continue;
                for (std::size_t ui : hi_list) {
                    const auto& ut = hi.idx.up_tris[ui];
                    for (std::size_t li : lit->second) {
                        if (check_pair(ut, lo.idx.up_tris[li])) {
                            bleeds = true;
                            break;
                        }
                    }
                    if (bleeds) break;
                }
                if (bleeds) break;
            }
            if (!bleeds && !hi.idx.oversized.empty()) {
                for (std::size_t ui : hi.idx.oversized) {
                    for (const auto& lt : lo.idx.up_tris) {
                        if (check_pair(hi.idx.up_tris[ui], lt)) { bleeds = true; break; }
                    }
                    if (bleeds) break;
                }
            }
            if (!bleeds && !lo.idx.oversized.empty()) {
                for (const auto& ut : hi.idx.up_tris) {
                    for (std::size_t li : lo.idx.oversized) {
                        if (check_pair(ut, lo.idx.up_tris[li])) { bleeds = true; break; }
                    }
                    if (bleeds) break;
                }
            }
            if (bleeds) {
                rep.findings.push_back(ShadowFinding{"cross_mesh_bleed", hi.obj->name, lo.obj->name});
            }
        }
    }

    rep.status = rep.findings.empty() ? "passed" : "failed";
    return rep;
}

std::string ShadowVerifyReport::to_json(bool pretty) const {
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_strcpy(doc.get(), root, "status", status.c_str());
    yyjson_mut_obj_add_uint(doc.get(), root, "shadow_objects", shadow_objects);
    yyjson_mut_val* fa = yyjson_mut_arr(doc.get());
    for (const auto& f : findings) {
        yyjson_mut_val* fo = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_strcpy(doc.get(), fo, "kind", f.kind.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), fo, "object", f.object.c_str());
        if (!f.other_object.empty()) {
            yyjson_mut_obj_add_strcpy(doc.get(), fo, "other_object", f.other_object.c_str());
        }
        yyjson_mut_arr_append(fa, fo);
    }
    yyjson_mut_obj_add_val(doc.get(), root, "findings", fa);
    return doc.dump(pretty ? YYJSON_WRITE_PRETTY : 0);
}

std::optional<std::array<double, 3>> project_world_point(
    btk::core::Vec3d world_point,
    const std::array<double, 16>& cam_matrix,
    int width,
    int height,
    double fov_rad) {
    const double dx = world_point.x - cam_matrix[12];
    const double dy = world_point.y - cam_matrix[13];
    const double dz = world_point.z - cam_matrix[14];
    const double cx = dx * cam_matrix[0] + dy * cam_matrix[1] + dz * cam_matrix[2];
    const double cy = dx * cam_matrix[4] + dy * cam_matrix[5] + dz * cam_matrix[6];
    const double cz = dx * cam_matrix[8] + dy * cam_matrix[9] + dz * cam_matrix[10];
    if (cz <= 1e-4) return std::nullopt;
    const double half_w = 0.5 * static_cast<double>(width);
    const double half_h = 0.5 * static_cast<double>(height);
    const double fx = half_w / std::tan(0.5 * fov_rad);
    const double sx = half_w + (cx / cz) * fx;
    const double sy = half_h - (cy / cz) * fx;
    return std::array<double, 3>{sx, sy, cz};
}

std::string ShadowDifferentialReport::to_json(bool pretty) const {
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_strcpy(doc.get(), root, "status", status.c_str());
    yyjson_mut_obj_add_bool(doc.get(), root, "active_shadow_ok", active_shadow_ok);
    yyjson_mut_obj_add_bool(doc.get(), root, "bleed_checked", bleed_checked);
    yyjson_mut_obj_add_bool(doc.get(), root, "bleed_detected", bleed_detected);
    yyjson_mut_val* ca = yyjson_mut_arr(doc.get());
    for (const auto& c : codes) yyjson_mut_arr_add_strcpy(doc.get(), ca, c.c_str());
    yyjson_mut_obj_add_val(doc.get(), root, "codes", ca);
    auto add_m = [&](const char* k, const ShadowDiffMetrics& m) {
        yyjson_mut_val* o = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_int(doc.get(), o, "roi_pixels", m.roi_pixels);
        yyjson_mut_obj_add_real(doc.get(), o, "peak_delta", m.peak_delta);
        yyjson_mut_obj_add_real(doc.get(), o, "mean_delta", m.mean_delta);
        yyjson_mut_obj_add_int(doc.get(), o, "changed_pixels", m.changed_pixels);
        yyjson_mut_obj_add_val(doc.get(), root, k, o);
    };
    add_m("active_shadow", active_shadow);
    add_m("upper_bleed", upper_bleed);
    return doc.dump(pretty ? YYJSON_WRITE_PRETTY : 0);
}

ShadowDifferentialReport evaluate_shadow_differential(
    const std::vector<uint8_t>& subject_rgb,
    const std::vector<uint8_t>& shadow_off_rgb,
    const std::vector<uint8_t>& lower_mask,
    const std::vector<uint8_t>& upper_mask,
    double pixel_delta_threshold,
    double active_min_peak,
    int active_min_pixels,
    double bleed_max_peak,
    int bleed_max_pixels) {
    ShadowDifferentialReport rep;
    const std::size_t n_px = lower_mask.size();
    if (subject_rgb.size() < n_px * 3 || shadow_off_rgb.size() < n_px * 3) {
        rep.status = "failed";
        rep.codes.push_back("image_size_mismatch");
        return rep;
    }

    double low_sum = 0.0, up_sum = 0.0;
    for (std::size_t i = 0; i < n_px; ++i) {
        const double dr = std::abs(static_cast<int>(subject_rgb[i * 3 + 0]) - static_cast<int>(shadow_off_rgb[i * 3 + 0]));
        const double dg = std::abs(static_cast<int>(subject_rgb[i * 3 + 1]) - static_cast<int>(shadow_off_rgb[i * 3 + 1]));
        const double db = std::abs(static_cast<int>(subject_rgb[i * 3 + 2]) - static_cast<int>(shadow_off_rgb[i * 3 + 2]));
        const double delta = std::max({dr, dg, db});

        if (lower_mask[i]) {
            ++rep.active_shadow.roi_pixels;
            low_sum += delta;
            rep.active_shadow.peak_delta = std::max(rep.active_shadow.peak_delta, delta);
            if (delta > pixel_delta_threshold) ++rep.active_shadow.changed_pixels;
        } else if (i < upper_mask.size() && upper_mask[i]) {
            ++rep.upper_bleed.roi_pixels;
            up_sum += delta;
            rep.upper_bleed.peak_delta = std::max(rep.upper_bleed.peak_delta, delta);
            if (delta > pixel_delta_threshold) ++rep.upper_bleed.changed_pixels;
        }
    }
    if (rep.active_shadow.roi_pixels > 0) {
        rep.active_shadow.mean_delta = low_sum / static_cast<double>(rep.active_shadow.roi_pixels);
    }
    if (rep.upper_bleed.roi_pixels > 0) {
        rep.bleed_checked = true;
        rep.upper_bleed.mean_delta = up_sum / static_cast<double>(rep.upper_bleed.roi_pixels);
    }

    rep.active_shadow_ok = (rep.active_shadow.changed_pixels >= active_min_pixels &&
                            rep.active_shadow.peak_delta >= active_min_peak);
    if (!rep.active_shadow_ok) {
        rep.codes.push_back("shadow_system_inactive");
    }
    if (rep.bleed_checked &&
        (rep.upper_bleed.changed_pixels > bleed_max_pixels || rep.upper_bleed.peak_delta > bleed_max_peak)) {
        rep.bleed_detected = true;
        rep.codes.push_back("shadow_bleed_detected");
    }
    rep.status = rep.codes.empty() ? "passed" : "failed";
    return rep;
}

std::filesystem::path render_headless_shot(
    const std::filesystem::path& level_nmo,
    const btk::core::Nmo& nmo,
    const std::filesystem::path& game_dir,
    const std::filesystem::path& shot_path,
    int frame,
    int seed,
    std::string* observations) {
    namespace fs = std::filesystem;
    if (frame < 1) throw std::invalid_argument("shot frame must be positive");
    const auto path = fs::absolute(shot_path);
    fs::create_directories(path.parent_path());
    const auto base = btk::runtime::ensure_harness(nmo);
    const auto work = path.parent_path() / (".btk-shot-" + std::to_string(std::random_device{}()));
    if (!fs::create_directory(work)) throw std::runtime_error("cannot create shot workspace");
    struct Cleanup {
        fs::path dir;
        ~Cleanup() { std::error_code ec; fs::remove_all(dir, ec); }
    } cleanup{work};
    fs::copy_file(level_nmo, work / "Level_01.NMO");
    const auto temp = work / "shot.png";
    const auto game = fs::absolute(game_dir);
    btk::core::ProcessOptions opts;
    opts.cwd = game;
    opts.env_overrides = btk::runtime::harness_run_env(nmo);
    auto proc = btk::core::run_process({
        nmo.executable(), "-f", "json", "behavior", "run", "--headless", "--physics", "ivp",
        "--delta", "16", "--frames", std::to_string(frame), "--seed", std::to_string(seed),
        "--write", work.string(), "--path", game.string(), "--observe", "InGameCam,Ball_Wood,Ball_Stone,Ball_Paper",
        "--shot", temp.string() + "@" + std::to_string(frame), fs::absolute(base).string()
    }, opts);
    if (proc.exit_code != 0 || !fs::is_regular_file(temp) || !fs::file_size(temp))
        throw std::runtime_error("nmo headless shot failed: " + proc.stderr_text);
    if (observations) *observations = proc.stdout_text;
    fs::rename(temp, path);
    return path;
}

} // namespace btk::verify
