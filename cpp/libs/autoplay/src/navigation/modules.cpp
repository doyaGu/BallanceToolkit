#include "btk/autoplay/modules.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>
#include <regex>
#include <set>
#include <unordered_map>

namespace btk::autoplay {
namespace {

bool is_no_ground_kind(std::string_view kind) noexcept {
    return kind == kModuleFan || kind == "P_Modul_26";
}

bool is_no_ground_part(std::string_view name) noexcept {
    return name == "P_Modul_19_Axis" || name == "P_Modul_08_Fix";
}

bool is_pushable_kind(std::string_view kind) noexcept {
    return kind == "P_Box" || kind == "P_Ball_Paper" ||
           kind == "P_Ball_Wood" || kind == "P_Ball_Stone";
}

const std::regex& placeholder_regex() {
    static const std::regex re(
        R"(^(P_Modul_\d+|P_Box|P_Ball_(?:Paper|Wood|Stone))_\d+[A-Za-z]*$)");
    return re;
}

const std::regex& sector_regex() {
    static const std::regex re(R"(^Sector_(\d+)$)");
    return re;
}

const std::regex& collision_regex() {
    static const std::regex re(R"(_Coll?\d*_)");
    return re;
}

struct Box3d {
    btk::core::Vec3d lo{1e30, 1e30, 1e30};
    btk::core::Vec3d hi{-1e30, -1e30, -1e30};
    bool valid = false;

    void expand(btk::core::Vec3d p) noexcept {
        if (!valid) {
            lo = hi = p;
            valid = true;
        } else {
            lo.x = std::min(lo.x, p.x);
            lo.y = std::min(lo.y, p.y);
            lo.z = std::min(lo.z, p.z);
            hi.x = std::max(hi.x, p.x);
            hi.y = std::max(hi.y, p.y);
            hi.z = std::max(hi.z, p.z);
        }
    }
};

Box3d mesh_view_box(const btk::core::NativeMeshView& mv) noexcept {
    Box3d b;
    for (uint32_t i = 0; i < mv.vertex_count; ++i) {
        const std::size_t off = static_cast<std::size_t>(i) * 8;
        b.expand({mv.vertices[off + 0], mv.vertices[off + 1], mv.vertices[off + 2]});
    }
    return b;
}

/// Replaces drawn template meshes with their matching unreferenced collision meshes
/// (`_Coll?\d*_`) purely in-memory via LibNmoBridge::mesh_view (zero disk OBJ export).
std::vector<btk::extract::SceneObject> apply_colliding_meshes(
    const std::filesystem::path& path,
    const btk::core::Nmo& nmo,
    std::vector<btk::extract::SceneObject> parts) {
    auto bridge = nmo.native_bridge();
    if (!bridge) return parts;

    auto obj_list = nmo.object_list(path);
    auto lobjs = btk::extract::level_objects(path, nmo);

    std::unordered_map<std::string, const btk::extract::LevelObjectInfo*> by_name;
    std::set<uint32_t> drawn_meshes;
    for (const auto& lo : lobjs) {
        by_name[lo.name] = &lo;
        if (lo.mesh_id.has_value()) drawn_meshes.insert(*lo.mesh_id);
    }

    // Find unreferenced CKMesh objects matching `_Coll?\d*_` (checking `<name>_<id>` as OBJ export did).
    std::vector<btk::core::NativeMeshView> pieces;
    for (const auto& summary : obj_list) {
        if (summary.class_name != "CKMesh") continue;
        if (drawn_meshes.count(summary.id)) continue;
        const std::string tagged = summary.name + "_" + std::to_string(summary.id);
        if (!std::regex_search(tagged, collision_regex())) continue;
        auto mv = bridge->mesh_view(path, summary.id);
        if (mv.has_value() && mv->face_count > 0) {
            pieces.push_back(std::move(*mv));
        }
    }
    if (pieces.empty()) return parts;

    std::map<uint32_t, Box3d> rooms;
    for (const auto& part : parts) {
        auto it = by_name.find(part.name);
        if (it == by_name.end() || !it->second->mesh_id.has_value()) continue;
        const uint32_t mid = *it->second->mesh_id;
        if (rooms.count(mid)) continue;
        auto mv = bridge->mesh_view(path, mid);
        if (mv.has_value() && mv->vertex_count > 0) {
            rooms[mid] = mesh_view_box(*mv);
        }
    }

    std::map<uint32_t, std::vector<const btk::core::NativeMeshView*>> given;
    for (const auto& piece : pieces) {
        const Box3d pb = mesh_view_box(piece);
        if (!pb.valid) continue;
        std::optional<uint32_t> best;
        double most = 1e-4;
        for (const auto& [mid, rb] : rooms) {
            if (!rb.valid) continue;
            const double sx = std::max(0.0, std::min(pb.hi.x, rb.hi.x) - std::max(pb.lo.x, rb.lo.x));
            const double sy = std::max(0.0, std::min(pb.hi.y, rb.hi.y) - std::max(pb.lo.y, rb.lo.y));
            const double sz = std::max(0.0, std::min(pb.hi.z, rb.hi.z) - std::max(pb.lo.z, rb.lo.z));
            const double shared = sx * sy * sz;
            if (shared > most) {
                most = shared;
                best = mid;
            }
        }
        if (best.has_value()) {
            given[*best].push_back(&piece);
        }
    }

    if (given.empty()) return parts;

    for (auto& part : parts) {
        auto it = by_name.find(part.name);
        if (it == by_name.end() || !it->second->mesh_id.has_value()) continue;
        const uint32_t mid = *it->second->mesh_id;
        auto git = given.find(mid);
        if (git == given.end()) continue;

        const auto& m = it->second->matrix;
        btk::core::PackedGeometry packed;
        Box3d world_box;
        for (const auto* mv : git->second) {
            const std::size_t n_faces = mv->face_count;
            packed.positions.reserve(packed.positions.size() + n_faces * 9);
            packed.normals.reserve(packed.normals.size() + n_faces * 9);
            for (std::size_t f = 0; f < n_faces; ++f) {
                const uint16_t i0 = mv->indices[f * 3 + 0];
                const uint16_t i1 = mv->indices[f * 3 + 1];
                const uint16_t i2 = mv->indices[f * 3 + 2];
                const uint16_t vis[3] = {i0, i1, i2};
                for (int k = 0; k < 3; ++k) {
                    const std::size_t vo = static_cast<std::size_t>(vis[k]) * 8;
                    const btk::core::Vec3d lp{mv->vertices[vo + 0], mv->vertices[vo + 1], mv->vertices[vo + 2]};
                    const btk::core::Vec3d ln{mv->vertices[vo + 3], mv->vertices[vo + 4], mv->vertices[vo + 5]};
                    const btk::core::Vec3d wp = btk::core::place_point(m, lp);
                    const btk::core::Vec3d wn = btk::core::turn_vec(m, ln);
                    world_box.expand(wp);
                    packed.positions.push_back(static_cast<float>(wp.x));
                    packed.positions.push_back(static_cast<float>(wp.y));
                    packed.positions.push_back(static_cast<float>(wp.z));
                    packed.normals.push_back(static_cast<float>(wn.x));
                    packed.normals.push_back(static_cast<float>(wn.y));
                    packed.normals.push_back(static_cast<float>(wn.z));
                }
            }
        }
        if (world_box.valid) {
            packed.bbox_min = world_box.lo;
            packed.bbox_max = world_box.hi;
        }
        part.packed = std::move(packed);
    }
    return parts;
}

std::mutex& template_mutex() {
    static std::mutex mtx;
    return mtx;
}

std::map<std::pair<std::string, std::string>, std::vector<btk::extract::SceneObject>>&
template_cache() {
    static std::map<std::pair<std::string, std::string>, std::vector<btk::extract::SceneObject>> c;
    return c;
}

} // namespace

void clear_template_cache() {
    std::lock_guard<std::mutex> lock(template_mutex());
    template_cache().clear();
}

const std::vector<btk::extract::SceneObject>& module_template(
    const std::filesystem::path& game, const btk::core::Nmo& nmo, std::string_view kind) {
    const auto key = std::make_pair(game.string(), std::string(kind));
    std::lock_guard<std::mutex> lock(template_mutex());
    auto& cache = template_cache();
    if (auto it = cache.find(key); it != cache.end()) {
        return it->second;
    }

    const std::filesystem::path path = game / "3D Entities" / "PH" / (std::string(kind) + ".nmo");
    std::vector<btk::extract::SceneObject> parts;
    if (std::filesystem::is_regular_file(path)) {
        parts = btk::extract::load_level(path, nmo, true);
        if (!parts.empty()) {
            parts = apply_colliding_meshes(path, nmo, std::move(parts));
        }
    }
    auto [it, _] = cache.emplace(key, std::move(parts));
    return it->second;
}

std::vector<Placed> placed_modules(const std::filesystem::path& level, const btk::core::Nmo& nmo) {
    std::vector<Placed> out;
    const auto& pre = placeholder_regex();
    const auto& sre = sector_regex();
    for (const auto& obj : btk::extract::level_objects(level, nmo)) {
        std::smatch m;
        if (!std::regex_match(obj.name, m, pre)) continue;
        std::optional<int> sector;
        for (const auto& g : obj.groups) {
            std::smatch sm;
            if (std::regex_match(g, sm, sre)) {
                sector = std::stoi(sm[1].str());
                break;
            }
        }
        out.push_back(Placed{obj.name, m[1].str(), obj.matrix, sector});
    }
    return out;
}

std::vector<btk::extract::SceneObject> ground_parts(
    const std::filesystem::path& level,
    const std::filesystem::path& game,
    const btk::core::Nmo& nmo,
    const MovedPartsMap& moved,
    bool pushables) {
    std::vector<btk::extract::SceneObject> out;
    for (const auto& p : placed_modules(level, nmo)) {
        if (is_no_ground_kind(p.kind) || (!pushables && is_pushable_kind(p.kind))) {
            continue;
        }
        const auto& m = p.matrix;
        // 3x3 rotation/scale inverse transpose for normals
        const double r00 = m[0], r01 = m[1], r02 = m[2];
        const double r10 = m[4], r11 = m[5], r12 = m[6];
        const double r20 = m[8], r21 = m[9], r22 = m[10];
        const double c00 = r11 * r22 - r12 * r21;
        const double c01 = -(r10 * r22 - r12 * r20);
        const double c02 = r10 * r21 - r11 * r20;
        const double c10 = -(r01 * r22 - r02 * r21);
        const double c11 = r00 * r22 - r02 * r20;
        const double c12 = -(r00 * r21 - r01 * r20);
        const double c20 = r01 * r12 - r02 * r11;
        const double c21 = -(r00 * r12 - r02 * r10);
        const double c22 = r00 * r11 - r01 * r10;
        const double det = r00 * c00 + r01 * c01 + r02 * c02;
        double n00 = r00, n01 = r01, n02 = r02;
        double n10 = r10, n11 = r11, n12 = r12;
        double n20 = r20, n21 = r21, n22 = r22;
        if (std::abs(det) > 1e-12) {
            const double inv = 1.0 / det;
            n00 = c00 * inv; n01 = c01 * inv; n02 = c02 * inv;
            n10 = c10 * inv; n11 = c11 * inv; n12 = c12 * inv;
            n20 = c20 * inv; n21 = c21 * inv; n22 = c22 * inv;
        }

        for (const auto& obj : module_template(game, nmo, p.kind)) {
            if (is_no_ground_part(obj.name)) continue;
            btk::core::Vec3d shift{0.0, 0.0, 0.0};
            if (auto it = moved.find({p.name, obj.name}); it != moved.end()) {
                shift = it->second;
            }
            const double tx = m[12] + shift.x;
            const double ty = m[13] + shift.y;
            const double tz = m[14] + shift.z;

            btk::extract::SceneObject placed_obj;
            placed_obj.name = p.name + ":" + obj.name;
            placed_obj.groups = {"Phys_Floors", "Mechanism", p.kind};
            const auto oat = btk::core::place_point(m, obj.at);
            placed_obj.at = {oat.x + shift.x, oat.y + shift.y, oat.z + shift.z};
            placed_obj.visible = true;

            const auto& src_pos = obj.packed.positions;
            const auto& src_nrm = obj.packed.normals;
            const std::size_t n_verts = src_pos.size() / 3;
            placed_obj.packed.positions.resize(src_pos.size());
            if (src_nrm.size() == src_pos.size()) {
                placed_obj.packed.normals.resize(src_nrm.size());
            }
            placed_obj.packed.uvs = obj.packed.uvs;
            placed_obj.packed.tri_material_id = obj.packed.tri_material_id;
            placed_obj.packed.tri_material_slot = obj.packed.tri_material_slot;
            placed_obj.packed.material_names_by_id = obj.packed.material_names_by_id;

            Box3d wb;
            for (std::size_t v = 0; v < n_verts; ++v) {
                const std::size_t o = v * 3;
                const double px = src_pos[o + 0];
                const double py = src_pos[o + 1];
                const double pz = src_pos[o + 2];
                const double wx = px * r00 + py * r10 + pz * r20 + tx;
                const double wy = px * r01 + py * r11 + pz * r21 + ty;
                const double wz = px * r02 + py * r12 + pz * r22 + tz;
                placed_obj.packed.positions[o + 0] = static_cast<float>(wx);
                placed_obj.packed.positions[o + 1] = static_cast<float>(wy);
                placed_obj.packed.positions[o + 2] = static_cast<float>(wz);
                wb.expand({wx, wy, wz});

                if (src_nrm.size() == src_pos.size()) {
                    const double nx = src_nrm[o + 0];
                    const double ny = src_nrm[o + 1];
                    const double nz = src_nrm[o + 2];
                    double rnx = nx * n00 + ny * n10 + nz * n20;
                    double rny = nx * n01 + ny * n11 + nz * n21;
                    double rnz = nx * n02 + ny * n12 + nz * n22;
                    const double ln = std::sqrt(rnx * rnx + rny * rny + rnz * rnz);
                    if (ln > 1e-12) {
                        rnx /= ln; rny /= ln; rnz /= ln;
                    } else {
                        rnx = rny = rnz = 0.0;
                    }
                    placed_obj.packed.normals[o + 0] = static_cast<float>(rnx);
                    placed_obj.packed.normals[o + 1] = static_cast<float>(rny);
                    placed_obj.packed.normals[o + 2] = static_cast<float>(rnz);
                }
            }
            if (wb.valid) {
                placed_obj.packed.bbox_min = wb.lo;
                placed_obj.packed.bbox_max = wb.hi;
            }
            out.push_back(std::move(placed_obj));
        }
    }
    return out;
}

std::vector<Placed> fan_modules(const std::filesystem::path& level, const btk::core::Nmo& nmo) {
    std::vector<Placed> out;
    for (auto& p : placed_modules(level, nmo)) {
        if (p.kind == kModuleFan) out.push_back(std::move(p));
    }
    return out;
}

std::vector<FanField> fan_fields(
    const std::filesystem::path& level,
    const std::filesystem::path& game,
    const btk::core::Nmo& nmo) {
    auto found = fan_modules(level, nmo);
    if (found.empty()) return {};

    const auto& tpl = module_template(game, nmo, kModuleFan);
    const btk::extract::SceneObject* field = nullptr;
    for (const auto& p : tpl) {
        if (p.name == "P_Modul_18_Kollisionsquader") {
            field = &p;
            break;
        }
    }
    if (!field || field->packed.positions.empty()) return {};

    const auto& pos = field->packed.positions;
    const std::size_t n_verts = pos.size() / 3;
    std::vector<FanField> out;
    out.reserve(found.size());
    for (const auto& fan : found) {
        Box3d b;
        for (std::size_t v = 0; v < n_verts; ++v) {
            const std::size_t o = v * 3;
            const btk::core::Vec3d pt{pos[o + 0], pos[o + 1], pos[o + 2]};
            b.expand(btk::core::place_point(fan.matrix, pt));
        }
        if (b.valid) out.push_back(FanField{b.lo, b.hi});
    }
    return out;
}

std::map<std::string, Pusher> module_pushers(
    const std::filesystem::path& level, const btk::core::Nmo& nmo) {
    std::map<std::string, Pusher> out;
    for (const auto& p : placed_modules(level, nmo)) {
        if (p.kind != kModulePusher) continue;
        const double dx = p.matrix[0];
        const double dz = p.matrix[2];
        const double len = std::hypot(dx, dz);
        if (len > 0.0) {
            const std::string name = p.name + ":" + std::string(kModulePusher) + "_Pusher";
            out.emplace(name, Pusher{name, {dx / len, dz / len}});
        }
    }
    return out;
}

std::map<std::string, std::pair<double, double>> stack_axes(
    const std::filesystem::path& level, const btk::core::Nmo& nmo) {
    std::map<std::string, std::pair<double, double>> out;
    for (const auto& p : placed_modules(level, nmo)) {
        if (p.kind != kModuleStoneStack) continue;
        const double dx = p.matrix[8];
        const double dz = p.matrix[10];
        const double len = std::hypot(dx, dz);
        if (len > 0.0) {
            out.emplace(p.name, std::make_pair(dx / len, dz / len));
        }
    }
    return out;
}

std::map<std::string, BridgeSwitch> bridge_switches(
    const std::filesystem::path& level, const btk::core::Nmo& nmo) {
    std::map<std::string, BridgeSwitch> out;
    for (const auto& p : placed_modules(level, nmo)) {
        if (p.kind != kModuleSwitchBridge) continue;
        const double dx = -p.matrix[0];
        const double dz = -p.matrix[2];
        const double len = std::hypot(dx, dz);
        if (len > 0.0) {
            const std::string name = p.name + ":" + std::string(kModuleSwitchBridge) + "_Bridge";
            out.emplace(name, BridgeSwitch{name, p.at(), {dx / len, dz / len}});
        }
    }
    return out;
}

std::vector<CrateBarrier> crate_barriers(
    const std::vector<std::pair<std::string, btk::core::Vec3d>>& bodies) {
    std::vector<btk::core::Vec3d> boxes;
    std::vector<btk::core::Vec3d> stones;
    for (const auto& [name, at] : bodies) {
        if (name.starts_with("P_Box_")) boxes.push_back(at);
        else if (name.starts_with("P_Ball_Stone")) stones.push_back(at);
    }
    if (boxes.empty() || stones.empty()) return {};

    std::vector<btk::core::Vec3d> stacked;
    for (const auto& b : boxes) {
        bool has_upper = false;
        for (const auto& o : boxes) {
            const double dy = o.y - b.y;
            if (dy > 3.5 && dy < 6.5 && std::hypot(o.x - b.x, o.z - b.z) < 2.0) {
                has_upper = true;
                break;
            }
        }
        if (has_upper) stacked.push_back(b);
    }

    std::vector<CrateBarrier> out;
    for (const auto& st : stones) {
        for (const auto& sb : stacked) {
            const double dx = sb.x - st.x;
            const double dz = sb.z - st.z;
            const double dist = std::hypot(dx, dz);
            if (dist > 3.5 && dist < 9.0 && std::abs(sb.y - st.y) < 2.0) {
                const auto axis = (std::abs(dx) > std::abs(dz))
                    ? std::make_pair(std::copysign(1.0, dx), 0.0)
                    : std::make_pair(0.0, std::copysign(1.0, dz));
                out.push_back(CrateBarrier{st, axis});
            }
        }
    }
    return out;
}

} // namespace btk::autoplay
