#include "btk/core/obj.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <set>
#include <sstream>
#include <stdexcept>
#include <unordered_map>

namespace btk::core {

std::string obj_decimal(double value) {
    if (std::abs(value) < 1e-12) {
        return "0";
    }
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.9g", value);
    return std::string(buf);
}

Vec3d obj_unit(Vec3d v, Vec3d fallback) noexcept {
    const double len = v_len(v);
    if (len > 1e-12) {
        return {v.x / len, v.y / len, v.z / len};
    }
    const double fb = v_len(fallback);
    if (fb > 1e-12) {
        return {fallback.x / fb, fallback.y / fb, fallback.z / fb};
    }
    return {0.0, 1.0, 0.0};
}

namespace {

template <typename T>
const T& resolve_obj_ref(const std::vector<T>& table, const std::string& token) {
    const long long idx = std::stoll(token);
    const std::size_t pos = (idx > 0)
        ? static_cast<std::size_t>(idx - 1)
        : static_cast<std::size_t>(static_cast<long long>(table.size()) + idx);
    if (pos >= table.size()) {
        throw std::out_of_range("OBJ index out of range: " + token);
    }
    return table[pos];
}

double round6(double v) noexcept {
    return std::round(v * 1e6) / 1e6;
}

} // namespace

std::vector<Triangle> read_obj_text(std::string_view text) {
    std::vector<Vec3d> vs;
    std::vector<Vec2d> vts;
    std::vector<Vec3d> vns;
    std::vector<Triangle> triangles;
    std::optional<std::string> material;

    std::size_t pos = 0;
    while (pos < text.size()) {
        std::size_t nl = text.find('\n', pos);
        std::string_view line = (nl == std::string_view::npos)
            ? text.substr(pos)
            : text.substr(pos, nl - pos);
        pos = (nl == std::string_view::npos) ? text.size() : nl + 1;
        if (!line.empty() && line.back() == '\r') {
            line.remove_suffix(1);
        }

        std::istringstream iss{std::string(line)};
        std::string head;
        if (!(iss >> head)) continue;

        if (head == "v") {
            double x = 0, y = 0, z = 0;
            if (iss >> x >> y >> z) vs.push_back({x, y, z});
        } else if (head == "vt") {
            double u = 0, v = 0;
            if (iss >> u >> v) vts.push_back({u, v});
        } else if (head == "vn") {
            double x = 0, y = 0, z = 0;
            if (iss >> x >> y >> z) vns.push_back({x, y, z});
        } else if (head == "usemtl") {
            std::string rest;
            std::getline(iss, rest);
            std::size_t a = rest.find_first_not_of(" \t");
            if (a == std::string::npos) {
                material = std::nullopt;
            } else {
                std::size_t b = rest.find_last_not_of(" \t");
                material = rest.substr(a, b - a + 1);
            }
        } else if (head == "f") {
            struct FaceCorner {
                Vec3d p{};
                std::optional<Vec2d> uv;
                std::optional<Vec3d> n;
            };
            std::vector<FaceCorner> corners;
            std::string tok;
            while (iss >> tok) {
                std::size_t s1 = tok.find('/');
                std::size_t s2 = (s1 == std::string::npos) ? std::string::npos : tok.find('/', s1 + 1);
                std::string p_str = (s1 == std::string::npos) ? tok : tok.substr(0, s1);
                std::string uv_str = (s1 == std::string::npos)
                    ? ""
                    : (s2 == std::string::npos ? tok.substr(s1 + 1) : tok.substr(s1 + 1, s2 - s1 - 1));
                std::string n_str = (s2 == std::string::npos) ? "" : tok.substr(s2 + 1);

                FaceCorner fc;
                fc.p = resolve_obj_ref(vs, p_str);
                if (!uv_str.empty()) fc.uv = resolve_obj_ref(vts, uv_str);
                if (!n_str.empty()) fc.n = resolve_obj_ref(vns, n_str);
                corners.push_back(fc);
            }
            for (std::size_t k = 1; k + 1 < corners.size(); ++k) {
                const auto& c0 = corners[0];
                const auto& c1 = corners[k];
                const auto& c2 = corners[k + 1];
                Triangle tri;
                tri.material = material;
                tri.points = {c0.p, c1.p, c2.p};
                if (c0.uv && c1.uv && c2.uv) {
                    tri.uvs = std::array<Vec2d, 3>{*c0.uv, *c1.uv, *c2.uv};
                }
                if (c0.n && c1.n && c2.n) {
                    tri.normals = std::array<Vec3d, 3>{*c0.n, *c1.n, *c2.n};
                }
                triangles.push_back(std::move(tri));
            }
        }
    }
    return triangles;
}

std::vector<Triangle> read_obj(const std::filesystem::path& path) {
    std::ifstream in(path, std::ios::binary | std::ios::ate);
    if (!in) {
        throw std::runtime_error("Cannot open OBJ file: " + path.string());
    }
    const auto sz = in.tellg();
    if (sz < 0) {
        throw std::runtime_error("Cannot determine size of OBJ file: " + path.string());
    }
    std::string buf(static_cast<std::size_t>(sz), '\0');
    in.seekg(0, std::ios::beg);
    if (sz > 0) {
        in.read(buf.data(), sz);
    }
    return read_obj_text(buf);
}

PackedGeometry pack_triangles(const std::vector<Triangle>& triangles) {
    PackedGeometry out;
    const std::size_t n = triangles.size();
    if (n == 0) return out;

    out.positions.resize(n * 9);
    out.normals.resize(n * 9, 0.0f);
    out.uvs.resize(n * 6, 0.0f);
    out.tri_material_id.resize(n, 0);
    out.tri_material_slot.resize(n, 0);

    std::map<std::string, uint32_t> mat_ids;
    Aabb3d box;
    for (std::size_t t = 0; t < n; ++t) {
        const auto& tri = triangles[t];
        for (std::size_t c = 0; c < 3; ++c) {
            const Vec3d p = tri.points[c];
            box.expand(p);
            out.positions[t * 9 + c * 3 + 0] = static_cast<float>(p.x);
            out.positions[t * 9 + c * 3 + 1] = static_cast<float>(p.y);
            out.positions[t * 9 + c * 3 + 2] = static_cast<float>(p.z);
            if (tri.normals.has_value()) {
                const Vec3d nm = (*tri.normals)[c];
                out.normals[t * 9 + c * 3 + 0] = static_cast<float>(nm.x);
                out.normals[t * 9 + c * 3 + 1] = static_cast<float>(nm.y);
                out.normals[t * 9 + c * 3 + 2] = static_cast<float>(nm.z);
            }
            if (tri.uvs.has_value()) {
                const Vec2d uv = (*tri.uvs)[c];
                out.uvs[t * 6 + c * 2 + 0] = static_cast<float>(uv.x);
                out.uvs[t * 6 + c * 2 + 1] = static_cast<float>(uv.y);
            }
        }
        if (tri.material.has_value()) {
            auto [it, inserted] = mat_ids.emplace(*tri.material, static_cast<uint32_t>(mat_ids.size() + 1));
            if (inserted) {
                out.material_names_by_id[it->second] = *tri.material;
            }
            out.tri_material_id[t] = it->second;
        }
    }
    if (box.valid()) {
        out.bbox_min = box.lo;
        out.bbox_max = box.hi;
    }
    return out;
}

void MeshBuilder::add_triangle(
    std::string_view material,
    Vec3d facing,
    const MeshCorner& c0_in,
    const MeshCorner& c1_in,
    const MeshCorner& c2_in) {
    MeshCorner corners[3] = {c0_in, c1_in, c2_in};
    Vec3d ab = v_sub(corners[1].point, corners[0].point);
    Vec3d ac = v_sub(corners[2].point, corners[0].point);
    Vec3d normal = v_cross(ab, ac);
    if (v_dot(normal, facing) < 0.0) {
        std::swap(corners[1], corners[2]);
        normal = v_scale(normal, -1.0);
    }
    Vec3d un = obj_unit(normal, facing);
    Vec3d face_normal{round6(un.x), round6(un.y), round6(un.z)};

    if (!material_.has_value() || *material_ != material) {
        lines_.push_back("usemtl " + std::string(material));
        material_ = std::string(material);
    }

    uint32_t refs[3];
    for (int i = 0; i < 3; ++i) {
        const auto& c = corners[i];
        const Vec3d cn = c.normal.value_or(face_normal);
        CornerKey key{
            "v " + obj_decimal(c.point.x) + " " + obj_decimal(c.point.y) + " " + obj_decimal(c.point.z),
            "vt " + obj_decimal(c.uv.x) + " " + obj_decimal(c.uv.y),
            "vn " + obj_decimal(cn.x) + " " + obj_decimal(cn.y) + " " + obj_decimal(cn.z),
        };
        auto it = corners_.find(key);
        if (it == corners_.end()) {
            lines_.push_back(key.v_line);
            lines_.push_back(key.vt_line);
            lines_.push_back(key.vn_line);
            ++count_;
            it = corners_.emplace(std::move(key), count_).first;
        }
        refs[i] = it->second;
    }
    lines_.push_back(
        "f " + std::to_string(refs[0]) + "/" + std::to_string(refs[0]) + "/" + std::to_string(refs[0]) +
        " " + std::to_string(refs[1]) + "/" + std::to_string(refs[1]) + "/" + std::to_string(refs[1]) +
        " " + std::to_string(refs[2]) + "/" + std::to_string(refs[2]) + "/" + std::to_string(refs[2]));
    ++face_count_;
}

void MeshBuilder::add_quad(
    std::string_view material,
    Vec3d facing,
    const MeshCorner& c0,
    const MeshCorner& c1,
    const MeshCorner& c2,
    const MeshCorner& c3) {
    add_triangle(material, facing, c0, c1, c2);
    add_triangle(material, facing, c0, c2, c3);
}

std::vector<MeshBuilder> MeshBuilder::split(uint32_t max_vertices) const {
    if (count_ <= max_vertices) {
        return {*this};
    }
    if (max_vertices < 3) {
        throw std::invalid_argument("max_vertices must be at least 3");
    }
    std::vector<const CornerKey*> by_idx(count_ + 1, nullptr);
    for (const auto& [k, idx] : corners_) {
        if (idx <= count_) by_idx[idx] = &k;
    }

    std::vector<MeshBuilder> chunks;
    MeshBuilder cur;
    std::optional<std::string> cur_mat;
    for (const auto& line : lines_) {
        if (line.starts_with("usemtl ")) {
            cur_mat = line.substr(7);
            continue;
        }
        if (!line.starts_with("f ")) continue;
        std::istringstream iss(line.substr(2));
        std::vector<const CornerKey*> keys;
        std::string tok;
        while (iss >> tok) {
            auto slash = tok.find('/');
            uint32_t r = static_cast<uint32_t>(std::stoul(tok.substr(0, slash)));
            if (r < by_idx.size() && by_idx[r] != nullptr) {
                keys.push_back(by_idx[r]);
            }
        }
        if (keys.empty()) continue;
        uint32_t new_verts = 0;
        for (const auto* k : keys) {
            if (k && cur.corners_.find(*k) == cur.corners_.end()) ++new_verts;
        }
        if (cur.face_count_ > 0 && cur.count_ + new_verts > max_vertices) {
            chunks.push_back(std::move(cur));
            cur = MeshBuilder();
        }
        if (cur_mat.has_value() && cur.material_ != cur_mat) {
            cur.lines_.push_back("usemtl " + *cur_mat);
            cur.material_ = cur_mat;
        }
        std::string fline = "f";
        for (const auto* k : keys) {
            auto it = cur.corners_.find(*k);
            if (it == cur.corners_.end()) {
                cur.lines_.push_back(k->v_line);
                cur.lines_.push_back(k->vt_line);
                cur.lines_.push_back(k->vn_line);
                ++cur.count_;
                it = cur.corners_.emplace(*k, cur.count_).first;
            }
            const std::string rs = std::to_string(it->second);
            fline += " " + rs + "/" + rs + "/" + rs;
        }
        cur.lines_.push_back(std::move(fline));
        ++cur.face_count_;
    }
    if (cur.face_count_ > 0 || chunks.empty()) {
        chunks.push_back(std::move(cur));
    }
    return chunks;
}

MeshBuilder MeshBuilder::smooth_normals(double min_cos_angle) const {
    auto faces = extract_faces(*this);
    if (faces.empty()) {
        return {};
    }

    struct FaceGeom {
        Vec3d unit_normal{};
        std::array<double, 3> corner_angles{};
        bool valid = false;
    };

    struct Incident {
        std::size_t face_idx = 0;
        std::size_t corner_idx = 0;
    };

    std::vector<FaceGeom> geom(faces.size());
    std::unordered_map<std::string, std::vector<Incident>> by_vertex;
    by_vertex.reserve(corners_.size());

    for (std::size_t fi = 0; fi < faces.size(); ++fi) {
        const auto& pts = faces[fi].points;
        if (pts.size() < 3) continue;
        const Vec3d area_n = v_cross(v_sub(pts[1], pts[0]), v_sub(pts[2], pts[0]));
        const double len = v_len(area_n);
        if (len <= 1e-12) continue;
        FaceGeom fg;
        fg.unit_normal = v_scale(area_n, 1.0 / len);
        fg.valid = true;
        for (std::size_t ci = 0; ci < 3; ++ci) {
            const Vec3d e1 = obj_unit(v_sub(pts[(ci + 1) % 3], pts[ci]), {1.0, 0.0, 0.0});
            const Vec3d e2 = obj_unit(v_sub(pts[(ci + 2) % 3], pts[ci]), {0.0, 1.0, 0.0});
            fg.corner_angles[ci] = std::acos(std::clamp(v_dot(e1, e2), -1.0, 1.0));
        }
        geom[fi] = fg;
        for (std::size_t ci = 0; ci < faces[fi].keys.size(); ++ci) {
            by_vertex[faces[fi].keys[ci].v_line].push_back(Incident{fi, std::min<std::size_t>(ci, 2)});
        }
    }

    for (std::size_t fi = 0; fi < faces.size(); ++fi) {
        if (!geom[fi].valid) continue;
        const Vec3d& fn = geom[fi].unit_normal;
        for (auto& key : faces[fi].keys) {
            auto it = by_vertex.find(key.v_line);
            if (it == by_vertex.end()) continue;
            Vec3d acc{0.0, 0.0, 0.0};
            for (const auto& inc : it->second) {
                const auto& og = geom[inc.face_idx];
                if (v_dot(og.unit_normal, fn) >= min_cos_angle) {
                    const double w = std::max(og.corner_angles[inc.corner_idx], 1e-6);
                    acc = v_add(acc, v_scale(og.unit_normal, w));
                }
            }
            const Vec3d un = obj_unit(acc, fn);
            const Vec3d rn{round6(un.x), round6(un.y), round6(un.z)};
            key.vn_line = "vn " + obj_decimal(rn.x) + " " + obj_decimal(rn.y) + " " + obj_decimal(rn.z);
        }
    }

    MeshBuilder result;
    append_faces(result, faces);
    return result;
}

std::string MeshBuilder::to_obj_text() const {
    std::string out;
    std::size_t total = 0;
    for (const auto& l : lines_) total += l.size() + 1;
    out.reserve(total);
    for (const auto& l : lines_) {
        out.append(l);
        out.push_back('\n');
    }
    return out;
}

void MeshBuilder::write_obj(const std::filesystem::path& path) const {
    std::ofstream out(path, std::ios::binary);
    if (!out) {
        throw std::runtime_error("Cannot write OBJ file: " + path.string());
    }
    const std::string text = to_obj_text();
    out.write(text.data(), static_cast<std::streamsize>(text.size()));
}

std::optional<Box> mesh_bbox(const MeshBuilder& mesh) {
    if (mesh.corners_.empty()) return std::nullopt;
    double x0 = std::numeric_limits<double>::infinity();
    double x1 = -std::numeric_limits<double>::infinity();
    double y0 = std::numeric_limits<double>::infinity();
    double y1 = -std::numeric_limits<double>::infinity();
    double z0 = std::numeric_limits<double>::infinity();
    double z1 = -std::numeric_limits<double>::infinity();
    for (const auto& [key, _] : mesh.corners_) {
        std::istringstream iss(key.v_line);
        std::string tag;
        double x = 0.0, y = 0.0, z = 0.0;
        if (iss >> tag >> x >> y >> z) {
            x0 = std::min(x0, x);
            x1 = std::max(x1, x);
            y0 = std::min(y0, y);
            y1 = std::max(y1, y);
            z0 = std::min(z0, z);
            z1 = std::max(z1, z);
        }
    }
    if (x0 > x1) return std::nullopt;
    return Box{x0, x1, y0, y1, z0, z1};
}

std::vector<FaceRecord> extract_faces(const MeshBuilder& mesh) {
    std::vector<const MeshBuilder::CornerKey*> by_idx(mesh.count_ + 1, nullptr);
    for (const auto& [k, idx] : mesh.corners_) {
        if (idx <= mesh.count_) by_idx[idx] = &k;
    }
    std::vector<FaceRecord> faces;
    std::optional<std::string> cur_mat;
    for (const auto& line : mesh.lines_) {
        if (line.starts_with("usemtl ")) {
            cur_mat = line.substr(7);
        } else if (line.starts_with("f ")) {
            std::istringstream iss(line.substr(2));
            std::vector<MeshBuilder::CornerKey> keys;
            std::vector<Vec3d> pts;
            std::string tok;
            while (iss >> tok) {
                auto slash = tok.find('/');
                uint32_t r = static_cast<uint32_t>(std::stoul(tok.substr(0, slash)));
                if (r < by_idx.size() && by_idx[r] != nullptr) {
                    const auto* k = by_idx[r];
                    keys.push_back(*k);
                    std::istringstream viss(k->v_line);
                    std::string tag;
                    double x = 0.0, y = 0.0, z = 0.0;
                    viss >> tag >> x >> y >> z;
                    pts.push_back({x, y, z});
                }
            }
            if (keys.size() >= 3) {
                faces.push_back(FaceRecord{cur_mat, std::move(keys), std::move(pts)});
            }
        }
    }
    return faces;
}

void append_faces(MeshBuilder& dst, const std::vector<FaceRecord>& faces) {
    for (const auto& face : faces) {
        if (face.material.has_value() && face.material != dst.material_) {
            dst.lines_.push_back("usemtl " + *face.material);
            dst.material_ = face.material;
        }
        std::string fline = "f";
        for (const auto& key : face.keys) {
            auto it = dst.corners_.find(key);
            if (it == dst.corners_.end()) {
                dst.lines_.push_back(key.v_line);
                dst.lines_.push_back(key.vt_line);
                dst.lines_.push_back(key.vn_line);
                ++dst.count_;
                it = dst.corners_.emplace(key, dst.count_).first;
            }
            const std::string rs = std::to_string(it->second);
            fline += " " + rs + "/" + rs + "/" + rs;
        }
        dst.lines_.push_back(std::move(fline));
        ++dst.face_count_;
    }
}

std::vector<PackedTaggedMesh> pack_tagged_meshes(
    const std::vector<TaggedMesh>& items,
    uint32_t max_vertices) {
    std::vector<PackedTaggedMesh> chunks;
    MeshBuilder cur_mesh;
    std::set<std::string> cur_owners;
    for (const auto& item : items) {
        const auto& sub = item.mesh;
        if (sub.face_count() == 0 || sub.vertex_count() == 0) continue;
        if (sub.vertex_count() > max_vertices) {
            if (cur_mesh.face_count() > 0) {
                chunks.push_back({std::move(cur_mesh), std::vector<std::string>(cur_owners.begin(), cur_owners.end())});
                cur_mesh = MeshBuilder();
                cur_owners.clear();
            }
            std::set<std::string> sorted_set(item.owner_ids.begin(), item.owner_ids.end());
            std::vector<std::string> sorted_ids(sorted_set.begin(), sorted_set.end());
            for (auto& part : sub.split(max_vertices)) {
                chunks.push_back({std::move(part), sorted_ids});
            }
            continue;
        }
        if (cur_mesh.face_count() > 0 && cur_mesh.vertex_count() + sub.vertex_count() > max_vertices) {
            chunks.push_back({std::move(cur_mesh), std::vector<std::string>(cur_owners.begin(), cur_owners.end())});
            cur_mesh = MeshBuilder();
            cur_owners.clear();
        }
        append_faces(cur_mesh, extract_faces(sub));
        cur_owners.insert(item.owner_ids.begin(), item.owner_ids.end());
    }
    if (cur_mesh.face_count() > 0) {
        chunks.push_back({std::move(cur_mesh), std::vector<std::string>(cur_owners.begin(), cur_owners.end())});
    }
    return chunks;
}

bool box_intersects(const Box& a, const Box& b, double eps) noexcept {
    return (std::min(a[1], b[1]) - std::max(a[0], b[0]) > eps) &&
           (std::min(a[3], b[3]) - std::max(a[2], b[2]) > eps) &&
           (std::min(a[5], b[5]) - std::max(a[4], b[4]) > eps);
}

Box inset_box(const Box& box, double eps) noexcept {
    Box out = box;
    for (int k : {0, 2, 4}) {
        const double lo = box[static_cast<std::size_t>(k)];
        const double hi = box[static_cast<std::size_t>(k + 1)];
        if (hi - lo > 2.0 * eps) {
            out[static_cast<std::size_t>(k)] = lo + eps;
            out[static_cast<std::size_t>(k + 1)] = hi - eps;
        }
    }
    return out;
}

std::vector<Box> subtract_box(const Box& box, const Box& keep) {
    const Box overlap{
        std::max(box[0], keep[0]), std::min(box[1], keep[1]),
        std::max(box[2], keep[2]), std::min(box[3], keep[3]),
        std::max(box[4], keep[4]), std::min(box[5], keep[5]),
    };
    if (overlap[0] >= overlap[1] || overlap[2] >= overlap[3] || overlap[4] >= overlap[5]) {
        return {box};
    }
    std::vector<Box> result;
    Box core = box;
    for (int k : {0, 2, 4}) {
        const auto k0 = static_cast<std::size_t>(k);
        const auto k1 = static_cast<std::size_t>(k + 1);
        if (core[k0] < overlap[k0]) {
            Box slab = core;
            slab[k1] = overlap[k0];
            result.push_back(slab);
        }
        if (overlap[k1] < core[k1]) {
            Box slab = core;
            slab[k0] = overlap[k1];
            result.push_back(slab);
        }
        core[k0] = overlap[k0];
        core[k1] = overlap[k1];
    }
    return result;
}

void write_boxes(const std::filesystem::path& path, const std::vector<Box>& boxes) {
    static constexpr int kFaces[6][4] = {
        {3, 4, 8, 7}, {1, 5, 6, 2}, {1, 2, 4, 3},
        {5, 7, 8, 6}, {1, 3, 7, 5}, {2, 6, 8, 4},
    };
    std::string out;
    for (std::size_t k = 0; k < boxes.size(); ++k) {
        const auto& b = boxes[k];
        for (int ix = 0; ix < 2; ++ix) {
            for (int iy = 0; iy < 2; ++iy) {
                for (int iz = 0; iz < 2; ++iz) {
                    out += "v " + obj_decimal(b[ix]) + " " + obj_decimal(b[2 + iy]) + " " + obj_decimal(b[4 + iz]) + "\n";
                }
            }
        }
        for (const auto& f : kFaces) {
            out += "f " + std::to_string(8 * k + static_cast<std::size_t>(f[0])) +
                   " " + std::to_string(8 * k + static_cast<std::size_t>(f[1])) +
                   " " + std::to_string(8 * k + static_cast<std::size_t>(f[2])) +
                   " " + std::to_string(8 * k + static_cast<std::size_t>(f[3])) + "\n";
        }
    }
    if (out.empty()) out = "\n";
    std::ofstream ofs(path, std::ios::binary | std::ios::trunc);
    if (!ofs) throw std::runtime_error("Cannot write boxes OBJ file: " + path.string());
    ofs.write(out.data(), static_cast<std::streamsize>(out.size()));
}

void write_box(const std::filesystem::path& path, const Box& box) {
    write_boxes(path, {box});
}

bool drop_derivable_normals(const std::filesystem::path& path, double tolerance) {
    std::string raw;
    {
        std::ifstream in(path, std::ios::binary | std::ios::ate);
        if (!in) throw std::runtime_error("Cannot open OBJ file: " + path.string());
        const auto sz = in.tellg();
        if (sz < 0) throw std::runtime_error("Cannot determine size of OBJ file: " + path.string());
        raw.assign(static_cast<std::size_t>(sz), '\0');
        in.seekg(0, std::ios::beg);
        if (sz > 0) in.read(raw.data(), sz);
    }

    std::vector<std::string> lines;
    {
        std::size_t pos = 0;
        while (pos < raw.size()) {
            std::size_t nl = raw.find('\n', pos);
            std::string line = (nl == std::string::npos) ? raw.substr(pos) : raw.substr(pos, nl - pos);
            if (!line.empty() && line.back() == '\r') line.pop_back();
            lines.push_back(std::move(line));
            if (nl == std::string::npos) break;
            pos = nl + 1;
        }
    }

    std::vector<Vec3d> points;
    std::vector<std::array<float, 3>> stored;
    std::vector<std::size_t> corners;

    auto parse_pos_int = [](const std::string& s, std::size_t& out_idx) -> bool {
        if (s.empty()) return false;
        for (unsigned char ch : s) {
            if (ch < '0' || ch > '9') return false;
        }
        try {
            const long long v = std::stoll(s);
            if (v <= 0) return false;
            out_idx = static_cast<std::size_t>(v - 1);
            return true;
        } catch (...) {
            return false;
        }
    };

    for (const auto& line : lines) {
        std::istringstream iss(line);
        std::vector<std::string> t;
        std::string tok;
        while (iss >> tok) t.push_back(std::move(tok));
        if (t.empty()) continue;

        if (t[0] == "v") {
            if (t.size() < 4) return false;
            try {
                points.push_back({std::stod(t[1]), std::stod(t[2]), std::stod(t[3])});
            } catch (...) {
                return false;
            }
        } else if (t[0] == "vn") {
            if (t.size() < 4) return false;
            try {
                stored.push_back({
                    static_cast<float>(std::stod(t[1])),
                    static_cast<float>(std::stod(t[2])),
                    static_cast<float>(std::stod(t[3])),
                });
            } catch (...) {
                return false;
            }
        } else if (t[0] == "f") {
            if (t.size() != 4) return false;
            for (std::size_t wi = 1; wi <= 3; ++wi) {
                const std::string& word = t[wi];
                const std::size_t s1 = word.find('/');
                if (s1 == std::string::npos) return false;
                const std::size_t s2 = word.find('/', s1 + 1);
                if (s2 == std::string::npos || word.find('/', s2 + 1) != std::string::npos) return false;
                const std::string p0 = word.substr(0, s1);
                const std::string p1 = word.substr(s1 + 1, s2 - s1 - 1);
                const std::string p2 = word.substr(s2 + 1);
                if (p0 != p2 || (!p1.empty() && p1 != p0)) return false;
                std::size_t idx = 0;
                if (!parse_pos_int(p0, idx)) return false;
                corners.push_back(idx);
            }
        } else if (t[0] == "l" || t[0] == "p") {
            return false;
        }
    }

    if (corners.empty() || stored.empty() || stored.size() != points.size()) {
        return false;
    }
    for (std::size_t c : corners) {
        if (c >= points.size()) return false;
    }

    bool any_nonzero = false;
    for (const auto& n : stored) {
        for (float c : n) {
            if (!std::isfinite(c)) return false;
            if (c != 0.0f) any_nonzero = true;
        }
    }
    if (!any_nonzero) return false; // all-zero normals are kept on purpose

    // BuildNormals emulation: float32 -> float64 corners, unit face normals in double -> float32,
    // sum per vertex in float32, normalize in double -> float32.
    std::vector<Vec3d> p32(points.size());
    for (std::size_t i = 0; i < points.size(); ++i) {
        p32[i] = {
            static_cast<double>(static_cast<float>(points[i].x)),
            static_cast<double>(static_cast<float>(points[i].y)),
            static_cast<double>(static_cast<float>(points[i].z)),
        };
    }

    std::vector<std::array<float, 3>> summed(points.size(), {0.0f, 0.0f, 0.0f});
    for (std::size_t t = 0; t + 2 < corners.size(); t += 3) {
        const std::size_t i0 = corners[t];
        const std::size_t i1 = corners[t + 1];
        const std::size_t i2 = corners[t + 2];
        const Vec3d face = v_cross(v_sub(p32[i1], p32[i0]), v_sub(p32[i2], p32[i0]));
        const double len = v_len(face);
        if (std::isfinite(len) && len > 0.0) {
            const float fx = static_cast<float>(face.x / len);
            const float fy = static_cast<float>(face.y / len);
            const float fz = static_cast<float>(face.z / len);
            for (std::size_t vi : {i0, i1, i2}) {
                summed[vi][0] += fx;
                summed[vi][1] += fy;
                summed[vi][2] += fz;
            }
        }
    }

    for (std::size_t i = 0; i < points.size(); ++i) {
        const Vec3d tot{
            static_cast<double>(summed[i][0]),
            static_cast<double>(summed[i][1]),
            static_cast<double>(summed[i][2]),
        };
        const double sz = v_len(tot);
        std::array<float, 3> rebuilt{0.0f, 0.0f, 0.0f};
        if (std::isfinite(sz) && sz > 0.0) {
            rebuilt = {
                static_cast<float>(tot.x / sz),
                static_cast<float>(tot.y / sz),
                static_cast<float>(tot.z / sz),
            };
        }
        for (int c = 0; c < 3; ++c) {
            const double diff = std::abs(static_cast<double>(stored[i][c]) - static_cast<double>(rebuilt[c]));
            if (!std::isfinite(diff) || diff > tolerance) return false;
        }
    }

    std::string out;
    out.reserve(raw.size());
    for (const auto& line : lines) {
        if (line.starts_with("vn ")) continue;
        if (line.starts_with("f ")) {
            out += "f";
            std::istringstream iss(line.substr(2));
            std::string word;
            while (iss >> word) {
                const std::size_t s1 = word.find('/');
                const std::size_t s2 = word.find('/', s1 + 1);
                const std::string p0 = word.substr(0, s1);
                const std::string p1 = word.substr(s1 + 1, s2 - s1 - 1);
                out += " " + p0;
                if (!p1.empty()) out += "/" + p1;
            }
            out.push_back('\n');
        } else {
            out += line;
            out.push_back('\n');
        }
    }
    std::ofstream ofs(path, std::ios::binary | std::ios::trunc);
    if (!ofs) throw std::runtime_error("Cannot rewrite OBJ file: " + path.string());
    ofs.write(out.data(), static_cast<std::streamsize>(out.size()));
    return true;
}

} // namespace btk::core
