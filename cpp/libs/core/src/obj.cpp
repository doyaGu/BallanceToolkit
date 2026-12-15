#include "btk/core/obj.hpp"

#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <stdexcept>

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

} // namespace btk::core
