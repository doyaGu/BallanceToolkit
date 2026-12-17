#include "btk/core/gltf.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <stdexcept>

namespace btk::core {

namespace {

constexpr double kPi = 3.14159265358979323846;

struct Mat4 {
    double m[16]{
        1, 0, 0, 0,
        0, 1, 0, 0,
        0, 0, 1, 0,
        0, 0, 0, 1,
    }; // row-major
};

Mat4 mat_mul(const Mat4& a, const Mat4& b) noexcept {
    Mat4 r{};
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            double s = 0.0;
            for (int k = 0; k < 4; ++k) s += a.m[i * 4 + k] * b.m[k * 4 + j];
            r.m[i * 4 + j] = s;
        }
    }
    return r;
}

Vec3d mat_apply_point(const Mat4& m, Vec3d p) noexcept {
    return {
        m.m[0] * p.x + m.m[1] * p.y + m.m[2] * p.z + m.m[3],
        m.m[4] * p.x + m.m[5] * p.y + m.m[6] * p.z + m.m[7],
        m.m[8] * p.x + m.m[9] * p.y + m.m[10] * p.z + m.m[11],
    };
}

Vec3d mat_apply_dir(const Mat4& m, Vec3d v) noexcept {
    return {
        m.m[0] * v.x + m.m[1] * v.y + m.m[2] * v.z,
        m.m[4] * v.x + m.m[5] * v.y + m.m[6] * v.z,
        m.m[8] * v.x + m.m[9] * v.y + m.m[10] * v.z,
    };
}

double mat_det3(const Mat4& m) noexcept {
    return m.m[0] * (m.m[5] * m.m[10] - m.m[6] * m.m[9]) -
           m.m[1] * (m.m[4] * m.m[10] - m.m[6] * m.m[8]) +
           m.m[2] * (m.m[4] * m.m[9] - m.m[5] * m.m[8]);
}

Vec3d mat_apply_normal(const Mat4& m, Vec3d n, double det) noexcept {
    if (std::abs(det) <= 1e-12) return mat_apply_dir(m, n);
    // Cofactor matrix (transpose of inverse * det)
    const double c00 = m.m[5] * m.m[10] - m.m[6] * m.m[9];
    const double c01 = -(m.m[4] * m.m[10] - m.m[6] * m.m[8]);
    const double c02 = m.m[4] * m.m[9] - m.m[5] * m.m[8];
    const double c10 = -(m.m[1] * m.m[10] - m.m[2] * m.m[9]);
    const double c11 = m.m[0] * m.m[10] - m.m[2] * m.m[8];
    const double c12 = -(m.m[0] * m.m[9] - m.m[1] * m.m[8]);
    const double c20 = m.m[1] * m.m[6] - m.m[2] * m.m[5];
    const double c21 = -(m.m[0] * m.m[6] - m.m[2] * m.m[4]);
    const double c22 = m.m[0] * m.m[5] - m.m[1] * m.m[4];
    const double inv = 1.0 / det;
    Vec3d r{
        (c00 * n.x + c01 * n.y + c02 * n.z) * inv,
        (c10 * n.x + c11 * n.y + c12 * n.z) * inv,
        (c20 * n.x + c21 * n.y + c22 * n.z) * inv,
    };
    const double len = std::sqrt(r.x * r.x + r.y * r.y + r.z * r.z);
    if (len <= 1e-12) return {0.0, 1.0, 0.0};
    return {r.x / len, r.y / len, r.z / len};
}

Mat4 node_local_matrix(yyjson_val* node) {
    Mat4 out{};
    if (yyjson_val* mat = yyjson_obj_get(node, "matrix"); mat && yyjson_is_arr(mat) && yyjson_arr_size(mat) == 16) {
        // glTF column-major -> row-major
        for (int c = 0; c < 4; ++c) {
            for (int r = 0; r < 4; ++r) {
                out.m[r * 4 + c] = yyjson_get_num(yyjson_arr_get(mat, static_cast<std::size_t>(c * 4 + r)));
            }
        }
        return out;
    }
    double tx = 0, ty = 0, tz = 0;
    if (yyjson_val* tv = yyjson_obj_get(node, "translation"); tv && yyjson_is_arr(tv) && yyjson_arr_size(tv) == 3) {
        tx = yyjson_get_num(yyjson_arr_get(tv, 0));
        ty = yyjson_get_num(yyjson_arr_get(tv, 1));
        tz = yyjson_get_num(yyjson_arr_get(tv, 2));
    }
    double qx = 0, qy = 0, qz = 0, qw = 1;
    if (yyjson_val* rv = yyjson_obj_get(node, "rotation"); rv && yyjson_is_arr(rv) && yyjson_arr_size(rv) == 4) {
        qx = yyjson_get_num(yyjson_arr_get(rv, 0));
        qy = yyjson_get_num(yyjson_arr_get(rv, 1));
        qz = yyjson_get_num(yyjson_arr_get(rv, 2));
        qw = yyjson_get_num(yyjson_arr_get(rv, 3));
    }
    double sx = 1, sy = 1, sz = 1;
    if (yyjson_val* sv = yyjson_obj_get(node, "scale"); sv && yyjson_is_arr(sv) && yyjson_arr_size(sv) == 3) {
        sx = yyjson_get_num(yyjson_arr_get(sv, 0));
        sy = yyjson_get_num(yyjson_arr_get(sv, 1));
        sz = yyjson_get_num(yyjson_arr_get(sv, 2));
    }
    const double xx = qx * qx, yy = qy * qy, zz = qz * qz;
    const double xy = qx * qy, xz = qx * qz, yz = qy * qz;
    const double wx = qw * qx, wy = qw * qy, wz = qw * qz;
    out.m[0] = (1.0 - 2.0 * (yy + zz)) * sx;
    out.m[1] = 2.0 * (xy - wz) * sy;
    out.m[2] = 2.0 * (xz + wy) * sz;
    out.m[3] = tx;
    out.m[4] = 2.0 * (xy + wz) * sx;
    out.m[5] = (1.0 - 2.0 * (xx + zz)) * sy;
    out.m[6] = 2.0 * (yz - wx) * sz;
    out.m[7] = ty;
    out.m[8] = 2.0 * (xz - wy) * sx;
    out.m[9] = 2.0 * (yz + wx) * sy;
    out.m[10] = (1.0 - 2.0 * (xx + yy)) * sz;
    out.m[11] = tz;
    return out;
}

std::vector<uint8_t> decode_base64(std::string_view in) {
    static const int8_t kDec[256] = {
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,62,-1,-1,-1,63,
        52,53,54,55,56,57,58,59,60,61,-1,-1,-1,-1,-1,-1,
        -1, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9,10,11,12,13,14,
        15,16,17,18,19,20,21,22,23,24,25,-1,-1,-1,-1,-1,
        -1,26,27,28,29,30,31,32,33,34,35,36,37,38,39,40,
        41,42,43,44,45,46,47,48,49,50,51,-1,-1,-1,-1,-1,
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
    };
    std::vector<uint8_t> out;
    out.reserve((in.size() * 3) / 4);
    uint32_t val = 0;
    int valb = -8;
    for (unsigned char c : in) {
        if (c == '=') break;
        const int8_t d = kDec[c];
        if (d < 0) continue;
        val = (val << 6) | static_cast<uint32_t>(d);
        valb += 6;
        if (valb >= 0) {
            out.push_back(static_cast<uint8_t>((val >> valb) & 0xFF));
            valb -= 8;
        }
    }
    return out;
}

std::vector<uint8_t> read_file_bytes(const std::filesystem::path& p) {
    std::ifstream in(p, std::ios::binary | std::ios::ate);
    if (!in) throw std::runtime_error("cannot read file: " + p.string());
    const auto sz = static_cast<std::size_t>(in.tellg());
    std::vector<uint8_t> buf(sz);
    in.seekg(0, std::ios::beg);
    if (sz > 0) in.read(reinterpret_cast<char*>(buf.data()), static_cast<std::streamsize>(sz));
    return buf;
}

int component_size(int comp_type) {
    switch (comp_type) {
        case 5120: case 5121: return 1;
        case 5122: case 5123: return 2;
        case 5125: case 5126: return 4;
        default: throw std::invalid_argument("unsupported glTF componentType: " + std::to_string(comp_type));
    }
}

int type_components(std::string_view t) {
    if (t == "SCALAR") return 1;
    if (t == "VEC2") return 2;
    if (t == "VEC3") return 3;
    if (t == "VEC4") return 4;
    if (t == "MAT4") return 16;
    throw std::invalid_argument("unsupported glTF accessor type: " + std::string(t));
}

double read_component(const uint8_t* ptr, int comp_type, bool normalized) {
    switch (comp_type) {
        case 5120: {
            int8_t v = 0; std::memcpy(&v, ptr, 1);
            return normalized ? std::max(-1.0, static_cast<double>(v) / 127.0) : static_cast<double>(v);
        }
        case 5121: {
            uint8_t v = *ptr;
            return normalized ? static_cast<double>(v) / 255.0 : static_cast<double>(v);
        }
        case 5122: {
            int16_t v = 0; std::memcpy(&v, ptr, 2);
            return normalized ? std::max(-1.0, static_cast<double>(v) / 32767.0) : static_cast<double>(v);
        }
        case 5123: {
            uint16_t v = 0; std::memcpy(&v, ptr, 2);
            return normalized ? static_cast<double>(v) / 65535.0 : static_cast<double>(v);
        }
        case 5125: {
            uint32_t v = 0; std::memcpy(&v, ptr, 4);
            return normalized ? static_cast<double>(v) / 4294967295.0 : static_cast<double>(v);
        }
        case 5126: {
            float v = 0.0f; std::memcpy(&v, ptr, 4);
            return static_cast<double>(v);
        }
        default:
            return 0.0;
    }
}

std::vector<double> read_accessor(
    yyjson_val* root,
    int acc_idx,
    const std::vector<std::vector<uint8_t>>& buffers,
    int& out_comps) {
    yyjson_val* accs = yyjson_obj_get(root, "accessors");
    yyjson_val* bvs = yyjson_obj_get(root, "bufferViews");
    yyjson_val* acc = yyjson_arr_get(accs, static_cast<std::size_t>(acc_idx));
    if (!acc) throw std::invalid_argument("glTF accessor index out of range");
    const int count = static_cast<int>(json_int(acc, "count").value_or(0));
    const int comp_type = static_cast<int>(json_int(acc, "componentType").value_or(5126));
    const bool normalized = json_bool(acc, "normalized").value_or(false);
    out_comps = type_components(json_str(acc, "type").value_or("SCALAR"));
    const int csz = component_size(comp_type);

    std::vector<double> out(static_cast<std::size_t>(count) * out_comps, 0.0);
    if (auto bv_idx = json_int(acc, "bufferView"); bv_idx.has_value()) {
        yyjson_val* bv = yyjson_arr_get(bvs, static_cast<std::size_t>(*bv_idx));
        const std::size_t buf_idx = static_cast<std::size_t>(json_int(bv, "buffer").value_or(0));
        if (buf_idx >= buffers.size()) throw std::invalid_argument("glTF buffer index out of range");
        const auto& buf = buffers[buf_idx];
        const std::size_t bv_off = static_cast<std::size_t>(json_int(bv, "byteOffset").value_or(0));
        const std::size_t acc_off = static_cast<std::size_t>(json_int(acc, "byteOffset").value_or(0));
        const std::size_t stride = static_cast<std::size_t>(
            json_int(bv, "byteStride").value_or(static_cast<int64_t>(csz * out_comps)));
        const std::size_t base = bv_off + acc_off;
        for (int i = 0; i < count; ++i) {
            const std::size_t off = base + static_cast<std::size_t>(i) * stride;
            if (off + static_cast<std::size_t>(csz * out_comps) > buf.size()) {
                throw std::invalid_argument("glTF accessor exceeds buffer bounds");
            }
            for (int c = 0; c < out_comps; ++c) {
                out[static_cast<std::size_t>(i) * out_comps + c] =
                    read_component(buf.data() + off + static_cast<std::size_t>(c * csz), comp_type, normalized);
            }
        }
    }
    return out;
}

Vec3d flip_z(Vec3d p) noexcept { return {p.x, p.y, -p.z}; }

} // namespace

Vec3d transform_point_vt(Vec3d p, double scale, double turn_deg, Vec3d prop_pos) noexcept {
    const double sx = p.x * scale;
    const double sy = p.y * scale;
    const double sz = p.z * scale;
    const double rad = turn_deg * (kPi / 180.0);
    const double c = std::cos(rad), s = std::sin(rad);
    return {
        sx * c + sz * s + prop_pos.x,
        sy + prop_pos.y,
        -sx * s + sz * c + prop_pos.z,
    };
}

Vec3d transform_dir_vt(Vec3d d, double turn_deg) noexcept {
    const double rad = turn_deg * (kPi / 180.0);
    const double c = std::cos(rad), s = std::sin(rad);
    return {d.x * c + d.z * s, d.y, -d.x * s + d.z * c};
}

GltfAsset load_gltf_asset(const std::filesystem::path& path) {
    const auto bytes = read_file_bytes(path);
    std::string json_text;
    std::vector<uint8_t> glb_bin;

    if (bytes.size() >= 12 && std::memcmp(bytes.data(), "glTF", 4) == 0) {
        uint32_t ver = 0, total = 0;
        std::memcpy(&ver, bytes.data() + 4, 4);
        std::memcpy(&total, bytes.data() + 8, 4);
        if (ver != 2 || total > bytes.size()) {
            throw std::invalid_argument("invalid GLB header in " + path.string());
        }
        std::size_t off = 12;
        while (off + 8 <= total) {
            uint32_t clen = 0, ctype = 0;
            std::memcpy(&clen, bytes.data() + off, 4);
            std::memcpy(&ctype, bytes.data() + off + 4, 4);
            off += 8;
            if (off + clen > total) break;
            if (ctype == 0x4E4F534Au) { // JSON
                json_text.assign(reinterpret_cast<const char*>(bytes.data() + off), clen);
            } else if (ctype == 0x004E4942u) { // BIN
                glb_bin.assign(bytes.begin() + static_cast<std::ptrdiff_t>(off),
                               bytes.begin() + static_cast<std::ptrdiff_t>(off + clen));
            }
            off += clen;
        }
    } else {
        json_text.assign(reinterpret_cast<const char*>(bytes.data()), bytes.size());
    }

    auto jdoc = JsonDoc::parse(json_text);
    yyjson_val* root = jdoc.root();
    if (!root || !yyjson_is_obj(root)) {
        throw std::invalid_argument("glTF JSON root must be an object");
    }

    // Load buffers
    std::vector<std::vector<uint8_t>> buffers;
    if (yyjson_val* jbufs = yyjson_obj_get(root, "buffers"); jbufs && yyjson_is_arr(jbufs)) {
        std::size_t i = 0, m = 0;
        yyjson_val* bv = nullptr;
        yyjson_arr_foreach(jbufs, i, m, bv) {
            auto uri = json_str(bv, "uri");
            if (!uri.has_value()) {
                if (i == 0 && !glb_bin.empty()) buffers.push_back(glb_bin);
                else buffers.emplace_back();
            } else if (uri->rfind("data:", 0) == 0) {
                auto comma = uri->find(',');
                if (comma != std::string_view::npos) {
                    buffers.push_back(decode_base64(uri->substr(comma + 1)));
                } else {
                    buffers.emplace_back();
                }
            } else {
                buffers.push_back(read_file_bytes(path.parent_path() / std::string(*uri)));
            }
        }
    }

    GltfAsset asset;
    asset.source_path = path;

    // Materials
    yyjson_val* textures = yyjson_obj_get(root, "textures");
    yyjson_val* images = yyjson_obj_get(root, "images");
    yyjson_val* bvs = yyjson_obj_get(root, "bufferViews");
    if (yyjson_val* mats = yyjson_obj_get(root, "materials"); mats && yyjson_is_arr(mats)) {
        std::size_t i = 0, m = 0;
        yyjson_val* mv = nullptr;
        yyjson_arr_foreach(mats, i, m, mv) {
            GltfMaterialInfo mi;
            mi.name = std::string(json_str(mv, "name").value_or("Material_" + std::to_string(i)));
            mi.double_sided = json_bool(mv, "doubleSided").value_or(false);
            mi.alpha_mode = std::string(json_str(mv, "alphaMode").value_or("OPAQUE"));
            mi.alpha_cutoff = json_num(mv, "alphaCutoff").value_or(0.5);
            if (yyjson_val* em = yyjson_obj_get(mv, "emissiveFactor"); em && yyjson_is_arr(em) && yyjson_arr_size(em) >= 3) {
                mi.emissive = {yyjson_get_num(yyjson_arr_get(em, 0)),
                               yyjson_get_num(yyjson_arr_get(em, 1)),
                               yyjson_get_num(yyjson_arr_get(em, 2))};
            }
            if (yyjson_val* pbr = yyjson_obj_get(mv, "pbrMetallicRoughness"); pbr && yyjson_is_obj(pbr)) {
                if (yyjson_val* bc = yyjson_obj_get(pbr, "baseColorFactor"); bc && yyjson_is_arr(bc) && yyjson_arr_size(bc) >= 4) {
                    for (int k = 0; k < 4; ++k) mi.base_color[k] = yyjson_get_num(yyjson_arr_get(bc, k));
                }
                if (yyjson_val* bt = yyjson_obj_get(pbr, "baseColorTexture"); bt && yyjson_is_obj(bt)) {
                    if (auto tidx = json_int(bt, "index"); tidx.has_value() && textures) {
                        if (yyjson_val* tex = yyjson_arr_get(textures, static_cast<std::size_t>(*tidx))) {
                            if (auto img_idx = json_int(tex, "source"); img_idx.has_value() && images) {
                                if (yyjson_val* img = yyjson_arr_get(images, static_cast<std::size_t>(*img_idx))) {
                                    if (auto mm = json_str(img, "mimeType")) mi.base_texture_mime = std::string(*mm);
                                    if (auto uu = json_str(img, "uri")) {
                                        mi.base_texture_uri = std::string(*uu);
                                        if (uu->rfind("data:", 0) == 0) {
                                            auto comma = uu->find(',');
                                            if (comma != std::string_view::npos) {
                                                mi.base_texture_bytes = decode_base64(uu->substr(comma + 1));
                                            }
                                        } else {
                                            auto img_p = path.parent_path() / std::string(*uu);
                                            if (std::filesystem::is_regular_file(img_p)) {
                                                mi.base_texture_bytes = read_file_bytes(img_p);
                                            }
                                        }
                                    } else if (auto bv_idx = json_int(img, "bufferView"); bv_idx.has_value() && bvs) {
                                        yyjson_val* bv = yyjson_arr_get(bvs, static_cast<std::size_t>(*bv_idx));
                                        const std::size_t bi = static_cast<std::size_t>(json_int(bv, "buffer").value_or(0));
                                        const std::size_t off = static_cast<std::size_t>(json_int(bv, "byteOffset").value_or(0));
                                        const std::size_t len = static_cast<std::size_t>(json_int(bv, "byteLength").value_or(0));
                                        if (bi < buffers.size() && off + len <= buffers[bi].size()) {
                                            mi.base_texture_bytes.assign(
                                                buffers[bi].begin() + static_cast<std::ptrdiff_t>(off),
                                                buffers[bi].begin() + static_cast<std::ptrdiff_t>(off + len));
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
            asset.materials.push_back(std::move(mi));
        }
    }

    yyjson_val* jnodes = yyjson_obj_get(root, "nodes");
    yyjson_val* jmeshes = yyjson_obj_get(root, "meshes");
    if (!jnodes || !yyjson_is_arr(jnodes)) return asset;

    const std::size_t n_nodes = yyjson_arr_size(jnodes);
    asset.nodes.resize(n_nodes);
    std::vector<bool> has_parent(n_nodes, false);
    for (std::size_t i = 0; i < n_nodes; ++i) {
        yyjson_val* nd = yyjson_arr_get(jnodes, i);
        auto& out = asset.nodes[i];
        out.index = static_cast<int>(i);
        out.name = std::string(json_str(nd, "name").value_or("Node_" + std::to_string(i)));
        if (yyjson_val* ch = yyjson_obj_get(nd, "children"); ch && yyjson_is_arr(ch)) {
            std::size_t ci = 0, cm = 0;
            yyjson_val* cv = nullptr;
            yyjson_arr_foreach(ch, ci, cm, cv) {
                const int idx = static_cast<int>(yyjson_get_sint(cv));
                if (idx >= 0 && static_cast<std::size_t>(idx) < n_nodes) {
                    out.children.push_back(idx);
                    asset.nodes[static_cast<std::size_t>(idx)].parent = static_cast<int>(i);
                    has_parent[static_cast<std::size_t>(idx)] = true;
                }
            }
        }
        if (yyjson_val* ex = yyjson_obj_get(nd, "extras"); ex && yyjson_is_obj(ex)) {
            if (yyjson_val* bal = yyjson_obj_get(ex, "ballance"); bal && yyjson_is_obj(bal)) {
                std::size_t len = 0;
                char* raw = yyjson_val_write(bal, 0, &len);
                if (raw) { out.extras_ballance_json.assign(raw, len); std::free(raw); }
            }
        }
    }

    std::vector<int> roots;
    if (yyjson_val* scenes = yyjson_obj_get(root, "scenes"); scenes && yyjson_is_arr(scenes) && yyjson_arr_size(scenes) > 0) {
        const std::size_t sc_idx = static_cast<std::size_t>(json_int(root, "scene").value_or(0));
        yyjson_val* sc = yyjson_arr_get(scenes, sc_idx < yyjson_arr_size(scenes) ? sc_idx : 0);
        if (yyjson_val* sn = yyjson_obj_get(sc, "nodes"); sn && yyjson_is_arr(sn)) {
            std::size_t i = 0, m = 0;
            yyjson_val* v = nullptr;
            yyjson_arr_foreach(sn, i, m, v) roots.push_back(static_cast<int>(yyjson_get_sint(v)));
        }
    } else {
        for (std::size_t i = 0; i < n_nodes; ++i) {
            if (!has_parent[i]) roots.push_back(static_cast<int>(i));
        }
    }

    auto visit = [&](auto&& self, int idx, const Mat4& parent_m) -> void {
        if (idx < 0 || static_cast<std::size_t>(idx) >= n_nodes) return;
        yyjson_val* nd = yyjson_arr_get(jnodes, static_cast<std::size_t>(idx));
        const Mat4 world_m = mat_mul(parent_m, node_local_matrix(nd));
        const double det = mat_det3(world_m);

        auto& out = asset.nodes[static_cast<std::size_t>(idx)];
        out.det3 = det;
        out.position_vt = flip_z(mat_apply_point(world_m, {0.0, 0.0, 0.0}));
        Vec3d fwd = mat_apply_dir(world_m, {1.0, 0.0, 0.0});
        const double flen = std::sqrt(fwd.x * fwd.x + fwd.y * fwd.y + fwd.z * fwd.z);
        if (flen > 1e-12) fwd = {fwd.x / flen, fwd.y / flen, fwd.z / flen};
        out.forward_vt = flip_z(fwd);
        const double h2 = out.forward_vt.x * out.forward_vt.x + out.forward_vt.z * out.forward_vt.z;
        if (h2 > 1e-12) {
            double yaw = std::remainder(std::atan2(-out.forward_vt.z, out.forward_vt.x) * (180.0 / kPi), 360.0);
            if (yaw == 0.0) yaw = 0.0;
            out.yaw_deg_vt = yaw;
        } else {
            out.yaw_deg_vt = 0.0;
        }

        if (auto mesh_idx = json_int(nd, "mesh"); mesh_idx.has_value() && jmeshes) {
            yyjson_val* mesh = yyjson_arr_get(jmeshes, static_cast<std::size_t>(*mesh_idx));
            if (yyjson_val* prims = yyjson_obj_get(mesh, "primitives"); prims && yyjson_is_arr(prims)) {
                std::size_t pi = 0, pm = 0;
                yyjson_val* pv = nullptr;
                yyjson_arr_foreach(prims, pi, pm, pv) {
                    const int mode = static_cast<int>(json_int(pv, "mode").value_or(4));
                    if (mode != 4 && mode != 5 && mode != 6) continue;
                    yyjson_val* attrs = yyjson_obj_get(pv, "attributes");
                    if (!attrs) continue;
                    auto pos_acc = json_int(attrs, "POSITION");
                    if (!pos_acc.has_value()) continue;
                    int pc = 0;
                    const auto pos_raw = read_accessor(root, static_cast<int>(*pos_acc), buffers, pc);
                    const std::size_t n_verts = pos_raw.size() / static_cast<std::size_t>(pc);

                    std::vector<double> norm_raw;
                    int nc = 0;
                    if (auto na = json_int(attrs, "NORMAL"); na.has_value()) {
                        norm_raw = read_accessor(root, static_cast<int>(*na), buffers, nc);
                    }
                    std::vector<double> uv_raw;
                    int uvc = 0;
                    if (auto ua = json_int(attrs, "TEXCOORD_0"); ua.has_value()) {
                        uv_raw = read_accessor(root, static_cast<int>(*ua), buffers, uvc);
                    }

                    std::vector<uint32_t> indices;
                    if (auto ia = json_int(pv, "indices"); ia.has_value()) {
                        int ic = 0;
                        const auto idx_raw = read_accessor(root, static_cast<int>(*ia), buffers, ic);
                        indices.reserve(idx_raw.size());
                        for (double v : idx_raw) indices.push_back(static_cast<uint32_t>(v));
                    } else {
                        indices.resize(n_verts);
                        for (std::size_t k = 0; k < n_verts; ++k) indices[k] = static_cast<uint32_t>(k);
                    }

                    std::vector<std::array<uint32_t, 3>> tris_idx;
                    if (mode == 4) {
                        for (std::size_t k = 0; k + 2 < indices.size(); k += 3) {
                            tris_idx.push_back({indices[k], indices[k + 1], indices[k + 2]});
                        }
                    } else if (mode == 5) {
                        for (std::size_t k = 0; k + 2 < indices.size(); ++k) {
                            if (k % 2 == 0) tris_idx.push_back({indices[k], indices[k + 1], indices[k + 2]});
                            else tris_idx.push_back({indices[k], indices[k + 2], indices[k + 1]});
                        }
                    } else if (mode == 6) {
                        for (std::size_t k = 1; k + 1 < indices.size(); ++k) {
                            tris_idx.push_back({indices[0], indices[k], indices[k + 1]});
                        }
                    }

                    GltfPrimitive gp;
                    gp.material_index = static_cast<int>(json_int(pv, "material").value_or(-1));
                    if (gp.material_index >= 0 && static_cast<std::size_t>(gp.material_index) < asset.materials.size()) {
                        gp.material_name = asset.materials[static_cast<std::size_t>(gp.material_index)].name;
                    }
                    const bool reverse_winding = (det > 0.0);
                    for (auto ti : tris_idx) {
                        if (reverse_winding) std::swap(ti[1], ti[2]);
                        if (ti[0] >= n_verts || ti[1] >= n_verts || ti[2] >= n_verts) continue;
                        Triangle tri;
                        if (!gp.material_name.empty()) tri.material = gp.material_name;
                        for (int c = 0; c < 3; ++c) {
                            const std::size_t vi = ti[c];
                            Vec3d p{pos_raw[vi * pc + 0], pos_raw[vi * pc + 1], pos_raw[vi * pc + 2]};
                            tri.points[c] = flip_z(mat_apply_point(world_m, p));
                        }
                        if (norm_raw.size() >= n_verts * 3) {
                            std::array<Vec3d, 3> ns{};
                            for (int c = 0; c < 3; ++c) {
                                const std::size_t vi = ti[c];
                                Vec3d n{norm_raw[vi * nc + 0], norm_raw[vi * nc + 1], norm_raw[vi * nc + 2]};
                                ns[c] = flip_z(mat_apply_normal(world_m, n, det));
                            }
                            tri.normals = ns;
                        }
                        if (uv_raw.size() >= n_verts * 2) {
                            std::array<Vec2d, 3> uvs{};
                            for (int c = 0; c < 3; ++c) {
                                const std::size_t vi = ti[c];
                                uvs[c] = {uv_raw[vi * uvc + 0], uv_raw[vi * uvc + 1]};
                            }
                            tri.uvs = uvs;
                        }
                        // Skip degenerate triangles
                        const Vec3d u{tri.points[1].x - tri.points[0].x, tri.points[1].y - tri.points[0].y, tri.points[1].z - tri.points[0].z};
                        const Vec3d v{tri.points[2].x - tri.points[0].x, tri.points[2].y - tri.points[0].y, tri.points[2].z - tri.points[0].z};
                        const double cx = u.y * v.z - u.z * v.y;
                        const double cy = u.z * v.x - u.x * v.z;
                        const double cz = u.x * v.y - u.y * v.x;
                        if (cx * cx + cy * cy + cz * cz <= 1e-12) continue;
                        gp.triangles.push_back(std::move(tri));
                    }
                    if (!gp.triangles.empty()) out.primitives.push_back(std::move(gp));
                }
            }
        }

        for (int ch : out.children) self(self, ch, world_m);
    };

    Mat4 ident{};
    for (int r : roots) visit(visit, r, ident);
    return asset;
}

} // namespace btk::core
