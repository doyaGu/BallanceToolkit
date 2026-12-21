#include "btk/core/shadow.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace btk::core {

namespace {

// Self-contained FIPS 180-4 SHA-256 for lossless geometry_digest parity with Python hashlib.sha256.
class Sha256 {
public:
    void update(const void* data, std::size_t len) noexcept {
        const auto* bytes = static_cast<const uint8_t*>(data);
        total_bits_ += static_cast<uint64_t>(len) * 8u;
        while (len > 0) {
            const std::size_t take = std::min(len, 64 - buf_len_);
            std::memcpy(buf_ + buf_len_, bytes, take);
            buf_len_ += take;
            bytes += take;
            len -= take;
            if (buf_len_ == 64) {
                compress(buf_);
                buf_len_ = 0;
            }
        }
    }

    std::string hex_digest() noexcept {
        uint8_t pad[72] = {};
        pad[0] = 0x80;
        const std::size_t pad_len = (buf_len_ < 56) ? (56 - buf_len_) : (120 - buf_len_);
        const uint64_t bits = total_bits_;
        update(pad, pad_len);
        uint8_t len_be[8];
        for (int i = 0; i < 8; ++i) {
            len_be[7 - i] = static_cast<uint8_t>((bits >> (i * 8)) & 0xFFu);
        }
        update(len_be, 8);
        char hex[65];
        for (int i = 0; i < 8; ++i) {
            std::snprintf(hex + i * 8, 9, "%08x", h_[i]);
        }
        hex[64] = '\0';
        return std::string(hex);
    }

private:
    static constexpr uint32_t rotr(uint32_t x, uint32_t n) noexcept {
        return (x >> n) | (x << (32u - n));
    }

    void compress(const uint8_t block[64]) noexcept {
        static constexpr uint32_t K[64] = {
            0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
            0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
            0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
            0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u, 0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
            0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
            0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
            0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
            0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u,
        };
        uint32_t w[64];
        for (int i = 0; i < 16; ++i) {
            w[i] = (static_cast<uint32_t>(block[i * 4]) << 24) |
                   (static_cast<uint32_t>(block[i * 4 + 1]) << 16) |
                   (static_cast<uint32_t>(block[i * 4 + 2]) << 8) |
                   static_cast<uint32_t>(block[i * 4 + 3]);
        }
        for (int i = 16; i < 64; ++i) {
            const uint32_t s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
            const uint32_t s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16] + s0 + w[i - 7] + s1;
        }
        uint32_t a = h_[0], b = h_[1], c = h_[2], d = h_[3];
        uint32_t e = h_[4], f = h_[5], g = h_[6], h = h_[7];
        for (int i = 0; i < 64; ++i) {
            const uint32_t S1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
            const uint32_t ch = (e & f) ^ ((~e) & g);
            const uint32_t temp1 = h + S1 + ch + K[i] + w[i];
            const uint32_t S0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
            const uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
            const uint32_t temp2 = S0 + maj;
            h = g; g = f; f = e; e = d + temp1;
            d = c; c = b; b = a; a = temp1 + temp2;
        }
        h_[0] += a; h_[1] += b; h_[2] += c; h_[3] += d;
        h_[4] += e; h_[5] += f; h_[6] += g; h_[7] += h;
    }

    uint32_t h_[8] = {
        0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au,
        0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u,
    };
    uint8_t buf_[64] = {};
    std::size_t buf_len_ = 0;
    uint64_t total_bits_ = 0;
};

} // namespace

double xz_poly_area(const std::vector<Vec2d>& poly) noexcept {
    const std::size_t n = poly.size();
    if (n < 3) return 0.0;
    double s = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        const auto& a = poly[i];
        const auto& b = poly[(i + 1) % n];
        s += a.x * b.y - b.x * a.y;
    }
    return 0.5 * std::abs(s);
}

namespace {

struct SmallPoly {
    std::array<Vec2d, 16> pts{};
    std::size_t count = 0;

    void push(Vec2d p) noexcept {
        if (count < pts.size()) pts[count++] = p;
    }
};

double small_poly_area(const SmallPoly& p) noexcept {
    if (p.count < 3) return 0.0;
    double s = 0.0;
    for (std::size_t i = 0; i < p.count; ++i) {
        const auto& a = p.pts[i];
        const auto& b = p.pts[(i + 1) % p.count];
        s += a.x * b.y - b.x * a.y;
    }
    return 0.5 * std::abs(s);
}

/// Zero-allocation Sutherland-Hodgman XZ intersection of two triangles (at most 6 vertices).
SmallPoly xz_tri_intersection_fast(const ShadowTri3& ta, const ShadowTri3& tb, double min_area = 1e-4) noexcept {
    SmallPoly poly;
    poly.push({ta[0].x, ta[0].z});
    poly.push({ta[1].x, ta[1].z});
    poly.push({ta[2].x, ta[2].z});
    std::array<Vec2d, 3> clip = {{{tb[0].x, tb[0].z}, {tb[1].x, tb[1].z}, {tb[2].x, tb[2].z}}};
    const double area2 =
        (clip[1].x - clip[0].x) * (clip[2].y - clip[0].y) -
        (clip[1].y - clip[0].y) * (clip[2].x - clip[0].x);
    if (std::abs(area2) <= 1e-10) return SmallPoly{};
    if (area2 < 0.0) std::swap(clip[1], clip[2]);

    for (std::size_t i = 0; i < 3; ++i) {
        if (poly.count == 0) return SmallPoly{};
        const double ax = clip[i].x, az = clip[i].y;
        const double bx = clip[(i + 1) % 3].x, bz = clip[(i + 1) % 3].y;
        const double ex = bx - ax, ez = bz - az;
        SmallPoly out;
        Vec2d prev = poly.pts[poly.count - 1];
        double prev_d = ex * (prev.y - az) - ez * (prev.x - ax);
        for (std::size_t k = 0; k < poly.count; ++k) {
            const Vec2d cur = poly.pts[k];
            const double cur_d = ex * (cur.y - az) - ez * (cur.x - ax);
            if (cur_d >= -1e-9) {
                if (prev_d < -1e-9) {
                    const double denom = prev_d - cur_d;
                    if (std::abs(denom) > 1e-12) {
                        const double t = prev_d / denom;
                        out.push(Vec2d{prev.x + t * (cur.x - prev.x), prev.y + t * (cur.y - prev.y)});
                    }
                }
                out.push(cur);
            } else if (prev_d >= -1e-9) {
                const double denom = prev_d - cur_d;
                if (std::abs(denom) > 1e-12) {
                    const double t = prev_d / denom;
                    out.push(Vec2d{prev.x + t * (cur.x - prev.x), prev.y + t * (cur.y - prev.y)});
                }
            }
            prev = cur;
            prev_d = cur_d;
        }
        poly = out;
    }
    return (small_poly_area(poly) > min_area) ? poly : SmallPoly{};
}

} // namespace

std::vector<Vec2d> xz_tri_intersection(const ShadowTri3& ta, const ShadowTri3& tb, double min_area) {
    const SmallPoly p = xz_tri_intersection_fast(ta, tb, min_area);
    return std::vector<Vec2d>(p.pts.begin(), p.pts.begin() + static_cast<std::ptrdiff_t>(p.count));
}

double tri_y_at(const ShadowTri3& tri, double x, double z) noexcept {
    const auto& a = tri[0];
    const auto& b = tri[1];
    const auto& c = tri[2];
    const double denom = (b.z - c.z) * (a.x - c.x) + (c.x - b.x) * (a.z - c.z);
    if (std::abs(denom) <= 1e-12) {
        return (a.y + b.y + c.y) / 3.0;
    }
    const double u = ((b.z - c.z) * (x - c.x) + (c.x - b.x) * (z - c.z)) / denom;
    const double v = ((c.z - a.z) * (x - c.x) + (a.x - c.x) * (z - c.z)) / denom;
    const double w = 1.0 - u - v;
    return u * a.y + v * b.y + w * c.y;
}

std::vector<Vec2d> clip_poly_linear_ge(
    const std::vector<Vec2d>& poly,
    const ShadowTri3& tri,
    double threshold,
    double eps) {
    if (poly.empty()) return {};
    std::vector<double> vals;
    vals.reserve(poly.size());
    for (const auto& p : poly) vals.push_back(tri_y_at(tri, p.x, p.y) - threshold);

    std::vector<Vec2d> out;
    out.reserve(poly.size() + 2);
    Vec2d prev = poly.back();
    double prev_v = vals.back();
    for (std::size_t i = 0; i < poly.size(); ++i) {
        const Vec2d cur = poly[i];
        const double cur_v = vals[i];
        if (cur_v >= -eps) {
            if (prev_v < -eps) {
                const double denom = prev_v - cur_v;
                if (std::abs(denom) > 1e-12) {
                    const double t = prev_v / denom;
                    out.push_back(Vec2d{prev.x + t * (cur.x - prev.x), prev.y + t * (cur.y - prev.y)});
                }
            }
            out.push_back(cur);
        } else if (prev_v >= -eps) {
            const double denom = prev_v - cur_v;
            if (std::abs(denom) > 1e-12) {
                const double t = prev_v / denom;
                out.push_back(Vec2d{prev.x + t * (cur.x - prev.x), prev.y + t * (cur.y - prev.y)});
            }
        }
        prev = cur;
        prev_v = cur_v;
    }
    return out;
}

bool tris_vertical_overlap(const ShadowTri3& ta, const ShadowTri3& tb, double gap) {
    const SmallPoly poly = xz_tri_intersection_fast(ta, tb);
    if (poly.count == 0) return false;
    for (std::size_t i = 0; i < poly.count; ++i) {
        const auto& p = poly.pts[i];
        if (std::abs(tri_y_at(ta, p.x, p.y) - tri_y_at(tb, p.x, p.y)) > gap) return true;
    }
    return false;
}

bool tris_bleed_upward(
    const std::vector<Vec2d>& poly,
    const ShadowTri3& upper_tri,
    const ShadowTri3& lower_tri,
    double upper_ymin,
    double gap,
    double ball_height) {
    const auto feasible = clip_poly_linear_ge(poly, lower_tri, upper_ymin - ball_height);
    if (feasible.empty()) return false;
    for (const auto& p : feasible) {
        if (tri_y_at(upper_tri, p.x, p.y) - tri_y_at(lower_tri, p.x, p.y) > gap) return true;
    }
    return false;
}

UpwardTriIndex index_upward_triangles(const std::vector<ShadowTri3>& tris, double cell_size) {
    UpwardTriIndex out;
    out.up_tris.reserve(tris.size());
    for (const auto& t : tris) {
        const auto& pa = t[0];
        const auto& pb = t[1];
        const auto& pc = t[2];
        const double ux = pb.x - pa.x, uy = pb.y - pa.y, uz = pb.z - pa.z;
        const double vx = pc.x - pa.x, vy = pc.y - pa.y, vz = pc.z - pa.z;
        const double nx = uy * vz - uz * vy;
        const double ny = uz * vx - ux * vz;
        const double nz = ux * vy - uy * vx;
        const double ln = std::sqrt(nx * nx + ny * ny + nz * nz);
        if (ln > 1e-6 && ny / ln > 0.5) {
            const ShadowBBox6 tbb = {
                std::min({pa.x, pb.x, pc.x}),
                std::max({pa.x, pb.x, pc.x}),
                std::min({pa.y, pb.y, pc.y}),
                std::max({pa.y, pb.y, pc.y}),
                std::min({pa.z, pb.z, pc.z}),
                std::max({pa.z, pb.z, pc.z}),
            };
            const std::size_t ti = out.up_tris.size();
            out.up_tris.push_back(ShadowTriEntry{t, tbb});
            const int64_t ix0 = static_cast<int64_t>(std::floor(tbb[0] / cell_size));
            const int64_t ix1 = static_cast<int64_t>(std::floor(tbb[1] / cell_size));
            const int64_t iz0 = static_cast<int64_t>(std::floor(tbb[4] / cell_size));
            const int64_t iz1 = static_cast<int64_t>(std::floor(tbb[5] / cell_size));
            const int64_t span_x = ix1 - ix0 + 1;
            const int64_t span_z = iz1 - iz0 + 1;
            if (span_x <= 0 || span_z <= 0 ||
                span_x > kShadowOversizedCellLimit ||
                span_z > kShadowOversizedCellLimit ||
                span_x * span_z > kShadowOversizedCellLimit) {
                out.oversized.push_back(ti);
            } else {
                for (int64_t ix = ix0; ix <= ix1; ++ix) {
                    for (int64_t iz = iz0; iz <= iz1; ++iz) {
                        out.tri_grid[{static_cast<int>(ix), static_cast<int>(iz)}].push_back(ti);
                    }
                }
            }
        }
    }
    return out;
}

bool has_intra_vertical_overlap(const UpwardTriIndex& index, double cell_size, double gap) {
    const auto& up_tris = index.up_tris;
    if (up_tris.size() < 2) return false;
    double global_ymin = up_tris[0].bbox[2];
    double global_ymax = up_tris[0].bbox[3];
    for (const auto& e : up_tris) {
        global_ymin = std::min(global_ymin, e.bbox[2]);
        global_ymax = std::max(global_ymax, e.bbox[3]);
    }
    if (global_ymax - global_ymin <= gap) return false;

    for (const auto& [cell, bucket] : index.tri_grid) {
        if (bucket.size() < 2) continue;
        double b_ymin = up_tris[bucket[0]].bbox[2];
        double b_ymax = up_tris[bucket[0]].bbox[3];
        for (std::size_t ti : bucket) {
            b_ymin = std::min(b_ymin, up_tris[ti].bbox[2]);
            b_ymax = std::max(b_ymax, up_tris[ti].bbox[3]);
        }
        if (b_ymax - b_ymin <= gap) continue;

        std::vector<std::pair<double, std::size_t>> by_ymax;
        by_ymax.reserve(bucket.size());
        for (std::size_t ti : bucket) by_ymax.emplace_back(up_tris[ti].bbox[3], ti);
        std::sort(by_ymax.begin(), by_ymax.end());

        for (std::size_t ti : bucket) {
            const auto& [ta, bba] = up_tris[ti];
            const double thresh = bba[2] + gap;
            auto it = std::upper_bound(
                by_ymax.begin(), by_ymax.end(), thresh,
                [](double val, const std::pair<double, std::size_t>& p) { return val < p.first; });
            for (; it != by_ymax.end(); ++it) {
                const std::size_t tj = it->second;
                if (tj == ti) continue;
                const auto& [tb, bbb] = up_tris[tj];
                if (tj < ti && bba[3] > bbb[2] + gap) continue;
                if (std::min(bba[1], bbb[1]) - std::max(bba[0], bbb[0]) <= 1e-4 ||
                    std::min(bba[5], bbb[5]) - std::max(bba[4], bbb[4]) <= 1e-4) {
                    continue;
                }
                if (static_cast<int>(std::floor(std::max(bba[0], bbb[0]) / cell_size)) != cell.first ||
                    static_cast<int>(std::floor(std::max(bba[4], bbb[4]) / cell_size)) != cell.second) {
                    continue;
                }
                if (tris_vertical_overlap(ta, tb, gap)) return true;
            }
        }
    }

    for (std::size_t ti : index.oversized) {
        const auto& [ta, bba] = up_tris[ti];
        for (std::size_t tj = 0; tj < up_tris.size(); ++tj) {
            if (ti == tj) continue;
            const auto& [tb, bbb] = up_tris[tj];
            if (std::min(bba[1], bbb[1]) - std::max(bba[0], bbb[0]) <= 1e-4 ||
                std::min(bba[5], bbb[5]) - std::max(bba[4], bbb[4]) <= 1e-4 ||
                std::max(bba[3] - bbb[2], bbb[3] - bba[2]) <= gap) {
                continue;
            }
            if (tris_vertical_overlap(ta, tb, gap)) return true;
        }
    }
    return false;
}

std::string geometry_digest(
    const std::vector<Vec3d>& points,
    const std::vector<uint32_t>& indices) {
    Sha256 sha;
    const uint64_t counts[2] = {
        static_cast<uint64_t>(points.size()),
        static_cast<uint64_t>(indices.size()),
    };
    sha.update(counts, sizeof(counts));
    for (const auto& p : points) {
        const double coords[3] = {
            p.x == 0.0 ? 0.0 : p.x,
            p.y == 0.0 ? 0.0 : p.y,
            p.z == 0.0 ? 0.0 : p.z,
        };
        sha.update(coords, sizeof(coords));
    }
    if (!indices.empty()) {
        sha.update(indices.data(), indices.size() * sizeof(uint32_t));
    }
    return sha.hex_digest();
}

} // namespace btk::core
