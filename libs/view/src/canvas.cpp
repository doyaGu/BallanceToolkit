#include "btk/view/canvas.hpp"

#define STB_IMAGE_IMPLEMENTATION
#define STB_IMAGE_WRITE_IMPLEMENTATION
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#pragma GCC diagnostic ignored "-Wunused-function"
#include "stb_image.h"
#include "stb_image_write.h"
#pragma GCC diagnostic pop

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <memory>
#include <stdexcept>

namespace btk::view {

namespace {

// Minimal 5x7 uppercase/digit/punctuation glyph rows (5 bits wide, 7 rows tall).
std::array<uint8_t, 7> glyph_for(char ch) noexcept {
    if (ch >= 'a' && ch <= 'z') ch = static_cast<char>(ch - 'a' + 'A');
    switch (ch) {
        case '0': return {0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E};
        case '1': return {0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E};
        case '2': return {0x0E, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1F};
        case '3': return {0x1F, 0x02, 0x04, 0x02, 0x01, 0x11, 0x0E};
        case '4': return {0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02};
        case '5': return {0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E};
        case '6': return {0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E};
        case '7': return {0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08};
        case '8': return {0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E};
        case '9': return {0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C};
        case 'A': return {0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11};
        case 'B': return {0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E};
        case 'C': return {0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E};
        case 'D': return {0x1C, 0x12, 0x11, 0x11, 0x11, 0x12, 0x1C};
        case 'E': return {0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F};
        case 'F': return {0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10};
        case 'G': return {0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0F};
        case 'H': return {0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11};
        case 'I': return {0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E};
        case 'J': return {0x07, 0x02, 0x02, 0x02, 0x02, 0x12, 0x0C};
        case 'K': return {0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11};
        case 'L': return {0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F};
        case 'M': return {0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11};
        case 'N': return {0x11, 0x11, 0x19, 0x15, 0x13, 0x11, 0x11};
        case 'O': return {0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E};
        case 'P': return {0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10};
        case 'Q': return {0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D};
        case 'R': return {0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11};
        case 'S': return {0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E};
        case 'T': return {0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04};
        case 'U': return {0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E};
        case 'V': return {0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04};
        case 'W': return {0x11, 0x11, 0x11, 0x15, 0x15, 0x1B, 0x11};
        case 'X': return {0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11};
        case 'Y': return {0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04};
        case 'Z': return {0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F};
        case '-': return {0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00};
        case '+': return {0x00, 0x04, 0x04, 0x1F, 0x04, 0x04, 0x00};
        case '.': return {0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C};
        case ':': return {0x00, 0x0C, 0x0C, 0x00, 0x0C, 0x0C, 0x00};
        case '/': return {0x01, 0x02, 0x02, 0x04, 0x08, 0x08, 0x10};
        case '_': return {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1F};
        case '%': return {0x18, 0x19, 0x02, 0x04, 0x08, 0x13, 0x03};
        case '(': return {0x02, 0x04, 0x08, 0x08, 0x08, 0x04, 0x02};
        case ')': return {0x08, 0x04, 0x02, 0x02, 0x02, 0x04, 0x08};
        case ',': return {0x00, 0x00, 0x00, 0x00, 0x0C, 0x04, 0x08};
        case ';': return {0x00, 0x0C, 0x0C, 0x00, 0x0C, 0x04, 0x08};
        case '\'': return {0x04, 0x04, 0x08, 0x00, 0x00, 0x00, 0x00};
        case '?': return {0x0E, 0x11, 0x01, 0x02, 0x04, 0x00, 0x04};
        case '@': return {0x0E, 0x11, 0x17, 0x15, 0x17, 0x10, 0x0E};
        case '|': return {0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04};
        case '=': return {0x00, 0x00, 0x1F, 0x00, 0x1F, 0x00, 0x00};
        case '!': return {0x04, 0x04, 0x04, 0x04, 0x04, 0x00, 0x04};
        default:  return {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    }
}

} // namespace

Canvas::Canvas(int width, int height, Rgba clear_color)
    : width_(std::max(0, width)), height_(std::max(0, height)) {
    pixels_.resize(static_cast<std::size_t>(width_) * static_cast<std::size_t>(height_) * 4u);
    clear(clear_color);
}

void Canvas::clear(Rgba color) {
    const std::size_t total = static_cast<std::size_t>(width_) * static_cast<std::size_t>(height_);
    for (std::size_t i = 0; i < total; ++i) {
        pixels_[i * 4 + 0] = color.r;
        pixels_[i * 4 + 1] = color.g;
        pixels_[i * 4 + 2] = color.b;
        pixels_[i * 4 + 3] = color.a;
    }
}

void Canvas::enable_depth() {
    inv_depth_ = false;
    depth_.assign(
        static_cast<std::size_t>(width_) * static_cast<std::size_t>(height_),
        std::numeric_limits<float>::infinity());
}

void Canvas::clear_depth() {
    std::fill(
        depth_.begin(), depth_.end(),
        inv_depth_ ? 0.0f : std::numeric_limits<float>::infinity());
}

void Canvas::enable_inv_depth() {
    inv_depth_ = true;
    depth_.assign(
        static_cast<std::size_t>(width_) * static_cast<std::size_t>(height_),
        0.0f);
}

void Canvas::clear_inv_depth() {
    inv_depth_ = true;
    if (depth_.size() != static_cast<std::size_t>(width_) * static_cast<std::size_t>(height_)) {
        enable_inv_depth();
        return;
    }
    std::fill(depth_.begin(), depth_.end(), 0.0f);
}

float Canvas::depth_at(int x, int y) const noexcept {
    if (x < 0 || y < 0 || x >= width_ || y >= height_ || depth_.empty()) {
        return inv_depth_ ? 0.0f : std::numeric_limits<float>::infinity();
    }
    return depth_[static_cast<std::size_t>(y) * static_cast<std::size_t>(width_) + static_cast<std::size_t>(x)];
}

void Canvas::set_pixel(int x, int y, Rgba color) noexcept {
    if (x < 0 || y < 0 || x >= width_ || y >= height_) return;
    const std::size_t idx = (static_cast<std::size_t>(y) * static_cast<std::size_t>(width_) + static_cast<std::size_t>(x)) * 4u;
    pixels_[idx + 0] = color.r;
    pixels_[idx + 1] = color.g;
    pixels_[idx + 2] = color.b;
    pixels_[idx + 3] = color.a;
}

void Canvas::blend_pixel(int x, int y, Rgba color) noexcept {
    if (x < 0 || y < 0 || x >= width_ || y >= height_) return;
    if (color.a == 255) { set_pixel(x, y, color); return; }
    if (color.a == 0) return;
    const std::size_t idx = (static_cast<std::size_t>(y) * static_cast<std::size_t>(width_) + static_cast<std::size_t>(x)) * 4u;
    const uint32_t a = color.a;
    const uint32_t inv = 255u - a;
    pixels_[idx + 0] = static_cast<uint8_t>((color.r * a + pixels_[idx + 0] * inv) / 255u);
    pixels_[idx + 1] = static_cast<uint8_t>((color.g * a + pixels_[idx + 1] * inv) / 255u);
    pixels_[idx + 2] = static_cast<uint8_t>((color.b * a + pixels_[idx + 2] * inv) / 255u);
    pixels_[idx + 3] = static_cast<uint8_t>(std::min<uint32_t>(255u, a + (pixels_[idx + 3] * inv) / 255u));
}

Rgba Canvas::get_pixel(int x, int y) const noexcept {
    if (x < 0 || y < 0 || x >= width_ || y >= height_) return {};
    const std::size_t idx = (static_cast<std::size_t>(y) * static_cast<std::size_t>(width_) + static_cast<std::size_t>(x)) * 4u;
    return {pixels_[idx + 0], pixels_[idx + 1], pixels_[idx + 2], pixels_[idx + 3]};
}

void Canvas::fill_rect(int x0, int y0, int x1, int y1, Rgba color) {
    if (x0 > x1) std::swap(x0, x1);
    if (y0 > y1) std::swap(y0, y1);
    x0 = std::max(0, x0);
    y0 = std::max(0, y0);
    x1 = std::min(width_ - 1, x1);
    y1 = std::min(height_ - 1, y1);
    for (int y = y0; y <= y1; ++y) {
        for (int x = x0; x <= x1; ++x) blend_pixel(x, y, color);
    }
}

void Canvas::draw_line(int x0, int y0, int x1, int y1, Rgba color, int thickness) {
    const int dx = std::abs(x1 - x0);
    const int sx = (x0 < x1) ? 1 : -1;
    const int dy = -std::abs(y1 - y0);
    const int sy = (y0 < y1) ? 1 : -1;
    int err = dx + dy;
    const int r = std::max(0, (thickness - 1) / 2);
    while (true) {
        if (r == 0) {
            blend_pixel(x0, y0, color);
        } else {
            fill_rect(x0 - r, y0 - r, x0 + r, y0 + r, color);
        }
        if (x0 == x1 && y0 == y1) break;
        const int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

void Canvas::fill_circle(int cx, int cy, int radius, Rgba color) {
    const int r2 = radius * radius;
    const int y0 = std::max(0, cy - radius);
    const int y1 = std::min(height_ - 1, cy + radius);
    const int x0 = std::max(0, cx - radius);
    const int x1 = std::min(width_ - 1, cx + radius);
    for (int y = y0; y <= y1; ++y) {
        const int dy = y - cy;
        for (int x = x0; x <= x1; ++x) {
            const int dx = x - cx;
            if (dx * dx + dy * dy <= r2) blend_pixel(x, y, color);
        }
    }
}

void Canvas::draw_circle(int cx, int cy, int radius, Rgba color, int thickness) {
    if (radius < 0) return;
    thickness = std::max(1, thickness);
    const float r_out = static_cast<float>(radius) + 0.5f;
    const float r_in = std::max(0.0f, static_cast<float>(radius) - static_cast<float>(thickness) + 0.5f);
    const float r_out2 = r_out * r_out;
    const float r_in2 = r_in * r_in;
    const int pad = radius + 1;
    const int y0 = std::max(0, cy - pad);
    const int y1 = std::min(height_ - 1, cy + pad);
    const int x0 = std::max(0, cx - pad);
    const int x1 = std::min(width_ - 1, cx + pad);
    for (int y = y0; y <= y1; ++y) {
        const float dy = static_cast<float>(y - cy);
        for (int x = x0; x <= x1; ++x) {
            const float dx = static_cast<float>(x - cx);
            const float d2 = dx * dx + dy * dy;
            if (d2 <= r_out2 && d2 >= r_in2) blend_pixel(x, y, color);
        }
    }
}

void Canvas::fill_triangle_z(
    float x0, float y0, float z0,
    float x1, float y1, float z1,
    float x2, float y2, float z2,
    Rgba color) {
    const float denom = (y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2);
    if (std::abs(denom) < 1e-6f) return;
    const float inv_denom = 1.0f / denom;

    const float f_min_x = std::floor(std::min({x0, x1, x2}));
    const float f_max_x = std::ceil(std::max({x0, x1, x2}));
    const float f_min_y = std::floor(std::min({y0, y1, y2}));
    const float f_max_y = std::ceil(std::max({y0, y1, y2}));
    if (!std::isfinite(f_min_x) || !std::isfinite(f_max_x) ||
        !std::isfinite(f_min_y) || !std::isfinite(f_max_y)) {
        return;
    }
    if (f_max_x < 0.0f || f_min_x > static_cast<float>(width_ - 1) ||
        f_max_y < 0.0f || f_min_y > static_cast<float>(height_ - 1)) {
        return;
    }
    const int min_x = static_cast<int>(std::clamp(f_min_x, 0.0f, static_cast<float>(width_ - 1)));
    const int max_x = static_cast<int>(std::clamp(f_max_x, 0.0f, static_cast<float>(width_ - 1)));
    const int min_y = static_cast<int>(std::clamp(f_min_y, 0.0f, static_cast<float>(height_ - 1)));
    const int max_y = static_cast<int>(std::clamp(f_max_y, 0.0f, static_cast<float>(height_ - 1)));
    const bool use_z = !depth_.empty();
    const bool write_z = use_z && (color.a == 255);

    const float dx0 = (y1 - y2) * inv_denom;
    const float dy0 = (x2 - x1) * inv_denom;
    const float dx1 = (y2 - y0) * inv_denom;
    const float dy1 = (x0 - x2) * inv_denom;

    for (int y = min_y; y <= max_y; ++y) {
        const float py = static_cast<float>(y) + 0.5f;
        const float px0 = static_cast<float>(min_x) + 0.5f;
        float w0 = ((y1 - y2) * (px0 - x2) + (x2 - x1) * (py - y2)) * inv_denom;
        float w1 = ((y2 - y0) * (px0 - x2) + (x0 - x2) * (py - y2)) * inv_denom;
        for (int x = min_x; x <= max_x; ++x, w0 += dx0, w1 += dx1) {
            const float w2 = 1.0f - w0 - w1;
            if (w0 < -1e-4f || w1 < -1e-4f || w2 < -1e-4f) continue;
            if (use_z) {
                const float z = w0 * z0 + w1 * z1 + w2 * z2;
                const std::size_t zi = static_cast<std::size_t>(y) * static_cast<std::size_t>(width_) + static_cast<std::size_t>(x);
                if (z >= depth_[zi]) continue;
                if (write_z) depth_[zi] = z;
            }
            blend_pixel(x, y, color);
        }
    }
    (void)dy0;
    (void)dy1;
}

void Canvas::fill_triangle_inv_z(
    float x0, float y0, float iz0,
    float x1, float y1, float iz1,
    float x2, float y2, float iz2,
    Rgba color) {
    const float denom = (y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2);
    if (std::abs(denom) < 1e-6f) return;
    const float inv_denom = 1.0f / denom;

    const float f_min_x = std::floor(std::min({x0, x1, x2}));
    const float f_max_x = std::ceil(std::max({x0, x1, x2}));
    const float f_min_y = std::floor(std::min({y0, y1, y2}));
    const float f_max_y = std::ceil(std::max({y0, y1, y2}));
    if (!std::isfinite(f_min_x) || !std::isfinite(f_max_x) ||
        !std::isfinite(f_min_y) || !std::isfinite(f_max_y)) {
        return;
    }
    if (f_max_x < 0.0f || f_min_x > static_cast<float>(width_ - 1) ||
        f_max_y < 0.0f || f_min_y > static_cast<float>(height_ - 1)) {
        return;
    }
    const int min_x = static_cast<int>(std::clamp(f_min_x, 0.0f, static_cast<float>(width_ - 1)));
    const int max_x = static_cast<int>(std::clamp(f_max_x, 0.0f, static_cast<float>(width_ - 1)));
    const int min_y = static_cast<int>(std::clamp(f_min_y, 0.0f, static_cast<float>(height_ - 1)));
    const int max_y = static_cast<int>(std::clamp(f_max_y, 0.0f, static_cast<float>(height_ - 1)));
    const bool use_z = !depth_.empty();
    const bool write_z = use_z && (color.a == 255);

    const float dx0 = (y1 - y2) * inv_denom;
    const float dx1 = (y2 - y0) * inv_denom;

    for (int y = min_y; y <= max_y; ++y) {
        const float py = static_cast<float>(y) + 0.5f;
        const float px0 = static_cast<float>(min_x) + 0.5f;
        float w0 = ((y1 - y2) * (px0 - x2) + (x2 - x1) * (py - y2)) * inv_denom;
        float w1 = ((y2 - y0) * (px0 - x2) + (x0 - x2) * (py - y2)) * inv_denom;
        for (int x = min_x; x <= max_x; ++x, w0 += dx0, w1 += dx1) {
            const float w2 = 1.0f - w0 - w1;
            if (w0 < -1e-4f || w1 < -1e-4f || w2 < -1e-4f) continue;
            if (use_z) {
                const float iz = w0 * iz0 + w1 * iz1 + w2 * iz2;
                const std::size_t zi = static_cast<std::size_t>(y) * static_cast<std::size_t>(width_) + static_cast<std::size_t>(x);
                if (iz <= depth_[zi]) continue;
                if (write_z) depth_[zi] = iz;
            }
            blend_pixel(x, y, color);
        }
    }
}

void Canvas::fill_triangle_lit(
    const LitVertex& v0,
    const LitVertex& v1,
    const LitVertex& v2,
    const TriangleShading& shading) {
    const float denom = (v1.y - v2.y) * (v0.x - v2.x) + (v2.x - v1.x) * (v0.y - v2.y);
    if (std::abs(denom) < 1e-6f) return;
    const float inv_denom = 1.0f / denom;

    const float f_min_x = std::floor(std::min({v0.x, v1.x, v2.x}));
    const float f_max_x = std::ceil(std::max({v0.x, v1.x, v2.x}));
    const float f_min_y = std::floor(std::min({v0.y, v1.y, v2.y}));
    const float f_max_y = std::ceil(std::max({v0.y, v1.y, v2.y}));
    if (!std::isfinite(f_min_x) || !std::isfinite(f_max_x) ||
        !std::isfinite(f_min_y) || !std::isfinite(f_max_y)) {
        return;
    }
    if (f_max_x < 0.0f || f_min_x > static_cast<float>(width_ - 1) ||
        f_max_y < 0.0f || f_min_y > static_cast<float>(height_ - 1)) {
        return;
    }
    const int min_x = static_cast<int>(std::clamp(f_min_x, 0.0f, static_cast<float>(width_ - 1)));
    const int max_x = static_cast<int>(std::clamp(f_max_x, 0.0f, static_cast<float>(width_ - 1)));
    const int min_y = static_cast<int>(std::clamp(f_min_y, 0.0f, static_cast<float>(height_ - 1)));
    const int max_y = static_cast<int>(std::clamp(f_max_y, 0.0f, static_cast<float>(height_ - 1)));

    const bool use_z = !depth_.empty();
    const bool write_z = use_z && (shading.base_color.a == 255);
    const bool persp = shading.perspective;
    const bool has_tex = !shading.is_rail && shading.texture.valid();

    const float lx = shading.light_dir[0];
    const float ly = shading.light_dir[1];
    const float lz = shading.light_dir[2];

    float hx = lx + shading.view_dir[0];
    float hy = ly + shading.view_dir[1];
    float hz = lz + shading.view_dir[2];
    const float hlen = std::sqrt(hx * hx + hy * hy + hz * hz);
    if (hlen > 1e-6f) {
        hx /= hlen;
        hy /= hlen;
        hz /= hlen;
    } else {
        hx = 0.0f;
        hy = 1.0f;
        hz = 0.0f;
    }

    const float fnx = shading.flat_normal[0];
    const float fny = shading.flat_normal[1];
    const float fnz = shading.flat_normal[2];
    const float flat_ndotl = std::abs(fnx * lx + fny * ly + fnz * lz);
    const float flat_shade = (persp ? 0.50f : 0.55f) + (persp ? 0.50f : 0.45f) * flat_ndotl;

    // Pre-divide attributes by z (= multiply by inv_z) when perspective is enabled.
    const float iz0 = persp ? v0.z_or_inv_z : 1.0f;
    const float iz1 = persp ? v1.z_or_inv_z : 1.0f;
    const float iz2 = persp ? v2.z_or_inv_z : 1.0f;
    const float u0 = v0.u * iz0, u1 = v1.u * iz1, u2 = v2.u * iz2;
    const float vt0 = v0.v * iz0, vt1 = v1.v * iz1, vt2 = v2.v * iz2;
    const float nx0 = v0.nx * iz0, nx1 = v1.nx * iz1, nx2 = v2.nx * iz2;
    const float ny0 = v0.ny * iz0, ny1 = v1.ny * iz1, ny2 = v2.ny * iz2;
    const float nz0 = v0.nz * iz0, nz1 = v1.nz * iz1, nz2 = v2.nz * iz2;

    const float dx0 = (v1.y - v2.y) * inv_denom;
    const float dx1 = (v2.y - v0.y) * inv_denom;

    for (int y = min_y; y <= max_y; ++y) {
        const float py = static_cast<float>(y) + 0.5f;
        const float px0 = static_cast<float>(min_x) + 0.5f;
        float w0 = ((v1.y - v2.y) * (px0 - v2.x) + (v2.x - v1.x) * (py - v2.y)) * inv_denom;
        float w1 = ((v2.y - v0.y) * (px0 - v2.x) + (v0.x - v2.x) * (py - v2.y)) * inv_denom;
        for (int x = min_x; x <= max_x; ++x, w0 += dx0, w1 += dx1) {
            const float w2 = 1.0f - w0 - w1;
            if (w0 < -1e-4f || w1 < -1e-4f || w2 < -1e-4f) continue;
            const float dval = w0 * v0.z_or_inv_z + w1 * v1.z_or_inv_z + w2 * v2.z_or_inv_z;
            const std::size_t zi = static_cast<std::size_t>(y) * static_cast<std::size_t>(width_) + static_cast<std::size_t>(x);
            if (use_z) {
                if (persp || inv_depth_) {
                    if (dval <= depth_[zi]) continue;
                } else {
                    if (dval >= depth_[zi]) continue;
                }
            }

            float inv_iz = 1.0f;
            if (persp) {
                if (dval <= 1e-9f) continue;
                inv_iz = 1.0f / dval;
            }

            float nx = fnx, ny = fny, nz = fnz;
            if (shading.smooth_normals) {
                nx = (w0 * nx0 + w1 * nx1 + w2 * nx2) * inv_iz;
                ny = (w0 * ny0 + w1 * ny1 + w2 * ny2) * inv_iz;
                nz = (w0 * nz0 + w1 * nz1 + w2 * nz2) * inv_iz;
                const float nlen = std::sqrt(nx * nx + ny * ny + nz * nz);
                if (nlen > 1e-6f) {
                    nx /= nlen;
                    ny /= nlen;
                    nz /= nlen;
                } else {
                    nx = fnx;
                    ny = fny;
                    nz = fnz;
                }
            }

            float r = 0.0f, g = 0.0f, b = 0.0f;
            if (shading.is_rail) {
                const float ndotl = std::abs(nx * lx + ny * ly + nz * lz);
                const float ndoth = std::abs(nx * hx + ny * hy + nz * hz);
                const float diff = 0.45f + 0.55f * ndotl;
                const float spec = 220.0f * std::pow(ndoth, 24.0f);
                r = static_cast<float>(shading.base_color.r) * diff + spec;
                g = static_cast<float>(shading.base_color.g) * diff + spec;
                b = static_cast<float>(shading.base_color.b) * diff + spec;
            } else {
                const float shade = shading.smooth_normals
                    ? ((persp ? 0.50f : 0.55f) + (persp ? 0.50f : 0.45f) * std::abs(nx * lx + ny * ly + nz * lz))
                    : flat_shade;
                float br = static_cast<float>(shading.base_color.r);
                float bg = static_cast<float>(shading.base_color.g);
                float bb = static_cast<float>(shading.base_color.b);
                if (has_tex) {
                    const float u = (w0 * u0 + w1 * u1 + w2 * u2) * inv_iz;
                    const float v = (w0 * vt0 + w1 * vt1 + w2 * vt2) * inv_iz;
                    const float uf = u - std::floor(u);
                    const float vf = v - std::floor(v);
                    int tx = static_cast<int>(uf * static_cast<float>(shading.texture.width)) % shading.texture.width;
                    int ty = static_cast<int>(vf * static_cast<float>(shading.texture.height)) % shading.texture.height;
                    if (tx < 0) tx += shading.texture.width;
                    if (ty < 0) ty += shading.texture.height;
                    const std::size_t tidx =
                        (static_cast<std::size_t>(ty) * static_cast<std::size_t>(shading.texture.width) +
                         static_cast<std::size_t>(tx)) *
                        static_cast<std::size_t>(shading.texture.channels);
                    br = static_cast<float>(shading.texture.pixels[tidx + 0]);
                    bg = static_cast<float>(shading.texture.pixels[tidx + 1]);
                    bb = static_cast<float>(shading.texture.pixels[tidx + 2]);
                }
                r = br * shade;
                g = bg * shade;
                b = bb * shade;
            }

            if (write_z) depth_[zi] = dval;
            blend_pixel(x, y, Rgba{
                static_cast<uint8_t>(std::clamp(r, 0.0f, 255.0f)),
                static_cast<uint8_t>(std::clamp(g, 0.0f, 255.0f)),
                static_cast<uint8_t>(std::clamp(b, 0.0f, 255.0f)),
                shading.base_color.a,
            });
        }
    }
}

void Canvas::draw_text(int x, int y, std::string_view text, Rgba color, int scale) {
    scale = std::max(1, scale);
    int cx = x;
    for (char ch : text) {
        const auto rows = glyph_for(ch);
        for (int r = 0; r < 7; ++r) {
            for (int c = 0; c < 5; ++c) {
                if (rows[static_cast<std::size_t>(r)] & (1u << (4 - c))) {
                    fill_rect(cx + c * scale, y + r * scale,
                              cx + (c + 1) * scale - 1, y + (r + 1) * scale - 1, color);
                }
            }
        }
        cx += 6 * scale;
    }
}

void Canvas::blit(const Canvas& src, int dst_x, int dst_y) {
    for (int y = 0; y < src.height_; ++y) {
        const int ty = dst_y + y;
        if (ty < 0 || ty >= height_) continue;
        for (int x = 0; x < src.width_; ++x) {
            const int tx = dst_x + x;
            if (tx < 0 || tx >= width_) continue;
            blend_pixel(tx, ty, src.get_pixel(x, y));
        }
    }
}

void Canvas::write_png(const std::filesystem::path& path) const {
    if (empty()) throw std::runtime_error("cannot write empty Canvas to PNG");
    if (path.has_parent_path()) std::filesystem::create_directories(path.parent_path());
    const int ok = stbi_write_png(
        path.string().c_str(), width_, height_, 4, pixels_.data(), width_ * 4);
    if (!ok) throw std::runtime_error("stbi_write_png failed for: " + path.string());
}

Canvas Canvas::read_png(const std::filesystem::path& path) {
    int w = 0, h = 0, comp = 0;
    std::unique_ptr<unsigned char, decltype(&stbi_image_free)> raw(
        stbi_load(path.string().c_str(), &w, &h, &comp, 4),
        &stbi_image_free);
    if (!raw) throw std::runtime_error("stbi_load failed for: " + path.string());
    Canvas c(w, h);
    std::memcpy(c.pixels_.data(), raw.get(), static_cast<std::size_t>(w) * static_cast<std::size_t>(h) * 4u);
    return c;
}

ImageDiff compare_canvases(const Canvas& a, const Canvas& b, uint8_t channel_threshold) {
    if (a.width() != b.width() || a.height() != b.height()) {
        throw std::invalid_argument("compare_canvases requires identical image dimensions");
    }
    ImageDiff out;
    out.width = static_cast<std::size_t>(a.width());
    out.height = static_cast<std::size_t>(a.height());
    const std::size_t total = out.width * out.height;
    if (total == 0) return out;

    double sum_diff = 0.0;
    const auto& pa = a.pixels();
    const auto& pb = b.pixels();
    for (std::size_t i = 0; i < total; ++i) {
        int max_c = 0;
        for (std::size_t c = 0; c < 3; ++c) {
            const int d = std::abs(static_cast<int>(pa[i * 4 + c]) - static_cast<int>(pb[i * 4 + c]));
            max_c = std::max(max_c, d);
            sum_diff += static_cast<double>(d);
        }
        if (max_c > channel_threshold) ++out.diff_pixels;
        out.max_abs_diff = std::max(out.max_abs_diff, static_cast<double>(max_c));
    }
    out.mean_abs_diff = sum_diff / static_cast<double>(total * 3);
    out.diff_fraction = static_cast<double>(out.diff_pixels) / static_cast<double>(total);
    return out;
}

Canvas build_contact_sheet(
    const std::vector<std::pair<std::string, Canvas>>& panels,
    int columns,
    int padding) {
    if (panels.empty()) return Canvas(64, 64);
    columns = std::max(1, columns);
    int tile_w = 0, tile_h = 0;
    for (const auto& [_, c] : panels) {
        tile_w = std::max(tile_w, c.width());
        tile_h = std::max(tile_h, c.height());
    }
    const int label_h = 20;
    const int rows = (static_cast<int>(panels.size()) + columns - 1) / columns;
    const int total_w = padding + columns * (tile_w + padding);
    const int total_h = padding + rows * (tile_h + label_h + padding);
    Canvas sheet(total_w, total_h, {12, 16, 22, 255});

    for (std::size_t i = 0; i < panels.size(); ++i) {
        const int r = static_cast<int>(i) / columns;
        const int c = static_cast<int>(i) % columns;
        const int ox = padding + c * (tile_w + padding);
        const int oy = padding + r * (tile_h + label_h + padding);
        sheet.draw_text(ox + 2, oy + 4, panels[i].first, {220, 230, 240, 255}, 1);
        sheet.blit(panels[i].second, ox, oy + label_h);
    }
    return sheet;
}

} // namespace btk::view
