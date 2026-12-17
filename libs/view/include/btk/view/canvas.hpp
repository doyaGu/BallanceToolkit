#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

namespace btk::view {

struct Rgba {
    uint8_t r = 0;
    uint8_t g = 0;
    uint8_t b = 0;
    uint8_t a = 255;
};

struct ImageDiff {
    std::size_t width = 0;
    std::size_t height = 0;
    std::size_t diff_pixels = 0;
    double mean_abs_diff = 0.0;
    double max_abs_diff = 0.0;
    double diff_fraction = 0.0;
};

struct TextureView {
    const uint8_t* pixels = nullptr;
    int width = 0;
    int height = 0;
    int channels = 3;

    bool valid() const noexcept {
        return pixels != nullptr && width > 0 && height > 0 && (channels == 3 || channels == 4);
    }
};

struct LitVertex {
    float x = 0.0f;
    float y = 0.0f;
    float z_or_inv_z = 0.0f;
    float u = 0.0f;
    float v = 0.0f;
    float nx = 0.0f;
    float ny = 0.0f;
    float nz = 0.0f;
};

struct TriangleShading {
    Rgba base_color{130, 130, 130, 255};
    TextureView texture{};
    bool is_rail = false;
    bool smooth_normals = false;
    bool perspective = false;
    std::array<float, 3> flat_normal{0.0f, 1.0f, 0.0f};
    std::array<float, 3> light_dir{0.348155f, 0.795783f, -0.497365f};
    std::array<float, 3> view_dir{0.0f, 1.0f, 0.0f};
};

/// Fast RGBA software framebuffer with optional Z-buffer, vector primitives, bitmap text, and PNG I/O.
class Canvas {
public:
    Canvas() = default;
    Canvas(int width, int height, Rgba clear_color = {18, 22, 28, 255});

    int width() const noexcept { return width_; }
    int height() const noexcept { return height_; }
    bool empty() const noexcept { return width_ <= 0 || height_ <= 0; }
    const std::vector<uint8_t>& pixels() const noexcept { return pixels_; }
    std::vector<uint8_t>& pixels() noexcept { return pixels_; }
    const std::vector<float>& depth() const noexcept { return depth_; }
    std::vector<float>& depth() noexcept { return depth_; }

    void clear(Rgba color);
    void enable_depth();
    void clear_depth();
    void enable_inv_depth();
    void clear_inv_depth();
    bool is_inv_depth() const noexcept { return inv_depth_; }
    float depth_at(int x, int y) const noexcept;

    void set_pixel(int x, int y, Rgba color) noexcept;
    void blend_pixel(int x, int y, Rgba color) noexcept;
    Rgba get_pixel(int x, int y) const noexcept;

    void fill_rect(int x0, int y0, int x1, int y1, Rgba color);
    void draw_line(int x0, int y0, int x1, int y1, Rgba color, int thickness = 1);
    void fill_circle(int cx, int cy, int radius, Rgba color);
    void draw_circle(int cx, int cy, int radius, Rgba color, int thickness = 1);

    /// Rasterizes a screen-space triangle `(x, y, z)` using Z-buffer test if enabled.
    void fill_triangle_z(
        float x0, float y0, float z0,
        float x1, float y1, float z1,
        float x2, float y2, float z2,
        Rgba color);

    /// Rasterizes a screen-space triangle `(x, y, inv_z)` using 1/z depth test (larger inv_z = closer).
    void fill_triangle_inv_z(
        float x0, float y0, float iz0,
        float x1, float y1, float iz1,
        float x2, float y2, float iz2,
        Rgba color);

    /// Rasterizes a lit/textured/specular triangle with either ortho `z` or perspective `1/z` depth.
    void fill_triangle_lit(
        const LitVertex& v0,
        const LitVertex& v1,
        const LitVertex& v2,
        const TriangleShading& shading);

    /// Draws crisp 5x7 ASCII bitmap text at `(x, y)` scaled by `scale`.
    void draw_text(int x, int y, std::string_view text, Rgba color, int scale = 1);

    /// Blits `src` onto this canvas at `(dst_x, dst_y)`.
    void blit(const Canvas& src, int dst_x, int dst_y);

    void write_png(const std::filesystem::path& path) const;
    static Canvas read_png(const std::filesystem::path& path);

private:
    int width_ = 0;
    int height_ = 0;
    bool inv_depth_ = false;
    std::vector<uint8_t> pixels_;
    std::vector<float> depth_;
};

/// Computes pixelwise difference metrics between two identically-sized canvases.
ImageDiff compare_canvases(const Canvas& a, const Canvas& b, uint8_t channel_threshold = 4);

/// Combines multiple tiles into a labeled grid contact sheet.
Canvas build_contact_sheet(
    const std::vector<std::pair<std::string, Canvas>>& panels,
    int columns = 2,
    int padding = 12);

} // namespace btk::view
