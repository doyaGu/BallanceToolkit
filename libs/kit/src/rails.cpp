#include "btk/kit/rails.hpp"

#include <array>
#include <cmath>
#include <numbers>

namespace btk::kit {

namespace {

constexpr double kDeg2Rad = std::numbers::pi / 180.0;

std::vector<Ring> clean_run(const std::vector<Ring>& run) {
    std::vector<Ring> cleaned;
    cleaned.reserve(run.size());
    for (const auto& r : run) {
        if (!cleaned.empty()) {
            const auto& p = cleaned.back();
            if (btk::core::v_dist({p.x, p.y, p.z}, {r.x, r.y, r.z}) <= 1e-9 &&
                std::abs(p.dx - r.dx) <= 1e-9 &&
                std::abs(p.dz - r.dz) <= 1e-9 &&
                std::abs(p.frame_slope - r.frame_slope) <= 1e-9 &&
                std::abs(p.bank - r.bank) <= 1e-9 &&
                std::abs(p.gauge - r.gauge) <= 1e-9 &&
                std::abs(p.radius - r.radius) <= 1e-9) {
                continue;
            }
        }
        cleaned.push_back(r);
    }
    return cleaned;
}

struct TubeVertex {
    btk::core::Vec3d point{};
    btk::core::Vec3d normal{};
    double u = 0.0;
};

void emit_caps(btk::core::MeshBuilder& mesh, const std::vector<std::array<TubeVertex, 8>>& rings, const RailRun& path) {
    if (rings.size() < 2) return;
    auto cap_end = [&](const std::array<TubeVertex, 8>& ring, bool reverse_scan) {
        btk::core::Vec3d centre{0.0, 0.0, 0.0};
        for (const auto& v : ring) centre = btk::core::v_add(centre, v.point);
        centre = btk::core::v_scale(centre, 1.0 / 8.0);

        std::optional<btk::core::Vec3d> out;
        const std::size_t n = rings.size();
        for (std::size_t step = 1; step < n; ++step) {
            const std::size_t idx = reverse_scan ? (n - 1 - step) : step;
            btk::core::Vec3d inside{0.0, 0.0, 0.0};
            for (const auto& v : rings[idx]) inside = btk::core::v_add(inside, v.point);
            inside = btk::core::v_scale(inside, 1.0 / 8.0);
            const auto delta = btk::core::v_sub(centre, inside);
            const double len = btk::core::v_len(delta);
            if (len > 1e-9) {
                out = btk::core::v_scale(delta, 1.0 / len);
                break;
            }
        }
        if (!out.has_value()) return;
        for (std::size_t k = 0; k < 8; ++k) {
            const auto& a = ring[k].point;
            const auto& b = ring[(k + 1) % 8].point;
            mesh.add_triangle(
                "Rail",
                *out,
                {centre, {0.5, 0.5}, *out},
                {a, {0.0, 0.0}, *out},
                {b, {1.0, 0.0}, *out});
        }
    };
    if (path.cap_start) cap_end(rings.front(), false);
    if (path.cap_end) cap_end(rings.back(), true);
}

void emit_tube(btk::core::MeshBuilder& mesh, const RailRun& path, double side) {
    const auto run = clean_run(path.rings);
    if (run.size() < 2) return;
    std::vector<std::array<TubeVertex, 8>> rings;
    std::vector<double> vs;
    rings.reserve(run.size());
    vs.reserve(run.size());

    double along = 0.0;
    for (std::size_t k = 0; k < run.size(); ++k) {
        const auto& r = run[k];
        if (k > 0) {
            const auto& p = run[k - 1];
            along += btk::core::v_dist({p.x, p.y, p.z}, {r.x, r.y, r.z});
        }
        const auto [right, up] = r.axes();
        const auto centre = btk::core::v_add({r.x, r.y, r.z}, btk::core::v_scale(right, side * r.gauge / 2.0));
        std::array<TubeVertex, 8> ring{};
        for (std::size_t i = 0; i < 8; ++i) {
            const double a = 45.0 * static_cast<double>(i);
            const double ca = std::cos(a * kDeg2Rad);
            const double sa = std::sin(a * kDeg2Rad);
            const btk::core::Vec3d normal{
                right.x * side * ca + up.x * sa,
                right.y * side * ca + up.y * sa,
                right.z * side * ca + up.z * sa,
            };
            ring[i] = {btk::core::v_add(centre, btk::core::v_scale(normal, r.radius)), normal, a / 360.0};
        }
        rings.push_back(ring);
        vs.push_back((path.distance_offset + along * path.distance_scale) / kRailRepeat);
    }

    emit_caps(mesh, rings, path);
    for (std::size_t s = 0; s + 1 < rings.size(); ++s) {
        const auto& ra = rings[s];
        const auto& rb = rings[s + 1];
        const double va = vs[s];
        const double vb = vs[s + 1];
        for (std::size_t i = 0; i < 8; ++i) {
            const std::size_t j = (i + 1) % 8;
            const double next_u = j == 0 ? 1.0 : ra[j].u;
            const std::array<btk::core::MeshCorner, 4> quad = {{
                {ra[i].point, {ra[i].u, va}, ra[i].normal},
                {ra[j].point, {next_u, va}, ra[j].normal},
                {rb[j].point, {next_u, vb}, rb[j].normal},
                {rb[i].point, {rb[i].u, vb}, rb[i].normal},
            }};
            mesh.add_triangle("Rail", *quad[0].normal, quad[0], quad[1], quad[2]);
            mesh.add_triangle("Rail", *quad[0].normal, quad[0], quad[2], quad[3]);
        }
    }
}

void emit_beam(btk::core::MeshBuilder& mesh, const RailRun& path) {
    const auto run = clean_run(path.rings);
    if (run.size() < 2) return;
    std::vector<std::array<TubeVertex, 8>> rings;
    std::vector<double> vs;
    rings.reserve(run.size());
    vs.reserve(run.size());

    double along = 0.0;
    for (std::size_t k = 0; k < run.size(); ++k) {
        const auto& r = run[k];
        if (k > 0) {
            const auto& p = run[k - 1];
            along += btk::core::v_dist({p.x, p.y, p.z}, {r.x, r.y, r.z});
        }
        const auto [right, up] = r.axes();
        std::array<TubeVertex, 8> ring{};
        for (std::size_t i = 0; i < 8; ++i) {
            const double a = 22.5 + 45.0 * static_cast<double>(i);
            const double ca = std::cos(a * kDeg2Rad);
            const double sa = std::sin(a * kDeg2Rad);
            const btk::core::Vec3d normal{
                right.x * ca + up.x * sa,
                right.y * ca + up.y * sa,
                right.z * ca + up.z * sa,
            };
            ring[i] = {btk::core::v_add({r.x, r.y, r.z}, btk::core::v_scale(normal, r.radius)), normal, a / 360.0};
        }
        rings.push_back(ring);
        vs.push_back((path.distance_offset + along * path.distance_scale) / kRailRepeat);
    }

    emit_caps(mesh, rings, path);
    for (std::size_t s = 0; s + 1 < rings.size(); ++s) {
        const auto& ra = rings[s];
        const auto& rb = rings[s + 1];
        const double va = vs[s];
        const double vb = vs[s + 1];
        for (std::size_t i = 0; i < 8; ++i) {
            const std::size_t j = (i + 1) % 8;
            const double next_u = j == 0 ? 1.0 : ra[j].u;
            const std::array<btk::core::MeshCorner, 4> quad = {{
                {ra[i].point, {ra[i].u, va}, ra[i].normal},
                {ra[j].point, {next_u, va}, ra[j].normal},
                {rb[j].point, {next_u, vb}, rb[j].normal},
                {rb[i].point, {rb[i].u, vb}, rb[i].normal},
            }};
            mesh.add_triangle("Rail", *quad[0].normal, quad[0], quad[1], quad[2]);
            mesh.add_triangle("Rail", *quad[0].normal, quad[0], quad[2], quad[3]);
        }
    }
}

} // namespace

std::pair<btk::core::Vec3d, btk::core::Vec3d> Ring::axes() const noexcept {
    const double c = std::cos(bank * kDeg2Rad);
    const double s = std::sin(bank * kDeg2Rad);
    const double y = 1 / std::hypot(1., frame_slope);
    const double f = -frame_slope * y;
    return {
        btk::core::Vec3d{dz*c + dx*f*s, y*s, -dx*c + dz*f*s},
        btk::core::Vec3d{-dz*s + dx*f*c, y*c, dx*s + dz*f*c},
    };
}

btk::core::MeshBuilder Rails::build_mesh() const {
    btk::core::MeshBuilder mesh;
    for (const auto& run : runs) {
        if (run.is_beam) {
            emit_beam(mesh, run);
        } else {
            emit_tube(mesh, run, -1.0);
            emit_tube(mesh, run, 1.0);
        }
    }
    return mesh;
}

void Rails::write(const std::filesystem::path& path) const {
    build_mesh().write_obj(path);
}

std::vector<Ring> rail_bend(
    double x,
    double y,
    double z,
    std::pair<int, int> dir,
    std::pair<int, int> side,
    double drop) {
    const double cx = x + side.first * kRailBendRadius;
    const double cz = z + side.second * kRailBendRadius;
    const int steps = static_cast<int>(std::llround(90.0 / kRailBendStep));
    std::vector<Ring> rings;
    rings.reserve(static_cast<std::size_t>(steps + 1));
    for (int k = 0; k <= steps; ++k) {
        const double t = static_cast<double>(k) * kRailBendStep * kDeg2Rad;
        const double c = std::cos(t);
        const double s = std::sin(t);
        const double px = cx - side.first * kRailBendRadius * c + dir.first * kRailBendRadius * s;
        const double pz = cz - side.second * kRailBendRadius * c + dir.second * kRailBendRadius * s;
        rings.push_back(Ring{
            px,
            y - drop * static_cast<double>(k) / static_cast<double>(steps),
            pz,
            dir.first * c + side.first * s,
            dir.second * c + side.second * s,
        });
    }
    return rings;
}

double rail_height_back(const std::vector<Ring>& run, double back) noexcept {
    if (run.empty()) return 0.0;
    double left = back;
    for (std::size_t i = run.size(); i-- > 1;) {
        const auto& b = run[i];
        const auto& a = run[i - 1];
        const double step = std::hypot(b.x - a.x, b.z - a.z);
        if (step >= left) {
            return b.y + (a.y - b.y) * (step > 0.0 ? (left / step) : 0.0);
        }
        left -= step;
    }
    return run[0].y;
}

} // namespace btk::kit
