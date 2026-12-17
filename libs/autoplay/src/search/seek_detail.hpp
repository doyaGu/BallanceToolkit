#pragma once

#include "btk/autoplay/seek.hpp"

#include <cstdio>

namespace btk::autoplay::seek_detail {

inline SteerPoint make_sp(double x, double z) noexcept {
    SteerPoint p;
    p.x = x;
    p.z = z;
    return p;
}

inline std::string fmt_g(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%g", v == 0.0 ? 0.0 : v);
    return std::string(buf);
}

inline std::string fmt_0f(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.0f", v == 0.0 ? 0.0 : v);
    return std::string(buf);
}

inline btk::core::Vec3d mul_row_3x3(btk::core::Vec3d p, const btk::runtime::BodyAxes& m) noexcept {
    return {
        p.x * m[0] + p.y * m[3] + p.z * m[6],
        p.x * m[1] + p.y * m[4] + p.z * m[7],
        p.x * m[2] + p.y * m[5] + p.z * m[8],
    };
}

inline void close_sims_vec(const std::vector<std::shared_ptr<PoolSim>>& sims, bool defer = false) {
    if (sims.empty()) return;
    std::shared_ptr<SimPool> pool;
    for (const auto& s : sims) {
        if (s && !s->closed()) { pool = s->pool(); break; }
    }
    if (pool) {
        pool->close_many(sims, defer);
    }
}

} // namespace btk::autoplay::seek_detail
