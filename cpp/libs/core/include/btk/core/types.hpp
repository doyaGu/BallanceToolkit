#pragma once

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>

namespace btk::core {

struct Vec2d {
    double x = 0.0;
    double y = 0.0;

    constexpr bool operator==(const Vec2d&) const noexcept = default;
};

struct Vec2f {
    float x = 0.0f;
    float y = 0.0f;

    constexpr bool operator==(const Vec2f&) const noexcept = default;
};

struct Vec3d {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    constexpr bool operator==(const Vec3d&) const noexcept = default;
    constexpr double operator[](std::size_t i) const noexcept {
        return i == 0 ? x : (i == 1 ? y : z);
    }
    constexpr double& operator[](std::size_t i) noexcept {
        return i == 0 ? x : (i == 1 ? y : z);
    }
};

struct Vec3f {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;

    constexpr bool operator==(const Vec3f&) const noexcept = default;
    constexpr float operator[](std::size_t i) const noexcept {
        return i == 0 ? x : (i == 1 ? y : z);
    }
};

/// Row-major 4x4 Virtools world matrix (rows 0-2 axes, row 3 translation).
using Mat4d = std::array<double, 16>;
using Mat4f = std::array<float, 16>;

inline constexpr Mat4d kIdentityMat4d = {
    1.0, 0.0, 0.0, 0.0,
    0.0, 1.0, 0.0, 0.0,
    0.0, 0.0, 1.0, 0.0,
    0.0, 0.0, 0.0, 1.0,
};

struct Aabb3d {
    Vec3d lo{
        std::numeric_limits<double>::infinity(),
        std::numeric_limits<double>::infinity(),
        std::numeric_limits<double>::infinity(),
    };
    Vec3d hi{
        -std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity(),
    };

    void expand(Vec3d p) noexcept {
        lo.x = std::min(lo.x, p.x);
        lo.y = std::min(lo.y, p.y);
        lo.z = std::min(lo.z, p.z);
        hi.x = std::max(hi.x, p.x);
        hi.y = std::max(hi.y, p.y);
        hi.z = std::max(hi.z, p.z);
    }

    bool valid() const noexcept { return lo.x <= hi.x && lo.y <= hi.y && lo.z <= hi.z; }
};

/// Lexicographic ball index matching Guide's `_BALL_LEX = ('Paper', 'Stone', 'Wood')`.
enum class BallKind : uint8_t {
    Paper = 0,
    Stone = 1,
    Wood = 2,
};

inline constexpr std::array<BallKind, 3> kBallKindsCanonical = {
    BallKind::Wood, BallKind::Stone, BallKind::Paper,
};
inline constexpr std::array<BallKind, 3> kBallKindsLex = {
    BallKind::Paper, BallKind::Stone, BallKind::Wood,
};

inline constexpr std::string_view ball_kind_name(BallKind kind) noexcept {
    switch (kind) {
        case BallKind::Paper: return "Paper";
        case BallKind::Stone: return "Stone";
        case BallKind::Wood:  return "Wood";
    }
    return "Wood";
}

inline constexpr std::string_view ball_entity_name(BallKind kind) noexcept {
    switch (kind) {
        case BallKind::Paper: return "Ball_Paper";
        case BallKind::Stone: return "Ball_Stone";
        case BallKind::Wood:  return "Ball_Wood";
    }
    return "Ball_Wood";
}

inline std::optional<BallKind> normalize_ball_kind(std::string_view raw) noexcept {
    std::string lower;
    lower.reserve(raw.size());
    std::size_t start = 0;
    std::size_t end = raw.size();
    while (start < end && std::isspace(static_cast<unsigned char>(raw[start]))) ++start;
    while (end > start && std::isspace(static_cast<unsigned char>(raw[end - 1]))) --end;
    for (std::size_t i = start; i < end; ++i) {
        lower.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(raw[i]))));
    }
    if (lower == "wood" || lower == "ball_wood") return BallKind::Wood;
    if (lower == "stone" || lower == "ball_stone") return BallKind::Stone;
    if (lower == "paper" || lower == "ball_paper") return BallKind::Paper;
    return std::nullopt;
}

enum class DirName : uint8_t {
    PosX = 0,
    NegX = 1,
    PosZ = 2,
    NegZ = 3,
};

inline constexpr std::string_view dir_name_str(DirName d) noexcept {
    switch (d) {
        case DirName::PosX: return "+x";
        case DirName::NegX: return "-x";
        case DirName::PosZ: return "+z";
        case DirName::NegZ: return "-z";
    }
    return "+x";
}

inline constexpr std::pair<int, int> dir_vec(DirName d) noexcept {
    switch (d) {
        case DirName::PosX: return {1, 0};
        case DirName::NegX: return {-1, 0};
        case DirName::PosZ: return {0, 1};
        case DirName::NegZ: return {0, -1};
    }
    return {1, 0};
}

inline constexpr DirName opp_dir(DirName d) noexcept {
    switch (d) {
        case DirName::PosX: return DirName::NegX;
        case DirName::NegX: return DirName::PosX;
        case DirName::PosZ: return DirName::NegZ;
        case DirName::NegZ: return DirName::PosZ;
    }
    return DirName::NegX;
}

inline std::optional<DirName> dir_name_of(double dx, double dz) noexcept {
    if (dx > 0.5 && std::abs(dz) < 0.5) return DirName::PosX;
    if (dx < -0.5 && std::abs(dz) < 0.5) return DirName::NegX;
    if (dz > 0.5 && std::abs(dx) < 0.5) return DirName::PosZ;
    if (dz < -0.5 && std::abs(dx) < 0.5) return DirName::NegZ;
    return std::nullopt;
}

inline constexpr Vec3d v_add(Vec3d a, Vec3d b) noexcept {
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}
inline constexpr Vec3d v_sub(Vec3d a, Vec3d b) noexcept {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}
inline constexpr Vec3d v_scale(Vec3d v, double s) noexcept {
    return {v.x * s, v.y * s, v.z * s};
}
inline constexpr double v_dot(Vec3d a, Vec3d b) noexcept {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
inline constexpr Vec3d v_cross(Vec3d a, Vec3d b) noexcept {
    return {
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x,
    };
}
inline double v_len(Vec3d v) noexcept {
    return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
}
inline double v_dist(Vec3d a, Vec3d b) noexcept {
    return v_len(v_sub(a, b));
}
inline Vec3d v_unit(Vec3d v) noexcept {
    const double length = v_len(v);
    if (length < 1e-12) return {0.0, 0.0, 0.0};
    return {v.x / length, v.y / length, v.z / length};
}
inline constexpr Vec3d v_lerp(Vec3d a, Vec3d b, double t) noexcept {
    return {
        a.x + (b.x - a.x) * t,
        a.y + (b.y - a.y) * t,
        a.z + (b.z - a.z) * t,
    };
}
inline Vec3d v_turn_y(Vec3d v, double degrees) noexcept {
    constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
    const double rad = degrees * kDegToRad;
    const double c = std::cos(rad);
    const double s = std::sin(rad);
    return {v.x * c + v.z * s, v.y, -v.x * s + v.z * c};
}

/// Transform a point by Virtools row-major 4x4 matrix (matching ballance.core.nmo.place).
inline constexpr Vec3d place_point(const Mat4d& m, Vec3d p) noexcept {
    return {
        p.x * m[0] + p.y * m[4] + p.z * m[8] + m[12],
        p.x * m[1] + p.y * m[5] + p.z * m[9] + m[13],
        p.x * m[2] + p.y * m[6] + p.z * m[10] + m[14],
    };
}

/// Transform a direction vector by the upper-left 3x3 of Virtools matrix (matching nmo.turn).
inline constexpr Vec3d turn_vec(const Mat4d& m, Vec3d v) noexcept {
    return {
        v.x * m[0] + v.y * m[4] + v.z * m[8],
        v.x * m[1] + v.y * m[5] + v.z * m[9],
        v.x * m[2] + v.y * m[6] + v.z * m[10],
    };
}

struct Pose3D {
    Vec3d position{};
    Vec2d heading{1.0, 0.0};
    double grade = 0.0;
};

} // namespace btk::core
