#pragma once

#include "btk/core/nmo.hpp"
#include "btk/core/types.hpp"
#include "btk/extract/scene.hpp"

#include <cmath>
#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace btk::autoplay {

inline constexpr std::string_view kModuleFan = "P_Modul_18";
inline constexpr std::string_view kModulePusher = "P_Modul_01";
inline constexpr std::string_view kModuleStoneStack = "P_Modul_34";
inline constexpr std::string_view kModuleSwitchBridge = "P_Modul_37";

struct Placed {
    std::string name;
    std::string kind;
    btk::core::Mat4d matrix = btk::core::kIdentityMat4d;
    std::optional<int> sector;

    btk::core::Vec3d at() const noexcept {
        return {matrix[12], matrix[13], matrix[14]};
    }
};

struct FanField {
    btk::core::Vec3d low{};
    btk::core::Vec3d high{};
};

struct BridgeSwitch {
    std::string part;
    btk::core::Vec3d pedal{};
    std::pair<double, double> towards{0.0, 0.0};

    bool opened(const std::optional<btk::core::Vec3d>& axes) const noexcept {
        if (!axes.has_value()) return false;
        return -(axes->x * towards.first + axes->z * towards.second) >= 0.997;
    }

    bool opened(const std::array<double, 9>& axes) const noexcept {
        return -(axes[0] * towards.first + axes[2] * towards.second) >= 0.997;
    }
};

struct Pusher {
    std::string part;
    std::pair<double, double> axis{0.0, 0.0};

    double travel(btk::core::Vec3d start, btk::core::Vec3d at) const noexcept {
        return (at.x - start.x) * axis.first + (at.z - start.z) * axis.second;
    }

    bool cleared(btk::core::Vec3d start, btk::core::Vec3d at) const noexcept {
        return std::abs(travel(start, at)) >= 2.5;
    }
};

struct CrateBarrier {
    btk::core::Vec3d stone{};
    std::pair<double, double> axis{0.0, 0.0};
};

using MovedPartsMap = std::map<std::pair<std::string, std::string>, btk::core::Vec3d>;

/// Loads and caches a mechanism template from `<game>/3D Entities/PH/<kind>.nmo`,
/// substituting hidden collision meshes (`_Coll?\d*_`) where present.
const std::vector<btk::extract::SceneObject>& module_template(
    const std::filesystem::path& game, const btk::core::Nmo& nmo, std::string_view kind);

/// Returns all mechanism/box/loose-ball placeholders placed in `level`.
std::vector<Placed> placed_modules(const std::filesystem::path& level, const btk::core::Nmo& nmo);

/// Places mechanism template parts in world space (optionally shifted by `moved` or including pushables).
std::vector<btk::extract::SceneObject> ground_parts(
    const std::filesystem::path& level,
    const std::filesystem::path& game,
    const btk::core::Nmo& nmo,
    const MovedPartsMap& moved = {},
    bool pushables = false);

std::vector<Placed> fan_modules(const std::filesystem::path& level, const btk::core::Nmo& nmo);

std::vector<FanField> fan_fields(
    const std::filesystem::path& level,
    const std::filesystem::path& game,
    const btk::core::Nmo& nmo);

std::map<std::string, Pusher> module_pushers(
    const std::filesystem::path& level, const btk::core::Nmo& nmo);

std::map<std::string, std::pair<double, double>> stack_axes(
    const std::filesystem::path& level, const btk::core::Nmo& nmo);

std::map<std::string, BridgeSwitch> bridge_switches(
    const std::filesystem::path& level, const btk::core::Nmo& nmo);

std::vector<CrateBarrier> crate_barriers(
    const std::vector<std::pair<std::string, btk::core::Vec3d>>& bodies);

void clear_template_cache();

} // namespace btk::autoplay
