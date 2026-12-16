#pragma once

#include "btk/autoplay/guide.hpp"
#include "btk/autoplay/modules.hpp"
#include "btk/core/nmo.hpp"
#include "btk/extract/scene.hpp"

#include <filesystem>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace btk::autoplay {

struct MarkerInfo {
    std::string id;
    std::string kind; // "checkpoint" or "finish"
    btk::core::Vec3d target{};
    int sector = 1;
};

/// Lazy, per-level navigation inputs shared by solving and policy training.
/// No simulation handles, search policy or mutable branch state live here.
class LevelAnalysis {
public:
    LevelAnalysis(btk::core::Nmo nmo, std::filesystem::path game,
                  std::filesystem::path level, const std::filesystem::path& work);

    const std::filesystem::path& path() const noexcept { return level_path_; }
    const std::filesystem::path& game() const noexcept { return game_; }
    const btk::core::Nmo& nmo() const noexcept { return nmo_; }

    const std::vector<btk::extract::SceneObject>& scene();
    const std::vector<btk::extract::SceneObject>& parts();
    const std::vector<FanField>& fans();
    const std::map<std::string, BridgeSwitch>& bridge_switches();
    const std::map<std::string, Pusher>& pushers();
    const std::map<std::string, std::pair<double, double>>& stack_axes();
    const Terrain& ground();
    const std::shared_ptr<Ways>& static_ways();
    const std::map<std::string, btk::core::Vec3d>& trafos();
    const std::vector<MarkerInfo>& markers();
    const std::vector<std::string>& goals();

private:
    btk::core::Nmo nmo_;
    std::filesystem::path game_;
    std::filesystem::path level_path_;
    // Lazy cached static level analysis
    std::optional<std::vector<btk::extract::SceneObject>> scene_cache_;
    std::optional<std::vector<btk::extract::SceneObject>> parts_cache_;
    std::optional<std::vector<FanField>> fans_cache_;
    std::optional<std::map<std::string, BridgeSwitch>> switches_cache_;
    std::optional<std::map<std::string, Pusher>> pushers_cache_;
    std::optional<std::map<std::string, std::pair<double, double>>> stack_axes_cache_;
    std::optional<Terrain> ground_cache_;
    std::shared_ptr<Ways> static_ways_cache_;
    std::optional<std::map<std::string, btk::core::Vec3d>> trafos_cache_;
    std::optional<std::vector<MarkerInfo>> markers_cache_;
    std::optional<std::vector<std::string>> goals_cache_;
};

} // namespace btk::autoplay
