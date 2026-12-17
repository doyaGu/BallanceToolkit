#pragma once

#include "btk/autoplay/explore.hpp"
#include "btk/autoplay/modules.hpp"
#include "btk/autoplay/runner.hpp"
#include "btk/autoplay/space.hpp"
#include "btk/autoplay/terrain.hpp"
#include "btk/core/nmo.hpp"
#include "btk/extract/scene.hpp"

#include <filesystem>
#include <functional>
#include <optional>
#include <string>
#include <vector>

namespace btk::autoplay {

struct ExploreSectorResult {
    int sector = 1;
    std::string ball;
    std::optional<Outcome> outcome;
    std::vector<std::string> attempts;
    std::optional<btk::core::Vec3d> failed_at;

    bool passed() const noexcept { return outcome.has_value() && outcome->done(); }
};

/// Sector-by-sector blind level explorer matching `ballance.autoplay.level.LevelExplorer`.
class LevelExplorer {
public:
    LevelExplorer(
        btk::core::Nmo nmo,
        std::filesystem::path game,
        std::filesystem::path level_nmo,
        std::filesystem::path work,
        std::string start_ball = "Wood",
        int workers = 12,
        std::function<void(const std::string&)> log = nullptr);

    std::vector<ExploreSectorResult> play(const std::optional<std::vector<int>>& sectors = std::nullopt);
    ExploreSectorResult play_sector(int sector, const std::string& ball);

    std::size_t sector_count() const noexcept { return std::min(resets_.size(), goals_.size()); }
    std::size_t patch_count() const noexcept { return parts_.members.size(); }
    std::size_t link_count() const noexcept { return links_.size(); }

private:
    std::map<std::string, Node> trafos_of(const Terrain& g) const;
    void remake_world();

    btk::core::Nmo nmo_;
    std::filesystem::path game_;
    std::filesystem::path level_nmo_;
    std::filesystem::path work_;
    std::string start_ball_;
    int workers_ = 12;
    std::function<void(const std::string&)> log_;

    std::vector<btk::extract::SceneObject> scene_;
    std::vector<btk::extract::SceneObject> parts_placed_;
    std::vector<btk::core::Vec3d> loose_boxes_;
    std::vector<btk::core::Vec3d> lifts_;
    Terrain ground_;
    Patches parts_;
    std::vector<ExploreLink> links_;
    Runner runner_;
    std::unique_ptr<Explorer> explorer_;
    std::vector<std::string> resets_;
    std::vector<std::string> goals_;
};

} // namespace btk::autoplay
