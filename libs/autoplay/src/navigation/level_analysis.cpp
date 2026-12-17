#include "btk/autoplay/level_analysis.hpp"
#include "btk/autoplay/space.hpp"
#include "btk/extract/release.hpp"

#include <algorithm>
#include <stdexcept>

namespace btk::autoplay {

LevelAnalysis::LevelAnalysis(btk::core::Nmo nmo, std::filesystem::path game,
                             std::filesystem::path level, const std::filesystem::path& work)
    : nmo_(std::move(nmo)), game_(std::move(game)), level_path_(std::move(level)) {
    if (std::filesystem::is_directory(level_path_)) {
        std::filesystem::create_directories(work);
        const auto packed = std::filesystem::absolute(work / "solver-input.nmo");
        btk::extract::pack_release(level_path_, packed, nmo_);
        level_path_ = packed;
    }
}

const std::vector<btk::extract::SceneObject>& LevelAnalysis::scene() {
    if (!scene_cache_.has_value()) {
        scene_cache_ = btk::extract::load_scene(level_path_, nmo_, true);
    }
    return *scene_cache_;
}

const std::vector<btk::extract::SceneObject>& LevelAnalysis::parts() {
    if (!parts_cache_.has_value()) {
        parts_cache_ = ground_parts(level_path_, game_, nmo_, {}, true);
    }
    return *parts_cache_;
}

const std::vector<FanField>& LevelAnalysis::fans() {
    if (!fans_cache_.has_value()) {
        fans_cache_ = fan_fields(level_path_, game_, nmo_);
    }
    return *fans_cache_;
}

const std::map<std::string, BridgeSwitch>& LevelAnalysis::bridge_switches() {
    if (!switches_cache_.has_value()) {
        switches_cache_ = btk::autoplay::bridge_switches(level_path_, nmo_);
    }
    return *switches_cache_;
}

const std::map<std::string, Pusher>& LevelAnalysis::pushers() {
    if (!pushers_cache_.has_value()) {
        pushers_cache_ = module_pushers(level_path_, nmo_);
    }
    return *pushers_cache_;
}

const std::map<std::string, std::pair<double, double>>& LevelAnalysis::stack_axes() {
    if (!stack_axes_cache_.has_value()) {
        stack_axes_cache_ = btk::autoplay::stack_axes(level_path_, nmo_);
    }
    return *stack_axes_cache_;
}

const Terrain& LevelAnalysis::ground() {
    if (!ground_cache_.has_value()) {
        ground_cache_ = build_ground(scene(), parts());
    }
    return *ground_cache_;
}

const std::shared_ptr<Ways>& LevelAnalysis::static_ways() {
    if (!static_ways_cache_) {
        static_ways_cache_ = std::make_shared<Ways>(Ways::build(ground(), fans(), trafos()));
    }
    return static_ways_cache_;
}

const std::map<std::string, btk::core::Vec3d>& LevelAnalysis::trafos() {
    if (!trafos_cache_.has_value()) {
        std::map<std::string, btk::core::Vec3d> out;
        for (const auto& [name, at] : ground().marks) {
            if (name.starts_with("P_Trafo_")) out[name] = at;
        }
        trafos_cache_ = std::move(out);
    }
    return *trafos_cache_;
}

const std::vector<MarkerInfo>& LevelAnalysis::markers() {
    if (!markers_cache_.has_value()) {
        const auto& objs = scene();
        std::vector<const btk::extract::SceneObject*> cps;
        std::vector<const btk::extract::SceneObject*> ends;
        for (const auto& obj : objs) {
            if (obj.has_group("PC_Checkpoints") || obj.name.starts_with("PC_TwoFlames_")) {
                cps.push_back(&obj);
            }
            if (obj.has_group("PE_Levelende") || obj.name.starts_with("PE_Balloon_")) {
                ends.push_back(&obj);
            }
        }
        std::sort(cps.begin(), cps.end(), [](const auto* a, const auto* b) { return a->name < b->name; });
        if (ends.size() != 1) {
            throw std::runtime_error("level requires a unique PE_Levelende finish marker");
        }
        std::vector<MarkerInfo> ms;
        for (std::size_t i = 0; i < cps.size(); ++i) {
            ms.push_back(MarkerInfo{cps[i]->name, "checkpoint", cps[i]->at, static_cast<int>(i + 1)});
        }
        ms.push_back(MarkerInfo{ends[0]->name, "finish", ends[0]->at, static_cast<int>(cps.size() + 1)});
        markers_cache_ = std::move(ms);
    }
    return *markers_cache_;
}

const std::vector<std::string>& LevelAnalysis::goals() {
    if (!goals_cache_.has_value()) {
        // Ensure ground is built and register markers in ground.marks
        (void)ground();
        std::vector<std::string> gs;
        for (const auto& m : markers()) {
            ground_cache_->marks[m.id] = m.target;
            gs.push_back(m.id);
        }
        goals_cache_ = std::move(gs);
    }
    return *goals_cache_;
}

} // namespace btk::autoplay
