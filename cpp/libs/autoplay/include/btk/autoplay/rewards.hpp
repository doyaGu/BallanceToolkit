#pragma once

#include "btk/extract/scene.hpp"
#include "btk/runtime/control.hpp"

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

namespace btk::autoplay {

struct Reward {
    btk::core::Vec3d at;
    int sector;
    bool life;
    uint64_t bit;
};

struct RewardMask {
    uint64_t hit = 0;
    // Three bit planes encode 0..6 collected followers per master frame.
    std::array<uint64_t, 3> pieces{};
    bool valid = false;
    bool operator==(const RewardMask&) const = default;
};

struct RewardPlan {
    std::vector<Reward> items;
    bool complete = true;

    static RewardPlan from_scene(const std::vector<btk::extract::SceneObject>& scene);
    // Requires unique scene matches, all followers and settled life credits.
    bool collected_all(const runtime::State& state) const;
    RewardMask mask(const runtime::State& state) const;
    // Optimistic Energy at the next checkpoint, excluding the constant level bonus.
    std::optional<int64_t> upper(const runtime::State& state, int sector, const RewardMask& got) const;
    std::optional<int64_t> upper(const runtime::State& state, int sector) const {
        return upper(state, sector, mask(state));
    }
    std::vector<Reward> order(int sector, const runtime::State& start, btk::core::Vec3d exit) const;
};

} // namespace btk::autoplay
