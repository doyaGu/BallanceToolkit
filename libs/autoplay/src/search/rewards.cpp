#include "btk/autoplay/rewards.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <limits>
#include <string_view>

namespace btk::autoplay {

using btk::core::Vec3d;

namespace {
constexpr int kPointValue = 100;
constexpr int kPieceValue = 20;
constexpr int kPiecesPerPoint = 6;
constexpr auto kMaskBits = std::numeric_limits<uint64_t>::digits;

int reward_sector(const btk::extract::SceneObject& obj) {
    constexpr std::string_view prefix = "Sector_";
    int sector = 0;
    for (const auto& group : obj.groups) {
        if (!group.starts_with(prefix)) continue;
        if (sector != 0) return 0; // Ambiguous membership disables pruning.
        const auto end = group.data() + group.size();
        const auto result = std::from_chars(group.data() + prefix.size(), end, sector);
        if (result.ec != std::errc{} || result.ptr != end || sector <= 0) return 0;
    }
    return sector;
}

double distance(Vec3d a, Vec3d b) {
    return std::hypot(a.x - b.x, a.y - b.y, a.z - b.z);
}
} // namespace

RewardPlan RewardPlan::from_scene(const std::vector<btk::extract::SceneObject>& scene) {
    RewardPlan plan;
    for (const auto& obj : scene) {
        const bool life = obj.name.starts_with("P_Extra_Life");
        if (!life && !obj.name.starts_with("P_Extra_Point")) continue;
        const int sector = reward_sector(obj);
        const auto bit = plan.items.size() < kMaskBits ? uint64_t{1} << plan.items.size() : 0;
        if (!sector || !bit) plan.complete = false;
        plan.items.push_back({obj.at, sector, life, bit});
    }
    return plan;
}

bool RewardPlan::collected_all(const runtime::State& state) const {
    if (state.deaths || state.life_pending || !state.pickups || state.pickups->size() != items.size())
        return false;
    // Equal cardinality and a one-to-one match cover the whole scene.
    if (!mask(state).valid) return false;
    return std::all_of(state.pickups->begin(), state.pickups->end(), [](const auto& hit) {
        return hit.life || hit.pieces == kPiecesPerPoint;
    });
}

RewardMask RewardPlan::mask(const runtime::State& state) const {
    RewardMask result;
    if (!complete || !state.pickups) return result;
    for (const auto& hit : *state.pickups) {
        uint64_t bit = 0;
        for (const auto& r : items) {
            if (r.life != hit.life || distance(r.at, hit.at) > 0.1) continue;
            if (bit) return {};
            bit = r.bit;
        }
        if (!bit || (result.hit & bit)) return {};
        result.hit |= bit;
        for (unsigned i = 0; i < result.pieces.size(); ++i)
            if (hit.pieces & (1 << i)) result.pieces[i] |= bit;
    }
    result.valid = true;
    return result;
}

std::optional<int64_t> RewardPlan::upper(
    const runtime::State& state, int sector, const RewardMask& got) const {
    // A life enters the collection mask one step before it enters Energy.
    if (!got.valid || !state.pickups || !state.energy || state.deaths ||
        state.life_pending || state.checkpoints != sector - 1)
        return std::nullopt;
    // A sector stops at checkpoint activation. Assume free movement and
    // every outstanding follower paid out, even if already out of reach.
    // Energy already includes all paid pieces, including simultaneous hits.
    // Use the collection state only to bound remaining income.
    auto score = state.energy->score();
    for (const auto& r : items) {
        if (r.sector != sector || (got.hit & r.bit)) continue;
        score += r.life ? state.energy->life_bonus : kPointValue + kPieceValue * kPiecesPerPoint;
    }
    for (const auto& hit : *state.pickups)
        if (!hit.life) score += kPieceValue * (kPiecesPerPoint - hit.pieces);
    return score;
}

std::vector<Reward> RewardPlan::order(int sector, const runtime::State& start, Vec3d exit) const {
    const auto got = mask(start);
    if (!got.valid) return {};
    std::vector<Reward> todo;
    for (const auto& r : items)
        if (r.sector == sector && !(got.hit & r.bit)) todo.push_back(r);
    const auto n = todo.size();
    if (n < 2) return todo;
    // Checkpoints impose the inter-sector order. Minimize the complete
    // start -> pickups -> exit polyline within each sector. Distances guide
    // expansion only and are never used as an admissible time bound.
    if (n > 14) {
        Vec3d at = start.at;
        for (auto i = todo.begin(); i != todo.end(); ++i) {
            std::iter_swap(i, std::min_element(i, todo.end(), [&](const Reward& a, const Reward& b) {
                return distance(at, a.at) < distance(at, b.at);
            }));
            at = i->at;
        }
        return todo;
    }
    struct Path { double cost = std::numeric_limits<double>::infinity(); size_t prev = 0; };
    const size_t count = size_t{1} << n;
    std::vector<Path> dp(count * n);
    for (size_t i = 0; i < n; ++i)
        dp[(size_t{1} << i) * n + i].cost = distance(start.at, todo[i].at);
    for (size_t set = 1; set < count; ++set) {
        for (size_t i = 0; i < n; ++i) {
            if (!(set & (size_t{1} << i))) continue;
            for (size_t j = 0; j < n; ++j) {
                const size_t next = set | (size_t{1} << j);
                if (next == set) continue;
                auto& path = dp[next * n + j];
                const auto cost = dp[set * n + i].cost + distance(todo[i].at, todo[j].at);
                if (cost < path.cost) path = {cost, i};
            }
        }
    }
    size_t set = count - 1;
    Path best;
    for (size_t i = 0; i < n; ++i) {
        const auto cost = dp[set * n + i].cost + distance(todo[i].at, exit);
        if (cost < best.cost) best = {cost, i};
    }
    std::vector<Reward> route;
    while (set) {
        const auto i = best.prev;
        route.push_back(todo[i]);
        best = dp[set * n + i];
        set ^= size_t{1} << i;
    }
    std::reverse(route.begin(), route.end());
    return route;
}

} // namespace btk::autoplay
