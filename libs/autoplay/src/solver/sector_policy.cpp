#include "btk/autoplay/sector_policy.hpp"
#include "btk/autoplay/seek.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <unordered_set>

namespace btk::autoplay {

SectorSelection rank_sector_exits(const std::vector<SectorExit>& exits, int width) {
    SectorSelection selected;
    if (exits.empty()) return selected;
    if (width <= 0) {
        for (std::size_t i = 0; i < exits.size(); ++i) selected.discard.push_back(i);
        return selected;
    }

    std::vector<std::size_t> order(exits.size());
    for (std::size_t i = 0; i < exits.size(); ++i) order[i] = i;
    std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
        const auto ba = exits[a].remaining.breaks;
        const auto bb = exits[b].remaining.breaks;
        if (ba != bb) return ba < bb;
        if (exits[a].frame != exits[b].frame) return exits[a].frame < exits[b].frame;
        return exits[a].exit_speed > exits[b].exit_speed;
    });

    if (width == 1 || order.size() <= 1) {
        selected.keep.push_back(order.front());
        selected.discard.assign(order.begin() + 1, order.end());
        return selected;
    }

    const int best_breaks = exits[order[0]].remaining.breaks;
    const int best_frame = exits[order[0]].frame;
    const int limit = best_frame + kExitFrameMargin;
    std::vector<std::size_t> eligible;
    for (std::size_t idx : order) {
        const auto& c = exits[idx];
        if (c.frame <= limit ||
            (c.remaining.breaks == best_breaks &&
             c.ball != exits[order[0]].ball &&
             c.frame <= limit + kExitFrameMargin)) {
            eligible.push_back(idx);
        }
    }

    auto& kept_idx = selected.keep;
    kept_idx.push_back(eligible[0]);
    std::unordered_set<std::size_t> kept_set{eligible[0]};
    std::set<std::string_view> seen_balls{exits[eligible[0]].ball};

    std::vector<std::size_t> by_ball(eligible.begin() + 1, eligible.end());
    std::sort(by_ball.begin(), by_ball.end(), [&](std::size_t a, std::size_t b) {
        const auto ka = exits[a].remaining, kb = exits[b].remaining;
        if (ka < kb) return true;
        if (kb < ka) return false;
        if (exits[a].frame != exits[b].frame) return exits[a].frame < exits[b].frame;
        return exits[a].exit_speed > exits[b].exit_speed;
    });
    for (std::size_t idx : by_ball) {
        if (static_cast<int>(kept_idx.size()) >= width) break;
        if (!seen_balls.count(exits[idx].ball)) {
            kept_idx.push_back(idx);
            kept_set.insert(idx);
            seen_balls.insert(exits[idx].ball);
        }
    }

    std::vector<std::size_t> by_vel = eligible;
    std::sort(by_vel.begin(), by_vel.end(), [&](std::size_t a, std::size_t b) {
        const double pa = exits[a].exit_speed, pb = exits[b].exit_speed;
        if (pa != pb) return pa > pb;
        return exits[a].frame < exits[b].frame;
    });
    for (std::size_t idx : by_vel) {
        if (static_cast<int>(kept_idx.size()) >= width) break;
        if (kept_set.count(idx)) continue;
        const auto& cand = exits[idx];
        const double cproj = cand.exit_speed;
        bool dominated = false, distinct = true;
        for (std::size_t oi : kept_idx) {
            const auto& other = exits[oi];
            if (other.ball == cand.ball &&
                other.frame <= cand.frame &&
                other.exit_speed >= cproj - 0.08) {
                dominated = true;
                break;
            }
            if (other.ball == cand.ball &&
                std::abs(cproj - other.exit_speed) < 0.08) {
                distinct = false;
            }
        }
        if (!dominated && distinct) {
            kept_idx.push_back(idx);
            kept_set.insert(idx);
        }
    }

    for (std::size_t i = 0; i < exits.size(); ++i) {
        if (!kept_set.count(i)) selected.discard.push_back(i);
    }
    return selected;
}

} // namespace btk::autoplay
