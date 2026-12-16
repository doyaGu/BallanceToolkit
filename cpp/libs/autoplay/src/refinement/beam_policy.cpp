#include "btk/autoplay/beam_policy.hpp"
#include "btk/core/types.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <numeric>
#include <set>
#include <utility>

namespace btk::autoplay {

std::vector<std::tuple<int, int, btk::runtime::Probe>> pick_beam_candidates(
    const std::vector<BeamChoice>& scored, int width) {
    if (scored.empty() || width <= 0) return {};
    std::vector<std::size_t> order(scored.size());
    std::iota(order.begin(), order.end(), 0);
    std::stable_sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
        return scored[b].score < scored[a].score;
    });

    std::vector<std::tuple<int, int, btk::runtime::Probe>> chosen;
    std::set<std::pair<int, int>> seen_pairs;
    const auto& top = scored[order[0]];
    chosen.emplace_back(top.branch_idx, top.key_mask, top.probe);
    seen_pairs.emplace(top.branch_idx, top.key_mask);
    if (width == 1) return chosen;

    std::vector<std::size_t> by_line(order.begin() + 1, order.end());
    std::stable_sort(by_line.begin(), by_line.end(), [&](std::size_t a, std::size_t b) {
        const auto& ca = scored[a];
        const auto& cb = scored[b];
        if (ca.score.reached != cb.score.reached) return ca.score.reached && !cb.score.reached;
        const double la = ca.score.primary - 0.45 * ca.offset;
        const double lb = cb.score.primary - 0.45 * cb.offset;
        if (la != lb) return la > lb;
        return ca.score.secondary > cb.score.secondary;
    });

    std::set<int> parent_set;
    for (const auto& s : scored) parent_set.insert(s.branch_idx);
    const int n_parents = static_cast<int>(parent_set.size());
    if (n_parents <= 1) {
        for (std::size_t idx : by_line) {
            if (static_cast<int>(chosen.size()) >= width) break;
            const auto& c = scored[idx];
            if (!seen_pairs.emplace(c.branch_idx, c.key_mask).second) continue;
            chosen.emplace_back(c.branch_idx, c.key_mask, c.probe);
        }
        return chosen;
    }

    auto too_similar = [](const btk::runtime::Probe& p1, const btk::runtime::Probe& p2) {
        return p1.finished == p2.finished &&
               p1.checkpoints == p2.checkpoints &&
               btk::core::v_dist(p1.at, p2.at) < 1.2 &&
               btk::core::v_dist(p1.velocity, p2.velocity) < 0.06;
    };

    std::map<int, int> parent_counts;
    parent_counts[top.branch_idx] = 1;
    const int parent_cap = std::max(2, static_cast<int>(std::ceil(static_cast<double>(width) / n_parents)));

    // Pass 1: one competitive non-similar child per unrepresented parent
    for (std::size_t idx : by_line) {
        if (static_cast<int>(chosen.size()) >= width) break;
        const auto& c = scored[idx];
        if (seen_pairs.contains({c.branch_idx, c.key_mask}) || parent_counts.contains(c.branch_idx)) continue;
        if (c.score.reached != top.score.reached || top.score.primary - c.score.primary > 4.0) continue;
        bool sim_dup = false;
        for (const auto& ch : chosen) {
            if (too_similar(c.probe, std::get<2>(ch))) { sim_dup = true; break; }
        }
        if (sim_dup) continue;
        chosen.emplace_back(c.branch_idx, c.key_mask, c.probe);
        seen_pairs.emplace(c.branch_idx, c.key_mask);
        parent_counts[c.branch_idx] = 1;
    }

    // Pass 2: up to parent_cap non-similar children per parent
    for (std::size_t idx : by_line) {
        if (static_cast<int>(chosen.size()) >= width) break;
        const auto& c = scored[idx];
        if (seen_pairs.contains({c.branch_idx, c.key_mask}) || parent_counts[c.branch_idx] >= parent_cap) continue;
        bool sim_dup = false;
        for (const auto& ch : chosen) {
            if (too_similar(c.probe, std::get<2>(ch))) { sim_dup = true; break; }
        }
        if (sim_dup) continue;
        chosen.emplace_back(c.branch_idx, c.key_mask, c.probe);
        seen_pairs.emplace(c.branch_idx, c.key_mask);
        parent_counts[c.branch_idx] += 1;
    }

    // Pass 3: fill remaining slots
    for (std::size_t idx : by_line) {
        if (static_cast<int>(chosen.size()) >= width) break;
        const auto& c = scored[idx];
        if (!seen_pairs.emplace(c.branch_idx, c.key_mask).second) continue;
        chosen.emplace_back(c.branch_idx, c.key_mask, c.probe);
    }
    return chosen;
}

} // namespace btk::autoplay
