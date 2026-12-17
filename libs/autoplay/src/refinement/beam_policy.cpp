#include "btk/autoplay/beam_policy.hpp"
#include "btk/core/types.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <utility>

namespace btk::autoplay {

std::vector<std::tuple<int, int, btk::runtime::Probe>> pick_beam_candidates(
    const std::vector<BeamChoice>& scored, int width) {
    if (scored.empty() || width <= 0) return {};
    const auto best = std::max_element(scored.begin(), scored.end(), [](const auto& a, const auto& b) {
        return a.score < b.score;
    });
    const auto& top = *best;
    std::vector<std::tuple<int, int, btk::runtime::Probe>> chosen;
    chosen.reserve(std::min(scored.size(), static_cast<std::size_t>(width)));
    chosen.emplace_back(top.branch_idx, top.key_mask, top.probe);
    if (width == 1) return chosen;

    auto too_similar = [](const btk::runtime::Probe& p1, const btk::runtime::Probe& p2) {
        return p1.finished == p2.finished &&
               p1.checkpoints == p2.checkpoints &&
               btk::core::v_dist(p1.at, p2.at) < 1.2 &&
               btk::core::v_dist(p1.velocity, p2.velocity) < 0.06;
    };

    // The original stable line sort followed a stable score sort. Use the
    // score as the last tie-breaker and preserve input order for exact ties.
    auto by_alignment = [](const BeamChoice& a, const BeamChoice& b) {
        if (a.score.reached != b.score.reached) return a.score.reached;
        const double la = a.score.primary - 0.45 * a.offset;
        const double lb = b.score.primary - 0.45 * b.offset;
        if (la != lb) return la > lb;
        if (a.score.secondary != b.score.secondary) return a.score.secondary > b.score.secondary;
        return a.score.primary > b.score.primary;
    };
    auto competitive = [&](const BeamChoice& c) {
        return c.score.reached == top.score.reached && top.score.primary - c.score.primary <= 4.0;
    };

    if (width == 2) {
        // With one slot left, the per-parent cap (at least two) cannot bind.
        // Pick the earliest eligible pass, then its best aligned candidate.
        const bool multiple = std::any_of(scored.begin(), scored.end(), [&](const auto& c) {
            return c.branch_idx != top.branch_idx;
        });
        const BeamChoice* second = nullptr;
        int best_pass = 4;
        for (const auto& c : scored) {
            if (c.branch_idx == top.branch_idx && c.key_mask == top.key_mask) continue;
            int pass = 1;
            if (multiple) {
                if (too_similar(c.probe, top.probe)) pass = 3;
                else if (c.branch_idx == top.branch_idx || !competitive(c)) pass = 2;
            }
            if (!second || pass < best_pass || (pass == best_pass && by_alignment(c, *second))) {
                best_pass = pass;
                second = &c;
            }
        }
        if (second) chosen.emplace_back(second->branch_idx, second->key_mask, second->probe);
        return chosen;
    }

    std::set<std::pair<int, int>> seen_pairs;
    seen_pairs.emplace(top.branch_idx, top.key_mask);
    std::vector<std::size_t> by_line;
    by_line.reserve(scored.size() - 1);
    for (std::size_t i = 0; i < scored.size(); ++i) {
        if (&scored[i] != &top) by_line.push_back(i);
    }
    std::stable_sort(by_line.begin(), by_line.end(), [&](std::size_t a, std::size_t b) {
        return by_alignment(scored[a], scored[b]);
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

    std::map<int, int> parent_counts;
    parent_counts[top.branch_idx] = 1;
    const int parent_cap = std::max(2, static_cast<int>(std::ceil(static_cast<double>(width) / n_parents)));

    // Pass 1: one competitive non-similar child per unrepresented parent
    for (std::size_t idx : by_line) {
        if (static_cast<int>(chosen.size()) >= width) break;
        const auto& c = scored[idx];
        if (seen_pairs.contains({c.branch_idx, c.key_mask}) || parent_counts.contains(c.branch_idx)) continue;
        if (!competitive(c)) continue;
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
