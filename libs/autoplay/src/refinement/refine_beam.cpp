#include "refine_detail.hpp"
#include "btk/autoplay/beam_policy.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace btk::autoplay {

using refine_detail::close_many_sims;

BeamProbeScore Refiner::score_probe(
    const btk::runtime::Probe& probe,
    double k,
    double end_k,
    btk::core::Vec3d target_at,
    btk::core::Vec3d target_vel,
    bool last,
    bool conservative,
    double speed_cap,
    std::optional<int> target_cp,
    std::optional<double> cp_k,
    std::optional<std::pair<double, double>> exit_dir,
    int branch_frame,
    int step_hold) const {
    if (probe.finished) {
        return BeamProbeScore{true, -static_cast<double>(probe.frame), probe.speed};
    }
    const auto [prog, off] = along_offset(probe.at, k);
    if (target_cp.has_value() && probe.checkpoints >= *target_cp) {
        const bool has_vel = std::abs(probe.velocity.x) > 1e-6 ||
                             std::abs(probe.velocity.y) > 1e-6 ||
                             std::abs(probe.velocity.z) > 1e-6;
        const double exit_vel = (exit_dir.has_value() && has_vel)
            ? (probe.velocity.x * exit_dir->first + probe.velocity.z * exit_dir->second)
            : probe.speed;
        if (cp_k.has_value() && prog > *cp_k + 3.0) {
            return BeamProbeScore{true, -static_cast<double>(branch_frame + step_hold), prog};
        }
        return BeamProbeScore{true, -static_cast<double>(probe.frame), exit_vel};
    }
    const double drop = std::max(0.0, road_y(prog) - probe.at.y - 2.5);
    const double excess_off = std::max(0.0, off - 3.0);
    if (conservative) {
        const double speed_excess = std::max(0.0, probe.speed - speed_cap);
        return BeamProbeScore{false, prog - 0.8 * off - 12.0 * drop - 8.0 * speed_excess, -off};
    }
    if (!last && end_k - k <= kRefineSeamZone / kRefineApart) {
        const bool near_seam = std::abs(prog - end_k) <= 4.0;
        const double pos_err = near_seam ? btk::core::v_dist(probe.at, target_at) : off;
        const bool has_vel = near_seam && (
            std::abs(probe.velocity.x) > 1e-6 || std::abs(probe.velocity.y) > 1e-6 || std::abs(probe.velocity.z) > 1e-6 ||
            std::abs(target_vel.x) > 1e-6 || std::abs(target_vel.y) > 1e-6 || std::abs(target_vel.z) > 1e-6);
        const double vel_err = has_vel ? btk::core::v_dist(probe.velocity, target_vel) : 0.0;
        const double score = prog - (kRefineSeamPosWeight * pos_err + kRefineSeamVelWeight * vel_err + 12.0 * drop);
        return BeamProbeScore{false, score, -pos_err};
    }
    return BeamProbeScore{false, prog - 1.5 * excess_off - 12.0 * drop, probe.speed};
}

std::vector<Refiner::Branch> Refiner::advance_beam(
    std::vector<Branch>& branches,
    const std::vector<std::tuple<int, int, btk::runtime::Probe>>& picks,
    int step_hold,
    bool bump_handoff) {
    std::map<int, std::size_t> last_use;
    for (std::size_t idx_p = 0; idx_p < picks.size(); ++idx_p) {
        last_use[std::get<0>(picks[idx_p])] = idx_p;
    }
    struct Staged {
        std::shared_ptr<PoolSim> child_sim;
        int key_mask = 0;
        int parent_idx = 0;
    };
    std::vector<Staged> staged;
    staged.reserve(picks.size());
    try {
        for (std::size_t idx_p = 0; idx_p < picks.size(); ++idx_p) {
            const int bi = std::get<0>(picks[idx_p]);
            const int key_mask = std::get<1>(picks[idx_p]);
            auto& parent = branches[static_cast<std::size_t>(bi)];
            auto child_sim = (last_use[bi] == idx_p) ? parent.sim : parent.sim->fork();
            staged.push_back(Staged{std::move(child_sim), key_mask, bi});
        }
        std::vector<std::shared_ptr<PoolSim>> unused;
        for (std::size_t bi = 0; bi < branches.size(); ++bi) {
            if (!last_use.contains(static_cast<int>(bi))) {
                unused.push_back(branches[bi].sim);
            }
        }
        close_many_sims(unused);

        if (!staged.empty()) {
            auto pool = staged[0].child_sim->pool();
            if (pool->workers() > 1) {
                std::vector<std::pair<std::shared_ptr<PoolSim>, std::string>> pairs;
                pairs.reserve(staged.size());
                for (const auto& s : staged) {
                    pairs.emplace_back(s.child_sim, "step " + std::to_string(step_hold) + " " + std::to_string(s.key_mask));
                }
                pool->submit_sims(pairs);
            } else {
                for (auto& s : staged) s.child_sim->send_step(step_hold, s.key_mask);
            }
        }
    } catch (...) {
        std::vector<std::shared_ptr<PoolSim>> cleanup;
        for (const auto& s : staged) cleanup.push_back(s.child_sim);
        close_many_sims(cleanup);
        throw;
    }

    std::vector<Branch> next_branches;
    next_branches.reserve(staged.size());
    for (auto& s : staged) {
        const auto& parent = branches[static_cast<std::size_t>(s.parent_idx)];
        auto keys = parent.keys;
        keys.push_back("step " + std::to_string(step_hold) + " " + std::to_string(s.key_mask));
        next_branches.push_back(Branch{
            std::move(s.child_sim),
            std::move(keys),
            parent.k,
            parent.best_k,
            parent.stalled,
            bump_handoff ? (parent.steps_since_handoff + 1) : parent.steps_since_handoff,
        });
    }
    return next_branches;
}

std::vector<BeamChoice> Refiner::score_branch_probes(
    int bi,
    const Branch& branch,
    const std::vector<btk::runtime::Probe>& tries,
    double end_k,
    btk::core::Vec3d target_at,
    btk::core::Vec3d target_vel,
    bool last,
    bool conservative,
    double speed_cap,
    std::optional<double> max_drop,
    std::optional<int> target_cp,
    std::optional<double> cp_k,
    std::optional<std::pair<double, double>> exit_dir,
    int step_hold) const {
    std::map<int, BeamChoice> best_by_key;
    const int branch_frame = branch.sim->state().frame;
    for (const auto& p : tries) {
        const auto [prog_p, off] = along_offset(p.at, branch.k);
        if (max_drop.has_value() && !p.finished && road_y(prog_p) - p.at.y > *max_drop) {
            continue;
        }
        const auto sc = score_probe(
            p, branch.k, end_k, target_at, target_vel, last, conservative,
            speed_cap, target_cp, cp_k, exit_dir, branch_frame, step_hold);
        auto it = best_by_key.find(p.keys);
        if (it == best_by_key.end() || it->second.score < sc) {
            best_by_key[p.keys] = BeamChoice{sc, off, bi, p.keys, p};
        }
    }
    std::vector<BeamChoice> out;
    out.reserve(best_by_key.size());
    for (auto& [_, c] : best_by_key) out.push_back(std::move(c));
    return out;
}

} // namespace btk::autoplay
