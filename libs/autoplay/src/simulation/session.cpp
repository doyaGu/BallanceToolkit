#include "btk/autoplay/session.hpp"
#include <stdexcept>
#include <algorithm>
#include <cmath>
#include <vector>

namespace btk::autoplay {
TasSession::TasSession(const std::shared_ptr<PoolSim>& start) {
    if (!start || start->closed() || start->waiting() || start->state().frame < 1 || start->state().keys ||
        start->state().ball.empty())
        throw std::invalid_argument("expected settled neutral opening");
    first_ = start->state().frame;
    live_ = {start->fork(), std::make_shared<std::string>(1, char(0))};
}
void TasSession::step(int frames, int mask) {
    if (frames < 1 || frames > runtime::kMostFrames || mask < 0 || mask > 15 ||
        state().frame > 2000000 - frames || state().finished)
        throw std::invalid_argument("invalid TAS step");
    auto next = live_.sim->fork();
    const int elapsed = next->step(frames, mask).frame - state().frame;
    // A checkpoint can end a command before its requested number of ticks.
    if (elapsed <= 0 || elapsed > frames) throw std::runtime_error("unexpected step length");
    if (live_.keys.use_count() != 1) live_.keys = std::make_shared<std::string>(*live_.keys);
    live_.keys->append(elapsed, char(mask));
    live_.sim = std::move(next);
}
int TasSession::search(core::Vec3d target, int hold, int depth, int width) {
    if (!(v_len(target) < 1e7) || hold < 1 || hold > 300 || depth < 1 || depth > 64 || width < 1 ||
        width > 32 || state().finished || state().frame > 2000000 - hold * depth)
        throw std::invalid_argument("invalid search goal or budget");
    struct Candidate {
        std::shared_ptr<PoolSim> sim;
        std::string suffix;
        double cost;
    };
    const int masks[] = {0, 1, 2, 4, 8, 5, 6, 9, 10};
    std::vector<std::string> commands;
    for (int mask : masks)
        commands.push_back("step " + std::to_string(hold) + " " + std::to_string(mask));
    std::vector<Candidate> beam{{live_.sim, {}, v_dist(state().at, target)}};
    int attempts = 0;
    for (int round = 0; round < depth; ++round) {
        std::vector<Candidate> expanded;
        for (auto& parent : beam) {
            // Consume replies in key order, independent of worker completion order.
            auto children = parent.sim->fork_and_submit_many(commands, false);
            for (size_t i = 0; i < children.size(); ++i) {
                auto& sim = children[i];
                auto& next = sim->receive();
                ++attempts;
                const int elapsed = next.frame - parent.sim->state().frame;
                if (elapsed <= 0 || elapsed > hold || next.deaths != state().deaths ||
                    (!next.finished && next.ball.empty()))
                    continue;
                double cost = next.finished ? -1. : v_dist(next.at, target);
                if (!std::isfinite(cost)) continue;
                expanded.push_back(
                    {std::move(sim), parent.suffix + std::string(elapsed, char(masks[i])), cost});
            }
        }
        if (expanded.empty()) throw std::invalid_argument("no surviving TAS branch");
        std::stable_sort(expanded.begin(), expanded.end(),
                         [](const Candidate& a, const Candidate& b) { return a.cost < b.cost; });
        if (expanded.size() > size_t(width)) expanded.resize(width);
        beam = std::move(expanded);
        if (beam.front().cost <= 0.25) break;
    }
    auto& winner = beam.front();
    // The beam's lightweight replies omit bodies. Replay the selected suffix from
    // its immutable parent, checking the full state before installing it.
    auto verified = live_.sim->fork();
    for (size_t i = 0, j; i < winner.suffix.size(); i = j) {
        j = i;
        while (j < winner.suffix.size() && j - i < size_t(hold) && winner.suffix[j] == winner.suffix[i])
            ++j;
        int before = verified->state().frame;
        verified->step(int(j - i), winner.suffix[i]);
        auto elapsed = verified->state().frame - before;
        if (elapsed <= 0 || elapsed > int(j - i)) throw std::runtime_error("invalid search replay length");
        j = i + elapsed;
    }
    auto& a = verified->state();
    auto& b = winner.sim->state();
    if (a.frame != b.frame || a.deaths != b.deaths || a.checkpoints != b.checkpoints ||
        a.finished != b.finished || a.ball != b.ball || v_dist(a.at, b.at) != 0 ||
        v_dist(a.velocity, b.velocity) != 0)
        throw std::runtime_error("TAS winner failed replay");
    live_ = {std::move(verified), std::make_shared<std::string>(*live_.keys + winner.suffix)};
    return attempts;
}

void TasSession::save(const std::string& name) {
    if (name.empty()) throw std::invalid_argument("empty TAS slot");
    if (slots_.contains(name)) throw std::invalid_argument("slot exists, drop it before saving");
    slots_.emplace(name, live_.clone());
}
void TasSession::load(const std::string& name) {
    auto it = slots_.find(name);
    if (it == slots_.end()) throw std::invalid_argument("unknown TAS slot");
    live_ = it->second.clone();
}
void TasSession::drop(const std::string& name) {
    if (!slots_.erase(name)) throw std::invalid_argument("unknown TAS slot");
}
} // namespace btk::autoplay
