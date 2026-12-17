#include "btk/autoplay/refine.hpp"
#include "refine_detail.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace btk::autoplay {
namespace {

using runtime::State;
using Commands = std::vector<std::string>;

struct Branch {
    std::shared_ptr<PoolSim> sim;
    Commands commands;
};

struct Trial {
    std::size_t parent;
    std::string command; // Empty when skipping an anchor.
    State state;
    std::string lead; // Optional short key hold before resuming steering.
    double cost = 0;
};

double distance3(core::Vec3d a, core::Vec3d b) {
    return std::hypot(a.x - b.x, a.y - b.y, a.z - b.z);
}

// A follower can be in flight across several commands. Require its payment
// at sector boundaries and the finish, and retain every triggered pickup.
bool covers(const State& candidate, const State& reference, bool check_pieces) {
    if (!candidate.pickups || !reference.pickups ||
        candidate.pickups->size() < reference.pickups->size()) return false;
    for (const auto& expected : *reference.pickups) {
        const auto found = [&](const runtime::Pickup& hit) {
            return hit.at == expected.at && hit.life == expected.life &&
                   (!check_pieces || hit.pieces >= expected.pieces);
        };
        if (std::none_of(candidate.pickups->begin(), candidate.pickups->end(), found)) return false;
    }
    return true;
}

int pieces(const State& state) {
    int count = 0;
    for (const auto& hit : *state.pickups) count += hit.pieces;
    return count;
}

// A ball can reach the same spot on either side of an unopened gate.
// Only request the heavier body snapshots for explicit push commands.
bool matches_push(const State& candidate, const State& reference) {
    const auto& objects = candidate.bodies();
    const auto& expected = reference.bodies();
    if (!objects || !expected) return false;
    for (const auto& [id, body] : *expected) {
        if (body.name.starts_with("Ball_") || distance3(body.position, reference.at) > 16) continue;
        const auto it = objects->find(id);
        if (it == objects->end() || distance3(it->second.position, body.position) > 0.35) return false;
    }
    return true;
}

Commands alternatives(const std::string& command, int duration, const State& goal, bool push, bool multi) {
    Commands choices{command};
    const auto add = [&](std::string option) {
        if (std::find(choices.begin(), choices.end(), option) == choices.end())
            choices.push_back(std::move(option));
    };
    if (const auto step = refine_detail::parse_step_cmd(command)) {
        for (int frames : {duration / 2, duration - 4, duration + 6}) {
            if (frames > 0 && frames <= runtime::kMostFrames)
                add("step " + std::to_string(frames) + " " + std::to_string(step->second));
        }
    } else if (command.starts_with("steer ")) {
        const auto end = command.find(' ', 6);
        if (end == std::string::npos) return choices;
        auto plain = command;
        const auto old = plain.find(" pace=");
        if (old != std::string::npos) plain.erase(old, plain.find(' ', old + 1) - old);
        const auto where = plain.find(' ', end + 1);
        if (where == std::string::npos) return choices;
        for (const auto* pace : {"1.35", "1.9", "0.85"})
            add(std::string(plain).insert(where, std::string(" pace=") + pace));
        if (multi) {
            for (const auto* pace : {"1.08", "1.2", "1.55", "0.96"})
                add(std::string(plain).insert(where, std::string(" pace=") + pace));
        }
        const auto cap = [&](int frames) {
            if (frames > 0) add("steer " + std::to_string(frames) + command.substr(end));
        };
        if (push) {
            for (int frames : {105, 130, 160, 190, 225, 275}) cap(frames);
        }
        cap(duration / 2);
        cap(duration * 4 / 5);
        if (multi) {
            cap(duration - 5);
            cap(duration - 13);
        }
    } else {
        return choices;
    }
    if (!push) {
        std::ostringstream direct;
        direct << "steer " << std::min(500, duration + 55) << " 0 pace=1.6 stall=45 "
               << goal.at.x << "," << goal.at.z << ",,rush";
        add(direct.str());
        if (multi) {
            const auto at = std::to_string(goal.at.x) + "," + std::to_string(goal.at.z);
            const auto steer = "steer " + std::to_string(std::min(475, duration + 75)) + " 0 stall=45 ";
            add(steer + at);
            add(steer + "pace=1.8 " + at);
        }
    }
    return choices;
}

bool rank_trial(Trial& trial, const State& ref, bool boundary, bool push) {
    const auto& s = trial.state;
    if (s.deaths || !s.energy || s.checkpoints != ref.checkpoints || s.finished != ref.finished ||
        !covers(s, ref, boundary || ref.finished)) return false;
    if (s.finished) return !s.life_pending;
    const double d = distance3(s.at, ref.at);
    if (s.ball != ref.ball || d > 11) return false;
    if (push && (trial.command.empty() || d > 1.5 || !matches_push(s, ref))) return false;

    // Rank in approximate frames. Penalize deviations that make the next
    // command hard to join, especially leaving followers behind.
    trial.cost = s.energy->elapsed_ms / 16.666666 + 7 * d + 45 * distance3(s.velocity, ref.velocity)
               + std::max(-40, 42 * (pieces(ref) - pieces(s)));
    return true;
}

std::vector<Trial> probe(const std::vector<Branch>& beam, const Commands& choices,
                         const State& ref, bool push, const RefinerConfig& cfg) {
    auto pool = beam.front().sim->pool();
    std::vector<SimPool::ProbeCommandsRequest> requests;
    std::vector<Trial> pending, valid;
    const auto keep = [&](Trial trial) {
        const bool boundary = ref.checkpoints > beam[trial.parent].sim->state().checkpoints;
        if (rank_trial(trial, ref, boundary, push)) valid.push_back(std::move(trial));
    };
    const auto flush = [&]() {
        auto states = pool->probe_commands_many(requests, push);
        for (std::size_t i = 0; i < pending.size(); ++i) {
            pending[i].state = std::move(states[i]);
            keep(std::move(pending[i]));
        }
        pending.clear();
        requests.clear();
    };
    const auto queue = [&](std::size_t j, const std::string& cmd, const std::string& lead = {}) {
        pending.push_back({j, cmd, {}, lead});
        requests.push_back({beam[j].sim, lead.empty() ? Commands{cmd} : Commands{lead, cmd}});
        if (requests.size() == 192) flush();
    };
    const auto& original = choices.front();
    const int duration = ref.frame - beam.back().sim->state().frame;
    for (std::size_t j = 0; j < beam.size(); ++j) {
        // Keep feedback steering after a brief acceleration or braking input.
        // Do not split a checkpoint crossing into two independent commands.
        if (cfg.multiscale && !push && original.starts_with("steer ") &&
            ref.checkpoints == beam[j].sim->state().checkpoints) {
            for (int key : kRefineAllKeys) {
                if (!key || (!cfg.diagonal && (key & (key - 1)))) continue;
                for (int hold : {9, 24, 42}) {
                    if (hold < duration)
                        queue(j, original, "step " + std::to_string(hold) + " " + std::to_string(key));
                }
            }
        }
        for (const auto& option : choices) {
            // The reference itself always survives outside the beam.
            if (j + 1 == beam.size() && option == choices.front()) continue;
            queue(j, option);
        }
    }
    if (!pending.empty()) flush();
    if (!push) {
        for (std::size_t j = 0; j < beam.size(); ++j) keep({j, {}, beam[j].sim->state(), {}});
    }
    std::stable_sort(valid.begin(), valid.end(), [](const Trial& a, const Trial& b) {
        if (!a.state.finished) return a.cost < b.cost;
        const auto& x = *a.state.energy;
        const auto& y = *b.state.energy;
        if (x.score() != y.score()) return x.score() > y.score();
        if (x.elapsed_ms != y.elapsed_ms) return x.elapsed_ms < y.elapsed_ms;
        return a.state.frame < b.state.frame;
    });
    return valid;
}

} // namespace

RefineResult refine_rewards(const RefinerConfig& cfg) {
    auto original = cfg.start(std::nullopt);
    std::vector<Branch> beam;
    Commands prefix;
    for (const auto& command : cfg.commands) {
        const int start = original->state().frame;
        beam.push_back({original->fork(), prefix});
        const auto& ref = original->run(command);
        prefix.push_back(command);
        if (!ref.pickups || !ref.energy || ref.deaths)
            throw std::runtime_error("HR refinement requires pickup and Energy observations on a deathless route");
        const bool push = command.find("push:") != std::string::npos;
        auto options = alternatives(command, ref.frame - start, ref, push, cfg.multiscale);
        const auto& before = beam.back().sim->state();
        if (cfg.multiscale && !push && before.pickups && ref.pickups->size() > before.pickups->size()) {
            const auto at = ref.pickups->back().at;
            const auto target = std::to_string(at.x) + "," + std::to_string(at.z);
            for (const auto* pace : {"0.92", "1.13", "1.4", "2.1"})
                options.push_back(std::string("steer 300 0 stall=65 pace=") + pace + " " + target);
            options.push_back("steer 240 0 " + target + ",,rush");
        }
        const auto trials = probe(beam, options, ref, push, cfg);
        if (ref.finished) {
            if (trials.empty()) return {prefix, ref.frame};
            const auto& best = trials.front();
            auto commands = beam[best.parent].commands;
            if (!best.lead.empty()) commands.push_back(best.lead);
            if (!best.command.empty()) commands.push_back(best.command);
            return {std::move(commands), best.state.frame};
        }

        std::vector<Branch> next;
        std::vector<const State*> selected;
        for (const auto& t : trials) {
            const auto near = [&](const State* other) {
                return distance3(t.state.at, other->at) < 0.4 &&
                       distance3(t.state.velocity, other->velocity) < 0.027;
            };
            if (std::any_of(selected.begin(), selected.end(), near)) continue;
            auto& parent = beam[t.parent];
            auto sim = parent.sim->fork();
            auto commands = parent.commands;
            if (!t.lead.empty()) {
                sim->run(t.lead);
                commands.push_back(t.lead);
            }
            if (!t.command.empty()) {
                sim->send(t.command);
                commands.push_back(t.command);
            }
            next.push_back({std::move(sim), std::move(commands)});
            selected.push_back(&t.state);
            if (static_cast<int>(next.size()) >= cfg.beam) break;
        }
        for (auto& branch : next) {
            if (branch.sim->waiting()) branch.sim->receive();
        }
        beam = std::move(next);
    }
    return {cfg.commands, std::nullopt};
}
} // namespace btk::autoplay
