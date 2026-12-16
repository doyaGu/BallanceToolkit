#include "btk/autoplay/refine.hpp"

#include <algorithm>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace btk::autoplay {

// ---------------------------------------------------------------------------
// Refiner
// ---------------------------------------------------------------------------

Refiner::Refiner(RefinerConfig cfg)
    : cfg_(std::move(cfg)),
      hold_(cfg_.hold),
      beam_(std::max(1, cfg_.beam)) {
    if (cfg_.diagonal) {
        keys_.assign(kRefineAllKeys.begin(), kRefineAllKeys.end());
    } else {
        keys_.assign(kRefineCardinalKeys.begin(), kRefineCardinalKeys.end());
    }
}

void Refiner::emit(const std::string& msg) const {
    if (cfg_.log) cfg_.log(msg);
}

Refiner::TraceRouteResult Refiner::trace_route() {
    TraceRouteResult out;
    const auto trace_path = cfg_.work / "refine.csv";
    std::vector<btk::runtime::State> states;
    if (cfg_.record) {
        states = cfg_.record(cfg_.commands, trace_path);
    } else {
        auto sim = cfg_.start(trace_path);
        try {
            states.push_back(sim->state());
            for (const auto& cmd : cfg_.commands) states.push_back(sim->run(cmd));
        } catch (...) {
            sim->close();
            throw;
        }
        sim->close();
    }
    if (states.size() != cfg_.commands.size() + 1) throw std::runtime_error("incomplete refinement trace");
    const int first = states.front().frame;
    const int ended = states.back().frame;
    std::vector<GuideSpan> spans;
    for (std::size_t idx = 0; idx < cfg_.commands.size(); ++idx) {
        const auto& before = states[idx];
        const auto& after = states[idx+1];
        spans.push_back(GuideSpan{before.at, after.at, cfg_.commands[idx]});
        if (after.checkpoints > before.checkpoints) {
            out.cp_frames.push_back(after.frame);
            out.cp_splits.push_back(static_cast<int>(idx + 1));
            out.cp_positions.push_back(after.at);
        }
        out.absorbable.push_back(is_idle_settle(cfg_.commands[idx]) && !before.ball.empty() &&
            before.ball == after.ball && before.checkpoints == after.checkpoints &&
            before.deaths == after.deaths && !after.finished);
    }
    if (states.back().finished && !states.back().deaths) out.best = ended;

    if (!out.best.has_value()) return out;
    auto poses = parse_trace_places(trace_path);
    if (poses.empty()) throw std::runtime_error("refinement replay produced no ball poses");
    road_ = build_road(poses, first, ended);
    build_steer_guides(spans);
    guide_spans_ = spans;

    if (cfg_.guide_commands.has_value()) {
        std::size_t guide_steers = 0;
        for (const auto& c : *cfg_.guide_commands) {
            if (c.starts_with("steer ")) ++guide_steers;
        }
        if (steer_guides_.size() * 2 < guide_steers) {
            if (cfg_.guide_spans.has_value() && !cfg_.guide_spans->empty()) {
                auto saved_spans = cmd_spans_;
                build_steer_guides(*cfg_.guide_spans);
                cmd_spans_ = std::move(saved_spans);
                guide_spans_ = *cfg_.guide_spans;
            } else {
                auto gsim = cfg_.start(std::nullopt);
                std::vector<GuideSpan> gspans;
                try {
                    for (const auto& gcmd : *cfg_.guide_commands) {
                        const auto gb = gsim->state();
                        const auto ga = gsim->run(gcmd);
                        gspans.push_back(GuideSpan{gb.at, ga.at, gcmd});
                    }
                } catch (...) {
                    gsim->close();
                    throw;
                }
                gsim->close();
                auto saved_spans = cmd_spans_;
                build_steer_guides(gspans);
                cmd_spans_ = std::move(saved_spans);
                guide_spans_ = std::move(gspans);
            }
        }
    }
    return out;
}

RefineResult Refiner::run() {
    const auto tr = trace_route();
    if (!tr.best.has_value()) return RefineResult{cfg_.commands, std::nullopt};
    const int best = *tr.best;
    if (beam_ >= 2) {
        bool has_push = false;
        for (const auto& cmd : cfg_.commands) {
            if (cmd.find("push") != std::string::npos) { has_push = true; break; }
        }
        std::optional<std::pair<std::vector<std::string>, int>> driven;
        if (!tr.cp_frames.empty()) {
            driven = drive_sectors(best, tr.cp_frames, std::nullopt, std::nullopt, &tr.cp_splits, &tr.cp_positions);
        } else if (!has_push) {
            driven = drive(best);
        }
        if (!driven.has_value() && !tr.cp_frames.empty() && hold_ >= 8 && !has_push) {
            driven = drive(best);
        }
        if (driven.has_value()) {
            return RefineResult{std::move(driven->first), driven->second};
        }
        std::size_t step_cnt = 0;
        for (const auto& c : cfg_.commands) {
            if (c.starts_with("step ")) ++step_cnt;
        }
        if (step_cnt > cfg_.commands.size() / 2) {
            return RefineResult{cfg_.commands, best};
        }
    }
    auto [cmds, frame] = refine_stretches(tr.absorbable, best);
    if (cmds != cfg_.commands) {
        auto [p_cmds, p_frame] = maybe_polish(cmds, frame);
        return RefineResult{std::move(p_cmds), p_frame};
    }
    return RefineResult{std::move(cmds), frame};
}

} // namespace btk::autoplay
