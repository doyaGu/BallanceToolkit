#include "refine_detail.hpp"

#include <cstdio>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_set>
#include <utility>
#include <vector>

namespace btk::autoplay::refine_detail {

std::optional<std::pair<int, int>> parse_step_cmd(std::string_view command) {
    std::vector<std::string_view> words;
    std::size_t i = 0;
    while (i < command.size()) {
        while (i < command.size() && (command[i] == ' ' || command[i] == '\t')) ++i;
        if (i >= command.size()) break;
        std::size_t j = i;
        while (j < command.size() && command[j] != ' ' && command[j] != '\t') ++j;
        words.push_back(command.substr(i, j - i));
        i = j;
    }
    if (words.size() != 3 || words[0] != "step") return std::nullopt;
    try {
        int frames = std::stoi(std::string(words[1]));
        int mask = std::stoi(std::string(words[2]));
        return std::make_pair(frames, mask);
    } catch (...) {
        return std::nullopt;
    }
}

std::string fmt2(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.2f", v);
    return std::string(buf);
}

void close_many_sims(const std::vector<std::shared_ptr<PoolSim>>& sims) {
    if (sims.empty()) return;
    std::vector<std::shared_ptr<PoolSim>> unique;
    std::unordered_set<const PoolSim*> seen;
    for (const auto& s : sims) {
        if (s && !s->closed() && seen.insert(s.get()).second) {
            unique.push_back(s);
        }
    }
    if (!unique.empty()) {
        unique[0]->pool()->close_many(unique);
    }
}

void wait_all_sims(const std::vector<std::shared_ptr<PoolSim>>& sims) {
    if (sims.empty()) return;
    auto pool = sims[0]->pool();
    if (pool->workers() <= 1) return;
    std::vector<std::shared_ptr<PoolSim>> pending;
    for (const auto& s : sims) {
        if (s && s->has_job()) pending.push_back(s);
    }
    while (!pending.empty()) {
        auto done = pool->wait_sims(pending);
        for (const auto& r : done) {
            if (r.error.has_value()) {
                throw std::runtime_error("pool wait_all failed: " + *r.error);
            }
        }
        std::vector<std::shared_ptr<PoolSim>> next;
        for (const auto& s : pending) {
            if (s->has_job()) next.push_back(s);
        }
        pending = std::move(next);
    }
}

std::vector<std::vector<btk::runtime::Probe>> probe_many_reqs(
    const std::vector<SimPool::ProbeRequest>& reqs) {
    if (reqs.empty()) return {};
    auto pool = reqs[0].sim->pool();
    if (pool->workers() > 1) {
        return pool->probe_many(reqs);
    }
    std::vector<std::vector<btk::runtime::Probe>> out;
    out.reserve(reqs.size());
    for (const auto& r : reqs) {
        out.push_back(r.sim->probe(r.hold, r.after, r.keys, r.points));
    }
    return out;
}

std::pair<std::vector<std::string>, bool> clamp_tail_for_probe(
    const std::vector<std::string>& tail,
    std::optional<int> max_frames) {
    if (!max_frames.has_value()) return {tail, false};
    if (*max_frames <= 0) return {{}, true};
    std::vector<std::string> out;
    int acc = 0;
    for (std::size_t idx = 0; idx < tail.size(); ++idx) {
        const auto parsed = parse_step_cmd(tail[idx]);
        if (!parsed.has_value()) {
            out.insert(out.end(), tail.begin() + static_cast<std::ptrdiff_t>(idx), tail.end());
            return {out, false};
        }
        const auto [frames, mask] = *parsed;
        if (acc + frames <= *max_frames) {
            out.push_back(tail[idx]);
            acc += frames;
        } else {
            if (*max_frames > acc) {
                out.push_back("step " + std::to_string(*max_frames - acc) + " " + std::to_string(mask));
            }
            return {out, true};
        }
    }
    return {out, false};
}

std::vector<std::string> dedup_strings(const std::vector<std::string>& items) {
    std::vector<std::string> out;
    std::unordered_set<std::string> seen;
    for (const auto& s : items) {
        if (seen.insert(s).second) out.push_back(s);
    }
    return out;
}

std::string strip_steer_body(std::string_view cmd) {
    // Expects "steer <frames> <reach> <body>"
    std::size_t pos = 0;
    for (int w = 0; w < 3; ++w) {
        pos = cmd.find(' ', pos);
        if (pos == std::string_view::npos) return {};
        ++pos;
    }
    std::string_view body = cmd.substr(pos);
    while (!body.empty() && body.front() == ' ') body.remove_prefix(1);
    while (!body.empty() && body.back() == ' ') body.remove_suffix(1);
    return std::string(body);
}

} // namespace btk::autoplay::refine_detail
