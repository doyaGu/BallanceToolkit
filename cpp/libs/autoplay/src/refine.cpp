#include "btk/autoplay/refine.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <numeric>
#include <set>
#include <sstream>
#include <unordered_set>

namespace btk::autoplay {

namespace {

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

std::string fmt_g(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%g", v);
    return std::string(buf);
}

bool key_in_all(int mask) noexcept {
    for (int k : kRefineAllKeys) {
        if (k == mask) return true;
    }
    return false;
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

std::vector<std::vector<std::string>> boundary_candidates(
    const std::vector<std::string>& runs,
    std::size_t idx,
    int delta,
    bool diagonal) {
    const auto p0 = parse_step_cmd(runs[idx]);
    const auto p1 = parse_step_cmd(runs[idx + 1]);
    if (!p0.has_value() || !p1.has_value() || p0->second == p1->second) return {};
    const auto [n0, m0] = *p0;
    const auto [n1, m1] = *p1;
    std::vector<std::string> rest(runs.begin() + static_cast<std::ptrdiff_t>(idx + 2), runs.end());

    using Seg = std::pair<int, int>;
    std::vector<std::vector<Seg>> raw_prefixes;
    if (n0 > delta) {
        raw_prefixes.push_back({{n0 - delta, m0}, {n1 + delta, m1}});
        raw_prefixes.push_back({{n0 - delta, m0}, {n1, m1}});
    } else {
        raw_prefixes.push_back({{n1 + n0, m1}});
        raw_prefixes.push_back({{n1, m1}});
    }
    if (n1 > delta) {
        raw_prefixes.push_back({{n0 + delta, m0}, {n1 - delta, m1}});
    } else if (idx + 2 == runs.size()) {
        raw_prefixes.push_back({{n0 + n1, m0}});
    }
    raw_prefixes.push_back({{n0 + delta, m0}, {n1, m1}});

    if (diagonal && m0 != 0 && m1 != 0 && (m0 & m1) == 0 && key_in_all(m0 | m1)) {
        const int diag = m0 | m1;
        if (n0 > delta) {
            raw_prefixes.push_back({{n0 - delta, m0}, {delta, diag}, {n1, m1}});
        }
        if (n0 <= 2 * delta) {
            raw_prefixes.push_back({{n0, diag}, {n1, m1}});
        }
        if (n1 > delta) {
            raw_prefixes.push_back({{n0, m0}, {delta, diag}, {n1 - delta, m1}});
        }
        if (n0 > delta && n1 > delta) {
            raw_prefixes.push_back({{n0 - delta, m0}, {delta, diag}, {n1 - delta, m1}});
        }
    }

    std::set<std::vector<std::string>> seen;
    seen.insert(coalesce_steps(std::vector<std::string>(runs.begin() + static_cast<std::ptrdiff_t>(idx), runs.end())));
    std::vector<std::vector<std::string>> tails;
    for (const auto& pref : raw_prefixes) {
        std::vector<std::string> seq;
        for (const auto& [n, m] : pref) {
            if (n > 0) seq.push_back("step " + std::to_string(n) + " " + std::to_string(m));
        }
        seq.insert(seq.end(), rest.begin(), rest.end());
        auto cand = coalesce_steps(seq);
        if (!cand.empty() && seen.insert(cand).second) {
            tails.push_back(std::move(cand));
        }
    }
    return tails;
}

struct ExactReplayResult {
    std::shared_ptr<PoolSim> sim;
    btk::runtime::State state;
    int used_len = 0;
};

template <typename ReachedFn>
std::optional<ExactReplayResult> replay_tail_exact(
    const std::shared_ptr<PoolSim>& sim,
    const std::vector<std::string>& tail,
    int deaths,
    ReachedFn&& reached,
    std::optional<int> frame_limit = std::nullopt) {
    auto exact = sim->fork();
    try {
        for (std::size_t i = 0; i < tail.size(); ++i) {
            const auto st = exact->run(tail[i]);
            if (st.deaths != deaths) {
                exact->close();
                return std::nullopt;
            }
            if (reached(st)) {
                if (frame_limit.has_value() && st.frame >= *frame_limit) {
                    exact->close();
                    return std::nullopt;
                }
                return ExactReplayResult{std::move(exact), st, static_cast<int>(i + 1)};
            }
            if (frame_limit.has_value() && st.frame >= *frame_limit) {
                exact->close();
                return std::nullopt;
            }
        }
        exact->close();
        return std::nullopt;
    } catch (...) {
        exact->close();
        throw;
    }
}

std::vector<std::pair<int, int>> sector_configs(int step_hold, int width) {
    std::vector<std::pair<int, int>> raw;
    if (width >= 5) {
        raw = {{step_hold, width}};
    } else if (step_hold >= 8) {
        raw = {{step_hold, width}, {step_hold, width + 1}, {6, width}};
    } else if (step_hold >= 4) {
        raw = {{step_hold, width}, {step_hold, width + 1}, {6, width + 1}};
    } else {
        raw = {{step_hold, width}, {step_hold, width + 1}};
    }
    std::vector<std::pair<int, int>> dedup;
    for (const auto& c : raw) {
        if (std::find(dedup.begin(), dedup.end(), c) == dedup.end()) {
            dedup.push_back(c);
        }
    }
    return dedup;
}

struct IncumbentResult {
    std::shared_ptr<PoolSim> keep_sim;
    std::vector<std::string> used;
    int frame = 0;
};

std::optional<IncumbentResult> replay_incumbent_sector(
    const std::shared_ptr<PoolSim>& cur_sim,
    const std::vector<std::string>& inc_cmds,
    std::optional<int> target_cp) {
    auto inc_sim = cur_sim->fork();
    try {
        const int deaths = cur_sim->state().deaths;
        for (std::size_t i = 0; i < inc_cmds.size(); ++i) {
            const auto st = inc_sim->run(inc_cmds[i]);
            if (st.deaths != deaths) {
                inc_sim->close();
                return std::nullopt;
            }
            if (st.finished || (target_cp.has_value() && st.checkpoints >= *target_cp)) {
                std::shared_ptr<PoolSim> keep;
                if (target_cp.has_value() && !st.finished) {
                    keep = std::move(inc_sim);
                } else {
                    inc_sim->close();
                }
                return IncumbentResult{
                    std::move(keep),
                    std::vector<std::string>(inc_cmds.begin(), inc_cmds.begin() + static_cast<std::ptrdiff_t>(i + 1)),
                    st.frame,
                };
            }
        }
        inc_sim->close();
        return std::nullopt;
    } catch (...) {
        if (inc_sim && !inc_sim->closed()) inc_sim->close();
        throw;
    }
}

std::optional<IncumbentResult> replay_or_bridge_incumbent_sector(
    const std::shared_ptr<PoolSim>& cur_sim,
    const std::vector<std::string>& inc_cmds,
    std::optional<int> target_cp,
    const std::optional<btk::core::Vec3d>& start_at) {
    auto res = replay_incumbent_sector(cur_sim, inc_cmds, target_cp);
    if (res.has_value()) return res;
    if (start_at.has_value() && btk::core::v_dist(cur_sim->state().at, *start_at) < kRefineBridgeNear) {
        std::vector<std::string> bridged;
        bridged.reserve(inc_cmds.size() + 1);
        bridged.push_back("steer 160 0 " + fmt2(start_at->x) + "," + fmt2(start_at->z));
        bridged.insert(bridged.end(), inc_cmds.begin(), inc_cmds.end());
        return replay_incumbent_sector(cur_sim, bridged, target_cp);
    }
    return std::nullopt;
}

std::vector<std::string> dedup_strings(const std::vector<std::string>& items) {
    std::vector<std::string> out;
    std::unordered_set<std::string> seen;
    for (const auto& s : items) {
        if (seen.insert(s).second) out.push_back(s);
    }
    return out;
}

SteerPoint make_sp(double x, double z) noexcept {
    SteerPoint sp;
    sp.x = x;
    sp.z = z;
    return sp;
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

} // namespace

std::vector<std::string> coalesce_steps(const std::vector<std::string>& commands) {
    std::vector<std::string> merged;
    merged.reserve(commands.size());
    for (const auto& cmd : commands) {
        const auto parsed = parse_step_cmd(cmd);
        if (!parsed.has_value()) {
            merged.push_back(cmd);
            continue;
        }
        const auto [frames, mask] = *parsed;
        if (frames <= 0) continue;
        if (!merged.empty()) {
            const auto prev = parse_step_cmd(merged.back());
            if (prev.has_value() && prev->second == mask && prev->first + frames <= 10000) {
                merged.back() = "step " + std::to_string(prev->first + frames) + " " + std::to_string(mask);
                continue;
            }
        }
        merged.push_back("step " + std::to_string(frames) + " " + std::to_string(mask));
    }
    return merged;
}

std::map<int, btk::core::Vec3d> parse_trace_places(const std::filesystem::path& trace_csv) {
    std::map<int, btk::core::Vec3d> found;
    std::ifstream in(trace_csv);
    if (!in) return found;
    std::string line;
    std::vector<std::string> cols;
    cols.reserve(20);
    while (std::getline(in, line)) {
        if (line.empty()) continue;
        cols.clear();
        std::size_t start = 0;
        while (start <= line.size()) {
            std::size_t comma = line.find(',', start);
            if (comma == std::string::npos) {
                cols.push_back(line.substr(start));
                break;
            }
            cols.push_back(line.substr(start, comma - start));
            start = comma + 1;
        }
        if (cols.size() < 18 || cols[0] == "frame") continue;
        if (cols[2].size() >= 2 && cols[2].front() == '"' && cols[2].back() == '"')
            cols[2] = cols[2].substr(1, cols[2].size() - 2);
        if (cols[2] != "Ball_Wood" && cols[2] != "Ball_Stone" && cols[2] != "Ball_Paper") continue;
        try {
            const int frame = std::stoi(cols[0]);
            if (found.contains(frame)) continue;
            found.emplace(frame, btk::core::Vec3d{
                std::stod(cols[15]),
                std::stod(cols[16]),
                std::stod(cols[17]),
            });
        } catch (...) {
        }
    }
    return found;
}

std::vector<btk::core::Vec3d> build_road(
    const std::map<int, btk::core::Vec3d>& where,
    int first,
    int last) {
    std::vector<btk::core::Vec3d> points;
    for (int frame = first; frame <= last; ++frame) {
        auto it = where.find(frame);
        if (it == where.end()) continue;
        if (points.empty() || btk::core::v_dist(it->second, points.back()) >= kRefineApart) {
            points.push_back(it->second);
        }
    }
    if (points.size() > 6) {
        std::vector<btk::core::Vec3d> cleaned;
        cleaned.reserve(points.size());
        std::size_t i = 0;
        while (i < points.size()) {
            cleaned.push_back(points[i]);
            std::optional<std::size_t> jump;
            const std::size_t hi = std::min(points.size() - 1, i + 25);
            for (std::size_t j = hi; j > i + 2; --j) {
                if (std::abs(points[i].y - points[j].y) < 1.5 &&
                    btk::core::v_dist(points[i], points[j]) < 3.5) {
                    jump = j;
                    break;
                }
            }
            i = jump.value_or(i + 1);
        }
        return cleaned;
    }
    return points;
}

std::pair<double, double> along_with_offset(
    const std::vector<btk::core::Vec3d>& road,
    btk::core::Vec3d at,
    double hint,
    bool far) {
    if (road.empty()) return {0.0, 0.0};
    const int n_pts = static_cast<int>(road.size());
    const int low = std::max(0, std::min(n_pts - 1, static_cast<int>(hint) - 4));
    const int high = far ? n_pts : std::min(n_pts, static_cast<int>(hint) + 60);

    auto off = [](btk::core::Vec3d a, btk::core::Vec3d b) noexcept {
        const double dx = a.x - b.x;
        const double dy = (a.y - b.y) * 1.5;
        const double dz = a.z - b.z;
        return std::sqrt(dx * dx + dy * dy + dz * dz);
    };

    int best_idx = low;
    double best_d = off(at, road[static_cast<std::size_t>(low)]);
    for (int i = low + 1; i < high; ++i) {
        const double d = off(at, road[static_cast<std::size_t>(i)]);
        if (d < best_d) {
            best_d = d;
            best_idx = i;
        }
    }
    double best_off = best_d;
    double best_prog = static_cast<double>(best_idx);
    for (int a : {best_idx - 1, best_idx}) {
        if (a < 0 || a + 1 >= n_pts) continue;
        const auto p = road[static_cast<std::size_t>(a)];
        const auto q = road[static_cast<std::size_t>(a + 1)];
        const double dx = q.x - p.x;
        const double dy = q.y - p.y;
        const double dz = q.z - p.z;
        double len2 = dx * dx + dy * dy + dz * dz;
        if (len2 == 0.0) len2 = 1.0;
        const double t = std::clamp(
            ((at.x - p.x) * dx + (at.y - p.y) * dy + (at.z - p.z) * dz) / len2,
            0.0, 1.0);
        const btk::core::Vec3d foot{p.x + dx * t, p.y + dy * t, p.z + dz * t};
        const double d = off(at, foot);
        if (d < best_off || (d == best_off && static_cast<double>(a) + t < best_prog)) {
            best_off = d;
            best_prog = static_cast<double>(a) + t;
        }
    }
    return {best_prog, best_off};
}

double along_road(
    const std::vector<btk::core::Vec3d>& road,
    btk::core::Vec3d at,
    double hint,
    bool far) {
    return along_with_offset(road, at, hint, far).first;
}

bool is_plain_command(std::string_view command) {
    std::vector<std::string_view> words;
    std::size_t i = 0;
    while (i < command.size() && words.size() < 4) {
        while (i < command.size() && command[i] == ' ') ++i;
        if (i >= command.size()) break;
        std::size_t j = i;
        while (j < command.size() && command[j] != ' ') ++j;
        words.push_back(command.substr(i, j - i));
        i = j;
    }
    if (words.size() < 3) return false;
    if (words[0] == "step") {
        if (words[2] == "0") return false;
        try {
            const int n = std::stoi(std::string(words[1]));
            return n >= 1 && n <= kRefineMaxStepHold;
        } catch (...) {
            return false;
        }
    }
    return words[0] == "steer" && words[2] != "0" && command.find("push") == std::string_view::npos;
}

bool is_idle_settle(std::string_view command) {
    const auto p = parse_step_cmd(command);
    return p.has_value() && p->second == 0 && p->first >= 1 && p->first <= kRefineMaxIdleAbsorb;
}

std::map<int, int> find_stretches(
    const std::vector<std::string>& commands,
    const std::vector<bool>* absorbable) {
    std::vector<bool> flags;
    flags.reserve(commands.size());
    for (const auto& cmd : commands) flags.push_back(is_plain_command(cmd));
    if (absorbable != nullptr) {
        const std::size_t n = std::min(commands.size(), absorbable->size());
        for (std::size_t i = 1; i + 1 < n; ++i) {
            if ((*absorbable)[i] && !flags[i] && flags[i - 1] && flags[i + 1]) {
                flags[i] = true;
            }
        }
    }
    std::map<int, int> stretches;
    std::size_t n = 0;
    while (n < commands.size()) {
        std::size_t m = n;
        while (m < commands.size() && flags[m]) ++m;
        if (m > n) stretches[static_cast<int>(n)] = static_cast<int>(m);
        n = std::max(m, n + 1);
    }
    return stretches;
}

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

double Refiner::along(btk::core::Vec3d at, double hint, bool far) const {
    return along_road(road_, at, hint, far);
}

std::pair<double, double> Refiner::along_offset(btk::core::Vec3d at, double hint, bool far) const {
    return along_with_offset(road_, at, hint, far);
}

double Refiner::road_y(double prog) const noexcept {
    if (road_.empty()) return 0.0;
    const int n = static_cast<int>(road_.size());
    const int idx = std::clamp(static_cast<int>(prog), 0, n - 1);
    const int nxt = std::min(n - 1, idx + 1);
    const double frac = std::clamp(prog - static_cast<double>(idx), 0.0, 1.0);
    return road_[static_cast<std::size_t>(idx)].y * (1.0 - frac) +
           road_[static_cast<std::size_t>(nxt)].y * frac;
}

void Refiner::build_steer_guides(const std::vector<GuideSpan>& spans) {
    steer_guides_.clear();
    cmd_spans_.clear();
    if (road_.empty()) return;
    double cursor = 0.0;
    for (const auto& sp : spans) {
        const double k_start = along(sp.start_at, cursor);
        const double k_end = along(sp.end_at, k_start);
        cmd_spans_.push_back(CmdSpan{k_start, k_end, sp.command});
        if (k_end > cursor) cursor = k_end;
        if (!sp.command.starts_with("steer ") || k_end <= k_start + 0.5) continue;
        std::string body = strip_steer_body(sp.command);
        while (body.starts_with("pace=") || body.starts_with("miny=") || body.starts_with("stall=")) {
            const auto pos = body.find(' ');
            if (pos == std::string::npos) {
                body.clear();
                break;
            }
            body = body.substr(pos + 1);
            while (!body.empty() && body.front() == ' ') body.erase(body.begin());
        }
        if (body.empty()) continue;
        try {
            auto pts = parse_steer_points(body);
            if (!pts.empty()) {
                steer_guides_.push_back(SteerGuide{k_start, k_end, std::move(pts)});
            }
        } catch (...) {
        }
    }
}

std::optional<std::string> Refiner::orig_seen(double k) const {
    if (steer_guides_.empty() || road_.empty()) return std::nullopt;
    std::optional<std::size_t> start_idx;
    for (std::size_t i = 0; i < steer_guides_.size(); ++i) {
        if (steer_guides_[i].k_end > k + 0.5 && steer_guides_[i].k_start <= k + 18.0) {
            start_idx = i;
            break;
        }
    }
    if (!start_idx.has_value()) return std::nullopt;
    const int n_pts = static_cast<int>(road_.size());
    const int low = std::max(0, static_cast<int>(k) - 12);
    const int high = std::min(n_pts, static_cast<int>(k) + 80);
    auto pt_k = [&](const SteerPoint& pt) {
        int best_i = low;
        double best_d2 = std::numeric_limits<double>::infinity();
        for (int i = low; i < high; ++i) {
            const double dx = road_[static_cast<std::size_t>(i)].x - pt.x;
            const double dz = road_[static_cast<std::size_t>(i)].z - pt.z;
            const double d2 = dx * dx + dz * dz;
            if (d2 < best_d2) {
                best_d2 = d2;
                best_i = i;
            }
        }
        return static_cast<double>(best_i);
    };

    std::vector<SteerPoint> stitched;
    for (std::size_t g_idx = *start_idx; g_idx < std::min(steer_guides_.size(), *start_idx + 3); ++g_idx) {
        const auto& pts = steer_guides_[g_idx].pts;
        std::size_t start_j = 0;
        if (g_idx == *start_idx) {
            start_j = pts.empty() ? 0 : pts.size() - 1;
            for (std::size_t j = 0; j < pts.size(); ++j) {
                if (pt_k(pts[j]) >= k + 1.5) {
                    start_j = j;
                    break;
                }
            }
        }
        for (std::size_t j = start_j; j < pts.size(); ++j) {
            const auto& pt = pts[j];
            if (!stitched.empty() &&
                std::hypot(pt.x - stitched.back().x, pt.z - stitched.back().z) < 0.8) {
                continue;
            }
            stitched.push_back(pt);
            if (stitched.size() >= 24) break;
        }
        if (stitched.size() >= 24) break;
    }
    if (stitched.empty()) return std::nullopt;
    return format_steer_points(stitched);
}

std::vector<std::vector<std::string>> Refiner::bridge_candidates(
    double snap_k, double fail_k, double pass_target) const {
    if (road_.empty()) return {};
    const int n_pts = static_cast<int>(road_.size());
    const double end_k = static_cast<double>(n_pts - 1);
    const int lo = std::min(n_pts - 1, std::max(0, static_cast<int>(snap_k) + 2));
    const int hi = std::min(n_pts, static_cast<int>(fail_k) + 16);
    if (hi - lo < 2) return {};
    std::vector<btk::core::Vec3d> seg(
        road_.begin() + lo, road_.begin() + hi);
    const auto pts_base = simplify_steer(seg);
    if (pts_base.empty()) return {};
    const int reach = std::min(2, std::max(1, static_cast<int>(pts_base.size()) - 1));
    std::vector<std::vector<std::string>> candidates;

    if (const auto orig = orig_seen(snap_k); orig.has_value()) {
        const auto orig_pts = parse_steer_points(*orig);
        const int low = std::max(0, static_cast<int>(snap_k) - 6);
        const int high = std::min(n_pts, static_cast<int>(fail_k) + 28);
        std::vector<SteerPoint> sliced;
        for (const auto& pt : orig_pts) {
            int best_i = low;
            double best_d2 = std::numeric_limits<double>::infinity();
            for (int i = low; i < high; ++i) {
                const double dx = road_[static_cast<std::size_t>(i)].x - pt.x;
                const double dz = road_[static_cast<std::size_t>(i)].z - pt.z;
                const double d2 = dx * dx + dz * dz;
                if (d2 < best_d2) {
                    best_d2 = d2;
                    best_i = i;
                }
            }
            sliced.push_back(pt);
            if (static_cast<double>(best_i) >= std::min(end_k, fail_k + 12.0) && sliced.size() >= 2) {
                break;
            }
        }
        if (!sliced.empty()) {
            const int r_orig = std::min(1, std::max(0, static_cast<int>(sliced.size()) - 1));
            candidates.push_back({"steer 420 " + std::to_string(r_orig) + " " + format_steer_points(sliced)});
            auto prec_orig = sliced;
            for (auto& p : prec_orig) {
                p.precision = true;
                p.hold = 0;
            }
            candidates.push_back({"steer 520 " + std::to_string(r_orig) + " " + format_steer_points(prec_orig)});
        }
    }

    auto rush_pts = pts_base;
    auto pace_pts = pts_base;
    auto prec_pts = pts_base;
    for (auto& p : rush_pts) { p.hold = -1; p.precision = false; }
    for (auto& p : pace_pts) { p.hold = 0; p.precision = false; }
    for (auto& p : prec_pts) { p.hold = 0; p.precision = true; }
    candidates.push_back({"steer 340 " + std::to_string(reach) + " " + format_steer_points(rush_pts)});
    candidates.push_back({"steer 380 " + std::to_string(reach) + " pace=1.35 " + format_steer_points(pace_pts)});
    candidates.push_back({"steer 400 " + std::to_string(reach) + " pace=0.95 " + format_steer_points(pace_pts)});
    candidates.push_back({"steer 480 " + std::to_string(reach) + " " + format_steer_points(prec_pts)});

    const int climb_end = std::min(n_pts - 1, static_cast<int>(fail_k) + 24);
    const int snap_idx = std::clamp(static_cast<int>(snap_k), 0, n_pts - 1);
    if (road_[static_cast<std::size_t>(climb_end)].y - road_[static_cast<std::size_t>(snap_idx)].y > 4.0) {
        std::vector<btk::core::Vec3d> climb_seg(road_.begin() + lo, road_.begin() + climb_end + 1);
        auto long_pts = simplify_steer(climb_seg);
        if (long_pts.size() >= 2) {
            auto lp = long_pts;
            auto lpr = long_pts;
            for (auto& p : lp) { p.hold = 0; p.precision = false; }
            for (auto& p : lpr) { p.hold = 0; p.precision = true; }
            candidates.push_back({"steer 600 1 pace=1.0 " + format_steer_points(lp)});
            candidates.push_back({"steer 660 1 " + format_steer_points(lpr)});
        }
    }

    if (!cmd_spans_.empty()) {
        std::optional<std::size_t> start_ci;
        for (std::size_t ci = 0; ci < cmd_spans_.size(); ++ci) {
            if (cmd_spans_[ci].k_end > snap_k + 0.5 && cmd_spans_[ci].k_start <= snap_k + 10.0) {
                start_ci = ci;
                break;
            }
        }
        if (start_ci.has_value()) {
            auto slice_from = [&](std::size_t idx0) {
                std::vector<std::string> seq_out;
                int steer_cnt = 0;
                for (std::size_t ci = idx0; ci < std::min(cmd_spans_.size(), idx0 + 60); ++ci) {
                    seq_out.push_back(cmd_spans_[ci].cmd);
                    if (cmd_spans_[ci].cmd.starts_with("steer ")) ++steer_cnt;
                    if (cmd_spans_[ci].k_end >= pass_target + 2.0 || steer_cnt >= 4) break;
                }
                return seq_out;
            };
            auto seq = slice_from(*start_ci);
            if (!seq.empty()) candidates.push_back(seq);
            if (*start_ci + 1 < cmd_spans_.size()) {
                auto seq2 = slice_from(*start_ci + 1);
                if (!seq2.empty() && seq2 != seq) candidates.push_back(std::move(seq2));
            }
        }
    }
    return candidates;
}

std::optional<Refiner::BridgeResult> Refiner::eval_bridges(
    const std::shared_ptr<PoolSim>& sim,
    const std::vector<std::vector<std::string>>& candidates,
    double snap_k,
    double pass_target,
    int deaths) const {
    if (candidates.empty()) return std::nullopt;
    const double end_k = static_cast<double>(road_.size() - 1);
    struct ActiveBridge {
        std::shared_ptr<PoolSim> sim;
        const std::vector<std::string>* seq = nullptr;
        std::size_t pos = 0;
    };
    std::vector<ActiveBridge> active;
    using WinKey = std::tuple<int, double, int>;
    std::optional<std::pair<WinKey, BridgeResult>> winner;
    const bool parallel = sim->pool()->workers() > 1;

    try {
        bool already_sent = false;
        if (parallel) {
            std::vector<std::string> first_cmds;
            first_cmds.reserve(candidates.size());
            for (const auto& seq : candidates) first_cmds.push_back(seq[0]);
            auto copies = sim->fork_and_submit_many(first_cmds);
            for (std::size_t i = 0; i < copies.size(); ++i) {
                active.push_back(ActiveBridge{std::move(copies[i]), &candidates[i], 0});
            }
            already_sent = true;
        } else {
            for (const auto& seq : candidates) {
                active.push_back(ActiveBridge{sim->fork(), &seq, 0});
            }
        }
        while (!active.empty()) {
            if (!already_sent) {
                if (parallel) {
                    std::vector<std::pair<std::shared_ptr<PoolSim>, std::string>> pairs;
                    pairs.reserve(active.size());
                    for (const auto& a : active) pairs.emplace_back(a.sim, (*a.seq)[a.pos]);
                    sim->pool()->submit_sims(pairs);
                } else {
                    for (auto& a : active) a.sim->send((*a.seq)[a.pos]);
                }
            }
            already_sent = false;
            if (parallel) {
                std::vector<std::shared_ptr<PoolSim>> sims;
                sims.reserve(active.size());
                for (const auto& a : active) sims.push_back(a.sim);
                wait_all_sims(sims);
            }
            std::vector<ActiveBridge> next_active;
            std::vector<std::shared_ptr<PoolSim>> to_close;
            for (auto& a : active) {
                const auto st = a.sim->receive();
                if (st.deaths != deaths) {
                    to_close.push_back(a.sim);
                    continue;
                }
                if (st.finished) {
                    const WinKey key{0, -end_k, st.frame};
                    if (!winner.has_value() || key < winner->first) {
                        if (winner.has_value()) to_close.push_back(winner->second.sim);
                        std::vector<std::string> used(
                            a.seq->begin(), a.seq->begin() + static_cast<std::ptrdiff_t>(a.pos + 1));
                        winner = {key, BridgeResult{a.sim, std::move(used), end_k}};
                    } else {
                        to_close.push_back(a.sim);
                    }
                    continue;
                }
                if (a.pos + 1 < a.seq->size()) {
                    next_active.push_back(ActiveBridge{a.sim, a.seq, a.pos + 1});
                    continue;
                }
                if (st.ball.empty()) {
                    to_close.push_back(a.sim);
                    continue;
                }
                const auto [prog, off] = along_offset(st.at, snap_k);
                const double drop = road_y(prog) - st.at.y;
                if (prog >= pass_target && drop <= 2.2 && off <= 3.2) {
                    const int frames_used = std::max(1, st.frame - sim->state().frame);
                    const WinKey key{1, static_cast<double>(frames_used) / std::max(1.0, prog - snap_k), st.frame};
                    if (!winner.has_value() || key < winner->first) {
                        if (winner.has_value()) to_close.push_back(winner->second.sim);
                        winner = {key, BridgeResult{a.sim, *a.seq, prog}};
                    } else {
                        to_close.push_back(a.sim);
                    }
                } else {
                    to_close.push_back(a.sim);
                }
            }
            close_many_sims(to_close);
            active = std::move(next_active);
        }
        if (winner.has_value()) return std::move(winner->second);
        return std::nullopt;
    } catch (...) {
        std::vector<std::shared_ptr<PoolSim>> cleanup;
        for (const auto& a : active) cleanup.push_back(a.sim);
        if (winner.has_value()) cleanup.push_back(winner->second.sim);
        close_many_sims(cleanup);
        throw;
    }
}

std::optional<Refiner::BridgeResult> Refiner::bridge_hazard(
    const std::shared_ptr<PoolSim>& sim,
    double snap_k,
    double fail_k,
    int deaths) const {
    if (road_.empty()) return std::nullopt;
    const double end_k = static_cast<double>(road_.size() - 1);
    const double pass_target = std::min(end_k - 1.0, std::max(snap_k + 4.0, fail_k + 4.0));
    const auto candidates = bridge_candidates(snap_k, fail_k, pass_target);
    if (candidates.empty()) return std::nullopt;
    return eval_bridges(sim, candidates, snap_k, pass_target, deaths);
}

std::string Refiner::seen(double k, bool rush, double pace, bool precision) const {
    const int n_pts = static_cast<int>(road_.size());
    const int first = std::min(n_pts - 1, static_cast<int>(k) + 1 + static_cast<int>(kRefineAhead / kRefineApart));
    const int last = std::min(n_pts, first + static_cast<int>(kRefineSee / kRefineApart));
    std::vector<btk::core::Vec3d> ahead(road_.begin() + first, road_.begin() + last);
    std::vector<SteerPoint> points;
    if (ahead.size() > 1) {
        points = simplify_steer(ahead);
    } else if (!ahead.empty()) {
        points.push_back(make_sp(ahead[0].x, ahead[0].z));
    }
    if (precision) {
        for (auto& pt : points) pt.precision = true;
        return format_steer_points(points);
    }
    for (auto& pt : points) pt.hold = rush ? -1 : 0;
    return (rush ? std::string() : ("pace=" + fmt_g(pace) + " ")) + format_steer_points(points);
}

std::string Refiner::seam_road(double end_k, btk::core::Vec3d target_at, bool rush) const {
    const int n_pts = static_cast<int>(road_.size());
    const int beyond_start = std::min(n_pts - 1, static_cast<int>(end_k) + 1);
    const int beyond_end = std::min(n_pts, beyond_start + static_cast<int>(36.0 / kRefineApart));
    std::vector<SteerPoint> pts;
    pts.push_back(make_sp(target_at.x, target_at.z));
    if (beyond_end - beyond_start > 1) {
        std::vector<btk::core::Vec3d> combined;
        combined.push_back(target_at);
        combined.insert(combined.end(), road_.begin() + beyond_start, road_.begin() + beyond_end);
        auto simp = simplify_steer(combined);
        if (simp.size() > 1) pts.insert(pts.end(), simp.begin() + 1, simp.end());
    } else if (beyond_end > beyond_start) {
        pts.push_back(make_sp(road_[static_cast<std::size_t>(beyond_start)].x,
                              road_[static_cast<std::size_t>(beyond_start)].z));
    }
    for (auto& pt : pts) pt.hold = rush ? -1 : 0;
    return (rush ? std::string() : ("pace=" + fmt_g(kRefineSafePace) + " ")) + format_steer_points(pts);
}

std::optional<std::pair<double, double>> Refiner::road_tangent(double k) const {
    if (road_.empty()) return std::nullopt;
    const int n_pts = static_cast<int>(road_.size());
    const int lo = std::clamp(static_cast<int>(k), 0, n_pts - 1);
    const int hi = std::min(n_pts - 1, lo + 5);
    if (hi == lo) return std::nullopt;
    const double dx = road_[static_cast<std::size_t>(hi)].x - road_[static_cast<std::size_t>(lo)].x;
    const double dz = road_[static_cast<std::size_t>(hi)].z - road_[static_cast<std::size_t>(lo)].z;
    const double len = std::hypot(dx, dz);
    if (len <= 1e-6) return std::nullopt;
    return std::make_pair(dx / len, dz / len);
}

Refiner::ProbeScore Refiner::score_probe(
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
        return ProbeScore{true, -static_cast<double>(probe.frame), probe.speed};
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
            return ProbeScore{true, -static_cast<double>(branch_frame + step_hold), prog};
        }
        return ProbeScore{true, -static_cast<double>(probe.frame), exit_vel};
    }
    const double drop = std::max(0.0, road_y(prog) - probe.at.y - 2.5);
    const double excess_off = std::max(0.0, off - 3.0);
    if (conservative) {
        const double speed_excess = std::max(0.0, probe.speed - speed_cap);
        return ProbeScore{false, prog - 0.8 * off - 12.0 * drop - 8.0 * speed_excess, -off};
    }
    if (!last && end_k - k <= kRefineSeamZone / kRefineApart) {
        const bool near_seam = std::abs(prog - end_k) <= 4.0;
        const double pos_err = near_seam ? btk::core::v_dist(probe.at, target_at) : off;
        const bool has_vel = near_seam && (
            std::abs(probe.velocity.x) > 1e-6 || std::abs(probe.velocity.y) > 1e-6 || std::abs(probe.velocity.z) > 1e-6 ||
            std::abs(target_vel.x) > 1e-6 || std::abs(target_vel.y) > 1e-6 || std::abs(target_vel.z) > 1e-6);
        const double vel_err = has_vel ? btk::core::v_dist(probe.velocity, target_vel) : 0.0;
        const double score = prog - (kRefineSeamPosWeight * pos_err + kRefineSeamVelWeight * vel_err + 12.0 * drop);
        return ProbeScore{false, score, -pos_err};
    }
    return ProbeScore{false, prog - 1.5 * excess_off - 12.0 * drop, probe.speed};
}

Refiner::EvalTailsResult Refiner::eval_tails(
    const std::shared_ptr<PoolSim>& sim,
    const std::vector<std::vector<std::string>>& tails,
    std::optional<int> target_cp,
    std::optional<int> frame_limit,
    bool keep_best_sim) const {
    EvalTailsResult out;
    out.results.assign(tails.size(), std::nullopt);
    if (tails.empty()) return out;

    std::optional<int> best_frame;
    auto reached = [&](const btk::runtime::State& st) noexcept {
        if (!target_cp.has_value()) return st.finished;
        return st.checkpoints >= *target_cp || st.finished;
    };

    auto record_reach = [&](int idx, const btk::runtime::State& st, std::shared_ptr<PoolSim> copy,
                            int used_len, std::vector<std::shared_ptr<PoolSim>>& to_close) {
        if (frame_limit.has_value() && st.frame >= *frame_limit) {
            to_close.push_back(std::move(copy));
            return;
        }
        out.results[static_cast<std::size_t>(idx)] = st.frame;
        if (best_frame.has_value() && st.frame >= *best_frame) {
            to_close.push_back(std::move(copy));
            return;
        }
        if (out.best_sim) to_close.push_back(std::move(out.best_sim));
        best_frame = st.frame;
        out.best_idx = idx;
        out.best_used_len = used_len;
        if (keep_best_sim && target_cp.has_value() && !st.finished) {
            out.best_sim = std::move(copy);
        } else {
            out.best_sim.reset();
            to_close.push_back(std::move(copy));
        }
    };

    std::vector<std::pair<int, const std::vector<std::string>*>> non_empty;
    for (std::size_t i = 0; i < tails.size(); ++i) {
        if (tails[i].empty()) {
            const auto& st = sim->state();
            if (reached(st) && (!frame_limit.has_value() || st.frame < *frame_limit)) {
                out.results[i] = st.frame;
                if (!best_frame.has_value() || st.frame < *best_frame) {
                    best_frame = st.frame;
                    out.best_idx = static_cast<int>(i);
                    out.best_used_len = 0;
                }
            }
            continue;
        }
        non_empty.emplace_back(static_cast<int>(i), &tails[i]);
    }

    try {
        struct ProbeItem {
            int idx = 0;
            const std::vector<std::string>* tail = nullptr;
            std::vector<std::string> probed;
            bool clamped = false;
        };
        std::vector<ProbeItem> probe_items;
        for (const auto& [idx, tail] : non_empty) {
            std::optional<int> max_f;
            if (frame_limit.has_value()) {
                max_f = *frame_limit - sim->state().frame - 1;
            }
            auto [probed, clamped] = clamp_tail_for_probe(*tail, max_f);
            if (!probed.empty()) {
                probe_items.push_back(ProbeItem{idx, tail, std::move(probed), clamped});
            }
        }
        if (!probe_items.empty()) {
            std::vector<SimPool::ProbeCommandsRequest> reqs;
            reqs.reserve(probe_items.size());
            for (const auto& pi : probe_items) {
                reqs.push_back(SimPool::ProbeCommandsRequest{sim, pi.probed});
            }
            const auto states = sim->pool()->probe_commands_many(reqs);
            const int deaths = sim->state().deaths;
            for (std::size_t k = 0; k < probe_items.size(); ++k) {
                const auto& pi = probe_items[k];
                const auto& st = states[k];
                if (!reached(st)) continue;
                if (pi.tail->size() == 1 && !pi.clamped && st.deaths == deaths) {
                    if (frame_limit.has_value() && st.frame >= *frame_limit) continue;
                    out.results[static_cast<std::size_t>(pi.idx)] = st.frame;
                    if (!best_frame.has_value() || st.frame < *best_frame) {
                        if (keep_best_sim && target_cp.has_value() && !st.finished) {
                            auto exact = sim->fork();
                            try {
                                const auto st_ex = exact->run((*pi.tail)[0]);
                                if (st_ex.deaths != deaths || !reached(st_ex)) {
                                    exact->close();
                                    continue;
                                }
                                if (out.best_sim) out.best_sim->close();
                                out.best_sim = std::move(exact);
                            } catch (...) {
                                exact->close();
                                throw;
                            }
                        } else if (out.best_sim) {
                            out.best_sim->close();
                            out.best_sim.reset();
                        }
                        best_frame = st.frame;
                        out.best_idx = pi.idx;
                        out.best_used_len = 1;
                    }
                } else {
                    const std::optional<int> cur_limit = best_frame.has_value() ? best_frame : frame_limit;
                    auto exact_res = replay_tail_exact(sim, *pi.tail, deaths, reached, cur_limit);
                    if (exact_res.has_value()) {
                        std::vector<std::shared_ptr<PoolSim>> to_close;
                        record_reach(pi.idx, exact_res->state, std::move(exact_res->sim), exact_res->used_len, to_close);
                        close_many_sims(to_close);
                    }
                }
            }
        }
        if (keep_best_sim && out.best_idx.has_value() && !out.best_sim &&
            tails[static_cast<std::size_t>(*out.best_idx)].empty()) {
            if (target_cp.has_value() && !sim->state().finished) {
                out.best_sim = sim->fork();
            }
        }
        return out;
    } catch (...) {
        if (out.best_sim) out.best_sim->close();
        throw;
    }
}

std::vector<std::optional<int>> Refiner::arrives_many(
    const std::shared_ptr<PoolSim>& sim,
    const std::vector<std::vector<std::string>>& tails,
    std::optional<int> frame_limit) const {
    return eval_tails(sim, tails, std::nullopt, frame_limit, false).results;
}

std::vector<std::vector<std::string>> Refiner::seam_bridges(
    btk::core::Vec3d at,
    double end_k,
    btk::core::Vec3d target_at,
    const std::vector<std::string>& rest) const {
    const double dist = btk::core::v_dist(at, target_at);
    if (dist > kRefineBridgeNear || rest.empty()) return {};
    const int frames = std::clamp(static_cast<int>(dist / 0.12) + 80, 60, 260);
    const int beyond_idx = std::min(
        static_cast<int>(road_.size()) - 1,
        static_cast<int>(end_k) + static_cast<int>(10.0 / kRefineApart));
    std::vector<std::vector<std::string>> bridges;
    const std::string t_str = fmt2(target_at.x) + "," + fmt2(target_at.z);
    if (beyond_idx > static_cast<int>(end_k) && beyond_idx >= 0) {
        const auto beyond = road_[static_cast<std::size_t>(beyond_idx)];
        if (std::hypot(beyond.x - target_at.x, beyond.z - target_at.z) > 2.0) {
            const std::string b_str = fmt2(beyond.x) + "," + fmt2(beyond.z);
            bridges.push_back({"steer " + std::to_string(frames) + " 1 " + t_str + ";" + b_str});
            bridges.push_back({"steer " + std::to_string(frames) + " 1 " + t_str + ",,rush;" + b_str + ",,rush"});
        }
    }
    bridges.push_back({"steer " + std::to_string(frames + 40) + " 0 " + t_str});
    return bridges;
}

std::vector<std::tuple<int, int, btk::runtime::Probe>> Refiner::pick_beam_candidates(
    const std::vector<ScoredChoice>& scored) const {
    if (scored.empty()) return {};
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
    if (beam_ == 1) return chosen;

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
            if (static_cast<int>(chosen.size()) >= beam_) break;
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
    const int parent_cap = std::max(2, static_cast<int>(std::ceil(static_cast<double>(beam_) / n_parents)));

    // Pass 1: one competitive non-similar child per unrepresented parent
    for (std::size_t idx : by_line) {
        if (static_cast<int>(chosen.size()) >= beam_) break;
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
        if (static_cast<int>(chosen.size()) >= beam_) break;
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
        if (static_cast<int>(chosen.size()) >= beam_) break;
        const auto& c = scored[idx];
        if (!seen_pairs.emplace(c.branch_idx, c.key_mask).second) continue;
        chosen.emplace_back(c.branch_idx, c.key_mask, c.probe);
    }
    return chosen;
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

std::vector<Refiner::ScoredChoice> Refiner::score_branch_probes(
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
    std::map<int, ScoredChoice> best_by_key;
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
            best_by_key[p.keys] = ScoredChoice{sc, off, bi, p.keys, p};
        }
    }
    std::vector<ScoredChoice> out;
    out.reserve(best_by_key.size());
    for (auto& [_, c] : best_by_key) out.push_back(std::move(c));
    return out;
}

std::pair<std::vector<std::string>, std::optional<std::string>> Refiner::drive_roads(
    double k, bool conservative) const {
    const auto orig = orig_seen(k);
    if (conservative) {
        std::vector<std::string> roads;
        if (orig.has_value()) roads.push_back(*orig);
        roads.push_back(seen(k, false, kRefineSafePace));
        roads.push_back(seen(k, false, kRefinePace, true));
        return {dedup_strings(roads), orig};
    }
    std::vector<std::string> roads;
    roads.push_back(seen(k, true));
    if (orig.has_value()) {
        roads.push_back(*orig);
        if (orig->find("precision") != std::string::npos) {
            roads.push_back(seen(k, false));
        }
    } else {
        roads.push_back(seen(k, false));
    }
    return {dedup_strings(roads), orig};
}

std::optional<Refiner::DriveLegResult> Refiner::drive_leg(
    std::shared_ptr<PoolSim> start_sim,
    int best,
    int beam,
    int hold,
    std::optional<int> target_cp,
    std::optional<double> start_k,
    std::optional<double> cp_k,
    std::optional<std::pair<double, double>> exit_dir,
    bool quiet) {
    const int width = std::max(2, beam);
    const int step_hold = hold;
    if (road_.empty()) {
        start_sim->close();
        return std::nullopt;
    }
    const int deaths = start_sim->state().deaths;
    const double k0 = start_k.value_or(along(start_sim->state().at, 0.0, true));
    std::vector<Branch> branches;
    branches.push_back(Branch{start_sim, {}, k0, k0, 0, kRefineHandoffEvery});

    struct Backup {
        std::shared_ptr<PoolSim> sim;
        std::vector<std::string> keys;
        double k = 0.0;
        int bad_key = 0;
    };
    std::vector<Backup> backups;
    std::map<std::size_t, std::set<int>> banned;
    std::map<int, int> hazard_hits;
    constexpr std::size_t kMaxBackups = 28;
    constexpr int kMaxRollbacks = 25;
    constexpr double kBackupGap = 5.0;
    const int stall_limit = std::max(kRefineStallSteps, 96 / std::max(1, step_hold));
    const int recover_steps = std::max(kRefineRecoverSteps, 80 / std::max(1, step_hold));
    double last_backup_k = k0 - kBackupGap;
    double furthest_k = k0;
    int best_cp = start_sim->state().checkpoints;
    int rollbacks = 0;
    int total_rollbacks = 0;
    int bridges_used = 0;
    int recover = 0;

    struct WinState {
        int frame = 0;
        double align = 0.0;
        std::vector<std::string> cmds;
        std::shared_ptr<PoolSim> sim;
    };
    std::optional<WinState> found;
    const double end_k = static_cast<double>(road_.size() - 1);
    const btk::core::Vec3d zero_vel{0.0, 0.0, 0.0};
    const btk::core::Vec3d end_at = road_.back();
    const int saved_beam = beam_;
    beam_ = width;

    auto leg_reached = [&](const btk::runtime::State& st) noexcept {
        if (!target_cp.has_value()) return st.finished;
        return st.checkpoints >= *target_cp || st.finished;
    };

    auto win_alignment = [&](const btk::runtime::State& st) noexcept {
        const bool has_vel = std::abs(st.velocity.x) > 1e-6 ||
                             std::abs(st.velocity.y) > 1e-6 ||
                             std::abs(st.velocity.z) > 1e-6;
        if (exit_dir.has_value() && has_vel) {
            return st.velocity.x * exit_dir->first + st.velocity.z * exit_dir->second;
        }
        return st.speed();
    };

    auto record_win = [&](std::shared_ptr<PoolSim> win_sim, const std::vector<std::string>& win_keys) {
        const double align = win_alignment(win_sim->state());
        const bool better = !found.has_value()
            ? (win_sim->state().frame < best)
            : (win_sim->state().frame < found->frame ||
               (win_sim->state().frame == found->frame && align > found->align));
        if (better) {
            if (found.has_value() && found->sim) found->sim->close();
            std::shared_ptr<PoolSim> keep;
            if (target_cp.has_value() && !win_sim->state().finished) {
                keep = win_sim;
            } else {
                win_sim->close();
            }
            found = WinState{win_sim->state().frame, align, win_keys, std::move(keep)};
        } else {
            win_sim->close();
        }
    };

    auto do_rollback = [&](double fail_k) -> bool {
        if (backups.empty() || rollbacks >= kMaxRollbacks) return false;
        const int bucket = static_cast<int>(std::floor(fail_k / 8.0));
        const int hits = ++hazard_hits[bucket];
        std::vector<std::shared_ptr<PoolSim>> bsims;
        for (const auto& b : branches) bsims.push_back(b.sim);
        close_many_sims(bsims);
        branches.clear();
        ++rollbacks;
        ++total_rollbacks;
        if (hits >= 2) {
            std::set<std::size_t> tried_idx;
            for (double rewind_dist : {10.0, 18.0, 2.0, 0.0}) {
                std::optional<std::size_t> cand_idx;
                for (std::size_t idx = backups.size(); idx-- > 0;) {
                    if (backups[idx].k <= fail_k - rewind_dist + 1e-6) {
                        cand_idx = idx;
                        break;
                    }
                }
                if (!cand_idx.has_value()) cand_idx = 0;
                if (!tried_idx.insert(*cand_idx).second) continue;
                auto& snap = backups[*cand_idx];
                auto bridged = bridge_hazard(snap.sim, snap.k, fail_k, deaths);
                if (bridged.has_value()) {
                    auto new_keys = snap.keys;
                    new_keys.insert(new_keys.end(), bridged->commands.begin(), bridged->commands.end());
                    std::vector<std::shared_ptr<PoolSim>> drop_sims;
                    for (std::size_t di = *cand_idx; di < backups.size(); ++di) {
                        drop_sims.push_back(backups[di].sim);
                    }
                    close_many_sims(drop_sims);
                    backups.erase(backups.begin() + static_cast<std::ptrdiff_t>(*cand_idx), backups.end());
                    ++bridges_used;
                    if (leg_reached(bridged->sim->state())) {
                        record_win(bridged->sim, new_keys);
                        return false;
                    }
                    furthest_k = std::max(furthest_k, bridged->prog);
                    backups.push_back(Backup{bridged->sim->fork(), new_keys, bridged->prog, 0});
                    while (backups.size() > kMaxBackups) {
                        backups.front().sim->close();
                        backups.erase(backups.begin());
                    }
                    branches.push_back(Branch{bridged->sim, std::move(new_keys), bridged->prog, bridged->prog, 0, kRefineHandoffEvery});
                    last_backup_k = bridged->prog;
                    recover = 0;
                    return true;
                }
            }
        }
        auto snap = std::move(backups.back());
        backups.pop_back();
        banned[snap.keys.size()].insert(snap.bad_key);
        branches.push_back(Branch{std::move(snap.sim), std::move(snap.keys), snap.k, snap.k, 0, kRefineHandoffEvery});
        last_backup_k = snap.k;
        recover = recover_steps;
        return true;
    };

    auto cleanup_all = [&]() {
        beam_ = saved_beam;
        std::vector<std::shared_ptr<PoolSim>> all;
        for (const auto& b : branches) all.push_back(b.sim);
        for (const auto& bk : backups) all.push_back(bk.sim);
        if (found.has_value() && found->sim) all.push_back(found->sim);
        close_many_sims(all);
    };

    try {
        while (!branches.empty()) {
            const auto lead_it = std::max_element(
                branches.begin(), branches.end(),
                [](const Branch& a, const Branch& b) { return a.k < b.k; });
            const int limit_frame = found.has_value() ? found->frame : best;
            if (lead_it->sim->state().frame >= limit_frame - step_hold) break;

            std::vector<ScoredChoice> scored;
            struct ActiveMeta {
                int bi = 0;
                std::vector<int> cand_keys;
                std::vector<std::string> roads;
                std::optional<std::string> orig_road;
                bool conservative = false;
                std::size_t req_start = 0;
            };
            std::vector<ActiveMeta> active_meta;
            std::vector<SimPool::ProbeRequest> primary_reqs;
            const int drive_after = (width >= 6) ? 96 : 120;

            for (std::size_t bi = 0; bi < branches.size(); ++bi) {
                const auto& branch = branches[bi];
                if (branch.sim->state().ball.empty()) {
                    btk::runtime::Probe p_wait;
                    p_wait.keys = 0;
                    p_wait.frame = branch.sim->state().frame + step_hold;
                    p_wait.deaths = deaths;
                    p_wait.checkpoints = branch.sim->state().checkpoints;
                    p_wait.finished = false;
                    p_wait.at = branch.sim->state().at;
                    p_wait.speed = 0.0;
                    scored.push_back(ScoredChoice{ProbeScore{false, branch.k, 0.0}, 0.0, static_cast<int>(bi), 0, p_wait});
                    continue;
                }
                const bool conservative = recover > 0;
                auto [roads, orig_road] = drive_roads(branch.k, conservative);
                std::vector<int> cand_keys;
                const auto ban_it = banned.find(branch.keys.size());
                if (ban_it != banned.end()) {
                    for (int m : keys_) {
                        if (!ban_it->second.contains(m)) cand_keys.push_back(m);
                    }
                }
                if (cand_keys.empty()) cand_keys = keys_;
                const std::size_t req_start = primary_reqs.size();
                for (const auto& road_str : roads) {
                    primary_reqs.push_back(SimPool::ProbeRequest{branch.sim, step_hold, drive_after, cand_keys, road_str});
                }
                active_meta.push_back(ActiveMeta{
                    static_cast<int>(bi), std::move(cand_keys), std::move(roads),
                    std::move(orig_road), conservative, req_start});
            }

            const auto primary_out = probe_many_reqs(primary_reqs);
            std::vector<std::vector<btk::runtime::Probe>> branch_tries(active_meta.size());
            struct FallbackMeta { std::size_t idx_m = 0; std::size_t fb_start = 0; std::size_t fb_len = 0; };
            std::vector<FallbackMeta> fallback_meta;
            std::vector<SimPool::ProbeRequest> fallback_reqs;

            for (std::size_t idx_m = 0; idx_m < active_meta.size(); ++idx_m) {
                const auto& meta = active_meta[idx_m];
                const auto& branch = branches[static_cast<std::size_t>(meta.bi)];
                auto& tries = branch_tries[idx_m];
                for (std::size_t r_off = 0; r_off < meta.roads.size(); ++r_off) {
                    for (const auto& p : primary_out[meta.req_start + r_off]) {
                        if (p.deaths == deaths) tries.push_back(p);
                    }
                }
                if (!meta.conservative) {
                    int on_track = 0;
                    for (const auto& p : tries) {
                        if (p.finished || road_y(along(p.at, branch.k)) - p.at.y <= 4.0) ++on_track;
                    }
                    if (on_track < 3) {
                        std::vector<std::string> fb_roads;
                        if (meta.orig_road.has_value()) fb_roads.push_back(seen(branch.k, false));
                        fb_roads.push_back(seen(branch.k, false, kRefineSafePace));
                        fb_roads.push_back(seen(branch.k, false, kRefinePace, true));
                        const std::size_t fb_start = fallback_reqs.size();
                        for (const auto& r_str : fb_roads) {
                            fallback_reqs.push_back(SimPool::ProbeRequest{
                                branch.sim, step_hold, drive_after, meta.cand_keys, r_str});
                        }
                        fallback_meta.push_back(FallbackMeta{idx_m, fb_start, fb_roads.size()});
                    }
                }
            }

            if (!fallback_reqs.empty()) {
                const auto fb_out = probe_many_reqs(fallback_reqs);
                for (const auto& fm : fallback_meta) {
                    auto& tries = branch_tries[fm.idx_m];
                    for (std::size_t r_off = 0; r_off < fm.fb_len; ++r_off) {
                        for (const auto& p : fb_out[fm.fb_start + r_off]) {
                            if (p.deaths == deaths) tries.push_back(p);
                        }
                    }
                }
            }

            for (std::size_t idx_m = 0; idx_m < active_meta.size(); ++idx_m) {
                const auto& meta = active_meta[idx_m];
                ++probes_;
                auto sc_list = score_branch_probes(
                    meta.bi, branches[static_cast<std::size_t>(meta.bi)], branch_tries[idx_m],
                    end_k, end_at, zero_vel, true, meta.conservative,
                    0.38, 4.5, target_cp, cp_k, exit_dir, step_hold);
                scored.insert(scored.end(), std::make_move_iterator(sc_list.begin()), std::make_move_iterator(sc_list.end()));
            }

            if (scored.empty()) {
                if (!do_rollback(lead_it->k)) break;
                continue;
            }

            const auto picks = pick_beam_candidates(scored);
            const int lead_bi = std::get<0>(picks[0]);
            const int lead_key = std::get<1>(picks[0]);
            const auto& lead_parent = branches[static_cast<std::size_t>(lead_bi)];
            const auto [lead_prog, lead_off] = !lead_parent.sim->state().ball.empty()
                ? along_offset(lead_parent.sim->state().at, lead_parent.k)
                : std::make_pair(lead_parent.k, 0.0);
            const double lead_drop = !lead_parent.sim->state().ball.empty()
                ? std::max(0.0, road_y(lead_prog) - lead_parent.sim->state().at.y)
                : 0.0;
            if (!lead_parent.sim->state().ball.empty() &&
                lead_parent.stalled == 0 &&
                lead_off <= 3.0 &&
                lead_drop <= 2.0 &&
                lead_parent.k >= last_backup_k + kBackupGap &&
                !banned.contains(lead_parent.keys.size())) {
                backups.push_back(Backup{lead_parent.sim->fork(), lead_parent.keys, lead_parent.k, lead_key});
                last_backup_k = lead_parent.k;
                while (backups.size() > kMaxBackups) {
                    backups.front().sim->close();
                    backups.erase(backups.begin());
                }
            }

            const double lead_parent_k = lead_parent.k;
            branches = advance_beam(branches, picks, step_hold, false);
            {
                std::vector<std::shared_ptr<PoolSim>> bsims;
                bsims.reserve(branches.size());
                for (const auto& b : branches) bsims.push_back(b.sim);
                wait_all_sims(bsims);
            }

            if (recover > 0) --recover;

            std::vector<Branch> surviving;
            std::vector<std::shared_ptr<PoolSim>> dead_sims;
            double fail_k = lead_parent_k;
            auto next_branches = std::move(branches);
            branches.clear();
            for (auto& branch : next_branches) {
                const auto state = branch.sim->receive();
                if (state.deaths != deaths) {
                    fail_k = std::max(fail_k, branch.k);
                    dead_sims.push_back(branch.sim);
                    continue;
                }
                if (leg_reached(state)) {
                    record_win(branch.sim, branch.keys);
                    continue;
                }
                if (!state.ball.empty()) {
                    const auto [new_k, new_off] = along_offset(state.at, branch.k);
                    if (road_y(new_k) - state.at.y > 4.5) {
                        fail_k = std::max(fail_k, new_k);
                        dead_sims.push_back(branch.sim);
                        continue;
                    }
                    branch.k = new_k;
                    if (state.checkpoints > best_cp) {
                        best_cp = state.checkpoints;
                        rollbacks = 0;
                    }
                    furthest_k = std::max(furthest_k, branch.k);
                    if (branch.k > branch.best_k + 0.35 && new_off <= 4.5) {
                        branch.best_k = branch.k;
                        branch.stalled = 0;
                    } else {
                        branch.stalled += 1;
                    }
                }
                if (branch.stalled >= stall_limit) {
                    fail_k = std::max(fail_k, branch.k);
                    dead_sims.push_back(branch.sim);
                    continue;
                }
                surviving.push_back(std::move(branch));
            }
            close_many_sims(dead_sims);
            branches = std::move(surviving);
            if (found.has_value()) break;
            if (branches.empty()) {
                if (!do_rollback(fail_k)) break;
            }
        }

        if (found.has_value()) {
            if (!quiet) {
                emit("  continuous beam drive (hold=" + std::to_string(step_hold) +
                     ", beam=" + std::to_string(width) + "): arrives at " +
                     std::to_string(found->frame) + " (saved " + std::to_string(best - found->frame) +
                     " frames, " + std::to_string(total_rollbacks) + " rollbacks, " +
                     std::to_string(bridges_used) + " bridges)");
            }
            DriveLegResult res{std::move(found->sim), std::move(found->cmds), found->frame};
            found.reset();
            cleanup_all();
            return res;
        }
        if (!quiet) {
            emit("  continuous beam drive (hold=" + std::to_string(step_hold) +
                 ", beam=" + std::to_string(width) + "): did not beat " + std::to_string(best) +
                 " (reached " + std::to_string(static_cast<int>(std::llround(furthest_k))) +
                 " of " + std::to_string(static_cast<int>(std::llround(end_k))) + " points, " +
                 std::to_string(total_rollbacks) + " rollbacks, " +
                 std::to_string(bridges_used) + " bridges)");
        }
        cleanup_all();
        return std::nullopt;
    } catch (...) {
        cleanup_all();
        throw;
    }
}

std::pair<std::vector<std::string>, int> Refiner::maybe_polish(
    const std::vector<std::string>& cmds, int frame) {
    if (!cfg_.multiscale) return {cmds, frame};
    auto res = polish(&cmds, frame);
    if (res.frame.has_value() && *res.frame < frame) {
        return {std::move(res.commands), *res.frame};
    }
    return {cmds, frame};
}

std::optional<std::pair<std::vector<std::string>, int>> Refiner::drive(
    int best,
    std::optional<int> beam,
    std::optional<int> hold) {
    const int width = std::max(2, beam.value_or(std::max(3, beam_)));
    const int step_hold = hold.value_or(hold_);
    if (road_.empty()) return std::nullopt;
    auto res = drive_leg(cfg_.start(std::nullopt), best, width, step_hold);
    if (!res.has_value()) return std::nullopt;
    if (res->sim) res->sim->close();
    return maybe_polish(res->commands, res->frame);
}

std::optional<std::pair<std::vector<std::string>, int>> Refiner::drive_sectors(
    int best,
    const std::vector<int>& cp_frames,
    std::optional<int> beam,
    std::optional<int> hold,
    const std::vector<int>* cp_splits,
    const std::vector<btk::core::Vec3d>* cp_positions) {
    if (road_.empty() || cp_frames.empty()) return drive(best, beam, hold);
    const int width = std::max(2, beam.value_or(std::max(3, beam_)));
    const int step_hold = hold.value_or(hold_);
    auto cur_sim = cfg_.start(std::nullopt);
    try {
        const int first_frame = cur_sim->state().frame;
        const auto first_at = cur_sim->state().at;
        double cur_k = along(first_at, 0.0, true);
        std::vector<std::string> acc_cmds;

        std::vector<std::optional<int>> leg_targets;
        for (std::size_t i = 0; i < cp_frames.size(); ++i) leg_targets.push_back(static_cast<int>(i + 1));
        leg_targets.push_back(std::nullopt);

        std::vector<int> leg_starts = {first_frame};
        leg_starts.insert(leg_starts.end(), cp_frames.begin(), cp_frames.end());
        std::vector<int> leg_ends = cp_frames;
        leg_ends.push_back(best);

        std::vector<btk::core::Vec3d> leg_start_at = {first_at};
        if (cp_positions) {
            leg_start_at.insert(leg_start_at.end(), cp_positions->begin(), cp_positions->end());
        }

        std::vector<std::vector<std::string>> leg_incumbent;
        if (cp_splits && cp_splits->size() == cp_frames.size()) {
            int prev_i = 0;
            for (int split_i : *cp_splits) {
                leg_incumbent.emplace_back(
                    cfg_.commands.begin() + prev_i, cfg_.commands.begin() + split_i);
                prev_i = split_i;
            }
            leg_incumbent.emplace_back(cfg_.commands.begin() + prev_i, cfg_.commands.end());
        }

        const auto seen_cfg = sector_configs(step_hold, width);
        std::vector<std::optional<double>> cp_ks;
        if (cp_positions) {
            double hint_cp = cur_k;
            for (const auto& pos : *cp_positions) {
                const double k_cp = along(pos, hint_cp, true);
                cp_ks.push_back(k_cp);
                hint_cp = std::max(hint_cp, k_cp);
            }
        }
        cp_ks.push_back(std::nullopt);

        bool improved_any = false;
        for (std::size_t idx = 0; idx < leg_targets.size(); ++idx) {
            const auto target_cp = leg_targets[idx];
            cur_sim->rebase();
            const int base_dur = std::max(120, leg_ends[idx] - leg_starts[idx]);
            int leg_limit = !target_cp.has_value() ? best : (cur_sim->state().frame + base_dur + 180);
            struct LegWin {
                std::shared_ptr<PoolSim> sim;
                std::vector<std::string> cmds;
                int frame = 0;
                std::string tag;
            };
            std::optional<LegWin> leg_win;
            const std::optional<double> cp_k = (idx < cp_ks.size()) ? cp_ks[idx] : std::nullopt;
            const auto exit_dir = cp_k.has_value() ? road_tangent(*cp_k) : std::nullopt;
            bool has_push = false;
            if (idx < leg_incumbent.size()) {
                for (const auto& cmd : leg_incumbent[idx]) {
                    if (cmd.find("push") != std::string::npos) { has_push = true; break; }
                }
            }
            std::optional<btk::core::Vec3d> start_at;
            if (idx < leg_start_at.size()) start_at = leg_start_at[idx];

            if (has_push) {
                auto inc_res = replay_or_bridge_incumbent_sector(cur_sim, leg_incumbent[idx], target_cp, start_at);
                if (inc_res.has_value()) {
                    leg_win = LegWin{std::move(inc_res->keep_sim), std::move(inc_res->used), inc_res->frame, "push kept"};
                }
            } else {
                bool inc_tried = false;
                if (idx < leg_incumbent.size() && start_at.has_value() &&
                    cur_sim->state().frame == leg_starts[idx] &&
                    btk::core::v_dist(cur_sim->state().at, *start_at) < 0.05) {
                    inc_tried = true;
                    auto inc_res = replay_incumbent_sector(cur_sim, leg_incumbent[idx], target_cp);
                    if (inc_res.has_value()) {
                        leg_limit = std::min(leg_limit, inc_res->frame);
                        leg_win = LegWin{std::move(inc_res->keep_sim), std::move(inc_res->used), inc_res->frame, "kept"};
                    }
                }
                try {
                    for (const auto& [cand_hold, cand_beam] : seen_cfg) {
                        auto res = drive_leg(
                            cur_sim->fork(), leg_limit, cand_beam, cand_hold,
                            target_cp, cur_k, cp_k, exit_dir, true);
                        if (res.has_value()) {
                            if (leg_win.has_value() && leg_win->sim) leg_win->sim->close();
                            leg_limit = res->frame;
                            leg_win = LegWin{
                                std::move(res->sim), std::move(res->commands), res->frame,
                                "hold=" + std::to_string(cand_hold) + ", beam=" + std::to_string(cand_beam)};
                            improved_any = true;
                        }
                    }
                    if (!leg_win.has_value() && step_hold < 8 &&
                        std::find(seen_cfg.begin(), seen_cfg.end(), std::make_pair(8, width)) == seen_cfg.end()) {
                        auto res = drive_leg(
                            cur_sim->fork(), leg_limit, width, 8,
                            target_cp, cur_k, cp_k, exit_dir, true);
                        if (res.has_value()) {
                            leg_limit = res->frame;
                            leg_win = LegWin{
                                std::move(res->sim), std::move(res->commands), res->frame,
                                "hold=8, beam=" + std::to_string(width)};
                            improved_any = true;
                        }
                    }
                    if (!leg_win.has_value() && idx < leg_incumbent.size() && !inc_tried) {
                        auto inc_res = replay_or_bridge_incumbent_sector(
                            cur_sim, leg_incumbent[idx], target_cp, start_at);
                        if (inc_res.has_value()) {
                            leg_win = LegWin{
                                std::move(inc_res->keep_sim), std::move(inc_res->used),
                                inc_res->frame, "incumbent fallback"};
                        }
                    }
                } catch (...) {
                    if (leg_win.has_value() && leg_win->sim) leg_win->sim->close();
                    throw;
                }
            }
            if (!leg_win.has_value()) {
                emit("  sector-chained beam drive: stalled on sector " + std::to_string(idx + 1));
                cur_sim->close();
                return std::nullopt;
            }
            int step_cnt = 0;
            for (const auto& c : leg_win->cmds) {
                if (parse_step_cmd(c).has_value()) ++step_cnt;
            }
            if (cfg_.multiscale && step_cnt >= 2) {
                auto polished = polish_leg(cur_sim, leg_win->cmds, leg_win->frame, target_cp, {4, 2, 1});
                if (polished.has_value()) {
                    if (leg_win->sim) leg_win->sim->close();
                    const int saved_p = leg_win->frame - polished->frame;
                    leg_win->sim = std::move(polished->sim);
                    leg_win->cmds = std::move(polished->commands);
                    leg_win->frame = polished->frame;
                    leg_win->tag += " + polish -" + std::to_string(saved_p) + "f";
                    improved_any = true;
                }
            }
            const int took = leg_win->frame - cur_sim->state().frame;
            emit("  sector " + std::to_string(idx + 1) + " beam drive (" + leg_win->tag + "): " +
                 std::to_string(took) + " frames (base " + std::to_string(base_dur) +
                 ", total " + std::to_string(leg_win->frame) + ")");
            cur_sim->close();
            cur_sim = std::move(leg_win->sim);
            acc_cmds.insert(acc_cmds.end(), leg_win->cmds.begin(), leg_win->cmds.end());
            if (!cur_sim) {
                if (leg_win->frame < best && improved_any) {
                    emit("  sector-chained beam drive: arrives at " + std::to_string(leg_win->frame) +
                         " (saved " + std::to_string(best - leg_win->frame) + " frames)");
                    return std::make_pair(std::move(acc_cmds), leg_win->frame);
                }
                return std::nullopt;
            }
            cur_k = along(cur_sim->state().at, cur_k, true);
        }
        if (cur_sim) cur_sim->close();
        return std::nullopt;
    } catch (...) {
        if (cur_sim && !cur_sim->closed()) cur_sim->close();
        throw;
    }
}

std::optional<Refiner::DriveLegResult> Refiner::polish_leg(
    const std::shared_ptr<PoolSim>& start_sim,
    const std::vector<std::string>& leg_cmds,
    int best_frame,
    std::optional<int> target_cp,
    const std::vector<int>& scales) {
    auto best_runs = coalesce_steps(leg_cmds);
    if (best_runs.size() < 2) return std::nullopt;
    int best = best_frame;
    std::shared_ptr<PoolSim> best_sim;
    bool improved = false;
    const int deaths = start_sim->state().deaths;

    auto reached_fn = [&](const btk::runtime::State& st) noexcept {
        if (!target_cp.has_value()) return st.finished;
        return st.checkpoints >= *target_cp || st.finished;
    };

    try {
        for (int delta : scales) {
            auto cur_sim = start_sim->fork();
            try {
                std::size_t idx = 0;
                while (idx + 1 < best_runs.size()) {
                    if (cur_sim->pool()->workers() > 8) {
                        struct Group {
                            std::size_t off = 0;
                            std::vector<std::string> prefix;
                            std::vector<std::vector<std::string>> cands;
                        };
                        std::vector<Group> groups;
                        std::size_t total_tails = 0;
                        for (std::size_t off = 0; off < 4; ++off) {
                            if (idx + off + 1 >= best_runs.size()) break;
                            if (off > 0 && !parse_step_cmd(best_runs[idx + off - 1]).has_value()) break;
                            auto cands_off = boundary_candidates(best_runs, idx + off, delta, cfg_.diagonal);
                            if (off > 0 && total_tails + cands_off.size() > static_cast<std::size_t>(cur_sim->pool()->workers())) {
                                break;
                            }
                            std::vector<std::string> pref(
                                best_runs.begin() + static_cast<std::ptrdiff_t>(idx),
                                best_runs.begin() + static_cast<std::ptrdiff_t>(idx + off));
                            total_tails += cands_off.size();
                            groups.push_back(Group{off, std::move(pref), std::move(cands_off)});
                        }
                        if (groups.size() > 1 && total_tails > 0) {
                            struct Entry {
                                std::size_t off = 0;
                                std::vector<std::string> full_tail;
                                std::vector<std::string> probed;
                            };
                            std::vector<Entry> all_entries;
                            std::vector<std::tuple<std::size_t, std::size_t, std::size_t>> group_slices;
                            const int max_f = best - 1 - cur_sim->state().frame;
                            for (const auto& g : groups) {
                                const std::size_t start_pos = all_entries.size();
                                for (const auto& cand : g.cands) {
                                    auto full_tail = g.prefix;
                                    full_tail.insert(full_tail.end(), cand.begin(), cand.end());
                                    auto [probed, _] = clamp_tail_for_probe(full_tail, max_f);
                                    if (!probed.empty()) {
                                        all_entries.push_back(Entry{g.off, std::move(full_tail), std::move(probed)});
                                    }
                                }
                                group_slices.emplace_back(g.off, start_pos, all_entries.size());
                            }
                            std::vector<btk::runtime::State> states;
                            if (!all_entries.empty()) {
                                std::vector<SimPool::ProbeCommandsRequest> reqs;
                                reqs.reserve(all_entries.size());
                                for (const auto& e : all_entries) {
                                    reqs.push_back(SimPool::ProbeCommandsRequest{cur_sim, e.probed});
                                }
                                states = cur_sim->pool()->probe_commands_many(reqs);
                            }
                            auto advance_cur = [&](const std::vector<std::string>& step_slice, bool more_after) {
                                if (step_slice.size() > 1 && more_after) {
                                    const auto st = cur_sim->run_many(step_slice);
                                    return st.deaths != deaths || st.finished ||
                                           (target_cp.has_value() && st.checkpoints >= *target_cp);
                                }
                                for (const auto& cmd : step_slice) {
                                    const auto st = cur_sim->run(cmd);
                                    if (st.deaths != deaths || st.finished ||
                                        (target_cp.has_value() && st.checkpoints >= *target_cp)) {
                                        return true;
                                    }
                                }
                                return false;
                            };
                            bool advanced = false;
                            bool broke = false;
                            for (const auto& [off, g_start, g_end] : group_slices) {
                                std::vector<std::vector<std::string>> reaching_tails;
                                for (std::size_t k = g_start; k < g_end; ++k) {
                                    if (reached_fn(states[k])) reaching_tails.push_back(all_entries[k].full_tail);
                                }
                                if (reaching_tails.empty()) continue;
                                auto et = eval_tails(cur_sim, reaching_tails, target_cp, best, target_cp.has_value());
                                if (et.best_idx.has_value()) {
                                    const int win_frame = *et.results[static_cast<std::size_t>(*et.best_idx)];
                                    if (best_sim) best_sim->close();
                                    best = win_frame;
                                    best_sim = std::move(et.best_sim);
                                    std::vector<std::string> next_runs(
                                        best_runs.begin(), best_runs.begin() + static_cast<std::ptrdiff_t>(idx));
                                    const auto& wt = reaching_tails[static_cast<std::size_t>(*et.best_idx)];
                                    next_runs.insert(next_runs.end(), wt.begin(), wt.begin() + et.best_used_len);
                                    best_runs = std::move(next_runs);
                                    improved = true;
                                    const std::size_t end_s = std::min(best_runs.size(), idx + off + 1);
                                    std::vector<std::string> step_slice(
                                        best_runs.begin() + static_cast<std::ptrdiff_t>(idx),
                                        best_runs.begin() + static_cast<std::ptrdiff_t>(end_s));
                                    broke = advance_cur(step_slice, idx + off + 1 < best_runs.size());
                                    idx += off + 1;
                                    advanced = true;
                                    break;
                                }
                            }
                            if (broke) break;
                            if (!advanced) {
                                std::vector<std::string> step_slice(
                                    best_runs.begin() + static_cast<std::ptrdiff_t>(idx),
                                    best_runs.begin() + static_cast<std::ptrdiff_t>(idx + groups.size()));
                                broke = advance_cur(step_slice, idx + groups.size() < best_runs.size());
                                idx += groups.size();
                                if (broke) break;
                            }
                            continue;
                        }
                    }

                    const auto cands = boundary_candidates(best_runs, idx, delta, cfg_.diagonal);
                    if (!cands.empty()) {
                        auto et = eval_tails(cur_sim, cands, target_cp, best, target_cp.has_value());
                        if (et.best_idx.has_value()) {
                            const int win_frame = *et.results[static_cast<std::size_t>(*et.best_idx)];
                            if (best_sim) best_sim->close();
                            best = win_frame;
                            best_sim = std::move(et.best_sim);
                            std::vector<std::string> next_runs(
                                best_runs.begin(), best_runs.begin() + static_cast<std::ptrdiff_t>(idx));
                            const auto& wt = cands[static_cast<std::size_t>(*et.best_idx)];
                            next_runs.insert(next_runs.end(), wt.begin(), wt.begin() + et.best_used_len);
                            best_runs = std::move(next_runs);
                            improved = true;
                        }
                    }
                    if (idx >= best_runs.size()) break;
                    const auto st = cur_sim->run(best_runs[idx]);
                    if (st.deaths != deaths || st.finished) break;
                    if (target_cp.has_value() && st.checkpoints >= *target_cp) break;
                    ++idx;
                }
            } catch (...) {
                cur_sim->close();
                throw;
            }
            cur_sim->close();
            best_runs = coalesce_steps(best_runs);
        }
        if (!improved) return std::nullopt;
        return DriveLegResult{std::move(best_sim), std::move(best_runs), best};
    } catch (...) {
        if (best_sim) best_sim->close();
        throw;
    }
}

RefineResult Refiner::polish(
    const std::vector<std::string>* commands,
    std::optional<int> best,
    const std::vector<int>& scales) {
    const auto seq = commands ? *commands : cfg_.commands;
    auto start_sim = cfg_.start(std::nullopt);
    try {
        if (!best.has_value()) {
            auto probe_sim = start_sim->fork();
            try {
                const int deaths = probe_sim->state().deaths;
                for (const auto& cmd : seq) {
                    const auto st = probe_sim->run(cmd);
                    if (st.deaths != deaths) {
                        probe_sim->close();
                        start_sim->close();
                        return RefineResult{seq, std::nullopt};
                    }
                    if (st.finished) {
                        best = st.frame;
                        break;
                    }
                }
            } catch (...) {
                probe_sim->close();
                throw;
            }
            probe_sim->close();
            if (!best.has_value()) {
                start_sim->close();
                return RefineResult{seq, std::nullopt};
            }
        }
        start_sim->rebase();
        auto res = polish_leg(start_sim, seq, *best, std::nullopt, scales);
        start_sim->close();
        if (!res.has_value()) return RefineResult{seq, best};
        if (res->sim) res->sim->close();
        emit("  multiscale polish: arrives at " + std::to_string(res->frame) +
             " (saved " + std::to_string(*best - res->frame) + " frames)");
        return RefineResult{std::move(res->commands), res->frame};
    } catch (...) {
        if (start_sim && !start_sim->closed()) start_sim->close();
        throw;
    }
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

std::pair<std::vector<std::string>, int> Refiner::refine_stretches(
    const std::vector<bool>& absorbable, int best) {
    const auto stretches = find_stretches(cfg_.commands, &absorbable);
    std::shared_ptr<PoolSim> sim = cfg_.start(std::nullopt);
    std::shared_ptr<PoolSim> as_is;
    std::shared_ptr<PoolSim> start_fork;

    auto cleanup_owned = [&]() {
        if (sim && !sim->closed()) sim->close();
        if (as_is && !as_is->closed()) as_is->close();
        if (start_fork && !start_fork->closed()) start_fork->close();
    };

    try {
        std::vector<std::string> out;
        double k = 0.0;
        int n = 0;
        int gained = 0;
        std::deque<std::tuple<int, int, int>> pending;
        const int total_cmds = static_cast<int>(cfg_.commands.size());

        while (n < total_cmds || !pending.empty()) {
            if (pending.empty()) {
                auto it = stretches.find(n);
                if (it == stretches.end()) {
                    sim->run(cfg_.commands[static_cast<std::size_t>(n)]);
                    out.push_back(cfg_.commands[static_cast<std::size_t>(n)]);
                    ++n;
                    continue;
                }
                pending.emplace_back(n, it->second, 0);
                n = it->second;
            }
            const auto [seg_start, seg_end, depth] = pending.front();
            pending.pop_front();
            std::vector<std::string> was(cfg_.commands.begin() + seg_start, cfg_.commands.begin() + seg_end);
            std::vector<std::string> rest(cfg_.commands.begin() + seg_end, cfg_.commands.end());
            sim->rebase();
            as_is = sim->fork();
            std::vector<double> ends;
            std::vector<int> cmd_frames;
            const int seg_began = sim->state().frame;
            for (const auto& cmd : was) {
                const auto st = as_is->run(cmd);
                ends.push_back(along(st.at, ends.empty() ? k : ends.back(), true));
                cmd_frames.push_back(st.frame - seg_began);
            }
            const int took = as_is->state().frame - seg_began;
            const bool last = as_is->state().finished;
            const auto target_at = as_is->state().at;
            const auto target_vel = as_is->state().velocity;
            const double k0 = along(sim->state().at, k);
            k = k0;
            const int began = sim->state().frame;
            const int deaths = sim->state().deaths;
            start_fork = (took >= kRefineLeast) ? sim->fork() : nullptr;

            std::vector<int> hand_indices = {static_cast<int>(was.size()) - 1};
            if (was.size() > 2) hand_indices.insert(hand_indices.begin(), static_cast<int>(was.size()) - 2);
            const double hand_start = std::max(
                hand_indices[0] > 0 ? ends[static_cast<std::size_t>(hand_indices[0] - 1)] : k0,
                ends.back() - kRefineHand);

            struct FoundStretch {
                int arrives = 0;
                std::vector<std::string> keys;
                std::vector<std::string> prefix;
            };
            std::optional<FoundStretch> found;
            std::string why = "ran out of frames";
            std::vector<std::optional<int>> handed;

            struct StretchBackup {
                std::shared_ptr<PoolSim> sim;
                std::vector<std::string> keys;
                double k = 0.0;
                int bad_key = 0;
            };
            std::vector<StretchBackup> backups;
            std::map<std::size_t, std::set<int>> banned;
            int rollbacks = 0;
            int recover = 0;
            std::vector<Branch> branches;
            branches.push_back(Branch{std::move(sim), {}, k, k, 0, kRefineHandoffEvery});
            double last_k = k;
            int last_steps = 0;

            auto try_handoff = [&](const Branch& branch, bool at_end, const std::vector<int>& extra_backs) {
                std::vector<std::vector<std::string>> tails;
                std::vector<std::vector<std::string>> tail_parts;
                std::set<std::vector<std::string>> seen_tails;
                auto add_tail = [&](const std::vector<std::string>& prefix) {
                    if (!seen_tails.insert(prefix).second) return;
                    tail_parts.push_back(prefix);
                    auto full = prefix;
                    full.insert(full.end(), rest.begin(), rest.end());
                    tails.push_back(std::move(full));
                };
                for (int back : hand_indices) {
                    const double prev_end = (back > 0) ? ends[static_cast<std::size_t>(back - 1)] : k0;
                    if (at_end || branch.k >= prev_end - 2.0 || branch.k >= ends.back() - kRefineHand) {
                        add_tail(std::vector<std::string>(was.begin() + back, was.end()));
                    }
                }
                for (int back : extra_backs) {
                    if (back > 0 && back < static_cast<int>(was.size())) {
                        add_tail(std::vector<std::string>(was.begin() + back, was.end()));
                    }
                }
                if (btk::core::v_dist(branch.sim->state().at, target_at) < kRefineNear) {
                    add_tail({});
                }
                for (const auto& bridge : seam_bridges(branch.sim->state().at, ends.back(), target_at, rest)) {
                    add_tail(bridge);
                }
                if (tails.empty()) return;
                const auto results = arrives_many(branch.sim, tails, found.has_value() ? found->arrives : best);
                handed.insert(handed.end(), results.begin(), results.end());
                for (std::size_t i = 0; i < results.size(); ++i) {
                    if (results[i].has_value() && *results[i] < (found.has_value() ? found->arrives : best)) {
                        found = FoundStretch{*results[i], branch.keys, tail_parts[i]};
                    }
                }
            };

            auto rollback = [&](const std::string& reason) -> bool {
                if (backups.empty() || rollbacks >= kRefineMaxRollbacks) {
                    why = reason;
                    return false;
                }
                auto snap = std::move(backups.back());
                backups.pop_back();
                banned[snap.keys.size()].insert(snap.bad_key);
                std::vector<std::shared_ptr<PoolSim>> bsims;
                for (const auto& b : branches) bsims.push_back(b.sim);
                close_many_sims(bsims);
                branches.clear();
                branches.push_back(Branch{std::move(snap.sim), std::move(snap.keys), snap.k, snap.k, 0, kRefineHandoffEvery});
                ++rollbacks;
                recover = kRefineRecoverSteps;
                return true;
            };

            try {
                while (start_fork && !branches.empty()) {
                    const auto lead_it = std::max_element(
                        branches.begin(), branches.end(),
                        [](const Branch& a, const Branch& b) { return a.k < b.k; });
                    last_k = std::max(last_k, lead_it->k);
                    last_steps = static_cast<int>(lead_it->keys.size());
                    if (lead_it->sim->state().frame - began >= took - hold_) break;

                    const bool conservative = recover > 0;
                    std::vector<ScoredChoice> scored;
                    struct StretchMeta {
                        int bi = 0;
                        std::vector<int> cand_keys;
                        int after = 0;
                        std::size_t req_start = 0;
                        std::size_t n_roads = 0;
                    };
                    std::vector<StretchMeta> stretch_meta;
                    std::vector<SimPool::ProbeRequest> primary_reqs;

                    for (std::size_t bi = 0; bi < branches.size(); ++bi) {
                        const auto& branch = branches[bi];
                        std::size_t at_idx = was.size() - 1;
                        for (std::size_t q = 0; q < ends.size(); ++q) {
                            if (ends[q] > branch.k + 1.0) { at_idx = q; break; }
                        }
                        const bool in_seam = !last && (ends.back() - branch.k <= kRefineSeamZone / kRefineApart);
                        const int after = !last
                            ? std::min(kRefineAfter, std::max(kRefineMinAfter,
                                static_cast<int>(std::max(0.0, ends.back() - branch.k) * kRefineApart / 0.25) + 24))
                            : kRefineAfter;
                        std::vector<std::string> roads;
                        if (conservative) {
                            roads.push_back(seen(branch.k, false, kRefineSafePace));
                        } else {
                            roads.push_back(seen(branch.k, true));
                            roads.push_back(seen(branch.k, false));
                        }
                        if (in_seam) roads.push_back(seam_road(ends.back(), target_at, true));
                        if (was[at_idx].starts_with("steer") &&
                            !(conservative && was[at_idx].find("rush") != std::string::npos)) {
                            const auto body = strip_steer_body(was[at_idx]);
                            if (!body.empty()) roads.push_back(body);
                        }
                        roads = dedup_strings(roads);
                        std::vector<int> cand_keys;
                        const auto ban_it = banned.find(branch.keys.size());
                        if (ban_it != banned.end()) {
                            for (int m : keys_) {
                                if (!ban_it->second.contains(m)) cand_keys.push_back(m);
                            }
                        }
                        if (cand_keys.empty()) cand_keys = keys_;
                        const std::size_t req_start = primary_reqs.size();
                        for (const auto& r_str : roads) {
                            primary_reqs.push_back(SimPool::ProbeRequest{branch.sim, hold_, after, cand_keys, r_str});
                        }
                        stretch_meta.push_back(StretchMeta{
                            static_cast<int>(bi), std::move(cand_keys), after, req_start, roads.size()});
                    }

                    const auto primary_out = probe_many_reqs(primary_reqs);
                    std::vector<std::vector<btk::runtime::Probe>> branch_tries(stretch_meta.size());
                    std::vector<std::pair<std::size_t, std::size_t>> fb_meta;
                    std::vector<SimPool::ProbeRequest> fb_reqs;
                    for (std::size_t idx_m = 0; idx_m < stretch_meta.size(); ++idx_m) {
                        const auto& meta = stretch_meta[idx_m];
                        auto& tries = branch_tries[idx_m];
                        for (std::size_t r_off = 0; r_off < meta.n_roads; ++r_off) {
                            for (const auto& p : primary_out[meta.req_start + r_off]) {
                                if (p.deaths == deaths) tries.push_back(p);
                            }
                        }
                        if (tries.size() < 3 && !conservative) {
                            fb_meta.emplace_back(idx_m, fb_reqs.size());
                            fb_reqs.push_back(SimPool::ProbeRequest{
                                branches[static_cast<std::size_t>(meta.bi)].sim,
                                hold_, meta.after, meta.cand_keys,
                                seen(branches[static_cast<std::size_t>(meta.bi)].k, false, kRefineSafePace)});
                        }
                    }
                    if (!fb_reqs.empty()) {
                        const auto fb_out = probe_many_reqs(fb_reqs);
                        for (const auto& [idx_m, fb_idx] : fb_meta) {
                            for (const auto& p : fb_out[fb_idx]) {
                                if (p.deaths == deaths) branch_tries[idx_m].push_back(p);
                            }
                        }
                    }
                    for (std::size_t idx_m = 0; idx_m < stretch_meta.size(); ++idx_m) {
                        const auto& meta = stretch_meta[idx_m];
                        ++probes_;
                        auto sc_list = score_branch_probes(
                            meta.bi, branches[static_cast<std::size_t>(meta.bi)], branch_tries[idx_m],
                            ends.back(), target_at, target_vel, last, conservative);
                        scored.insert(scored.end(), std::make_move_iterator(sc_list.begin()), std::make_move_iterator(sc_list.end()));
                    }

                    if (scored.empty()) {
                        std::size_t at_idx = was.size() - 1;
                        for (std::size_t q = 0; q < ends.size(); ++q) {
                            if (ends[q] > lead_it->k + 1.0) { at_idx = q; break; }
                        }
                        if (at_idx > 0 && lead_it->sim->state().frame - began < cmd_frames[at_idx - 1] - hold_) {
                            try_handoff(*lead_it, false, {static_cast<int>(at_idx)});
                        }
                        if (rollback("every choice lost the ball")) continue;
                        break;
                    }

                    const auto picks = pick_beam_candidates(scored);
                    const int lead_bi = std::get<0>(picks[0]);
                    const int lead_key = std::get<1>(picks[0]);
                    const auto& lead_parent = branches[static_cast<std::size_t>(lead_bi)];
                    if (lead_parent.keys.size() % kRefineBackupEvery == 0) {
                        backups.push_back(StretchBackup{lead_parent.sim->fork(), lead_parent.keys, lead_parent.k, lead_key});
                        while (backups.size() > kRefineBackups) {
                            backups.front().sim->close();
                            backups.erase(backups.begin());
                        }
                    }

                    branches = advance_beam(branches, picks, hold_, true);
                    {
                        std::vector<std::shared_ptr<PoolSim>> bsims;
                        for (const auto& b : branches) bsims.push_back(b.sim);
                        wait_all_sims(bsims);
                    }
                    if (recover > 0) --recover;

                    std::vector<Branch> surviving;
                    bool finished_early = false;
                    bool reached_end = false;
                    auto next_branches = std::move(branches);
                    branches.clear();
                    for (auto& branch : next_branches) {
                        const auto state = branch.sim->receive();
                        if (state.deaths != deaths) {
                            branch.sim->close();
                            continue;
                        }
                        branch.k = along(state.at, branch.k);
                        if (branch.k > branch.best_k + 0.5) {
                            branch.best_k = branch.k;
                            branch.stalled = 0;
                        } else {
                            branch.stalled += 1;
                        }
                        if (state.finished) {
                            if (state.frame < (found.has_value() ? found->arrives : best)) {
                                found = FoundStretch{state.frame, branch.keys, {}};
                            }
                            finished_early = true;
                            branch.sim->close();
                            continue;
                        }
                        const bool at_end = !last && (
                            branch.k >= ends.back() - 0.5 ||
                            btk::core::v_dist(state.at, target_at) < 4.0);
                        if (!last && (at_end || (branch.k >= hand_start && branch.steps_since_handoff >= kRefineHandoffEvery))) {
                            try_handoff(branch, at_end, {});
                            branch.steps_since_handoff = 0;
                        }
                        if (at_end) {
                            reached_end = true;
                            branch.sim->close();
                            continue;
                        }
                        if (branch.stalled >= kRefineStallSteps) {
                            branch.sim->close();
                            continue;
                        }
                        surviving.push_back(std::move(branch));
                    }
                    branches = std::move(surviving);
                    if (finished_early) break;
                    if (branches.empty()) {
                        if (reached_end) { why = "reached its end"; break; }
                        if (rollback("lost the ball")) continue;
                        break;
                    }
                }
            } catch (...) {
                std::vector<std::shared_ptr<PoolSim>> cleanup;
                for (const auto& b : branches) cleanup.push_back(b.sim);
                for (const auto& bk : backups) cleanup.push_back(bk.sim);
                close_many_sims(cleanup);
                throw;
            }
            {
                std::vector<std::shared_ptr<PoolSim>> cleanup;
                for (const auto& b : branches) cleanup.push_back(b.sim);
                for (const auto& bk : backups) cleanup.push_back(bk.sim);
                close_many_sims(cleanup);
                branches.clear();
                backups.clear();
            }

            if (!found.has_value() && depth < kRefineMaxSplitDepth && took >= kRefineSplitAt && was.size() >= 2) {
                const double half = static_cast<double>(took) / 2.0;
                int mid = 1;
                double best_diff = std::abs(static_cast<double>(cmd_frames[0]) - half);
                for (int i = 2; i < static_cast<int>(was.size()); ++i) {
                    const double d = std::abs(static_cast<double>(cmd_frames[static_cast<std::size_t>(i - 1)]) - half);
                    if (d < best_diff) {
                        best_diff = d;
                        mid = i;
                    }
                }
                as_is->close();
                as_is.reset();
                sim = std::move(start_fork);
                k = k0;
                pending.emplace_front(seg_start + mid, seg_end, depth + 1);
                pending.emplace_front(seg_start, seg_start + mid, depth + 1);
                continue;
            }

            std::vector<std::string> taken;
            if (!found.has_value()) {
                sim = std::move(as_is);
                taken = was;
                if (start_fork) { start_fork->close(); start_fork.reset(); }
            } else {
                as_is->close();
                as_is.reset();
                sim = std::move(start_fork);
                taken = found->keys;
                taken.insert(taken.end(), found->prefix.begin(), found->prefix.end());
                for (const auto& cmd : taken) sim->run(cmd);
                gained += best - found->arrives;
                best = found->arrives;
            }
            if (took >= kRefineLeast) {
                if (found.has_value()) {
                    emit("    stretch of " + std::to_string(took) + " frames from " +
                         std::to_string(began) + ": " + std::to_string(sim->state().frame - began) + " now");
                } else {
                    emit("    stretch of " + std::to_string(took) + " frames from " +
                         std::to_string(began) + ": kept (" + why + " at " +
                         std::to_string(static_cast<int>(std::llround(last_k - k0))) + " of " +
                         std::to_string(static_cast<int>(std::llround(ends.back() - k0))) + " points, " +
                         std::to_string(last_steps * hold_) + " frames)");
                }
            }
            out.insert(out.end(), taken.begin(), taken.end());
            k = along(sim->state().at, k, true);
        }
        cleanup_owned();
        emit("  refined: " + std::to_string(gained) + " frames gained with " +
             std::to_string(probes_) + " choices; arrives at " + std::to_string(best));
        return {std::move(out), best};
    } catch (...) {
        cleanup_owned();
        throw;
    }
}

} // namespace btk::autoplay
