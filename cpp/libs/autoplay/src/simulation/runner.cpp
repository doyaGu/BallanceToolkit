#include "btk/autoplay/runner.hpp"

#include "btk/core/process.hpp"
#include "btk/runtime/control.hpp"
#include "btk/runtime/harness.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace btk::autoplay {

namespace {

constexpr const char* kBallObjectList = "Ball_Wood,Ball_Stone,Ball_Paper";

std::string fmt3(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.3f", v);
    return std::string(buf);
}

std::string fmt1(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.1f", v);
    return std::string(buf);
}

std::optional<std::pair<int, std::string>> parse_sent_event(std::string_view line) {
    // Format: "[123] Send Message#4 sends \"Checkpoint reached\" to All_Gameplay"
    if (line.empty() || line[0] != '[') return std::nullopt;
    const auto close_b = line.find(']');
    if (close_b == std::string_view::npos) return std::nullopt;
    int frame = 0;
    try {
        frame = std::stoi(std::string(line.substr(1, close_b - 1)));
    } catch (...) {
        return std::nullopt;
    }
    const auto send_pos = line.find("Send Message#", close_b + 1);
    if (send_pos == std::string_view::npos) return std::nullopt;
    const auto sends_pos = line.find(" sends \"", send_pos);
    if (sends_pos == std::string_view::npos) return std::nullopt;
    const auto msg_start = sends_pos + 8;
    const auto msg_end = line.find("\" to All_Gameplay", msg_start);
    if (msg_end == std::string_view::npos) return std::nullopt;
    const std::string msg(line.substr(msg_start, msg_end - msg_start));
    if (msg == "Checkpoint reached" || msg == "Level_Finish" || msg == "Ball Off") {
        return std::make_pair(frame, msg);
    }
    return std::nullopt;
}

std::vector<std::string> split_csv_line(const std::string& line) {
    std::vector<std::string> cols;
    std::size_t start = 0;
    while (start <= line.size()) {
        const auto comma = line.find(',', start);
        if (comma == std::string::npos) {
            cols.push_back(line.substr(start));
            break;
        }
        cols.push_back(line.substr(start, comma - start));
        start = comma + 1;
    }
    return cols;
}

} // namespace

int Outcome::furthest() const noexcept {
    int best = 0;
    for (const auto& t : trace) {
        if (t.next_point > best) best = t.next_point;
    }
    return best;
}

std::string Outcome::ball() const {
    return trace.empty() ? std::string() : trace.back().object_name;
}

std::string Outcome::kind() const {
    auto b = ball();
    if (b.starts_with("Ball_")) b.erase(0, 5);
    return b;
}

std::pair<btk::core::Vec3d, int> Outcome::failure() const {
    if (!falls.empty()) return {falls[0].where, falls[0].point};
    if (stuck.has_value()) return {stuck->where, stuck->point};
    if (!trace.empty()) return {trace.back().where, furthest()};
    return {btk::core::Vec3d{}, 0};
}

std::string Outcome::summary() const {
    std::vector<std::string> parts;
    parts.push_back("sector " + std::to_string(sector));
    if (finished.has_value()) parts.push_back("finished at " + std::to_string(*finished));
    if (!checkpoints.empty()) parts.push_back("checkpoint at " + std::to_string(checkpoints[0]));
    for (const auto& f : falls) {
        parts.push_back("fell at " + std::to_string(f.frame) + " near (" +
                        fmt1(f.where.x) + ", " + fmt1(f.where.y) + ", " + fmt1(f.where.z) +
                        ") heading for " + std::to_string(f.point));
    }
    if (stuck.has_value()) {
        parts.push_back("stuck from " + std::to_string(stuck->frame) + " at (" +
                        fmt1(stuck->where.x) + ", " + fmt1(stuck->where.y) + ", " + fmt1(stuck->where.z) +
                        ") heading for " + std::to_string(stuck->point));
    }
    parts.push_back("furthest point " + std::to_string(furthest()) + ", " + ball());
    std::string out;
    for (std::size_t i = 0; i < parts.size(); ++i) {
        if (i > 0) out += "; ";
        out += parts[i];
    }
    return out;
}

Outcome read_outcome(const std::filesystem::path& folder, int sector, int frames, int start) {
    Outcome outcome;
    outcome.sector = sector;
    outcome.frames = frames;
    outcome.start = start;

    std::vector<std::pair<int, std::string>> events;
    if (std::ifstream log(folder / "run.log"); log) {
        std::string line;
        while (std::getline(log, line)) {
            if (!line.empty() && line.back() == '\r') line.pop_back();
            if (auto ev = parse_sent_event(line); ev.has_value()) {
                events.push_back(std::move(*ev));
            }
        }
    }

    const auto trace_path = folder / "steer.csv";
    if (std::filesystem::is_regular_file(trace_path)) {
        std::ifstream stream(trace_path);
        std::string header;
        if (std::getline(stream, header)) {
            if (!header.empty() && header.back() == '\r') header.pop_back();
            const auto hcols = split_csv_line(header);
            int idx_frame = -1, idx_x = -1, idx_y = -1, idx_z = -1, idx_next = -1, idx_obj = -1;
            for (int i = 0; i < static_cast<int>(hcols.size()); ++i) {
                if (hcols[static_cast<std::size_t>(i)] == "frame") idx_frame = i;
                else if (hcols[static_cast<std::size_t>(i)] == "x") idx_x = i;
                else if (hcols[static_cast<std::size_t>(i)] == "y") idx_y = i;
                else if (hcols[static_cast<std::size_t>(i)] == "z") idx_z = i;
                else if (hcols[static_cast<std::size_t>(i)] == "next") idx_next = i;
                else if (hcols[static_cast<std::size_t>(i)] == "object_name") idx_obj = i;
            }
            if (idx_frame >= 0 && idx_x >= 0 && idx_y >= 0 && idx_z >= 0 && idx_next >= 0) {
                std::string line;
                while (std::getline(stream, line)) {
                    if (line.empty()) continue;
                    if (line.back() == '\r') line.pop_back();
                    const auto cols = split_csv_line(line);
                    const int max_req = std::max({idx_frame, idx_x, idx_y, idx_z, idx_next});
                    if (static_cast<int>(cols.size()) <= max_req) continue;
                    try {
                        btk::core::Vec3d w{
                            std::stod(cols[static_cast<std::size_t>(idx_x)]),
                            std::stod(cols[static_cast<std::size_t>(idx_y)]),
                            std::stod(cols[static_cast<std::size_t>(idx_z)]),
                        };
                        if (!std::isfinite(w.x) || !std::isfinite(w.y) || !std::isfinite(w.z)) continue;
                        OutcomeTraceRow row;
                        row.frame = std::stoi(cols[static_cast<std::size_t>(idx_frame)]);
                        row.where = w;
                        row.next_point = std::stoi(cols[static_cast<std::size_t>(idx_next)]);
                        if (idx_obj >= 0 && idx_obj < static_cast<int>(cols.size())) {
                            row.object_name = cols[static_cast<std::size_t>(idx_obj)];
                        }
                        outcome.trace.push_back(std::move(row));
                    } catch (...) {
                    }
                }
            }
        }
    }

    std::optional<int> end_frame;
    for (const auto& [frame, what] : events) {
        if (frame < start) continue;
        if (what == "Checkpoint reached" && outcome.checkpoints.empty()) {
            outcome.checkpoints.push_back(frame);
            end_frame = frame;
            break;
        }
        if (what == "Level_Finish") {
            outcome.finished = frame;
            end_frame = frame;
            break;
        }
    }
    if (end_frame.has_value()) {
        outcome.trace.erase(
            std::remove_if(outcome.trace.begin(), outcome.trace.end(),
                [&](const OutcomeTraceRow& r) { return r.frame > *end_frame; }),
            outcome.trace.end());
    }
    for (const auto& [frame, what] : events) {
        if (what == "Ball Off" && frame >= start && (!end_frame.has_value() || frame < *end_frame)) {
            if (!outcome.trace.empty()) {
                const auto near = std::min_element(
                    outcome.trace.begin(), outcome.trace.end(),
                    [frame](const OutcomeTraceRow& a, const OutcomeTraceRow& b) {
                        return std::abs(a.frame - frame) < std::abs(b.frame - frame);
                    });
                outcome.falls.push_back(OutcomeFall{frame, near->where, near->next_point});
            }
        }
    }
    for (const auto& r : outcome.trace) {
        outcome.reached.try_emplace(r.next_point, r.frame);
    }
    if (!end_frame.has_value() && static_cast<int>(outcome.trace.size()) > kOutcomeStuckFrames) {
        const auto& last = outcome.trace.back();
        std::size_t still = outcome.trace.size() - 1;
        while (still > 0 && btk::core::v_dist(outcome.trace[still - 1].where, last.where) < kOutcomeStuckReach) {
            --still;
        }
        if (last.frame - outcome.trace[still].frame >= kOutcomeStuckFrames) {
            outcome.stuck = OutcomeFall{
                outcome.trace[still].frame, outcome.trace[still].where, last.next_point};
        }
    }
    return outcome;
}

Runner::Runner(
    btk::core::Nmo nmo,
    std::filesystem::path game,
    std::filesystem::path level_nmo,
    std::filesystem::path work,
    std::vector<std::pair<std::string, std::filesystem::path>> runtime_files)
    : nmo_(std::move(nmo)),
      game_(std::move(game)),
      source_(std::move(level_nmo)),
      work_(std::move(work)),
      runtime_files_(std::move(runtime_files)) {}

std::filesystem::path Runner::make_folder(
    const std::optional<std::string>& name,
    const std::vector<EntityMove>& moves) {
    const int idx = ++count_;
    char buf[32];
    std::snprintf(buf, sizeof(buf), "run%04d", idx);
    const auto folder = work_ / (name.has_value() ? *name : std::string(buf));
    std::error_code ec;
    if (std::filesystem::exists(folder, ec)) {
        std::filesystem::remove_all(folder, ec);
    }
    std::filesystem::create_directories(folder);
    const auto level = folder / "Level_01.NMO";
    std::filesystem::copy_file(source_, level, std::filesystem::copy_options::overwrite_existing);
    for (const auto& [rel, src] : runtime_files_) {
        const auto dst = folder / rel;
        std::filesystem::create_directories(dst.parent_path());
        std::filesystem::copy_file(src, dst, std::filesystem::copy_options::overwrite_existing);
    }
    const auto env = btk::runtime::harness_run_env(nmo_);
    for (const auto& m : moves) {
        const auto moved = folder / "moved.nmo";
        btk::core::ProcessOptions opts;
        opts.env_overrides = env;
        const auto res = btk::core::run_process(
            {
                nmo_.executable(),
                "entity",
                "set-position",
                "--name",
                m.name,
                fmt3(m.x),
                fmt3(m.y),
                fmt3(m.z),
                level.string(),
                "-o",
                moved.string(),
            },
            opts);
        if (res.exit_code != 0) {
            throw std::runtime_error("moving " + m.name + ": " +
                                     (res.stderr_text.empty() ? res.stdout_text : res.stderr_text));
        }
        std::filesystem::rename(moved, level);
    }
    return folder;
}

Outcome Runner::run(
    const std::vector<SteerPoint>& points,
    int sector,
    std::string_view ball,
    int frames,
    const std::optional<std::string>& name,
    const std::vector<EntityMove>& moves) {
    const auto folder = make_folder(name, moves);
    const auto base = btk::runtime::ensure_harness(nmo_, sector, ball);
    const int start = btk::runtime::steer_from(sector);
    const auto env = btk::runtime::harness_run_env(nmo_);
    const auto pts_text = format_steer_points(points);
    {
        std::ofstream pf(folder / "points.txt");
        pf << pts_text << "\n";
    }
    btk::core::ProcessOptions opts;
    opts.cwd = game_;
    opts.env_overrides = env;
    const auto res = btk::core::run_process(
        {
            nmo_.executable(),
            "behavior",
            "run",
            "--physics",
            "ivp",
            "--write",
            folder.string(),
            "--path",
            game_.string(),
            "-n",
            std::to_string(frames),
            "--steer",
            pts_text + "@" + std::to_string(start),
            "--steer-object",
            kBallObjectList,
            "--steer-log",
            (folder / "steer.csv").string(),
            base.string(),
        },
        opts);
    {
        std::ofstream lf(folder / "run.log", std::ios::binary);
        lf << res.stdout_text << res.stderr_text;
    }
    return read_outcome(folder, sector, frames, start);
}

} // namespace btk::autoplay
