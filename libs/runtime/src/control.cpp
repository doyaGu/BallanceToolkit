#include "btk/runtime/control.hpp"
#include "btk/core/process.hpp"
#include "btk/game/death_zone_timing.hpp"

#include "btk/core/json_util.hpp"
#include "btk/runtime/harness.hpp"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <unordered_map>

namespace btk::runtime {
namespace {

btk::core::Vec3d parse_vec3_arr(yyjson_val* arr) noexcept {
    if (!arr || !yyjson_is_arr(arr) || yyjson_arr_size(arr) < 3) return {};
    return {
        yyjson_get_num(yyjson_arr_get(arr, 0)),
        yyjson_get_num(yyjson_arr_get(arr, 1)),
        yyjson_get_num(yyjson_arr_get(arr, 2)),
    };
}

void decode_raw_bodies_into(const State& st) {
    if (!st.raw_bodies.has_value()) {
        st.bodies_decoded = true;
        st.turns_decoded = true;
        return;
    }
    auto doc = btk::core::JsonDoc::parse(*st.raw_bodies);
    yyjson_val* arr = doc.root();
    if (!arr || !yyjson_is_arr(arr)) {
        st.bodies_decoded = true;
        st.turns_decoded = true;
        return;
    }
    std::map<int, BodyState> bmap;
    std::map<int, BodyAxes> tmap;
    bool has_turns = false;

    std::size_t idx, max;
    yyjson_val* item;
    yyjson_arr_foreach(arr, idx, max, item) {
        if (!yyjson_is_arr(item) || yyjson_arr_size(item) < 5) continue;
        const int bid = static_cast<int>(yyjson_get_sint(yyjson_arr_get(item, 0)));
        yyjson_val* name_v = yyjson_arr_get(item, 1);
        std::string bname = (name_v && yyjson_is_str(name_v))
            ? std::string(yyjson_get_str(name_v), yyjson_get_len(name_v))
            : std::string{};
        btk::core::Vec3d pos{
            yyjson_get_num(yyjson_arr_get(item, 2)),
            yyjson_get_num(yyjson_arr_get(item, 3)),
            yyjson_get_num(yyjson_arr_get(item, 4)),
        };
        bmap.emplace(bid, BodyState{std::move(bname), pos});
        if (yyjson_arr_size(item) >= 14) {
            has_turns = true;
            BodyAxes axes{};
            for (std::size_t k = 0; k < 9; ++k) {
                axes[k] = yyjson_get_num(yyjson_arr_get(item, 5 + k));
            }
            tmap.emplace(bid, axes);
        }
    }
    st.bodies_cache = std::move(bmap);
    if (has_turns) {
        st.turns_cache = std::move(tmap);
    } else {
        st.turns_cache = std::nullopt;
    }
    st.bodies_decoded = true;
    st.turns_decoded = true;
}

std::mutex g_cap_mu;
std::unordered_map<std::string, bool> g_pool_cap_cache;
std::unordered_map<std::string, bool> g_early_stop_cap_cache;

} // namespace

std::optional<std::string_view> State::non_ball_bodies_key() const {
    if (non_ball_raw_cache.has_value()) {
        return std::string_view(*non_ball_raw_cache);
    }
    if (!raw_bodies.has_value()) {
        return std::nullopt;
    }
    const std::string& raw = *raw_bodies;
    constexpr std::string_view marker = ",\"Ball_";
    std::size_t pos = raw.find(marker);
    if (pos == std::string::npos) {
        non_ball_raw_cache = raw;
        return std::string_view(*non_ball_raw_cache);
    }
    std::string out;
    out.reserve(raw.size());
    std::size_t cur = 0;
    const std::size_t n = raw.size();
    while (pos != std::string::npos) {
        std::size_t open_br = raw.rfind('[', pos);
        std::size_t close_br = raw.find(']', pos);
        if (open_br == std::string::npos || open_br < cur || close_br == std::string::npos) {
            return std::nullopt;
        }
        if (open_br > cur && raw[open_br - 1] == ',') {
            out.append(raw, cur, open_br - 1 - cur);
            cur = close_br + 1;
        } else if (close_br + 1 < n && raw[close_br + 1] == ',') {
            out.append(raw, cur, open_br - cur);
            cur = close_br + 2;
        } else {
            out.append(raw, cur, open_br - cur);
            cur = close_br + 1;
        }
        pos = raw.find(marker, cur);
    }
    out.append(raw, cur, n - cur);
    non_ball_raw_cache = std::move(out);
    return std::string_view(*non_ball_raw_cache);
}

const std::optional<std::map<int, BodyState>>& State::bodies() const {
    if (!bodies_decoded) {
        decode_raw_bodies_into(*this);
    }
    return bodies_cache;
}

const std::optional<std::map<int, BodyAxes>>& State::turns() const {
    if (!turns_decoded) {
        decode_raw_bodies_into(*this);
    }
    return turns_cache;
}

Probe Probe::from_json(int keys, yyjson_val* obj) {
    Probe p;
    p.keys = keys;
    p.frame = static_cast<int>(btk::core::json_int(obj, "frame").value_or(0));
    p.deaths = static_cast<int>(btk::core::json_int(obj, "deaths").value_or(0));
    p.checkpoints = static_cast<int>(btk::core::json_int(obj, "checkpoints").value_or(0));
    p.finished = btk::core::json_bool(obj, "finished").value_or(false);
    p.at = parse_vec3_arr(yyjson_obj_get(obj, "at"));
    p.speed = btk::core::json_num(obj, "speed").value_or(0.0);
    p.velocity = parse_vec3_arr(yyjson_obj_get(obj, "velocity"));
    return p;
}

State read_state(yyjson_val* doc) {
    if (!doc || !yyjson_is_obj(doc)) {
        throw std::runtime_error("read_state expected JSON object");
    }
    yyjson_val* play = yyjson_obj_get(doc, "gameplay");
    if (!play || !yyjson_is_obj(play)) {
        throw std::runtime_error("read_state missing 'gameplay' object");
    }
    yyjson_val* ball = yyjson_obj_get(doc, "ball");

    State st;
    st.frame = static_cast<int>(btk::core::json_int(doc, "frame").value_or(0));
    st.deaths = static_cast<int>(btk::core::json_int(play, "deaths").value_or(0));
    st.checkpoints = static_cast<int>(btk::core::json_int(play, "checkpoints").value_or(0));
    st.finished = btk::core::json_bool(play, "finished").value_or(false);
    if (auto* hits = yyjson_obj_get(play, "pickups"); yyjson_is_arr(hits)) {
        st.life_pending = btk::core::json_bool(play, "life_pending").value_or(false);
        auto& pickups = st.pickups.emplace();
        size_t i, count;
        yyjson_val* hit;
        yyjson_arr_foreach(hits, i, count, hit) {
            auto* life = yyjson_arr_get(hit, 3);
            auto* pieces = yyjson_arr_get(hit, 4);
            if (yyjson_arr_size(hit) != 5 || !yyjson_is_num(yyjson_arr_get(hit, 0)) ||
                !yyjson_is_num(yyjson_arr_get(hit, 1)) || !yyjson_is_num(yyjson_arr_get(hit, 2)) ||
                !yyjson_is_bool(life) || !yyjson_is_uint(pieces) ||
                yyjson_get_uint(pieces) > (yyjson_get_bool(life) ? 0u : 6u))
                throw std::runtime_error("invalid gameplay.pickups observation");
            pickups.push_back({parse_vec3_arr(hit), yyjson_get_bool(life), static_cast<int>(yyjson_get_uint(pieces))});
        }
    }
    if (auto* energy = yyjson_obj_get(play, "energy")) {
        const auto clock = btk::core::json_num(energy, "elapsed_ms");
        const auto points = btk::core::json_int(energy, "points");
        const auto lives = btk::core::json_int(energy, "lives");
        const auto bonus = btk::core::json_int(energy, "life_bonus");
        const auto valid = [](auto v) { return v && *v >= INT32_MIN && *v <= INT32_MAX; };
        if (!clock || !std::isfinite(*clock) || *clock < 0 || !valid(points) || !valid(lives) || !valid(bonus))
            throw std::runtime_error("invalid gameplay.energy observation");
        st.energy = Energy{*clock, static_cast<int>(*points), static_cast<int>(*lives), static_cast<int>(*bonus)};
    }
    st.keys = static_cast<int>(btk::core::json_int(doc, "keys").value_or(0));

    if (ball && yyjson_is_obj(ball)) {
        std::string bname(btk::core::json_str(ball, "name").value_or(""));
        if (bname.starts_with("Ball_")) {
            bname.erase(0, 5);
        }
        st.ball = std::move(bname);
        st.at = parse_vec3_arr(yyjson_obj_get(ball, "position"));
        st.velocity = parse_vec3_arr(yyjson_obj_get(ball, "velocity"));
    }

    if (yyjson_val* steer = yyjson_obj_get(doc, "steer"); steer && yyjson_is_obj(steer)) {
        if (auto nxt = btk::core::json_int(steer, "next")) {
            st.next = static_cast<int>(*nxt);
        }
    }

    if (yyjson_val* gr = yyjson_obj_get(play, "grounded"); gr && yyjson_is_arr(gr) && yyjson_arr_size(gr) >= 3) {
        st.grounded = parse_vec3_arr(gr);
    }

    if (yyjson_val* cam = yyjson_obj_get(doc, "camera"); cam && yyjson_is_arr(cam) && yyjson_arr_size(cam) == 4) {
        st.camera = std::array<double, 4>{
            yyjson_get_num(yyjson_arr_get(cam, 0)),
            yyjson_get_num(yyjson_arr_get(cam, 1)),
            yyjson_get_num(yyjson_arr_get(cam, 2)),
            yyjson_get_num(yyjson_arr_get(cam, 3)),
        };
    }

    if (yyjson_val* bval = yyjson_obj_get(doc, "bodies"); bval && !yyjson_is_null(bval)) {
        if (yyjson_is_str(bval)) {
            st.raw_bodies = std::string(yyjson_get_str(bval), yyjson_get_len(bval));
        } else if (yyjson_is_int(bval)) {
            // Spliced raw_bodies_pool index populated by SimPool::parse_state_val; avoid wasted serialization.
        } else {
            std::size_t len = 0;
            char* raw = yyjson_val_write(bval, 0, &len);
            if (raw) {
                st.raw_bodies = std::string(raw, len);
                std::free(raw);
            }
        }
    } else {
        st.bodies_decoded = true;
        st.turns_decoded = true;
    }

    return st;
}

State read_state(std::string_view json_line) {
    auto doc = btk::core::JsonDoc::parse(json_line);
    return read_state(doc.root());
}

std::string retail_start_ball(int level) {
    return (level == 13) ? "Stone" : "Wood";
}

std::string project_sector_ball(const std::filesystem::path& folder, int sector) {
    auto doc = btk::core::JsonDoc::parse_file(folder / "route_sectors.json");
    yyjson_val* arr = doc.root();
    if (!arr || !yyjson_is_arr(arr)) {
        throw std::runtime_error("route_sectors.json must be an array");
    }
    const std::size_t n = yyjson_arr_size(arr);
    if (sector < 1 || static_cast<std::size_t>(sector) > n) {
        throw std::out_of_range(
            "the level has sectors 1 to " + std::to_string(n) + ", not " + std::to_string(sector));
    }
    yyjson_val* entry = yyjson_arr_get(arr, static_cast<std::size_t>(sector - 1));
    auto ball = btk::core::json_str(entry, "ball");
    if (!ball.has_value()) {
        throw std::runtime_error("route_sectors.json entry missing 'ball'");
    }
    return std::string(*ball);
}

void clear_capability_cache() {
    std::lock_guard lock(g_cap_mu);
    g_pool_cap_cache.clear();
    g_early_stop_cap_cache.clear();
}

bool supports_checkpoint_pool(const btk::core::Nmo& nmo) {
    const std::string& key = nmo.executable();
    {
        std::lock_guard lock(g_cap_mu);
        if (auto it = g_pool_cap_cache.find(key); it != g_pool_cap_cache.end()) {
            return it->second;
        }
    }
    bool supported = false;
    try {
        btk::core::ProcessOptions opts;
        opts.cwd = std::filesystem::temp_directory_path();
        opts.env_overrides = harness_run_env(nmo);
        opts.stdin_data = "{\"id\":1,\"op\":\"setup\"}\n{\"id\":2,\"op\":\"close\"}\n";
        auto res = btk::core::run_process({key,"behavior","run","--control","--pool","1","--physics",
            "ivp-region","--observe","Ball_Wood",std::filesystem::absolute(ensure_harness(nmo)).string()},opts);
        if (res.exit_code==0) {
            std::istringstream out(res.stdout_text);
            std::string msg;
            int replies = 0;
            bool bad_reply = false;
            while (std::getline(out,msg)) {
                if (msg.empty()) continue;
                auto reply = btk::core::JsonDoc::parse(msg);
                if (!btk::core::json_bool(reply.root(),"ok").value_or(false) ||
                    btk::core::json_int(reply.root(),"id").value_or(-1)!=replies+1) {
                    bad_reply = true;
                    break;
                }
                ++replies;
            }
            supported = (!bad_reply && replies == 2);
        }
    } catch (...) {
        supported = false;
    }
    std::lock_guard lock(g_cap_mu);
    g_pool_cap_cache[key] = supported;
    return supported;
}

bool supports_steer_early_stop(const btk::core::Nmo& nmo) {
    const std::string& key = nmo.executable();
    {
        std::lock_guard lock(g_cap_mu);
        if (auto it = g_early_stop_cap_cache.find(key); it != g_early_stop_cap_cache.end()) {
            return it->second;
        }
    }
    bool supported = false;
    try {
        auto scene = ensure_harness(nmo, 1, "Wood");
        btk::core::ProcessOptions popts;
        popts.stdin_data = "steer 0 0\nquit\n";
        popts.env_overrides = harness_run_env(nmo);
        auto res = btk::core::run_process(
            {key, "behavior", "run", "--control", "--physics", "ivp",
             "--observe", "Ball_Wood", scene.string()},
            popts);
        supported = (res.stderr_text.find("[miny=Y]") != std::string::npos &&
                     res.stderr_text.find("[stall=N") != std::string::npos);
    } catch (...) {
        supported = false;
    }
    std::lock_guard lock(g_cap_mu);
    g_early_stop_cap_cache[key] = supported;
    return supported;
}

// Artificial checkpoint starts use the original settling interval.
static constexpr int kSettledStart = 360;

int steer_from(int sector) noexcept {
    if (sector <= 1) return kSteerFrom;
    constexpr double kFrameMs = 16.666666;
    return kSettledStart + static_cast<int>(std::ceil(static_cast<double>(harness_setup_ms(sector)) / kFrameMs));
}

State advance_opening(State state, int sector, std::vector<std::string>& opening,
                      const std::function<State(const std::string&)>& send) {
    const auto wait = [](int frames) { return "step " + std::to_string(frames) + " 0"; };
    const auto advance = [&](int frames) {
        const int before = state.frame;
        state = send(wait(frames));
        if (state.frame <= before) throw std::runtime_error("control opening stalled at frame " + std::to_string(before));
    };

    // A retail ball first appears on step S, gets its physics update on
    // S+1, then responds to the keys on S+2. Map loading changes S.
    // Do not merge across a checkpoint: it can interrupt a step early.
    if (sector <= 1 && state.frame == 0) {
        advance(kSteerFrom - 1);
        while (state.ball.empty() && state.frame < kSettledStart) advance(1);
        if (!state.ball.empty()) advance(1);
        opening.push_back(wait(state.frame));
    } else {
        const int target = steer_from(sector);
        while (state.frame < target) {
            const int remaining = target - state.frame;
            opening.push_back(wait(remaining));
            advance(remaining);
        }
    }
    return state;
}

bool strip_route_opening(std::vector<std::string>& commands, const std::vector<std::string>& opening) {
    if (opening.empty() || commands.size() < opening.size()) return false;
    if (std::equal(opening.begin(), opening.end(), commands.begin())) {
        commands.erase(commands.begin(), commands.begin() + static_cast<std::ptrdiff_t>(opening.size()));
        return true;
    }
    // Previously all full runs waited 360 frames. Preserve input timing.
    if (opening.size() != 2 || opening.front() != "bodies 2" || commands.front() != opening.front())
        return false;
    int frames = 0;
    std::istringstream step(opening[1]);
    std::string op;
    if (!(step >> op >> frames) || frames < kSteerFrom || frames >= kSettledStart ||
        opening[1] != "step " + std::to_string(frames) + " 0" ||
        commands[1] != "step " + std::to_string(kSettledStart) + " 0") return false;
    commands.erase(commands.begin());
    commands.front() = "step " + std::to_string(kSettledStart - frames) + " 0";
    return true;
}

std::optional<std::array<double, 4>> validate_camera_axes(
    const std::optional<std::array<double, 4>>& camera) noexcept {
    if (!camera.has_value()) return std::nullopt;
    double fx = (*camera)[0], fz = (*camera)[1], rx = (*camera)[2], rz = (*camera)[3];
    if (!std::isfinite(fx) || !std::isfinite(fz) || !std::isfinite(rx) || !std::isfinite(rz)) {
        return std::nullopt;
    }
    const double fl = std::hypot(fx, fz);
    const double rl = std::hypot(rx, rz);
    if (fl <= 1e-6 || rl <= 1e-6) return std::nullopt;
    fx /= fl; fz /= fl;
    rx /= rl; rz /= rl;
    if (std::abs(fx * rz - fz * rx) < 0.25) return std::nullopt;
    return std::array<double, 4>{fx, fz, rx, rz};
}

int world_dir_to_key(
    double dx, double dz,
    const std::optional<std::array<double, 4>>& camera,
    const std::optional<std::array<double, 4>>& fallback,
    double threshold) noexcept {
    auto axes = validate_camera_axes(camera);
    if (!axes.has_value() && fallback.has_value()) axes = validate_camera_axes(fallback);
    if (!axes.has_value()) return 0;
    const double ln = std::hypot(dx, dz);
    if (!std::isfinite(ln) || ln <= 1e-9) return 0;
    const double ux = dx / ln, uz = dz / ln;
    const double fwd = ux * (*axes)[0] + uz * (*axes)[1];
    const double rgt = ux * (*axes)[2] + uz * (*axes)[3];
    int mask = 0;
    if (fwd > threshold) mask |= kKeyUp;
    else if (fwd < -threshold) mask |= kKeyDown;
    if (rgt > threshold) mask |= kKeyRight;
    else if (rgt < -threshold) mask |= kKeyLeft;
    return mask;
}

btk::core::PipeProcess launch_control(
    const btk::core::Nmo& nmo,
    const std::filesystem::path& game,
    const std::filesystem::path& level_nmo,
    const std::filesystem::path& work_dir,
    const LaunchControlOptions& opts) {
    std::filesystem::create_directories(work_dir);
    std::filesystem::copy_file(
        level_nmo, work_dir / "Level_01.NMO",
        std::filesystem::copy_options::overwrite_existing);
    for (const auto& [rel, src] : opts.runtime_files) {
        const auto dst = work_dir / rel;
        std::filesystem::create_directories(dst.parent_path());
        std::filesystem::copy_file(src, dst, std::filesystem::copy_options::overwrite_existing);
    }
    if (opts.runtime_files.empty()) {
        const auto src_dir = level_nmo.parent_path();
        const auto nd_path = src_dir / "native_dynamics.json";
        if (!src_dir.empty() && std::filesystem::is_regular_file(nd_path)) {
            try {
                auto nd = btk::core::JsonDoc::parse_file(nd_path);
                if (yyjson_val* files = yyjson_obj_get(nd.root(), "files")) {
                    auto copy_rel = [&](const std::string& rel) {
                        const auto src = src_dir / rel;
                        if (!rel.empty() && std::filesystem::is_regular_file(src)) {
                            const auto dst = work_dir / rel;
                            std::filesystem::create_directories(dst.parent_path());
                            std::filesystem::copy_file(
                                src, dst, std::filesystem::copy_options::overwrite_existing);
                        }
                    };
                    if (yyjson_is_obj(files)) {
                        std::size_t i = 0, m = 0;
                        yyjson_val *k = nullptr, *v = nullptr;
                        yyjson_obj_foreach(files, i, m, k, v) {
                            if (yyjson_is_str(k)) copy_rel(std::string(yyjson_get_str(k), yyjson_get_len(k)));
                        }
                    } else if (yyjson_is_arr(files)) {
                        std::size_t i = 0, m = 0;
                        yyjson_val* v = nullptr;
                        yyjson_arr_foreach(files, i, m, v) {
                            if (yyjson_is_str(v)) copy_rel(std::string(yyjson_get_str(v), yyjson_get_len(v)));
                        }
                    }
                }
            } catch (...) {
            }
        }
    }
    const auto base = opts.harness_override ? *opts.harness_override : ensure_harness(nmo, opts.sector, opts.ball);
    const auto abs_work = std::filesystem::weakly_canonical(work_dir);
    const auto abs_game = std::filesystem::weakly_canonical(game);

    std::vector<std::string> argv = {
        nmo.executable(),
        "behavior", "run",
        "--control",
    };
    if (opts.pool > 0) {
        argv.push_back("--pool");
        argv.push_back(std::to_string(opts.pool));
    }
    if (opts.pool_cache.has_value()) {
        argv.push_back("--pool-cache");
        argv.push_back(std::to_string(*opts.pool_cache));
    }
    argv.push_back("--physics");
    argv.push_back((opts.region || opts.pool > 0) ? "ivp-region" : "ivp");
    argv.push_back("--write");
    argv.push_back(abs_work.string());
    argv.push_back("--path");
    argv.push_back(abs_game.string());
    argv.push_back("--observe");
    argv.push_back("Ball_Wood");
    if (nmo.observe_energy) {
        argv.push_back("--observe-array");
        argv.push_back("Energy");
    }
    argv.push_back("--steer-object");
    argv.push_back("Ball_Wood,Ball_Stone,Ball_Paper");
    if (opts.trace.has_value()) {
        argv.push_back("--physics-log");
        argv.push_back(std::filesystem::weakly_canonical(*opts.trace).string());
    }
    if (opts.steer_log.has_value()) {
        argv.push_back("--steer-log");
        argv.push_back(std::filesystem::weakly_canonical(*opts.steer_log).string());
    }
    argv.push_back(base.string());

    btk::core::ProcessOptions popts;
    popts.cwd = abs_game;
    popts.env_overrides = harness_run_env(nmo);
    popts.discard_stderr = true;
    return btk::core::PipeProcess::spawn(argv, popts);
}

ControlReplayResult replay_control_commands(
    const btk::core::Nmo& nmo,
    const std::filesystem::path& game,
    const std::filesystem::path& level_nmo,
    const std::vector<std::string>& commands,
    int sector,
    std::string_view ball,
    bool enable_bodies,
    const std::optional<std::filesystem::path>& physics_log,
    std::vector<State>* states_out) {
    static std::atomic<uint64_t> counter{0};
    const auto work = std::filesystem::temp_directory_path() /
        ("btk-replay-" + std::to_string(
            std::chrono::steady_clock::now().time_since_epoch().count()) +
         "_" + std::to_string(++counter));
    std::filesystem::create_directories(work);
    struct Cleanup {
        std::filesystem::path d;
        ~Cleanup() { std::error_code ec; std::filesystem::remove_all(d, ec); }
    } cleanup{work};

    LaunchControlOptions lopts;
    lopts.sector = sector;
    lopts.ball = std::string(ball);
    lopts.region = false;
    lopts.pool = 0;
    lopts.trace = physics_log;

    auto proc = launch_control(nmo, game, level_nmo, work, lopts);
    ControlReplayResult res;

    auto send_cmd = [&](const std::string& cmd) -> State {
        proc.write_line(cmd);
        std::string line;
        if (!proc.read_line(line)) {
            throw std::runtime_error("control replay ended unexpectedly on: " + cmd);
        }
        return read_state(line);
    };

    std::string first_line;
    if (!proc.read_line(first_line)) {
        throw std::runtime_error("control replay exited before initial state");
    }
    State st = advance_opening(read_state(first_line), sector, res.executed_opening, send_cmd);
    if (enable_bodies) {
        res.executed_opening.push_back("bodies 2");
        st = send_cmd("bodies 2");
    }
    res.opening_state = st;
    if (states_out) states_out->push_back(st);

    for (const auto& cmd : commands) {
        st = send_cmd(cmd);
        if (states_out) states_out->push_back(st);
        ++res.steps_executed;
    }
    res.final_state = st;
    proc.close_stdin();
    (void)proc.read_remaining();
    res.exit_code = proc.wait();
    return res;
}

} // namespace btk::runtime
