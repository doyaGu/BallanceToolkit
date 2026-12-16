#include <bit>
#include "btk/autoplay/seek.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace btk::autoplay {
namespace {

inline uint64_t hash_mix(uint64_t h, uint64_t v) noexcept {
    h ^= v + 0x9E3779B97F4A7C15ull + (h << 6) + (h >> 2);
    return h;
}

inline double dist_sq(btk::core::Vec3d a, btk::core::Vec3d b) noexcept {
    const double dx = a.x - b.x, dy = a.y - b.y, dz = a.z - b.z;
    return dx * dx + dy * dy + dz * dz;
}

// Match random.Random(integer) for the seeker's positive 32-bit seeds.
// std::mt19937 provides the twist/temper steps, but its integer seeding and
// uniform distributions consume a different stream from the legacy solver.
struct SearchSeed {
    using result_type = uint32_t;
    uint32_t seed;
    template<typename It> void generate(It first, It last) {
        const uint32_t size = static_cast<uint32_t>(last - first);
        first[0] = 19650218;
        auto mix = [](uint32_t v) { return v ^ (v >> 30); };
        for (uint32_t i = 1; i < size; ++i) first[i] = 1812433253u * mix(first[i-1]) + i;
        uint32_t i = 1;
        for (uint32_t k = 0; k < 2 * size - 1; ++k) {
            const bool init = k < size;
            const uint32_t x = mix(first[i-1]) * (init ? 1664525u : 1566083941u);
            first[i] = (first[i] ^ x) + (init ? seed : 0u - i);
            if (++i == size) { first[0] = first[size-1]; i = 1; }
        }
        first[0] = 0x80000000u;
    }
};

std::mt19937 search_rng(int seed) {
    SearchSeed init{static_cast<uint32_t>(std::abs(static_cast<int64_t>(seed)))};
    return std::mt19937(init);
}

double u01(std::mt19937& rng) {
    const uint32_t high = rng() >> 5;
    const uint32_t low = rng() >> 6;
    return (high * 67108864.0 + low) / 9007199254740992.0;
}

uint32_t choice(std::mt19937& rng, uint32_t n) {
    const auto shift = 32 - std::bit_width(n);
    uint32_t v;
    do { v = rng() >> shift; } while (v >= n);
    return v;
}

inline SteerPoint make_sp(double x, double z) noexcept {
    SteerPoint p;
    p.x = x;
    p.z = z;
    return p;
}

std::string fmt_g(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%g", v == 0.0 ? 0.0 : v);
    return std::string(buf);
}

std::string fmt_1f(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.1f", v == 0.0 ? 0.0 : v);
    return std::string(buf);
}

std::string fmt_2f(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.2f", v == 0.0 ? 0.0 : v);
    return std::string(buf);
}

std::string fmt_0f(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.0f", v == 0.0 ? 0.0 : v);
    return std::string(buf);
}

std::string fmt_signed_g(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%+g", v == 0.0 ? 0.0 : v);
    return std::string(buf);
}

std::string fmt_signed_1f(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%+.1f", v == 0.0 ? 0.0 : v);
    return std::string(buf);
}

int32_t py_round_i32(double v) noexcept {
    return static_cast<int32_t>(std::nearbyint(v));
}

/// Invert a 3x3 matrix stored row-major in BodyAxes. Returns identity if singular.
btk::runtime::BodyAxes invert_3x3(const btk::runtime::BodyAxes& m) noexcept {
    const double c00 = m[4] * m[8] - m[5] * m[7];
    const double c01 = m[5] * m[6] - m[3] * m[8];
    const double c02 = m[3] * m[7] - m[4] * m[6];
    const double det = m[0] * c00 + m[1] * c01 + m[2] * c02;
    if (std::abs(det) < 1e-12) {
        return {1, 0, 0, 0, 1, 0, 0, 0, 1};
    }
    const double inv = 1.0 / det;
    return {
        c00 * inv,
        (m[2] * m[7] - m[1] * m[8]) * inv,
        (m[1] * m[5] - m[2] * m[4]) * inv,
        c01 * inv,
        (m[0] * m[8] - m[2] * m[6]) * inv,
        (m[2] * m[3] - m[0] * m[5]) * inv,
        c02 * inv,
        (m[1] * m[6] - m[0] * m[7]) * inv,
        (m[0] * m[4] - m[1] * m[3]) * inv,
    };
}

btk::runtime::BodyAxes mul_3x3(const btk::runtime::BodyAxes& a, const btk::runtime::BodyAxes& b) noexcept {
    btk::runtime::BodyAxes r{};
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            r[i * 3 + j] = a[i * 3 + 0] * b[0 * 3 + j] +
                           a[i * 3 + 1] * b[1 * 3 + j] +
                           a[i * 3 + 2] * b[2 * 3 + j];
        }
    }
    return r;
}

btk::core::Vec3d mul_row_3x3(btk::core::Vec3d p, const btk::runtime::BodyAxes& m) noexcept {
    return {
        p.x * m[0] + p.y * m[3] + p.z * m[6],
        p.x * m[1] + p.y * m[4] + p.z * m[7],
        p.x * m[2] + p.y * m[5] + p.z * m[8],
    };
}

constexpr std::array<int, 8> kKeys = {
    btk::runtime::kKeyUp,
    btk::runtime::kKeyDown,
    btk::runtime::kKeyLeft,
    btk::runtime::kKeyRight,
    btk::runtime::kKeyUp | btk::runtime::kKeyLeft,
    btk::runtime::kKeyUp | btk::runtime::kKeyRight,
    btk::runtime::kKeyDown | btk::runtime::kKeyLeft,
    btk::runtime::kKeyDown | btk::runtime::kKeyRight,
};

constexpr std::array<double, 4> kRunBack = {20.0, 40.0, 65.0, 100.0};
constexpr std::array<int, 5> kSkips = {2, 3, 5, 8, 12};

struct AlongSpec {
    const char* family;
    double cells;
    bool rush = false;
    double aside = 0.0;
    bool stop = false;
    bool careful = false;
    double back = 0.0;
};

constexpr std::array<AlongSpec, 11> kAlong = {{
    {"go", 8.0, false, 0.0, false, false, 0.0},
    {"go", 16.0, false, 0.0, false, false, 0.0},
    {"go", 32.0, false, 0.0, false, false, 0.0},
    {"rush", 8.0, true, 0.0, false, false, 0.0},
    {"rush", 16.0, true, 0.0, false, false, 0.0},
    {"aside", 8.0, false, 1.5, false, false, 0.0},
    {"aside", 8.0, false, -1.5, false, false, 0.0},
    {"stop", 6.0, false, 0.0, true, false, 0.0},
    {"runup", 16.0, false, 0.0, false, false, 10.0},
    {"careful", 8.0, false, 0.0, false, true, 0.0},
    {"careful", 16.0, false, 0.0, false, true, 0.0},
}};

constexpr std::array<AlongSpec, 3> kCarefulAlong = {{
    {"careful", 32.0, false, 0.0, false, true, 0.0},
    {"careful", 16.0, false, 0.0, false, true, 0.0},
    {"careful", 8.0, false, 0.0, false, true, 0.0},
}};

struct RaceSpec {
    const char* label;
    double cells;
    bool rush = false;
    bool tight = false;
    double pace = 1.0;
};

constexpr std::array<RaceSpec, 9> kRaceSpecs = {{
    {"rush 16", 16.0, true, false, 1.0},
    {"rush 32", 32.0, true, false, 1.0},
    {"rush 64", 64.0, true, false, 1.0},
    {"cut 16", 16.0, true, true, 1.0},
    {"cut 32", 32.0, true, true, 1.0},
    {"cut 64", 64.0, true, true, 1.0},
    {"pace 32", 32.0, false, false, 1.35},
    {"pace 48 fast", 48.0, false, false, 1.55},
    {"go 32", 32.0, false, false, 1.0},
}};

struct DriveFirstSpec {
    double dist;
    bool careful = false;
    bool rush = false;
    double pace = 1.0;
    double aside = 0.0;
    bool use_lift = false;
};

constexpr std::array<DriveFirstSpec, 16> kDriveFirstSpecs = {{
    {220.0, false, false, 1.0, 0.0, false},
    {220.0, true, false, 1.0, 0.0, false},
    {220.0, false, true, 1.0, 0.0, false},
    {220.0, false, false, 0.72, 0.0, false},
    {130.0, false, false, 1.0, 0.0, false},
    {130.0, true, false, 1.0, 0.0, false},
    {130.0, false, true, 1.0, 0.0, false},
    {130.0, false, false, 0.72, 0.0, false},
    {72.0, false, false, 1.0, 0.0, false},
    {72.0, true, false, 1.0, 0.0, false},
    {72.0, false, true, 1.0, 0.0, false},
    {40.0, true, false, 1.0, 0.0, false},
    {40.0, false, true, 1.0, 0.0, false},
    {64.0, false, false, 1.0, 0.0, true},
    {28.0, true, false, 1.0, 1.2, false},
    {28.0, true, false, 1.0, -1.2, false},
}};

bool is_roll_step(const StepKind& sk) noexcept {
    return sk.tag == StepTag::RollOpen || sk.tag == StepTag::RollEdge ||
           sk.tag == StepTag::RollNarrow || sk.tag == StepTag::RollBeam;
}

bool is_command_failed_err(const std::string& err) noexcept {
    return err.find("command_failed") != std::string::npos;
}

void close_sims_vec(const std::vector<std::shared_ptr<PoolSim>>& sims, bool defer = false) {
    if (sims.empty()) return;
    std::shared_ptr<SimPool> pool;
    for (const auto& s : sims) {
        if (s && !s->closed()) { pool = s->pool(); break; }
    }
    if (pool) {
        pool->close_many(sims, defer);
    }
}

} // namespace

// ---------------------------------------------------------------------------
// Key hashing
// ---------------------------------------------------------------------------

void MovedSet::finalize() {
    std::sort(entries.begin(), entries.end());
    uint64_t h = 0x517CC1B727220A95ull;
    for (const auto& e : entries) {
        h = hash_mix(h, static_cast<uint64_t>(static_cast<uint32_t>(e.body)));
        h = hash_mix(h, static_cast<uint64_t>(e.tag));
        for (int32_t v : e.vals) {
            h = hash_mix(h, static_cast<uint64_t>(static_cast<uint32_t>(v)));
        }
    }
    hash = h;
}

std::size_t StateKeyHash::operator()(const StateKey& k) const noexcept {
    uint64_t h = k.moved.hash;
    h = hash_mix(h, static_cast<uint64_t>(static_cast<uint32_t>(k.cx)));
    h = hash_mix(h, static_cast<uint64_t>(static_cast<uint32_t>(k.cy)));
    h = hash_mix(h, static_cast<uint64_t>(static_cast<uint32_t>(k.cz)));
    h = hash_mix(h, (static_cast<uint64_t>(static_cast<uint8_t>(k.ball_idx)) << 8) | k.slot_tag);
    for (const auto& [b, p] : k.phase) {
        h = hash_mix(h, (static_cast<uint64_t>(static_cast<uint32_t>(b)) << 8) |
                        static_cast<uint8_t>(p));
    }
    return static_cast<std::size_t>(h);
}

std::size_t SpotStateKeyHash::operator()(const SpotStateKey& k) const noexcept {
    uint64_t h = k.moved.hash;
    h = hash_mix(h, static_cast<uint64_t>(static_cast<uint32_t>(k.sx)));
    h = hash_mix(h, static_cast<uint64_t>(static_cast<uint32_t>(k.sy)));
    h = hash_mix(h, static_cast<uint64_t>(static_cast<uint32_t>(k.sz)));
    h = hash_mix(h, static_cast<uint64_t>(static_cast<uint8_t>(k.ball_idx)));
    return static_cast<std::size_t>(h);
}

// ---------------------------------------------------------------------------
// Seeker construction / initialization
// ---------------------------------------------------------------------------

Seeker::Seeker(SeekerConfig cfg)
    : base_(std::move(cfg.guide)),
      guide_(base_),
      root_sim_(std::move(cfg.root_sim)),
      log_(std::move(cfg.log)),
      seed_(cfg.seed),
      rng_(search_rng(cfg.seed)),
      greed_(cfg.greed),
      turn_(cfg.turn),
      at_once_(cfg.at_once),
      pipeline_(cfg.pipeline),
      goal_pool_(cfg.goal_pool),
      ways_cache_(cfg.ways_cache),
      early_stop_(cfg.early_stop),
      plateau_tries_(cfg.plateau_tries),
      switches_(std::move(cfg.switches)),
      pushers_(std::move(cfg.pushers)),
      objective_(std::move(cfg.objective)) {
    const auto& first = root_sim_->state();
    base_->start_from(first.at, first.ball);

    if (cfg.bodies.has_value()) {
        began_ = std::move(*cfg.bodies);
    } else if (const auto& fb = first.bodies(); fb.has_value()) {
        began_ = *fb;
    }
    if (cfg.turns.has_value()) {
        began_turns_ = std::move(*cfg.turns);
    } else if (const auto& ft = first.turns(); ft.has_value()) {
        began_turns_ = *ft;
    }

    for (auto& [body, part] : cfg.parts) {
        if (part.name.find("P_Ball_") == std::string::npos) {
            parts_.emplace(body, std::move(part));
        }
    }

    if (const auto& fb = first.bodies(); fb.has_value()) {
        for (const auto& [body, _] : began_) {
            if (fb->find(body) == fb->end()) late_.insert(body);
        }
    } else {
        for (const auto& [body, _] : began_) late_.insert(body);
    }

    MovedSet empty_lies;
    empty_lies.finalize();
    guides_.emplace(empty_lies, base_);
    guide_lru_.push_back(empty_lies);

    for (const auto& [name, at] : base_->ways().ground.marks) {
        if (name.starts_with("P_Trafo_")) {
            // name format: P_Trafo_<Kind>_...
            const std::size_t p1 = name.find('_', 8);
            const std::string kind = (p1 == std::string::npos) ? name.substr(8) : name.substr(8, p1 - 8);
            trafos_.emplace_back(kind, at);
        }
    }

    if (!cfg.restless.has_value() || !cfg.oscillators.has_value()) {
        restless_ = detect_restless();
    } else {
        restless_ = std::move(*cfg.restless);
        oscillators_ = std::move(*cfg.oscillators);
    }

    root_ = make_node(nullptr, "start", {}, first, root_sim_);
    nodes_[root_->key] = root_;
    drive_best_left_ = root_->left;
    stag_best_left_ = root_->left;
    stag_best_dist_ = btk::core::v_dist(first.at, base_->goal());
    push_node(root_);
}

Seeker::~Seeker() = default;

void Seeker::log_msg(const std::string& msg) const {
    if (log_) log_(msg);
}

// ---------------------------------------------------------------------------
// Restless / oscillators detection
// ---------------------------------------------------------------------------

std::set<int> Seeker::detect_restless() {
    auto [moving, oscs] = probe_idle_motion(root_sim_, began_, began_turns_);
    oscillators_ = std::move(oscs);
    return moving;
}

std::pair<std::set<int>, std::map<int, OscillatorInfo>> Seeker::probe_idle_motion(
    const std::shared_ptr<PoolSim>& root_sim,
    const std::map<int, btk::runtime::BodyState>& began,
    const std::map<int, btk::runtime::BodyAxes>& began_turns) {
    std::map<int, btk::runtime::BodyState> initial = began;
    if (const auto& fb = root_sim->state().bodies(); fb.has_value()) {
        for (const auto& [b, bs] : *fb) initial[b] = bs;
    }
    std::map<int, btk::runtime::BodyAxes> initial_turns = began_turns;
    if (const auto& ft = root_sim->state().turns(); ft.has_value()) {
        for (const auto& [b, t] : *ft) initial_turns[b] = t;
    }

    auto sim = root_sim->fork();
    std::set<int> moving;
    std::map<int, std::vector<btk::core::Vec3d>> samples;
    std::map<int, btk::core::Vec3d> prev_pos;
    for (const auto& [b, bs] : initial) {
        samples[b].push_back(bs.position);
        prev_pos[b] = bs.position;
    }
    auto prev_turns = initial_turns;
    const int steps = kIdleFrames / kIdleStep;
    const int half_steps = steps / 2;
    const double turn_idle = kTurnedThresh * 0.5;

    for (int step_idx = 0; step_idx < steps; ++step_idx) {
        const auto& st = sim->step(kIdleStep, 0);
        const auto& bodies = st.bodies();
        const auto& turns = st.turns();
        if (bodies.has_value()) {
            for (const auto& [b, bs] : *bodies) {
                auto iit = initial.find(b);
                if (iit == initial.end()) continue;
                samples[b].push_back(bs.position);
                if (btk::core::v_dist(bs.position, iit->second.position) > kRestlessDist) {
                    moving.insert(b);
                }
                const btk::runtime::BodyAxes* t_now = nullptr;
                if (turns.has_value()) {
                    if (auto tit = turns->find(b); tit != turns->end()) t_now = &tit->second;
                }
                if (t_now) {
                    if (auto t0 = initial_turns.find(b); t0 != initial_turns.end()) {
                        for (int k = 0; k < 9; ++k) {
                            if (std::abs((*t_now)[k] - t0->second[k]) > turn_idle) {
                                moving.insert(b);
                                break;
                            }
                        }
                    }
                }
                if (step_idx >= half_steps && !moving.count(b)) {
                    auto pit = prev_pos.find(b);
                    if (pit != prev_pos.end() && btk::core::v_dist(bs.position, pit->second) > kStirPos) {
                        moving.insert(b);
                    } else if (t_now) {
                        if (auto told = prev_turns.find(b); told != prev_turns.end()) {
                            for (int k = 0; k < 9; ++k) {
                                if (std::abs((*t_now)[k] - told->second[k]) > kStirTurn) {
                                    moving.insert(b);
                                    break;
                                }
                            }
                        }
                    }
                }
                prev_pos[b] = bs.position;
                if (t_now) prev_turns[b] = *t_now;
            }
        }
    }
    sim->close();

    std::map<int, OscillatorInfo> oscs;
    for (int b : moving) {
        auto sit = samples.find(b);
        if (sit == samples.end() || sit->second.size() < 3) continue;
        const auto& pts = sit->second;
        double minx = pts[0].x, maxx = pts[0].x;
        double miny = pts[0].y, maxy = pts[0].y;
        double minz = pts[0].z, maxz = pts[0].z;
        for (const auto& p : pts) {
            minx = std::min(minx, p.x); maxx = std::max(maxx, p.x);
            miny = std::min(miny, p.y); maxy = std::max(maxy, p.y);
            minz = std::min(minz, p.z); maxz = std::max(maxz, p.z);
        }
        const double ex = maxx - minx, ey = maxy - miny, ez = maxz - minz;
        const double max_ext = std::max({ex, ey, ez});
        if (max_ext < kOscSpan) continue;
        int axis_idx = (ex >= ey && ex >= ez) ? 0 : (ey >= ez ? 1 : 2);
        auto coord = [axis_idx](const btk::core::Vec3d& p) {
            return axis_idx == 0 ? p.x : (axis_idx == 1 ? p.y : p.z);
        };
        std::size_t i_min = 0, i_max = 0;
        for (std::size_t i = 1; i < pts.size(); ++i) {
            if (coord(pts[i]) < coord(pts[i_min])) i_min = i;
            if (coord(pts[i]) > coord(pts[i_max])) i_max = i;
        }
        const auto p0 = pts[i_min];
        const auto p1 = pts[i_max];
        const btk::core::Vec3d delta = btk::core::v_sub(p1, p0);
        const double norm = btk::core::v_len(delta);
        if (norm >= kOscSpan) {
            const btk::core::Vec3d u = btk::core::v_scale(delta, 1.0 / norm);
            double min_proj = 1e30, max_proj = -1e30;
            double travel = 0.0;
            double prev_pr = 0.0;
            for (std::size_t i = 0; i < pts.size(); ++i) {
                const double pr = btk::core::v_dot(btk::core::v_sub(pts[i], p0), u);
                min_proj = std::min(min_proj, pr);
                max_proj = std::max(max_proj, pr);
                if (i > 0) travel += std::abs(pr - prev_pr);
                prev_pr = pr;
            }
            const double span = max_proj - min_proj;
            if (span >= kOscSpan && travel >= kOscTravel * span) {
                oscs[b] = OscillatorInfo{
                    btk::core::v_scale(btk::core::v_add(p0, p1), 0.5), u, span * 0.5};
            }
        }
    }
    return {std::move(moving), std::move(oscs)};
}

// ---------------------------------------------------------------------------
// State movement / dynamic world guide fitting
// ---------------------------------------------------------------------------

const std::vector<Seeker::WatchEntry>& Seeker::watch_list() {
    const int ver = static_cast<int>(restless_.size());
    if (moved_watch_ver_ == ver) return moved_watch_;
    moved_watch_.clear();
    moved_watch_.reserve(began_.size());
    for (const auto& [body, bs] : began_) {
        if (bs.name.starts_with("Ball_")) continue;
        const auto pit = parts_.find(body);
        const bool in_parts = (pit != parts_.end());
        const bool is_restless = restless_.count(body) > 0;
        if (is_restless && !in_parts) continue;
        const bool is_rope = in_parts && part_kind(pit->second.name) == "P_Modul_29_Platte";
        WatchEntry we;
        we.body = body;
        we.at = bs.position;
        we.in_parts = in_parts;
        we.is_restless = is_restless;
        we.is_late = late_.count(body) > 0;
        we.is_rope = is_rope;
        if (auto sw = switches_.find(body); sw != switches_.end()) we.sw = &sw->second;
        if (auto pu = pushers_.find(body); pu != pushers_.end()) we.pusher = &pu->second;
        if (auto bt = began_turns_.find(body); bt != began_turns_.end()) we.was_axes = &bt->second;
        moved_watch_.push_back(we);
    }
    moved_watch_ver_ = ver;
    return moved_watch_;
}

MovedSet Seeker::moved(const btk::runtime::State& state) {
    const auto raw_key = state.non_ball_bodies_key();
    const int ver = static_cast<int>(restless_.size());
    if (raw_key.has_value()) {
        if (moved_raw_ver_ != ver) {
            moved_by_raw_.clear();
            moved_raw_ver_ = ver;
        } else {
            auto it = moved_by_raw_.find(*raw_key);
            if (it != moved_by_raw_.end()) return it->second;
        }
    }

    MovedSet out;
    const auto& bodies_opt = state.bodies();
    const std::map<int, btk::runtime::BodyState> empty_bodies;
    const auto& bodies = bodies_opt.has_value() ? *bodies_opt : empty_bodies;
    const std::map<int, btk::runtime::BodyAxes>* turns_ptr = nullptr;
    bool turns_loaded = false;
    auto get_turns = [&]() -> const std::map<int, btk::runtime::BodyAxes>* {
        if (!turns_loaded) {
            turns_loaded = true;
            const auto& t = state.turns();
            if (t.has_value()) turns_ptr = &(*t);
        }
        return turns_ptr;
    };

    const double moved_sq = kMovedDist * kMovedDist;
    for (const auto& we : watch_list()) {
        auto bit = bodies.find(we.body);
        if (bit == bodies.end()) {
            if (we.is_late) continue;
            out.entries.push_back(MovedEntry{we.body, MovedEntry::Tag::Gone, {}});
            continue;
        }
        const auto& np = bit->second.position;
        if (np.y < we.at.y - kGoneDrop) {
            out.entries.push_back(MovedEntry{we.body, MovedEntry::Tag::Gone, {}});
            continue;
        }
        if (we.is_restless) continue;
        if (we.is_rope) {
            if (np.y < we.at.y - 4.5) {
                out.entries.push_back(MovedEntry{we.body, MovedEntry::Tag::Gone, {}});
            }
            continue;
        }
        if (we.sw != nullptr) {
            if (const auto* t = get_turns()) {
                if (auto tit = t->find(we.body); tit != t->end() && we.sw->opened(tit->second)) {
                    out.entries.push_back(MovedEntry{we.body, MovedEntry::Tag::Open, {}});
                }
            }
            continue;
        }
        if (we.pusher != nullptr && we.pusher->cleared(we.at, np)) {
            out.entries.push_back(MovedEntry{we.body, MovedEntry::Tag::Clear, {}});
            continue;
        }
        const double dx = np.x - we.at.x;
        const double dy = np.y - we.at.y;
        const double dz = np.z - we.at.z;
        if (dx * dx + dy * dy + dz * dz > moved_sq) {
            MovedEntry me;
            me.body = we.body;
            me.tag = MovedEntry::Tag::Pos;
            me.vals[0] = py_round_i32(np.x * 0.5);
            me.vals[1] = py_round_i32(np.y * 0.5);
            me.vals[2] = py_round_i32(np.z * 0.5);
            out.entries.push_back(me);
        } else if (we.was_axes != nullptr) {
            if (const auto* t = get_turns()) {
                auto tit = t->find(we.body);
                if (tit != t->end()) {
                    const auto& axes = tit->second;
                    bool turned = false;
                    for (int k = 0; k < 9; ++k) {
                        if (std::abs((*we.was_axes)[k] - axes[k]) > kTurnedThresh) {
                            turned = true;
                            break;
                        }
                    }
                    if (turned) {
                        const auto& bp = box_extents(we.body);
                        if (!bp.has_value()) {
                            MovedEntry me;
                            me.body = we.body;
                            me.tag = MovedEntry::Tag::Axes;
                            for (int k = 0; k < 9; ++k) me.vals[k] = py_round_i32(axes[k] * 2.0);
                            out.entries.push_back(me);
                        } else {
                            const double wx = bp->cx * axes[0] + bp->cy * axes[3] + bp->cz * axes[6] + np.x;
                            const double wy = bp->cx * axes[1] + bp->cy * axes[4] + bp->cz * axes[7] + np.y;
                            const double wz = bp->cx * axes[2] + bp->cy * axes[5] + bp->cz * axes[8] + np.z;
                            const double ex = std::abs(axes[0]) * bp->hx + std::abs(axes[3]) * bp->hy + std::abs(axes[6]) * bp->hz;
                            const double ey = std::abs(axes[1]) * bp->hx + std::abs(axes[4]) * bp->hy + std::abs(axes[7]) * bp->hz;
                            const double ez = std::abs(axes[2]) * bp->hx + std::abs(axes[5]) * bp->hy + std::abs(axes[8]) * bp->hz;
                            std::array<int32_t, 6> box{
                                py_round_i32((wx - ex) * 0.5),
                                py_round_i32((wy - ey) * 0.5),
                                py_round_i32((wz - ez) * 0.5),
                                py_round_i32((wx + ex) * 0.5),
                                py_round_i32((wy + ey) * 0.5),
                                py_round_i32((wz + ez) * 0.5),
                            };
                            if (box != began_box(we.body)) {
                                MovedEntry me;
                                me.body = we.body;
                                me.tag = MovedEntry::Tag::Box;
                                for (int k = 0; k < 6; ++k) me.vals[k] = box[k];
                                out.entries.push_back(me);
                            }
                        }
                    }
                }
            }
        }
    }
    out.finalize();
    if (raw_key.has_value()) {
        if (moved_by_raw_.size() >= 512) moved_by_raw_.clear();
        moved_by_raw_.emplace(std::string(*raw_key), out);
    }
    return out;
}

const std::optional<std::array<btk::core::Vec3d, 8>>& Seeker::corners_of(int body) {
    auto it = corners_cache_.find(body);
    if (it != corners_cache_.end()) return it->second;
    auto pit = parts_.find(body);
    auto bit = began_.find(body);
    auto tit = began_turns_.find(body);
    if (pit == parts_.end() || bit == began_.end() || tit == began_turns_.end() ||
        pit->second.packed.triangle_count() == 0) {
        return corners_cache_[body] = std::nullopt;
    }
    const auto inv = invert_3x3(tit->second);
    const auto origin = bit->second.position;
    btk::core::Vec3d lo{1e30, 1e30, 1e30};
    btk::core::Vec3d hi{-1e30, -1e30, -1e30};
    const auto& pos = pit->second.packed.positions;
    for (std::size_t i = 0; i + 2 < pos.size(); i += 3) {
        const btk::core::Vec3d p{pos[i], pos[i + 1], pos[i + 2]};
        const auto loc = mul_row_3x3(btk::core::v_sub(p, origin), inv);
        lo.x = std::min(lo.x, loc.x); hi.x = std::max(hi.x, loc.x);
        lo.y = std::min(lo.y, loc.y); hi.y = std::max(hi.y, loc.y);
        lo.z = std::min(lo.z, loc.z); hi.z = std::max(hi.z, loc.z);
    }
    std::array<btk::core::Vec3d, 8> corners;
    int idx = 0;
    for (double x : {lo.x, hi.x}) {
        for (double y : {lo.y, hi.y}) {
            for (double z : {lo.z, hi.z}) {
                corners[idx++] = {x, y, z};
            }
        }
    }
    return corners_cache_[body] = corners;
}

const std::optional<Seeker::BoxParams>& Seeker::box_extents(int body) {
    auto it = box_params_cache_.find(body);
    if (it != box_params_cache_.end()) return it->second;
    const auto& corners = corners_of(body);
    if (!corners.has_value()) return box_params_cache_[body] = std::nullopt;
    const auto& lo = (*corners)[0];
    const auto& hi = (*corners)[7];
    return box_params_cache_[body] = BoxParams{
        (lo.x + hi.x) * 0.5, (lo.y + hi.y) * 0.5, (lo.z + hi.z) * 0.5,
        (hi.x - lo.x) * 0.5, (hi.y - lo.y) * 0.5, (hi.z - lo.z) * 0.5,
    };
}

std::array<int32_t, 6> Seeker::began_box(int body) {
    auto it = began_box_cache_.find(body);
    if (it != began_box_cache_.end()) return it->second;
    const auto& corners = corners_of(body);
    const auto& axes = began_turns_.at(body);
    const auto origin = began_.at(body).position;
    btk::core::Vec3d lo{1e30, 1e30, 1e30}, hi{-1e30, -1e30, -1e30};
    for (const auto& c : *corners) {
        const auto w = btk::core::v_add(mul_row_3x3(c, axes), origin);
        lo.x = std::min(lo.x, w.x); hi.x = std::max(hi.x, w.x);
        lo.y = std::min(lo.y, w.y); hi.y = std::max(hi.y, w.y);
        lo.z = std::min(lo.z, w.z); hi.z = std::max(hi.z, w.z);
    }
    std::array<int32_t, 6> box{
        py_round_i32(lo.x * 0.5), py_round_i32(lo.y * 0.5), py_round_i32(lo.z * 0.5),
        py_round_i32(hi.x * 0.5), py_round_i32(hi.y * 0.5), py_round_i32(hi.z * 0.5),
    };
    began_box_cache_[body] = box;
    return box;
}

MovedSet Seeker::lies(const MovedSet& moved_set) const {
    MovedSet out;
    const auto& omitted = base_->ways().omitted;
    for (const auto& e : moved_set.entries) {
        auto pit = parts_.find(e.body);
        if (pit == parts_.end()) continue;
        if (e.tag != MovedEntry::Tag::Gone && restless_.count(e.body) > 0) continue;
        if (omitted.count(pit->second.name) > 0) continue;
        out.entries.push_back(e);
    }
    out.finalize();
    return out;
}

std::vector<RawTri3d> Seeker::lying_triangles(int body, const btk::runtime::State& state) {
    auto it = part_tris_cache_.find(body);
    if (it == part_tris_cache_.end()) {
        const auto& part = parts_.at(body);
        const std::size_t ntri = part.packed.triangle_count();
        const auto& pos = part.packed.positions;
        std::vector<RawTri3d> raw;
        raw.reserve(ntri);
        for (std::size_t t = 0; t < ntri; ++t) {
            const std::size_t base = t * 9;
            raw.push_back(RawTri3d{
                {pos[base + 0], pos[base + 1], pos[base + 2]},
                {pos[base + 3], pos[base + 4], pos[base + 5]},
                {pos[base + 6], pos[base + 7], pos[base + 8]},
            });
        }
        it = part_tris_cache_.emplace(body, std::move(raw)).first;
    }
    const auto& src = it->second;
    const auto at = began_.at(body).position;
    const auto now = state.bodies()->at(body).position;
    const auto was_it = began_turns_.find(body);
    const auto& turns = state.turns();
    std::vector<RawTri3d> out;
    out.reserve(src.size());
    if (was_it == began_turns_.end() || !turns.has_value() || turns->find(body) == turns->end()) {
        const auto shift = btk::core::v_sub(now, at);
        for (const auto& tri : src) {
            out.push_back(RawTri3d{
                btk::core::v_add(tri.a, shift),
                btk::core::v_add(tri.b, shift),
                btk::core::v_add(tri.c, shift),
            });
        }
        return out;
    }
    const auto turn = mul_3x3(invert_3x3(was_it->second), turns->at(body));
    for (const auto& tri : src) {
        out.push_back(RawTri3d{
            btk::core::v_add(mul_row_3x3(btk::core::v_sub(tri.a, at), turn), now),
            btk::core::v_add(mul_row_3x3(btk::core::v_sub(tri.b, at), turn), now),
            btk::core::v_add(mul_row_3x3(btk::core::v_sub(tri.c, at), turn), now),
        });
    }
    return out;
}

std::shared_ptr<Guide> Seeker::live_guide() {
    fit_guide(root_);
    return root_->guide;
}

bool Seeker::fit_guide(SeekNode* node) {
    const auto node_lies = lies(node->key.moved);
    if (node_lies == node->guide_lies) return false;
    auto git = guides_.find(node_lies);
    std::shared_ptr<Guide> g;
    if (git != guides_.end()) {
        g = git->second;
        // Move to back of LRU
        for (auto lit = guide_lru_.begin(); lit != guide_lru_.end(); ++lit) {
            if (*lit == node_lies) { guide_lru_.erase(lit); break; }
        }
        guide_lru_.push_back(node_lies);
    } else {
        if (guides_.size() > kMaxGuides) {
            for (auto lit = guide_lru_.begin(); lit != guide_lru_.end(); ++lit) {
                if (!lit->empty()) {
                    guides_.erase(*lit);
                    guide_lru_.erase(lit);
                    break;
                }
            }
        }
        std::shared_ptr<Ways> ways;
        WaysCacheKey wkey{&base_->ways(), node_lies};
        if (ways_cache_ != nullptr) {
            if (auto wit = ways_cache_->find(wkey); wit != ways_cache_->end()) {
                ways = wit->second;
            }
        }
        if (!ways) {
            std::set<std::string> gone;
            std::set<std::string> cleared;
            std::vector<std::pair<std::string, std::vector<RawTri3d>>> come;
            const auto& bodies = node->state.bodies();
            for (const auto& e : node_lies.entries) {
                const auto& pname = parts_.at(e.body).name;
                gone.insert(pname);
                if (e.tag == MovedEntry::Tag::Clear) {
                    cleared.insert(pname);
                } else if (e.tag != MovedEntry::Tag::Gone && bodies.has_value() && bodies->count(e.body)) {
                    come.emplace_back(pname, lying_triangles(e.body, node->state));
                }
            }
            ways = std::make_shared<Ways>(base_->ways().with_parts(gone, come, cleared));
            if (ways_cache_ != nullptr) {
                if (ways_cache_->size() >= 256) ways_cache_->erase(ways_cache_->begin());
                (*ways_cache_)[wkey] = ways;
            }
        }
        g = std::make_shared<Guide>(
            ways, base_->goal(), base_->shared_book(), base_->flight_doubt(),
            base_->goal_ball(), base_->goal_balls());
        g->share_places_with(*base_);
        g->tries = tries;
        g->start_from(root_->state.at, root_->state.ball);
        ++built;
        guides_.emplace(node_lies, g);
        guide_lru_.push_back(node_lies);
    }
    node->guide = std::move(g);
    node->guide_lies = node_lies;
    node->version = -1;
    return true;
}

// ---------------------------------------------------------------------------
// Keys, heuristics, support
// ---------------------------------------------------------------------------

StateKey Seeker::make_cell(const btk::runtime::State& state) {
    StateKey k;
    k.cx = static_cast<int32_t>(std::floor(state.at.x / kSeekCellXZ));
    k.cy = static_cast<int32_t>(std::floor(state.at.y / kSeekCellY));
    k.cz = static_cast<int32_t>(std::floor(state.at.z / kSeekCellXZ));
    k.ball_idx = static_cast<int8_t>(ball_to_lex(state.ball));
    k.moved = moved(state);
    return k;
}

SpotStateKey Seeker::make_spot(const btk::runtime::State& state) {
    SpotStateKey k;
    k.sx = static_cast<int32_t>(std::floor(state.at.x / kSpotXZ));
    k.sy = static_cast<int32_t>(std::floor(state.at.y / kSpotY));
    k.sz = static_cast<int32_t>(std::floor(state.at.z / kSpotXZ));
    k.ball_idx = static_cast<int8_t>(ball_to_lex(state.ball));
    k.moved = moved(state);
    return k;
}

std::vector<std::pair<int, int8_t>> Seeker::compute_phase(const btk::runtime::State& state) const {
    if (oscillators_.empty()) return {};
    const auto& bodies = state.bodies();
    if (!bodies.has_value()) return {};
    struct NearOsc { double dist; int body; int8_t bucket; };
    std::vector<NearOsc> near;
    for (const auto& [body, osc] : oscillators_) {
        auto it = bodies->find(body);
        if (it == bodies->end()) continue;
        const double dist = btk::core::v_dist(state.at, osc.center);
        if (dist >= kPhaseNear) continue;
        const double disp = btk::core::v_dot(btk::core::v_sub(it->second.position, osc.center), osc.axis);
        const double edge = 0.35 * osc.half_span;
        const int8_t bucket = (disp < -edge) ? -1 : (disp > edge ? 1 : 0);
        near.push_back({dist, body, bucket});
    }
    if (near.empty()) return {};
    std::sort(near.begin(), near.end(), [](const NearOsc& a, const NearOsc& b) {
        if (a.dist != b.dist) return a.dist < b.dist;
        return a.body < b.body;
    });
    const std::size_t take_n = std::min<std::size_t>(near.size(), kPhaseBodies);
    std::vector<std::pair<int, int8_t>> out;
    out.reserve(take_n);
    for (std::size_t i = 0; i < take_n; ++i) out.emplace_back(near[i].body, near[i].bucket);
    std::sort(out.begin(), out.end());
    return out;
}

double Seeker::aligned_speed(const btk::runtime::State& state, Guide& g) const {
    const double spd = state.speed();
    if (spd <= 1e-6 || state.ball.empty()) return 0.0;
    const auto way = g.ahead(state.at, becoming(state), 12.0);
    if (way.size() < 2) return spd;
    const double dx = way.back().x - state.at.x;
    const double dz = way.back().z - state.at.z;
    const double len = std::hypot(dx, dz);
    if (len <= 1e-6) return spd;
    return (state.velocity.x * dx + state.velocity.z * dz) / len;
}

bool Seeker::dynamic_zone(const btk::runtime::State& state, Guide& g) const {
    if (!state.ball.empty()) {
        const auto steps = g.steps(state.at, becoming(state), kDynamicAhead);
        const auto& kinds = g.ways().kinds;
        for (const auto& st : steps) {
            if (!is_roll_step(kinds[st.kind_id])) return true;
        }
    }
    if (const auto& bodies = state.bodies(); bodies.has_value()) {
        for (const auto& [body, bs] : *bodies) {
            if (!restless_.count(body) && !bs.name.starts_with("Ball_") &&
                btk::core::v_dist(bs.position, state.at) < kPushNear) {
                return true;
            }
        }
    }
    return false;
}

StateKey Seeker::make_key(
    const btk::runtime::State& state,
    Guide* g,
    const StateKey* pre_cell,
    std::optional<double> pre_aligned) {
    StateKey k = pre_cell ? *pre_cell : make_cell(state);
    k.phase = compute_phase(state);
    Guide& active = g ? *g : *guide_;
    const double aligned = pre_aligned.has_value() ? *pre_aligned : aligned_speed(state, active);
    if (racing_) {
        const int band = std::min(3, static_cast<int>(std::max(0.0, aligned) / kSpeedsBand));
        k.slot_tag = static_cast<uint8_t>(3 + band);
        return k;
    }
    if (aligned >= kFastAligned && dynamic_zone(state, active)) {
        k.slot_tag = 2; // fast
    } else if (!k.phase.empty()) {
        k.slot_tag = 1; // base
    } else {
        k.slot_tag = 0; // plain
    }
    return k;
}

SeekNode* Seeker::make_node(
    SeekNode* parent,
    std::string label,
    std::vector<std::string> cmds,
    const btk::runtime::State& state,
    std::shared_ptr<PoolSim> sim) {
    const StateKey cell = make_cell(state);
    const MovedSet cell_lies = lies(cell.moved);
    std::shared_ptr<Guide> g;
    MovedSet g_lies;
    if (auto git = guides_.find(cell_lies); git != guides_.end()) {
        g = git->second;
        g_lies = cell_lies;
    } else if (parent != nullptr) {
        g = parent->guide;
        g_lies = parent->guide_lies;
    } else {
        g = base_;
        g_lies.finalize();
    }
    const double aligned = aligned_speed(state, *g);
    StateKey key = make_key(state, g.get(), &cell, aligned);

    node_arena_.emplace_back();
    SeekNode* n = &node_arena_.back();
    n->parent = parent;
    n->label = std::move(label);
    n->commands = std::move(cmds);
    n->state = state;
    n->key = std::move(key);
    n->sim = std::move(sim);
    n->guide = std::move(g);
    n->guide_lies = std::move(g_lies);
    n->aligned = aligned;
    n->depth = parent ? (parent->depth + 1) : 0;
    ask(n);
    return n;
}

std::string Seeker::becoming(const btk::runtime::State& state) const {
    for (const auto& [kind, at] : trafos_) {
        if (kind != state.ball &&
            std::hypot(at.x - state.at.x, at.z - state.at.z) < kInTrafoHoriz &&
            state.at.y - at.y > kInTrafoLo && state.at.y - at.y < kInTrafoHi) {
            return kind;
        }
    }
    return state.ball;
}

void Seeker::ask(SeekNode* node) {
    node->left = node->guide->remaining(node->state.at, becoming(node->state));
    node->version = node->guide->version();
}

double Seeker::worth(const SeekNode* node) const noexcept {
    const double so_far = static_cast<double>(node->state.frame - root_->state.frame);
    if (racing_) {
        return so_far + kRacePace * (greed_ / kDefaultGreed) * node->left +
               kRaceAgain * static_cast<double>(node->rounds);
    }
    int lost = 0, all = 0;
    for (const auto& [k, v] : node->came) {
        all += v;
        if (k == "lost" || k == "crashed") lost += v;
    }
    const double doomed = all ? (kLostCost * static_cast<double>(lost) * static_cast<double>(lost) / static_cast<double>(all)) : 0.0;
    return so_far + greed_ * kFramesACell * node->left + kAgainCost * static_cast<double>(node->rounds) + doomed;
}

void Seeker::push_node(SeekNode* node) {
    queue_.push(HeapItem{worth(node), ++pushed_, node});
}

bool Seeker::supported(btk::core::Vec3d at, const Guide* g) const {
    const Guide& use = g ? *g : *guide_;
    const auto& ways = use.ways();
    const int32_t i0 = static_cast<int32_t>(std::floor(at.x));
    const int32_t j0 = static_cast<int32_t>(std::floor(at.z));
    for (int32_t di = -1; di <= 1; ++di) {
        for (int32_t dj = -1; dj <= 1; ++dj) {
            const auto hs = ways.ground.layers_at(i0 + di, j0 + dj);
            for (std::size_t k = 0; k < hs.size(); ++k) {
                const double dy = at.y - hs[k];
                if (dy > kSupportLo && dy < kSupportHi) {
                    const auto nid = ways.find_nid(Node{i0 + di, j0 + dj, static_cast<int32_t>(k)});
                    if (!nid.has_value() || !ways.dead[*nid]) return true;
                }
            }
        }
    }
    return false;
}

bool Seeker::push_supported(double x, double y, double z) const {
    const auto& ground = guide_->ways().ground;
    const int32_t i0 = static_cast<int32_t>(std::floor(x));
    const int32_t j0 = static_cast<int32_t>(std::floor(z));
    const double floor_y = y - kBallUp;
    for (int32_t di = -1; di <= 1; ++di) {
        for (int32_t dj = -1; dj <= 1; ++dj) {
            for (double h : ground.layers_at(i0 + di, j0 + dj)) {
                if (h - floor_y >= -4.5 && h - floor_y <= 2.5) return true;
            }
        }
    }
    return false;
}

// ---------------------------------------------------------------------------
// Guided command generation + line-of-sight straightener
// ---------------------------------------------------------------------------

std::string Seeker::early_stop_prefix(
    double state_y,
    const std::vector<btk::core::Vec3d>& seg,
    int frames_cap,
    const std::vector<SteerPoint>& points) const {
    if (!early_stop_) return {};
    double low_y = state_y;
    for (const auto& p : seg) {
        if (p.y < low_y) low_y = p.y;
    }
    std::string out = "miny=" + fmt_1f(low_y - kEarlyStopDrop) + " ";
    if (frames_cap > kEarlyStopStall + 10) {
        bool has_special = false;
        for (const auto& p : points) {
            if (p.y.has_value() || p.wait.has_value() || p.push > 0 || p.hold > 0) {
                has_special = true;
                break;
            }
        }
        if (!has_special) {
            out += "stall=" + std::to_string(kEarlyStopStall) + " ";
        }
    }
    return out;
}

const Seeker::ClearCache& Seeker::clear_cache_for(const Terrain& terrain) {
    if (clear_cache_.terrain != &terrain) {
        clear_cache_.terrain = &terrain;
        clear_cache_.safe_single = guide_->ways().safe_single_cells(kBesideLine - kOnLine);
    }
    return clear_cache_;
}

bool Seeker::clear_line(btk::core::Vec3d a, btk::core::Vec3d b, bool tight) {
    const auto& terrain = guide_->ways().ground;
    const auto& cc = clear_cache_for(terrain);
    const double dx = b.x - a.x, dy = b.y - a.y, dz = b.z - a.z;
    const int steps = static_cast<int>(std::ceil(std::hypot(dx, dz) / 0.5));
    if (steps <= 1) return true;

    const int max_miss = tight ? 2 : 0;
    const double inv_steps = 1.0 / static_cast<double>(steps);
    const int mid = steps >> 1;
    int n = mid;
    bool first_iter = true;

    while (true) {
        const double t = static_cast<double>(n) * inv_steps;
        const double h = a.y + dy * t;
        const int32_t i = static_cast<int32_t>(std::floor(a.x + dx * t));
        const int32_t j = static_cast<int32_t>(std::floor(a.z + dz * t));
        const uint64_t ck = pack_cell(i, j);
        if (const double* sh0 = cc.safe_single.find(ck)) {
            if (std::abs(*sh0 - h) > kOnLine) return false;
        } else {
            const auto hs = terrain.layers_at(i, j);
            if (hs.empty()) return false;
            bool ok_h = false;
            for (double hh : hs) {
                if (std::abs(hh - h) <= kOnLine) { ok_h = true; break; }
            }
            if (!ok_h) return false;
            int misses = 0;
            constexpr int32_t dxs[4] = {1, -1, 0, 0};
            constexpr int32_t dzs[4] = {0, 0, 1, -1};
            for (int d = 0; d < 4; ++d) {
                const auto shs = terrain.layers_at(i + dxs[d], j + dzs[d]);
                bool side_ok = false;
                for (double hh : shs) {
                    if (std::abs(hh - h) <= kBesideLine) { side_ok = true; break; }
                }
                if (!side_ok) {
                    if (++misses > max_miss) return false;
                }
            }
        }
        if (first_iter) {
            first_iter = false;
            n = 1;
            if (n == mid) ++n;
        } else {
            ++n;
            if (n == mid) ++n;
        }
        if (n >= steps) break;
    }
    return true;
}

std::vector<btk::core::Vec3d> Seeker::straight(
    btk::core::Vec3d at, const std::vector<btk::core::Vec3d>& way, bool tight) {
    if (way.empty()) return {};
    std::vector<btk::core::Vec3d> kept;
    btk::core::Vec3d last = at;
    std::size_t n = 0;
    const std::size_t way_len = way.size();
    while (n < way_len) {
        std::size_t far = n;
        const std::size_t hi = std::min(way_len - 1, n + static_cast<std::size_t>(kFarLine));
        for (std::size_t m = hi; m > n; --m) {
            if (clear_line(last, way[m], tight)) {
                far = m;
                break;
            }
        }
        kept.push_back(way[far]);
        last = way[far];
        n = far + 1;
    }
    return kept;
}

std::vector<SteerPoint> Seeker::flight_points(
    btk::core::Vec3d on,
    const std::vector<btk::core::Vec3d>& way,
    std::size_t step,
    std::size_t cut,
    btk::core::Vec3d velocity,
    const FlightCond& flight) {
    const auto launch = way[step - 1];
    const auto landing = way[step];
    double dx = landing.x - launch.x;
    double dz = landing.z - launch.z;
    const double len = std::hypot(dx, dz);
    dx /= len;
    dz /= len;

    std::vector<btk::core::Vec3d> seg_before(way.begin() + 1, way.begin() + static_cast<std::ptrdiff_t>(step));
    auto st_before = straight(on, seg_before, false);
    std::vector<btk::core::Vec3d> app_in;
    app_in.reserve(st_before.size() + 1);
    app_in.push_back(on);
    app_in.insert(app_in.end(), st_before.begin(), st_before.end());
    auto approach_full = simplify_steer(app_in);
    std::vector<SteerPoint> approach;
    if (approach_full.size() > 1) {
        approach.assign(approach_full.begin() + 1, approach_full.end());
    } else {
        approach.push_back(make_sp(launch.x, launch.z));
    }
    approach.back().hold = -1;
    if (velocity.x * dx + velocity.z * dz < flight.speed && approach.size() > 1) {
        for (std::size_t k = approach.size() - 1; k-- > 0;) {
            const double x = launch.x - approach[k].x;
            const double z = launch.z - approach[k].z;
            if (x * dx + z * dz < 0.0 || std::abs(x * dz - z * dx) > kBesideLine) break;
            approach[k].hold = -1;
        }
    }

    std::vector<btk::core::Vec3d> seg_after(
        way.begin() + static_cast<std::ptrdiff_t>(step + 1),
        way.begin() + static_cast<std::ptrdiff_t>(cut + 1));
    auto st_after = straight(landing, seg_after, false);
    std::vector<btk::core::Vec3d> tail_in;
    tail_in.reserve(st_after.size() + 1);
    tail_in.push_back(landing);
    tail_in.insert(tail_in.end(), st_after.begin(), st_after.end());
    auto tail_pts = simplify_steer(tail_in);
    approach.insert(approach.end(), tail_pts.begin(), tail_pts.end());
    return approach;
}

std::optional<std::pair<std::string, double>> Seeker::guided(
    const btk::runtime::State& state, double cells, const GuidedOpts& opts) {
    auto tr = guide_->trace_from(state.at, state.ball, cells + kTailCells);
    const std::size_t step_count = tr.steps.size();
    if (step_count == 0) return std::nullopt;
    const btk::core::Vec3d on{state.at.x, state.at.y - kBallUp, state.at.z};
    const auto& kinds = guide_->ways().kinds;

    std::optional<std::size_t> lift_idx;
    for (std::size_t i = 0; i < step_count; ++i) {
        if (kinds[tr.steps[i].kind_id].tag == StepTag::Lift) {
            lift_idx = i;
            break;
        }
    }
    std::size_t way_steps = step_count;
    if (lift_idx.has_value()) {
        if (tr.cum[*lift_idx] < cells) {
            const auto cond = guide_->condition(tr.steps[*lift_idx]);
            if (cond.lift.has_value()) {
                std::vector<btk::core::Vec3d> app_in;
                app_in.reserve(*lift_idx + 2);
                app_in.push_back(on);
                app_in.insert(app_in.end(), tr.places.begin(), tr.places.begin() + static_cast<std::ptrdiff_t>(*lift_idx + 1));
                auto pts_full = simplify_steer(app_in);
                std::vector<SteerPoint> pts(pts_full.begin() + 1, pts_full.end());
                const double clearance = opts.lift_clearance.value_or(
                    kLiftClearance[opts.careful ? 0 : (opts.rush ? 2 : 1)]);
                const double height = std::min(cond.lift->ceiling, cond.lift->height + clearance);
                SteerPoint sp_lift = make_sp(cond.lift->x, cond.lift->z);
                sp_lift.y = height;
                pts.push_back(sp_lift);
                const auto& landing = tr.places[*lift_idx + 1];
                SteerPoint sp_land = make_sp(landing.x, landing.z);
                sp_land.hold = opts.rush ? -1 : 0;
                sp_land.precision = opts.careful;
                pts.push_back(sp_land);
                const double dist = tr.cum[*lift_idx + 1];
                const int frames_cap = static_cast<int>(dist / kSlowest) + kSpareFrames + kLiftWait;
                return std::make_pair(
                    "steer " + std::to_string(frames_cap) + " 0 " + format_steer_points(pts),
                    dist);
            }
        }
        way_steps = *lift_idx;
    }
    if (way_steps == 0) return std::nullopt;

    const auto lb = std::lower_bound(
        tr.cum.begin(), tr.cum.begin() + static_cast<std::ptrdiff_t>(way_steps + 1), cells);
    const std::size_t cut = std::min<std::size_t>(way_steps, static_cast<std::size_t>(lb - tr.cum.begin()));
    if (cut == 0) return std::nullopt;
    const double gone = tr.cum[cut];
    double air_frames = 0.0;
    std::optional<std::pair<std::size_t, FlightCond>> flight;
    for (std::size_t i = 0; i < cut; ++i) {
        if (kinds[tr.steps[i].kind_id].tag == StepTag::Flight) {
            const auto cond = guide_->condition(tr.steps[i]);
            if (cond.flight.has_value()) {
                air_frames = std::max(air_frames, cond.flight->air_frames);
                if (!flight.has_value() && !(opts.careful || opts.rush || opts.aside != 0.0 || opts.stop) &&
                    (cond.flight->speed >= kEasySpeed || cond.flight->air_frames >= kLongAirFrames)) {
                    flight = std::make_pair(i + 1, *cond.flight);
                }
            }
        }
    }

    std::vector<btk::core::Vec3d> way(
        tr.places.begin(), tr.places.begin() + static_cast<std::ptrdiff_t>(way_steps + 1));

    std::vector<SteerPoint> points;
    if (opts.careful) {
        std::vector<btk::core::Vec3d> seg(way.begin(), way.begin() + static_cast<std::ptrdiff_t>(cut + 1));
        points = simplify_steer(seg, kCarefulTolerance);
    } else if (flight.has_value() && !(opts.rush || opts.aside != 0.0 || opts.stop)) {
        points = flight_points(on, way, flight->first, cut, state.velocity, flight->second);
    } else {
        std::vector<btk::core::Vec3d> seg(way.begin() + 1, way.begin() + static_cast<std::ptrdiff_t>(cut + 1));
        auto st = straight(on, seg, opts.tight);
        std::vector<btk::core::Vec3d> in;
        in.reserve(st.size() + 1);
        in.push_back(on);
        in.insert(in.end(), st.begin(), st.end());
        auto full = simplify_steer(in);
        if (full.size() > 1) points.assign(full.begin() + 1, full.end());
    }

    if (opts.aside != 0.0 && !points.empty()) {
        const double dx = points.back().x - state.at.x;
        const double dz = points.back().z - state.at.z;
        double len = std::hypot(dx, dz);
        if (len == 0.0) len = 1.0;
        for (auto& p : points) {
            p.x -= dz / len * opts.aside;
            p.z += dx / len * opts.aside;
        }
    }

    std::vector<SteerPoint> ahead;
    if (!opts.stop) {
        if (opts.careful) {
            std::vector<btk::core::Vec3d> tail(way.begin() + static_cast<std::ptrdiff_t>(cut), way.end());
            auto full = simplify_steer(tail, kCarefulTolerance);
            if (full.size() > 1) ahead.assign(full.begin() + 1, full.end());
        } else {
            std::vector<btk::core::Vec3d> tail(way.begin() + static_cast<std::ptrdiff_t>(cut + 1), way.end());
            auto st = straight(way[cut], tail, opts.tight);
            std::vector<btk::core::Vec3d> in;
            in.reserve(st.size() + 1);
            in.push_back(way[cut]);
            in.insert(in.end(), st.begin(), st.end());
            auto full = simplify_steer(in);
            if (full.size() > 1) ahead.assign(full.begin() + 1, full.end());
        }
    }

    if (way.size() == step_count + 1 &&
        (gone < cells || way.size() - 1 == cut || btk::core::v_dist(way.back(), guide_->goal()) < 3.0)) {
        ahead.push_back(make_sp(guide_->goal().x, guide_->goal().z));
        if (cut == way.size() - 1) {
            points.insert(points.end(), ahead.begin(), ahead.end());
            ahead.clear();
        }
    }
    if (opts.rush) {
        for (auto& p : points) p.hold = -1;
        for (auto& p : ahead) p.hold = -1;
    }
    if (opts.careful) {
        for (auto& p : points) p.precision = true;
        for (auto& p : ahead) p.precision = true;
    }
    if (ahead.size() > 255) ahead.resize(255);

    const double spd = (opts.careful ? (kSlowest * 0.5) : kSlowest) * std::min(1.0, opts.pace);
    const int frames_cap = std::min(
        10000,
        std::max(static_cast<int>(gone / spd), static_cast<int>(std::ceil(air_frames))) + kSpareFrames);
    const std::size_t ahead_len = ahead.size();
    points.insert(points.end(), ahead.begin(), ahead.end());

    std::string paced = (opts.pace != 1.0) ? ("pace=" + fmt_g(opts.pace) + " ") : "";
    std::string guard = early_stop_prefix(state.at.y, way, frames_cap, points);
    std::string cmd = "steer " + std::to_string(frames_cap) + " " + std::to_string(ahead_len) + " " +
                      paced + guard + format_steer_points(points);
    return std::make_pair(std::move(cmd), gone);
}

std::optional<Seeker::RunUpResult> Seeker::run_up(
    const btk::runtime::State& state, double back, double cells) {
    const auto way = guide_->ahead(state.at, state.ball, 4.0);
    GuidedOpts go;
    go.rush = true;
    const auto ah = guided(state, cells, go);
    if (way.size() < 2 || !ah.has_value()) return std::nullopt;
    const double dx = way.back().x - state.at.x;
    const double dz = way.back().z - state.at.z;
    double len = std::hypot(dx, dz);
    if (len == 0.0) len = 1.0;
    const btk::core::Vec3d behind{state.at.x - dx / len * back, state.at.y, state.at.z - dz / len * back};
    if (!supported(behind)) return std::nullopt;
    const int frames_cap = static_cast<int>(back / kSlowest) + kSpareFrames;
    return RunUpResult{
        "steer " + std::to_string(frames_cap) + " 0 " + fmt_2f(behind.x) + "," + fmt_2f(behind.z),
        ah->first,
        ah->second,
    };
}

std::optional<std::pair<std::string, std::string>> Seeker::run_back(SeekNode* node, double back) {
    std::vector<btk::core::Vec3d> places;
    double gone = 0.0;
    SeekNode* last = node;
    while (last->parent != nullptr && gone < back) {
        gone += btk::core::v_dist(last->state.at, last->parent->state.at);
        last = last->parent;
        places.push_back(last->state.at);
    }
    if (gone < back * 0.5) return std::nullopt;
    btk::runtime::State st = last->state;
    st.ball = node->state.ball;
    GuidedOpts go;
    go.rush = true;
    const auto ah = guided(st, gone + kRunOn, go);
    if (!ah.has_value()) return std::nullopt;
    std::vector<SteerPoint> pts;
    pts.reserve(places.size());
    for (const auto& p : places) pts.push_back(make_sp(p.x, p.z));
    const int frames_cap = static_cast<int>(gone / kSlowest) + kSpareFrames;
    return std::make_pair(
        "steer " + std::to_string(frames_cap) + " 0 " + format_steer_points(pts),
        ah->first);
}

std::vector<std::pair<std::string, std::string>> Seeker::pushes(const btk::runtime::State& state) {
    const auto& bodies = state.bodies();
    if (!bodies.has_value()) return {};
    struct NearBody { double dist; int body; std::string name; btk::core::Vec3d at; };
    std::vector<NearBody> near;
    for (const auto& [b, bs] : *bodies) {
        if (restless_.count(b) || bs.name.starts_with("Ball_")) continue;
        const double d = btk::core::v_dist(bs.position, state.at);
        if (d < kPushNear) near.push_back({d, b, bs.name, bs.position});
    }
    std::sort(near.begin(), near.end(), [](const NearBody& a, const NearBody& b) {
        if (a.dist != b.dist) return a.dist < b.dist;
        return a.body < b.body;
    });
    std::vector<std::pair<std::string, std::string>> out;
    const std::size_t lim = std::min<std::size_t>(near.size(), 3);
    constexpr int dirs[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
    for (std::size_t i = 0; i < lim; ++i) {
        const auto& nb = near[i];
        const bool loose_blocker = nb.name.starts_with("P_Ball_") || nb.name.starts_with("P_Box_");
        for (const auto& dir : dirs) {
            const int dx = dir[0], dz = dir[1];
            const btk::core::Vec3d run{nb.at.x - dx * kPushFrom, nb.at.y, nb.at.z - dz * kPushFrom};
            if (!(supported(run) || (loose_blocker && push_supported(run.x, run.y, run.z)))) continue;
            std::vector<SteerPoint> pts;
            pts.push_back(make_sp(run.x, run.z));
            SteerPoint target = make_sp(nb.at.x + dx * 2.0, nb.at.z + dz * 2.0);
            target.push = kPushFrames;
            pts.push_back(target);
            const int frames_cap = static_cast<int>(btk::core::v_dist(run, state.at) / kSlowest) + kSpareFrames + kPushFrames;
            char dir_buf[16];
            std::snprintf(dir_buf, sizeof(dir_buf), "%+d%+d", dx, dz);
            out.emplace_back(
                "push " + nb.name + "#" + std::to_string(nb.body) + " " + dir_buf,
                "steer " + std::to_string(frames_cap) + " 0 " + format_steer_points(pts));
            if (loose_blocker && (state.ball == "Stone" || state.ball == "Wood") &&
                (nb.at.x - state.at.x) * dx + (nb.at.z - state.at.z) * dz >= -2.0) {
                std::vector<SteerPoint> rpts;
                rpts.push_back(make_sp(run.x, run.z));
                SteerPoint rtarget = make_sp(nb.at.x + dx * 6.0, nb.at.z + dz * 6.0);
                rtarget.hold = -1;
                rpts.push_back(rtarget);
                const int rframes = static_cast<int>((btk::core::v_dist(run, state.at) + kPushFrom + 6.0) / kSlowest) + kSpareFrames;
                out.emplace_back(
                    "ram " + nb.name + "#" + std::to_string(nb.body) + " " + dir_buf,
                    "steer " + std::to_string(rframes) + " 0 " + format_steer_points(rpts));
            }
        }
    }
    return out;
}

std::vector<ObjectiveAction> Seeker::side_pushes(const btk::runtime::State& state) {
    const auto& bodies = state.bodies();
    const auto& turns = state.turns();
    if (!bodies.has_value() || !turns.has_value()) return {};
    std::vector<ObjectiveAction> out;
    for (const auto& [body, part] : parts_) {
        if (restless_.count(body)) continue;
        auto bit = bodies->find(body);
        auto tit = turns->find(body);
        if (bit == bodies->end() || tit == turns->end()) continue;
        const auto at = bit->second.position;
        if (btk::core::v_dist(at, state.at) > kPushArmReach) continue;
        const auto& corners = corners_of(body);
        if (!corners.has_value()) continue;
        double minx = 1e30, maxx = -1e30, minz = 1e30, maxz = -1e30;
        for (const auto& c : *corners) {
            const auto r = mul_row_3x3(c, tit->second);
            minx = std::min(minx, r.x); maxx = std::max(maxx, r.x);
            minz = std::min(minz, r.z); maxz = std::max(maxz, r.z);
        }
        const double sx = maxx - minx, sz = maxz - minz;
        const int along = (sx > sz) ? 0 : 2;
        const int across = 2 - along;
        const double span_along = (along == 0) ? sx : sz;
        const double span_across = (across == 0) ? sx : sz;
        if (span_along < kPushArmSpan || span_across > kPushFrom) continue;

        auto coord = [](btk::core::Vec3d& v, int idx) -> double& {
            return idx == 0 ? v.x : (idx == 1 ? v.y : v.z);
        };
        auto ccoord = [](const btk::core::Vec3d& v, int idx) -> double {
            return idx == 0 ? v.x : (idx == 1 ? v.y : v.z);
        };

        for (int side : {-1, 1}) {
            for (double offset : {0.23, 0.27}) {
                btk::core::Vec3d lane = at;
                coord(lane, along) = std::floor(ccoord(at, along) + side * span_along * offset) + 0.5;
                lane.y = state.at.y;
                for (int dir : {-1, 1}) {
                    btk::core::Vec3d start = lane, end = lane;
                    coord(start, across) = std::nearbyint(ccoord(at, across) - dir * (kPushFrom - 0.5));
                    coord(end, across) = std::nearbyint(ccoord(at, across) + dir * (kPushFrom - 0.5));
                    const double dist = btk::core::v_dist(start, state.at);
                    if (dist > kPushArmReach || !(supported(start) && supported(end))) continue;
                    const int frames_cap = static_cast<int>(dist / kSlowest) + kSpareFrames;
                    out.push_back(ObjectiveAction{
                        "push across " + part.name,
                        {
                            "steer " + std::to_string(frames_cap) + " 0 " + fmt_g(start.x) + "," + fmt_g(start.z),
                            "steer " + std::to_string(kPushArmThrough) + " 0 " + fmt_g(end.x) + "," + fmt_g(end.z) + ",,rush",
                            "step " + std::to_string(kPushArmSettle) + " 0",
                        },
                    });
                }
            }
        }
    }
    return out;
}

std::vector<std::string> Seeker::braced_rail(const btk::runtime::State& state) {
    const auto& ground = guide_->ways().ground;
    if (ground.rails.empty()) return {};
    return braced_rail_commands(ground, guide_->ahead(state.at, state.ball, 80.0));
}

std::vector<std::string> braced_rail_commands(const Terrain& ground,
                                              const std::vector<btk::core::Vec3d>& path) {
    auto rail = [&](int i, int j, double y) {
        return std::binary_search(ground.rails.begin(), ground.rails.end(), RailNode{i, j, y});
    };
    auto cell = [](double x) { return static_cast<int>(std::floor(x)); };
    auto beam = [&](const auto& p) { return rail(cell(p.x), cell(p.z), p.y); };
    std::size_t start = 0;
    while (start < path.size() && !beam(path[start])) ++start;
    if (start + 1 >= path.size()) return {};
    const auto& p = path[start];
    const double dx = path[start + 1].x - p.x, dz = path[start + 1].z - p.z;
    if (!((dx == 0 && std::abs(dz) == 1) || (dz == 0 && std::abs(dx) == 1))) return {};
    auto end = start;
    while (end + 1 < path.size() && beam(path[end + 1])) {
        ++end;
        if (path[end].x != p.x + dx * (end - start) || path[end].z != p.z + dz * (end - start)) return {};
    }
    if (end - start < 8 || end + 1 == path.size()) return {};
    const double along = (path[end + 1].x - p.x) * dx + (path[end + 1].z - p.z) * dz;
    if (along <= end - start) return {};
    for (double side : {1.0, -1.0}) {
        const double nx = -side * dz, nz = side * dx;
        bool exits = false;
        for (auto k = end + 1; k < std::min(end + 7, path.size()); ++k)
            if ((path[k].x - p.x) * nx + (path[k].z - p.z) * nz >= kBallUp) exits = true;
        if (!exits) continue;
        bool guarded = true;
        for (auto k = start; k <= end; ++k) {
            const auto& pt = path[k];
            const int i = cell(pt.x + nx * kBallUp), j = cell(pt.z + nz * kBallUp);
            bool found = false;
            for (double h : ground.layers_at(i, j))
                if (std::abs(h - pt.y - 2 * kBallUp) <= 1 && rail(i, j, h)) found = true;
            if (!found) { guarded = false; break; }
        }
        if (!guarded) continue;
        const auto& prev = path[start ? start - 1 : 0];
        auto a = make_sp(prev.x, prev.z);
        auto b = make_sp(p.x + along * dx + 5 * nx, p.z + along * dz + 5 * nz);
        a.hold = b.hold = -1;
        return {"steer " + std::to_string(kWaitFrames) + " 0 " + format_steer_points({a, b}),
                "step " + std::to_string(2 * kSettleStep) + " 0"};
    }
    return {};
}

std::vector<ObjectiveAction> Seeker::wait_crossings(const btk::runtime::State& state) {
    if (oscillators_.empty() || state.ball.empty()) return {};
    const auto way = guide_->ahead(state.at, becoming(state), 36.0);
    if (way.size() < 2) return {};
    std::vector<ObjectiveAction> out;
    for (const auto& [body, osc] : oscillators_) {
        if (btk::core::v_dist(state.at, osc.center) > kPhaseNear) continue;
        auto bit = began_.find(body);
        if (bit == began_.end() || bit->second.name.empty() || bit->second.name.starts_with("Ball_")) continue;
        std::size_t near_i = 0;
        double best_d = btk::core::v_dist(way[0], osc.center);
        for (std::size_t i = 1; i < way.size(); ++i) {
            const double d = btk::core::v_dist(way[i], osc.center);
            if (d < best_d) { best_d = d; near_i = i; }
        }
        if (best_d > kWaitPathNear) continue;
        btk::core::Vec3d stand = way[0];
        const double stand_r = std::max(5.0, osc.half_span + 2.0);
        for (std::size_t i = near_i + 1; i-- > 0;) {
            if (std::hypot(way[i].x - osc.center.x, way[i].z - osc.center.z) >= stand_r) {
                stand = way[i];
                break;
            }
        }
        btk::core::Vec3d past = way.back();
        const double past_r = std::max(8.0, osc.half_span + 5.0);
        for (std::size_t i = near_i; i < way.size(); ++i) {
            if (std::hypot(way[i].x - osc.center.x, way[i].z - osc.center.z) >= past_r) {
                past = way[i];
                break;
            }
        }
        if (std::hypot(past.x - stand.x, past.z - stand.z) < 4.0) continue;
        const double reach = std::max(1.0, std::min(2.5, 0.3 * osc.half_span));
        for (const auto& [side, tag] : std::array<std::pair<double, const char*>, 2>{{{-0.85, "-"}, {0.85, "+"}}}) {
            const double wx = osc.center.x + side * osc.half_span * osc.axis.x;
            const double wz = osc.center.z + side * osc.half_span * osc.axis.z;
            SteerPoint p0 = make_sp(stand.x, stand.z);
            p0.wait = SteerWait{bit->second.name, wx, wz, reach};
            SteerPoint p1 = make_sp(past.x, past.z);
            p1.hold = -1;
            out.push_back(ObjectiveAction{
                "wait " + bit->second.name + "#" + std::to_string(body) + tag,
                {"steer " + std::to_string(kWaitFrames) + " 0 " + format_steer_points({p0, p1})},
            });
        }
    }
    return out;
}

Seeker::LookaheadInfo Seeker::lookahead_scan(
    const btk::runtime::State& state, bool need_first_hard, bool need_mech) {
    const double need = std::max({
        kNarrowLookahead,
        need_first_hard ? 32.0 : 0.0,
        need_mech ? 20.0 : 0.0,
    });
    LookaheadInfo info;
    auto tr = guide_->trace_from(state.at, state.ball, need);
    const auto& kinds = guide_->ways().kinds;
    for (std::size_t i = 0; i < tr.steps.size(); ++i) {
        const double gone = tr.cum[i];
        const auto& sk = kinds[tr.steps[i].kind_id];
        const StepTag base = (sk.tag == StepTag::Grade) ? sk.inner_tag : sk.tag;
        if (!info.narrow && gone < kNarrowLookahead &&
            (base == StepTag::RollBeam || base == StepTag::RollNarrow)) {
            info.narrow = true;
        }
        if (need_mech) {
            if (!info.seesaw && gone < 20.0 && base == StepTag::Ride && sk.detail == "P_Modul_30_Wippe") {
                info.seesaw = true;
            }
            if (!info.blocker && gone < 16.0 &&
                (base == StepTag::Push || base == StepTag::Ride) &&
                (sk.detail.starts_with("P_Ball_") || sk.detail.starts_with("P_Box_"))) {
                info.blocker = true;
            }
        }
        if (need_first_hard && !std::isfinite(info.first_dist) && gone < 32.0 &&
            sk.tag != StepTag::RollOpen) {
            info.first_dist = gone;
            info.first_kind = sk;
        }
    }
    return info;
}

std::vector<Seeker::OptionRec> Seeker::options(SeekNode* node) {
    const auto& state = node->state;
    int turn = node->rounds;
    guide_ = node->guide;
    std::vector<OptionRec> found;

    if (!racing_) {
        const auto spot = make_spot(state);
        const int sp_count = spots_[spot];
        turn += sp_count / kSpotTurns;
        spots_[spot] = sp_count + 1;
    }

    if (racing_) {
        if (turn == 0) {
            for (const auto& rs : kRaceSpecs) {
                GuidedOpts go;
                go.rush = rs.rush;
                go.tight = rs.tight;
                go.pace = rs.pace;
                if (auto made = guided(state, rs.cells, go)) {
                    found.push_back(OptionRec{rs.label, {made->first}, made->second, "", ""});
                }
            }
            return found;
        }
        --turn;
        if (turn == 0) {
            const auto cur_moved = moved(state);
            double best_d = kSeedNear;
            std::optional<std::size_t> best_n;
            for (std::size_t n = 0; n < seeded_.size(); ++n) {
                const auto* a = seeded_[n].first;
                if (a->state.ball != state.ball) continue;
                const double d = btk::core::v_dist(a->state.at, state.at);
                if (d < best_d && moved(a->state) == cur_moved) {
                    best_d = d;
                    best_n = n;
                }
            }
            if (best_n.has_value()) {
                const auto* before = seeded_[*best_n].second;
                found.push_back(OptionRec{"as before: " + before->label, before->commands, 0.0, "", ""});
            }
        }
    } else if (objective_.has_value() && node->rounds == 0) {
        for (auto& act : objective_actions(*objective_, state)) {
            found.push_back(OptionRec{std::move(act.label), std::move(act.commands), 0.0, "", ""});
        }
    }

    auto emit_guided = [&](const std::string& label, double cells, const std::string& family, const GuidedOpts& go) {
        if (auto made = guided(state, cells, go)) {
            std::string ak = family.empty() ? "" : guide_->ahead_kind(state.at, state.ball, cells).book_key();
            found.push_back(OptionRec{label, {made->first}, made->second, family, std::move(ak)});
        }
    };

    const bool need_mech = !racing_ && node->rounds == 0;
    LookaheadInfo la;
    if (!racing_) {
        la = lookahead_scan(state, turn == 0 || turn == 1, need_mech);
    } else if (turn == 0 || turn == 1) {
        auto fh = guide_->first_hard(state.at, state.ball, 32.0);
        la.first_dist = fh.first;
        la.first_kind = std::move(fh.second);
    }

    if (turn == 0 || turn == 1) {
        const auto& book = guide_->book();
        const std::string roll_open_key = StepKind::simple(StepTag::RollOpen).book_key();
        const std::string first_hard_key = la.first_kind.book_key();
        auto ahead_key_fast = [&](double cells) -> const std::string& {
            return (la.first_dist < cells) ? first_hard_key : roll_open_key;
        };

        std::vector<AlongSpec> ranked(kAlong.begin(), kAlong.end());
        std::stable_sort(ranked.begin(), ranked.end(), [&](const AlongSpec& a, const AlongSpec& b) {
            const double sa = -std::sqrt(a.cells) * book.chance(state.ball, ahead_key_fast(a.cells), a.family);
            const double sb = -std::sqrt(b.cells) * book.chance(state.ball, ahead_key_fast(b.cells), b.family);
            return sa < sb;
        });
        if (la.narrow) {
            std::vector<AlongSpec> nr(kCarefulAlong.begin(), kCarefulAlong.end());
            for (const auto& s : ranked) {
                if (std::string_view(s.family) != "careful") nr.push_back(s);
            }
            ranked = std::move(nr);
        }
        const std::size_t beg = (turn == 0) ? 0 : std::min<std::size_t>(4, ranked.size());
        const std::size_t end = (turn == 0) ? std::min<std::size_t>(4, ranked.size()) : ranked.size();
        for (std::size_t idx = beg; idx < end; ++idx) {
            const auto& sp = ranked[idx];
            if (std::string_view(sp.family) == "runup") {
                if (auto made = run_up(state, sp.back, sp.cells)) {
                    found.push_back(OptionRec{
                        "run up " + fmt_g(sp.cells),
                        {made->back_cmd, made->ahead_cmd},
                        made->cells,
                        sp.family,
                        ahead_key_fast(sp.cells),
                    });
                }
                continue;
            }
            GuidedOpts go;
            go.rush = sp.rush;
            go.aside = sp.aside;
            go.stop = sp.stop;
            go.careful = sp.careful;
            if (auto made = guided(state, sp.cells, go)) {
                std::string label;
                if (sp.aside != 0.0) {
                    label = "go " + fmt_g(sp.cells) + " aside " + fmt_signed_g(sp.aside);
                } else {
                    label = std::string(sp.family) + " " + fmt_g(sp.cells);
                }
                found.push_back(OptionRec{
                    std::move(label), {made->first}, made->second, sp.family, ahead_key_fast(sp.cells)});
            }
        }
        if (la.narrow && turn == 0 && state.speed() > 0.20) {
            GuidedOpts go;
            go.careful = true;
            go.pace = 0.65;
            emit_guided("careful 24 slow", 24.0, "careful", go);
        }
        if (la.first_kind.tag == StepTag::Lift && state.ball == "Paper" && turn == 1) {
            for (double lc : {-1.0, 0.0, 1.2}) {
                GuidedOpts go;
                go.rush = true;
                go.lift_clearance = lc;
                emit_guided("lift glide " + fmt_signed_1f(lc), 32.0, "rush", go);
            }
        }
    } else if (turn == 2 || turn == 3) {
        const int frames_step = (turn == 2) ? 30 : 60;
        for (int k : kKeys) {
            found.push_back(OptionRec{
                "keys " + std::to_string(k) + " " + std::to_string(frames_step),
                {"step " + std::to_string(frames_step) + " " + std::to_string(k)},
                0.0, "", "",
            });
        }
        if (turn == 2) {
            for (auto& [lbl, cmd] : pushes(state)) {
                found.push_back(OptionRec{std::move(lbl), {std::move(cmd)}, 0.0, "", ""});
            }
        } else {
            for (int w : {60, 150}) {
                found.push_back(OptionRec{"wait " + std::to_string(w), {"step " + std::to_string(w) + " 0"}, 0.0, "", ""});
            }
        }
        const std::size_t rb_beg = (turn == 2) ? 0 : 2;
        const std::size_t rb_end = (turn == 2) ? 2 : 4;
        for (std::size_t ri = rb_beg; ri < rb_end; ++ri) {
            if (auto made = run_back(node, kRunBack[ri])) {
                found.push_back(OptionRec{
                    "run back " + fmt_g(kRunBack[ri]),
                    {made->first, made->second},
                    0.0, "", "",
                });
            }
        }
    } else {
        constexpr std::array<double, 6> kPaperLc = {-1.0, 0.0, 1.2, 1.7, 2.5, 3.4};
        constexpr std::array<double, 3> kNarrowPace = {0.65, 0.85, 1.0};
        for (int idx = 0; idx < 6; ++idx) {
            if (la.narrow && idx < 3) {
                const double cells = 8.0 + u01(rng_) * 28.0;
                const double offset = -0.8 + u01(rng_) * 1.6;
                const double aside_pick = choice(rng_, 3) == 2 ? offset : 0.0;
                const double pace = kNarrowPace[choice(rng_, 3)];
                GuidedOpts go;
                go.careful = true;
                go.aside = aside_pick;
                go.pace = pace;
                emit_guided(
                    "careful " + fmt_0f(cells) + " aside " + fmt_signed_1f(aside_pick) + " pace " + fmt_g(pace),
                    cells, "", go);
                continue;
            }
            const double cells = 4.0 + u01(rng_) * 36.0;
            const double offset = -3.0 + u01(rng_) * 6.0;
            const double aside = choice(rng_, 2) == 0 ? 0.0 : offset;
            const bool rush = u01(rng_) < 0.4;
            GuidedOpts go;
            go.rush = rush;
            go.aside = aside;
            if (state.ball == "Paper") go.lift_clearance = kPaperLc[idx];
            emit_guided(
                "go " + fmt_0f(cells) + " aside " + fmt_signed_1f(aside) + (rush ? " rush" : ""),
                cells, "", go);
        }
        const double back = 15.0 + u01(rng_) * 105.0;
        if (auto made = run_back(node, back)) {
            found.push_back(OptionRec{"run back " + fmt_0f(back), {made->first, made->second}, 0.0, "", ""});
        }
        for (int k = 0; k < 6; ++k) {
            const int key = kKeys[choice(rng_, kKeys.size())];
            const int fr = 10 + static_cast<int>(choice(rng_, 81));
            found.push_back(OptionRec{
                "keys " + std::to_string(key) + " " + std::to_string(fr),
                {"step " + std::to_string(fr) + " " + std::to_string(key)},
                0.0, "", "",
            });
        }
    }

    if (need_mech) {
        if (la.narrow || node == root_) {
            auto crossing = braced_rail(state);
            if (!crossing.empty()) found.push_back(OptionRec{"brace rail", std::move(crossing), 0.0, "", ""});
        }
        for (auto& act : wait_crossings(state)) {
            found.push_back(OptionRec{std::move(act.label), std::move(act.commands), 0.0, "", ""});
        }
        if (la.seesaw) {
            GuidedOpts g1; g1.careful = true; g1.pace = 0.75;
            emit_guided("seesaw 28", 28.0, "careful", g1);
            GuidedOpts g2; g2.pace = 0.65;
            emit_guided("seesaw 24 go", 24.0, "go", g2);
        }
        if (la.blocker) {
            for (auto& [lbl, cmd] : pushes(state)) {
                found.push_back(OptionRec{std::move(lbl), {std::move(cmd)}, 0.0, "", ""});
            }
        }
    }
    if (!racing_ && guide_->ways().terrain_search && node->rounds == 0 &&
        (state.ball == "Wood" || state.ball == "Stone")) {
        for (auto& act : side_pushes(state)) {
            found.push_back(OptionRec{std::move(act.label), std::move(act.commands), 0.0, "", ""});
        }
    }
    return found;
}

// ---------------------------------------------------------------------------
// Tree & PoolSim lifecycle
// ---------------------------------------------------------------------------

std::shared_ptr<PoolSim> Seeker::sim_of(SeekNode* node) {
    if (!node->sim) {
        auto sim = sim_of(node->parent)->fork();
        if (node->commands.size() > 1) {
            sim->run_many(node->commands);
        } else if (node->commands.size() == 1) {
            sim->run(node->commands[0]);
        }
        node->sim = std::move(sim);
    }
    return node->sim;
}

void Seeker::let_go() {
    std::unordered_set<SeekNode*> protected_set(arrivals_.begin(), arrivals_.end());
    std::vector<SeekNode*> live;
    for (const auto& [_, n] : nodes_) {
        if (n->sim && n != root_ && n != best_ && !protected_set.count(n)) {
            live.push_back(n);
        }
    }
    if (static_cast<int>(live.size()) <= kMaxLiveSims) return;
    std::sort(live.begin(), live.end(), [&](const SeekNode* a, const SeekNode* b) {
        return worth(a) < worth(b);
    });
    std::unordered_set<SeekNode*> anchors;
    const std::size_t half = std::min<std::size_t>(live.size(), kMaxLiveSims / 2);
    for (std::size_t i = 0; i < half; ++i) {
        SeekNode* cur = live[i]->parent;
        while (cur && cur != root_) {
            if (cur->depth % kAnchorEvery == 0 && cur->sim) anchors.insert(cur);
            cur = cur->parent;
        }
    }
    const std::size_t excess = live.size() - static_cast<std::size_t>((kMaxLiveSims * 3) / 4);
    std::vector<SeekNode*> evict;
    evict.reserve(live.size());
    for (auto it = live.rbegin(); it != live.rend(); ++it) {
        if (!anchors.count(*it)) evict.push_back(*it);
    }
    if (evict.size() < excess) {
        for (auto it = live.rbegin(); it != live.rend(); ++it) {
            if (anchors.count(*it)) evict.push_back(*it);
        }
    }
    std::vector<std::shared_ptr<PoolSim>> closing;
    closing.reserve(excess);
    for (std::size_t i = 0; i < excess && i < evict.size(); ++i) {
        closing.push_back(std::move(evict[i]->sim));
    }
    close_sims_vec(closing, false);
}

std::vector<SeekNode*> Seeker::take(int limit) {
    if (limit < 0) limit = turn_;
    std::vector<SeekNode*> taken;
    std::unordered_set<SeekNode*> taken_set;
    while (!queue_.empty() && static_cast<int>(taken.size()) < limit) {
        const auto item = queue_.top();
        queue_.pop();
        SeekNode* node = item.node;
        if (!node->held || node->spent || taken_set.count(node)) continue;
        if (racing_ && hopeless(node)) continue;
        fit_guide(node);
        if (node->version != node->guide->version()) ask(node);
        if (worth(node) > item.worth + 1e-6) {
            push_node(node);
            continue;
        }
        taken.push_back(node);
        taken_set.insert(node);
    }
    return taken;
}

bool Seeker::stirring(
    const btk::runtime::State& before,
    const btk::runtime::State& after,
    const std::set<int>* restless_override) {
    if (parts_.empty()) return false;
    const auto nb_b = before.non_ball_bodies_key();
    const auto nb_a = after.non_ball_bodies_key();
    if (nb_b.has_value() && nb_a.has_value() && *nb_b == *nb_a) return false;
    const auto& skip = restless_override ? *restless_override : restless_;
    if (!stir_parts_ready_) {
        stir_parts_.clear();
        for (const auto& [body, part] : parts_) {
            const auto pk = part_kind(part.name);
            if (pk != "P_Modul_29_Platte") {
                stir_parts_.emplace_back(body, pk == "P_Modul_30_Wippe");
            }
        }
        stir_parts_ready_ = true;
    }
    const auto& bb = before.bodies();
    const auto& ab = after.bodies();
    if (!bb.has_value() || !ab.has_value()) return false;
    const std::map<int, btk::runtime::BodyAxes>* bt_ptr = nullptr;
    const std::map<int, btk::runtime::BodyAxes>* at_ptr = nullptr;
    bool turns_loaded = false;

    const double far_sq = 120.0 * 120.0;
    const double wippe_sq = 12.0 * 12.0;
    const double stir_pos_sq = kStirPos * kStirPos;
    for (const auto& [body, is_wippe] : stir_parts_) {
        if (skip.count(body)) continue;
        auto ia = bb->find(body);
        auto ib = ab->find(body);
        if (ia == bb->end() || ib == ab->end()) continue;
        const auto& pa = ia->second.position;
        const auto& pb = ib->second.position;
        const double da_sq = dist_sq(after.at, pb);
        if (da_sq > far_sq && dist_sq(before.at, pa) > far_sq) continue;
        if (is_wippe && da_sq < wippe_sq) continue;
        if (dist_sq(pa, pb) > stir_pos_sq) return true;
        if (!turns_loaded) {
            turns_loaded = true;
            if (const auto& t = before.turns(); t.has_value()) bt_ptr = &(*t);
            if (const auto& t = after.turns(); t.has_value()) at_ptr = &(*t);
        }
        if (bt_ptr && at_ptr) {
            auto ta = bt_ptr->find(body);
            auto tb = at_ptr->find(body);
            if (ta != bt_ptr->end() && tb != at_ptr->end()) {
                for (int k = 0; k < 9; ++k) {
                    if (std::abs(ta->second[k] - tb->second[k]) > kStirTurn) return true;
                }
            }
        }
    }
    return false;
}

void Seeker::by_itself(SeekNode* parent, SeekNode* node) {
    // Elements in node->key.moved not in parent->key.moved
    const auto& pm = parent->key.moved.entries;
    for (const auto& me : node->key.moved.entries) {
        if (std::binary_search(pm.begin(), pm.end(), me)) continue;
        auto bit = began_.find(me.body);
        if (bit == began_.end()) continue;
        const double far = std::min(
            btk::core::v_dist(bit->second.position, parent->state.at),
            btk::core::v_dist(bit->second.position, node->state.at));
        if (me.tag != MovedEntry::Tag::Gone && far > 120.0 &&
            !switches_.count(me.body) && !pushers_.count(me.body)) {
            restless_.insert(me.body);
        } else if (far > kPushNear) {
            auto& seen = wandered_[me.body];
            seen.insert(me);
            if (static_cast<int>(seen.size()) > kWanders) {
                restless_.insert(me.body);
            }
        }
    }
}

bool Seeker::arrived(const btk::runtime::State& state) const {
    if (objective_.has_value() && objective_reached(*objective_, state)) return true;
    if (state.finished) {
        return objective_.has_value() || base_->ball_allowed_at_goal(state.ball);
    }
    if (state.checkpoints > root_->state.checkpoints) {
        return objective_.has_value() || base_->ball_allowed_at_goal(state.ball);
    }
    return false;
}

SeekNode* Seeker::end_attempt(
    TryRec& attempt, std::vector<std::shared_ptr<PoolSim>>* discard) {
    const auto& state = attempt.sim->state();
    SeekNode* parent = attempt.parent;
    frames += state.frame - parent->state.frame;
    const auto& was = parent->state;
    guide_ = parent->guide;

    if (racing_) return end_race(attempt, discard);

    auto drop_sim = [&](std::shared_ptr<PoolSim>& sim) {
        if (!sim) return;
        if (discard) discard->push_back(std::move(sim));
        else { sim->close(); sim.reset(); }
    };
    auto learn = [&](double failed, bool got_on, const char* outcome,
                     const std::optional<btk::core::Vec3d>& ended = std::nullopt) {
        parent->came[outcome] += 1;
        if (attempt.way > 0.0) {
            guide_->learn(was.at, was.ball, attempt.way + kTailCells, ended.value_or(state.at), failed);
        }
        if (!attempt.family.empty()) {
            guide_->book_mut().record_option(was.ball, attempt.ahead_key, attempt.family, got_on);
        }
    };

    if (state.deaths > root_->state.deaths) {
        learn(kDeathBlame, false, "lost", state.grounded.value_or(state.at));
        drop_sim(attempt.sim);
        return nullptr;
    }

    SeekNode* node = make_node(parent, attempt.label, attempt.commands, state, attempt.sim);
    by_itself(parent, node);
    node->done = arrived(state);

    if (objective_.has_value() && std::holds_alternative<LowerStack>(*objective_) &&
        !node->done && state.bodies().has_value()) {
        const auto& ls = std::get<LowerStack>(*objective_);
        if (stack_crate_id_ == -2) {
            stack_crate_id_ = -1;
            if (const auto& rb = root_->state.bodies(); rb.has_value()) {
                for (const auto& [b, bs] : *rb) {
                    if (bs.name.starts_with("P_Modul_34_Kiste") &&
                        std::hypot(bs.position.x - ls.crate.x, bs.position.z - ls.crate.z) < 2.5 &&
                        std::abs(bs.position.y - ls.crate.y) < 3.0) {
                        stack_crate_id_ = b;
                        break;
                    }
                }
            }
        }
        if (stack_crate_id_ >= 0) {
            const auto& bodies = *state.bodies();
            auto cit = bodies.find(stack_crate_id_);
            auto sit = bodies.find(ls.stone);
            const bool crate_cleared = (cit == bodies.end()) ||
                std::hypot(cit->second.position.x - ls.crate.x, cit->second.position.z - ls.crate.z) >= 6.0;
            if (crate_cleared && sit != bodies.end() && ls.start.y - sit->second.position.y < 2.0) {
                ++wedged_count_;
                wedged_parents_.insert(parent->key);
            }
        }
    }

    if (!objective_.has_value() && !node->done && state.checkpoints > root_->state.checkpoints) {
        learn(kStallBlame, false, "wrong ball");
        node->sim.reset();
        drop_sim(attempt.sim);
        return nullptr;
    }

    auto hit = nodes_.find(node->key);
    SeekNode* holder = (hit != nodes_.end()) ? hit->second : nullptr;
    bool keeps = false;
    if (holder == nullptr) {
        keeps = false;
    } else if (holder->done != node->done) {
        keeps = holder->done;
    } else if (node->key.is_fast_slot() && holder != root_ &&
               node->aligned > holder->aligned + kSpeedBetter &&
               state.frame <= holder->state.frame + kFastFrameMargin) {
        keeps = false;
    } else {
        keeps = holder->state.frame <= state.frame + (node->done ? 0 : kBetterFrames);
    }

    if (keeps || holder == root_) {
        const bool stalled = (node->key == parent->key);
        learn(stalled ? kStallBlame : 0.0, !stalled, stalled ? "stayed" : "no sooner");
        node->sim.reset();
        drop_sim(attempt.sim);
        return nullptr;
    }

    learn(0.0, true, "new");
    if (holder != nullptr) {
        holder->held = false;
        if (holder->sim && holder != root_) {
            drop_sim(holder->sim);
        }
    }
    nodes_[node->key] = node;
    return node;
}

bool Seeker::hopeless(SeekNode* node) {
    Guide& g = node->guide ? *node->guide : *guide_;
    const double dist = g.min_distance(node->state.at);
    const double least = dist / kRaceFastest;
    const double slack = (goal_pool_ > 1 && dist < kExitBbDist) ? static_cast<double>(kExitBbMargin) : 0.0;
    return static_cast<double>(node->state.frame) + least >= static_cast<double>(best_->state.frame) + slack;
}

bool Seeker::race_beats(const SeekNode* node, const SeekNode* holder) noexcept {
    const int f_new = node->state.frame, f_old = holder->state.frame;
    if (f_new < f_old - kRaceFrameDominate) return true;
    if (f_new < f_old - kRaceBetter && node->aligned >= holder->aligned - kRaceSpeedBetter) return true;
    if (f_new <= f_old && node->aligned >= holder->aligned + kRaceSpeedBetter) return true;
    return false;
}

void Seeker::record_arrival(SeekNode* node, std::vector<std::shared_ptr<PoolSim>>* discard) {
    auto drop_sim = [&](std::shared_ptr<PoolSim>& sim) {
        if (!sim) return;
        if (discard) discard->push_back(std::move(sim));
        else { sim->close(); sim.reset(); }
    };
    const int limit = best_->state.frame + kExitFrameMargin;
    const std::size_t cap = static_cast<std::size_t>(std::max(goal_pool_ * 2, 6));
    std::vector<SeekNode*> kept;
    for (SeekNode* prev : arrivals_) {
        if (prev == best_ || prev->state.frame <= limit) {
            kept.push_back(prev);
        } else if (prev->sim) {
            auto it = nodes_.find(prev->key);
            if (it == nodes_.end() || it->second != prev) drop_sim(prev->sim);
        }
    }
    if (node != best_ && node->state.frame > limit) {
        drop_sim(node->sim);
        arrivals_ = std::move(kept);
        return;
    }
    if (std::find(kept.begin(), kept.end(), node) == kept.end()) kept.push_back(node);
    if (kept.size() <= cap) {
        arrivals_ = std::move(kept);
        return;
    }

    std::vector<SeekNode*> selected;
    std::unordered_set<SeekNode*> seen;
    if (std::find(kept.begin(), kept.end(), best_) != kept.end()) {
        selected.push_back(best_);
        seen.insert(best_);
    }
    auto by_frame = kept;
    std::sort(by_frame.begin(), by_frame.end(), [](const SeekNode* a, const SeekNode* b) {
        if (a->state.frame != b->state.frame) return a->state.frame < b->state.frame;
        return a->state.speed() > b->state.speed();
    });
    std::set<std::string> seen_balls;
    for (const SeekNode* n : selected) seen_balls.insert(n->state.ball);
    for (SeekNode* cand : by_frame) {
        if (selected.size() >= cap) break;
        if (!seen.count(cand) && !seen_balls.count(cand->state.ball)) {
            selected.push_back(cand);
            seen.insert(cand);
            seen_balls.insert(cand->state.ball);
        }
    }
    auto by_speed = kept;
    std::sort(by_speed.begin(), by_speed.end(), [](const SeekNode* a, const SeekNode* b) {
        if (a->state.speed() != b->state.speed()) return a->state.speed() > b->state.speed();
        return a->state.frame < b->state.frame;
    });
    for (SeekNode* cand : by_speed) {
        if (selected.size() >= cap) break;
        if (seen.count(cand)) continue;
        bool too_close = false;
        for (const SeekNode* other : selected) {
            if (other->state.ball == cand->state.ball &&
                std::abs(other->state.frame - cand->state.frame) <= 4 &&
                btk::core::v_dist(other->state.at, cand->state.at) < 1.2 &&
                btk::core::v_dist(other->state.velocity, cand->state.velocity) < 0.08) {
                too_close = true;
                break;
            }
        }
        if (!too_close) {
            selected.push_back(cand);
            seen.insert(cand);
        }
    }
    for (SeekNode* cand : by_frame) {
        if (selected.size() >= cap) break;
        if (!seen.count(cand)) { selected.push_back(cand); seen.insert(cand); }
    }
    for (SeekNode* cand : kept) {
        if (!seen.count(cand) && cand->sim) {
            auto it = nodes_.find(cand->key);
            if (it == nodes_.end() || it->second != cand) drop_sim(cand->sim);
        }
    }
    arrivals_ = std::move(selected);
}

std::vector<SeekNode*> Seeker::select_exits(
    int count, const std::optional<std::pair<double, double>>& next_dir) const {
    std::vector<SeekNode*> pool;
    for (SeekNode* n : arrivals_) if (n->sim) pool.push_back(n);
    if (best_ && best_->sim && std::find(pool.begin(), pool.end(), best_) == pool.end()) {
        pool.insert(pool.begin(), best_);
    }
    if (pool.empty() || count <= 0) return {};
    if (count == 1) {
        return {*std::min_element(pool.begin(), pool.end(), [](const SeekNode* a, const SeekNode* b) {
            return a->state.frame < b->state.frame;
        })};
    }
    auto exit_proj = [&](const SeekNode* n) {
        if (!next_dir.has_value()) return n->state.speed();
        return n->state.velocity.x * next_dir->first + n->state.velocity.z * next_dir->second;
    };
    auto ord_frame = pool;
    std::sort(ord_frame.begin(), ord_frame.end(), [&](const SeekNode* a, const SeekNode* b) {
        if (a->state.frame != b->state.frame) return a->state.frame < b->state.frame;
        return exit_proj(a) > exit_proj(b);
    });
    std::vector<SeekNode*> chosen{ord_frame[0]};
    std::unordered_set<SeekNode*> seen{ord_frame[0]};
    std::set<std::string> seen_balls{ord_frame[0]->state.ball};
    for (std::size_t i = 1; i < ord_frame.size() && static_cast<int>(chosen.size()) < count; ++i) {
        if (!seen_balls.count(ord_frame[i]->state.ball)) {
            chosen.push_back(ord_frame[i]);
            seen.insert(ord_frame[i]);
            seen_balls.insert(ord_frame[i]->state.ball);
        }
    }
    auto ord_vel = pool;
    std::sort(ord_vel.begin(), ord_vel.end(), [&](const SeekNode* a, const SeekNode* b) {
        const double pa = exit_proj(a), pb = exit_proj(b);
        if (pa != pb) return pa > pb;
        return a->state.frame < b->state.frame;
    });
    for (SeekNode* cand : ord_vel) {
        if (static_cast<int>(chosen.size()) >= count) break;
        if (seen.count(cand)) continue;
        const double cproj = exit_proj(cand);
        bool dominated = false, distinct = true;
        for (const SeekNode* other : chosen) {
            if (other->state.ball == cand->state.ball && other->state.frame <= cand->state.frame &&
                exit_proj(other) >= cproj - 0.08) {
                dominated = true;
                break;
            }
            if (other->state.ball == cand->state.ball && std::abs(cproj - exit_proj(other)) < 0.08) {
                distinct = false;
            }
        }
        if (!dominated && distinct) {
            chosen.push_back(cand);
            seen.insert(cand);
        }
    }
    return chosen;
}

SeekNode* Seeker::end_race(
    TryRec& attempt, std::vector<std::shared_ptr<PoolSim>>* discard) {
    const auto& state = attempt.sim->state();
    const auto& was = attempt.parent->state;
    auto drop_sim = [&](std::shared_ptr<PoolSim>& sim) {
        if (!sim) return;
        if (discard) discard->push_back(std::move(sim));
        else { sim->close(); sim.reset(); }
    };
    auto learn = [&](double failed, const std::optional<btk::core::Vec3d>& ended = std::nullopt) {
        if (attempt.way > 0.0) {
            guide_->learn(was.at, was.ball, attempt.way + kTailCells, ended.value_or(state.at), failed);
        }
    };

    if (state.deaths > root_->state.deaths) {
        learn(kDeathBlame, state.grounded.value_or(state.at));
        drop_sim(attempt.sim);
        return nullptr;
    }
    SeekNode* node = make_node(attempt.parent, attempt.label, attempt.commands, state, attempt.sim);
    learn(node->key == attempt.parent->key ? kStallBlame : 0.0);
    if (arrived(state)) {
        node->done = true;
        if (goal_pool_ > 1) {
            if (state.frame < best_->state.frame) best_ = node;
            record_arrival(node, discard);
        } else if (state.frame < best_->state.frame) {
            if (best_->sim) {
                auto it = nodes_.find(best_->key);
                if (it == nodes_.end() || it->second != best_) drop_sim(best_->sim);
            }
            best_ = node;
        } else {
            node->sim.reset();
            drop_sim(attempt.sim);
        }
        return nullptr;
    }
    auto hit = nodes_.find(node->key);
    SeekNode* holder = (hit != nodes_.end()) ? hit->second : nullptr;
    if (hopeless(node) || (holder != nullptr && (holder == root_ || !race_beats(node, holder)))) {
        node->sim.reset();
        drop_sim(attempt.sim);
        return nullptr;
    }
    if (holder != nullptr) {
        holder->held = false;
        drop_sim(holder->sim);
    }
    nodes_[node->key] = node;
    return node;
}

// ---------------------------------------------------------------------------
// Progress, stagnation, doomed detection
// ---------------------------------------------------------------------------

void Seeker::record_crashed(SeekNode* node, int count) {
    if (!racing_) node->came["crashed"] += count;
}

bool Seeker::stack_wedged() const noexcept {
    return wedged_count_ >= 12 && wedged_parents_.size() >= 4;
}

bool Seeker::check_stagnant() {
    if (racing_ || nodes_.empty()) return false;
    const std::size_t cur_nodes = nodes_.size();
    double best_left = std::numeric_limits<double>::infinity();
    for (const auto& [_, n] : nodes_) best_left = std::min(best_left, n->left);

    if (objective_.has_value()) {
        if (tries >= 1800 && tries - stag_tries_ >= 900) {
            if (cur_nodes <= stag_nodes_ + 6 && best_left >= stag_best_left_ - 5.0) {
                stagnant = true;
                return true;
            }
            stag_tries_ = tries;
            stag_nodes_ = cur_nodes;
            stag_best_left_ = std::min(stag_best_left_, best_left);
        } else if (stag_tries_ == 0 && tries >= 900) {
            stag_tries_ = tries;
            stag_nodes_ = cur_nodes;
            stag_best_left_ = best_left;
        }
    }
    if (plateau_tries_ > 0 && !objective_.has_value()) {
        const auto g = base_->goal();
        double best_d = std::numeric_limits<double>::infinity();
        for (const auto& [_, n] : nodes_) best_d = std::min(best_d, btk::core::v_dist(n->state.at, g));
        const int growth = static_cast<int>(cur_nodes) - static_cast<int>(stag_prev_nodes_);
        if (best_d < stag_best_dist_ - 8.0 || best_left < stag_best_left_ - 25.0) {
            if (best_d < stag_best_dist_ - 8.0) stag_best_dist_ = best_d;
            if (best_left < stag_best_left_ - 25.0) stag_best_left_ = best_left;
            stag_dist_tries_ = tries;
            stag_flat_ticks_ = 0;
        } else {
            stag_flat_ticks_ = (growth <= 15) ? (stag_flat_ticks_ + 1) : 0;
            if (tries - stag_dist_tries_ >= plateau_tries_ && best_d > 35.0 && stag_flat_ticks_ >= 2) {
                stagnant = true;
                return true;
            }
        }
        stag_prev_nodes_ = cur_nodes;
    }
    return false;
}

int Seeker::log_progress(int next_log) {
    if (tries >= next_log && !nodes_.empty()) {
        SeekNode* best_n = nullptr;
        for (const auto& [_, n] : nodes_) {
            if (!best_n || n->left < best_n->left) best_n = n;
        }
        if (best_n) {
            log_msg(
                "    " + std::to_string(tries) + " tries, " + std::to_string(nodes_.size()) +
                " states, nearest " + fmt_0f(best_n->left) + " left at (" +
                fmt_0f(best_n->state.at.x) + ", " + fmt_0f(best_n->state.at.y) + ", " +
                fmt_0f(best_n->state.at.z) + ") as " + best_n->state.ball);
        }
        check_stagnant();
        return tries + 1000;
    }
    return next_log;
}

std::optional<std::string> Seeker::next_attempt_command(
    TryRec& attempt,
    const btk::runtime::State& state,
    const Guide* guide_override,
    const std::set<int>* restless_override) {
    const bool alive = (state.deaths == root_->state.deaths);
    const bool reached_cp = (state.checkpoints > root_->state.checkpoints || state.finished);
    if (alive && !reached_cp && !attempt.pending.empty()) {
        std::string cmd = std::move(attempt.pending.front());
        attempt.pending.pop_front();
        attempt.commands.push_back(cmd);
        return cmd;
    }
    bool unsettled = state.ball.empty() || becoming(state) != state.ball;
    if (!unsettled && !racing_) {
        const bool is_sup = supported(state.at, guide_override);
        if (!is_sup && state.velocity.y < -0.02) {
            unsettled = true;
        } else if (is_sup && std::abs(state.velocity.y) <= 0.15 &&
                   objective_.has_value() && std::holds_alternative<LowerStack>(*objective_) &&
                   objective_reached(*objective_, state)) {
            unsettled = false;
        } else {
            const auto& prev = attempt.last.has_value() ? *attempt.last : attempt.parent->state;
            unsettled = stirring(prev, state, restless_override);
        }
    }
    attempt.last = state;
    if (alive && !reached_cp && unsettled && attempt.settles < kMaxSettles) {
        ++attempt.settles;
        std::string cmd = "step " + std::to_string(kSettleStep) + " 0";
        attempt.commands.push_back(cmd);
        return cmd;
    }
    return std::nullopt;
}

bool Seeker::root_doomed() const {
    if (racing_) return false;
    if (stack_wedged()) return true;
    if (nodes_.size() == 1 && root_->rounds >= 8 && tries >= 64) {
        int total = 0, lost = 0;
        for (const auto& [k, v] : root_->came) {
            total += v;
            if (k == "lost" || k == "crashed") lost += v;
        }
        if (total >= 64 && lost == total) return true;
    }
    if (tries >= 450 && nodes_.size() <= 6 && root_->left > 20.0) {
        const auto origin = root_->state.at;
        int total = 0, lost = 0;
        for (const auto& [_, n] : nodes_) {
            if (btk::core::v_dist(n->state.at, origin) >= 8.0) return false;
            for (const auto& [k, v] : n->came) {
                total += v;
                if (k == "lost" || k == "crashed") lost += v;
            }
        }
        return total >= 450 && static_cast<double>(lost) >= 0.85 * static_cast<double>(total);
    }
    if (objective_.has_value() && tries >= 1600 && nodes_.size() <= 45 && root_->left > 20.0) {
        const auto origin = root_->state.at;
        const auto app = objective_approach(*objective_);
        if (btk::core::v_dist(origin, app) >= 12.0) {
            bool near_lift = false;
            const auto& ways = guide_->ways();
            for (uint32_t nid = 0; nid < ways.lifts.size(); ++nid) {
                if (!ways.lifts[nid].empty() && btk::core::v_dist(origin, ways.places[nid]) < 14.0) {
                    near_lift = true;
                    break;
                }
            }
            if (!near_lift) {
                double best_l = std::numeric_limits<double>::infinity();
                bool all_near = true;
                for (const auto& [_, n] : nodes_) {
                    best_l = std::min(best_l, n->left);
                    if (btk::core::v_dist(n->state.at, origin) >= 12.0) {
                        all_near = false;
                        break;
                    }
                }
                if (all_near && best_l >= std::max(root_->left, 1000.0)) return true;
            }
        }
    }
    return false;
}

// ---------------------------------------------------------------------------
// drive_first, _seek_pipelined, seek
// ---------------------------------------------------------------------------

SeekNode* Seeker::drive_first(int budget, int max_rounds, SeekNode* start) {
    drove_first_ = true;
    auto ppool = root_sim_->pool();
    if (!ppool || ppool->workers() <= 1 || objective_.has_value() || racing_) return nullptr;
    SeekNode* cur = start ? start : root_;
    if (start != nullptr) ++drive_triggers_;
    if (cur->left < drive_best_left_) drive_best_left_ = cur->left;
    const int base_deaths = root_->state.deaths;

    for (int round = 0; round < max_rounds; ++round) {
        if (budget - tries < 4 || !cur->sim) break;
        const auto& st = cur->state;
        if (arrived(st)) return cur;
        if (st.ball.empty()) break;
        guide_ = cur->guide;
        const double cur_rem = cur->left;
        if (!std::isfinite(cur_rem)) break;

        std::vector<std::string> cands;
        std::unordered_set<std::string> seen;
        const int cap = std::min(16, budget - tries);
        for (const auto& sp : kDriveFirstSpecs) {
            GuidedOpts go;
            go.careful = sp.careful;
            go.rush = sp.rush;
            go.pace = sp.pace;
            go.aside = sp.aside;
            if (sp.use_lift) go.lift_clearance = kLiftClearance[1];
            auto made = guided(st, sp.dist, go);
            if (!made.has_value()) continue;
            if (seen.insert(made->first).second) {
                cands.push_back(std::move(made->first));
                if (static_cast<int>(cands.size()) >= cap) break;
            }
        }
        if (cands.empty()) break;

        std::vector<SimPool::ProbeCommandsRequest> reqs;
        reqs.reserve(cands.size());
        for (const auto& c : cands) reqs.push_back({cur->sim, {c}});
        std::vector<btk::runtime::State> results;
        try {
            results = ppool->probe_commands_many(reqs, false);
        } catch (const std::exception&) {
            break;
        }
        tries += static_cast<int>(cands.size());

        std::optional<std::string> winner_cmd;
        bool winner_arrived = false;
        double best_rem = std::numeric_limits<double>::infinity();
        int best_frame = INT32_MAX;
        for (std::size_t idx = 0; idx < cands.size(); ++idx) {
            const auto& rst = results[idx];
            if (rst.deaths > base_deaths) continue;
            if (arrived(rst)) {
                winner_cmd = cands[idx];
                winner_arrived = true;
                break;
            }
            std::string ball_kind;
            if (!rst.ball.empty()) {
                if (rst.velocity.y < -0.35 || !supported(rst.at, guide_.get())) continue;
                ball_kind = becoming(rst);
            } else {
                ball_kind = becoming(rst);
                if (ball_kind.empty()) continue;
            }
            const double rem = guide_->remaining(rst.at, ball_kind);
            if (rem < cur_rem - 6.0 && (rem < best_rem || (rem == best_rem && rst.frame < best_frame))) {
                best_rem = rem;
                best_frame = rst.frame;
                winner_cmd = cands[idx];
            }
        }
        if (!winner_cmd.has_value()) break;

        auto child = cur->sim->fork();
        bool keep_child = false;
        std::vector<std::string> cmds{*winner_cmd};
        btk::runtime::State nst = child->run(*winner_cmd);
        if (nst.deaths > base_deaths) { child->close(); break; }
        if (nst.ball.empty() && !arrived(nst)) {
            for (int w = 0; w < 8; ++w) {
                if (!nst.ball.empty() || nst.deaths > base_deaths || arrived(nst)) break;
                cmds.push_back("step 30 0");
                nst = child->run("step 30 0");
            }
        }
        if (nst.deaths > base_deaths || (nst.ball.empty() && !arrived(nst))) {
            child->close();
            break;
        }
        SeekNode* new_node = make_node(cur, "drive", std::move(cmds), nst, child);
        if (winner_arrived || arrived(nst)) {
            new_node->done = true;
            nodes_[new_node->key] = new_node;
            return new_node;
        }
        if (new_node->left >= cur_rem - 6.0) {
            new_node->sim.reset();
            child->close();
            break;
        }
        auto oit = nodes_.find(new_node->key);
        if (oit != nodes_.end() && oit->second->state.frame <= new_node->state.frame) {
            new_node->sim.reset();
            child->close();
            break;
        }
        if (oit != nodes_.end() && oit->second->sim && oit->second->sim != root_sim_) {
            oit->second->sim->close();
            oit->second->sim.reset();
        }
        nodes_[new_node->key] = new_node;
        push_node(new_node);
        if (new_node->left < drive_best_left_) drive_best_left_ = new_node->left;
        keep_child = true;
        cur = new_node;
        if (!keep_child) child->close();
    }
    guide_ = base_;
    let_go();
    return nullptr;
}

SeekNode* Seeker::commit_slot(ParentSlot& slot) {
    SeekNode* reached = nullptr;
    std::vector<std::shared_ptr<PoolSim>> discarded;
    auto ordered = std::move(slot.finished);
    slot.finished.clear();
    std::sort(ordered.begin(), ordered.end(), [](const TryRec& a, const TryRec& b) {
        return a.order < b.order;
    });
    for (auto& attempt : ordered) {
        SeekNode* child = end_attempt(attempt, &discarded);
        if (child != nullptr) {
            push_node(child);
            if (child->done && (!reached || child->state.frame < reached->state.frame)) {
                reached = child;
            } else if (!reached && seed_ == 1 && !objective_.has_value() && !racing_ &&
                       drive_triggers_ < kDriveFirstMaxTriggers && child->sim &&
                       !child->state.ball.empty() &&
                       child->left <= drive_best_left_ - kDriveFirstAdvance &&
                       supported(child->state.at, child->guide.get())) {
                if (SeekNode* drove = drive_first(tries + 320, 24, child)) {
                    reached = drove;
                }
            }
        }
    }
    if (!discarded.empty()) close_sims_vec(discarded, true);
    if (slot.node->held && !slot.node->spent) push_node(slot.node);
    return reached;
}

SeekNode* Seeker::seek_pipelined(int budget) {
    auto ppool = root_sim_->pool();
    const std::size_t window = static_cast<std::size_t>(std::max(1, turn_));
    std::deque<ParentSlot> in_flight;
    std::unordered_map<PoolSim*, std::pair<ParentSlot*, TryRec>> pool_active;
    std::vector<std::shared_ptr<PoolSim>> active_owners;
    int next_log = tries + 1000;

    auto launch_next = [&]() {
        for (int pass = 0; pass < 4; ++pass) {
            std::vector<SeekNode*> skipped;
            while (in_flight.size() < window && !queue_.empty() && tries < budget) {
                auto taken = take(1);
                if (taken.empty()) break;
                SeekNode* node = taken[0];
                auto opts = options(node);
                node->rounds += 1;
                if (opts.empty()) {
                    node->spent = racing_;
                    if (node->held && !node->spent) skipped.push_back(node);
                    continue;
                }
                std::shared_ptr<PoolSim> sim;
                try {
                    sim = sim_of(node);
                } catch (const std::exception&) {
                    if (node == root_) throw;
                    if (node->sim) { node->sim->close(); node->sim.reset(); }
                    record_crashed(node);
                    if (node->held && !node->spent) skipped.push_back(node);
                    continue;
                }
                std::vector<OptionRec> valid;
                for (auto& o : opts) if (!o.commands.empty()) valid.push_back(std::move(o));
                if (valid.empty()) {
                    if (node->held && !node->spent) skipped.push_back(node);
                    continue;
                }
                std::vector<std::string> first_cmds;
                first_cmds.reserve(valid.size());
                for (const auto& o : valid) first_cmds.push_back(o.commands[0]);
                std::vector<std::shared_ptr<PoolSim>> children;
                try {
                    children = sim->fork_and_submit_many(first_cmds);
                } catch (const std::exception&) {
                    record_crashed(node, static_cast<int>(valid.size()));
                    if (node->held && !node->spent) skipped.push_back(node);
                    continue;
                }
                in_flight.push_back(ParentSlot{node, static_cast<int>(valid.size()), {}, restless_});
                ParentSlot* slot_ptr = &in_flight.back();
                for (std::size_t i = 0; i < valid.size(); ++i) {
                    ++tries;
                    TryRec tr;
                    tr.parent = node;
                    tr.label = std::move(valid[i].label);
                    tr.commands.push_back(valid[i].commands[0]);
                    for (std::size_t k = 1; k < valid[i].commands.size(); ++k) {
                        tr.pending.push_back(std::move(valid[i].commands[k]));
                    }
                    tr.sim = children[i];
                    tr.way = valid[i].way;
                    tr.family = std::move(valid[i].family);
                    tr.ahead_key = std::move(valid[i].ahead_key);
                    tr.order = static_cast<int>(i + 1);
                    pool_active.emplace(children[i].get(), std::make_pair(slot_ptr, std::move(tr)));
                }
                for (auto& [_, g] : guides_) g->tries = tries;
            }
            for (SeekNode* s : skipped) push_node(s);
            if (!in_flight.empty() || skipped.empty()) break;
        }
    };

    auto cleanup = [&]() {
        std::vector<std::shared_ptr<PoolSim>> leftover;
        for (auto& [_, pair] : pool_active) {
            if (pair.second.sim) leftover.push_back(std::move(pair.second.sim));
        }
        pool_active.clear();
        for (auto& slot : in_flight) {
            for (auto& a : slot.finished) {
                if (a.sim) leftover.push_back(std::move(a.sim));
            }
        }
        in_flight.clear();
        if (!leftover.empty()) {
            try { close_sims_vec(leftover, true); } catch (...) {}
        }
        try { ppool->flush_releases(); } catch (...) {}
    };

    try {
        launch_next();
        while (!in_flight.empty()) {
            while (!in_flight.empty() && in_flight.front().pending_count == 0) {
                auto head = std::move(in_flight.front());
                in_flight.pop_front();
                SeekNode* reached = commit_slot(head);
                if (reached != nullptr) { cleanup(); return reached; }
                if (root_doomed()) { cleanup(); return nullptr; }
                let_go();
                next_log = log_progress(next_log);
                if (stagnant) { cleanup(); return nullptr; }
                launch_next();
            }
            if (in_flight.empty()) break;

            std::vector<std::shared_ptr<PoolSim>> wait_list;
            wait_list.reserve(pool_active.size());
            for (const auto& [_, pair] : pool_active) wait_list.push_back(pair.second.sim);
            auto done = ppool->wait_sims(wait_list);

            std::vector<std::tuple<ParentSlot*, TryRec, std::string>> followups;
            std::vector<std::shared_ptr<PoolSim>> to_close;
            std::optional<std::string> fatal_err;

            for (auto& res : done) {
                auto it = pool_active.find(res.sim.get());
                if (it == pool_active.end()) continue;
                ParentSlot* slot_ptr = it->second.first;
                TryRec attempt = std::move(it->second.second);
                pool_active.erase(it);

                if (res.error.has_value()) {
                    to_close.push_back(std::move(attempt.sim));
                    slot_ptr->pending_count -= 1;
                    if (ppool->broken() || !is_command_failed_err(*res.error)) {
                        if (!fatal_err.has_value()) fatal_err = *res.error;
                    } else {
                        record_crashed(attempt.parent);
                    }
                    continue;
                }
                if (fatal_err.has_value()) {
                    to_close.push_back(std::move(attempt.sim));
                    slot_ptr->pending_count -= 1;
                    continue;
                }
                const auto& st = attempt.sim->receive();
                auto cmd = next_attempt_command(attempt, st, attempt.parent->guide.get(), &slot_ptr->restless);
                if (cmd.has_value()) {
                    followups.emplace_back(slot_ptr, std::move(attempt), std::move(*cmd));
                    continue;
                }
                slot_ptr->finished.push_back(std::move(attempt));
                slot_ptr->pending_count -= 1;
            }
            if (!to_close.empty()) ppool->close_many(to_close, true);
            if (fatal_err.has_value()) {
                for (auto& [sp, a, _] : followups) {
                    PoolSim* raw = a.sim.get();
                    pool_active.emplace(raw, std::make_pair(sp, std::move(a)));
                }
                throw std::runtime_error("SimPool failed: " + *fatal_err);
            }
            if (!followups.empty()) {
                std::vector<std::pair<std::shared_ptr<PoolSim>, std::string>> sub;
                sub.reserve(followups.size());
                for (const auto& [_, a, cmd] : followups) sub.emplace_back(a.sim, cmd);
                try {
                    ppool->submit_sims(sub);
                    for (auto& [sp, a, _] : followups) {
                        PoolSim* raw = a.sim.get();
                        pool_active.emplace(raw, std::make_pair(sp, std::move(a)));
                    }
                } catch (const std::exception&) {
                    std::vector<std::shared_ptr<PoolSim>> cls;
                    for (auto& [sp, a, _] : followups) {
                        cls.push_back(std::move(a.sim));
                        sp->pending_count -= 1;
                        record_crashed(a.parent);
                    }
                    ppool->close_many(cls);
                }
            }
        }
    } catch (...) {
        cleanup();
        throw;
    }
    cleanup();
    return nullptr;
}

SeekNode* Seeker::seek(int budget, Observer* observer) {
    auto ppool = root_sim_->pool();
    if (!observer && !drove_first_ && seed_ == 1 && !objective_.has_value() && !racing_ &&
        budget - tries >= 32 && ppool && ppool->workers() > 1) {
        if (SeekNode* drove = drive_first(budget)) return drove;
    }
    if (!observer && pipeline_ && ppool && ppool->workers() > 1) {
        return seek_pipelined(budget);
    }
    int next_log = tries + 1000;
    while (!queue_.empty() && tries < budget) {
        auto taken = take();
        if (taken.empty()) break;

        std::unordered_map<PoolSim*, TryRec> pool_active;
        std::vector<TryRec> sync_active;
        std::vector<TryRec> finished;
        int next_order = 0;

        auto cleanup_round = [&]() {
            std::vector<std::shared_ptr<PoolSim>> leftover;
            for (auto& [_, a] : pool_active) if (a.sim) leftover.push_back(std::move(a.sim));
            for (auto& a : sync_active) if (a.sim) leftover.push_back(std::move(a.sim));
            if (!leftover.empty()) {
                try { close_sims_vec(leftover, false); } catch (...) {}
            }
        };

        try {
            for (SeekNode* node : taken) {
                auto opts = options(node);
                node->rounds += 1;
                if (opts.empty()) {
                    node->spent = racing_;
                    continue;
                }
                std::shared_ptr<PoolSim> sim;
                try {
                    sim = sim_of(node);
                } catch (const std::exception&) {
                    if (node == root_) throw;
                    if (node->sim) { node->sim->close(); node->sim.reset(); }
                    record_crashed(node);
                    continue;
                }
                std::vector<OptionRec> valid;
                for (auto& o : opts) if (!o.commands.empty()) valid.push_back(std::move(o));
                if (valid.empty()) continue;

                if (!observer && ppool && ppool->workers() > 1) {
                    std::vector<std::string> first_cmds;
                    first_cmds.reserve(valid.size());
                    for (const auto& o : valid) first_cmds.push_back(o.commands[0]);
                    std::vector<std::shared_ptr<PoolSim>> children;
                    try {
                        children = sim->fork_and_submit_many(first_cmds);
                    } catch (const std::exception&) {
                        record_crashed(node, static_cast<int>(valid.size()));
                        continue;
                    }
                    for (std::size_t i = 0; i < valid.size(); ++i) {
                        ++next_order;
                        ++tries;
                        TryRec tr;
                        tr.parent = node;
                        tr.label = std::move(valid[i].label);
                        tr.commands.push_back(valid[i].commands[0]);
                        for (std::size_t k = 1; k < valid[i].commands.size(); ++k) {
                            tr.pending.push_back(std::move(valid[i].commands[k]));
                        }
                        tr.sim = children[i];
                        tr.way = valid[i].way;
                        tr.family = std::move(valid[i].family);
                        tr.ahead_key = std::move(valid[i].ahead_key);
                        tr.order = next_order;
                        pool_active.emplace(children[i].get(), std::move(tr));
                    }
                } else {
                    std::vector<std::string> first;
                    for (const auto& o : valid) first.push_back(o.commands.front());
                    std::vector<std::shared_ptr<PoolSim>> children;
                    if (observer) {
                        // Complete the first wave before starting the next one. Rotate
                        // physical submission order, never candidate merge order.
                        children.resize(valid.size());
                        const auto width = static_cast<std::size_t>(ppool->workers());
                        const auto step = std::min(width, std::max<std::size_t>(1, valid.size() / 2));
                        for (std::size_t lo = 0; lo < valid.size(); lo += step) {
                            std::vector<std::string> cmds;
                            std::vector<int> wave;
                            for (auto j = lo; j < std::min(lo + step, valid.size()); ++j) {
                                const auto ix = (j + observer->rotation) % valid.size();
                                cmds.push_back(first[ix]);
                                wave.push_back(tries + static_cast<int>(ix) + 1);
                            }
                            std::vector<std::shared_ptr<PoolSim>> group;
                            if (width == 1) {
                                group = sim->fork_and_submit_many(cmds);
                            } else {
                                for (std::size_t j = 0; j < cmds.size(); ++j) {
                                    const int worker = (wave[j] - 1) % ppool->workers();
                                    observer->migrations += worker != sim->last_worker();
                                    group.push_back(sim->fork_on_worker(cmds[j], worker));
                                }
                            }
                            for (std::size_t j = 0; j < group.size(); ++j) {
                                group[j]->await_reply();
                                children[wave[j] - tries - 1] = std::move(group[j]);
                            }
                            observer->wave(std::move(wave));
                        }
                    } else if (ppool) {
                        children = sim->try_fork_tree(first);
                    }
                    for (std::size_t index = 0; index < valid.size(); ++index) {
                        auto& o = valid[index];
                        std::shared_ptr<PoolSim> copy;
                        if (!children.empty()) copy = std::move(children[index]);
                        else try {
                            copy = sim->fork();
                            copy->send(o.commands[0]);
                        } catch (const std::exception&) {
                            if (copy) copy->close();
                            record_crashed(node);
                            continue;
                        }
                        ++next_order;
                        ++tries;
                        TryRec tr;
                        tr.parent = node;
                        tr.label = std::move(o.label);
                        tr.commands.push_back(o.commands[0]);
                        for (std::size_t k = 1; k < o.commands.size(); ++k) {
                            tr.pending.push_back(std::move(o.commands[k]));
                        }
                        tr.sim = std::move(copy);
                        tr.way = o.way;
                        tr.family = std::move(o.family);
                        tr.ahead_key = std::move(o.ahead_key);
                        tr.order = next_order;
                        sync_active.push_back(std::move(tr));
                    }
                }
            }
            for (auto& [_, g] : guides_) g->tries = tries;

            while (!pool_active.empty() || !sync_active.empty()) {
                if (!pool_active.empty()) {
                    std::vector<std::shared_ptr<PoolSim>> wait_list;
                    wait_list.reserve(pool_active.size());
                    for (const auto& [_, a] : pool_active) wait_list.push_back(a.sim);
                    auto done = ppool->wait_sims(wait_list);
                    std::vector<std::pair<TryRec, std::string>> followups;
                    std::vector<std::shared_ptr<PoolSim>> to_close;
                    std::optional<std::string> fatal_err;

                    for (auto& res : done) {
                        auto it = pool_active.find(res.sim.get());
                        if (it == pool_active.end()) continue;
                        TryRec attempt = std::move(it->second);
                        pool_active.erase(it);
                        if (res.error.has_value()) {
                            to_close.push_back(std::move(attempt.sim));
                            if (ppool->broken() || !is_command_failed_err(*res.error)) {
                                if (!fatal_err.has_value()) fatal_err = *res.error;
                            } else {
                                record_crashed(attempt.parent);
                            }
                            continue;
                        }
                        if (fatal_err.has_value()) {
                            to_close.push_back(std::move(attempt.sim));
                            continue;
                        }
                        const auto& st = attempt.sim->receive();
                        guide_ = attempt.parent->guide;
                        auto cmd = next_attempt_command(attempt, st);
                        if (cmd.has_value()) {
                            followups.emplace_back(std::move(attempt), std::move(*cmd));
                        } else {
                            finished.push_back(std::move(attempt));
                        }
                    }
                    if (!to_close.empty()) ppool->close_many(to_close);
                    if (fatal_err.has_value()) {
                        for (auto& [a, _] : followups) {
                            PoolSim* raw = a.sim.get();
                            pool_active.emplace(raw, std::move(a));
                        }
                        throw std::runtime_error("SimPool failed: " + *fatal_err);
                    }
                    if (!followups.empty()) {
                        std::vector<std::pair<std::shared_ptr<PoolSim>, std::string>> sub;
                        sub.reserve(followups.size());
                        for (const auto& [a, cmd] : followups) sub.emplace_back(a.sim, cmd);
                        try {
                            ppool->submit_sims(sub);
                            for (auto& [a, _] : followups) {
                                PoolSim* raw = a.sim.get();
                                pool_active.emplace(raw, std::move(a));
                            }
                        } catch (const std::exception&) {
                            std::vector<std::shared_ptr<PoolSim>> cls;
                            for (auto& [a, _] : followups) {
                                cls.push_back(std::move(a.sim));
                                record_crashed(a.parent);
                            }
                            ppool->close_many(cls);
                        }
                    }
                    continue;
                }
                std::vector<TryRec> next_sync;
                for (auto& attempt : sync_active) {
                    try {
                        const auto& st = attempt.sim->receive();
                        guide_ = attempt.parent->guide;
                        auto cmd = next_attempt_command(attempt, st);
                        if (cmd.has_value()) {
                            attempt.sim->send(*cmd);
                            next_sync.push_back(std::move(attempt));
                        } else {
                            finished.push_back(std::move(attempt));
                        }
                    } catch (const std::exception&) {
                        if (observer) throw;
                        if (attempt.sim) attempt.sim->close();
                        record_crashed(attempt.parent);
                    }
                }
                sync_active = std::move(next_sync);
            }
        } catch (...) {
            cleanup_round();
            std::vector<std::shared_ptr<PoolSim>> fin_sims;
            for (auto& a : finished) if (a.sim) fin_sims.push_back(std::move(a.sim));
            if (!fin_sims.empty()) { try { close_sims_vec(fin_sims); } catch (...) {} }
            throw;
        }

        std::sort(finished.begin(), finished.end(), [](const TryRec& a, const TryRec& b) {
            return a.order < b.order;
        });
        SeekNode* reached = nullptr;
        std::vector<std::shared_ptr<PoolSim>> discarded;
        if (observer) observer->begin_round();
        for (auto& attempt : finished) {
            if (observer) observer->candidate(attempt.parent, attempt.label, attempt.commands, attempt.sim->state());
            SeekNode* node = end_attempt(attempt, &discarded);
            if (observer) observer->merged(node);
            if (node != nullptr) {
                push_node(node);
                if (node->done && (!reached || node->state.frame < reached->state.frame)) {
                    reached = node;
                }
            }
        }
        if (!discarded.empty()) close_sims_vec(discarded, false);
        for (SeekNode* node : taken) {
            if (node->held && !node->spent) push_node(node);
        }
        if (observer) observer->end_round();
        if (reached != nullptr) return reached;
        if (root_doomed()) return nullptr;
        let_go();
        next_log = log_progress(next_log);
        if (stagnant) return nullptr;
    }
    return nullptr;
}

// ---------------------------------------------------------------------------
// race, shorten, sure, close
// ---------------------------------------------------------------------------

SeekNode* Seeker::race(SeekNode* goal, int budget) {
    std::vector<SeekNode*> way;
    for (SeekNode* n = goal; n != nullptr; n = n->parent) way.push_back(n);
    std::reverse(way.begin(), way.end());
    seeded_.clear();
    for (std::size_t i = 0; i + 1 < way.size(); ++i) seeded_.emplace_back(way[i], way[i + 1]);

    racing_ = true;
    best_ = goal;
    if (goal_pool_ > 1) {
        if (goal->sim && std::find(arrivals_.begin(), arrivals_.end(), goal) == arrivals_.end()) {
            arrivals_.push_back(goal);
        }
        std::unordered_set<SeekNode*> keep_set(arrivals_.begin(), arrivals_.end());
        keep_set.insert(goal);
        close(goal, keep_set);
    } else {
        arrivals_.clear();
        close(goal);
    }

    std::vector<std::pair<std::shared_ptr<Guide>, double>> saved_doubt;
    for (auto& [_, g] : guides_) {
        saved_doubt.emplace_back(g, g->flight_doubt());
        if (g->flight_doubt() > 0.0) g->set_flight_doubt(0.0);
    }
    nodes_.clear();
    while (!queue_.empty()) queue_.pop();
    root_->key = make_key(root_->state);
    root_->rounds = 0;
    root_->held = true;
    root_->spent = false;
    ask(root_);
    nodes_[root_->key] = root_;
    push_node(root_);

    try {
        seek(tries + budget);
    } catch (...) {
        racing_ = false;
        for (auto& [g, d] : saved_doubt) g->set_flight_doubt(d);
        throw;
    }
    racing_ = false;
    for (auto& [g, d] : saved_doubt) g->set_flight_doubt(d);

    const int base_f = root_->state.frame;
    double nearest_l = std::numeric_limits<double>::infinity();
    for (const auto& [_, n] : nodes_) nearest_l = std::min(nearest_l, n->left);
    log_msg(
        "    race: " + std::to_string(nodes_.size()) + " states, nearest " + fmt_0f(nearest_l) +
        " left; best " + std::to_string(best_->state.frame - base_f) +
        " (the way found: " + std::to_string(goal->state.frame - base_f) + ")");
    return best_;
}

std::vector<std::pair<std::string, std::string>> Seeker::shorten_guided_modes(
    const btk::runtime::State& state,
    double cells,
    const std::vector<btk::core::Vec3d>& full_way,
    const std::vector<Guide::EdgeCondition>& full_conds,
    const std::vector<double>& full_cum) {
    const auto lb = std::lower_bound(full_cum.begin(), full_cum.end(), cells + kTailCells);
    const std::size_t k_end = std::min<std::size_t>(
        full_conds.size(), static_cast<std::size_t>(lb - full_cum.begin()));
    if (k_end == 0) return {};
    const btk::core::Vec3d on{state.at.x, state.at.y - kBallUp, state.at.z};
    double gone = 0.0, air_frames = 0.0;
    std::size_t cut = 0, way_end = 1;
    std::optional<std::pair<std::size_t, FlightCond>> flight;

    for (std::size_t n = 1; n <= k_end; ++n) {
        const auto& cond = full_conds[n - 1];
        if (cond.lift.has_value()) {
            if (gone < cells) {
                std::vector<btk::core::Vec3d> app_in;
                app_in.reserve(n + 1);
                app_in.push_back(on);
                app_in.insert(app_in.end(), full_way.begin(), full_way.begin() + static_cast<std::ptrdiff_t>(n));
                auto pts_full = simplify_steer(app_in);
                std::vector<SteerPoint> pts_base(pts_full.begin() + 1, pts_full.end());
                const auto& landing = full_way[n];
                const double dist = full_cum[n];
                const int frames_cap = static_cast<int>(dist / kSlowest) + kSpareFrames + kLiftWait;
                std::vector<std::pair<std::string, std::string>> out;
                constexpr std::array<std::pair<bool, const char*>, 4> modes{{
                    {false, "go"}, {true, "rush"}, {true, "cut"}, {false, "pace"},
                }};
                for (const auto& [rush, tag] : modes) {
                    const double clearance = kLiftClearance[rush ? 2 : 1];
                    const double height = std::min(cond.lift->ceiling, cond.lift->height + clearance);
                    auto pts = pts_base;
                    SteerPoint sp_l = make_sp(cond.lift->x, cond.lift->z); sp_l.y = height;
                    pts.push_back(sp_l);
                    SteerPoint sp_d = make_sp(landing.x, landing.z); sp_d.hold = rush ? -1 : 0;
                    pts.push_back(sp_d);
                    out.emplace_back(tag, "steer " + std::to_string(frames_cap) + " 0 " + format_steer_points(pts));
                }
                return out;
            }
            break;
        }
        if (gone < cells) {
            if (cond.flight.has_value()) {
                air_frames = std::max(air_frames, cond.flight->air_frames);
                if (!flight.has_value() &&
                    (cond.flight->speed >= kEasySpeed || cond.flight->air_frames >= kLongAirFrames)) {
                    flight = std::make_pair(n, *cond.flight);
                }
            }
            gone = full_cum[n];
            cut = n;
        }
        way_end = n + 1;
    }
    if (cut == 0) return {};
    std::vector<btk::core::Vec3d> seg_way(full_way.begin(), full_way.begin() + static_cast<std::ptrdiff_t>(way_end));
    const auto goal_pt = guide_->goal();
    const bool add_goal = (way_end == k_end + 1) &&
        (gone < cells || way_end - 1 == cut || btk::core::v_dist(seg_way.back(), goal_pt) < 3.0);
    const bool at_end = (cut == way_end - 1);
    const int capped_frames = std::min(
        10000,
        std::max(static_cast<int>(gone / kSlowest), static_cast<int>(std::ceil(air_frames))) + kSpareFrames);

    auto build_straight = [&](bool tight) {
        std::vector<btk::core::Vec3d> s1(seg_way.begin() + 1, seg_way.begin() + static_cast<std::ptrdiff_t>(cut + 1));
        auto st1 = straight(on, s1, tight);
        std::vector<btk::core::Vec3d> in1; in1.push_back(on); in1.insert(in1.end(), st1.begin(), st1.end());
        auto f1 = simplify_steer(in1);
        std::vector<SteerPoint> pts;
        if (f1.size() > 1) pts.assign(f1.begin() + 1, f1.end());

        std::vector<btk::core::Vec3d> s2(seg_way.begin() + static_cast<std::ptrdiff_t>(cut + 1), seg_way.end());
        auto st2 = straight(seg_way[cut], s2, tight);
        std::vector<btk::core::Vec3d> in2; in2.push_back(seg_way[cut]); in2.insert(in2.end(), st2.begin(), st2.end());
        auto f2 = simplify_steer(in2);
        std::vector<SteerPoint> ah;
        if (f2.size() > 1) ah.assign(f2.begin() + 1, f2.end());
        return std::make_pair(std::move(pts), std::move(ah));
    };

    auto [pts_plain, ahead_plain] = build_straight(false);
    auto pts_go = flight.has_value()
        ? flight_points(on, seg_way, flight->first, cut, state.velocity, flight->second)
        : pts_plain;

    auto finish_cmd = [&](std::vector<SteerPoint> pts, std::vector<SteerPoint> ah, bool rush, double pace) {
        if (add_goal) {
            SteerPoint gsp = make_sp(goal_pt.x, goal_pt.z);
            if (at_end) { pts.push_back(gsp); ah.clear(); }
            else ah.push_back(gsp);
        }
        if (ah.size() > 255) ah.resize(255);
        const std::size_t ah_len = ah.size();
        pts.insert(pts.end(), ah.begin(), ah.end());
        if (rush) for (auto& p : pts) p.hold = -1;
        std::string paced = (pace != 1.0) ? ("pace=" + fmt_g(pace) + " ") : "";
        std::string guard = early_stop_prefix(state.at.y, seg_way, capped_frames, pts);
        return "steer " + std::to_string(capped_frames) + " " + std::to_string(ah_len) + " " +
               paced + guard + format_steer_points(pts);
    };

    auto go_cmd = finish_cmd(pts_go, ahead_plain, false, 1.0);
    auto pace_cmd = finish_cmd(pts_go, ahead_plain, false, 1.55);
    auto rush_cmd = finish_cmd(pts_plain, ahead_plain, true, 1.0);
    auto [pts_tight, ahead_tight] = build_straight(true);
    auto cut_cmd = finish_cmd(std::move(pts_tight), std::move(ahead_tight), true, 1.0);
    return {{"go", std::move(go_cmd)}, {"rush", std::move(rush_cmd)}, {"cut", std::move(cut_cmd)}, {"pace", std::move(pace_cmd)}};
}

std::vector<std::optional<std::pair<int, int>>> Seeker::read_many(
    std::vector<std::pair<std::shared_ptr<PoolSim>, std::vector<SeekStep>>>& plays,
    bool bodies) {
    std::vector<std::vector<int>> queues(plays.size());
    for (std::size_t p = 0; p < plays.size(); ++p) {
        for (std::size_t n = 0; n < plays[p].second.size(); ++n) {
            for (std::size_t c = 0; c < plays[p].second[n].commands.size(); ++c) {
                queues[p].push_back(static_cast<int>(n + 1));
            }
        }
    }
    enum class Status { None, Dead, Found };
    std::vector<Status> status(plays.size(), Status::None);
    std::vector<std::pair<int, int>> found_val(plays.size());
    std::vector<std::size_t> cursor(plays.size(), 0);
    std::vector<std::size_t> pending;
    for (std::size_t i = 0; i < plays.size(); ++i) if (!queues[i].empty()) pending.push_back(i);

    auto cleanup = [&]() {
        std::vector<std::shared_ptr<PoolSim>> all;
        all.reserve(plays.size());
        for (auto& [s, _] : plays) if (s) all.push_back(s);
        close_sims_vec(all, false);
    };

    try {
        auto ppool = plays.empty() ? nullptr : plays[0].first->pool();
        if (ppool && ppool->workers() > 1 && !pending.empty()) {
            std::unordered_map<PoolSim*, std::size_t> active;
            for (std::size_t idx : pending) active[plays[idx].first.get()] = idx;
            while (!active.empty()) {
                std::vector<std::shared_ptr<PoolSim>> wl;
                wl.reserve(active.size());
                for (const auto& [_, idx] : active) wl.push_back(plays[idx].first);
                auto done = ppool->wait_sims(wl);
                if (done.empty()) throw std::runtime_error("parallel pool play has no in-flight job");
                std::vector<std::pair<std::shared_ptr<PoolSim>, std::string>> next_subs;
                for (auto& res : done) {
                    auto it = active.find(res.sim.get());
                    if (it == active.end()) continue;
                    const std::size_t idx = it->second;
                    active.erase(it);
                    if (res.error.has_value()) throw std::runtime_error(*res.error);
                    const int step_num = queues[idx][cursor[idx]++];
                    const auto& st = res.sim->pop_reply_no_submit();
                    if (status[idx] == Status::None && st.deaths > root_->state.deaths) {
                        status[idx] = Status::Dead;
                    }
                    if (status[idx] == Status::None && arrived(st)) {
                        status[idx] = Status::Found;
                        found_val[idx] = {st.frame, step_num};
                    }
                    if (cursor[idx] < queues[idx].size()) {
                        if (res.sim->has_job()) {
                            active[res.sim.get()] = idx;
                        } else if (res.sim->has_queued()) {
                            next_subs.emplace_back(res.sim, res.sim->pop_queued());
                            active[res.sim.get()] = idx;
                        }
                    }
                }
                if (!next_subs.empty()) ppool->submit_sims(next_subs, bodies);
            }
        } else {
            while (!pending.empty()) {
                std::vector<std::size_t> next_pending;
                for (std::size_t idx : pending) {
                    const int step_num = queues[idx][cursor[idx]++];
                    const auto& st = plays[idx].first->receive();
                    if (status[idx] == Status::None && st.deaths > root_->state.deaths) {
                        status[idx] = Status::Dead;
                    }
                    if (status[idx] == Status::None && arrived(st)) {
                        status[idx] = Status::Found;
                        found_val[idx] = {st.frame, step_num};
                    }
                    if (cursor[idx] < queues[idx].size()) next_pending.push_back(idx);
                }
                pending = std::move(next_pending);
            }
        }
    } catch (...) {
        cleanup();
        throw;
    }
    cleanup();
    std::vector<std::optional<std::pair<int, int>>> out(plays.size());
    for (std::size_t i = 0; i < plays.size(); ++i) {
        if (status[i] == Status::Found) out[i] = found_val[i];
    }
    return out;
}

SeekNode* Seeker::shorten(SeekNode* goal, int passes) {
    std::vector<SeekStep> steps;
    for (SeekNode* n = goal; n->parent != nullptr; n = n->parent) {
        steps.push_back(SeekStep{n->label, n->commands});
    }
    std::reverse(steps.begin(), steps.end());
    int best_frame = goal->state.frame;
    auto ppool = root_sim_->pool();

    for (int pass = 0; pass < passes; ++pass) {
        if (steps.empty()) break;
        std::vector<std::shared_ptr<PoolSim>> sims;
        sims.push_back(root_sim_->fork());
        struct FoundShort { int frame; std::size_t i; std::vector<SeekStep> rest; };
        std::vector<FoundShort> found;
        try {
            for (std::size_t si = 0; si + 1 < steps.size(); ++si) {
                auto sim = sims.back()->fork();
                if (steps[si].commands.size() > 1) sim->run_many(steps[si].commands);
                else if (steps[si].commands.size() == 1) sim->run(steps[si].commands[0]);
                sims.push_back(std::move(sim));
            }
            struct Trial { std::size_t i; std::size_t j; std::vector<SeekStep> rest; };
            std::vector<Trial> tried;
            std::set<std::tuple<std::size_t, std::size_t, std::string>> seen_tried;

            for (std::size_t i = 0; i < sims.size(); ++i) {
                const auto& st = sims[i]->state();
                const auto ml = lies(moved(st));
                auto git = guides_.find(ml);
                guide_ = (git != guides_.end()) ? git->second : base_;

                auto tr400 = guide_->trace_from(st.at, st.ball, 400.0);
                if (tr400.steps.empty() || tr400.places.size() < 2) continue;

                std::vector<std::pair<std::size_t, double>> targets;
                for (int skip : kSkips) {
                    const std::size_t j = i + static_cast<std::size_t>(skip);
                    if (j > steps.size()) break;
                    double cells = 0.0;
                    if (j == steps.size()) {
                        cells = tr400.cum.back() + 1.0;
                    } else {
                        const auto& to = sims[j]->state().at;
                        std::size_t near = 0;
                        double best_d = std::hypot(tr400.places[0].x - to.x, tr400.places[0].z - to.z);
                        for (std::size_t n = 1; n < tr400.places.size(); ++n) {
                            const double d = std::hypot(tr400.places[n].x - to.x, tr400.places[n].z - to.z);
                            if (d < best_d) { best_d = d; near = n; }
                        }
                        if (best_d > kOffWay) continue;
                        cells = tr400.cum[near];
                    }
                    if (cells >= 2.0) targets.emplace_back(j, cells);
                }
                if (targets.empty()) continue;

                double max_need = 0.0;
                for (const auto& [_, c] : targets) max_need = std::max(max_need, c);
                max_need += kTailCells;
                auto tr_ext = (max_need <= tr400.cum.back())
                    ? std::move(tr400)
                    : guide_->trace_from(st.at, st.ball, max_need);
                if (tr_ext.steps.empty()) continue;

                std::vector<Guide::EdgeCondition> conds;
                conds.reserve(tr_ext.steps.size());
                for (const auto& s : tr_ext.steps) conds.push_back(guide_->condition(s));

                for (const auto& [j, cells] : targets) {
                    for (auto& [tag, cmd] : shorten_guided_modes(st, cells, tr_ext.places, conds, tr_ext.cum)) {
                        if (!seen_tried.emplace(i, j, cmd).second) continue;
                        std::vector<SeekStep> rest;
                        rest.push_back(SeekStep{tag + " " + fmt_0f(cells), {std::move(cmd)}});
                        rest.insert(rest.end(), steps.begin() + static_cast<std::ptrdiff_t>(j), steps.end());
                        tried.push_back(Trial{i, j, std::move(rest)});
                    }
                }
            }

            const std::size_t chunk_size = static_cast<std::size_t>(std::max(at_once_, 256));
            const int root_deaths = root_->state.deaths;
            const bool need_bodies = objective_.has_value();

            for (std::size_t first = 0; first < tried.size(); first += chunk_size) {
                const std::size_t end = std::min(tried.size(), first + chunk_size);
                std::vector<SimPool::ProbeCommandsRequest> reqs;
                reqs.reserve(end - first);
                for (std::size_t k = first; k < end; ++k) {
                    reqs.push_back({sims[tried[k].i], {tried[k].rest[0].commands[0]}});
                }
                auto states = ppool->probe_commands_many(reqs, need_bodies);
                std::vector<std::size_t> going_idx;
                for (std::size_t k = first; k < end; ++k) {
                    const auto& st = states[k - first];
                    const bool alive = (st.deaths == root_deaths);
                    if (alive && arrived(st)) {
                        if (st.frame < best_frame - kBetterFrames) {
                            found.push_back(FoundShort{st.frame, tried[k].i, {tried[k].rest[0]}});
                        }
                    } else if (alive && tried[k].j < steps.size()) {
                        const auto& was = sims[tried[k].j]->state();
                        if (st.ball == was.ball && st.frame < was.frame - kBetterFrames &&
                            btk::core::v_dist(st.at, was.at) < kSamePlace) {
                            going_idx.push_back(k);
                        }
                    }
                }
                if (!going_idx.empty()) {
                    std::vector<SimPool::ProbeCommandsRequest> tail_reqs;
                    tail_reqs.reserve(going_idx.size());
                    for (std::size_t k : going_idx) {
                        std::vector<std::string> all_cmds;
                        for (const auto& s : tried[k].rest) {
                            all_cmds.insert(all_cmds.end(), s.commands.begin(), s.commands.end());
                        }
                        tail_reqs.push_back({sims[tried[k].i], std::move(all_cmds)});
                    }
                    auto tail_states = ppool->probe_commands_many(tail_reqs, need_bodies);
                    std::map<std::size_t, std::vector<std::size_t>> by_parent;
                    for (std::size_t m = 0; m < going_idx.size(); ++m) {
                        if (arrived(tail_states[m])) by_parent[tried[going_idx[m]].i].push_back(going_idx[m]);
                    }
                    if (!by_parent.empty()) {
                        std::vector<std::pair<std::shared_ptr<PoolSim>, std::vector<SeekStep>>> plays;
                        std::vector<std::size_t> play_trial_idx;
                        for (const auto& [pi, idxs] : by_parent) {
                            if (ppool->workers() > 1) {
                                std::vector<std::string> first_cmds;
                                std::vector<std::vector<std::string>> all_lists;
                                for (std::size_t k : idxs) {
                                    std::vector<std::string> cmds;
                                    for (const auto& s : tried[k].rest) {
                                        cmds.insert(cmds.end(), s.commands.begin(), s.commands.end());
                                    }
                                    if (!cmds.empty()) {
                                        first_cmds.push_back(cmds[0]);
                                        all_lists.push_back(std::move(cmds));
                                        play_trial_idx.push_back(k);
                                    }
                                }
                                auto copies = sims[pi]->fork_and_submit_many(first_cmds, need_bodies);
                                for (std::size_t m = 0; m < copies.size(); ++m) {
                                    copies[m]->enqueue_commands(all_lists[m], 1);
                                    plays.emplace_back(std::move(copies[m]), tried[play_trial_idx[play_trial_idx.size() - copies.size() + m]].rest);
                                }
                            } else {
                                for (std::size_t k : idxs) {
                                    auto copy = sims[pi]->fork();
                                    for (const auto& s : tried[k].rest) {
                                        for (const auto& c : s.commands) copy->send(c);
                                    }
                                    plays.emplace_back(std::move(copy), tried[k].rest);
                                    play_trial_idx.push_back(k);
                                }
                            }
                        }
                        auto results = read_many(plays, need_bodies);
                        for (std::size_t m = 0; m < results.size(); ++m) {
                            if (results[m].has_value() && results[m]->first < best_frame - kBetterFrames) {
                                const auto& tr = tried[play_trial_idx[m]];
                                std::vector<SeekStep> prefix(
                                    tr.rest.begin(),
                                    tr.rest.begin() + static_cast<std::ptrdiff_t>(results[m]->second));
                                found.push_back(FoundShort{results[m]->first, tr.i, std::move(prefix)});
                            }
                        }
                    }
                }
            }
            tries += static_cast<int>(tried.size());
        } catch (...) {
            close_sims_vec(sims);
            throw;
        }
        close_sims_vec(sims);
        if (found.empty()) break;
        auto best_it = std::min_element(found.begin(), found.end(), [](const FoundShort& a, const FoundShort& b) {
            return a.frame < b.frame;
        });
        best_frame = best_it->frame;
        std::vector<SeekStep> next_steps(steps.begin(), steps.begin() + static_cast<std::ptrdiff_t>(best_it->i));
        next_steps.insert(next_steps.end(), best_it->rest.begin(), best_it->rest.end());
        steps = std::move(next_steps);
    }

    SeekNode* node = root_;
    auto sim = root_sim_->fork();
    try {
        for (const auto& step : steps) {
            for (const auto& cmd : step.commands) sim->run(cmd);
            node = make_node(node, step.label, step.commands, sim->state(), nullptr);
            if (arrived(sim->state())) break;
        }
    } catch (...) {
        sim->close();
        throw;
    }
    if (node->sim && node->sim != sim && node->sim != root_sim_) node->sim->close();
    node->sim = std::move(sim);
    node->done = true;
    return node;
}

int Seeker::sure(SeekNode* goal, int times) {
    std::vector<SeekStep> steps;
    for (SeekNode* n = goal; n->parent != nullptr; n = n->parent) {
        steps.push_back(SeekStep{n->label, n->commands});
    }
    std::reverse(steps.begin(), steps.end());
    std::mt19937_64 chance(static_cast<uint64_t>(seed_));

    std::vector<std::vector<SeekStep>> offs;
    offs.reserve(static_cast<std::size_t>(times));
    for (int t = 0; t < times; ++t) {
        auto off = steps;
        const std::size_t k = std::min<std::size_t>(3, steps.size());
        std::vector<std::size_t> idxs(steps.size());
        for (std::size_t i = 0; i < steps.size(); ++i) idxs[i] = i;
        std::vector<std::size_t> chosen;
        for (std::size_t c = 0; c < k; ++c) {
            const std::size_t pick = c + (chance() % (idxs.size() - c));
            std::swap(idxs[c], idxs[pick]);
            chosen.push_back(idxs[c]);
        }
        std::sort(chosen.begin(), chosen.end(), std::greater<std::size_t>());
        for (std::size_t at : chosen) {
            const int wait_f = 1 + static_cast<int>(chance() % 3);
            off.insert(off.begin() + static_cast<std::ptrdiff_t>(at),
                       SeekStep{"wait", {"step " + std::to_string(wait_f) + " 0"}});
        }
        offs.push_back(std::move(off));
    }

    auto ppool = root_sim_->pool();
    if (ppool && !offs.empty()) {
        std::vector<SimPool::ProbeCommandsRequest> reqs;
        bool all_nonempty = true;
        for (const auto& off : offs) {
            std::vector<std::string> cmds;
            for (const auto& s : off) cmds.insert(cmds.end(), s.commands.begin(), s.commands.end());
            if (cmds.empty()) { all_nonempty = false; break; }
            reqs.push_back({root_sim_, std::move(cmds)});
        }
        if (all_nonempty) {
            const bool need_bodies = objective_.has_value();
            auto states = ppool->probe_commands_many(reqs, need_bodies);
            const int root_deaths = root_->state.deaths;
            int passed = 0;
            std::vector<std::vector<SeekStep>> verify;
            for (std::size_t i = 0; i < states.size(); ++i) {
                if (states[i].deaths == root_deaths && arrived(states[i])) {
                    ++passed;
                } else if (states[i].deaths != root_deaths && arrived(states[i])) {
                    verify.push_back(offs[i]);
                }
            }
            if (!verify.empty()) {
                std::vector<std::pair<std::shared_ptr<PoolSim>, std::vector<SeekStep>>> plays;
                for (const auto& off : verify) {
                    std::vector<std::string> cmds;
                    for (const auto& s : off) cmds.insert(cmds.end(), s.commands.begin(), s.commands.end());
                    std::shared_ptr<PoolSim> copy;
                    if (ppool->workers() > 1) {
                        copy = root_sim_->fork_and_submit_many({cmds[0]}, need_bodies)[0];
                        copy->enqueue_commands(cmds, 1);
                    } else {
                        copy = root_sim_->fork();
                        for (const auto& c : cmds) copy->send(c);
                    }
                    plays.emplace_back(std::move(copy), off);
                }
                auto res = read_many(plays, need_bodies);
                for (const auto& r : res) if (r.has_value()) ++passed;
            }
            return passed;
        }
    }
    return 0;
}

void Seeker::close(SeekNode* keep, const std::unordered_set<SeekNode*>& keep_set) {
    std::unordered_set<SeekNode*> prot = keep_set;
    prot.insert(root_);
    if (keep) prot.insert(keep);

    std::vector<std::shared_ptr<PoolSim>> closing;
    std::unordered_set<PoolSim*> seen;
    auto collect = [&](SeekNode* n) {
        if (!n || !n->sim || prot.count(n)) return;
        if (seen.insert(n->sim.get()).second) closing.push_back(std::move(n->sim));
        else n->sim.reset();
    };
    for (auto& [_, n] : nodes_) collect(n);
    for (SeekNode* n : arrivals_) collect(n);
    if (keep_set.empty()) {
        std::vector<SeekNode*> kept_arr;
        for (SeekNode* n : arrivals_) if (prot.count(n)) kept_arr.push_back(n);
        arrivals_ = std::move(kept_arr);
    }
    close_sims_vec(closing, false);
}

std::vector<std::string> node_commands(const SeekNode* node) {
    std::vector<std::vector<std::string>> chunks;
    for (const SeekNode* n = node; n && n->parent != nullptr; n = n->parent) {
        chunks.push_back(n->commands);
    }
    std::vector<std::string> out;
    for (auto it = chunks.rbegin(); it != chunks.rend(); ++it) {
        out.insert(out.end(), it->begin(), it->end());
    }
    return out;
}

std::vector<std::string> node_labels(const SeekNode* node) {
    std::vector<std::string> out;
    for (const SeekNode* n = node; n && n->parent != nullptr; n = n->parent) {
        out.push_back(n->label);
    }
    std::reverse(out.begin(), out.end());
    return out;
}

} // namespace btk::autoplay
