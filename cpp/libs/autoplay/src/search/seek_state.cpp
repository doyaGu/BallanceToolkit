#include "seek_detail.hpp"

#include <algorithm>
#include <cmath>

namespace btk::autoplay {
namespace {

using seek_detail::mul_row_3x3;

inline uint64_t hash_mix(uint64_t h, uint64_t v) noexcept {
    h ^= v + 0x9E3779B97F4A7C15ull + (h << 6) + (h >> 2);
    return h;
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

bool is_roll_step(const StepKind& sk) noexcept {
    return sk.tag == StepTag::RollOpen || sk.tag == StepTag::RollEdge ||
           sk.tag == StepTag::RollNarrow || sk.tag == StepTag::RollBeam;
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
    if (k.collected.hit) {
        h = hash_mix(h, k.collected.hit);
        for (auto plane : k.collected.pieces) h = hash_mix(h, plane);
    }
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
    if (k.collected.hit) {
        h = hash_mix(h, k.collected.hit);
        for (auto plane : k.collected.pieces) h = hash_mix(h, plane);
    }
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
      mode_(cfg.mode),
      rewards_(std::move(cfg.rewards)),
      target_(cfg.target),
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
    if (mode_ == TasMode::hr) k.collected = rewards_.mask(state);
    k.moved = moved(state);
    return k;
}

SpotStateKey Seeker::make_spot(const btk::runtime::State& state) {
    SpotStateKey k;
    k.sx = static_cast<int32_t>(std::floor(state.at.x / kSpotXZ));
    k.sy = static_cast<int32_t>(std::floor(state.at.y / kSpotY));
    k.sz = static_cast<int32_t>(std::floor(state.at.z / kSpotXZ));
    k.ball_idx = static_cast<int8_t>(ball_to_lex(state.ball));
    if (mode_ == TasMode::hr) k.collected = rewards_.mask(state);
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
    double so_far = static_cast<double>(node->state.frame - root_->state.frame);
    if (mode_ == TasMode::hr && node->state.energy && root_->state.energy) {
        // Reward gains, but cap the queue bias so a detour cannot starve progress.
        const auto gain = node->state.energy->score() - root_->state.energy->score();
        so_far -= std::clamp(static_cast<double>(gain), 0.0, 440.0);
    }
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

} // namespace btk::autoplay
