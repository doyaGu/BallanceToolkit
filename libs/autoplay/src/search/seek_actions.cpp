#include "seek_detail.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdio>

namespace btk::autoplay {
namespace {

using seek_detail::fmt_0f;
using seek_detail::fmt_g;
using seek_detail::make_sp;
using seek_detail::mul_row_3x3;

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

auto step_command(int frames, int keys) {
    return "step " + std::to_string(frames) + " " + std::to_string(keys);
}

bool axis_aligned_step(double dx, double dz) noexcept {
    return (std::abs(dx) == 1.0 && dz == 0.0) || (std::abs(dz) == 1.0 && dx == 0.0);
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

} // namespace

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
                            step_command(kPushArmSettle, 0),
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
                step_command(2 * kSettleStep, 0)};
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

// An early lateral impulse lets the ball coast past the trigger on a descent.
// The timing fractions are search heuristics relative to the estimated run.
void Seeker::downhill_detours(const btk::runtime::State& state, Options& found) const {
    const auto camera = btk::runtime::validate_camera_axes(state.camera);
    if (!camera) return;
    const int ball = ball_to_lex(state.ball);
    for (const auto& t : guide_->ways().trafos) {
        if (t.bidx == ball || state.at.y - kBallUp - t.y < kTrafoReach) continue;
        const double dx = t.x - state.at.x;
        const double dz = t.z - state.at.z;
        const double distance = std::hypot(dx, dz);
        if (distance < 4 * kTrafoReach || distance > 12 * kTrafoReach) continue;

        // A single movement key must point through the trigger, leaving the
        // other axis free to steer around either side.
        const int forward = btk::runtime::world_dir_to_key(dx, dz, camera);
        const bool longitudinal = forward == btk::runtime::kKeyUp || forward == btk::runtime::kKeyDown;
        if (!longitudinal && forward != btk::runtime::kKeyLeft && forward != btk::runtime::kKeyRight) continue;
        const auto& [fx, fz, rx, rz] = *camera;
        const double miss = longitudinal ? dx * fz - dz * fx : dx * rz - dz * rx;
        if (std::abs(miss) > kTrafoReach) continue;

        const int left = btk::runtime::world_dir_to_key(-dz, dx, camera);
        const int right = btk::runtime::world_dir_to_key(dz, -dx, camera);
        if (!left || !right || ((left | right) & forward)) continue;
        const double travel = distance * kFramesACell;
        const int lead = static_cast<int>(std::round(travel / 16));
        const int drift = static_cast<int>(std::round(travel / 6));
        const int turn = static_cast<int>(std::round(travel * 5 / 8));
        for (int side : {left, right}) {
            const int back = side == left ? right : left;
            found.push_back(OptionRec{
                "bypass transformer",
                {step_command(lead, forward), step_command(drift, forward | side),
                 step_command(turn - lead - drift, forward), step_command((turn + 1) / 2, forward | back)},
                0.0, "", "",
            });
        }
    }
}

// A lateral flight can be infeasible on rails that constrain the ball to
// their axis. Look behind the landing for a bend joining both runs.
bool rail_turn(const Terrain& ground, btk::core::Vec3d at, btk::core::Vec3d exit,
               int dx, int dz, SteerPoint (&points)[6]) noexcept {
    if (!axis_aligned_step(dx, dz)) return false;
    const double width = (exit.x - at.x) * dz - (exit.z - at.z) * dx;
    const double radius = std::abs(width) / 2;
    if (radius < 2 * kBallUp || radius > 8 * kBallUp) return false;

    auto point = [&](double back, double across) {
        return make_sp(at.x - back * dx + across * width * dz, at.z - back * dz - across * width * dx);
    };
    auto supported_at = [&](double back, double across) {
        const auto p = point(back, across);
        const auto height = at_rest(ground, p.x, p.z, at.y);
        return height && std::abs(*height - at.y) < kBallUp;
    };
    if (!supported_at(0, 1) || supported_at(0, 0.5)) return false;

    // Sample just inside each rail to tolerate cell rounding at the rim.
    for (int cell = 1; cell < 128; ++cell) {
        const double back = cell * kCellSize;
        if (!supported_at(back, 0.05) || !supported_at(back, 0.95)) break;
        if (back < 2 * radius || !supported_at(back, 0.5)) continue;
        const double apex = back + 2 * kBallUp;
        if (!supported_at(apex, 0.5)) continue;
        // Sample the semicircle at 45 degree intervals.
        constexpr double diagonal = 0.7071067811865476;
        const double shoulder = apex - (1 - diagonal) * radius;
        points[0] = point(apex - radius, 0);
        points[1] = point(shoulder, (1 - diagonal) / 2);
        points[2] = point(apex, 0.5);
        points[3] = point(shoulder, (1 + diagonal) / 2);
        points[4] = point(apex - radius, 1);
        points[5] = point(0, 1);
        return true;
    }
    return false;
}

void Seeker::rail_detour(const btk::runtime::State& state, const Guide::TraceResult& trace, Options& found) const {
    const auto& ways = guide_->ways();
    constexpr int alignment = 6;
    for (std::size_t i = 0; i + 1 + alignment < trace.places.size(); ++i) {
        if (ways.kinds[trace.steps[i].kind_id].tag != StepTag::Flight) continue;
        const auto& from = trace.places[i];
        const auto& to = trace.places[i + 1];
        const auto& exit = trace.places[i + 1 + alignment];
        const double gap_x = std::abs(to.x - from.x);
        const double gap_z = std::abs(to.z - from.z);
        if (std::hypot(gap_x, gap_z) < 4 * kBallUp || std::abs(from.y - to.y) > kBallUp ||
            std::abs(state.at.y - kBallUp - from.y) > kBallUp) continue;

        const int dx = gap_x > gap_z ? 0 : (exit.x > to.x ? 1 : -1);
        const int dz = gap_x > gap_z ? (exit.z > to.z ? 1 : -1) : 0;
        const int along = btk::runtime::world_dir_to_key(dx, dz, state.camera);
        SteerPoint turn[6];
        if (!along || !rail_turn(ways.ground, {state.at.x, from.y, state.at.z}, exit, dx, dz, turn)) continue;
        const auto steer = "steer 1600 0 pace=0.7 " +
            format_steer_points({turn[0], turn[1], turn[2], turn[3], turn[4], turn[5]});
        found.push_back(OptionRec{"rail turn", {steer}, 0.0, "", ""});
        for (int frames : {100, 200, 260}) {
            found.push_back(OptionRec{"rail turn", {steer, step_command(frames, along)}, 0.0, "", ""});
        }
        return;
    }
}

// Follow the same surface across the ridge. A drop alone, a gap or a
// different floor underneath the track cannot provide the far bank.
bool has_trough_crossing(const Terrain& ground, btk::core::Vec3d at, int dx, int dz) noexcept {
    if (!axis_aligned_step(dx, dz)) return false;
    constexpr int min_span = 12;
    constexpr int max_span = 28;
    double previous = at.y - kBallUp;
    double bottom = previous;
    double crest = previous;
    for (int step = 1; step <= max_span; ++step) {
        const double distance = step * kCellSize;
        const auto y = at_rest(ground, at.x + dx * distance, at.z + dz * distance, previous);
        if (!y || std::abs(*y - previous) > kBallUp) break;
        previous = *y;
        if (*y < bottom && crest - bottom < 2 * kBallUp) {
            bottom = *y;
            crest = *y;
        }
        crest = std::max(crest, *y);
        if (step >= min_span && crest - bottom >= 2 * kBallUp &&
            std::abs(*y - bottom) <= kBallUp && crest - *y >= 2 * kBallUp)
            return true;
    }
    return false;
}

void Seeker::trough_crossings(const btk::runtime::State& state, Options& found) const {
    const auto& at = state.at;
    const auto target = guide_->goal();
    auto cross = [&](int dx, int dz) {
        // At high longitudinal speed the ball leaves the overlap before the turn.
        const double along = state.velocity.x * dz - state.velocity.z * dx;
        if (std::abs(along) >= kCellSize / kFramesACell) return;
        if (!has_trough_crossing(guide_->ways().ground, at, dx, dz)) return;
        const int across = btk::runtime::world_dir_to_key(dx, dz, state.camera);
        const int back = btk::runtime::world_dir_to_key(-dx, -dz, state.camera);
        if (!across || !back) return;

        // Build speed on the opposite bank, then hold through the crest.
        constexpr int stride = static_cast<int>(3 * kFramesACell);
        for (int run = 2 * stride; run <= 7 * stride; run += stride) {
            found.push_back(OptionRec{
                "cross trough", {step_command(run, back), step_command(run + 5 * stride, across)},
                0.0, "", "",
            });
        }
    };
    if (target.x != at.x) cross(target.x < at.x ? -1 : 1, 0);
    if (target.z != at.z) cross(0, target.z < at.z ? -1 : 1);
}

// The shortest flat route can follow the rim around a bank. Try crossing
// diagonally from the outside of a right-angle bend with room for a run-up.
void Seeker::bank_runs(const btk::runtime::State& state, const Guide::TraceResult& trace, Options& found) const {
    constexpr int span = 3;
    constexpr int stride = static_cast<int>(2 * span * kFramesACell);
    const auto& ground = guide_->ways().ground;
    const auto& path = trace.places;
    for (std::size_t i = span; i + 1 + span < path.size(); ++i) {
        const auto& a = path[i];
        const auto& b = path[i + 1];
        const double ix = (a.x - path[i - span].x) / (span * kCellSize);
        const double iz = (a.z - path[i - span].z) / (span * kCellSize);
        const double ox = (path[i + 1 + span].x - b.x) / (span * kCellSize);
        const double oz = (path[i + 1 + span].z - b.z) / (span * kCellSize);
        if (!axis_aligned_step(ix, iz) || !axis_aligned_step(ox, oz)) continue;
        if (ix * ox + iz * oz != 0.0 || std::hypot(b.x - a.x, b.z - a.z) > 1.5 * kCellSize) continue;

        // Intersect the straight sections across a clipped corner, then
        // sample one span inside both legs to check the height of the bank.
        const double x = ix != 0.0 ? b.x : a.x;
        const double z = iz != 0.0 ? b.z : a.z;
        const double dx = ox - ix;
        const double dz = oz - iz;
        const int col = static_cast<int>(std::floor(x / kCellSize)) + span * static_cast<int>(dx);
        const int row = static_cast<int>(std::floor(z / kCellSize)) + span * static_cast<int>(dz);
        const auto layers = ground.layers_at(col, row);
        if (std::none_of(layers.begin(), layers.end(), [&](double h) {
            return h > a.y + kBallUp && h < a.y + 2 * kBallUp;
        })) continue;

        const int across = btk::runtime::world_dir_to_key(dx, dz, state.camera);
        const int along = btk::runtime::world_dir_to_key(ox, oz, state.camera);
        if (!across || !along) continue;
        const auto before = found.size();
        for (double offset : {kBallUp, kBallUp + 0.5 * kCellSize}) {
            const double sx = x - offset * dx;
            const double sz = z - offset * dz;
            if (!supported({sx, a.y + kBallUp, sz})) continue;
            const double distance = std::hypot(sx - state.at.x, sz - state.at.z);
            const int cap = static_cast<int>(distance / kSlowest) + kSpareFrames;
            found.push_back(OptionRec{
                "cross bank",
                {"steer " + std::to_string(cap) + " 0 " + fmt_g(sx) + "," + fmt_g(sz) + ",,precision",
                 step_command(2 * stride, across), step_command(stride, along)},
                0.0, "", "",
            });
        }
        if (found.size() != before) return;
    }
}

Seeker::LookaheadInfo Seeker::lookahead_scan(
    const Guide::TraceResult& tr, bool need_first_hard, bool need_mech) {
    LookaheadInfo info;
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

Seeker::Options Seeker::options(SeekNode* node) {
    const auto& state = node->state;
    int turn = node->rounds;
    guide_ = node->guide;
    Options found;
    // Old hosts lack hit observations. Keep their proximity-based detours.
    if (node->rounds == 0 && !rewards_.items.empty()) {
        for (const auto& reward : rewards_.items) {
            if ((target_ && reward.bit != target_) || (node->key.collected.hit & reward.bit)) continue;
            const auto& pos = reward.at;
            const double dist = std::hypot(pos.x - state.at.x, pos.z - state.at.z);
            if (dist < 2.0 || dist > 24.0 || std::abs(pos.y - state.at.y) > 5.0) continue;
            const auto target = fmt_2f(pos.x) + "," + fmt_2f(pos.z);
            found.push_back(OptionRec{"collect " + target, {"steer 240 0 " + target}, 0.0, "", ""});
        }
    }

    if (!racing_) {
        const auto spot = make_spot(*node);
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
    Guide::TraceResult trace;
    if (!racing_) {
        const bool first_hard = turn == 0 || turn == 1;
        const double need = std::max({kNarrowLookahead, first_hard ? 32.0 : 0.0, need_mech ? 20.0 : 0.0});
        const double horizon = need_mech && state.ball == "Wood" ? 3 * kNarrowLookahead : need;
        trace = guide_->trace_from(state.at, state.ball, horizon);
        la = lookahead_scan(trace, first_hard, need_mech);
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
                {step_command(frames_step, k)},
                0.0, "", "",
            });
        }
        if (turn == 2) {
            for (auto& [lbl, cmd] : pushes(state)) {
                found.push_back(OptionRec{std::move(lbl), {std::move(cmd)}, 0.0, "", ""});
            }
        } else {
            for (int w : {60, 150}) {
                found.push_back(OptionRec{"wait " + std::to_string(w), {step_command(w, 0)}, 0.0, "", ""});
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
            const int key = kKeys[choice(rng_, static_cast<uint32_t>(kKeys.size()))];
            const int fr = 10 + static_cast<int>(choice(rng_, 81));
            found.push_back(OptionRec{
                "keys " + std::to_string(key) + " " + std::to_string(fr),
                {step_command(fr, key)},
                0.0, "", "",
            });
        }
    }

    if (need_mech) {
        if (state.ball == "Wood") {
            rail_detour(state, trace, found);
            trough_crossings(state, found);
        }
        if (node == root_) downhill_detours(state, found);
        if (state.ball == "Wood") bank_runs(state, trace, found);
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

} // namespace btk::autoplay
