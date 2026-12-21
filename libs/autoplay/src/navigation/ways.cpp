#include "btk/autoplay/guide.hpp"
#include "btk/game/catalog.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <limits>
#include <queue>
#include <regex>
#include <sstream>

namespace btk::autoplay {
namespace {

constexpr std::array<double, 6> kFalls = {1.0, 2.0, 5.0, 10.0, 20.0, 40.0};

inline double fall_band(double value) noexcept {
    for (double b : kFalls) {
        if (value <= b) return b;
    }
    return kFalls.back();
}

inline uint64_t pack_node_key(int32_t i, int32_t j, int32_t k) noexcept {
    // 26-bit signed i, 26-bit signed j, 12-bit unsigned k -> bijective 64-bit key
    const uint64_t ui = static_cast<uint64_t>(static_cast<uint32_t>(i)) & 0x3FFFFFFULL;
    const uint64_t uj = static_cast<uint64_t>(static_cast<uint32_t>(j)) & 0x3FFFFFFULL;
    const uint64_t uk = static_cast<uint64_t>(static_cast<uint32_t>(k)) & 0xFFFULL;
    return (ui << 38) | (uj << 12) | uk;
}

inline uint64_t pack_edge_u64(uint32_t u, uint32_t v) noexcept {
    return (static_cast<uint64_t>(u) << 32) | static_cast<uint64_t>(v);
}

inline uint64_t pack_edge_ball_u64(uint32_t u, uint32_t v, int bidx) noexcept {
    // Mix bidx cleanly via distinct high bits (u, v < 2^28)
    return (static_cast<uint64_t>(bidx & 3) << 60) |
           (static_cast<uint64_t>(u & 0x3FFFFFFFu) << 30) |
           static_cast<uint64_t>(v & 0x3FFFFFFFu);
}

inline int32_t floor_div(int32_t a, int32_t b) noexcept {
    int32_t q = a / b;
    int32_t r = a % b;
    if (r != 0 && ((r < 0) != (b < 0))) --q;
    return q;
}

inline SpotKey spot_of_place(btk::core::Vec3d p) noexcept {
    return SpotKey{
        static_cast<int32_t>(std::floor(p.x / kPlaceXZ)),
        static_cast<int32_t>(std::floor(p.y / kPlaceY)),
        static_cast<int32_t>(std::floor(p.z / kPlaceXZ)),
    };
}

double seg_sphere_param(
    double ax, double ay, double az,
    double bx, double by, double bz,
    double cx, double cy, double cz,
    double r_sq) noexcept {
    const double abx = bx - ax, aby = by - ay, abz = bz - az;
    const double denom = abx * abx + aby * aby + abz * abz;
    if (denom <= 1e-12) {
        const double dx = ax - cx, dy = ay - cy, dz = az - cz;
        return (dx * dx + dy * dy + dz * dz < r_sq) ? 0.0 : -1.0;
    }
    double t = ((cx - ax) * abx + (cy - ay) * aby + (cz - az) * abz) / denom;
    if (t < 0.0) t = 0.0;
    else if (t > 1.0) t = 1.0;
    const double dx = ax + t * abx - cx;
    const double dy = ay + t * aby - cy;
    const double dz = az + t * abz - cz;
    return (dx * dx + dy * dy + dz * dz < r_sq) ? t : -1.0;
}

double fan_glide_drop(
    double dx, double dz, double hx, double hz, double extra_entry = 0.0) noexcept {
    const double dist = std::hypot(dx, dz);
    if (dist <= 1e-9) return 0.0;
    const double ux = std::abs(dx) / dist;
    const double uz = std::abs(dz) / dist;
    const double gain = 1.0 / std::max(ux, uz);
    const double r_exit = std::min(hx / std::max(ux, 1e-9), hz / std::max(uz, 1e-9));
    const double free_d = dist - r_exit - extra_entry;
    if (free_d <= 0.0) return 0.0;

    const auto& params = btk::game::ball_flight_params("Paper");
    const double k = params.drag;
    const double vt = params.gravity / k;
    const double v0 = kLiftExitSpeed * gain;
    const double cruise = params.air_accel * kLiftThrustScale * gain / k;
    double t = free_d / std::max(cruise, 1e-6);
    for (int iter = 0; iter < 8; ++iter) {
        const double kt = std::min(k * t, 700.0);
        const double e = std::exp(-kt);
        const double a_int = -std::expm1(-kt) / k;
        const double f_val = v0 * a_int + cruise * (t - a_int) - free_d;
        const double df = v0 * e + cruise * (1.0 - e);
        if (df < 1e-12) break;
        t = std::max(0.0, t - f_val / df);
        if (std::abs(f_val) < 1e-7) break;
    }
    const double a_int = -std::expm1(-std::min(k * t, 700.0)) / k;
    return std::max(0.0, vt * t - (kLiftExitVy + vt) * a_int);
}

bool trafo_is_cliff_trap(
    const Terrain& ground, double tx, double ty, double tz, int bidx) noexcept {
    if (bidx < 0 || bidx >= 3) return false;
    const double limit = kGradeLimitsLex[static_cast<std::size_t>(bidx)];
    if (!std::isfinite(limit)) return false;
    const int32_t ci = static_cast<int32_t>(std::floor(tx / kCellSize));
    const int32_t cj = static_cast<int32_t>(std::floor(tz / kCellSize));
    const auto hs0 = ground.layers_at(ci, cj);
    if (hs0.empty()) return false;
    double h0 = hs0[0];
    for (double v : hs0) {
        if (std::abs(v - ty) < std::abs(h0 - ty)) h0 = v;
    }
    constexpr std::array<std::pair<int32_t, int32_t>, 4> kCard = {{{1, 0}, {-1, 0}, {0, 1}, {0, -1}}};
    for (const auto& [di, dj] : kCard) {
        const auto hp_s = ground.layers_at(ci + 2 * di, cj + 2 * dj);
        const auto hm_s = ground.layers_at(ci - 2 * di, cj - 2 * dj);
        if (hp_s.empty() || hm_s.empty()) continue;
        double hp = hp_s[0];
        for (double v : hp_s) if (std::abs(v - h0) < std::abs(hp - h0)) hp = v;
        double hm = hm_s[0];
        for (double v : hm_s) if (std::abs(v - h0) < std::abs(hm - h0)) hm = v;
        if (std::abs(hp - h0) >= 2.5 || std::abs(hm - h0) >= 2.5) continue;
        if ((hm - hp) / (4.0 * kCellSize) <= limit) continue;
        double prev = h0;
        for (int step = 1; step < 8; ++step) {
            const auto hs = ground.layers_at(ci + step * di, cj + step * dj);
            bool found_c = false;
            double best_c = 0.0;
            for (double v : hs) {
                if (v >= prev - 3.5 && v <= prev + 1.0) {
                    if (!found_c || std::abs(v - prev) < std::abs(best_c - prev)) {
                        found_c = true;
                        best_c = v;
                    }
                }
            }
            if (!found_c) {
                bool has_drop = false;
                for (double v : hs) {
                    if (v >= prev - 8.0 && v < prev - 3.5) {
                        has_drop = true;
                        break;
                    }
                }
                if (!has_drop) return true;
                break;
            }
            prev = best_c;
        }
    }
    return false;
}

bool is_smooth_curved_ramp(
    const Terrain& ground, int32_t i, int32_t j, int32_t cx, int32_t cz, double h, double hh) noexcept {
    double prev_rise = hh - h;
    if (prev_rise <= 0.35) return false;
    double cur_h = h;
    for (int step = 1; step < 5; ++step) {
        const auto phs = ground.layers_at(i - step * cx, j - step * cz);
        if (phs.empty()) return false;
        double ph = phs[0];
        if (phs.size() > 1) {
            for (double v : phs) if (std::abs(v - cur_h) < std::abs(ph - cur_h)) ph = v;
        }
        const double r = cur_h - ph;
        if (r < 0.20 || std::abs(prev_rise - r) > 0.35) return false;
        prev_rise = r;
        cur_h = ph;
    }
    return true;
}

bool is_wall_skirt_climb(
    const Terrain& ground, int32_t i, int32_t j, int32_t di, int32_t dj,
    double h, double hh, double step_len) noexcept {
    const double rise = hh - h;
    if (rise <= 0.35) return false;

    struct CheckDir { int32_t cx, cz; double clen; };
    CheckDir checks[3];
    int n_checks = 0;
    if (di == 0 || dj == 0) {
        checks[n_checks++] = {di, dj, step_len};
    } else {
        checks[n_checks++] = {di, dj, step_len};
        checks[n_checks++] = {di, 0, kCellSize};
        checks[n_checks++] = {0, dj, kCellSize};
    }

    auto nearest_h = [](std::span<const double> hs, double ref) noexcept -> double {
        double best = hs[0];
        for (std::size_t k = 1; k < hs.size(); ++k) {
            if (std::abs(hs[k] - ref) < std::abs(best - ref)) best = hs[k];
        }
        return best;
    };

    for (int ci = 0; ci < n_checks; ++ci) {
        const auto& chk = checks[ci];
        if (chk.cx == di && chk.cz == dj) {
            if (is_smooth_curved_ramp(ground, i, j, chk.cx, chk.cz, h, hh)) return false;
        } else {
            const auto h1s = ground.layers_at(i + chk.cx, j + chk.cz);
            if (!h1s.empty() && is_smooth_curved_ramp(ground, i, j, chk.cx, chk.cz, h, nearest_h(h1s, h))) {
                return false;
            }
        }
    }

    if (rise > 0.85) {
        const int32_t ni = i + di, nj = j + dj;
        constexpr std::array<std::pair<int32_t, int32_t>, 4> kCard = {{{1, 0}, {-1, 0}, {0, 1}, {0, -1}}};
        for (const auto& [fi, fj] : kCard) {
            if (fi * di + fj * dj < 0) continue;
            const auto fhs = ground.layers_at(ni + fi, nj + fj);
            if (!fhs.empty()) {
                const double fh = nearest_h(fhs, hh);
                if (fh - hh >= 0.35 && fh - h >= 1.55) return true;
            }
        }
    }

    for (int ci = 0; ci < n_checks; ++ci) {
        const auto& chk = checks[ci];
        const double min_two = 1.44 * chk.clen;
        bool has_h1 = false;
        double h1 = 0.0;
        if (chk.cx == di && chk.cz == dj) {
            has_h1 = true;
            h1 = hh;
        } else {
            const auto h1s = ground.layers_at(i + chk.cx, j + chk.cz);
            if (!h1s.empty()) {
                has_h1 = true;
                h1 = nearest_h(h1s, h);
            }
        }
        if (has_h1 && h1 - h > 0.35) {
            const auto h2s = ground.layers_at(i + 2 * chk.cx, j + 2 * chk.cz);
            if (!h2s.empty()) {
                const double h2 = nearest_h(h2s, h1);
                if (h2 - h1 > 0.35 && h2 - h >= min_two) return true;
            }
        }
        if (chk.cx == di && chk.cz == dj) {
            const auto h0s = ground.layers_at(i - chk.cx, j - chk.cz);
            if (!h0s.empty()) {
                const double h0 = nearest_h(h0s, h);
                if (h - h0 > 0.35 && hh - h0 >= min_two) return true;
            }
        } else {
            const auto h0s = ground.layers_at(i + di - chk.cx, j + dj - chk.cz);
            if (!h0s.empty()) {
                const double h0 = nearest_h(h0s, hh);
                if (hh - h0 > 0.35) {
                    const auto h00s = ground.layers_at(i + di - 2 * chk.cx, j + dj - 2 * chk.cz);
                    if (!h00s.empty()) {
                        const double h00 = nearest_h(h00s, h0);
                        if (h0 - h00 > 0.35 && hh - h00 >= min_two) return true;
                    }
                }
            }
        }
    }
    return false;
}

bool fan_path_clear(
    const Terrain& ground,
    double x0, double z0, double y_exit,
    double x1, double z1, double y_land) noexcept {
    const double dx = x1 - x0, dz = z1 - z0;
    const double dist = std::hypot(dx, dz);
    if (dist <= 5.5) return true;
    const double ux = dx / dist, uz = dz / dist;
    const double hi_cap = std::max(y_exit, y_land) - kBallUp + kOverhead;
    double r = 2.5;
    const double end_r = dist - 2.0;
    const double inv_d = 1.0 / dist;
    int32_t seen_i = std::numeric_limits<int32_t>::min();
    int32_t seen_j = std::numeric_limits<int32_t>::min();
    while (r < end_r) {
        const int32_t ci = static_cast<int32_t>(std::floor((x0 + ux * r) / kCellSize));
        const int32_t cj = static_cast<int32_t>(std::floor((z0 + uz * r) / kCellSize));
        if (ci != seen_i || cj != seen_j) {
            seen_i = ci;
            seen_j = cj;
            const double t = r * inv_d;
            const double y_bot = y_exit + (y_land - y_exit) * (t * t) - kBallUp;
            for (const auto& sp : ground.spans_at(ci, cj)) {
                if (sp.under < y_bot + kClear && sp.top > y_bot + 1.2) return false;
            }
            for (double h : ground.layers_at(ci, cj)) {
                if (h > y_bot + 1.2 && h < hi_cap) return false;
            }
        }
        r += 1.5;
    }
    return true;
}

bool matches_mechanism_spec(std::string_view name, const std::set<std::string>& specs) {
    if (specs.empty()) return false;
    if (specs.count(std::string(name))) return true;
    const auto colon = name.find(':');
    if (colon != std::string_view::npos) {
        if (specs.count(std::string(name.substr(0, colon)))) return true;
        if (specs.count(std::string(name.substr(colon + 1)))) return true;
    }
    return specs.count(part_kind(name)) > 0;
}

bool unstable_flight_endpoint(
    const std::unordered_map<uint32_t, std::string>& on_top,
    uint32_t from_nid, uint32_t to_nid, double speed, double fall) {
    if (speed <= 0.1 && fall >= 3.0) return false;
    if (auto it = on_top.find(from_nid); it != on_top.end() && part_kind(it->second) == "P_Modul_19_Flaps") {
        return true;
    }
    if (auto it = on_top.find(to_nid); it != on_top.end() && part_kind(it->second) == "P_Modul_19_Flaps") {
        return true;
    }
    return false;
}

std::string fmt_num(double v) {
    std::ostringstream oss;
    oss << std::setprecision(12) << v;
    return oss.str();
}

// Rays revisit the same columns for different launch heights and directions.
// Preserve the terrain's column order and include walls in otherwise empty cells.
class FlightGrid {
public:
    struct Column {
        uint32_t layer = 0, span = 0; // One-based indexes. Zero means absent.
    };

    explicit FlightGrid(const Terrain& ground) : terrain_(ground) {
        constexpr std::size_t min_cells = 64;
        constexpr uint64_t max_cells = (8u << 20) / sizeof(Column);
        if (ground.cell_count() < min_cells) return;

        Cell lo = unpack_cell(ground.layers.cell_keys.front()), hi = lo;
        for (uint64_t key : ground.layers.cell_keys) {
            const auto c = unpack_cell(key);
            lo.i = std::min(lo.i, c.i);
            lo.j = std::min(lo.j, c.j);
            hi.i = std::max(hi.i, c.i);
            hi.j = std::max(hi.j, c.j);
        }
        // Include the entire run-up and flight envelope in the table. Wide
        // sparse maps keep using the original hash indexes.
        constexpr int pad = std::max(kFlightRange, kRunUp);
        static_assert(kCellSize == 1.0 && pad >= 2);
        left_ = int64_t{lo.i} - pad;
        front_ = int64_t{lo.j} - pad;
        const uint64_t width = hi.i - left_ + pad + 1;
        const uint64_t height = hi.j - front_ + pad + 1;
        if (width > max_cells / height) return;
        stride_ = static_cast<std::size_t>(width);
        cells_.resize(static_cast<std::size_t>(width * height));
        auto fill = [&](const auto& keys, uint32_t Column::*slot) {
            for (std::size_t k = 0; k < keys.size(); ++k) {
                const Cell c = unpack_cell(keys[k]);
                const auto x = static_cast<uint64_t>(c.i - left_);
                const auto z = static_cast<uint64_t>(c.j - front_);
                if (x < width && z < height)
                    cells_[z * stride_ + x].*slot = static_cast<uint32_t>(k + 1);
            }
        };
        fill(ground.layers.cell_keys, &Column::layer);
        fill(ground.spans.cell_keys, &Column::span);
    }

    Column column(int32_t i, int32_t j) const noexcept {
        if (stride_) {
            const auto x = static_cast<std::size_t>(i - left_);
            const auto z = static_cast<std::size_t>(j - front_);
            return cells_[z * stride_ + x];
        }
        const auto key = pack_cell(i, j);
        const auto* layer = terrain_.layers.index.find(key);
        const auto* span = terrain_.spans.empty() ? nullptr : terrain_.spans.index.find(key);
        return {layer ? *layer + 1 : 0, span ? *span + 1 : 0};
    }

    std::span<const double> layers(int32_t i, int32_t j) const noexcept {
        const auto id = column(i, j).layer;
        return id ? terrain_.layers.col_values(id - 1) : std::span<const double>{};
    }

private:
    const Terrain& terrain_;
    int64_t left_ = 0, front_ = 0;
    std::size_t stride_ = 0;
    std::vector<Column> cells_;
};

} // namespace

std::string part_kind(std::string_view name) {
    const auto colon = name.rfind(':');
    std::string_view raw = (colon == std::string_view::npos) ? name : name.substr(colon + 1);
    std::size_t end = raw.size();
    while (end > 0 && (std::isdigit(static_cast<unsigned char>(raw[end - 1])) || raw[end - 1] == '_')) {
        --end;
    }
    std::string_view stripped = raw.substr(0, end);
    if (stripped == "P_Modul") {
        // Match ^(P_Modul_\d+)(?:_\d+)?$ without std::regex overhead
        constexpr std::string_view kPrefix = "P_Modul_";
        if (raw.size() > kPrefix.size() && raw.starts_with(kPrefix)) {
            std::size_t p = kPrefix.size();
            while (p < raw.size() && std::isdigit(static_cast<unsigned char>(raw[p]))) ++p;
            if (p > kPrefix.size()) {
                std::size_t q = p;
                if (q < raw.size() && raw[q] == '_') {
                    ++q;
                    std::size_t d0 = q;
                    while (q < raw.size() && std::isdigit(static_cast<unsigned char>(raw[q]))) ++q;
                    if (q > d0 && q == raw.size()) return std::string(raw.substr(0, p));
                } else if (q == raw.size()) {
                    return std::string(raw.substr(0, p));
                }
            }
        }
    }
    return std::string(stripped);
}

bool is_fan_blocker_part(std::string_view part_name) {
    if (part_name.empty()) return false;
    return btk::game::is_fan_blocker_kind(part_kind(part_name));
}

bool StepKind::operator<(const StepKind& o) const {
    if (tag != o.tag) return tag < o.tag;
    if (inner_tag != o.inner_tag) return inner_tag < o.inner_tag;
    if (val1 != o.val1) return val1 < o.val1;
    if (val2 != o.val2) return val2 < o.val2;
    if (only_ball != o.only_ball) return only_ball < o.only_ball;
    return detail < o.detail;
}

std::string StepKind::head_name() const {
    switch (tag) {
        case StepTag::RollOpen:
        case StepTag::RollEdge:
        case StepTag::RollNarrow:
        case StepTag::RollBeam: return "roll";
        case StepTag::Climb: return "climb";
        case StepTag::Fall: return "fall";
        case StepTag::Flight: return "flight";
        case StepTag::Lift: return "lift";
        case StepTag::BlockedLift: return "blocked lift";
        case StepTag::BlockedLaunch: return "blocked launch";
        case StepTag::Push: return "push";
        case StepTag::Ride: return "ride";
        case StepTag::Grade: return "grade";
        case StepTag::Unknown: return "unknown";
        case StepTag::Momentum: return "momentum";
        case StepTag::SteepRoll: return "steep roll";
    }
    return "roll";
}

std::string StepKind::book_key() const {
    switch (tag) {
        case StepTag::RollOpen: return "roll|open";
        case StepTag::RollEdge: return "roll|edge";
        case StepTag::RollNarrow: return "roll|narrow";
        case StepTag::RollBeam: return "roll|beam";
        case StepTag::Climb: return "climb|" + std::to_string(static_cast<int>(val1));
        case StepTag::Fall: return "fall|" + fmt_num(val1);
        case StepTag::Flight: {
            std::string s = "flight|" + fmt_num(val1) + "|" + fmt_num(val2);
            if (only_ball >= 0) {
                s += "|";
                s += kBallsLex[static_cast<std::size_t>(only_ball)];
            }
            return s;
        }
        case StepTag::Lift: return "lift";
        case StepTag::BlockedLift: return "blocked lift|" + detail;
        case StepTag::BlockedLaunch: return "blocked launch|" + detail;
        case StepTag::Push: return "push|" + detail;
        case StepTag::Ride: return "ride|" + detail;
        case StepTag::Grade: {
            StepKind inner;
            inner.tag = inner_tag;
            inner.val1 = val2;
            inner.detail = detail;
            return "grade|" + fmt_num(val1) + "|" + inner.book_key();
        }
        case StepTag::Unknown:
            return detail.empty() ? "unknown" : ("unknown|" + detail);
        case StepTag::Momentum: return "momentum";
        case StepTag::SteepRoll: return "steep roll";
    }
    return "roll|open";
}

bool StepKind::flight_allowed(int bidx) const noexcept {
    if (tag != StepTag::Flight) return true;
    if (only_ball >= 0 && only_ball != bidx) return false;
    return val1 <= kTopSpeedLex[static_cast<std::size_t>(bidx)] +
                       kBallFlightMarginLex[static_cast<std::size_t>(bidx)] + 1e-9;
}

double StepKind::flight_doubt(int bidx, double scale) const noexcept {
    if (tag != StepTag::Flight) return 0.0;
    const double excess = std::max(0.0, val1 - kTopSpeedLex[static_cast<std::size_t>(bidx)]);
    return scale * excess * std::min(1.0, excess / kDoubtKnee);
}

// ---------------------------------------------------------------------------
// ForwardTree
// ---------------------------------------------------------------------------

ForwardTree::ForwardTree(
    const Ways* ways,
    uint32_t origin_sidx,
    std::vector<double> dist,
    std::vector<int32_t> pred,
    std::array<std::vector<double>, 3> price_by_bidx)
    : ways_(ways),
      origin_sidx_(origin_sidx),
      dist_(std::move(dist)),
      pred_(std::move(pred)),
      price_by_bidx_(std::move(price_by_bidx)) {}

int64_t ForwardTree::goal_sidx(btk::core::Vec3d at, std::string_view ball) const {
    if (!ways_) return -1;
    const int bidx = ball_to_lex(ball);
    if (bidx < 0) return -1;
    auto node = nearest_node(ways_->ground, {at.x, at.y - kBallUp, at.z}, 3);
    if (!node.has_value()) return -1;
    auto nid = ways_->find_nid(*node);
    if (!nid.has_value()) return -1;
    const int sw = ways_->switch_bidx[*nid];
    if (sw >= 0 && sw != bidx) return -1;
    return static_cast<int64_t>(*nid) * 3 + bidx;
}

double ForwardTree::cost(btk::core::Vec3d at, std::string_view ball) const {
    const int64_t sidx = goal_sidx(at, ball);
    if (sidx < 0 || static_cast<std::size_t>(sidx) >= dist_.size()) {
        return std::numeric_limits<double>::infinity();
    }
    return dist_[static_cast<std::size_t>(sidx)];
}

std::vector<StepRecord> ForwardTree::steps_to(btk::core::Vec3d at, std::string_view ball) const {
    std::vector<StepRecord> out;
    const int64_t gs = goal_sidx(at, ball);
    if (gs < 0 || static_cast<std::size_t>(gs) >= dist_.size()) return out;
    if (!std::isfinite(dist_[static_cast<std::size_t>(gs)])) return out;

    std::vector<uint32_t> chain;
    int64_t cur = gs;
    while (cur != static_cast<int64_t>(origin_sidx_)) {
        if (cur < 0 || static_cast<std::size_t>(cur) >= pred_.size()) return {};
        const int32_t p = pred_[static_cast<std::size_t>(cur)];
        if (p < 0) return {};
        chain.push_back(static_cast<uint32_t>(cur));
        cur = p;
    }
    chain.push_back(origin_sidx_);
    std::reverse(chain.begin(), chain.end());

    out.reserve(chain.size() - 1);
    for (std::size_t i = 0; i + 1 < chain.size(); ++i) {
        const uint32_t s0 = chain[i];
        const uint32_t s1 = chain[i + 1];
        const uint32_t pid = s0 / 3;
        const int before = static_cast<int>(s0 % 3);
        const uint32_t nid = s1 / 3;
        const auto& dear = price_by_bidx_[static_cast<std::size_t>(before)];
        double best_c = std::numeric_limits<double>::infinity();
        uint32_t best_k = 0;
        for (const auto& e : ways_->back[nid]) {
            if (e.prior_nid == pid) {
                const double c = static_cast<double>(e.length) + dear[e.kind_id];
                if (c < best_c) { best_c = c; best_k = e.kind_id; }
            }
        }
        if (before == kBallPaper) {
            for (const auto& e : ways_->lifts[nid]) {
                if (e.prior_nid == pid) {
                    const double c = static_cast<double>(e.length) + dear[e.kind_id];
                    if (c < best_c) { best_c = c; best_k = e.kind_id; }
                }
            }
        }
        out.push_back(StepRecord{
            ways_->id_to_node[pid],
            ways_->id_to_node[nid],
            static_cast<int8_t>(before),
            best_k,
        });
    }
    return out;
}

// ---------------------------------------------------------------------------
// Ways
// ---------------------------------------------------------------------------

std::optional<uint32_t> Ways::find_nid(Node n) const noexcept {
    const uint32_t* p = node_to_id.find(pack_node_key(n.i, n.j, n.k));
    if (!p) return std::nullopt;
    return *p;
}

uint32_t Ways::intern_kind(const StepKind& k) {
    if (auto it = kind_to_id.find(k); it != kind_to_id.end()) {
        return it->second;
    }
    const uint32_t id = static_cast<uint32_t>(kinds.size());
    kinds.push_back(k);
    kind_to_id.emplace(k, id);
    return id;
}

uint32_t Ways::unknown_kind(btk::core::Vec3d a, btk::core::Vec3d b) {
    double best_d = kByPart;
    std::string best_kind;
    for (const auto& [kname, at] : loose) {
        const double d = std::min(btk::core::v_dist(a, at), btk::core::v_dist(b, at));
        if (d < best_d) {
            best_d = d;
            best_kind = kname;
        }
    }
    StepKind sk;
    sk.tag = StepTag::Unknown;
    sk.detail = std::move(best_kind);
    return intern_kind(sk);
}

void Ways::invalidate_caches() const noexcept {
    state_csr_cache.reset();
    geo_csr_cache.reset();
    geo_csr_weights.clear();
    fwd_adj_cache.reset();
}

void Ways::init_nodes_from_terrain() {
    const std::size_t n_nodes = ground.layers.value_count();
    id_to_node.clear();
    places.clear();
    spots.clear();
    node_to_id.clear();

    id_to_node.reserve(n_nodes);
    places.reserve(n_nodes);
    spots.reserve(n_nodes);
    node_to_id.reserve(n_nodes);

    for (std::size_t col = 0; col < ground.layers.cell_count(); ++col) {
        const Cell c = unpack_cell(ground.layers.cell_keys[col]);
        const double cx = cell_centre(c.i);
        const double cz = cell_centre(c.j);
        const auto hs = ground.layers.col_values(col);
        for (std::size_t k = 0; k < hs.size(); ++k) {
            const uint32_t nid = static_cast<uint32_t>(id_to_node.size());
            const Node node{c.i, c.j, static_cast<int32_t>(k)};
            const btk::core::Vec3d pt{cx, hs[k], cz};
            id_to_node.push_back(node);
            places.push_back(pt);
            spots.push_back(spot_of_place(pt));
            node_to_id.insert_or_assign(pack_node_key(c.i, c.j, static_cast<int32_t>(k)), nid);
        }
    }
    switch_bidx.assign(n_nodes, -1);
    targets_bidx.assign(n_nodes, -1);
    trap_switch.assign(n_nodes, 0);
    dead.assign(n_nodes, 0);
    is_rim.assign(n_nodes, 0);
    width_kind.assign(n_nodes, 0);
    back.assign(n_nodes, {});
    lifts.assign(n_nodes, {});
}

void Ways::init_trafos(const std::map<std::string, btk::core::Vec3d>& trafo_map) {
    trafos.clear();
    std::fill(switch_bidx.begin(), switch_bidx.end(), static_cast<int8_t>(-1));
    std::fill(targets_bidx.begin(), targets_bidx.end(), static_cast<int8_t>(-1));
    std::fill(trap_switch.begin(), trap_switch.end(), static_cast<uint8_t>(0));

    for (const auto& [name, at] : trafo_map) {
        // Parse P_Trafo_<Kind>_...
        const auto p1 = name.find('_');
        const auto p2 = (p1 != std::string::npos) ? name.find('_', p1 + 1) : std::string::npos;
        if (p2 == std::string::npos) continue;
        const auto p3 = name.find('_', p2 + 1);
        const std::string_view kind_sv = (p3 == std::string::npos)
            ? std::string_view(name).substr(p2 + 1)
            : std::string_view(name).substr(p2 + 1, p3 - p2 - 1);
        const int bidx = ball_to_lex(kind_sv);
        if (bidx < 0) continue;

        trafos.push_back(TrafoEntry{at.x, at.y, at.z, static_cast<int8_t>(bidx), name});
        const bool is_trap = trafo_is_cliff_trap(ground, at.x, at.y, at.z, bidx);

        const int32_t i0 = static_cast<int32_t>(std::floor((at.x - kTrafoReach) / kCellSize));
        const int32_t i1 = static_cast<int32_t>(std::floor((at.x + kTrafoReach) / kCellSize));
        const int32_t j0 = static_cast<int32_t>(std::floor((at.z - kTrafoReach) / kCellSize));
        const int32_t j1 = static_cast<int32_t>(std::floor((at.z + kTrafoReach) / kCellSize));
        for (int32_t i = i0; i <= i1; ++i) {
            const double cx = cell_centre(i);
            for (int32_t j = j0; j <= j1; ++j) {
                const auto hs = ground.layers_at(i, j);
                if (hs.empty()) continue;
                const double cz = cell_centre(j);
                const double hdist = std::hypot(cx - at.x, cz - at.z);
                for (std::size_t k = 0; k < hs.size(); ++k) {
                    const double h = hs[k];
                    auto nid_opt = find_nid(Node{i, j, static_cast<int32_t>(k)});
                    if (!nid_opt) continue;
                    const uint32_t nid = *nid_opt;
                    const double d3 = std::sqrt(
                        (cx - at.x) * (cx - at.x) +
                        (h + kBallUp - at.y) * (h + kBallUp - at.y) +
                        (cz - at.z) * (cz - at.z));
                    if (d3 < kTrafoReach) {
                        switch_bidx[nid] = static_cast<int8_t>(bidx);
                        trap_switch[nid] = is_trap ? 1u : 0u;
                    }
                    if (std::abs(h - at.y) < 4.0 && hdist < kTrafoTarget) {
                        targets_bidx[nid] = static_cast<int8_t>(bidx);
                    }
                }
            }
        }
    }
}

void Ways::compute_grades() {
    grades.clear();
    struct DirInfo { int32_t di, dj; double ux, uz, length, min_rise; };
    std::array<DirInfo, 8> dirs{};
    int d_idx = 0;
    for (int32_t di = -1; di <= 1; ++di) {
        for (int32_t dj = -1; dj <= 1; ++dj) {
            if (!di && !dj) continue;
            const double h = std::hypot(static_cast<double>(di), static_cast<double>(dj));
            const double len = kGradeCells * kCellSize * h;
            dirs[d_idx++] = DirInfo{di, dj, di / h, dj / h, len, kMinGrade * len};
        }
    }

    for (std::size_t col = 0; col < ground.layers.cell_count(); ++col) {
        const Cell c = unpack_cell(ground.layers.cell_keys[col]);
        const auto hs = ground.layers.col_values(col);
        const uint32_t base_nid = ground.layers.offsets[col];
        for (const auto& d : dirs) {
            const auto ends = ground.layers_at(c.i + d.di * kGradeCells, c.j + d.dj * kGradeCells);
            if (ends.empty()) continue;
            double max_end = ends[0];
            for (std::size_t m = 1; m < ends.size(); ++m) {
                if (ends[m] > max_end) max_end = ends[m];
            }
            for (std::size_t k = 0; k < hs.size(); ++k) {
                const double h0 = hs[k];
                if (max_end - h0 <= d.min_rise) continue;
                double before = h0;
                bool ok = true;
                for (int n = 1; n <= kGradeCells; ++n) {
                    const auto nearby = ground.layers_at(c.i + d.di * n, c.j + d.dj * n);
                    if (nearby.empty()) { ok = false; break; }
                    double after = nearby[0];
                    if (nearby.size() > 1) {
                        for (double v : nearby) {
                            if (std::abs(v - before) < std::abs(after - before)) after = v;
                        }
                    }
                    const double diff = after - before;
                    if (diff < -kGradeDip || diff > kMostRise) { ok = false; break; }
                    before = after;
                }
                if (ok) {
                    const double gr = (before - h0) / d.length;
                    if (gr > kMinGrade) {
                        grades[base_nid + static_cast<uint32_t>(k)].push_back(GradeEntry{
                            static_cast<float>(d.ux),
                            static_cast<float>(d.uz),
                            static_cast<float>(gr),
                        });
                    }
                }
            }
        }
    }
}

void Ways::compute_widths() {
    const uint32_t open_k = intern_kind(StepKind::simple(StepTag::RollOpen));
    const uint32_t edge_k = intern_kind(StepKind::simple(StepTag::RollEdge));
    const uint32_t narrow_k = intern_kind(StepKind::simple(StepTag::RollNarrow));
    const uint32_t beam_k = intern_kind(StepKind::simple(StepTag::RollBeam));

    // Build fast flat set of rail nodes via binary search on sorted ground.rails
    constexpr std::array<std::pair<int32_t, int32_t>, 8> kDirs8 = {{
        {-1, -1}, {-1, 0}, {-1, 1}, {0, -1}, {0, 1}, {1, -1}, {1, 0}, {1, 1},
    }};

    for (std::size_t col = 0; col < ground.layers.cell_count(); ++col) {
        const Cell c = unpack_cell(ground.layers.cell_keys[col]);
        const auto hs = ground.layers.col_values(col);
        const uint32_t base_nid = ground.layers.offsets[col];
        for (std::size_t k = 0; k < hs.size(); ++k) {
            const double h = hs[k];
            const uint32_t nid = base_nid + static_cast<uint32_t>(k);
            if (!ground.rails.empty() &&
                std::binary_search(ground.rails.begin(), ground.rails.end(), RailNode{c.i, c.j, h})) {
                width_kind[nid] = beam_k;
                continue;
            }
            int level = 0;
            for (const auto& [di, dj] : kDirs8) {
                const auto nhs = ground.layers_at(c.i + di, c.j + dj);
                for (double hh : nhs) {
                    if (std::abs(hh - h) <= kLevelTol) {
                        ++level;
                        break;
                    }
                }
            }
            width_kind[nid] = (level == 8) ? open_k : (level >= 5 ? edge_k : narrow_k);
        }
    }
}

void Ways::build_roll_edges(uint32_t beam_k) {
    struct DirInfo { int32_t di, dj; double step_len, ux, uz; };
    std::array<DirInfo, 8> dirs{};
    int d_idx = 0;
    for (int32_t di = -1; di <= 1; ++di) {
        for (int32_t dj = -1; dj <= 1; ++dj) {
            if (!di && !dj) continue;
            const double len = std::hypot(static_cast<double>(di), static_cast<double>(dj));
            dirs[d_idx++] = DirInfo{di, dj, len * kCellSize, di / len, dj / len};
        }
    }

    std::array<uint32_t, 6> fall_kinds{};
    for (std::size_t fi = 0; fi < kFalls.size(); ++fi) {
        StepKind sk; sk.tag = StepTag::Fall; sk.val1 = kFalls[fi];
        fall_kinds[fi] = intern_kind(sk);
    }
    std::array<uint32_t, 4> climb_kinds{};
    for (int c = 1; c <= 3; ++c) {
        StepKind sk; sk.tag = StepTag::Climb; sk.val1 = static_cast<double>(c);
        climb_kinds[static_cast<std::size_t>(c)] = intern_kind(sk);
    }

    const bool has_grades = !grades.empty() && terrain_search && !momentum;
    const bool has_in_way = !in_way.empty();
    const bool has_on_top = !on_top.empty();
    std::unordered_map<std::string, uint32_t> push_kind_cache;
    std::unordered_map<std::string, uint32_t> ride_kind_cache;

    auto fall_kind_for = [&](double drop_mag) noexcept -> uint32_t {
        for (std::size_t fi = 0; fi < kFalls.size(); ++fi) {
            if (drop_mag <= kFalls[fi]) return fall_kinds[fi];
        }
        return fall_kinds.back();
    };

    auto classify_and_emit = [&](uint32_t node_nid, int32_t i, int32_t j, double h,
                                 uint32_t step_nid, int32_t di, int32_t dj, double hh,
                                 double step_len, double ux, double uz,
                                 double rise, double cost,
                                 const std::vector<GradeEntry>* node_grades) {
        if (has_in_way) {
            if (auto it = in_way.find(step_nid); it != in_way.end()) {
                auto kit = push_kind_cache.find(it->second);
                uint32_t ek = 0;
                if (kit != push_kind_cache.end()) {
                    ek = kit->second;
                } else {
                    StepKind sk; sk.tag = StepTag::Push; sk.detail = part_kind(it->second);
                    ek = intern_kind(sk);
                    push_kind_cache.emplace(it->second, ek);
                }
                back[step_nid].push_back(BackEdge{node_nid, static_cast<float>(cost + kPushCost), ek});
                return;
            }
        }
        if (has_on_top) {
            if (auto it = on_top.find(step_nid); it != on_top.end()) {
                auto kit = ride_kind_cache.find(it->second);
                uint32_t ek = 0;
                if (kit != ride_kind_cache.end()) {
                    ek = kit->second;
                } else {
                    StepKind sk; sk.tag = StepTag::Ride; sk.detail = part_kind(it->second);
                    ek = intern_kind(sk);
                    ride_kind_cache.emplace(it->second, ek);
                }
                back[step_nid].push_back(BackEdge{node_nid, static_cast<float>(cost), ek});
                return;
            }
        }
        if (rise < -kClimb) {
            back[step_nid].push_back(BackEdge{node_nid, static_cast<float>(cost), fall_kind_for(-rise)});
            return;
        }
        uint32_t ek = (rise > kClimb)
            ? climb_kinds[static_cast<std::size_t>(std::min(3, static_cast<int>(std::ceil(rise))))]
            : width_kind[step_nid];
        if (ek == beam_k) cost *= kBeamCost;
        if (rise > 0.35) {
            const uint32_t sw_k = width_kind[step_nid];
            if (sw_k == beam_k && rise > 0.40 && width_kind[node_nid] != beam_k) {
                cost += kRailMountCost;
            } else if ((sw_k != beam_k || rise > 0.85) &&
                       std::abs(di) <= 1 && std::abs(dj) <= 1 &&
                       is_wall_skirt_climb(ground, i, j, di, dj, h, hh, step_len)) {
                cost += kWallClimbCost;
            }
        }
        if (has_grades && rise > kMinUphill) {
            double best_g = 0.0;
            if (node_grades) {
                for (const auto& g : *node_grades) {
                    if (ux * g.ux + uz * g.uz >= kGradeAlign && g.grade > best_g) best_g = g.grade;
                }
            }
            if (auto sit = grades.find(step_nid); sit != grades.end()) {
                for (const auto& g : sit->second) {
                    if (ux * g.ux + uz * g.uz >= kGradeAlign && g.grade > best_g) best_g = g.grade;
                }
            }
            if (best_g > 0.0) {
                StepKind gk;
                gk.tag = StepTag::Grade;
                gk.val1 = std::round(best_g * 10.0) / 10.0;
                gk.inner_tag = kinds[ek].tag;
                gk.val2 = kinds[ek].val1;
                gk.detail = kinds[ek].detail;
                ek = intern_kind(gk);
            }
        }
        back[step_nid].push_back(BackEdge{node_nid, static_cast<float>(cost), ek});
    };

    for (std::size_t col = 0; col < ground.layers.cell_count(); ++col) {
        const Cell c = unpack_cell(ground.layers.cell_keys[col]);
        const auto hs = ground.layers.col_values(col);
        const uint32_t base_nid = ground.layers.offsets[col];
        for (std::size_t k = 0; k < hs.size(); ++k) {
            const double h = hs[k];
            const uint32_t node_nid = base_nid + static_cast<uint32_t>(k);
            const std::vector<GradeEntry>* ngrades = nullptr;
            if (has_grades) {
                if (auto git = grades.find(node_nid); git != grades.end()) ngrades = &git->second;
            }
            for (const auto& d : dirs) {
                const int32_t ni = c.i + d.di;
                const int32_t nj = c.j + d.dj;
                const uint32_t* ocol = ground.layers.index.find(pack_cell(ni, nj));
                if (ocol) {
                    const uint32_t oa = ground.layers.offsets[*ocol];
                    const uint32_t ob = ground.layers.offsets[*ocol + 1];
                    const auto there1 = std::span<const double>(ground.layers.values.data() + oa, ob - oa);
                    const auto cell_spans = ground.spans_at(ni, nj);
                    if (there1.size() == 1) {
                        const double hh = there1[0];
                        const double rise = hh - h;
                        if (rise >= -kDrop && rise <= kMostRise && rise <= kSteep) {
                            double cost = d.step_len;
                            if (rise > kClimb) {
                                cost += kSteepCost * (rise - kClimb);
                            } else if (rise < -kClimb) {
                                const double fall = -rise - kClimb;
                                bool blocked = false;
                                for (const auto& sp : cell_spans) {
                                    if (sp.under < h + 0.2 && hh + 0.5 < sp.top) {
                                        blocked = true;
                                        break;
                                    }
                                }
                                if (blocked) continue;
                                cost += kFallCost * fall + (fall > kLongFall ? kLongFallCost : 0.0);
                            }
                            classify_and_emit(
                                node_nid, c.i, c.j, h, oa, d.di, d.dj, hh,
                                d.step_len, d.ux, d.uz, rise, cost, ngrades);
                        }
                        continue;
                    }
                    bool level = false;
                    for (double hh : there1) {
                        if (std::abs(hh - h) <= kClimb) { level = true; break; }
                    }
                    for (std::size_t kk = 0; kk < there1.size(); ++kk) {
                        const double hh = there1[kk];
                        const double rise = hh - h;
                        if (rise > kMostRise || rise < -kDrop || rise > kSteep) continue;
                        const double fall = h - hh - kClimb;
                        double cost = d.step_len;
                        if (fall > 0.0) {
                            if (level) continue;
                            bool blocked = false;
                            if (!cell_spans.empty()) {
                                for (const auto& sp : cell_spans) {
                                    if (sp.under < h + 0.2 && hh + 0.5 < sp.top) {
                                        blocked = true;
                                        break;
                                    }
                                }
                            } else {
                                for (double other : there1) {
                                    if (other > hh + 0.5 && other < h + 6.0) {
                                        blocked = true;
                                        break;
                                    }
                                }
                            }
                            if (blocked) continue;
                            cost += kFallCost * fall + (fall > kLongFall ? kLongFallCost : 0.0);
                        } else if (rise > kClimb) {
                            cost += kSteepCost * (rise - kClimb);
                        }
                        classify_and_emit(
                            node_nid, c.i, c.j, h, oa + static_cast<uint32_t>(kk),
                            d.di, d.dj, hh, d.step_len, d.ux, d.uz, rise, cost, ngrades);
                    }
                    continue;
                }

                // Adjacent cell empty: fall carry for n = 2..kCarry
                for (int n = 2; n <= kCarry; ++n) {
                    const int32_t ci2 = c.i + n * d.di;
                    const int32_t cj2 = c.j + n * d.dj;
                    const uint32_t* ocol2 = ground.layers.index.find(pack_cell(ci2, cj2));
                    if (!ocol2) continue;
                    const uint32_t oa = ground.layers.offsets[*ocol2];
                    const uint32_t ob = ground.layers.offsets[*ocol2 + 1];
                    const auto there = std::span<const double>(ground.layers.values.data() + oa, ob - oa);
                    bool level = false;
                    for (double hh : there) {
                        if (std::abs(hh - h) <= kClimb) { level = true; break; }
                    }
                    if (!level) {
                        const auto cell_spans = ground.spans_at(ci2, cj2);
                        const double n_step_len = static_cast<double>(n) * d.step_len;
                        for (std::size_t kk = 0; kk < there.size(); ++kk) {
                            const double hh = there[kk];
                            const double rise = hh - h;
                            if (rise >= -kClimb || rise < -kDrop) continue;
                            const double fall = -rise - kClimb;
                            bool blocked = false;
                            if (!cell_spans.empty()) {
                                for (const auto& sp : cell_spans) {
                                    if (sp.under < h + 0.2 && hh + 0.5 < sp.top) {
                                        blocked = true;
                                        break;
                                    }
                                }
                            } else {
                                for (double other : there) {
                                    if (other > hh + 0.5 && other < h + 6.0) {
                                        blocked = true;
                                        break;
                                    }
                                }
                            }
                            if (blocked) continue;
                            const double cost = n_step_len + kFallCost * fall +
                                                (fall > kLongFall ? kLongFallCost : 0.0);
                            classify_and_emit(
                                node_nid, c.i, c.j, h, oa + static_cast<uint32_t>(kk),
                                n * d.di, n * d.dj, hh, n_step_len, d.ux, d.uz, rise, cost, ngrades);
                        }
                    }
                    break;
                }
            }
        }
    }
}

void Ways::add_seesaw_bridges(const std::set<std::string>* filter_names) {
    std::map<std::string, std::vector<uint32_t>> groups;
    for (const auto& [nid, name] : on_top) {
        if (dead[nid] || part_kind(name) != "P_Modul_30_Wippe") continue;
        if (filter_names && !filter_names->count(name)) continue;
        groups[name].push_back(nid);
    }
    if (groups.empty()) return;

    StepKind rk; rk.tag = StepTag::Ride; rk.detail = "P_Modul_30_Wippe";
    const uint32_t ride_kind = intern_kind(rk);

    for (const auto& [name, nids] : groups) {
        std::map<uint64_t, std::pair<double, uint32_t>> by_cell;
        for (uint32_t nid : nids) {
            const Node& nd = id_to_node[nid];
            const uint64_t ck = pack_cell(nd.i, nd.j);
            const double h = places[nid].y;
            auto it = by_cell.find(ck);
            if (it == by_cell.end() || h > it->second.first) {
                by_cell[ck] = {h, nid};
            }
        }
        if (by_cell.size() < 6) continue;
        std::vector<uint32_t> deck;
        deck.reserve(by_cell.size());
        double y_low = 1e30, y_high = -1e30;
        double cx = 0.0, cy = 0.0, cz = 0.0;
        for (const auto& [_, entry] : by_cell) {
            const uint32_t nid = entry.second;
            deck.push_back(nid);
            const auto& p = places[nid];
            y_low = std::min(y_low, p.y);
            y_high = std::max(y_high, p.y);
            cx += p.x; cy += p.y; cz += p.z;
        }
        if (y_high - y_low < 1.0) continue;
        const double inv_n = 1.0 / static_cast<double>(deck.size());
        cx *= inv_n; cy *= inv_n; cz *= inv_n;

        double sxx = 0.0, szz = 0.0, sxz = 0.0, sxy = 0.0, szy = 0.0;
        for (uint32_t nid : deck) {
            const auto& p = places[nid];
            const double dx = p.x - cx, dy = p.y - cy, dz = p.z - cz;
            sxx += dx * dx; szz += dz * dz; sxz += dx * dz;
            sxy += dx * dy; szy += dz * dy;
        }
        const double det = sxx * szz - sxz * sxz;
        if (det <= 1e-6) continue;
        const double gx = (szz * sxy - sxz * szy) / det;
        const double gz = (sxx * szy - sxz * sxy) / det;
        const double grad = std::hypot(gx, gz);
        if (grad < 0.05) continue;
        const double ax = gx / grad, az = gz / grad;

        auto proj = [&](btk::core::Vec3d p) noexcept { return (p.x - cx) * ax + (p.z - cz) * az; };
        auto lat = [&](btk::core::Vec3d p) noexcept { return -(p.x - cx) * az + (p.z - cz) * ax; };

        double max_proj = -1e30;
        for (uint32_t nid : deck) {
            if (places[nid].y >= y_high - 1.0) {
                max_proj = std::max(max_proj, proj(places[nid]));
            }
        }
        std::vector<uint32_t> high_nodes;
        std::vector<double> low_deck;
        for (uint32_t nid : deck) {
            const auto& p = places[nid];
            const double pr = proj(p);
            if (p.y >= y_high - 1.2 && pr >= max_proj - 2.5) high_nodes.push_back(nid);
            if (pr <= 0.0) low_deck.push_back(p.y);
        }
        if (high_nodes.empty()) continue;
        std::sort(low_deck.begin(), low_deck.end());
        const double ref_low = low_deck.empty() ? y_low : low_deck[low_deck.size() / 2];

        const double tx = cx + (max_proj + 3.0) * ax;
        const double tz = cz + (max_proj + 3.0) * az;
        const int32_t ci0 = static_cast<int32_t>(std::floor(tx / kCellSize));
        const int32_t cj0 = static_cast<int32_t>(std::floor(tz / kCellSize));

        struct LandCand { uint32_t nid; btk::core::Vec3d pt; double lt; };
        std::vector<LandCand> landings;
        for (int32_t di = -6; di <= 6; ++di) {
            for (int32_t dj = -6; dj <= 6; ++dj) {
                const auto hs = ground.layers_at(ci0 + di, cj0 + dj);
                for (std::size_t k = 0; k < hs.size(); ++k) {
                    auto v_opt = find_nid(Node{ci0 + di, cj0 + dj, static_cast<int32_t>(k)});
                    if (!v_opt) continue;
                    const uint32_t v = *v_opt;
                    if (dead[v]) continue;
                    if (auto oit = on_top.find(v); oit != on_top.end() && oit->second == name) continue;
                    const auto& pv = places[v];
                    const double pr = proj(pv), lt = lat(pv);
                    if (pr >= max_proj + 0.5 && pr <= max_proj + 5.5 &&
                        std::abs(lt) <= 3.5 &&
                        pv.y >= ref_low - 3.5 && pv.y <= ref_low + 2.5) {
                        landings.push_back(LandCand{v, pv, lt});
                    }
                }
            }
        }
        if (landings.empty()) continue;

        for (uint32_t u : high_nodes) {
            const auto& pu = places[u];
            const double lu = lat(pu);
            double best_d = 1e30;
            uint32_t best_v = UINT32_MAX;
            for (const auto& lc : landings) {
                if (std::abs(lc.lt - lu) > 1.5) continue;
                const double dist = std::hypot(lc.pt.x - pu.x, lc.pt.z - pu.z);
                if (dist >= 1.0 && dist <= 5.5 && dist < best_d) {
                    best_d = dist;
                    best_v = lc.nid;
                }
            }
            if (best_v == UINT32_MAX) continue;
            bool exists = false;
            for (const auto& e : back[best_v]) {
                if (e.prior_nid == u && e.kind_id == ride_kind) { exists = true; break; }
            }
            if (!exists) {
                back[best_v].push_back(BackEdge{u, static_cast<float>(best_d + 2.0), ride_kind});
            }
        }
    }
}

void Ways::add_lift_floor_bridges(const std::set<std::string>& names) {
    if (names.empty()) return;
    StepKind fk; fk.tag = StepTag::Flight; fk.val1 = 0.45; fk.val2 = 2.0;
    const uint32_t flight_kind = intern_kind(fk);

    for (const auto& name : names) {
        const auto colon = name.find(':');
        const std::string mod = (colon == std::string::npos) ? (name + ":") : name.substr(0, colon + 1);
        std::vector<uint32_t> floor_nodes;
        for (const auto& [nid, pn] : on_top) {
            if (pn == name && !dead[nid]) floor_nodes.push_back(nid);
        }
        if (floor_nodes.empty()) continue;

        double cx = 0.0, cz = 0.0;
        std::vector<double> hs;
        hs.reserve(floor_nodes.size());
        for (uint32_t nid : floor_nodes) {
            cx += places[nid].x;
            cz += places[nid].z;
            hs.push_back(places[nid].y);
        }
        cx /= static_cast<double>(floor_nodes.size());
        cz /= static_cast<double>(floor_nodes.size());
        std::sort(hs.begin(), hs.end());
        const double fy = hs[hs.size() / 2];

        double max_r = 0.0;
        for (uint32_t nid : floor_nodes) {
            max_r = std::max(max_r, std::hypot(places[nid].x - cx, places[nid].z - cz));
        }
        if (max_r < 2.0) continue;

        std::vector<uint32_t> rim_nodes;
        for (uint32_t nid : floor_nodes) {
            if (std::hypot(places[nid].x - cx, places[nid].z - cz) >= max_r - 1.5) {
                rim_nodes.push_back(nid);
            }
        }

        const int32_t scan_r = static_cast<int32_t>(std::ceil((max_r + 10.0) / kCellSize));
        const int32_t ci0 = static_cast<int32_t>(std::floor(cx / kCellSize));
        const int32_t cj0 = static_cast<int32_t>(std::floor(cz / kCellSize));
        std::vector<uint32_t> exits;
        for (int32_t di = -scan_r; di <= scan_r; ++di) {
            for (int32_t dj = -scan_r; dj <= scan_r; ++dj) {
                const auto chs = ground.layers_at(ci0 + di, cj0 + dj);
                for (std::size_t k = 0; k < chs.size(); ++k) {
                    const double hv = chs[k];
                    if (hv < fy - 3.0 || hv > fy + 2.8) continue;
                    auto v_opt = find_nid(Node{ci0 + di, cj0 + dj, static_cast<int32_t>(k)});
                    if (!v_opt) continue;
                    const uint32_t v = *v_opt;
                    if (dead[v]) continue;
                    if (auto oit = on_top.find(v); oit != on_top.end() && oit->second.starts_with(mod)) continue;
                    const double dc = std::hypot(places[v].x - cx, places[v].z - cz);
                    if (dc >= max_r - 0.5 && dc <= max_r + 9.5) exits.push_back(v);
                }
            }
        }
        if (exits.empty()) continue;

        for (uint32_t u : rim_nodes) {
            const auto& pu = places[u];
            const double rx = pu.x - cx, rz = pu.z - cz;
            double best_d = 1e30;
            uint32_t best_v = UINT32_MAX;
            for (uint32_t v : exits) {
                const auto& pv = places[v];
                const double dx = pv.x - pu.x, dz = pv.z - pu.z;
                if (dx * rx + dz * rz <= 0.0) continue;
                const double dist = std::hypot(dx, dz);
                if (dist < 0.5 || dist > 9.5 || dist >= best_d) continue;
                bool blocked = false;
                if (!ground.spans.empty() && dist > 1.5) {
                    const int steps_n = static_cast<int>(std::ceil(dist / kCellSize));
                    for (int si = 1; si < steps_n && !blocked; ++si) {
                        const double frac = static_cast<double>(si) / steps_n;
                        const int32_t mi = static_cast<int32_t>(std::floor((pu.x + dx * frac) / kCellSize));
                        const int32_t mj = static_cast<int32_t>(std::floor((pu.z + dz * frac) / kCellSize));
                        for (const auto& sp : ground.spans_at(mi, mj)) {
                            if (sp.under < pu.y + 2.0 && sp.top > std::max(pu.y, pv.y) + 3.2) {
                                blocked = true;
                                break;
                            }
                        }
                    }
                }
                if (!blocked) {
                    best_d = dist;
                    best_v = v;
                }
            }
            if (best_v == UINT32_MAX) continue;
            bool exists = false;
            for (const auto& e : back[best_v]) {
                if (e.prior_nid == u && e.kind_id == flight_kind) { exists = true; break; }
            }
            if (!exists) {
                back[best_v].push_back(BackEdge{u, static_cast<float>(best_d + kFlightCost), flight_kind});
                flight_conditions[pack_edge_u64(u, best_v)] = FlightCond{0.45, std::max(8.0, best_d / 0.45)};
            }
        }
    }
}

uint32_t Ways::flight_edge_kind(uint32_t from_nid, double speed, double fall, int8_t only_ball) {
    const std::string* part = nullptr;
    if (auto it = in_way.find(from_nid); it != in_way.end()) part = &it->second;
    else if (auto it2 = on_top.find(from_nid); it2 != on_top.end()) part = &it2->second;
    if (part && blockers.count(*part)) {
        StepKind sk; sk.tag = StepTag::BlockedLaunch; sk.detail = part_kind(*part);
        return intern_kind(sk);
    }
    StepKind sk;
    sk.tag = StepTag::Flight;
    sk.val1 = std::ceil(speed * kSpeedStep) / static_cast<double>(kSpeedStep);
    sk.val2 = fall_band(fall);
    sk.only_ball = only_ball;
    return intern_kind(sk);
}

void Ways::record_flight_cond(
    uint32_t from_nid, uint32_t to_nid, double raw_speed, int8_t only_ball, double air_frames) {
    const uint64_t ekey = pack_edge_u64(from_nid, to_nid);
    if (only_ball >= 0) {
        const uint64_t bkey = pack_edge_ball_u64(from_nid, to_nid, only_ball);
        auto it = flight_conditions_ball.find(bkey);
        if (it == flight_conditions_ball.end() || raw_speed < it->second.speed ||
            (raw_speed == it->second.speed && air_frames > it->second.air_frames)) {
            flight_conditions_ball[bkey] = FlightCond{raw_speed, air_frames};
        }
        if (flight_conditions.find(ekey) == flight_conditions.end()) {
            flight_conditions[ekey] = FlightCond{raw_speed, air_frames};
        }
        return;
    }
    auto it = flight_conditions.find(ekey);
    if (it == flight_conditions.end() || raw_speed < it->second.speed) {
        flight_conditions[ekey] = FlightCond{raw_speed, air_frames};
    }
}

void Ways::build_near_flights(uint32_t beam_k) {
    constexpr double kTwoPi = 6.28318530717958647692;
    std::array<double, kFlightRays> rdx{}, rdz{};
    for (int r = 0; r < kFlightRays; ++r) {
        const double ang = static_cast<double>(r) * (kTwoPi / kFlightRays);
        rdx[r] = std::cos(ang);
        rdz[r] = std::sin(ang);
    }

    const std::size_t n_nodes = num_nodes();
    constexpr double kInf = std::numeric_limits<double>::infinity();
    const double min_top_speed = std::min({kTopSpeedLex[0], kTopSpeedLex[1], kTopSpeedLex[2]});

    const FlightGrid grid(ground);

    // Reusable per-ray arrays (zero heap allocations inside the loop!)
    std::array<double, kFlightRange> land_top{};
    std::array<uint32_t, kFlightRange> land_nid{};
    std::array<uint8_t, kFlightRange> land_ok{};

    for (uint32_t nid = 0; nid < n_nodes; ++nid) {
        const auto& pt = places[nid];
        const double px = pt.x, ph = pt.y, pz = pt.z;

        for (int r = 0; r < kFlightRays; ++r) {
            const double dx = rdx[r], dz = rdz[r];
            // Check whether this ray faces an open edge at distance 1.5
            const int32_t bi = static_cast<int32_t>(std::floor((px + 1.5 * dx) / kCellSize));
            const int32_t bj = static_cast<int32_t>(std::floor((pz + 1.5 * dz) / kCellSize));
            bool has_beside = false;
            for (double hh : grid.layers(bi, bj)) {
                if (std::abs(hh - ph) <= kLevelTol) { has_beside = true; break; }
            }
            if (has_beside) continue;
            is_rim[nid] = 1;

            // No cell beyond the last possible landing can affect a
            // preceding one. Retain intermediate wall-only columns.
            std::array<FlightGrid::Column, kFlightRange> forward;
            int last_landing = 0;
            for (int rc = 1; rc <= kFlightRange; ++rc) {
                const int32_t ti = static_cast<int32_t>(std::floor((px + dx * rc) / kCellSize));
                const int32_t tj = static_cast<int32_t>(std::floor((pz + dz * rc) / kCellSize));
                forward[rc - 1] = grid.column(ti, tj);
                if (forward[rc - 1].layer) last_landing = rc;
            }
            if (last_landing < 2) continue;

            // Backward run-up & launch lip trace (1..kRunUp)
            double prev = ph;
            bool alive = true;
            double max_drop = 0.0;
            int run_cells = 0;
            double min_back = ph;
            double opp_rise = 0.0;
            bool lip_rising = true;
            double min_lip_slope = kInf;

            for (int k = 1; k <= kRunUp && alive; ++k) {
                const int32_t bci = static_cast<int32_t>(std::floor((px - dx * k) / kCellSize));
                const int32_t bcj = static_cast<int32_t>(std::floor((pz - dz * k) / kCellSize));
                const auto bhs = grid.layers(bci, bcj);
                double best_diff = kInf;
                double picked = 0.0;
                for (double cand : bhs) {
                    const double df = std::abs(cand - prev);
                    if (df <= kMostRise && df < best_diff) {
                        best_diff = df;
                        picked = cand;
                    }
                }
                if (!std::isfinite(best_diff)) {
                    if (k <= kLaunchSlopeCells) lip_rising = false;
                    alive = false;
                    break;
                }
                run_cells = k;
                if (k <= kLaunchSlopeCells) {
                    if ((prev - picked) <= 0.05 * kCellSize) lip_rising = false;
                    const double sk = std::max(0.0, (ph - picked) / (static_cast<double>(k) * kCellSize));
                    if (sk < min_lip_slope) min_lip_slope = sk;
                }
                if (k <= 10) {
                    if (picked < min_back) min_back = picked;
                    const double orise = picked - min_back;
                    if (orise > opp_rise) opp_rise = orise;
                }
                prev = picked;
                const double rk = picked - ph;
                if (rk > max_drop) max_drop = rk;
            }
            if (run_cells < kLaunchSlopeCells) lip_rising = false;

            const bool trough_wall = (!lip_rising) && ((ph - min_back) >= 0.35) &&
                                     (opp_rise >= 0.25) && (max_drop < 0.5);
            double lip_slope = 0.0;
            if (lip_rising && std::isfinite(min_lip_slope)) {
                lip_slope = std::min(kMaxLaunchSlope, min_lip_slope);
                if (lip_slope <= 0.05) lip_slope = 0.0;
            }
            const double slope_sec = std::hypot(1.0, lip_slope);
            const double given = 2.0 * kGravity * kRolling * max_drop;

            // Forward visibility & parabolic clearance envelope
            double min_room = kInf;
            double over0 = -kInf;
            bool any_cand = false;

            for (int c_idx = 0; c_idx < last_landing; ++c_idx) {
                const double rc = static_cast<double>(c_idx + 1);
                const double arc_lift = lip_slope * rc * kCellSize;
                const auto [layer, span] = forward[c_idx];

                // Both clearance and landing use the same range of terrain nodes.
                const uint32_t first_node = layer ? ground.layers.offsets[layer - 1] : 0;
                const uint32_t end_node = layer ? ground.layers.offsets[layer] : 0;
                double over_max = -kInf;
                for (uint32_t f = first_node; f < end_node; ++f) {
                    const double fall = ph - ground.layers.values[f];
                    if (fall > -kOverhead && -fall > over_max) over_max = -fall;
                }
                if (c_idx == 0) over0 = over_max;
                const double over_eff = over_max - arc_lift;

                double room_c = (over_eff > kClear) ? -kInf : ((kClear - over_eff) / (rc * rc));
                if (c_idx == 0) {
                    room_c = (over_eff > 1.8) ? -kInf : kInf;
                }

                bool wall_clear = true;
                if (span) {
                    const auto sps = ground.spans.col_values(span - 1);
                    double wall_max = -kInf;
                    for (const auto& sp : sps) {
                        if (sp.under < ph + arc_lift + kClear) {
                            const double wt = sp.top - ph;
                            if (wt > wall_max) wall_max = wt;
                        }
                    }
                    const double wall_eff = wall_max - arc_lift;
                    if (c_idx == 0) {
                        if (wall_eff > 1.8) room_c = -kInf;
                    } else {
                        if (wall_eff > 0.7) room_c = -kInf;
                    }
                    wall_clear = (wall_eff <= 1.8);
                }

                // deepest for reach rc uses min_room from reach 1..(rc-1)
                const double deepest = (c_idx == 0) ? kInf : (min_room * rc * rc);
                if (room_c < min_room) min_room = room_c;

                land_ok[c_idx] = 0;
                if (c_idx == 0 || !layer || !wall_clear) continue;

                double best_h = -kInf;
                uint32_t best_nid = 0;
                for (uint32_t f = first_node; f < end_node; ++f) {
                    const double lh = ground.layers.values[f];
                    const double fall = ph - lh;
                    const double fall_eff = fall + arc_lift;
                    if (fall_eff <= -0.5 || fall_eff > deepest) continue;
                    if (trough_wall && fall >= 10.0) continue;
                    if (lip_slope == 0.0 && over0 >= 0.30 && fall >= 10.0) continue;
                    const double time_v = std::sqrt(2.0 * (std::max(fall_eff, 0.0) + kSag) / kGravity);
                    const double speed = (rc / time_v) * slope_sec;
                    if (speed > kFastestSpeed + kRunDown) continue;
                    if (lh > best_h) {
                        best_h = lh;
                        best_nid = f;
                    }
                }
                if (std::isfinite(best_h)) {
                    land_ok[c_idx] = 1;
                    land_top[c_idx] = best_h;
                    land_nid[c_idx] = best_nid;
                    any_cand = true;
                }
            }
            if (!any_cand) continue;

            // Emit up to 4 passes: first 2 landings + up to 2 deeper lower-deck bands
            double deep_ref = -kInf;
            for (int pass_i = 0; pass_i < 4; ++pass_i) {
                int hit_c = -1;
                for (int c_idx = 1; c_idx < last_landing; ++c_idx) {
                    if (!land_ok[c_idx]) continue;
                    if (pass_i >= 2 && (ph - land_top[c_idx]) < (deep_ref + kDropBandStep)) continue;
                    hit_c = c_idx;
                    break;
                }
                if (hit_c < 0) {
                    if (pass_i >= 2) break;
                    continue;
                }
                land_ok[hit_c] = 0;
                const uint32_t step_nid = land_nid[hit_c];
                const double rc = static_cast<double>(hit_c + 1);
                const double f = ph - land_top[hit_c];
                if (f > deep_ref) deep_ref = f;
                const double fe = f + lip_slope * rc * kCellSize;
                const double raw_v = (rc / std::sqrt(2.0 * (std::max(fe, 0.0) + kSag) / kGravity)) * slope_sec;
                const double v = std::sqrt(std::max(raw_v * raw_v - given, 0.0));
                const double ff = std::max(0.0, f);
                const double band_pen = (pass_i >= 2) ? kDeepBandCost : 0.0;
                const bool short_run = (run_cells <= 5) && (max_drop < 0.5) && (v >= 0.42);
                const bool fast_deep = (lip_slope == 0.0) && (v >= 0.48) && (f >= 10.0) && (rc >= 18.0);
                double cost = rc * kCellSize + kFlightCost + band_pen +
                              (short_run ? kShortRunCost : 0.0) +
                              (fast_deep ? kFastDeepFlightCost : 0.0) +
                              kSpeedCost * std::max(0.0, v - kEasySpeed);

                if (on_top.empty() || !unstable_flight_endpoint(on_top, nid, step_nid, v, ff)) {
                    const uint32_t fk = flight_edge_kind(nid, v, ff, -1);
                    if (ff < 1.0 && width_kind[step_nid] == beam_k) cost += kRailMountCost;
                    back[step_nid].push_back(BackEdge{nid, static_cast<float>(cost), fk});
                    flights.push_back(FlightEdgeRec{nid, step_nid});
                    record_flight_cond(nid, step_nid, raw_v, -1, 0.0);
                }

                // Supplement deep drops with damped per-ball glides
                if (f >= kDampedMinFall && v > min_top_speed) {
                    const double vac_band = std::ceil(v * kSpeedStep);
                    for (int bidx : kCameAll) {
                        const double top_s = kTopSpeedLex[static_cast<std::size_t>(bidx)];
                        if (v <= top_s) continue;
                        const auto& bp = btk::game::ball_flight_params(kBallsLex[static_cast<std::size_t>(bidx)]);
                        auto [b_raw0, b_t] = btk::game::required_launch_speed(
                            rc, f, lip_slope, dx, dz, bp, kSag, kAirThrustScale);
                        if (!std::isfinite(b_t)) continue;
                        const double b_raw = b_raw0 * slope_sec;
                        const double b_v = std::sqrt(std::max(b_raw * b_raw - given, 0.0));
                        const double b_band = std::ceil(b_v * kSpeedStep);
                        const double b_cap = (top_s + kBallFlightMarginLex[static_cast<std::size_t>(bidx)]) *
                                             kSpeedStep + 1e-6;
                        if (b_band < vac_band && b_band <= b_cap) {
                            if (on_top.empty() || !unstable_flight_endpoint(on_top, nid, step_nid, b_v, ff)) {
                                double b_cost = std::max(rc * kCellSize, kFlightTimeCells * b_t) +
                                                kFlightCost + kDampedGlideCost + band_pen +
                                                kSpeedCost * std::max(0.0, b_v - kEasySpeed);
                                const uint32_t fk = flight_edge_kind(nid, b_v, ff, static_cast<int8_t>(bidx));
                                if (ff < 1.0 && width_kind[step_nid] == beam_k) b_cost += kRailMountCost;
                                back[step_nid].push_back(BackEdge{nid, static_cast<float>(b_cost), fk});
                                flights.push_back(FlightEdgeRec{nid, step_nid});
                                record_flight_cond(nid, step_nid, b_raw, static_cast<int8_t>(bidx), b_t);
                            }
                        }
                    }
                }
            }
        }
    }
}

bool Ways::long_arc_clear(
    double x0, double y0, double z0,
    double x1, double y1, double z1,
    double v0, double t_air,
    int bidx, int8_t land_switch) const {
    if (t_air <= 0.0) return true;
    const double dx = x1 - x0, dz = z1 - z0;
    const double dist = std::hypot(dx, dz);
    const double inv_cell = 1.0 / kCellSize;

    if (dist > 1e-12) {
        const double ux = dx / dist, uz = dz / dist;
        double prev_h = y0, min_back = y0, opp_rise = 0.0, max_drop = 0.0;
        bool lip_rising = true;
        for (int kb = 1; kb <= 10; ++kb) {
            const auto hs_b = ground.layers_at(
                static_cast<int32_t>(std::floor((x0 - ux * kb) * inv_cell)),
                static_cast<int32_t>(std::floor((z0 - uz * kb) * inv_cell)));
            if (hs_b.empty()) {
                if (kb <= kLaunchSlopeCells) lip_rising = false;
                break;
            }
            double best_h = hs_b[0];
            for (double hv : hs_b) {
                if (std::abs(hv - prev_h) < std::abs(best_h - prev_h)) best_h = hv;
            }
            if (std::abs(best_h - prev_h) > kMostRise) {
                if (kb <= kLaunchSlopeCells) lip_rising = false;
                break;
            }
            if (kb <= kLaunchSlopeCells && (prev_h - best_h) <= 0.05 * kCellSize) lip_rising = false;
            if (best_h < min_back) min_back = best_h;
            else if (best_h - min_back > opp_rise) opp_rise = best_h - min_back;
            if (best_h - y0 > max_drop) max_drop = best_h - y0;
            prev_h = best_h;
        }
        if (!lip_rising && (y0 - min_back) >= 0.35 && opp_rise >= 0.25 && max_drop < 0.5) return false;
        if (!lip_rising) {
            const auto hs_f = ground.layers_at(
                static_cast<int32_t>(std::floor((x0 + ux) * inv_cell)),
                static_cast<int32_t>(std::floor((z0 + uz) * inv_cell)));
            for (double hv : hs_f) {
                if (hv >= y0 + 0.30 && hv <= y0 + kOverhead) return false;
            }
        }
    }

    const int n_samples = std::max(6, static_cast<int>(std::ceil(dist * inv_cell)));
    const auto& params = btk::game::ball_flight_params(kBallsLex[static_cast<std::size_t>(bidx)]);
    const double k = params.drag;
    const double vt = params.gravity / k;
    const double dt = t_air / static_cast<double>(n_samples + 1);
    const double kdt = k * dt;
    const double step_e = (kdt < 700.0) ? std::exp(-kdt) : 0.0;
    const double a_step = -std::expm1(-std::min(kdt, 700.0)) / k;

    double ux = 0.0, uz = 0.0, a_over_k = 0.0;
    if (dist > 1e-12) {
        const double a_tot = -std::expm1(-std::min(k * t_air, 700.0)) / k;
        const double b_tot = (t_air - a_tot) / k;
        ux = dx / dist;
        uz = dz / dist;
        const double max_a = params.air_accel * kAirThrustScale / std::max(std::abs(ux), std::abs(uz));
        const double a_used = (b_tot > 1e-12) ? std::clamp((dist - v0 * a_tot) / b_tot, 0.0, max_a) : 0.0;
        a_over_k = a_used / k;
    }

    const double hi_cap = y0 + kOverhead;
    const double ball_up_clear = kBallUp + kClear;
    const int32_t u_i = static_cast<int32_t>(std::floor(x0 * inv_cell));
    const int32_t u_j = static_cast<int32_t>(std::floor(z0 * inv_cell));
    const int32_t v_i = static_cast<int32_t>(std::floor(x1 * inv_cell));
    const int32_t v_j = static_cast<int32_t>(std::floor(z1 * inv_cell));

    double a_t = 0.0, t_cur = 0.0;
    for (int s = 0; s < n_samples; ++s) {
        t_cur += dt;
        a_t = a_t * step_e + a_step;
        const double t_minus_a = t_cur - a_t;
        const double py = y0 - vt * t_minus_a;
        const double rm = v0 * a_t + a_over_k * t_minus_a;
        const int32_t ci = static_cast<int32_t>(std::floor((x0 + ux * rm) * inv_cell));
        const int32_t cj = static_cast<int32_t>(std::floor((z0 + uz * rm) * inv_cell));
        if ((ci == u_i && cj == u_j) || (ci == v_i && cj == v_j)) continue;
        for (double h : ground.layers_at(ci, cj)) {
            if (h > py + kClear && h < hi_cap) return false;
        }
        for (const auto& sp : ground.spans_at(ci, cj)) {
            if (sp.under < py + ball_up_clear && sp.top > py + 1.8) return false;
        }
    }

    if (!trafos.empty()) {
        const double r = kTrafoReach;
        const double r_sq = r * r;
        const double x_lo = std::min(x0, x1) - r, x_hi = std::max(x0, x1) + r;
        const double z_lo = std::min(z0, z1) - r, z_hi = std::max(z0, z1) + r;
        const double y_lo = std::min(y0, y1) + kBallUp - r, y_hi = std::max(y0, y1) + kBallUp + r;
        std::vector<btk::game::ArcSample> arc;
        bool arc_built = false;
        double last_t = -1.0;
        int8_t last_bidx = -1;
        for (const auto& tr : trafos) {
            if (tr.x < x_lo || tr.x > x_hi || tr.z < z_lo || tr.z > z_hi ||
                tr.y < y_lo || tr.y > y_hi) continue;
            if (!arc_built) {
                btk::game::damped_arc_points(x0, y0, z0, x1, z1, v0, 0.0, t_air, params, n_samples, kAirThrustScale, arc);
                arc_built = true;
            }
            auto pt_at = [&](int idx) -> btk::core::Vec3d {
                if (idx == 0) return {x0, y0 + kBallUp, z0};
                if (idx > n_samples) return {x1, y1 + kBallUp, z1};
                const auto& a = arc[static_cast<std::size_t>(idx - 1)];
                return {a.x, a.y + kBallUp, a.z};
            };
            for (int seg = 0; seg <= n_samples; ++seg) {
                const auto p0 = pt_at(seg);
                const auto p1 = pt_at(seg + 1);
                const double th = seg_sphere_param(p0.x, p0.y, p0.z, p1.x, p1.y, p1.z, tr.x, tr.y, tr.z, r_sq);
                if (th >= 0.0 && static_cast<double>(seg) + th > last_t) {
                    last_t = static_cast<double>(seg) + th;
                    last_bidx = tr.bidx;
                }
            }
        }
        if (last_bidx >= 0 && last_bidx != bidx && last_bidx != land_switch) return false;
    }
    return true;
}

void Ways::build_long_drop_flights() {
    const std::size_t n_nodes = num_nodes();
    if (n_nodes == 0) return;

    double y_min = std::numeric_limits<double>::infinity();
    double y_max = -std::numeric_limits<double>::infinity();
    for (const auto& pt : places) {
        if (pt.y < y_min) y_min = pt.y;
        if (pt.y > y_max) y_max = pt.y;
    }
    if (y_max - y_min < kLongDropMinFall) return;

    // 1) Coarse rim buckets: (bi, bj, hb, face) -> best (h, ext, nid)
    struct RimBucketVal { double h; int32_t ext; Node node; uint32_t nid; };
    std::map<std::tuple<int32_t, int32_t, int32_t, int>, RimBucketVal> rim_buckets;
    for (uint32_t nid = 0; nid < n_nodes; ++nid) {
        if (!is_rim[nid]) continue;
        const Node& nd = id_to_node[nid];
        const double h = places[nid].y;
        if (h - y_min < kLongDropMinFall) continue;
        const int32_t hb = static_cast<int32_t>(std::floor(h * 0.25));
        const int32_t bi = floor_div(nd.i, kLongDropRimCell);
        const int32_t bj = floor_div(nd.j, kLongDropRimCell);

        auto check_face = [&](int face, int32_t ni, int32_t nj, int32_t ext) {
            bool open = true;
            for (double nh : ground.layers_at(ni, nj)) {
                if (std::abs(nh - h) <= kLevelTol) { open = false; break; }
            }
            if (!open) return;
            auto key = std::make_tuple(bi, bj, hb, face);
            auto it = rim_buckets.find(key);
            if (it == rim_buckets.end() || h > it->second.h ||
                (h == it->second.h && (ext > it->second.ext || (ext == it->second.ext && nd < it->second.node)))) {
                rim_buckets[key] = RimBucketVal{h, ext, nd, nid};
            }
        };
        check_face(0, nd.i + 1, nd.j, nd.i);
        check_face(1, nd.i - 1, nd.j, -nd.i);
        check_face(2, nd.i, nd.j + 1, nd.j);
        check_face(3, nd.i, nd.j - 1, -nd.j);
    }
    if (rim_buckets.empty()) return;

    std::vector<uint32_t> rim_nids;
    rim_nids.reserve(rim_buckets.size());
    for (const auto& [_, v] : rim_buckets) rim_nids.push_back(v.nid);
    std::sort(rim_nids.begin(), rim_nids.end(), [&](uint32_t a, uint32_t b) {
        return id_to_node[a] < id_to_node[b];
    });
    rim_nids.erase(std::unique(rim_nids.begin(), rim_nids.end()), rim_nids.end());

    // 2) Coarse landing buckets: (bi, bj, hb) -> best (rank, h, nid)
    const uint32_t open_k = intern_kind(StepKind::simple(StepTag::RollOpen));
    const uint32_t edge_k = intern_kind(StepKind::simple(StepTag::RollEdge));
    const uint32_t narrow_k = intern_kind(StepKind::simple(StepTag::RollNarrow));
    struct LandBucketVal { int rank; double h; Node node; uint32_t nid; };
    std::map<std::tuple<int32_t, int32_t, int32_t>, LandBucketVal> land_buckets;
    for (uint32_t nid = 0; nid < n_nodes; ++nid) {
        const double h = places[nid].y;
        if (y_max - h < kLongDropMinFall) continue;
        const Node& nd = id_to_node[nid];
        const uint32_t wk = width_kind[nid];
        const int rank = (wk == open_k) ? 0 : (wk == edge_k ? 1 : (wk == narrow_k ? 2 : 3));
        auto key = std::make_tuple(
            floor_div(nd.i, kLongDropLandCell),
            floor_div(nd.j, kLongDropLandCell),
            static_cast<int32_t>(std::floor(h / 6.0)));
        auto it = land_buckets.find(key);
        if (it == land_buckets.end() || rank < it->second.rank ||
            (rank == it->second.rank && (h > it->second.h || (h == it->second.h && nd < it->second.node)))) {
            land_buckets[key] = LandBucketVal{rank, h, nd, nid};
        }
    }
    if (land_buckets.empty()) return;

    std::vector<uint32_t> land_nids;
    land_nids.reserve(land_buckets.size());
    for (const auto& [_, v] : land_buckets) land_nids.push_back(v.nid);

    // Assign zone IDs to landing nodes
    std::map<std::tuple<int32_t, int32_t, int32_t>, int32_t> zone_map;
    std::vector<int32_t> land_zid(land_nids.size());
    for (std::size_t li = 0; li < land_nids.size(); ++li) {
        const uint32_t nid = land_nids[li];
        const Node& nd = id_to_node[nid];
        auto zt = std::make_tuple(
            floor_div(nd.i, kLongDropZoneCell),
            floor_div(nd.j, kLongDropZoneCell),
            static_cast<int32_t>(std::floor(places[nid].y / static_cast<double>(kLongDropZoneCell))));
        auto [it, inserted] = zone_map.emplace(zt, static_cast<int32_t>(zone_map.size()));
        land_zid[li] = it->second;
    }
    const int64_t n_zones = static_cast<int64_t>(zone_map.size());

    // Build 2D spatial grid over land_nids (cell = 32 units) for O(1) range queries!
    constexpr double kGridStep = 32.0;
    std::unordered_map<uint64_t, std::vector<uint32_t>> land_grid;
    land_grid.reserve(land_nids.size());
    for (uint32_t li = 0; li < land_nids.size(); ++li) {
        const auto& lp = places[land_nids[li]];
        const int32_t gx = static_cast<int32_t>(std::floor(lp.x / kGridStep));
        const int32_t gz = static_cast<int32_t>(std::floor(lp.z / kGridStep));
        land_grid[pack_cell(gx, gz)].push_back(li);
    }

    const double min_reach = static_cast<double>(kFlightRange) * kCellSize;
    const double min_reach_sq = min_reach * min_reach;
    const double cap_dist = kLongFlightCap * kCellSize;
    const double sqrt2 = std::sqrt(2.0);

    struct BallBound {
        int bidx;
        double v_lim, inv_k, sqrt_two_over_g, a_over_g, a_diag_over_g;
        const btk::game::BallFlightParams* bp;
    };
    std::array<BallBound, 3> bounds{};
    for (int bi = 0; bi < 3; ++bi) {
        const int bidx = kCameAll[bi];
        const auto& bp = btk::game::ball_flight_params(kBallsLex[static_cast<std::size_t>(bidx)]);
        bounds[bi] = BallBound{
            bidx,
            kTopSpeedLex[static_cast<std::size_t>(bidx)] + 1e-6,
            1.0 / bp.drag,
            std::sqrt(2.0 / bp.gravity),
            bp.air_accel * kAirThrustScale / bp.gravity,
            bp.air_accel * kAirThrustScale * sqrt2 / bp.gravity,
            &bp,
        };
    }

    struct LongCand {
        int64_t zkey;
        double vr;
        double rv;
        double fv;
        double tv;
        uint32_t ui;
        uint32_t li;
    };
    std::array<std::vector<LongCand>, 3> cands_by_ball;

    const double max_v0 = std::max({kTopSpeedLex[0], kTopSpeedLex[1], kTopSpeedLex[2]});
    for (uint32_t ui = 0; ui < rim_nids.size(); ++ui) {
        const auto& rp = places[rim_nids[ui]];
        const double max_drop_u = rp.y - y_min;
        if (max_drop_u < kLongDropMinFall) continue;

        double rmax = 0.0;
        for (const auto& b : bounds) {
            const double mr = btk::game::max_horizontal_reach(max_drop_u, max_v0, *b.bp, 0.0, kSag, true, kAirThrustScale);
            if (mr > rmax) rmax = mr;
        }
        rmax = std::min(rmax + 1e-5, cap_dist);
        if (rmax <= min_reach) continue;

        const int32_t gx0 = static_cast<int32_t>(std::floor((rp.x - rmax) / kGridStep));
        const int32_t gx1 = static_cast<int32_t>(std::floor((rp.x + rmax) / kGridStep));
        const int32_t gz0 = static_cast<int32_t>(std::floor((rp.z - rmax) / kGridStep));
        const int32_t gz1 = static_cast<int32_t>(std::floor((rp.z + rmax) / kGridStep));
        const double rmax_sq = rmax * rmax;

        for (int32_t gx = gx0; gx <= gx1; ++gx) {
            for (int32_t gz = gz0; gz <= gz1; ++gz) {
                auto git = land_grid.find(pack_cell(gx, gz));
                if (git == land_grid.end()) continue;
                for (uint32_t li : git->second) {
                    const auto& lp = places[land_nids[li]];
                    const double f = rp.y - lp.y;
                    if (f < kLongDropMinFall) continue;
                    const double dx = lp.x - rp.x;
                    const double dz = lp.z - rp.z;
                    const double r2 = dx * dx + dz * dz;
                    if (r2 <= min_reach_sq || r2 > rmax_sq) continue;
                    const double r = std::sqrt(r2);
                    if (r > cap_dist + 1e-9) continue;

                    const double f_sag = f + kSag;
                    const double sqrt_fsag = std::sqrt(f_sag);
                    const double gain = btk::game::hull_gain(dx, dz);

                    for (int bi = 0; bi < 3; ++bi) {
                        const auto& b = bounds[bi];
                        const double a_ub = std::min(b.inv_k, b.sqrt_two_over_g * sqrt_fsag);
                        if (r > b.v_lim * a_ub + b.a_over_g * gain * f_sag + 1e-5) continue;

                        const double t_c = btk::game::fall_time_frames(f_sag, 0.0, *b.bp);
                        if (!std::isfinite(t_c)) continue;
                        const double kb = b.bp->drag;
                        const double a_int = btk::game::decay_integral(t_c, kb);
                        if (a_int <= 1e-9) continue;
                        const double s_disp = (b.bp->air_accel * kAirThrustScale * gain) * (t_c - a_int) / kb;
                        const double v_c = std::max(0.0, (r - s_disp) / a_int);
                        if (v_c <= kTopSpeedLex[static_cast<std::size_t>(b.bidx)] + 1e-9) {
                            const int64_t zkey = static_cast<int64_t>(ui) * n_zones + land_zid[li];
                            cands_by_ball[bi].push_back(LongCand{zkey, v_c, r, f, t_c, ui, li});
                        }
                    }
                }
            }
        }
    }

    for (int bi = 0; bi < 3; ++bi) {
        auto& cands = cands_by_ball[bi];
        if (cands.empty()) continue;
        const int bidx = bounds[bi].bidx;
        std::sort(cands.begin(), cands.end(), [](const LongCand& a, const LongCand& b) {
            if (a.zkey != b.zkey) return a.zkey < b.zkey;
            if (a.vr != b.vr) return a.vr < b.vr;
            if (a.rv != b.rv) return a.rv < b.rv;
            return a.li < b.li;
        });

        int64_t done_zk = -1;
        int64_t cur_zk = -1;
        int tried_in_zk = 0;
        for (const auto& c : cands) {
            if (c.zkey == done_zk) continue;
            if (c.zkey != cur_zk) { cur_zk = c.zkey; tried_in_zk = 0; }
            if (tried_in_zk >= 2) continue;
            ++tried_in_zk;

            const uint32_t u_nid = rim_nids[c.ui];
            const uint32_t v_nid = land_nids[c.li];
            if (!on_top.empty() && unstable_flight_endpoint(on_top, u_nid, v_nid, c.vr, c.fv)) continue;
            const auto& pu = places[u_nid];
            const auto& pv = places[v_nid];
            if (long_arc_clear(pu.x, pu.y, pu.z, pv.x, pv.y, pv.z, c.vr, c.tv, bidx, switch_bidx[v_nid])) {
                const double cost = std::max(c.rv, kFlightTimeCells * c.tv) +
                                    kFlightCost + kLongDropCost +
                                    (c.vr > kEasySpeed ? kSpeedCost * (c.vr - kEasySpeed) : 0.0);
                const uint32_t fk = flight_edge_kind(u_nid, c.vr, c.fv, static_cast<int8_t>(bidx));
                back[v_nid].push_back(BackEdge{u_nid, static_cast<float>(cost), fk});
                flights.push_back(FlightEdgeRec{u_nid, v_nid});
                record_flight_cond(u_nid, v_nid, c.vr, static_cast<int8_t>(bidx), c.tv);
                done_zk = c.zkey;
            }
        }
    }
}

void Ways::build_fan_lift(const FanField& fan, const std::vector<FanField>& all_fans) {
    const double x = 0.5 * (fan.low.x + fan.high.x);
    const double z = 0.5 * (fan.low.z + fan.high.z);
    const int32_t fi = static_cast<int32_t>(std::floor(x / kCellSize));
    const int32_t fj = static_cast<int32_t>(std::floor(z / kCellSize));
    const double fx0 = fan.low.x, fx1 = fan.high.x;
    const double fz0 = fan.low.z, fz1 = fan.high.z;
    const double x0 = fx0 - kBallUp, x1 = fx1 + kBallUp;
    const double z0 = fz0 - kBallUp, z1 = fz1 + kBallUp;
    const double hx = 0.5 * (fx1 - fx0) + kBallUp;
    const double hz = 0.5 * (fz1 - fz0) + kBallUp;
    const uint32_t open_kind = intern_kind(StepKind::simple(StepTag::Lift));

    struct FootRec { uint32_t nid; Node node; double h; uint32_t fkind; };
    std::vector<FootRec> feet;
    for (int32_t i = static_cast<int32_t>(std::floor(x0 / kCellSize));
         i <= static_cast<int32_t>(std::floor(x1 / kCellSize)); ++i) {
        const double cx = cell_centre(i);
        if (cx < x0 || cx > x1) continue;
        for (int32_t j = static_cast<int32_t>(std::floor(z0 / kCellSize));
             j <= static_cast<int32_t>(std::floor(z1 / kCellSize)); ++j) {
            const double cz = cell_centre(j);
            if (cz < z0 || cz > z1) continue;
            const auto hs = ground.layers_at(i, j);
            for (std::size_t k = 0; k < hs.size(); ++k) {
                const double h = hs[k];
                if (h < fan.low.y - 2.0 * kBallUp || h > fan.high.y) continue;
                auto nid_opt = find_nid(Node{i, j, static_cast<int32_t>(k)});
                if (!nid_opt) continue;
                const uint32_t nid = *nid_opt;
                std::string blocker;
                if (auto it = in_way.find(nid); it != in_way.end()) blocker = it->second;
                else if (auto it2 = on_top.find(nid); it2 != on_top.end()) blocker = it2->second;
                uint32_t fkind = open_kind;
                if (is_fan_blocker_part(blocker)) {
                    StepKind bk; bk.tag = StepTag::BlockedLift; bk.detail = part_kind(blocker);
                    fkind = intern_kind(bk);
                }
                feet.push_back(FootRec{nid, id_to_node[nid], h, fkind});
            }
        }
    }
    if (feet.empty()) return;

    const double ceiling = fan.high.y + kLiftCoast;
    btk::core::FlatU64Map<uint8_t> emitted(256);

    auto emit = [&](uint32_t land_nid, uint32_t foot_nid, double cost, uint32_t fkind, const LiftCond& lc) {
        const uint64_t ek = pack_edge_u64(foot_nid, land_nid);
        if (!emitted.insert_or_assign(ek, 1)) return;
        lifts[land_nid].push_back(BackEdge{foot_nid, static_cast<float>(cost), fkind});
        auto it = lift_costs.find(ek);
        if (it == lift_costs.end() || cost < it->second) {
            lift_conditions[ek] = lc;
            lift_costs[ek] = cost;
        }
    };

    double min_foot_h = 1e30;
    for (const auto& ft : feet) min_foot_h = std::min(min_foot_h, ft.h);

    // 1) Dense near-range rising landings
    const double top_cap = fan.high.y - 0.5;
    for (int32_t di = -kLiftReach; di <= kLiftReach; ++di) {
        for (int32_t dj = -kLiftReach; dj <= kLiftReach; ++dj) {
            const int32_t i = fi + di, j = fj + dj;
            const double cx = cell_centre(i), cz = cell_centre(j);
            if (cx >= fx0 && cx <= fx1 && cz >= fz0 && cz <= fz1) continue;
            const auto hs = ground.layers_at(i, j);
            if (hs.empty()) continue;
            const double dx = cx - x, dz = cz - z;
            const double dist = std::hypot(dx, dz);
            const double cost = kLiftCost + dist;
            const double need = fan_glide_drop(dx, dz, hx, hz);
            for (std::size_t k = 0; k < hs.size(); ++k) {
                const double h = hs[k];
                if (h + kBallUp >= ceiling || h - min_foot_h < kLiftRise) continue;
                const double base_y = h + kBallUp;
                if (need > (ceiling - base_y) + kSag) continue;
                const double min_y = (base_y >= top_cap)
                    ? std::min(ceiling - 0.1, base_y)
                    : std::min(top_cap, base_y + need);
                if (dist > 5.5 && !fan_path_clear(ground, x, z, min_y, cx, cz, base_y)) continue;
                auto land_opt = find_nid(Node{i, j, static_cast<int32_t>(k)});
                if (!land_opt) continue;
                const LiftCond lc{x, z, min_y, ceiling};
                for (const auto& ft : feet) {
                    if (h - ft.h >= kLiftRise) emit(*land_opt, ft.nid, cost, ft.fkind, lc);
                }
            }
        }
    }

    // Representative feet (closest to fan center in each 8-connected (fkind, height) component)
    std::vector<FootRec> rep_feet;
    if (feet.size() <= 1) {
        rep_feet = feet;
    } else {
        std::unordered_map<uint64_t, std::vector<std::size_t>> by_cell;
        for (std::size_t idx = 0; idx < feet.size(); ++idx) {
            by_cell[pack_cell(feet[idx].node.i, feet[idx].node.j)].push_back(idx);
        }
        std::vector<uint8_t> vis(feet.size(), 0);
        std::vector<std::size_t> stk;
        for (std::size_t s = 0; s < feet.size(); ++s) {
            if (vis[s]) continue;
            vis[s] = 1;
            stk.assign(1, s);
            std::size_t best = s;
            auto d2_of = [&](const FootRec& fr) {
                const double ddx = cell_centre(fr.node.i) - x;
                const double ddz = cell_centre(fr.node.j) - z;
                return ddx * ddx + ddz * ddz;
            };
            double best_d = d2_of(feet[s]);
            while (!stk.empty()) {
                const std::size_t cur = stk.back();
                stk.pop_back();
                const auto& cf = feet[cur];
                for (int32_t di = -1; di <= 1; ++di) {
                    for (int32_t dj = -1; dj <= 1; ++dj) {
                        auto it = by_cell.find(pack_cell(cf.node.i + di, cf.node.j + dj));
                        if (it == by_cell.end()) continue;
                        for (std::size_t nxt : it->second) {
                            if (vis[nxt]) continue;
                            const auto& nf = feet[nxt];
                            if (nf.fkind == cf.fkind && std::abs(nf.h - cf.h) <= kMostRise) {
                                vis[nxt] = 1;
                                stk.push_back(nxt);
                                const double nd = d2_of(nf);
                                if (nd < best_d || (nd == best_d && nf.node < feet[best].node)) {
                                    best = nxt;
                                    best_d = nd;
                                }
                            }
                        }
                    }
                }
            }
            rep_feet.push_back(feet[best]);
        }
    }

    // 2) Inter-fan chains
    for (const auto& other : all_fans) {
        if (&other == &fan) continue;
        const double ox = 0.5 * (other.low.x + other.high.x);
        const double oz = 0.5 * (other.low.z + other.high.z);
        const double dx = ox - x, dz = oz - z;
        const double dist = std::hypot(dx, dz);
        if (dist <= 1e-6 || dist > kLiftMaxReach) continue;
        const double entry_y = other.low.y + kBallUp;
        if (entry_y >= ceiling) continue;
        const double ohx = 0.5 * (other.high.x - other.low.x) + kBallUp;
        const double ohz = 0.5 * (other.high.z - other.low.z) + kBallUp;
        const double ux = std::abs(dx) / dist, uz = std::abs(dz) / dist;
        const double r_entry = std::min(ohx / std::max(ux, 1e-9), ohz / std::max(uz, 1e-9));
        const double need = fan_glide_drop(dx, dz, hx, hz, r_entry);
        if (need > (ceiling - entry_y) + kSag) continue;

        const double ox0 = other.low.x - kBallUp, ox1 = other.high.x + kBallUp;
        const double oz0 = other.low.z - kBallUp, oz1 = other.high.z + kBallUp;
        uint32_t target_nid = UINT32_MAX;
        Node target_node{};
        double target_d = 1e30;
        for (int32_t oi = static_cast<int32_t>(std::floor(ox0 / kCellSize));
             oi <= static_cast<int32_t>(std::floor(ox1 / kCellSize)); ++oi) {
            const double ocx = cell_centre(oi);
            if (ocx < ox0 || ocx > ox1) continue;
            for (int32_t oj = static_cast<int32_t>(std::floor(oz0 / kCellSize));
                 oj <= static_cast<int32_t>(std::floor(oz1 / kCellSize)); ++oj) {
                const double ocz = cell_centre(oj);
                if (ocz < oz0 || ocz > oz1) continue;
                const auto ohs = ground.layers_at(oi, oj);
                if (ohs.empty()) continue;
                const double od = (ocx - ox) * (ocx - ox) + (ocz - oz) * (ocz - oz);
                for (std::size_t ok = 0; ok < ohs.size(); ++ok) {
                    if (ohs[ok] < other.low.y - 2.0 * kBallUp || ohs[ok] > other.high.y) continue;
                    const Node cand{oi, oj, static_cast<int32_t>(ok)};
                    if (od < target_d || (od == target_d && (target_nid == UINT32_MAX || cand < target_node))) {
                        if (auto tid = find_nid(cand)) {
                            target_d = od;
                            target_nid = *tid;
                            target_node = cand;
                        }
                    }
                }
            }
        }
        if (target_nid == UINT32_MAX) continue;
        const double comfort_y = std::min(fan.high.y - 1.0, other.high.y - 1.0);
        const double want_y = std::max(entry_y + need + 1.5, comfort_y);
        const double min_y = (entry_y >= top_cap)
            ? std::min(ceiling - 0.1, entry_y)
            : std::min(top_cap, want_y);
        if (!fan_path_clear(ground, x, z, min_y, ox, oz, entry_y)) continue;
        const double cost = kLiftCost + dist + kLiftGlideCost;
        const LiftCond lc{x, z, min_y, ceiling};
        for (const auto& ft : rep_feet) {
            if (ft.nid != target_nid) emit(target_nid, ft.nid, cost, ft.fkind, lc);
        }
    }

    // 3) Bucketed extended-range & level/descending Paper glides
    struct ExtBucket { double dist; Node node; uint32_t nid; double cx, cz, h, need; };
    std::map<std::tuple<int32_t, int32_t, int32_t>, ExtBucket> buckets;
    const double max_r_sq = static_cast<double>(kLiftMaxReach * kLiftMaxReach);
    const double min_flat_sq = kLiftMinFlatDist * kLiftMinFlatDist;
    double min_rep_h = 1e30, max_rep_h = -1e30;
    for (const auto& ft : rep_feet) {
        min_rep_h = std::min(min_rep_h, ft.h);
        max_rep_h = std::max(max_rep_h, ft.h);
    }

    for (int32_t di = -kLiftMaxReach; di <= kLiftMaxReach; ++di) {
        const int32_t i = fi + di;
        const double cx = cell_centre(i);
        const double dx = cx - x;
        const double dx_sq = dx * dx;
        if (dx_sq > max_r_sq) continue;
        const bool near_i = (di >= -kLiftReach && di <= kLiftReach);
        const int32_t bi = floor_div(i, kLiftBucketCell);
        for (int32_t dj = -kLiftMaxReach; dj <= kLiftMaxReach; ++dj) {
            const int32_t j = fj + dj;
            const auto hs = ground.layers_at(i, j);
            if (hs.empty()) continue;
            const double cz = cell_centre(j);
            if (cx >= fx0 && cx <= fx1 && cz >= fz0 && cz <= fz1) continue;
            const double dz = cz - z;
            const double d_sq = dx_sq + dz * dz;
            if (d_sq > max_r_sq) continue;
            const bool in_near = near_i && (dj >= -kLiftReach && dj <= kLiftReach);
            if (in_near && d_sq < min_flat_sq) continue;
            const double dist = std::sqrt(d_sq);
            double need = -1.0;
            const int32_t bj = floor_div(j, kLiftBucketCell);
            for (std::size_t k = 0; k < hs.size(); ++k) {
                const double h = hs[k];
                if (h + kBallUp >= ceiling) continue;
                if (in_near && h - max_rep_h >= kLiftRise) continue;
                if (!in_near && h - min_rep_h < kLiftRise && d_sq < min_flat_sq) continue;
                if (need < 0.0) need = fan_glide_drop(dx, dz, hx, hz);
                if (need > (ceiling - (h + kBallUp)) + kSag) continue;
                auto bkey = std::make_tuple(bi, bj, static_cast<int32_t>(std::llround(h * 0.5)));
                const Node cand{i, j, static_cast<int32_t>(k)};
                auto it = buckets.find(bkey);
                if (it == buckets.end() || dist < it->second.dist ||
                    (dist == it->second.dist && cand < it->second.node)) {
                    if (auto lnid = find_nid(cand)) {
                        buckets[bkey] = ExtBucket{dist, cand, *lnid, cx, cz, h, need};
                    }
                }
            }
        }
    }

    for (const auto& [_, b] : buckets) {
        const double base_y = b.h + kBallUp;
        const double min_y = (base_y >= top_cap)
            ? std::min(ceiling - 0.1, base_y)
            : std::min(top_cap, base_y + b.need);
        if (!fan_path_clear(ground, x, z, min_y, b.cx, b.cz, base_y)) continue;
        const double cost = kLiftCost + b.dist + kLiftGlideCost;
        const LiftCond lc{x, z, min_y, ceiling};
        for (const auto& ft : rep_feet) {
            if (b.h - ft.h < kLiftRise && b.dist < kLiftMinFlatDist) continue;
            emit(b.nid, ft.nid, cost, ft.fkind, lc);
        }
    }
}

Ways Ways::build(
    const Terrain& ground,
    const std::vector<FanField>& fans,
    const std::map<std::string, btk::core::Vec3d>& trafo_map,
    const std::map<Node, std::string>& in_way_nodes,
    const std::map<Node, std::string>& on_top_nodes,
    const std::vector<std::pair<std::string, btk::core::Vec3d>>& loose_in) {
    Ways w;
    w.ground = ground;
    w.loose = loose_in;
    w.init_nodes_from_terrain();
    w.init_trafos(trafo_map);

    for (const auto& [nd, pname] : in_way_nodes) {
        if (auto nid = w.find_nid(nd)) w.in_way[*nid] = pname;
    }
    for (const auto& [nd, pname] : on_top_nodes) {
        if (auto nid = w.find_nid(nd)) w.on_top[*nid] = pname;
    }

    // Identify tall blockers
    std::unordered_map<std::string, double> covered;
    for (const auto& [nid, pname] : w.in_way) {
        auto it = covered.find(pname);
        const double py = w.places[nid].y;
        if (it == covered.end() || py > it->second) covered[pname] = py;
    }
    for (const auto& [nid, pname] : w.on_top) {
        auto it = covered.find(pname);
        if (it != covered.end() && w.places[nid].y - it->second >= kTallBlocker) {
            w.blockers.insert(pname);
        }
    }

    w.compute_grades();
    w.compute_widths();
    const uint32_t beam_k = w.intern_kind(StepKind::simple(StepTag::RollBeam));
    w.build_roll_edges(beam_k);
    w.add_seesaw_bridges(nullptr);
    w.build_near_flights(beam_k);
    w.build_long_drop_flights();
    for (const auto& fan : fans) {
        w.build_fan_lift(fan, fans);
    }
    return w;
}

const StateCsr& Ways::ensure_state_csr() const {
    if (state_csr_cache) return *state_csr_cache;
    auto csr = std::make_shared<StateCsr>();
    const uint32_t v_count = static_cast<uint32_t>(num_nodes());
    const uint32_t size = v_count * 3;
    csr->graph.num_nodes = size;
    csr->graph.indptr.assign(size + 1, 0);

    // Assign spot IDs starting at 1 (0 = no spot penalty / same spot)
    std::vector<uint32_t> node_spot_id(v_count, 0);
    csr->spot_to_id.reserve(v_count / 4 + 16);
    for (uint32_t nid = 0; nid < v_count; ++nid) {
        const uint64_t sp = spots[nid].pack();
        auto* existing = csr->spot_to_id.find(sp);
        if (existing) {
            node_spot_id[nid] = *existing;
        } else {
            const uint32_t sid = static_cast<uint32_t>(csr->spot_to_id.size() + 1);
            csr->spot_to_id.insert_or_assign(sp, sid);
            node_spot_id[nid] = sid;
        }
    }

    // Pass 1: count edges per state row
    for (uint32_t nid = 0; nid < v_count; ++nid) {
        const int sw = switch_bidx[nid];
        const auto& b_edges = back[nid];
        const auto& l_edges = lifts[nid];
        for (int bidx = 0; bidx < 3; ++bidx) {
            if (sw >= 0 && sw != bidx) continue;
            const uint32_t sidx = nid * 3 + static_cast<uint32_t>(bidx);
            uint32_t cnt = 0;
            const int n_came = (sw >= 0) ? 3 : 1;
            for (int ci = 0; ci < n_came; ++ci) {
                const int before = (sw >= 0) ? kCameAll[ci] : bidx;
                for (const auto& e : b_edges) {
                    if (dead[e.prior_nid]) continue;
                    const int psw = switch_bidx[e.prior_nid];
                    if (psw >= 0 && psw != before) continue;
                    ++cnt;
                }
                if (before == kBallPaper) {
                    for (const auto& e : l_edges) {
                        if (dead[e.prior_nid]) continue;
                        const int psw = switch_bidx[e.prior_nid];
                        if (psw >= 0 && psw != before) continue;
                        ++cnt;
                    }
                }
            }
            csr->graph.indptr[sidx + 1] = cnt;
        }
    }
    for (uint32_t s = 0; s < size; ++s) {
        csr->graph.indptr[s + 1] += csr->graph.indptr[s];
    }

    const uint32_t total_e = csr->graph.indptr[size];
    csr->graph.indices.resize(total_e);
    csr->base_len.resize(total_e);
    csr->edge_kind.resize(total_e);
    csr->edge_before.resize(total_e);
    csr->edge_spot_b.resize(total_e);

    // Pass 2: fill CSR arrays
    for (uint32_t nid = 0; nid < v_count; ++nid) {
        const int sw = switch_bidx[nid];
        const double node_sw_cost = (sw >= 0 && trap_switch[nid]) ? kTrapTrafoCost : kSwitchCost;
        const uint32_t into_id = node_spot_id[nid];
        const auto& b_edges = back[nid];
        const auto& l_edges = lifts[nid];
        for (int bidx = 0; bidx < 3; ++bidx) {
            if (sw >= 0 && sw != bidx) continue;
            const uint32_t sidx = nid * 3 + static_cast<uint32_t>(bidx);
            uint32_t pos = csr->graph.indptr[sidx];
            const int n_came = (sw >= 0) ? 3 : 1;
            for (int ci = 0; ci < n_came; ++ci) {
                const int before = (sw >= 0) ? kCameAll[ci] : bidx;
                const double switched = (before != bidx) ? node_sw_cost : 0.0;
                const uint32_t sb_val = into_id * 3 + static_cast<uint32_t>(before);
                for (const auto& e : b_edges) {
                    if (dead[e.prior_nid]) continue;
                    const int psw = switch_bidx[e.prior_nid];
                    if (psw >= 0 && psw != before) continue;
                    csr->graph.indices[pos] = e.prior_nid * 3 + static_cast<uint32_t>(before);
                    csr->base_len[pos] = static_cast<double>(e.length) + switched;
                    csr->edge_kind[pos] = e.kind_id;
                    csr->edge_before[pos] = static_cast<uint8_t>(before);
                    csr->edge_spot_b[pos] = (node_spot_id[e.prior_nid] == into_id) ? 0u : sb_val;
                    ++pos;
                }
                if (before == kBallPaper) {
                    for (const auto& e : l_edges) {
                        if (dead[e.prior_nid]) continue;
                        const int psw = switch_bidx[e.prior_nid];
                        if (psw >= 0 && psw != before) continue;
                        csr->graph.indices[pos] = e.prior_nid * 3 + static_cast<uint32_t>(before);
                        csr->base_len[pos] = static_cast<double>(e.length) + switched;
                        csr->edge_kind[pos] = e.kind_id;
                        csr->edge_before[pos] = static_cast<uint8_t>(before);
                        csr->edge_spot_b[pos] = (node_spot_id[e.prior_nid] == into_id) ? 0u : sb_val;
                        ++pos;
                    }
                }
            }
        }
    }
    state_csr_cache = csr;
    return *state_csr_cache;
}

const std::vector<std::vector<FwdEdge>>& Ways::ensure_fwd_adj() const {
    if (fwd_adj_cache) return *fwd_adj_cache;
    auto fwd = std::make_shared<std::vector<std::vector<FwdEdge>>>(num_nodes());
    const uint32_t v_count = static_cast<uint32_t>(num_nodes());
    for (uint32_t nid = 0; nid < v_count; ++nid) {
        for (const auto& e : back[nid]) {
            if (!dead[e.prior_nid]) {
                (*fwd)[e.prior_nid].push_back(FwdEdge{nid, e.kind_id, 0});
            }
        }
        for (const auto& e : lifts[nid]) {
            if (!dead[e.prior_nid]) {
                (*fwd)[e.prior_nid].push_back(FwdEdge{nid, e.kind_id, 1});
            }
        }
    }
    fwd_adj_cache = fwd;
    return *fwd_adj_cache;
}

void Ways::ensure_geo_csr(CsrStructure& out_csr, std::vector<double>& out_w) const {
    if (!geo_csr_cache) {
        auto csr = std::make_shared<CsrStructure>();
        const uint32_t v_count = static_cast<uint32_t>(num_nodes());
        csr->num_nodes = v_count;
        csr->indptr.assign(v_count + 1, 0);
        for (uint32_t nid = 0; nid < v_count; ++nid) {
            uint32_t cnt = 0;
            for (const auto& e : back[nid]) if (!dead[e.prior_nid]) ++cnt;
            for (const auto& e : lifts[nid]) if (!dead[e.prior_nid]) ++cnt;
            csr->indptr[nid + 1] = csr->indptr[nid] + cnt;
        }
        const uint32_t total = csr->indptr[v_count];
        csr->indices.resize(total);
        geo_csr_weights.resize(total);
        for (uint32_t nid = 0; nid < v_count; ++nid) {
            uint32_t pos = csr->indptr[nid];
            const auto& pt = places[nid];
            for (const auto& e : back[nid]) {
                if (dead[e.prior_nid]) continue;
                csr->indices[pos] = e.prior_nid;
                geo_csr_weights[pos] = btk::core::v_dist(places[e.prior_nid], pt);
                ++pos;
            }
            for (const auto& e : lifts[nid]) {
                if (dead[e.prior_nid]) continue;
                csr->indices[pos] = e.prior_nid;
                geo_csr_weights[pos] = btk::core::v_dist(places[e.prior_nid], pt);
                ++pos;
            }
        }
        geo_csr_cache = csr;
    }
    out_csr = *geo_csr_cache;
    out_w = geo_csr_weights;
}

btk::core::FlatU64Map<double> Ways::safe_single_cells(double margin) const {
    btk::core::FlatU64Map<double> out(ground.layers.cell_count());
    constexpr std::array<std::pair<int32_t, int32_t>, 4> kCard = {{{1, 0}, {-1, 0}, {0, 1}, {0, -1}}};
    for (std::size_t col = 0; col < ground.layers.cell_count(); ++col) {
        const auto hs = ground.layers.col_values(col);
        if (hs.size() != 1) continue;
        const double h0 = hs[0];
        const Cell c = unpack_cell(ground.layers.cell_keys[col]);
        bool ok = true;
        for (const auto& [di, dj] : kCard) {
            const auto nhs = ground.layers_at(c.i + di, c.j + dj);
            bool found = false;
            for (double hh : nhs) {
                if (std::abs(hh - h0) <= margin) { found = true; break; }
            }
            if (!found) { ok = false; break; }
        }
        if (ok) out.insert_or_assign(ground.layers.cell_keys[col], h0);
    }
    return out;
}

Ways Ways::regular() const {
    Ways nw = *this;
    nw.invalidate_caches();
    nw.terrain_search = false;

    // Strip Grade wrappers from back edges
    std::vector<uint32_t> remap(nw.kinds.size());
    bool any_grade = false;
    for (std::size_t k = 0; k < nw.kinds.size(); ++k) {
        if (nw.kinds[k].tag == StepTag::Grade) {
            StepKind inner;
            inner.tag = nw.kinds[k].inner_tag;
            inner.val1 = nw.kinds[k].val2;
            inner.detail = nw.kinds[k].detail;
            remap[k] = nw.intern_kind(inner);
            any_grade = true;
        } else {
            remap[k] = static_cast<uint32_t>(k);
        }
    }
    if (any_grade) {
        for (auto& edges : nw.back) {
            for (auto& e : edges) e.kind_id = remap[e.kind_id];
        }
    }
    return nw;
}

Ways Ways::with_parts(
    const std::set<std::string>& gone,
    const std::vector<std::pair<std::string, std::vector<RawTri3d>>>& come,
    const std::set<std::string>& cleared) const {
    Ways nw = *this;
    nw.invalidate_caches();
    nw.fresh_nids.clear();

    std::set<std::string> moved_blockers = cleared;
    for (const auto& b : blockers) {
        if (gone.count(b) && (terrain_search || part_kind(b) == std::string(kModuleSwitchBridge) + "_Bridge")) {
            moved_blockers.insert(b);
        }
    }
    for (const auto& g : gone) nw.blockers.erase(g);

    // Mark gone on_top nodes dead & remove push penalty on gone in_way nodes
    for (auto it = nw.on_top.begin(); it != nw.on_top.end(); ) {
        if (gone.count(it->second)) {
            nw.dead[it->first] = 1;
            nw.back[it->first].clear();
            it = nw.on_top.erase(it);
        } else {
            ++it;
        }
    }
    for (auto it = nw.in_way.begin(); it != nw.in_way.end(); ) {
        if (gone.count(it->second)) {
            const uint32_t nid = it->first;
            for (auto& e : nw.back[nid]) {
                if (nw.kinds[e.kind_id].tag == StepTag::Push) {
                    e.length = static_cast<float>(std::max(0.0, static_cast<double>(e.length) - kPushCost));
                    e.kind_id = nw.width_kind[nid];
                }
            }
            it = nw.in_way.erase(it);
        } else {
            ++it;
        }
    }

    // Rasterize `come` parts: kill occluded lower nodes & add fresh top nodes
    std::vector<std::pair<std::string, std::vector<std::pair<Cell, double>>>> come_tops;
    come_tops.reserve(come.size());
    for (const auto& [name, tris] : come) {
        auto rt = room_and_tops(tris);
        come_tops.emplace_back(name, std::move(rt.tops));
        rt.room.for_each([&](uint64_t ckey, const SpanRange& sr) {
            const Cell c = unpack_cell(ckey);
            const auto hs = nw.ground.layers.at_key(ckey);
            for (std::size_t k = 0; k < hs.size(); ++k) {
                if (hs[k] > sr.under - 0.1 && hs[k] < sr.top - kSpaceSame) {
                    if (auto nid = nw.find_nid(Node{c.i, c.j, static_cast<int32_t>(k)})) {
                        nw.dead[*nid] = 1;
                        nw.back[*nid].clear();
                    }
                }
            }
        });
    }

    // Rebuild CellTable if new heights are added to cells
    std::map<uint64_t, std::vector<std::pair<double, std::string>>> added_per_cell;
    for (const auto& [name, tops] : come_tops) {
        for (const auto& [cell, h] : tops) {
            const uint64_t ck = pack_cell(cell.i, cell.j);
            const auto hs = nw.ground.layers.at_key(ck);
            bool dup = false;
            for (std::size_t k = 0; k < hs.size(); ++k) {
                if (std::abs(h - hs[k]) < kSpaceSame) {
                    if (auto nid = nw.find_nid(Node{cell.i, cell.j, static_cast<int32_t>(k)});
                        nid && !nw.dead[*nid]) {
                        dup = true;
                        break;
                    }
                }
            }
            if (!dup) {
                if (auto ait = added_per_cell.find(ck); ait != added_per_cell.end()) {
                    for (const auto& [eh, _] : ait->second) {
                        if (std::abs(h - eh) < kSpaceSame) { dup = true; break; }
                    }
                }
            }
            if (!dup) added_per_cell[ck].emplace_back(h, name);
        }
    }

    if (!added_per_cell.empty()) {
        // Rebuild nw.ground.layers preserving existing k indices, appending fresh layers at end of each cell
        CellTable<double> new_layers;
        new_layers.reserve(nw.ground.layers.cell_count() + added_per_cell.size(),
                           nw.ground.layers.value_count() + added_per_cell.size() * 2);
        std::vector<double> buf;
        for (std::size_t col = 0; col < nw.ground.layers.cell_count(); ++col) {
            const uint64_t ck = nw.ground.layers.cell_keys[col];
            const auto hs = nw.ground.layers.col_values(col);
            auto ait = added_per_cell.find(ck);
            if (ait == added_per_cell.end()) {
                new_layers.push_cell(ck, hs);
            } else {
                buf.assign(hs.begin(), hs.end());
                const Cell c = unpack_cell(ck);
                for (const auto& [h, pname] : ait->second) {
                    const int32_t k = static_cast<int32_t>(buf.size());
                    buf.push_back(h);
                    const uint32_t nid = static_cast<uint32_t>(nw.id_to_node.size());
                    const Node nd{c.i, c.j, k};
                    const btk::core::Vec3d pt{cell_centre(c.i), h, cell_centre(c.j)};
                    nw.id_to_node.push_back(nd);
                    nw.places.push_back(pt);
                    nw.spots.push_back(spot_of_place(pt));
                    nw.switch_bidx.push_back(-1);
                    nw.targets_bidx.push_back(-1);
                    nw.trap_switch.push_back(0);
                    nw.dead.push_back(0);
                    nw.is_rim.push_back(0);
                    nw.width_kind.push_back(0);
                    nw.back.emplace_back();
                    nw.lifts.emplace_back();
                    nw.node_to_id.insert_or_assign(pack_node_key(c.i, c.j, k), nid);
                    nw.on_top[nid] = pname;
                    nw.fresh_nids.push_back(nid);
                }
                new_layers.push_cell(ck, buf);
                added_per_cell.erase(ait);
            }
        }
        for (const auto& [ck, entries] : added_per_cell) {
            buf.clear();
            const Cell c = unpack_cell(ck);
            for (const auto& [h, pname] : entries) {
                const int32_t k = static_cast<int32_t>(buf.size());
                buf.push_back(h);
                const uint32_t nid = static_cast<uint32_t>(nw.id_to_node.size());
                const Node nd{c.i, c.j, k};
                const btk::core::Vec3d pt{cell_centre(c.i), h, cell_centre(c.j)};
                nw.id_to_node.push_back(nd);
                nw.places.push_back(pt);
                nw.spots.push_back(spot_of_place(pt));
                nw.switch_bidx.push_back(-1);
                nw.targets_bidx.push_back(-1);
                nw.trap_switch.push_back(0);
                nw.dead.push_back(0);
                nw.is_rim.push_back(0);
                nw.width_kind.push_back(0);
                nw.back.emplace_back();
                nw.lifts.emplace_back();
                nw.node_to_id.insert_or_assign(pack_node_key(c.i, c.j, k), nid);
                nw.on_top[nid] = pname;
                nw.fresh_nids.push_back(nid);
            }
            new_layers.push_cell(ck, buf);
        }
        nw.ground.layers = std::move(new_layers);

        // Compute widths for fresh nodes and connect 8-neighbors touching fresh nodes
        const uint32_t open_k = nw.intern_kind(StepKind::simple(StepTag::RollOpen));
        const uint32_t edge_k = nw.intern_kind(StepKind::simple(StepTag::RollEdge));
        const uint32_t narrow_k = nw.intern_kind(StepKind::simple(StepTag::RollNarrow));
        std::set<uint32_t> fresh_set(nw.fresh_nids.begin(), nw.fresh_nids.end());
        std::set<uint32_t> about_set = fresh_set;

        for (uint32_t fnid : nw.fresh_nids) {
            const Node& nd = nw.id_to_node[fnid];
            const double h = nw.places[fnid].y;
            int level = 0;
            for (int32_t di = -1; di <= 1; ++di) {
                for (int32_t dj = -1; dj <= 1; ++dj) {
                    if (!di && !dj) continue;
                    const auto nhs = nw.ground.layers_at(nd.i + di, nd.j + dj);
                    bool near = false;
                    for (std::size_t k = 0; k < nhs.size(); ++k) {
                        if (std::abs(nhs[k] - h) <= kLevelTol) near = true;
                        if (auto onid = nw.find_nid(Node{nd.i + di, nd.j + dj, static_cast<int32_t>(k)})) {
                            about_set.insert(*onid);
                        }
                    }
                    if (near) ++level;
                }
            }
            nw.width_kind[fnid] = (level == 8) ? open_k : (level >= 5 ? edge_k : narrow_k);
        }

        for (uint32_t u : about_set) {
            if (nw.dead[u]) continue;
            const Node& un = nw.id_to_node[u];
            const double h = nw.places[u].y;
            for (int32_t di = -1; di <= 1; ++di) {
                for (int32_t dj = -1; dj <= 1; ++dj) {
                    if (!di && !dj) continue;
                    const double slen = std::hypot(static_cast<double>(di), static_cast<double>(dj)) * kCellSize;
                    const auto nhs = nw.ground.layers_at(un.i + di, un.j + dj);
                    const int max_n = nhs.empty() ? kCarry : 1;
                    for (int n = 1; n <= max_n; ++n) {
                        const auto there = nw.ground.layers_at(un.i + n * di, un.j + n * dj);
                        if (there.empty()) continue;
                        bool level = false;
                        for (double hh : there) if (std::abs(hh - h) <= kClimb) { level = true; break; }
                        for (std::size_t kk = 0; kk < there.size(); ++kk) {
                            const double hh = there[kk];
                            const double rise = hh - h;
                            if (rise > kMostRise || rise < -kDrop || rise > (n > 1 ? kClimb : kSteep)) continue;
                            const double fall = std::max(0.0, h - hh - kClimb);
                            if (n > 1 && fall <= 0.0) continue;
                            if (fall > 0.0 && level) continue;
                            auto v_opt = nw.find_nid(Node{un.i + n * di, un.j + n * dj, static_cast<int32_t>(kk)});
                            if (!v_opt || nw.dead[*v_opt]) continue;
                            const uint32_t v = *v_opt;
                            if (!fresh_set.count(u) && !fresh_set.count(v)) continue;
                            double cost = static_cast<double>(n) * slen +
                                          kFallCost * fall +
                                          (fall > kLongFall ? kLongFallCost : 0.0) +
                                          kSteepCost * std::max(0.0, rise - kClimb);
                            uint32_t ek = nw.width_kind[v];
                            if (auto oit = nw.on_top.find(v); oit != nw.on_top.end()) {
                                StepKind sk; sk.tag = StepTag::Ride; sk.detail = part_kind(oit->second);
                                ek = nw.intern_kind(sk);
                            } else if (rise < -kClimb) {
                                StepKind sk; sk.tag = StepTag::Fall; sk.val1 = fall_band(-rise);
                                ek = nw.intern_kind(sk);
                            } else if (rise > kClimb) {
                                StepKind sk; sk.tag = StepTag::Climb;
                                sk.val1 = static_cast<double>(std::min(3, static_cast<int>(std::ceil(rise))));
                                ek = nw.intern_kind(sk);
                            }
                            nw.back[v].push_back(BackEdge{u, static_cast<float>(cost), ek});
                        }
                        break;
                    }
                }
            }
        }

        std::set<std::string> wippe_names, lift_names;
        for (const auto& [name, _] : come) {
            const auto pk = part_kind(name);
            if (pk == "P_Modul_30_Wippe") wippe_names.insert(name);
            else if (pk == "P_Modul_03_Floor") lift_names.insert(name);
        }
        if (!wippe_names.empty()) nw.add_seesaw_bridges(&wippe_names);
        if (!lift_names.empty()) nw.add_lift_floor_bridges(lift_names);
    }

    // Remove flights invalidated by moved blockers or occluded by newly laid surfaces
    if ((!nw.fresh_nids.empty() || !moved_blockers.empty()) && !nw.flights.empty()) {
        std::unordered_map<uint64_t, double> lain;
        double lx0 = 1e30, lx1 = -1e30, lz0 = 1e30, lz1 = -1e30, ly_min = 1e30, ly_max = -1e30;
        for (uint32_t fnid : nw.fresh_nids) {
            const Node& nd = nw.id_to_node[fnid];
            const double y = nw.places[fnid].y;
            lain[pack_cell(nd.i, nd.j)] = y;
            lx0 = std::min(lx0, static_cast<double>(nd.i) * kCellSize);
            lx1 = std::max(lx1, static_cast<double>(nd.i + 1) * kCellSize);
            lz0 = std::min(lz0, static_cast<double>(nd.j) * kCellSize);
            lz1 = std::max(lz1, static_cast<double>(nd.j + 1) * kCellSize);
            ly_min = std::min(ly_min, y);
            ly_max = std::max(ly_max, y);
        }

        std::unordered_map<uint32_t, std::set<uint32_t>> stopped;
        std::vector<FlightEdgeRec> kept_flights;
        kept_flights.reserve(nw.flights.size());
        for (const auto& f : nw.flights) {
            bool stop = false;
            if (!moved_blockers.empty()) {
                auto iit = in_way.find(f.from_nid);
                auto oit = on_top.find(f.from_nid);
                if ((iit != in_way.end() && moved_blockers.count(iit->second)) ||
                    (oit != on_top.end() && moved_blockers.count(oit->second))) {
                    stop = true;
                }
            }
            if (!stop && !lain.empty()) {
                const auto& a = nw.places[f.from_nid];
                const auto& b = nw.places[f.to_nid];
                if (std::max(a.x, b.x) >= lx0 && std::min(a.x, b.x) <= lx1 &&
                    std::max(a.z, b.z) >= lz0 && std::min(a.z, b.z) <= lz1 &&
                    a.y < ly_max - 0.5 && a.y > ly_min - kOverhead) {
                    const double d2 = std::hypot(b.x - a.x, b.z - a.z);
                    const int n = std::max(2, static_cast<int>(d2 / (kCellSize * 0.5)));
                    const double dxf = (b.x - a.x) / n, dzf = (b.z - a.z) / n;
                    for (int t = 1; t < n; ++t) {
                        const int32_t ci = static_cast<int32_t>(std::floor((a.x + dxf * t) / kCellSize));
                        const int32_t cj = static_cast<int32_t>(std::floor((a.z + dzf * t) / kCellSize));
                        if (auto lit = lain.find(pack_cell(ci, cj)); lit != lain.end()) {
                            if (lit->second > a.y + 0.5 && lit->second < a.y + kOverhead) {
                                stop = true;
                                break;
                            }
                        }
                    }
                }
            }
            if (stop) {
                stopped[f.to_nid].insert(f.from_nid);
            } else {
                kept_flights.push_back(f);
            }
        }
        if (!stopped.empty()) {
            for (const auto& [to_nid, from_set] : stopped) {
                auto& edges = nw.back[to_nid];
                edges.erase(
                    std::remove_if(edges.begin(), edges.end(), [&](const BackEdge& e) {
                        const auto tag = nw.kinds[e.kind_id].tag;
                        return (tag == StepTag::Flight || tag == StepTag::BlockedLaunch) &&
                               from_set.count(e.prior_nid) > 0;
                    }),
                    edges.end());
            }
            nw.flights = std::move(kept_flights);
        }
    }

    // Unblock fan lifts whose blocker part left
    if (!gone.empty()) {
        const uint32_t lift_k = nw.intern_kind(StepKind::simple(StepTag::Lift));
        for (auto& ledges : nw.lifts) {
            for (auto& e : ledges) {
                if (nw.kinds[e.kind_id].tag == StepTag::BlockedLift) {
                    std::string cur_b;
                    if (auto it = nw.in_way.find(e.prior_nid); it != nw.in_way.end()) cur_b = it->second;
                    else if (auto it2 = nw.on_top.find(e.prior_nid); it2 != nw.on_top.end()) cur_b = it2->second;
                    if (!is_fan_blocker_part(cur_b)) e.kind_id = lift_k;
                }
            }
        }
    }

    return nw;
}

Ways Ways::without_mechanisms(
    const std::set<std::string>& without_specs,
    const std::set<std::string>& lock_specs) const {
    if (without_specs.empty() && lock_specs.empty()) return *this;
    Ways nw = *this;
    nw.invalidate_caches();
    nw.omitted.insert(without_specs.begin(), without_specs.end());
    nw.omitted.insert(lock_specs.begin(), lock_specs.end());

    // 1) Remove matching trafos
    if (!without_specs.empty() && !nw.trafos.empty()) {
        std::map<std::string, btk::core::Vec3d> kept;
        for (const auto& tr : nw.trafos) {
            if (!matches_mechanism_spec(tr.name, without_specs)) {
                kept[tr.name] = {tr.x, tr.y, tr.z};
            }
        }
        if (kept.size() != nw.trafos.size()) {
            nw.init_trafos(kept);
        }
    }

    // 2) Remove `without` parts
    if (!without_specs.empty()) {
        for (auto it = nw.on_top.begin(); it != nw.on_top.end(); ) {
            if (matches_mechanism_spec(it->second, without_specs)) {
                nw.dead[it->first] = 1;
                nw.back[it->first].clear();
                it = nw.on_top.erase(it);
            } else {
                ++it;
            }
        }
        for (auto it = nw.in_way.begin(); it != nw.in_way.end(); ) {
            if (matches_mechanism_spec(it->second, without_specs)) {
                const uint32_t nid = it->first;
                for (auto& e : nw.back[nid]) {
                    if (nw.kinds[e.kind_id].tag == StepTag::Push) {
                        e.length = static_cast<float>(std::max(0.0, static_cast<double>(e.length) - kPushCost));
                        e.kind_id = nw.width_kind[nid];
                    }
                }
                it = nw.in_way.erase(it);
            } else {
                ++it;
            }
        }
        for (auto it = nw.blockers.begin(); it != nw.blockers.end(); ) {
            if (matches_mechanism_spec(*it, without_specs)) it = nw.blockers.erase(it);
            else ++it;
        }
        const uint32_t lift_k = nw.intern_kind(StepKind::simple(StepTag::Lift));
        for (auto& ledges : nw.lifts) {
            for (auto& e : ledges) {
                if (nw.kinds[e.kind_id].tag == StepTag::BlockedLift) {
                    std::string cur_b;
                    if (auto it = nw.in_way.find(e.prior_nid); it != nw.in_way.end()) cur_b = it->second;
                    else if (auto it2 = nw.on_top.find(e.prior_nid); it2 != nw.on_top.end()) cur_b = it2->second;
                    if (!is_fan_blocker_part(cur_b)) e.kind_id = lift_k;
                }
            }
        }
    }

    // 3) Lock `lock` parts
    if (!lock_specs.empty()) {
        std::set<uint32_t> locked_nodes;
        for (const auto& [nid, pname] : nw.on_top) {
            if (matches_mechanism_spec(pname, lock_specs)) {
                nw.dead[nid] = 1;
                nw.back[nid].clear();
                locked_nodes.insert(nid);
            }
        }
        for (const auto& [nid, pname] : nw.in_way) {
            if (matches_mechanism_spec(pname, lock_specs)) {
                locked_nodes.insert(nid);
                auto& edges = nw.back[nid];
                edges.erase(
                    std::remove_if(edges.begin(), edges.end(), [&](const BackEdge& e) {
                        return nw.kinds[e.kind_id].tag == StepTag::Push;
                    }),
                    edges.end());
            }
        }
        if (!locked_nodes.empty()) {
            for (auto& edges : nw.back) {
                edges.erase(
                    std::remove_if(edges.begin(), edges.end(), [&](const BackEdge& e) {
                        const auto t = nw.kinds[e.kind_id].tag;
                        return (t == StepTag::Ride || t == StepTag::Push || t == StepTag::BlockedLaunch) &&
                               locked_nodes.count(e.prior_nid) > 0;
                    }),
                    edges.end());
            }
            for (auto& ledges : nw.lifts) {
                ledges.erase(
                    std::remove_if(ledges.begin(), ledges.end(), [&](const BackEdge& e) {
                        return nw.kinds[e.kind_id].tag == StepTag::BlockedLift &&
                               locked_nodes.count(e.prior_nid) > 0;
                    }),
                    ledges.end());
            }
        }
    }
    return nw;
}

std::optional<Ways> Ways::with_momentum(int clearance) const {
    struct RunEdge { uint32_t a, b; double len; };
    std::vector<RunEdge> runs;

    for (int axis = 0; axis < 2; ++axis) {
        std::map<int32_t, std::vector<std::pair<int32_t, double>>> strips;
        for (std::size_t col = 0; col < ground.layers.cell_count(); ++col) {
            const auto hs = ground.layers.col_values(col);
            if (hs.size() != 1) continue;
            const uint32_t nid = ground.layers.offsets[col];
            if (in_way.count(nid)) continue;
            const Cell c = unpack_cell(ground.layers.cell_keys[col]);
            if (axis == 0) strips[c.j].emplace_back(c.i, hs[0]);
            else strips[c.i].emplace_back(c.j, hs[0]);
        }
        for (auto& [across, strip] : strips) {
            std::sort(strip.begin(), strip.end());
            const int n = static_cast<int>(strip.size());
            for (int i = 1; i + 1 < n; ++i) {
                const double low = strip[i].second;
                if (!(strip[i - 1].second > low && low <= strip[i + 1].second)) continue;
                int first = i, last = i;
                while (first > std::max(0, i - kRunUpReach)) {
                    if (strip[first].first - strip[first - 1].first != 1 ||
                        std::abs(strip[first].second - strip[first - 1].second) > kMostRise) break;
                    --first;
                }
                while (last < std::min(n - 1, i + kRunUpReach)) {
                    if (strip[last + 1].first - strip[last].first != 1 ||
                        std::abs(strip[last].second - strip[last + 1].second) > kMostRise) break;
                    ++last;
                }
                if (first == i || last == i) continue;
                int a_idx = first;
                for (int k = first + 1; k < i; ++k) if (strip[k].second > strip[a_idx].second) a_idx = k;
                int b_idx = i + 1;
                for (int k = i + 2; k <= last; ++k) if (strip[k].second > strip[b_idx].second) b_idx = k;
                const double ha = strip[a_idx].second, hb = strip[b_idx].second;
                if (std::min(ha, hb) - low <= kRunUpDrop || std::abs(ha - hb) >= kRunUpRise) continue;
                const int32_t a_c = strip[a_idx].first, b_c = strip[b_idx].first;
                if (clearance > 0) {
                    bool room = true;
                    for (int32_t along = a_c + 1; along < b_c && room; ++along) {
                        const auto chs = (axis == 0) ? ground.layers_at(along, across)
                                                     : ground.layers_at(across, along);
                        if (chs.empty()) { room = false; break; }
                        const double h = chs[0];
                        for (int sh : {-clearance, clearance}) {
                            const auto shs = (axis == 0) ? ground.layers_at(along, across + sh)
                                                         : ground.layers_at(across + sh, along);
                            bool ok_side = false;
                            for (double y : shs) if (std::abs(h - y) < kRunUpLevel) { ok_side = true; break; }
                            if (!ok_side) { room = false; break; }
                        }
                    }
                    if (!room) continue;
                }
                const Node na = (axis == 0) ? Node{a_c, across, 0} : Node{across, a_c, 0};
                const Node nb = (axis == 0) ? Node{b_c, across, 0} : Node{across, b_c, 0};
                auto ida = find_nid(na), idb = find_nid(nb);
                if (ida && idb) {
                    runs.push_back(RunEdge{*ida, *idb, static_cast<double>(b_c - a_c) * kCellSize});
                }
            }
        }
    }
    if (runs.empty()) return std::nullopt;

    Ways nw = *this;
    nw.invalidate_caches();
    nw.momentum = true;
    const uint32_t run_k = nw.intern_kind(StepKind::simple(StepTag::Momentum));
    const uint32_t steep_k = nw.intern_kind(StepKind::simple(StepTag::SteepRoll));
    const uint32_t beam_k = nw.intern_kind(StepKind::simple(StepTag::RollBeam));

    for (uint32_t nid = 0; nid < nw.num_nodes(); ++nid) {
        if (nw.width_kind[nid] == beam_k) {
            nw.back[nid].clear();
            continue;
        }
        const double h = nw.places[nid].y;
        std::vector<BackEdge> rebuilt;
        rebuilt.reserve(nw.back[nid].size());
        for (auto e : nw.back[nid]) {
            if (nw.width_kind[e.prior_nid] == beam_k) continue;
            if (nw.kinds[e.kind_id].tag == StepTag::Grade) {
                StepKind inner;
                inner.tag = nw.kinds[e.kind_id].inner_tag;
                inner.val1 = nw.kinds[e.kind_id].val2;
                inner.detail = nw.kinds[e.kind_id].detail;
                e.kind_id = nw.intern_kind(inner);
            }
            const auto t = nw.kinds[e.kind_id].tag;
            if ((t == StepTag::RollOpen || t == StepTag::RollEdge ||
                 t == StepTag::RollNarrow || t == StepTag::RollBeam) &&
                h - nw.places[e.prior_nid].y > kStoneGrade) {
                e.kind_id = steep_k;
            }
            rebuilt.push_back(e);
        }
        nw.back[nid] = std::move(rebuilt);
    }
    for (const auto& r : runs) {
        nw.back[r.b].push_back(BackEdge{r.a, static_cast<float>(r.len), run_k});
        nw.back[r.a].push_back(BackEdge{r.b, static_cast<float>(r.len), run_k});
    }
    return nw;
}

Ways Ways::supported_routes(const std::optional<std::string>& avoid, bool allow_steps) const {
    Ways nw = *this;
    nw.invalidate_caches();
    if (avoid) nw.omitted.insert(*avoid);

    auto is_excluded = [&](uint32_t kid) noexcept {
        StepTag t = nw.kinds[kid].tag;
        if (t == StepTag::Grade) t = nw.kinds[kid].inner_tag;
        if (t == StepTag::Flight || t == StepTag::BlockedLaunch) return true;
        if (!allow_steps && (t == StepTag::Ride || t == StepTag::Climb || t == StepTag::Fall)) return true;
        return false;
    };

    std::vector<uint8_t> blocked(nw.num_nodes(), 0);
    if (avoid) {
        for (const auto& [nid, pname] : nw.in_way) if (pname == *avoid) blocked[nid] = 1;
        for (const auto& [nid, pname] : nw.on_top) if (pname == *avoid) blocked[nid] = 1;
    }

    for (uint32_t nid = 0; nid < nw.num_nodes(); ++nid) {
        if (blocked[nid]) {
            nw.back[nid].clear();
            continue;
        }
        auto& edges = nw.back[nid];
        edges.erase(
            std::remove_if(edges.begin(), edges.end(), [&](const BackEdge& e) {
                return blocked[e.prior_nid] || is_excluded(e.kind_id);
            }),
            edges.end());
    }
    nw.flights.clear();
    return nw;
}

RollingGraphData Ways::rolling_graph_arrays() const {
    RollingGraphData rg;
    const uint32_t v_count = static_cast<uint32_t>(num_nodes());
    rg.nodes = id_to_node;
    rg.places = places;
    rg.switch_bidx = switch_bidx;

    std::array<std::vector<uint8_t>, 3> kind_ok;
    for (int bidx = 0; bidx < 3; ++bidx) {
        kind_ok[bidx].resize(kinds.size(), 0);
        const double limit = kGradeLimitsLex[static_cast<std::size_t>(bidx)];
        const std::string_view bname = kBallsLex[static_cast<std::size_t>(bidx)];
        for (std::size_t k = 0; k < kinds.size(); ++k) {
            const auto& sk = kinds[k];
            StepTag inner = sk.tag;
            if (sk.tag == StepTag::Grade) {
                if (sk.val1 > limit) continue;
                inner = sk.inner_tag;
            }
            if (inner == StepTag::RollOpen || inner == StepTag::RollEdge ||
                inner == StepTag::RollNarrow || inner == StepTag::RollBeam ||
                inner == StepTag::Climb || inner == StepTag::Fall) {
                kind_ok[bidx][k] = 1;
            } else if ((inner == StepTag::Ride || inner == StepTag::Push) && !sk.detail.empty()) {
                const std::string_view act = (inner == StepTag::Ride) ? "ride" : "push";
                if (btk::game::mechanism_step_penalty(act, sk.detail, bname) < 500.0) {
                    kind_ok[bidx][k] = 1;
                }
            }
        }
    }

    // Build forward CSR directly per ball
    std::array<std::vector<uint32_t>, 3> deg;
    for (int b = 0; b < 3; ++b) deg[b].assign(v_count, 0);

    for (uint32_t nid = 0; nid < v_count; ++nid) {
        const int nsw = switch_bidx[nid];
        for (const auto& e : back[nid]) {
            if (dead[e.prior_nid]) continue;
            const int psw = switch_bidx[e.prior_nid];
            if (nsw >= 0) {
                if ((psw < 0 || psw == nsw) && kind_ok[nsw][e.kind_id]) ++deg[nsw][e.prior_nid];
            } else if (psw >= 0) {
                if (kind_ok[psw][e.kind_id]) ++deg[psw][e.prior_nid];
            } else {
                for (int b = 0; b < 3; ++b) if (kind_ok[b][e.kind_id]) ++deg[b][e.prior_nid];
            }
        }
    }

    std::array<std::vector<uint32_t>, 3> cursor;
    for (int b = 0; b < 3; ++b) {
        auto& csr = rg.fwd_csr_by_bidx[b];
        csr.num_nodes = v_count;
        csr.indptr.assign(v_count + 1, 0);
        for (uint32_t u = 0; u < v_count; ++u) csr.indptr[u + 1] = csr.indptr[u] + deg[b][u];
        csr.indices.resize(csr.indptr[v_count]);
        cursor[b] = csr.indptr;
    }

    for (uint32_t nid = 0; nid < v_count; ++nid) {
        const int nsw = switch_bidx[nid];
        for (const auto& e : back[nid]) {
            if (dead[e.prior_nid]) continue;
            const int psw = switch_bidx[e.prior_nid];
            if (nsw >= 0) {
                if ((psw < 0 || psw == nsw) && kind_ok[nsw][e.kind_id]) {
                    rg.fwd_csr_by_bidx[nsw].indices[cursor[nsw][e.prior_nid]++] = nid;
                }
            } else if (psw >= 0) {
                if (kind_ok[psw][e.kind_id]) {
                    rg.fwd_csr_by_bidx[psw].indices[cursor[psw][e.prior_nid]++] = nid;
                }
            } else {
                for (int b = 0; b < 3; ++b) {
                    if (kind_ok[b][e.kind_id]) {
                        rg.fwd_csr_by_bidx[b].indices[cursor[b][e.prior_nid]++] = nid;
                    }
                }
            }
        }
    }
    return rg;
}

std::optional<ForwardTree> Ways::forward_tree(
    btk::core::Vec3d at, std::string_view ball, double flight_doubt) const {
    const int bidx = ball_to_lex(ball);
    if (bidx < 0) return std::nullopt;
    const btk::core::Vec3d pos{at.x, at.y - kBallUp, at.z};
    const auto n3 = nearest_node(ground, pos, 3);
    if (!n3.has_value() || nearest_node(ground, pos, 5) != n3) return std::nullopt;
    const auto nid = find_nid(*n3);
    if (!nid.has_value()) return std::nullopt;

    const auto& scsr = ensure_state_csr();
    const auto tr = transpose_csr_preserving_parallel(scsr.graph);

    std::array<std::vector<double>, 3> price_by_bidx;
    for (int b = 0; b < 3; ++b) {
        price_by_bidx[b].resize(kinds.size());
        const std::string_view bname = kBallsLex[static_cast<std::size_t>(b)];
        const double glim = kGradeLimitsLex[static_cast<std::size_t>(b)];
        for (std::size_t k = 0; k < kinds.size(); ++k) {
            const auto& sk = kinds[k];
            if (!sk.flight_allowed(b)) {
                price_by_bidx[b][k] = std::numeric_limits<double>::infinity();
                continue;
            }
            double p = 0.0;
            if (sk.tag == StepTag::BlockedLaunch && b != kBallStone) p += kBlockedLaunchCost;
            if (sk.tag == StepTag::BlockedLift) p += kBlockedLaunchCost;
            if ((sk.tag == StepTag::Ride || sk.tag == StepTag::Push) && !sk.detail.empty()) {
                p += btk::game::mechanism_step_penalty(sk.head_name(), sk.detail, bname);
            }
            if (sk.tag == StepTag::Grade && sk.val1 > glim) p += kGradeCost;
            if (momentum && b == kBallStone && (sk.tag == StepTag::Climb || sk.tag == StepTag::SteepRoll)) {
                p += kStoneClimbCost;
            }
            if (sk.tag == StepTag::Flight) {
                const double d = sk.flight_doubt(b, flight_doubt);
                if (d > 0.0) p += std::min(kBookDearest, kBookTryCost * d / kBookTrust);
            }
            price_by_bidx[b][k] = p;
        }
    }

    std::vector<double> fwd_w(tr.edge_order.size());
    for (std::size_t i = 0; i < tr.edge_order.size(); ++i) {
        const uint32_t orig_e = tr.edge_order[i];
        const int b = scsr.edge_before[orig_e];
        fwd_w[i] = scsr.base_len[orig_e] + price_by_bidx[b][scsr.edge_kind[orig_e]];
    }

    const uint32_t origin_sidx = (*nid) * 3 + static_cast<uint32_t>(bidx);
    DijkstraWorkspace ws;
    ws.run(tr.graph, fwd_w, {&origin_sidx, 1});

    const std::size_t sz = tr.graph.num_nodes;
    std::vector<double> dist(sz);
    std::vector<int32_t> pred(sz);
    for (std::size_t s = 0; s < sz; ++s) {
        dist[s] = ws.dist(static_cast<uint32_t>(s));
        pred[s] = ws.pred(static_cast<uint32_t>(s));
    }
    return ForwardTree(this, origin_sidx, std::move(dist), std::move(pred), std::move(price_by_bidx));
}

} // namespace btk::autoplay
