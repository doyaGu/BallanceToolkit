#include "btk/autoplay/guide.hpp"
#include "btk/game/catalog.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>

namespace btk::autoplay {
namespace {

inline uint64_t pack_edge_u64(uint32_t u, uint32_t v) noexcept {
    return (static_cast<uint64_t>(u) << 32) | static_cast<uint64_t>(v);
}

inline uint64_t pack_edge_ball_u64(uint32_t u, uint32_t v, int bidx) noexcept {
    return (static_cast<uint64_t>(bidx & 3) << 60) |
           (static_cast<uint64_t>(u & 0x3FFFFFFFu) << 30) |
           static_cast<uint64_t>(v & 0x3FFFFFFFu);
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

int8_t flight_trafo_ball(
    const std::vector<TrafoEntry>& trafos,
    double x0, double y0, double z0,
    double x1, double y1, double z1,
    double arc_lift,
    int8_t land_switch) noexcept {
    if (trafos.empty()) return -1;
    const double r = kTrafoReach;
    const double r_sq = r * r;
    const double x_lo = std::min(x0, x1) - r, x_hi = std::max(x0, x1) + r;
    const double z_lo = std::min(z0, z1) - r, z_hi = std::max(z0, z1) + r;
    const double xm = 0.5 * (x0 + x1), zm = 0.5 * (z0 + z1);
    const double c0y = y0 + kBallUp, c1y = y1 + kBallUp;
    const double cmy = 0.75 * y0 + 0.25 * y1 + 0.25 * arc_lift + kBallUp;
    const double y_lo = std::min({c0y, cmy, c1y}) - r;
    const double y_hi = std::max({c0y, cmy, c1y}) + r;

    double last_t = -1.0;
    int8_t last_bidx = -1;
    for (const auto& tr : trafos) {
        if (tr.x < x_lo || tr.x > x_hi || tr.z < z_lo || tr.z > z_hi ||
            tr.y < y_lo || tr.y > y_hi) continue;
        const double t2 = seg_sphere_param(xm, cmy, zm, x1, c1y, z1, tr.x, tr.y, tr.z, r_sq);
        if (t2 >= 0.0 && 1.0 + t2 > last_t) {
            last_t = 1.0 + t2;
            last_bidx = tr.bidx;
            continue;
        }
        const double t1 = seg_sphere_param(x0, c0y, z0, xm, cmy, zm, tr.x, tr.y, tr.z, r_sq);
        if (t1 >= 0.0 && t1 > last_t) {
            last_t = t1;
            last_bidx = tr.bidx;
        }
    }
    if (last_bidx < 0 || last_bidx == land_switch) return -1;
    return last_bidx;
}

/// Fast exact nearest pair between two 3D node sets using sorted-X window pruning.
struct NearestPair {
    uint32_t u = UINT32_MAX;
    uint32_t v = UINT32_MAX;
    double dist = std::numeric_limits<double>::infinity();
};

NearestPair find_nearest_pair(
    const std::vector<uint32_t>& a_nids,
    const std::vector<uint32_t>& b_nids,
    const std::vector<btk::core::Vec3d>& places,
    double cap_dist) {
    NearestPair best;
    best.dist = cap_dist;
    if (a_nids.empty() || b_nids.empty()) return best;

    struct PtIdx { double x, y, z; uint32_t nid; };
    std::vector<PtIdx> bs;
    bs.reserve(b_nids.size());
    for (uint32_t nid : b_nids) {
        const auto& p = places[nid];
        bs.push_back(PtIdx{p.x, p.y, p.z, nid});
    }
    std::sort(bs.begin(), bs.end(), [](const PtIdx& a, const PtIdx& b) { return a.x < b.x; });

    double best_d2 = std::isfinite(best.dist) ? best.dist * best.dist : std::numeric_limits<double>::infinity();

    for (uint32_t u : a_nids) {
        const auto& pu = places[u];
        const double cur_d = std::isfinite(best_d2) ? std::sqrt(best_d2) : std::numeric_limits<double>::infinity();
        const double x_lo = pu.x - cur_d;
        auto it = std::isfinite(x_lo)
            ? std::lower_bound(bs.begin(), bs.end(), x_lo,
                [](const PtIdx& pt, double val) { return pt.x < val; })
            : bs.begin();
        for (; it != bs.end(); ++it) {
            const double dx = it->x - pu.x;
            if (dx * dx >= best_d2) break;
            const double dy = it->y - pu.y;
            const double dz = it->z - pu.z;
            const double d2 = dx * dx + dy * dy + dz * dz;
            if (d2 < best_d2) {
                best_d2 = d2;
                best.u = u;
                best.v = it->nid;
                best.dist = std::sqrt(d2);
            }
        }
    }
    return best;
}

} // namespace

Guide::Guide(
    std::shared_ptr<Ways> ways,
    btk::core::Vec3d goal,
    std::shared_ptr<Book> book,
    double flight_doubt,
    std::optional<int> goal_ball,
    std::optional<std::set<int>> goal_balls)
    : ways_(std::move(ways)),
      book_(book ? std::move(book) : std::make_shared<Book>()),
      goal_(goal),
      flight_doubt_(flight_doubt),
      goal_ball_(goal_ball),
      goal_balls_(std::move(goal_balls)) {
    goal_node_ = nearest_node(ways_->ground, goal_, 30);
    if (goal_node_) {
        goal_nid_ = ways_->find_nid(*goal_node_);
    }
}

std::optional<Node> Guide::node_near(btk::core::Vec3d at, int reach) const noexcept {
    return nearest_node(ways_->ground, {at.x, at.y - kBallUp, at.z}, reach);
}

void Guide::settle() {
    stale_ = false;
    settled = tries;
    const std::size_t v_count = ways_->num_nodes();
    const std::size_t size = v_count * 3;

    if (!goal_nid_.has_value() || size == 0) {
        dist_.assign(size, std::numeric_limits<double>::infinity());
        prev_.assign(size, -1);
        settled_limit_ = std::numeric_limits<double>::infinity();
        settled_book_ver_ = book_->version();
        return;
    }

    // Build per-(ball, kind) price table
    const std::size_t n_kinds = ways_->kinds.size();
    for (int b = 0; b < 3; ++b) {
        settled_price_[b].resize(n_kinds);
        const std::string_view bname = kBallsLex[static_cast<std::size_t>(b)];
        const double glim = kGradeLimitsLex[static_cast<std::size_t>(b)];
        for (std::size_t k = 0; k < n_kinds; ++k) {
            const auto& sk = ways_->kinds[k];
            if (!sk.flight_allowed(b)) {
                settled_price_[b][k] = std::numeric_limits<double>::infinity();
                continue;
            }
            double p = 0.0;
            if (sk.tag == StepTag::BlockedLaunch && b != kBallStone) p += kBlockedLaunchCost;
            if (sk.tag == StepTag::BlockedLift) p += kBlockedLaunchCost;
            if ((sk.tag == StepTag::Ride || sk.tag == StepTag::Push) && !sk.detail.empty()) {
                p += btk::game::mechanism_step_penalty(sk.head_name(), sk.detail, bname);
            }
            if (sk.tag == StepTag::Grade && sk.val1 > glim) p += kGradeCost;
            if (ways_->momentum && b == kBallStone &&
                (sk.tag == StepTag::Climb || sk.tag == StepTag::SteepRoll)) {
                p += kStoneClimbCost;
            }
            const double doubt = (sk.tag == StepTag::Flight) ? sk.flight_doubt(b, flight_doubt_) : 0.0;
            p += book_->price(bname, sk.book_key(), doubt);
            if (book_->ground_bias) {
                const StepTag base = (sk.tag == StepTag::Grade) ? sk.inner_tag : sk.tag;
                if (base == StepTag::Flight && sk.val2 <= 2.0) {
                    p += 120.0;
                } else if (base == StepTag::RollBeam || base == StepTag::RollNarrow) {
                    p += 10.0;
                }
            }
            settled_price_[b][k] = p;
        }
    }

    // Assemble goal source states
    std::vector<uint32_t> goal_sidxs;
    const int goal_sw = ways_->switch_bidx[*goal_nid_];
    for (int b = 0; b < 3; ++b) {
        if ((goal_ball_.has_value() && *goal_ball_ != b) ||
            (goal_balls_.has_value() && !goal_balls_->count(b)) ||
            (goal_sw >= 0 && goal_sw != b)) {
            continue;
        }
        goal_sidxs.push_back((*goal_nid_) * 3 + static_cast<uint32_t>(b));
    }
    if (goal_sidxs.empty()) {
        dist_.assign(size, std::numeric_limits<double>::infinity());
        prev_.assign(size, -1);
        settled_limit_ = std::numeric_limits<double>::infinity();
        settled_book_ver_ = book_->version();
        return;
    }

    const StateCsr& base_csr = ways_->ensure_state_csr();

    // Build hard spot penalties table
    bool has_hard = false;
    std::vector<double> hard_flat;
    if (places_ && !places_->empty()) {
        hard_flat.assign((base_csr.spot_to_id.size() + 1) * 3, 0.0);
        for (const auto& [key, wl] : *places_) {
            if (wl.second <= 0) continue;
            if (const auto* sid = base_csr.spot_to_id.find(key.first.pack())) {
                const double pen = std::min(
                    kPlaceDearest,
                    kPlaceCost * static_cast<double>(wl.second) / (static_cast<double>(wl.first) + kPlaceTrust));
                hard_flat[static_cast<std::size_t>(*sid) * 3 + static_cast<std::size_t>(key.second)] = pen;
                has_hard = true;
            }
        }
    }

    // Splice unknown edges if present, else reuse base_csr directly (zero copy!)
    CsrStructure combined_graph;
    std::vector<double> weights;
    const CsrStructure* run_graph = &base_csr.graph;

    if (unknown_.empty()) {
        const std::size_t ne = base_csr.base_len.size();
        weights.resize(ne);
        for (std::size_t e = 0; e < ne; ++e) {
            const int b = base_csr.edge_before[e];
            double w = base_csr.base_len[e] + settled_price_[b][base_csr.edge_kind[e]];
            if (has_hard) w += hard_flat[base_csr.edge_spot_b[e]];
            weights[e] = w;
        }
        if (!extra_.empty()) {
            for (const auto& [ek, pen] : extra_) {
                if (pen == 0.0) continue;
                const uint32_t pid = std::get<0>(ek);
                const uint32_t nid = std::get<1>(ek);
                const int before = std::get<2>(ek);
                const int sw = ways_->switch_bidx[nid];
                const uint32_t sidx = nid * 3 + static_cast<uint32_t>(sw >= 0 ? sw : before);
                const uint32_t psidx = pid * 3 + static_cast<uint32_t>(before);
                for (uint32_t e = base_csr.graph.indptr[sidx]; e < base_csr.graph.indptr[sidx + 1]; ++e) {
                    if (base_csr.graph.indices[e] == psidx) weights[e] += pen;
                }
            }
        }
    } else {
        // Build combined CSR with base edges + unknown edges
        struct ExtraStateEdge { uint32_t to; double w; };
        std::unordered_map<uint32_t, std::vector<ExtraStateEdge>> added;
        for (const auto& [nid, edges] : unknown_) {
            const int sw = ways_->switch_bidx[nid];
            const double node_sw_cost = (sw >= 0 && ways_->trap_switch[nid]) ? kTrapTrafoCost : kSwitchCost;
            const auto& into_spot = ways_->spots[nid];
            uint32_t into_id = 0;
            if (const auto* sid = base_csr.spot_to_id.find(into_spot.pack())) {
                into_id = *sid;
            }
            for (int bidx = 0; bidx < 3; ++bidx) {
                if (sw >= 0 && sw != bidx) continue;
                const uint32_t sidx = nid * 3 + static_cast<uint32_t>(bidx);
                const int n_came = (sw >= 0) ? 3 : 1;
                for (int ci = 0; ci < n_came; ++ci) {
                    const int before = (sw >= 0) ? kCameAll[ci] : bidx;
                    const double switched = (before != bidx) ? node_sw_cost : 0.0;
                    const uint32_t sb_val = into_id ? (into_id * 3 + static_cast<uint32_t>(before)) : 0u;
                    for (const auto& e : edges) {
                        if (ways_->dead[e.prior_nid]) continue;
                        const int psw = ways_->switch_bidx[e.prior_nid];
                        if (psw >= 0 && psw != before) continue;
                        double w = static_cast<double>(e.length) + switched +
                                   settled_price_[before][e.kind_id];
                        if (has_hard && ways_->spots[e.prior_nid] != into_spot) {
                            w += hard_flat[sb_val];
                        }
                        if (!extra_.empty()) {
                            if (auto eit = extra_.find({e.prior_nid, nid, before}); eit != extra_.end()) {
                                w += eit->second;
                            }
                        }
                        added[sidx].push_back(ExtraStateEdge{
                            e.prior_nid * 3 + static_cast<uint32_t>(before), w});
                    }
                }
            }
        }

        combined_graph.num_nodes = static_cast<uint32_t>(size);
        combined_graph.indptr.assign(size + 1, 0);
        for (std::size_t s = 0; s < size; ++s) {
            uint32_t cnt = base_csr.graph.indptr[s + 1] - base_csr.graph.indptr[s];
            if (auto ait = added.find(static_cast<uint32_t>(s)); ait != added.end()) {
                cnt += static_cast<uint32_t>(ait->second.size());
            }
            combined_graph.indptr[s + 1] = combined_graph.indptr[s] + cnt;
        }
        const uint32_t total = combined_graph.indptr[size];
        combined_graph.indices.resize(total);
        weights.resize(total);
        for (std::size_t s = 0; s < size; ++s) {
            uint32_t dst = combined_graph.indptr[s];
            for (uint32_t e = base_csr.graph.indptr[s]; e < base_csr.graph.indptr[s + 1]; ++e) {
                const int b = base_csr.edge_before[e];
                double w = base_csr.base_len[e] + settled_price_[b][base_csr.edge_kind[e]];
                if (has_hard) w += hard_flat[base_csr.edge_spot_b[e]];
                combined_graph.indices[dst] = base_csr.graph.indices[e];
                weights[dst] = w;
                ++dst;
            }
            if (auto ait = added.find(static_cast<uint32_t>(s)); ait != added.end()) {
                for (const auto& ae : ait->second) {
                    combined_graph.indices[dst] = ae.to;
                    weights[dst] = ae.w;
                    ++dst;
                }
            }
        }
        if (!extra_.empty()) {
            for (const auto& [ek, pen] : extra_) {
                if (pen == 0.0) continue;
                const uint32_t pid = std::get<0>(ek);
                const uint32_t nid = std::get<1>(ek);
                const int before = std::get<2>(ek);
                const int sw = ways_->switch_bidx[nid];
                const uint32_t sidx = nid * 3 + static_cast<uint32_t>(sw >= 0 ? sw : before);
                const uint32_t psidx = pid * 3 + static_cast<uint32_t>(before);
                for (uint32_t e = base_csr.graph.indptr[sidx]; e < base_csr.graph.indptr[sidx + 1]; ++e) {
                    const uint32_t pos = combined_graph.indptr[sidx] + (e - base_csr.graph.indptr[sidx]);
                    if (combined_graph.indices[pos] == psidx) weights[pos] += pen;
                }
            }
        }
        run_graph = &combined_graph;
    }

    int64_t origin_sidx = -1;
    if (origin_.has_value()) {
        origin_sidx = static_cast<int64_t>(origin_->first) * 3 + origin_->second;
    }
    double use_limit = std::numeric_limits<double>::infinity();
    if (origin_sidx >= 0 && std::isfinite(last_origin_cost_)) {
        use_limit = std::max(
            last_origin_cost_ * kWideMult + kWideAdd,
            last_origin_cost_ * 1.45 + 220.0);
    }

    ws_.run(*run_graph, weights, goal_sidxs, use_limit);
    if (origin_sidx >= 0) {
        double new_c0 = ws_.dist(static_cast<uint32_t>(origin_sidx));
        if (std::isfinite(use_limit) &&
            (!std::isfinite(new_c0) || new_c0 * kWideMult + kWideAdd > use_limit)) {
            ws_.run(*run_graph, weights, goal_sidxs, std::numeric_limits<double>::infinity());
            new_c0 = ws_.dist(static_cast<uint32_t>(origin_sidx));
            use_limit = std::numeric_limits<double>::infinity();
        }
        last_origin_cost_ = new_c0;
    }

    dist_.resize(size);
    prev_.resize(size);
    for (std::size_t s = 0; s < size; ++s) {
        dist_[s] = ws_.dist(static_cast<uint32_t>(s));
        prev_[s] = ws_.pred(static_cast<uint32_t>(s));
    }
    settled_limit_ = use_limit;
    settled_book_ver_ = book_->version();
}

void Guide::start_from(btk::core::Vec3d at, std::string_view ball) {
    const int bidx = ball_to_lex(ball);
    auto node = node_near(at, 5);
    if (node.has_value() && bidx >= 0) {
        if (auto nid = ways_->find_nid(*node)) {
            origin_ = std::make_pair(*nid, bidx);
        } else {
            origin_ = std::nullopt;
        }
    } else {
        origin_ = std::nullopt;
    }
    tries = settled = 0;
    if (!stale_ && !std::isfinite(settled_limit_) &&
        settled_book_ver_ == book_->version() && extra_.empty() && (!places_ || places_->empty())) {
        double c0 = std::numeric_limits<double>::infinity();
        if (origin_.has_value()) {
            c0 = dist_[origin_->first * 3 + static_cast<std::size_t>(origin_->second)];
        }
        last_origin_cost_ = c0;
        if (std::isfinite(c0)) return;
        join(true);
        return;
    }
    last_origin_cost_ = std::numeric_limits<double>::infinity();
    stale_ = true;
    join(false);
}

void Guide::join(bool already_settled) {
    if (!origin_.has_value() || !goal_nid_.has_value()) return;
    if (!already_settled) settle();
    const uint32_t origin_nid = origin_->first;
    const int origin_bidx = origin_->second;
    const uint32_t origin_sidx = origin_nid * 3 + static_cast<uint32_t>(origin_bidx);
    if (origin_sidx < dist_.size() && std::isfinite(dist_[origin_sidx])) return;

    const uint32_t v_count = static_cast<uint32_t>(ways_->num_nodes());
    const std::size_t size = static_cast<std::size_t>(v_count) * 3;
    const auto& fwd_adj = ways_->ensure_fwd_adj();

    std::array<std::vector<uint8_t>, 3> allowed_kind;
    for (int b = 0; b < 3; ++b) {
        allowed_kind[b].resize(ways_->kinds.size());
        for (std::size_t k = 0; k < ways_->kinds.size(); ++k) {
            allowed_kind[b][k] = ways_->kinds[k].flight_allowed(b) ? 1u : 0u;
        }
    }

    std::unordered_map<uint32_t, std::vector<std::pair<uint32_t, uint32_t>>> extra_fwd;
    std::unordered_map<uint32_t, std::vector<std::pair<uint32_t, uint32_t>>> extra_back;
    for (const auto& [vnid, edges] : unknown_) {
        for (const auto& e : edges) {
            if (!ways_->dead[e.prior_nid]) {
                extra_fwd[e.prior_nid].emplace_back(vnid, e.kind_id);
                extra_back[vnid].emplace_back(e.prior_nid, e.kind_id);
            }
        }
    }

    std::vector<uint8_t> goal_reach(size, 0);
    std::array<std::vector<uint32_t>, 3> goal_rim;
    for (uint32_t nid = 0; nid < v_count; ++nid) {
        for (int b = 0; b < 3; ++b) {
            const uint32_t s = nid * 3 + static_cast<uint32_t>(b);
            if (std::isfinite(dist_[s])) {
                goal_reach[s] = 1;
                if (ways_->is_rim[nid]) goal_rim[b].push_back(nid);
            }
        }
    }

    std::vector<uint8_t> near_reach(size, 0);
    std::array<std::vector<uint32_t>, 3> near_rim;
    std::deque<uint32_t> fq;
    near_reach[origin_sidx] = 1;
    if (ways_->is_rim[origin_nid]) near_rim[origin_bidx].push_back(origin_nid);
    fq.push_back(origin_sidx);

    auto drain_forward = [&]() {
        while (!fq.empty()) {
            const uint32_t sidx = fq.front();
            fq.pop_front();
            const uint32_t nid = sidx / 3;
            const int bidx = static_cast<int>(sidx % 3);
            const auto& ak = allowed_kind[bidx];
            for (const auto& fe : fwd_adj[nid]) {
                if (fe.is_lift && bidx != kBallPaper) continue;
                if (!ak[fe.kind_id]) continue;
                const int sw = ways_->switch_bidx[fe.target_nid];
                const int nb = (sw >= 0) ? sw : bidx;
                const uint32_t ts = fe.target_nid * 3 + static_cast<uint32_t>(nb);
                if (!near_reach[ts]) {
                    near_reach[ts] = 1;
                    if (ways_->is_rim[fe.target_nid]) near_rim[nb].push_back(fe.target_nid);
                    fq.push_back(ts);
                }
            }
            if (auto eit = extra_fwd.find(nid); eit != extra_fwd.end()) {
                for (const auto& [tnid, kind] : eit->second) {
                    if (!ak[kind]) continue;
                    const int sw = ways_->switch_bidx[tnid];
                    const int nb = (sw >= 0) ? sw : bidx;
                    const uint32_t ts = tnid * 3 + static_cast<uint32_t>(nb);
                    if (!near_reach[ts]) {
                        near_reach[ts] = 1;
                        if (ways_->is_rim[tnid]) near_rim[nb].push_back(tnid);
                        fq.push_back(ts);
                    }
                }
            }
        }
    };

    std::deque<uint32_t> bq;
    auto drain_backward = [&]() {
        while (!bq.empty()) {
            const uint32_t sidx = bq.front();
            bq.pop_front();
            const uint32_t nid = sidx / 3;
            const int bidx = static_cast<int>(sidx % 3);
            const int sw = ways_->switch_bidx[nid];
            if (sw >= 0 && sw != bidx) continue;
            const int n_came = (sw >= 0) ? 3 : 1;
            for (int ci = 0; ci < n_came; ++ci) {
                const int before = (sw >= 0) ? kCameAll[ci] : bidx;
                const auto& ak = allowed_kind[before];
                auto relax = [&](uint32_t pid, uint32_t kind) {
                    if (ways_->dead[pid]) return;
                    const int psw = ways_->switch_bidx[pid];
                    if ((psw >= 0 && psw != before) || !ak[kind]) return;
                    const uint32_t ps = pid * 3 + static_cast<uint32_t>(before);
                    if (!goal_reach[ps]) {
                        goal_reach[ps] = 1;
                        if (ways_->is_rim[pid]) goal_rim[before].push_back(pid);
                        bq.push_back(ps);
                    }
                };
                for (const auto& e : ways_->back[nid]) relax(e.prior_nid, e.kind_id);
                if (before == kBallPaper) {
                    for (const auto& e : ways_->lifts[nid]) relax(e.prior_nid, e.kind_id);
                }
                if (auto eit = extra_back.find(nid); eit != extra_back.end()) {
                    for (const auto& [pid, kind] : eit->second) relax(pid, kind);
                }
            }
        }
    };

    drain_forward();
    bool added_any = false;

    for (int brk = 0; brk < kMaxBreaks; ++brk) {
        if (goal_reach[origin_sidx]) break;
        double best_score = std::numeric_limits<double>::infinity();
        double best_dist = std::numeric_limits<double>::infinity();
        uint32_t best_u = UINT32_MAX, best_v = UINT32_MAX;

        for (int bidx : kCameAll) {
            std::vector<uint32_t> fallback_a;
            const std::vector<uint32_t>* a_ptr = &near_rim[bidx];
            if (a_ptr->empty()) {
                for (uint32_t nid = 0; nid < v_count; ++nid) {
                    if (near_reach[nid * 3 + static_cast<uint32_t>(bidx)]) fallback_a.push_back(nid);
                }
                a_ptr = &fallback_a;
            }
            const auto& b_nids = goal_rim[bidx];
            if (a_ptr->empty() || b_nids.empty()) continue;

            auto np = find_nearest_pair(*a_ptr, b_nids, ways_->places, best_score);
            if (np.u == UINT32_MAX || np.dist >= best_score) continue;

            double score = np.dist;
            if (!ways_->trafos.empty()) {
                const auto& pu = ways_->places[np.u];
                const auto& pv = ways_->places[np.v];
                const int8_t hit = flight_trafo_ball(
                    ways_->trafos, pu.x, pu.y, pu.z, pv.x, pv.y, pv.z, 0.0, ways_->switch_bidx[np.v]);
                if (hit >= 0 && hit != bidx) {
                    score = np.dist + kTrafoBreakPenalty;
                }
            }
            if (score < best_score) {
                best_score = score;
                best_dist = np.dist;
                best_u = np.u;
                best_v = np.v;
            }
        }
        if (best_u == UINT32_MAX) break;

        const auto& pu = ways_->places[best_u];
        const auto& pv = ways_->places[best_v];
        const double rise = std::max(0.0, pv.y - pu.y);
        double cost = kUnknownCost[0] + kUnknownCost[1] * best_dist + kUnknownCost[2] * rise;
        const uint32_t kind = ways_->unknown_kind(pu, pv);
        if (rise > kMostRise && ways_->kinds[kind].tag == StepTag::Unknown &&
            ways_->kinds[kind].detail == "P_Modul_30_Wippe") {
            cost += 600.0;
        }
        for (int b = 0; b < 3; ++b) {
            if (allowed_kind[b].size() <= kind) allowed_kind[b].resize(kind + 1, 1);
        }

        unknown_[best_v].push_back(BackEdge{best_u, static_cast<float>(cost), kind});
        ++unknown_edge_count_;
        extra_fwd[best_u].emplace_back(best_v, kind);
        extra_back[best_v].emplace_back(best_u, kind);
        added_any = true;

        // Propagate forward across best_u -> best_v
        const int sw_v = ways_->switch_bidx[best_v];
        for (int b = 0; b < 3; ++b) {
            if (near_reach[best_u * 3 + static_cast<uint32_t>(b)]) {
                const int nb = (sw_v >= 0) ? sw_v : b;
                const uint32_t ts = best_v * 3 + static_cast<uint32_t>(nb);
                if (!near_reach[ts]) {
                    near_reach[ts] = 1;
                    if (ways_->is_rim[best_v]) near_rim[nb].push_back(best_v);
                    fq.push_back(ts);
                }
            }
        }
        if (!fq.empty()) drain_forward();

        // Propagate backward across best_v -> best_u
        const int psw_u = ways_->switch_bidx[best_u];
        for (int b = 0; b < 3; ++b) {
            if (!goal_reach[best_v * 3 + static_cast<uint32_t>(b)]) continue;
            if (sw_v >= 0 && sw_v != b) continue;
            const int n_came = (sw_v >= 0) ? 3 : 1;
            for (int ci = 0; ci < n_came; ++ci) {
                const int before = (sw_v >= 0) ? kCameAll[ci] : b;
                if (psw_u >= 0 && psw_u != before) continue;
                const uint32_t us = best_u * 3 + static_cast<uint32_t>(before);
                if (!goal_reach[us]) {
                    goal_reach[us] = 1;
                    if (ways_->is_rim[best_u]) goal_rim[before].push_back(best_u);
                    bq.push_back(us);
                }
            }
        }
        if (!bq.empty()) drain_backward();
    }

    if (added_any) {
        settle();
    }
}

void Guide::ensure_geo_dist() {
    if (geo_unknown_count_ == unknown_edge_count_ && !geo_dist_.empty()) return;
    geo_unknown_count_ = unknown_edge_count_;
    const std::size_t v_count = ways_->num_nodes();
    geo_dist_.assign(v_count, std::numeric_limits<double>::infinity());
    geo_goal_gap_ = 0.0;
    if (!goal_nid_.has_value() || v_count == 0) return;

    CsrStructure csr;
    std::vector<double> w;
    ways_->ensure_geo_csr(csr, w);

    if (!unknown_.empty()) {
        // Append unknown edges to geo CSR
        CsrStructure merged;
        merged.num_nodes = csr.num_nodes;
        merged.indptr.assign(v_count + 1, 0);
        for (uint32_t nid = 0; nid < v_count; ++nid) {
            uint32_t cnt = csr.indptr[nid + 1] - csr.indptr[nid];
            if (auto uit = unknown_.find(nid); uit != unknown_.end()) {
                for (const auto& e : uit->second) if (!ways_->dead[e.prior_nid]) ++cnt;
            }
            merged.indptr[nid + 1] = merged.indptr[nid] + cnt;
        }
        merged.indices.resize(merged.indptr[v_count]);
        std::vector<double> mw(merged.indptr[v_count]);
        for (uint32_t nid = 0; nid < v_count; ++nid) {
            uint32_t pos = merged.indptr[nid];
            for (uint32_t e = csr.indptr[nid]; e < csr.indptr[nid + 1]; ++e) {
                merged.indices[pos] = csr.indices[e];
                mw[pos] = w[e];
                ++pos;
            }
            if (auto uit = unknown_.find(nid); uit != unknown_.end()) {
                const auto& pt = ways_->places[nid];
                for (const auto& e : uit->second) {
                    if (ways_->dead[e.prior_nid]) continue;
                    merged.indices[pos] = e.prior_nid;
                    mw[pos] = btk::core::v_dist(ways_->places[e.prior_nid], pt);
                    ++pos;
                }
            }
        }
        csr = std::move(merged);
        w = std::move(mw);
    }

    DijkstraWorkspace gws;
    const uint32_t gsrc = *goal_nid_;
    gws.run(csr, w, {&gsrc, 1});
    for (std::size_t i = 0; i < v_count; ++i) geo_dist_[i] = gws.dist(static_cast<uint32_t>(i));
    geo_goal_gap_ = btk::core::v_dist(ways_->places[*goal_nid_], goal_);
}

double Guide::min_distance(btk::core::Vec3d at) {
    const double euclid = btk::core::v_dist(at, goal_);
    if (!goal_nid_.has_value() || ways_->momentum || !ways_->blockers.empty()) return euclid;
    ensure_geo_dist();
    auto nd = node_near(at, 3);
    if (!nd) return euclid;
    auto nid = ways_->find_nid(*nd);
    if (!nid) return euclid;
    const double geo = geo_dist_[*nid];
    if (!std::isfinite(geo)) return euclid;
    const double start_gap = btk::core::v_dist({at.x, at.y - kBallUp, at.z}, ways_->places[*nid]);
    if (start_gap > 3.5) return euclid;
    const double bound = (geo - start_gap - geo_goal_gap_ - kGoalTriggerRadius) * kGeoDiscount;
    return std::max(bound, euclid);
}

Guide::FromResult Guide::resolve_from(btk::core::Vec3d at, int bidx) const {
    if (dist_.empty() || bidx < 0) return {};
    if (auto nd = node_near(at, 3)) {
        if (auto nid = ways_->find_nid(*nd)) {
            if (std::isfinite(dist_[(*nid) * 3 + static_cast<std::size_t>(bidx)])) {
                return FromResult{*nid, 0.0};
            }
        }
    }
    const int32_t ci0 = static_cast<int32_t>(std::floor(at.x / kCellSize));
    const int32_t cj0 = static_cast<int32_t>(std::floor(at.z / kCellSize));
    double best_total = std::numeric_limits<double>::infinity();
    double best_known = 0.0;
    std::optional<uint32_t> best_nid;

    for (int32_t di = -kOffGroundReach; di <= kOffGroundReach; ++di) {
        const int32_t ci = ci0 + di;
        const double cx = cell_centre(ci);
        for (int32_t dj = -kOffGroundReach; dj <= kOffGroundReach; ++dj) {
            const int32_t cj = cj0 + dj;
            const auto hs = ways_->ground.layers_at(ci, cj);
            if (hs.empty()) continue;
            const double cz = cell_centre(cj);
            for (std::size_t k = 0; k < hs.size(); ++k) {
                auto nid = ways_->find_nid(Node{ci, cj, static_cast<int32_t>(k)});
                if (!nid) continue;
                const double known = dist_[(*nid) * 3 + static_cast<std::size_t>(bidx)];
                if (!std::isfinite(known)) continue;
                const double dx = cx - at.x;
                const double dy = (hs[k] + kBallUp) - at.y;
                const double dz = cz - at.z;
                double off = kOffGroundScale * std::sqrt(dx * dx + dy * dy + dz * dz);
                if (dy > 0.5) off += 15.0 * (dy - 0.5);
                const double horiz = std::hypot(dx, dz);
                if (horiz > 3.5) off += 100.0 + 18.0 * (horiz - 3.5);
                const double total = known + off;
                if (total < best_total) {
                    best_total = total;
                    best_known = known;
                    best_nid = *nid;
                }
            }
        }
    }
    if (!best_nid) return {};
    return FromResult{best_nid, best_total - best_known};
}

double Guide::state_cost(uint32_t nid, int bidx) {
    if (stale_) settle();
    const std::size_t s = static_cast<std::size_t>(nid) * 3 + static_cast<std::size_t>(bidx);
    if (s >= dist_.size()) return std::numeric_limits<double>::infinity();
    return dist_[s];
}

double Guide::remaining(btk::core::Vec3d at, std::string_view ball) {
    if (stale_) settle();
    const int bidx = ball_to_lex(ball);
    if (bidx < 0) return kNowhere + btk::core::v_dist(at, goal_);
    const auto fr = resolve_from(at, bidx);
    if (fr.nid.has_value()) {
        return dist_[(*fr.nid) * 3 + static_cast<std::size_t>(bidx)] + fr.off;
    }
    return kNowhere + btk::core::v_dist(at, goal_);
}

uint32_t Guide::resolve_edge_kind(uint32_t sidx) const {
    const int32_t nxt = prev_[sidx];
    if (nxt < 0) return 0;
    const uint32_t prior_id = sidx / 3;
    const int before = static_cast<int>(sidx % 3);
    const uint32_t nid = static_cast<uint32_t>(nxt) / 3;
    const auto& dear = settled_price_[static_cast<std::size_t>(before)];
    double best_c = std::numeric_limits<double>::infinity();
    uint32_t best_k = 0;

    auto scan = [&](const std::vector<BackEdge>& edges) {
        for (const auto& e : edges) {
            if (e.prior_nid == prior_id) {
                const double c = static_cast<double>(e.length) + dear[e.kind_id];
                if (c < best_c) { best_c = c; best_k = e.kind_id; }
            }
        }
    };
    scan(ways_->back[nid]);
    if (before == kBallPaper) scan(ways_->lifts[nid]);
    if (auto uit = unknown_.find(nid); uit != unknown_.end()) scan(uit->second);
    return best_k;
}

Guide::TraceResult Guide::trace(btk::core::Vec3d at, int bidx, double cells) {
    TraceResult tr;
    if (stale_) settle();
    if (bidx < 0) return tr;
    const auto fr = resolve_from(at, bidx);
    if (!fr.nid.has_value()) return tr;

    uint32_t sidx = (*fr.nid) * 3 + static_cast<uint32_t>(bidx);
    tr.places.push_back(ways_->places[*fr.nid]);
    tr.cum.push_back(0.0);
    tr.spots.push_back(ways_->spots[*fr.nid]);
    if (cells <= 0.0) return tr;

    double gone = 0.0;
    uint32_t cur_nid = *fr.nid;
    int cur_b = bidx;
    std::size_t guard = 0;
    const std::size_t max_steps = dist_.size() + 1;

    while (gone < cells && guard < max_steps) {
        ++guard;
        const int32_t nxt = prev_[sidx];
        if (nxt < 0) break;
        const uint32_t nxt_sidx = static_cast<uint32_t>(nxt);
        const uint32_t nxt_nid = nxt_sidx / 3;
        const uint32_t kind = resolve_edge_kind(sidx);
        tr.steps.push_back(StepRecord{
            ways_->id_to_node[cur_nid],
            ways_->id_to_node[nxt_nid],
            static_cast<int8_t>(cur_b),
            kind,
        });
        const auto& npt = ways_->places[nxt_nid];
        gone += btk::core::v_dist(tr.places.back(), npt);
        tr.places.push_back(npt);
        tr.cum.push_back(gone);
        tr.spots.push_back(ways_->spots[nxt_nid]);
        sidx = nxt_sidx;
        cur_nid = nxt_nid;
        cur_b = static_cast<int>(nxt_sidx % 3);
    }
    return tr;
}

std::vector<btk::core::Vec3d> Guide::ahead(btk::core::Vec3d at, std::string_view ball, double cells) {
    const int bidx = ball_to_lex(ball);
    if (bidx < 0) return {};
    return trace(at, bidx, cells).places;
}

std::vector<StepRecord> Guide::steps(btk::core::Vec3d at, std::string_view ball, double cells) {
    const int bidx = ball_to_lex(ball);
    if (bidx < 0) return {};
    return trace(at, bidx, cells).steps;
}

TransitionCost Guide::break_count(btk::core::Vec3d at, std::string_view ball, bool exact) {
    if (stale_) settle();
    const int bidx = ball_to_lex(ball);
    if (bidx < 0) return {};

    if (exact) {
        auto sn = node_near(at, 3);
        if (!sn) return {};
        auto nid = ways_->find_nid(*sn);
        if (!nid) return {};
        const double rem = dist_[(*nid) * 3 + static_cast<std::size_t>(bidx)];
        if (!std::isfinite(rem) || rem >= kNowhere) return {};
        const auto& pt = ways_->places[*nid];
        auto tr = trace({pt.x, pt.y + kBallUp, pt.z}, bidx, std::numeric_limits<double>::infinity());
        int breaks = 0;
        for (const auto& st : tr.steps) {
            if (ways_->kinds[st.kind_id].tag == StepTag::Unknown) ++breaks;
        }
        return TransitionCost{breaks, rem};
    }

    const double rem = remaining(at, ball);
    if (rem >= kNowhere) return {};
    auto tr = trace(at, bidx, std::numeric_limits<double>::infinity());
    int breaks = 0;
    for (const auto& st : tr.steps) {
        if (ways_->kinds[st.kind_id].tag == StepTag::Unknown) ++breaks;
    }
    return TransitionCost{breaks, rem};
}

std::pair<double, StepKind> Guide::first_hard(btk::core::Vec3d at, std::string_view ball, double cells) {
    const int bidx = ball_to_lex(ball);
    if (bidx < 0) return {std::numeric_limits<double>::infinity(), StepKind::simple(StepTag::RollOpen)};
    auto tr = trace(at, bidx, cells);
    for (std::size_t i = 0; i < tr.steps.size(); ++i) {
        const auto& sk = ways_->kinds[tr.steps[i].kind_id];
        if (sk.tag != StepTag::RollOpen) {
            return {tr.cum[i], sk};
        }
    }
    return {std::numeric_limits<double>::infinity(), StepKind::simple(StepTag::RollOpen)};
}

StepKind Guide::ahead_kind(btk::core::Vec3d at, std::string_view ball, double cells) {
    return first_hard(at, ball, cells).second;
}

Guide::EdgeCondition Guide::condition(const StepRecord& step) const {
    EdgeCondition out;
    const auto& sk = ways_->kinds[step.kind_id];
    auto uid = ways_->find_nid(step.from);
    auto vid = ways_->find_nid(step.to);
    if (!uid || !vid) return out;
    const uint64_t ek = pack_edge_u64(*uid, *vid);

    if (sk.tag == StepTag::Lift || sk.tag == StepTag::BlockedLift) {
        if (auto it = ways_->lift_conditions.find(ek); it != ways_->lift_conditions.end()) {
            out.lift = it->second;
        }
        return out;
    }
    if (sk.tag == StepTag::Flight) {
        if (sk.only_ball >= 0) {
            const uint64_t bk = pack_edge_ball_u64(*uid, *vid, sk.only_ball);
            if (auto it = ways_->flight_conditions_ball.find(bk); it != ways_->flight_conditions_ball.end()) {
                out.flight = it->second;
                return out;
            }
        }
        const uint64_t bk_cur = pack_edge_ball_u64(*uid, *vid, step.bidx);
        if (auto it = ways_->flight_conditions_ball.find(bk_cur);
            it != ways_->flight_conditions_ball.end() && !ways_->flight_conditions.count(ek)) {
            out.flight = it->second;
            return out;
        }
        if (auto it = ways_->flight_conditions.find(ek); it != ways_->flight_conditions.end()) {
            out.flight = it->second;
            return out;
        }
        const auto& p0 = ways_->places[*uid];
        const auto& p1 = ways_->places[*vid];
        const double t = std::sqrt(2.0 * (std::max(p0.y - p1.y, 0.0) + kSag) / kGravity);
        out.flight = FlightCond{std::hypot(p1.x - p0.x, p1.z - p0.z) / t, 0.0};
    }
    return out;
}

void Guide::learn(
    btk::core::Vec3d at,
    std::string_view ball,
    double cells,
    btk::core::Vec3d ended,
    double failed) {
    const int bidx = ball_to_lex(ball);
    if (bidx < 0) return;
    auto tr = trace(at, bidx, cells);
    const std::size_t count = tr.steps.size();
    if (count == 0) return;

    double min_dy = std::numeric_limits<double>::infinity();
    for (std::size_t n = 0; n < count; ++n) {
        const double dy = std::abs(tr.places[n].y + kBallUp - ended.y);
        if (dy < min_dy) min_dy = dy;
    }
    const bool use_y = (min_dy <= 6.0);
    double best_score = std::numeric_limits<double>::infinity();
    std::size_t near = 0;
    for (std::size_t n = 0; n < count; ++n) {
        const auto& p = tr.places[n];
        double sc = std::hypot(p.x - ended.x, p.z - ended.z);
        if (use_y) sc += std::abs(p.y + kBallUp - ended.y) * 0.75;
        if (sc < best_score) { best_score = sc; near = n; }
    }
    if (failed > 0.0) {
        const std::size_t start_m = (near >= 2) ? (near - 2) : 0;
        for (std::size_t m = start_m; m < near; ++m) {
            const auto& u = tr.places[m];
            const auto& v = tr.places[m + 1];
            if (btk::core::v_dist(u, v) > 2.5 && ended.y < v.y - 1.5) {
                near = m;
                break;
            }
        }
    }

    const std::size_t passed_end = (failed <= 0.0) ? near : (near > 0 ? near - 1 : 0);
    std::set<std::pair<SpotKey, int>> seen_spots;
    for (std::size_t i = 0; i < passed_end; ++i) {
        const auto& st = tr.steps[i];
        const std::string_view bname = kBallsLex[static_cast<std::size_t>(st.bidx)];
        book_->record_step(bname, ways_->kinds[st.kind_id].book_key(), true);
        const auto sk = std::make_pair(tr.spots[i + 1], static_cast<int>(st.bidx));
        if (seen_spots.insert(sk).second && places_) {
            (*places_)[sk].first += 1;
        }
    }
    if (failed <= 0.0) return;

    const std::size_t about_start = (near > 0) ? (near - 1) : 0;
    const std::size_t about_end = std::min(count, near + static_cast<std::size_t>(kBlameSteps - 1));
    std::size_t fault_idx = std::min(about_start + 1, about_end - 1);
    for (std::size_t i = about_start; i < about_end; ++i) {
        const auto tag = ways_->kinds[tr.steps[i].kind_id].tag;
        if (tag != StepTag::RollOpen && tag != StepTag::RollEdge &&
            tag != StepTag::RollNarrow && tag != StepTag::RollBeam) {
            fault_idx = i;
            break;
        }
    }
    const auto& af = tr.steps[fault_idx];
    book_->record_step(
        kBallsLex[static_cast<std::size_t>(af.bidx)],
        ways_->kinds[af.kind_id].book_key(),
        false);
    if (places_) {
        (*places_)[{tr.spots[fault_idx + 1], static_cast<int>(af.bidx)}].second += 1;
    }

    for (std::size_t i = about_start; i < about_end; ++i) {
        const auto& st = tr.steps[i];
        auto uid = ways_->find_nid(st.from);
        auto vid = ways_->find_nid(st.to);
        if (uid && vid) {
            extra_[{*uid, *vid, static_cast<int>(st.bidx)}] += failed;
        }
    }
    blamed_ += failed;
    if (blamed_ >= kSettleAt && (tries - settled) >= std::max(kSettleTries, tries / kSettlePart)) {
        stale_ = true;
        blamed_ = 0.0;
        ++version_;
    }
}

} // namespace btk::autoplay
